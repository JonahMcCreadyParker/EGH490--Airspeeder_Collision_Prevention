#!/usr/bin/env python3
"""Single-X500 Bend lap in SITL: take off, approach, lap, return, land."""
import csv
from datetime import datetime, timezone
import json
import hashlib
import math
from pathlib import Path
import sys
import uuid

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                         VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition,
                         VehicleStatus)
from bend_lap_geometry import LocalFrame, Trajectory, WorldFrame, load_lap, rounded_lap, smooth_guide_lap, scaled_acceleration
from bend_waypoint_acceptance import WaypointMonitor, planned_passages


def topic(name, message_type):
    version = getattr(message_type, "MESSAGE_VERSION", 0)
    return name+(f"_v{version}" if version else "")


class BendLap(Node):
    def __init__(self, *, node_name="px4_bend_lap", namespace="", parameter_overrides=None):
        super().__init__(node_name, namespace=namespace, parameter_overrides=parameter_overrides)
        if not self.get_parameter("use_sim_time").value:
            raise ValueError("Run with --ros-args -p use_sim_time:=true")
        workspace = Path(__file__).resolve().parents[1]
        defaults = {
            "route_file": str(workspace/"simulation/routes/bend_lap_path_raw.csv"),
            "world_file": str(workspace/"simulation/worlds/bend_px4.sdf"),
            "surface_summary": str(workspace/"simulation/routes/bend_lap_surface_summary.json"),
            "flight_z_m": 25.0, "cruise_speed_mps": 25.0,
            "waypoint_acceptance_radius_m": 2.5, "route_corridor_m": 3.0,
            "trajectory_mode": "smooth", "acceleration_feedforward": True,
            "lap_tangential_acceleration_mps2": 1.75,
            "command_source_system": 250,
        }
        self.options = {k: self.declare_parameter(k, v, descriptor=ParameterDescriptor(read_only=True)).value for k, v in defaults.items()}
        if not 1 <= int(self.options["command_source_system"]) <= 255:
            raise ValueError("command_source_system must be between 1 and 255.")
        self.height = float(self.options["flight_z_m"])
        self.cruise = float(self.options["cruise_speed_mps"])
        if not math.isfinite(self.height) or not 25 <= self.height <= 40:
            raise ValueError("For this reviewed setup, flight_z_m must be between 25 and 40.")
        if not math.isfinite(self.cruise) or not 0.5 <= self.cruise <= 25:
            raise ValueError("Lap cruise_speed_mps must be between 0.5 and 25.")
        surface = json.loads(Path(self.options["surface_summary"]).read_text(encoding="utf-8-sig"))
        if (surface["missing_samples"] or "shadowbox" in surface["hit_objects"]
                or surface["sampled_min_surface_z_m"] < -20
                or self.height < surface["sampled_max_surface_z_m"]+10):
            raise ValueError("Surface summary needs review or the requested altitude lacks the sampled margin.")
        self.radius = float(self.options["waypoint_acceptance_radius_m"])
        self.corridor = float(self.options["route_corridor_m"])
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError("waypoint_acceptance_radius_m must be positive and finite.")
        if not math.isfinite(self.corridor) or not 0 < self.corridor <= 3.0:
            raise ValueError("route_corridor_m must be positive and at most 3 m in this setup.")
        if self.options["trajectory_mode"] not in ("baseline", "smooth"):
            raise ValueError("trajectory_mode must be baseline or smooth.")
        self.lap_acceleration = float(self.options["lap_tangential_acceleration_mps2"])
        if not math.isfinite(self.lap_acceleration) or not 0.1 <= self.lap_acceleration <= 2.0:
            raise ValueError("lap_tangential_acceleration_mps2 must be between 0.1 and 2.0.")
        self.raw_route = load_lap(self.options["route_file"])
        if math.dist(self.raw_route[0][:2], (-450, -40)) > 30:
            raise ValueError("The lap start is not near the reviewed takeoff pad.")
        self.world = WorldFrame.from_sdf(self.options["world_file"])
        curve = (rounded_lap(self.raw_route, deviation=2.0) if self.options["trajectory_mode"] == "baseline"
                 else smooth_guide_lap(self.raw_route, corridor_m=self.corridor))
        self.world_route = [
            (x, y, self.height)
            for x, y in curve
        ]
        self.samples = {}
        self.phase, self.entered, self.previous_time = "WAITING", None, None
        self.ready_since = None
        self.pending_command, self.command_error = None, None
        self.last_command = -math.inf
        self.done, self.exit_code = False, 0
        self.reference, self.velocity = None, (0.0, 0.0, 0.0)
        self.acceleration = (math.nan,)*3
        self.yaw = 0.0
        self.frame = None
        self.plan, self.plan_time = None, 0.0
        self.plan_distance, self.plan_index = 0.0, 0
        self.settled_since, self.excess_error_since = None, None
        self.last_progress = -math.inf
        self.lap_completed = False
        self.tracking_factor, self.nominal_speed = 1.0, 0.0
        self.error_squared, self.error_count, self.max_cross_track = 0.0, 0, 0.0
        self.log_file = None
        self.log_path = None
        self.positions_file, self.waypoints = None, None
        self.heartbeat_pub = self.create_publisher(OffboardControlMode, "fmu/in/offboard_control_mode", 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, "fmu/in/trajectory_setpoint", 10)
        self.command_pub = self.create_publisher(VehicleCommand, "fmu/in/vehicle_command", 10)
        self._telemetry_subs = []
        for key, message_type, name in (
            ("position", VehicleLocalPosition, "fmu/out/vehicle_local_position"),
            ("status", VehicleStatus, "fmu/out/vehicle_status"),
            ("landed", VehicleLandDetected, "fmu/out/vehicle_land_detected"),
        ):
            self._telemetry_subs.append(self.create_subscription(
                message_type, topic(name, message_type),
                lambda msg, key=key: self.receive(key, msg), qos_profile_sensor_data))
        self._ack_sub = self.create_subscription(VehicleCommandAck,
            topic("fmu/out/vehicle_command_ack", VehicleCommandAck), self.receive_ack, qos_profile_sensor_data)
        self._timer = self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f"Bend lap: world Z={self.height:.1f}m, cruise cap={self.cruise:.1f}m/s, "
            f"mode={self.options['trajectory_mode']}, guide radius={self.radius}m, "
            f"acceleration feedforward={self.options['acceleration_feedforward']}. "
            "Waiting for stable, valid telemetry and a landed, disarmed drone; flight then starts automatically.")

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def receive(self, key, message):
        self.samples[key] = message, self.now()
        if key == "position" and self.phase == "LAP" and self.waypoints is not None:
            xyz = (message.x, message.y, message.z)
            stamp = message.timestamp_sample
            if (not message.xy_valid or not message.z_valid
                    or not all(math.isfinite(v) for v in xyz)
                    or self.reset_counters != (message.xy_reset_counter, message.z_reset_counter, message.ref_timestamp)
                    or not -0.1 <= self.now()-stamp/1e6 < 1.5):
                self.waypoints.break_segment()
                return
            actual = self.frame.from_ned(xyz)
            station = self.plan.project_distance(xyz, self.plan_index)
            events = self.waypoints.observe(stamp, actual, station)
            if self.positions_file:
                self.positions_writer.writerow([stamp, message.timestamp, self.now(), *actual, station])
            for event in events:
                self.get_logger().info(f"Waypoint {event['index']}: {event['status']}; "
                                       f"estimated closest={event['measured_closest_distance_m']} m")

    def receive_ack(self, message):
        if (message.target_system, message.target_component, message.command) != (int(self.options["command_source_system"]), 191, self.pending_command):
            return
        self.get_logger().info(f"ACK: command={message.command}, result={message.result}")
        if message.result not in (0, 5):
            self.command_error = f"Command {message.command} rejected: result={message.result}"

    def change(self, phase):
        self.phase, self.entered = phase, self.now()
        self.acceleration = (math.nan,)*3
        self.last_command, self.pending_command, self.command_error = -math.inf, None, None
        self.settled_since = self.excess_error_since = None
        self.get_logger().info(phase)

    def command(self, command_id, p1=0.0, p2=0.0):
        if self.now()-self.last_command < 1:
            return
        status = self.samples["status"][0]
        msg = VehicleCommand()
        msg.timestamp, msg.command = int(self.now()*1e6), command_id
        msg.param1, msg.param2 = float(p1), float(p2)
        if command_id == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            msg.param4 = msg.param5 = msg.param6 = msg.param7 = math.nan
        msg.target_system, msg.target_component = int(status.system_id), int(status.component_id)
        msg.source_system, msg.source_component, msg.from_external = int(self.options["command_source_system"]), 191, True
        self.last_command, self.pending_command = self.now(), command_id
        self.command_pub.publish(msg)

    def stream(self):
        heartbeat = OffboardControlMode()
        heartbeat.timestamp, heartbeat.position = int(self.now()*1e6), True
        self.heartbeat_pub.publish(heartbeat)
        msg = TrajectorySetpoint()
        msg.timestamp, msg.position = heartbeat.timestamp, list(self.reference)
        msg.velocity = list(self.velocity)
        msg.acceleration, msg.jerk = list(self.acceleration), [math.nan]*3
        msg.yaw, msg.yawspeed = self.yaw, math.nan
        self.setpoint_pub.publish(msg)

    def start_log(self):
        folder = Path.home()/".ros/airspeeder/px4_laps"/(
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")+"_"+uuid.uuid4().hex[:8])
        folder.mkdir(parents=True, exist_ok=False)
        self.log_path = folder
        self.log_file = (folder/"flight.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(["sim_time_s", "phase", "est_world_x_m", "est_world_y_m", "est_world_z_m",
                              "reference_x_m", "reference_y_m", "reference_z_m", "reference_error_m",
                              "cross_track_m", "phase_distance_m", "reference_speed_mps",
                              "position_timestamp_us", "measured_horizontal_speed_mps", "measured_3d_speed_mps",
                              "nominal_speed_mps", "tracking_factor", "plan_time_s",
                              "acceleration_ff_n_mps2", "acceleration_ff_e_mps2", "acceleration_ff_d_mps2"])
        self.positions_file = (folder/"positions.csv").open("w", newline="", encoding="utf-8")
        self.positions_writer = csv.writer(self.positions_file)
        self.positions_writer.writerow(["timestamp_sample_us", "timestamp_us", "arrival_sim_time_s",
                                        "est_world_x_m", "est_world_y_m", "est_world_z_m", "measured_station_m"])
        with (folder/"plan.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["distance_m", "time_s", "nominal_speed_mps", "world_x_m", "world_y_m", "world_z_m"])
            for xyz, distance, time, speed in zip(self.lap_plan.points, self.lap_plan.distance,
                                                 self.lap_plan.times, self.lap_plan.speeds):
                writer.writerow([distance, time, speed, *self.frame.from_ned(xyz)])
        sources = {name: hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest()
                   for name in ("px4_bend_lap.py", "bend_lap_geometry.py", "bend_waypoint_acceptance.py")}
        (folder/"metadata.json").write_text(json.dumps({"parameters": self.options, "source_sha256": sources,
            "input_sha256": {key: hashlib.sha256(Path(self.options[key]).read_bytes()).hexdigest()
                             for key in ("route_file", "world_file", "surface_summary")},
            "applied_lap_limits": {"maximum_speed_mps": self.cruise,
                "tangential_acceleration_mps2": 2.0 if self.options["trajectory_mode"] == "baseline" else self.lap_acceleration,
                "lateral_acceleration_mps2": 3.5}}, indent=2))
        self.get_logger().info(f"Flight log: {folder}")

    def finish(self, reason, error=False):
        self.done, self.exit_code = True, int(error)
        (self.get_logger().error if error else self.get_logger().info)(reason)
        if self.positions_file:
            self.positions_file.close()
            self.positions_file = None
        if self.waypoints is not None and self.log_path is not None:
            report = self.waypoints.report(self.lap_completed)
            (self.log_path/"waypoints.json").write_text(json.dumps(report, indent=2))
            self.get_logger().info(f"Measured waypoint passage: {report['passed']}/{report['total']} "
                                   f"within {self.radius} m (PX4 estimates).")
            if not report["all_passed"]:
                self.get_logger().warning("Waypoint acceptance NOT satisfied; flight completion is reported separately.")
        if self.log_file:
            self.log_file.flush()
            self.log_file.close()
            self.log_file = None
            (self.log_path/"summary.json").write_text(json.dumps({
                "reason": reason, "completed": not error, "lap_completed": self.lap_completed,
                "all_waypoints_passed": self.waypoints.report(self.lap_completed)["all_passed"] if self.waypoints else None,
                "mission_success": not error and self.lap_completed and self.waypoints is not None
                                   and self.waypoints.report(True)["all_passed"],
                "reference_error_rmse_m": math.sqrt(self.error_squared/self.error_count) if self.error_count else None,
                "max_cross_track_m": self.max_cross_track, "flight_z_m": self.height, "parameters": self.options,
                "note": "Positions are PX4 estimates mapped into Gazebo world coordinates; these are not ground-truth accuracy measurements.",
            }, indent=2), encoding="utf-8")

    def fail(self, reason):
        status = self.samples.get("status", (None, 0))[0]
        if (status is not None and status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and not status.failsafe):
            self.last_command = -math.inf
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            reason += " Land requested; verify landing in QGC."
        self.finish(reason, True)

    def begin_plan(self, phase, plan):
        self.plan, self.plan_time = plan, 0.0
        self.plan_distance, self.plan_index = 0.0, 0
        self.reference, self.velocity = plan.points[0], (0.0, 0.0, 0.0)
        self.change(phase)
        self.get_logger().info(f"{phase}: {plan.distance[-1]:.1f}m; nominal duration {plan.duration:.1f}s")

    def expected_pad_xy(self):
        return self.raw_route[0][:2]

    def reference_rate(self, dt):
        return 1.0

    def make_alignment(self, position):
        self.frame = LocalFrame(self.world, position.ref_lat, position.ref_lon, position.ref_alt)
        self.home = (position.x, position.y, position.z)
        self.home_world = self.frame.from_ned(self.home)

        pad_xy = self.expected_pad_xy()
        expected_home_z = 4.3 + 0.15/2 + 0.25

        if (math.dist(self.home_world[:2], pad_xy) > 1.5
                or abs(self.home_world[2] - expected_home_z) > 1.0):
            raise ValueError(
                f"Geographic frame check failed: estimated world home={self.home_world}. "
                f"Expected the waypoint-0 pad near {(*pad_xy, expected_home_z)}."
            )

        self.reset_counters = (position.xy_reset_counter, position.z_reset_counter, position.ref_timestamp)
        self.reference = self.home
        self.yaw = float(position.heading) if math.isfinite(position.heading) else 0.0
        self.lap_plan = Trajectory(
            [self.frame.to_ned(p) for p in self.world_route],
            maximum_speed=self.cruise,
            acceleration=2.0 if self.options["trajectory_mode"] == "baseline" else self.lap_acceleration,
            lateral_acceleration=3.5,
        )
        centres = [(x, y, self.height) for x, y, _ in self.raw_route]
        planned = planned_passages([self.frame.to_ned(p) for p in centres], self.lap_plan)
        if self.options["trajectory_mode"] == "smooth" and any(d > self.radius/2 for d, _ in planned):
            raise ValueError("Planned curve does not reserve half the waypoint radius for tracking.")
        self.waypoints = WaypointMonitor(centres, planned, self.radius)
        self.hover = self.lap_plan.points[0]
        self.start_log()
        self.get_logger().info(f"Aligned world home: {tuple(round(x,3) for x in self.home_world)}; lap nominal {self.lap_plan.duration/60:.1f} simulation minutes")
        self.change("PRESTREAM")

    def tick(self):
        if self.done:
            return
        now = self.now()
        if now <= 0:
            return
        if self.entered is None:
            self.entered = now
        if self.previous_time is not None and now < self.previous_time:
            self.fail("Simulation clock reset.")
            return
        dt = min(0.1, max(0.0, now-(self.previous_time if self.previous_time is not None else now)))
        self.previous_time = now
        fresh = all(k in self.samples and 0 <= now-self.samples[k][1] < 1.5
                    and -0.1 <= now-self.samples[k][0].timestamp/1e6 < 1.5
                    for k in ("position", "status", "landed"))
        if not fresh:
            self.ready_since = None
            if self.phase != "WAITING" or now-self.entered > 120:
                ages = ", ".join(
                    f"{key}: source age={now-message.timestamp/1e6:.3f}s, receipt age={now-arrival:.3f}s"
                    for key, (message, arrival) in self.samples.items())
                self.fail(f"Missing or stale telemetry at sim {now:.3f}s; {ages}. "
                          "Check the simulation clock and DDS connection.")
            return
        position, status, landed = [self.samples[k][0] for k in ("position", "status", "landed")]
        xyz, speed = (position.x, position.y, position.z), (position.vx, position.vy, position.vz)
        armed = status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        valid = (position.xy_valid and position.z_valid and position.v_xy_valid and position.v_z_valid
                 and all(math.isfinite(x) for x in xyz+speed))
        if self.phase == "WAITING":
            if armed:
                self.finish("Start this test with the drone disarmed.", True)
                return
            geo_valid = (position.xy_global and position.z_global and position.ref_timestamp > 0
                         and all(math.isfinite(x) for x in (position.ref_lat, position.ref_lon, position.ref_alt)))
            ready = (valid and geo_valid and landed.landed and status.pre_flight_checks_pass
                     and not status.failsafe and math.hypot(*speed) < 0.15)
            self.ready_since = (self.ready_since if self.ready_since is not None else now) if ready else None
            if self.ready_since is not None and now-self.ready_since >= 3:
                try:
                    self.make_alignment(position)
                except (ValueError, OSError) as error:
                    self.finish(str(error), True)
            elif now-self.entered > 120:
                self.finish("Drone not ready after 120 simulation seconds.", True)
            return
        if self.phase == "LANDING":
            self.record(now, xyz, 0.0)
            if landed.landed and not armed:
                self.finish("COMPLETE: clockwise lap finished; landed and disarmed.")
            elif status.failsafe or (armed and status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
                self.finish("PX4 left Land mode; controller stopped.", True)
            elif now-self.entered > 90:
                self.finish("Landing timeout; check QGC.", True)
            return
        if status.failsafe:
            self.finish("PX4 failsafe active; controller stopped.", True)
            return
        if not valid or self.reset_counters != (position.xy_reset_counter, position.z_reset_counter, position.ref_timestamp):
            self.fail("Position invalid or estimator reference reset.")
            return
        moving = self.phase in ("TAKEOFF", "APPROACH", "LAP", "RETURN", "GRID")
        if moving and (not armed or not offboard):
            self.finish("PX4 left armed Offboard mode; controller stopped.", True)
            return
        if self.phase in ("MODE", "ARM", "LAND_REQUEST") and self.command_error:
            self.fail(self.command_error)
            return
        cross_track = 0.0
        if moving and self.phase != "GRID":
            error = math.dist(xyz, self.reference)
            factor = max(0.0, min(1.0, (5.0-error)/2.0))*self.reference_rate(dt)
            self.tracking_factor = factor
            self.plan_time = min(self.plan.duration, self.plan_time+dt*factor)
            self.reference, velocity, self.plan_distance, self.plan_index = self.plan.sample(self.plan_time)
            self.nominal_speed = math.hypot(*velocity)
            self.velocity = tuple(x*factor for x in velocity)
            if self.phase == "LAP" and self.options["acceleration_feedforward"]:
                self.acceleration = scaled_acceleration(self.plan, self.plan_time, factor)
            cross_track = self.plan.cross_track(xyz, self.plan_index)
            excessive = math.dist(xyz, self.reference) > 8 or cross_track > 5
            self.excess_error_since = (self.excess_error_since if self.excess_error_since is not None else now) if excessive else None
            if self.excess_error_since is not None and now-self.excess_error_since > 1:
                self.fail("Tracking error exceeded the initial test limits.")
                return
            if math.hypot(*self.velocity[:2]) > 0.2:
                target_yaw = math.atan2(self.velocity[1], self.velocity[0])
                change = (target_yaw-self.yaw+math.pi)%(2*math.pi)-math.pi
                self.yaw += max(-dt, min(dt, change))
        self.stream()
        self.record(now, xyz, cross_track)
        elapsed = now-self.entered
        if self.phase == "PRESTREAM" and elapsed >= 2:
            self.change("MODE")
        elif self.phase == "MODE":
            if offboard:
                self.change("ARM")
            elif elapsed > 10:
                self.fail("Offboard mode request timed out.")
            else:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
        elif self.phase == "ARM":
            if armed and offboard:
                self.begin_plan("TAKEOFF", Trajectory([self.home, self.hover], 1.0, 0.5))
            elif not offboard or elapsed > 10:
                self.fail("Arming failed or PX4 left Offboard mode.")
            else:
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
        elif moving and self.phase != "GRID":
            reached = (self.plan_time >= self.plan.duration and math.dist(xyz, self.plan.points[-1]) < 0.5
                       and math.hypot(*speed) < 0.3)
            self.settled_since = (self.settled_since if self.settled_since is not None else now) if reached else None
            if elapsed > self.plan.duration*2+120:
                self.fail(f"{self.phase} tracking timeout.")
            elif self.settled_since is not None and now-self.settled_since >= 2:
                if self.phase == "TAKEOFF":
                    self.begin_plan("LAP", self.lap_plan)
                elif self.phase == "LAP":
                    self.lap_completed = True
                    self.velocity = (0.0, 0.0, 0.0)
                    self.change("LAND_REQUEST")
            if self.phase == "LAP" and now-self.last_progress > 5:
                self.last_progress = now
                self.get_logger().info(f"LAP {100*self.plan_distance/self.plan.distance[-1]:.1f}% | {self.plan_distance:.0f}/{self.plan.distance[-1]:.0f}m | cross-track={cross_track:.2f}m")
        elif self.phase == "LAND_REQUEST":
            if status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.change("LANDING")
            elif not offboard:
                self.finish("Mode changed during landing request; controller stopped.", True)
            elif elapsed > 10:
                self.fail("Land mode request timed out.")
            else:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def record(self, now, xyz, cross_track):
        if not self.log_file:
            return
        actual, reference = self.frame.from_ned(xyz), self.frame.from_ned(self.reference)
        error = math.dist(xyz, self.reference)
        self.writer.writerow([now, self.phase, *actual, *reference, error, cross_track,
                              self.plan_distance, math.hypot(*self.velocity),
                              self.samples["position"][0].timestamp,
                              math.hypot(self.samples["position"][0].vx, self.samples["position"][0].vy),
                              math.hypot(self.samples["position"][0].vx, self.samples["position"][0].vy, self.samples["position"][0].vz),
                              self.nominal_speed, self.tracking_factor, self.plan_time, *self.acceleration])
        if self.phase == "LAP":
            self.error_squared += error*error
            self.error_count += 1
            self.max_cross_track = max(self.max_cross_track, cross_track)
        if int(now*5)%25 == 0:
            self.log_file.flush()
            if self.positions_file:
                self.positions_file.flush()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = BendLap()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        return node.exit_code
    except KeyboardInterrupt:
        if node:
            node.fail("Interrupted.")
        return 1
    finally:
        if node:
            if node.log_file:
                node.log_file.close()
            if node.positions_file:
                node.positions_file.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
