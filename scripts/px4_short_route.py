#!/usr/bin/env python3
"""Single-X500 simulation test: climb, move east, return, land."""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from px4_msgs.msg import (
    OffboardControlMode, TrajectorySetpoint, VehicleCommand,
    VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition,
    VehicleStatus,
)

HEIGHT_M = 5.0
EAST_M = 10.0
REFERENCE_SPEED_MPS = 1.0
HOLD_S = 3.0


def topic(name, message_type):
    version = getattr(message_type, "MESSAGE_VERSION", 0)
    return name + (f"_v{version}" if version else "")


class ShortRoute(Node):
    def __init__(self):
        super().__init__("px4_short_route")
        if not self.get_parameter("use_sim_time").value:
            raise RuntimeError(
                "Launch with --ros-args -p use_sim_time:=true"
            )

        self.samples = {}
        self.phase = "WAITING"
        self.entered = None
        self.previous_time = None
        self.last_command = -math.inf
        self.pending_command = None
        self.command_error = None
        self.settled_since = None
        self.done = False
        self.exit_code = 0
        self.reference = None
        self.target = None
        self.reset_counters = None

        self.heartbeat_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode", 10
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint", 10
        )
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10
        )

        self._telemetry_subs = []
        for key, message_type, name in (
            ("position", VehicleLocalPosition,
             "/fmu/out/vehicle_local_position"),
            ("status", VehicleStatus,
             "/fmu/out/vehicle_status"),
            ("landed", VehicleLandDetected,
             "/fmu/out/vehicle_land_detected"),
        ):
            self._telemetry_subs.append(
                self.create_subscription(
                    message_type,
                    topic(name, message_type),
                    lambda message, key=key: self.receive(key, message),
                    qos_profile_sensor_data
                )
            )

        self._ack_sub = self.create_subscription(
            VehicleCommandAck,
            topic("/fmu/out/vehicle_command_ack", VehicleCommandAck),
            self.receive_ack,
            qos_profile_sensor_data
        )
        self._timer = self.create_timer(0.05, self.tick)
        self.get_logger().info(
            "Waiting for fresh telemetry, preflight pass and a landed, "
            "disarmed drone. This node will then start the flight automatically."
        )

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def receive(self, key, message):
        self.samples[key] = (message, self.now())

    def receive_ack(self, message):
        if (
            message.target_system != 250
            or message.target_component != 191
            or message.command != self.pending_command
        ):
            return

        self.get_logger().info(
            f"ACK: command={message.command}, result={message.result} "
            "(0=accepted, 5=in progress)"
        )
        if message.result not in (0, 5):
            self.command_error = (
                f"Command {message.command} rejected: "
                f"result={message.result}, detail={message.result_param2}"
            )

    def change_phase(self, phase):
        self.phase = phase
        self.entered = self.now()
        self.last_command = -math.inf
        self.pending_command = None
        self.command_error = None
        self.settled_since = None
        self.get_logger().info(phase)

    def command(self, command_id, p1=0.0, p2=0.0):
        if self.now() - self.last_command < 1.0:
            return

        message = VehicleCommand()
        message.timestamp = int(self.now() * 1e6)
        message.command = command_id
        message.param1 = float(p1)
        message.param2 = float(p2)

        if command_id == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            message.param4 = math.nan
            message.param5 = math.nan
            message.param6 = math.nan
            message.param7 = math.nan

        status = self.samples["status"][0]
        message.target_system = int(status.system_id)
        message.target_component = int(status.component_id)
        message.source_system = 250
        message.source_component = 191
        message.from_external = True

        self.pending_command = command_id
        self.last_command = self.now()
        self.command_pub.publish(message)

    def stream(self):
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = int(self.now() * 1e6)
        heartbeat.position = True
        self.heartbeat_pub.publish(heartbeat)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = heartbeat.timestamp
        setpoint.position = list(self.reference)
        setpoint.velocity = [math.nan] * 3
        setpoint.acceleration = [math.nan] * 3
        setpoint.jerk = [math.nan] * 3
        setpoint.yaw = math.nan
        setpoint.yawspeed = math.nan
        self.setpoint_pub.publish(setpoint)

    def finish(self, text, error=False):
        self.done = True
        self.exit_code = int(error)
        logger = (
            self.get_logger().error if error
            else self.get_logger().info
        )
        logger(text)

    def fail(self, text):
        status = self.samples.get("status", (None, 0))[0]
        if (
            status is not None
            and status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            and status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and not status.failsafe
        ):
            self.last_command = -math.inf
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            text += " Land requested; verify landing in QGC."

        self.finish(text, error=True)

    def tick(self):
        if self.done:
            return

        now = self.now()
        if now <= 0:
            return
        if self.entered is None:
            self.entered = now
        if self.previous_time is not None and now < self.previous_time:
            self.fail("Simulation clock reset. Test stopped.")
            return

        dt = min(
            0.1,
            max(0.0, now - (self.previous_time or now))
        )
        self.previous_time = now

        fresh = all(
            key in self.samples
            and 0 <= now - self.samples[key][1] < 1.5
            for key in ("position", "status", "landed")
        )
        if not fresh:
            if self.phase != "WAITING" or now - self.entered > 60:
                self.fail("Missing or stale telemetry. Test stopped.")
            return

        position, _ = self.samples["position"]
        status, _ = self.samples["status"]
        landed, _ = self.samples["landed"]

        armed = (
            status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )
        offboard = (
            status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )
        xyz = [position.x, position.y, position.z]
        velocity = [position.vx, position.vy, position.vz]
        valid = (
            position.xy_valid
            and position.z_valid
            and position.v_xy_valid
            and position.v_z_valid
            and all(map(math.isfinite, xyz + velocity))
        )

        if self.phase == "WAITING":
            if armed:
                self.finish(
                    "Start this test with the drone disarmed.",
                    error=True
                )
            elif (
                valid and landed.landed
                and status.pre_flight_checks_pass
                and not status.failsafe
            ):
                self.home = xyz[:]
                self.reference = xyz[:]
                self.reset_counters = (
                    position.xy_reset_counter,
                    position.z_reset_counter
                )
                self.change_phase("PRESTREAM")
            elif now - self.entered > 60:
                self.finish(
                    "Drone not ready after 60 simulation seconds.",
                    error=True
                )
            return

        if self.phase == "LANDING":
            if landed.landed and not armed:
                self.finish("COMPLETE: landed and disarmed.")
            elif status.failsafe or (
                armed
                and status.nav_state
                != VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            ):
                self.finish(
                    "PX4 left Land mode; controller stopped.",
                    error=True
                )
            elif now - self.entered > 90:
                self.finish(
                    "Landing timeout. Check QGC and land manually.",
                    error=True
                )
            return

        if status.failsafe:
            self.finish(
                "PX4 failsafe active; controller stopped.",
                error=True
            )
            return

        if not valid or self.reset_counters != (
            position.xy_reset_counter, position.z_reset_counter
        ):
            self.fail(
                "Position invalid or estimator position reset. Test stopped."
            )
            return

        moving = self.phase in ("TAKEOFF", "OUTBOUND", "RETURN")

        if moving and (not armed or not offboard):
            self.finish(
                "PX4 left armed Offboard mode; controller stopped.",
                error=True
            )
            return

        if self.phase in ("MODE", "ARM", "LAND_REQUEST"):
            if self.command_error:
                self.fail(self.command_error)
                return

        if moving:
            distance = math.dist(self.reference, self.target)
            if distance > 0:
                fraction = min(
                    1.0,
                    REFERENCE_SPEED_MPS * dt / distance
                )
                self.reference = [
                    a + fraction * (b - a)
                    for a, b in zip(self.reference, self.target)
                ]

        self.stream()
        elapsed = now - self.entered

        if self.phase == "PRESTREAM" and elapsed >= 2:
            self.change_phase("MODE")

        elif self.phase == "MODE":
            if offboard:
                self.change_phase("ARM")
            elif elapsed > 10:
                self.fail("Offboard mode request timed out.")
            else:
                self.command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6
                )

        elif self.phase == "ARM":
            if armed and offboard:
                self.target = [
                    self.home[0],
                    self.home[1],
                    self.home[2] - HEIGHT_M
                ]
                self.change_phase("TAKEOFF")
            elif not offboard or elapsed > 10:
                self.fail(
                    "Arming failed or PX4 left Offboard mode."
                )
            else:
                self.command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1
                )

        elif moving:
            reached = (
                math.dist(xyz, self.target) < 0.4
                and math.hypot(*velocity) < 0.3
                and math.dist(self.reference, self.target) < 0.01
            )
            if reached:
                if self.settled_since is None:
                    self.settled_since = now
            else:
                self.settled_since = None

            if elapsed > 60:
                self.fail(f"{self.phase} waypoint timed out.")
            elif (
                self.settled_since is not None
                and now - self.settled_since >= HOLD_S
            ):
                if self.phase == "TAKEOFF":
                    # NED +Y is east: Gazebo +X in our ENU world.
                    self.target = [
                        self.home[0],
                        self.home[1] + EAST_M,
                        self.home[2] - HEIGHT_M
                    ]
                    self.change_phase("OUTBOUND")
                elif self.phase == "OUTBOUND":
                    self.target = [
                        self.home[0],
                        self.home[1],
                        self.home[2] - HEIGHT_M
                    ]
                    self.change_phase("RETURN")
                else:
                    self.change_phase("LAND_REQUEST")

        elif self.phase == "LAND_REQUEST":
            if (
                status.nav_state
                == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            ):
                self.change_phase("LANDING")
            elif not offboard:
                self.finish(
                    "Mode changed during landing request; controller stopped.",
                    error=True
                )
            elif elapsed > 10:
                self.fail("Land mode request timed out.")
            else:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )
    node = None
    try:
        node = ShortRoute()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        return node.exit_code
    except KeyboardInterrupt:
        if node is not None:
            node.fail("Interrupted.")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())