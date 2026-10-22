#!/usr/bin/env python3
"""Two X500s racing one Bend lap, with measured-progress follower pacing."""
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from bend_lap_geometry import Trajectory
from bend_race_geometry import offset_route, desired_gap, follower_rate
from px4_bend_lap import BendLap
from std_msgs.msg import String

# Reuse the research baseline directly when launched without a colcon overlay.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/airspeeder_core'))
from airspeeder_core.cpa import calculate_cpa


class Racer(BendLap):
    def __init__(self, race, number):
        self.race, self.number = race, number
        self.pace = 0.55 if number == 1 else 1.0
        self.race_released = False
        self.returning_home = False
        overrides = [Parameter('use_sim_time', value=True),
                     Parameter('world_file', value=str(Path(__file__).resolve().parents[1]/'simulation/worlds/bend_px4_race.sdf')),
                     Parameter('cruise_speed_mps', value=23.0 if number == 1 else 25.0),
                     Parameter('command_source_system', value=250 if number == 1 else 249),
                     Parameter('waypoint_acceptance_radius_m', value=race.radius)]
        super().__init__(node_name='bend_racer', namespace=f'/vehicle_{number}', parameter_overrides=overrides)
        if number == 2:
            self.world_route = offset_route(self.world_route, race.offset)
        self.options.update(race.configuration)
        self.options['vehicle_number'] = number

    def receive(self, key, message):
        super().receive(key, message)
        if key == "status" and int(message.system_id) != self.number and not self.done:
            # Do not arm or command an unexpected identity through a misconfigured namespace.
            self.finish(f"Unexpected PX4 system {message.system_id} in vehicle_{self.number} namespace.", True)

    def expected_pad_xy(self):
        x, y = super().expected_pad_xy()
        return (x+(16.0 if self.number == 2 else 0.0), y)

    def make_alignment(self, position):
        super().make_alignment(position)
        # Both aircraft climb vertically over their separate pads.
        self.hover = self.frame.to_ned((*self.expected_pad_xy(), self.height))
        self.centre_plan = Trajectory([self.frame.to_ned(p) for p in self.race.centre_route], maximum_speed=23, acceleration=1.75, lateral_acceleration=3.5)
        self.centre_index = 0
        extra = {name: hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest()
                 for name in ('px4_bend_race.py', 'bend_race_geometry.py')}
        meta_path = self.log_path/'metadata.json'
        meta = json.loads(meta_path.read_text()); meta['source_sha256'].update(extra)
        meta_path.write_text(json.dumps(meta, indent=2))

    def begin_plan(self, phase, plan):
        if phase == 'LAP' and not self.race_released:
            self.velocity = (0.0,)*3
            self.change('GRID')
            return
        super().begin_plan(phase, plan)

    def change(self, phase):
        # Return to the second pad after completing the common route.
        if phase == 'LAND_REQUEST' and self.number == 2 and self.lap_completed and not self.returning_home:
            self.returning_home = True
            target = self.frame.to_ned((*self.expected_pad_xy(), self.height))
            self.begin_plan('RETURN', Trajectory([self.reference, target], 2.0, 0.5))
            return
        super().change(phase)

    def reference_rate(self, dt):
        if self.phase != 'LAP':
            return 1.0
        if self.number == 1:
            follower = self.race.vehicles[1]
            target = 0.55
            if follower.phase == 'LAP' and self.race.measurement is not None:
                gap, _ = desired_gap(self.now()-self.race.started, self.race.gap, self.race.amplitude, self.race.period)
                excess = max(0.0, self.race.measurement['gap']-gap-10.0)
                target = max(0.55, 1.0-0.015*excess)
            self.pace += max(-0.15*dt, min(0.15*dt, target-self.pace))
            return self.pace
        leader = self.race.vehicles[0]
        leader_position = leader.samples['position'][0]
        leader_world = leader.frame.from_ned((leader_position.x, leader_position.y, leader_position.z))
        landing_clear = leader_world[2] <= self.height-12.0
        if leader.lap_completed and landing_clear:
            # Release the follower's final approach only after vertical clearance.
            self.pace = min(1.0, self.pace+0.15*dt)
        elif self.race.measurement is not None:
            m = self.race.measurement
            gap, derivative = desired_gap(self.now()-self.race.started, self.race.gap, self.race.amplitude, self.race.period)
            # Open the gap smoothly before the shared finish/landing column.
            remaining = leader.centre_plan.distance[-1]-m['leader_station']
            weight = max(0.0,min(1.0,(300.0-remaining)/200.0))
            weight = weight**3*(10-15*weight+6*weight**2)
            gap += weight*max(0.0,20.0-gap)
            derivative *= 1.0-weight
            nominal = math.hypot(*self.plan.sample(self.plan_time)[1])
            self.pace = follower_rate(self.pace, dt, nominal, m['leader_speed'], m['gap']-gap, derivative, m['separation'], m['closing_speed'])
        return self.pace

    def tick(self):
        super().tick()
        if self.done:
            return
        if self.phase == 'GRID':
            position = self.samples['position'][0]
            error = math.dist((position.x, position.y, position.z), self.reference)
            self.excess_error_since = (self.excess_error_since if self.excess_error_since is not None else self.now()) if error > 5 else None
            if self.excess_error_since is not None and self.now()-self.excess_error_since > 1:
                self.fail('Race grid hold tracking error exceeded 5 m.')
            elif self.now()-self.entered > 120:
                self.fail('Race grid timeout.')
        if self.phase == 'RETURN' and self.settled_since is not None and self.now()-self.settled_since >= 2:
            self.change('LAND_REQUEST')
        if self.phase == 'APPROACH' and self.settled_since is not None and self.now()-self.settled_since >= 2:
            self.begin_plan('LAP', self.lap_plan)


class Race:
    def __init__(self, gap=14.0, amplitude=8.0, period=60.0, offset=1.0, radius=3.0):
        desired_gap(0, gap, amplitude, period)
        if not math.isfinite(radius) or not 2.5 <= radius <= 5:
            raise ValueError("Race waypoint radius must be between 2.5 and 5 m")
        self.radius = radius
        self.gap, self.amplitude, self.period, self.offset = gap, amplitude, period, offset
        self.configuration = dict(race_gap_m=gap, race_gap_amplitude_m=amplitude,
                                  race_gap_period_s=period, race_lateral_offset_m=offset, race_waypoint_radius_m=radius)
        self.vehicles = []
        self.started = None
        self.measurement = None
        self.file = None
        self.minimum = math.inf
        self.minimum_racing = math.inf
        self.failed = False
        self.failure_reason = None
        self.rows = 0
        self.last_cpa_log = None
        self.metrics_pub = None
        self.observed_lap_metrics = {}

    def abort(self, reason):
        if self.failed:
            return
        self.failed, self.failure_reason = True, reason
        for v in self.vehicles:
            if not v.done:
                v.fail(reason)

    def update(self):
        a, b = self.vehicles
        if any(v.done and v.exit_code for v in self.vehicles):
            self.abort('A racer stopped or lost flight ownership; stopping the other racer.')
            return
        if not all(v.frame is not None and hasattr(v, 'centre_plan') for v in self.vehicles):
            return
        now = a.now()
        samples = [v.samples['position'][0] for v in self.vehicles]
        # Compare only fresh, nearly simultaneous PX4 estimates in the common world.
        if any(not -0.1 <= now-p.timestamp_sample/1e6 < 0.3 for p in samples) or abs(samples[0].timestamp_sample-samples[1].timestamp_sample) > 100000:
            if self.started is not None and not all(v.done for v in self.vehicles):
                self.abort('Race relative telemetry stale or timestamps misaligned.')
            return
        positions, speeds, stations, world_velocities = [], [], [], []
        for v, p in zip(self.vehicles, samples):
            if not p.xy_valid or not p.z_valid or not p.v_xy_valid or not p.v_z_valid or not all(math.isfinite(x) for x in (p.x,p.y,p.z,p.vx,p.vy,p.vz)) or v.reset_counters != (p.xy_reset_counter,p.z_reset_counter,p.ref_timestamp):
                self.abort('Invalid or reset estimator in race telemetry.'); return
            xyz = (p.x,p.y,p.z)
            positions.append(v.frame.from_ned(xyz))
            advanced = v.frame.from_ned((p.x+p.vx,p.y+p.vy,p.z+p.vz))
            world_velocities.append(tuple(x-y for x,y in zip(advanced,positions[-1])))
            s = v.centre_plan.project_distance(xyz, v.centre_index)
            v.centre_index = max(0, min(len(v.centre_plan.points)-2, bisect.bisect_right(v.centre_plan.distance,s)-1))
            stations.append(s)
            # Route tangent in this aircraft's own NED frame.
            lo = max(0,v.centre_index-10); hi = min(len(v.centre_plan.points)-1,v.centre_index+10)
            tangent = tuple(y-x for x,y in zip(v.centre_plan.points[lo],v.centre_plan.points[hi]))
            norm = math.hypot(*tangent)
            speeds.append(sum(x*y for x,y in zip((p.vx,p.vy,p.vz),tangent))/norm)
        separation = math.dist(*positions)
        # Align estimates to the later sample, never mixing estimator origins.
        cpa_time = max(p.timestamp_sample for p in samples)
        aligned = [
            tuple(x + velocity * ((cpa_time-p.timestamp_sample)/1e6)
                  for x, velocity in zip(position, velocities))
            for p, position, velocities in zip(samples, positions, world_velocities)
        ]
        cpa = calculate_cpa(aligned[0], world_velocities[0],
                            aligned[1], world_velocities[1], horizon=3.0)
        self.minimum = min(self.minimum,separation)
        if a.phase == b.phase == 'LAP':
            self.minimum_racing = min(self.minimum_racing,separation)
        closing = sum((vb-va)*(pa-pb)/separation for va,vb,pa,pb in zip(*world_velocities,*positions)) if separation > 1e-6 else 0.0
        self.measurement = dict(gap=stations[0]-stations[1], leader_speed=speeds[0],
                                leader_station=stations[0], separation=separation, closing_speed=closing)
        if self.metrics_pub is not None:
            # Optional read-only dashboard feed; never used by flight/risk logic.
            vehicles = []
            for index,v in enumerate(self.vehicles,1):
                observed = self.observed_lap_metrics.setdefault(index,dict(
                    start=None,end=None,maximum_reference_error_m=0.,minimum_interior_speed_mps=None))
                p = v.samples['position'][0]
                reference_error = math.dist((p.x,p.y,p.z),v.reference)
                if v.phase == 'LAP':
                    if observed['start'] is None: observed['start'] = now
                    observed['maximum_reference_error_m'] = max(observed['maximum_reference_error_m'],reference_error)
                    if 120 < v.plan_distance < v.plan.distance[-1]-120:
                        speed = math.hypot(p.vx,p.vy,p.vz)
                        previous = observed['minimum_interior_speed_mps']
                        observed['minimum_interior_speed_mps'] = speed if previous is None else min(previous,speed)
                if v.lap_completed and observed['end'] is None: observed['end'] = now
                checks = v.waypoints.report(v.lap_completed) if v.waypoints is not None else {}
                vehicles.append(dict(number=index,phase=v.phase,lap_completed=v.lap_completed,
                    lap_elapsed_s=((observed['end'] if observed['end'] is not None else now)-observed['start']
                                   if observed['start'] is not None else None),
                    reference_error_m=reference_error,max_cross_track_m=v.max_cross_track,
                    maximum_reference_error_m=observed['maximum_reference_error_m'],
                    minimum_interior_speed_mps=observed['minimum_interior_speed_mps'],
                    waypoints_passed=checks.get('passed'),waypoints_total=checks.get('total')))
            self.metrics_pub.publish(String(data=json.dumps(dict(time_s=now,
                minimum_separation_m=self.minimum,gap_m=self.measurement['gap'],vehicles=vehicles),
                allow_nan=False)))
        if separation < 3.5 and not all(v.done for v in self.vehicles):
            self.abort('Measured inter-vehicle separation below 3.5 m; Land requested for aircraft still owned in Offboard.'); return
        if self.started is None and a.phase == b.phase == 'GRID':
            self.started = now
            a.race_released = True
            a.begin_plan('LAP',a.lap_plan)
        if self.started is not None and b.phase == 'GRID':
            b.race_released = True
            b.begin_plan('APPROACH',Trajectory([b.reference,b.lap_plan.points[0]],2.0,0.5))
        if self.started is not None and self.file is None:
            self.folder = a.log_path.parent/('race_'+a.log_path.name)
            self.folder.mkdir()
            self.file = (self.folder/'relative.csv').open('w',newline='')
            self.writer = csv.writer(self.file)
            self.writer.writerow(['sim_time_s','phase_1','phase_2','timestamp_1_us','timestamp_2_us',
                                  'x1_m','y1_m','z1_m','x2_m','y2_m','z2_m','separation_m',
                                  'station_1_m','station_2_m','gap_m','desired_gap_m','along_track_speed_1_mps',
                                  'along_track_speed_2_mps','relative_along_track_speed_mps','follower_rate','closing_speed_mps',
                                  'cpa_timestamp_us','raw_tcpa_s','tcpa_s','dcpa_m',
                                  'window_tcpa_s','window_dcpa_m','cpa_motion'])
            a.get_logger().info(f'Race log: {self.folder}')
        if self.file:
            self.writer.writerow([now,a.phase,b.phase,*[p.timestamp_sample for p in samples],
                                  *positions[0],*positions[1],separation,*stations,self.measurement['gap'],
                                  desired_gap(now-self.started,self.gap,self.amplitude,self.period)[0],
                                  *speeds,speeds[1]-speeds[0],b.pace,closing,
                                  cpa_time,cpa['raw_tcpa'],cpa['tcpa'],cpa['dcpa'],
                                  cpa['window_tcpa'],cpa['window_dcpa'],cpa['motion']])
            self.rows += 1
            if self.rows%100 == 0: self.file.flush()
            if self.last_cpa_log is None or now-self.last_cpa_log >= 1.0:
                self.last_cpa_log = now
                a.get_logger().info(
                    f"Vehicles 1/2 CV baseline: d_CPA={cpa['dcpa']:.2f} m, "
                    f"T_CPA={cpa['tcpa']:.2f} s | 3 s window: "
                    f"d_CPA={cpa['window_dcpa']:.2f} m, "
                    f"T_CPA={cpa['window_tcpa']:.2f} s | {cpa['motion']}")

    def close(self):
        if self.file:
            self.file.close()
            (self.folder/'summary.json').write_text(json.dumps(dict(
                configuration=self.configuration, failed=self.failed, reason=self.failure_reason,
                cpa_baseline=dict(model='constant_velocity', horizon_s=3.0,
                                  pair=[1,2], frame='Gazebo world',
                                  time_alignment='later PX4 timestamp_sample',
                                  samples=self.rows),
                completed=all(v.done and not v.exit_code and v.lap_completed for v in self.vehicles),
                minimum_separation_m=self.minimum,
                minimum_simultaneous_lap_separation_m=self.minimum_racing if math.isfinite(self.minimum_racing) else None,
                vehicle_logs=[str(v.log_path) for v in self.vehicles],
                note='PX4 position estimates in a common world frame; not ground truth. The 3.5 m stop is a guard, not collision avoidance.'),indent=2))


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--gap',type=float,default=14)
    parser.add_argument('--gap-amplitude',type=float,default=8)
    parser.add_argument('--gap-period',type=float,default=60)
    parser.add_argument('--lateral-offset',type=float,default=1)
    parser.add_argument('--waypoint-radius',type=float,default=3.0)
    args = parser.parse_args()
    race = Race(args.gap,args.gap_amplitude,args.gap_period,args.lateral_offset,args.waypoint_radius)
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    try:
        a = Racer(race,1)
        race.vehicles.append(a)
        race.centre_route = a.world_route[:]
        b = Racer(race,2)
        race.vehicles.append(b)
        for v in race.vehicles: executor.add_node(v)
        race.metrics_pub = a.create_publisher(String,'/airspeeder/race/metrics',10)
        timer = a.create_timer(0.05,race.update)
        while rclpy.ok() and not all(v.done for v in race.vehicles):
            executor.spin_once(timeout_sec=0.1)
        return int(race.failed or any(v.exit_code for v in race.vehicles))
    except KeyboardInterrupt:
        race.abort('Race interrupted.')
        return 1
    except Exception:
        race.abort('Race controller exception; inspect console traceback.')
        raise
    finally:
        race.close()
        executor.shutdown()
        for v in race.vehicles:
            if v.log_file: v.log_file.close()
            if v.positions_file: v.positions_file.close()
            v.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
