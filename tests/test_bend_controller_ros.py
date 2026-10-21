"""Offline guard regressions; these do not model aircraft flight performance."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import unittest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
try:
    from px4_bend_lap import BendLap
    from px4_msgs.msg import VehicleStatus, VehicleCommand
except ImportError:
    raise unittest.SkipTest("Source ROS Jazzy and the px4_msgs overlay for controller guard tests.")


class ControllerGuardTests(unittest.TestCase):
    def state(self):
        p=NS(timestamp=10000000,x=0.,y=0.,z=-25.,vx=1.,vy=0.,vz=0.,
             xy_valid=True,z_valid=True,v_xy_valid=True,v_z_valid=True,
             xy_reset_counter=0,z_reset_counter=0,ref_timestamp=1)
        s=NS(timestamp=10000000,arming_state=VehicleStatus.ARMING_STATE_ARMED,
             nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD,failsafe=False)
        l=NS(timestamp=10000000,landed=False)
        return NS(done=False,now=lambda:10.,entered=1.,previous_time=9.95,phase='LAP',
                  samples={'position':(p,10.),'status':(s,10.),'landed':(l,10.)},
                  reset_counters=(0,0,1),finish=Mock(),fail=Mock(),stream=Mock())

    def test_clock_reversal_stops_before_streaming(self):
        n=self.state();n.previous_time=11.;BendLap.tick(n)
        n.fail.assert_called_once_with('Simulation clock reset.');n.stream.assert_not_called()

    def test_stale_source_timestamp_stops(self):
        n=self.state();n.samples['position'][0].timestamp=8000000;BendLap.tick(n)
        n.fail.assert_called_once();n.stream.assert_not_called()

    def test_stale_arrival_stops(self):
        n=self.state();n.samples['position']=(n.samples['position'][0],8.);BendLap.tick(n)
        n.fail.assert_called_once();n.stream.assert_not_called()

    def test_estimator_reset_stops(self):
        n=self.state();n.samples['position'][0].xy_reset_counter=1;BendLap.tick(n)
        n.fail.assert_called_once();n.stream.assert_not_called()

    def test_invalid_estimate_stops(self):
        n=self.state();n.samples['position'][0].x=float('nan');BendLap.tick(n)
        n.fail.assert_called_once();n.stream.assert_not_called()

    def test_pilot_mode_override_does_not_request_land(self):
        n=self.state();n.samples['status'][0].nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL
        BendLap.tick(n);n.finish.assert_called_once();n.fail.assert_not_called();n.stream.assert_not_called()

    def test_failsafe_stops_without_override_command(self):
        n=self.state();n.samples['status'][0].failsafe=True;BendLap.tick(n)
        n.finish.assert_called_once();n.fail.assert_not_called();n.stream.assert_not_called()

    def test_failure_requests_land_only_while_controller_owns_offboard(self):
        n=self.state();n.command=Mock();BendLap.fail(n,'test')
        n.command.assert_called_once_with(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        n=self.state();n.command=Mock();n.samples['status'][0].nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL
        BendLap.fail(n,'test');n.command.assert_not_called()


class RaceGuardTests(unittest.TestCase):
    def test_separate_command_topics_and_sources(self):
        import rclpy
        from px4_bend_race import Race,Racer
        rclpy.init(args=[])
        a=b=None
        try:
            race=Race();a=Racer(race,1);race.vehicles.append(a);race.centre_route=a.world_route[:];b=Racer(race,2)
            self.assertEqual(a.command_pub.topic_name,'/vehicle_1/fmu/in/vehicle_command')
            self.assertEqual(b.command_pub.topic_name,'/vehicle_2/fmu/in/vehicle_command')
            self.assertNotEqual(a.options['command_source_system'],b.options['command_source_system'])
            self.assertEqual(a.cruise,23);self.assertEqual(b.cruise,25)
            self.assertGreater(__import__('math').dist(a.expected_pad_xy(),b.expected_pad_xy()),8)
        finally:
            if a:a.destroy_node()
            if b:b.destroy_node()
            rclpy.shutdown()

    def test_race_abort_keeps_pilot_override(self):
        from px4_bend_race import Race
        n=ControllerGuardTests().state()
        n.command=Mock();n.done=False
        n.samples['status'][0].nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL
        n.fail=lambda reason:BendLap.fail(n,reason)
        race=Race();race.vehicles=[n]
        race.abort('separation')
        n.command.assert_not_called();n.finish.assert_called_once()

    def test_stale_relative_telemetry_aborts_before_pacing(self):
        from px4_bend_race import Race
        race=Race();race.started=1
        nodes=[]
        for stamp in (10000000,8000000):
            nodes.append(NS(done=False,exit_code=0,frame=object(),centre_plan=object(),now=lambda:10.,
                            samples={'position':(NS(timestamp_sample=stamp),10.)},fail=Mock()))
        race.vehicles=nodes
        race.update()
        self.assertTrue(race.failed);self.assertIsNone(race.measurement)
        for n in nodes:n.fail.assert_called_once()

    def test_namespace_identity_mismatch_stops_before_commands(self):
        from px4_bend_race import Racer
        n=Racer.__new__(Racer)
        n.samples={};n.now=lambda:10.;n.phase='WAITING';n.number=2;n.done=False;n.finish=Mock()
        Racer.receive(n,'status',NS(system_id=1))
        n.finish.assert_called_once()

    def test_fresh_but_misaligned_relative_timestamps_abort(self):
        from px4_bend_race import Race
        race=Race();race.started=1
        race.vehicles=[NS(done=False,exit_code=0,frame=object(),centre_plan=object(),now=lambda:10.,
                          samples={'position':(NS(timestamp_sample=t),10.)},fail=Mock())
                       for t in (10000000,9800000)]
        race.update()
        self.assertTrue(race.failed);self.assertIsNone(race.measurement)

    def test_relative_separation_uses_each_estimator_origin(self):
        from px4_bend_race import Race
        from bend_lap_geometry import Trajectory
        race=Race()
        for origin in (0.,100.):
            p=NS(timestamp_sample=10000000,xy_valid=True,z_valid=True,x=0.,y=0.,z=25.,
                 vx=0.,vy=0.,vz=0.,xy_reset_counter=0,z_reset_counter=0,ref_timestamp=1)
            frame=NS(from_ned=lambda xyz,o=origin:(xyz[0]+o,xyz[1],xyz[2]))
            n=NS(done=False,exit_code=0,frame=frame,now=lambda:10.,phase='WAITING',
                 samples={'position':(p,10.)},reset_counters=(0,0,1),
                 centre_plan=Trajectory([(-origin,0,25),(100-origin,0,25)]),
                 centre_index=int(origin),fail=Mock())
            race.vehicles.append(n)
        race.update()
        self.assertFalse(race.failed)
        self.assertAlmostEqual(race.measurement['separation'],100.)

    def test_emergency_separation_guard_requests_abort(self):
        from px4_bend_race import Race
        from bend_lap_geometry import Trajectory
        race=Race()
        for y in (0.,3.):
            p=NS(timestamp_sample=10000000,xy_valid=True,z_valid=True,x=0.,y=y,z=25.,
                 vx=0.,vy=0.,vz=0.,xy_reset_counter=0,z_reset_counter=0,ref_timestamp=1)
            n=NS(done=False,exit_code=0,frame=NS(from_ned=lambda xyz:xyz),now=lambda:10.,phase='GRID',
                 samples={'position':(p,10.)},reset_counters=(0,0,1),
                 centre_plan=Trajectory([(0,0,25),(100,0,25)]),centre_index=0,fail=Mock())
            race.vehicles.append(n)
        race.update()
        self.assertTrue(race.failed)
        for n in race.vehicles:n.fail.assert_called_once()
