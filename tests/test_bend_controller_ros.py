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
