"""Lifecycle checks; these do not establish simulated flight performance."""
import importlib.util
from pathlib import Path
import signal
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('dashboard_simulation',
    Path(__file__).resolve().parents[1]/'scripts/dashboard_simulation.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
SimulationStack=module.SimulationStack


class FakeProcess:
    def __init__(self,pid,code=None):
        self.pid,self.returncode=pid,code
    def poll(self):return self.returncode
    def wait(self,timeout=None):
        self.returncode=0
        return 0


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.time=100.
        self.stack=SimulationStack('/workspace',clock=lambda:self.time)
        self.stack.processes={'Gazebo':FakeProcess(10),'Race':FakeProcess(11)}

    def status(self,index,armed):
        self.stack.vehicle_status(index,SimpleNamespace(
            system_id=index+1,arming_state=2 if armed else 1,ARMING_STATE_ARMED=2))

    def test_close_requests_landing_before_stopping_services(self):
        self.status(0,True);self.status(1,True)
        with patch.object(module.os,'killpg') as kill:
            self.stack.begin_shutdown()
            self.stack.begin_shutdown()
            kill.assert_called_once_with(11,signal.SIGINT)
            self.stack.tick()
            self.assertFalse(self.stack.shutdown_complete)
            self.stack.processes['Race'].returncode=0
            self.status(0,False)
            self.stack.tick()
            self.assertFalse(self.stack.shutdown_complete)
            self.status(1,False)
            self.stack.tick()
            self.assertTrue(self.stack.shutdown_complete)
            self.assertEqual(kill.call_args_list[-1].args,(10,signal.SIGTERM))

    def test_stale_disarm_is_not_landing_confirmation(self):
        self.status(0,False);self.status(1,False)
        self.stack.processes['Race'].returncode=0
        self.time+=3
        self.assertFalse(self.stack.safe_to_stop())
        self.status(0,False);self.status(1,False)
        self.assertTrue(self.stack.safe_to_stop())

    def test_missing_status_does_not_prove_live_px4_is_disarmed(self):
        self.stack.processes['Race'].returncode=0
        self.stack.processes['PX4-1']=FakeProcess(15)
        self.assertFalse(self.stack.safe_to_stop())
        self.status(0,False)
        self.assertTrue(self.stack.safe_to_stop())

    def test_completion_keeps_views_alive_but_service_failure_stops_stack(self):
        self.stack.processes['Race'].returncode=0
        self.stack.tick()
        self.assertEqual(self.stack.stage,'completed')
        self.assertFalse(self.stack.stopping)
        self.stack.processes['Gazebo'].returncode=1
        with patch.object(module.os,'killpg'):
            self.stack.tick()
        self.assertTrue(self.stack.stopping)
        self.assertIn('Gazebo',self.stack.failure)

    def test_foreign_simulation_is_left_untouched(self):
        self.stack.processes={}
        with patch.object(self.stack,'check_clean',side_effect=RuntimeError('already in use')), \
             patch.object(self.stack,'popen') as spawn,patch.object(module.os,'killpg') as kill:
            self.stack.start()
            self.assertEqual(self.stack.stage,'failed')
            spawn.assert_not_called();kill.assert_not_called()

    def test_managed_launch_has_no_desktop_workers(self):
        calls=[]
        def spawn(command,**kwargs):
            calls.append((command,kwargs))
            return FakeProcess(100+len(calls))
        self.stack.popen=spawn
        self.stack.processes={}
        with tempfile.TemporaryDirectory() as folder,patch.object(self.stack,'check_clean'):
            self.stack.run_dir=Path(folder)/'run'
            self.stack.start()
            try:
                self.assertIsNone(self.stack.failure)
                self.assertEqual(len(calls),7)
                for command,kwargs in calls:
                    self.assertEqual(kwargs['env']['BEND_HEADLESS'],'1')
                    self.assertEqual(kwargs['env']['BEND_DASHBOARD_CAMERAS'],'1')
                    self.assertTrue(kwargs['start_new_session'])
                    self.assertNotIn('qgc',command)
                    self.assertNotIn('tmux',command)
                self.assertEqual(calls[-1][0][-1],'race')
            finally:
                for log in self.stack.logs.values():log.close()

    def test_partial_start_failure_cleans_only_started_services(self):
        self.stack.processes={}
        with tempfile.TemporaryDirectory() as folder,patch.object(self.stack,'check_clean'), \
             patch.object(module.os,'killpg') as kill:
            self.stack.run_dir=Path(folder)/'run'
            self.stack.popen=unittest.mock.Mock(side_effect=[FakeProcess(700),OSError('spawn failed')])
            self.stack.start()
            self.assertTrue(self.stack.stopping)
            self.stack.tick()
            self.assertTrue(self.stack.shutdown_complete)
            self.assertEqual(list(self.stack.processes),['Agent'])
            kill.assert_called_once_with(700,signal.SIGTERM)

    def test_unavailable_dds_shutdown_is_bounded_for_local_sitl(self):
        self.status(0,True);self.status(1,True)
        with patch.object(module.os,'killpg'):
            self.stack.begin_shutdown()
            self.time+=181
            self.stack.tick()
        self.assertTrue(self.stack.shutdown_complete)


if __name__=='__main__':unittest.main()
