"""Recorded input causality, replay resets, and render-only configuration."""
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch
import xml.etree.ElementTree as ET
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from dashboard_replay import Recording,prepare_renderer,ReplayStack,ROOT
from dashboard_replay_observer import ReplayObserver


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):rclpy.init(args=[],domain_id=180)
    @classmethod
    def tearDownClass(cls):rclpy.shutdown()

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.folder=Path(self.temp.name)
        self.settings=json.loads((ROOT/'simulation/replay/risk_view.json').read_text())
        paths=[]
        for i in range(2):
            path=self.folder/f'vehicle_{i+1}';path.mkdir();paths.append(str(path))
            with (path/'positions.csv').open('w') as stream:
                w=csv.writer(stream)
                w.writerow(['timestamp_sample_us','est_world_x_m','est_world_y_m','est_world_z_m'])
                for t in np.arange(0,5.001,.02):w.writerow([round(t*1e6),10*t,i*12.,25.])
            (path/'summary.json').write_text('{}')
        (self.folder/'summary.json').write_text(json.dumps(dict(completed=True,vehicle_logs=paths)))
        self.node=ReplayObserver(self.settings,None,self.folder)
        self.addCleanup(self.node.destroy_node)

    def clock(self,t):
        msg=Clock();ns=round(t*1e9)
        msg.clock.sec=ns//1000000000;msg.clock.nanosec=ns%1000000000
        self.node.on_clock(msg)

    def test_recorded_source_has_no_px4_interfaces_and_no_future_prediction_input(self):
        topics=[s.topic_name for s in self.node.subscriptions_]+[p.topic_name for p in self.node.publishers]
        self.assertFalse(any('/fmu/' in name for name in topics))
        self.clock(1.)
        before=self.node.observation()[0][1]
        for times,positions in self.node.recording.streams:positions[times>1.01]+=1000.
        after=self.node.observation()[0][1]
        for a,b in zip(before,after):
            for x,y in zip(a,b):np.testing.assert_allclose(x,y)
        np.testing.assert_allclose(before[0][1],[10,0,0],atol=1e-6)

    def test_errors_mature_from_later_recorded_samples_and_pause_does_not_double_count(self):
        for t in np.arange(.5,3.001,.1):
            self.clock(float(round(t,6)));self.node.update()
        rows=self.node.prediction_errors.report()
        self.assertEqual(len(rows),16)
        self.assertTrue(all(r['count']>0 and r['maximum_m']<1e-5 for r in rows))
        for _ in range(5):self.clock(3.);self.node.update()
        self.assertEqual(rows,self.node.prediction_errors.report())
        self.clock(1.)
        self.assertEqual(self.node.prediction_errors.report(),[])

    def test_small_forward_seek_generation_also_resets_scoring(self):
        self.clock(1.);self.node.update()
        self.node.replay_status(String(data='{"generation":0,"paused":false}'))
        self.node.replay_status(String(data='{"generation":1,"paused":true}'))
        self.clock(1.1)
        self.assertIsNone(self.node.prediction_errors.last_issue)
        self.assertIn('paused',self.node.observation()[1])

    def test_missing_recorded_segment_suppresses_risk(self):
        for i,(times,positions) in enumerate(self.node.recording.streams):
            keep=(times<.85)|(times>1.2)
            self.node.recording.streams[i]=(times[keep],positions[keep])
        self.clock(1.)
        self.assertIsNone(self.node.observation()[0])

    def test_prepared_world_retains_visuals_but_no_aircraft_dynamics(self):
        build=self.folder/'build';build.mkdir()
        (build/'dashboard_server.config').write_text(
            '<server_config><plugins>'
            '<plugin name="gz::sim::systems::Physics"/>'
            '<plugin name="gz::sim::systems::Sensors"><render_engine>ogre</render_engine></plugin>'
            '<plugin name="gz::sim::systems::SceneBroadcaster"/>'
            '<plugin name="airspeeder::DashboardCameras"/>'
            '</plugins></server_config>')
        world,config=prepare_renderer(build,self.folder,self.node.recording)
        plugins=[p.get('name') for p in ET.parse(config).getroot().find('plugins')]
        self.assertNotIn('gz::sim::systems::Physics',plugins)
        self.assertEqual(plugins[-2:],['airspeeder::DashboardReplay','airspeeder::DashboardCameras'])
        root=ET.parse(world).getroot()
        for i in range(2):
            model=root.find(f"./world/model[@name='x500_{i}']")
            self.assertEqual(model.findtext('static'),'true')
            self.assertTrue(model.findall('.//visual'))
            for tag in ('collision','sensor','inertial','joint','plugin'):
                self.assertFalse(model.findall(f'.//{tag}'))

    def test_replay_stack_starts_no_flight_workers_and_needs_no_landing(self):
        processes=[]
        def spawn(*args,**kwargs):
            p=Mock();p.pid=100+len(processes);p.poll.return_value=None
            processes.append((args,kwargs,p));return p
        stack=ReplayStack(ROOT,'world','config',self.node.recording,popen=spawn)
        stack.run_dir=self.folder/'run'
        with patch.object(stack,'check_clean'),patch('os.killpg'):
            stack.start()
            self.assertIsNone(stack.failure)
            self.assertEqual([p[0][0][-1] for p in processes],['gazebo-replay','replay-clock'])
            stack.begin_shutdown();stack.tick()
            self.assertTrue(stack.shutdown_complete)


if __name__=='__main__':unittest.main()
