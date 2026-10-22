"""Observer contracts: frame alignment, source-age guards and no flight writes."""
import json
from pathlib import Path
import sys
import time
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
try:
    import rclpy
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleLocalPosition
    from dashboard_backend import LiveObserver, ROOT
    from bend_lap_geometry import LocalFrame
except ImportError:
    raise unittest.SkipTest('Source ROS Jazzy and the px4_msgs overlay.')


class ObserverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):rclpy.init(args=[],domain_id=177)
    @classmethod
    def tearDownClass(cls):rclpy.shutdown()

    def setUp(self):
        self.node=LiveObserver(json.loads((ROOT/'simulation/replay/risk_view.json').read_text()))
        self.addCleanup(self.node.destroy_node)
        self.node.clock=10.
        self.node.clock_advanced=time.monotonic()

    def feed(self,end=10.):
        for i,origin in enumerate(((0,0,0),(100,0,0))):
            lat,lon,alt=self.node.world.to_geo(origin)
            frame=LocalFrame(self.node.world,lat,lon,alt)
            for t in np.arange(end-.65,end+.001,.05):
                p=VehicleLocalPosition()
                p.timestamp_sample=round(t*1e6);p.timestamp=p.timestamp_sample
                p.ref_timestamp=1;p.ref_lat=lat;p.ref_lon=lon;p.ref_alt=float(alt)
                p.xy_valid=p.z_valid=p.v_xy_valid=p.v_z_valid=True
                p.xy_global=p.z_global=True
                xyz=frame.to_ned((float(t),i*10.,25.))
                p.x,p.y,p.z=map(float,xyz)
                self.node.position(p,i)

    def test_common_frame_and_fresh_history(self):
        self.feed()
        observed,reason=self.node.observation()
        self.assertEqual(reason,'Live')
        self.assertIsNotNone(observed)
        states=observed[1]
        np.testing.assert_allclose(states[0][0],[10,0,25],atol=1e-4)
        np.testing.assert_allclose(states[1][0],[10,10,25],atol=1e-4)
        self.node.update()
        topics=[p.topic_name for p in self.node.publishers]
        self.assertFalse(any('/fmu/in/' in t for t in topics))

    def test_stale_future_misaligned_and_reset_suppress_risk(self):
        self.feed()
        self.node.clock=11.
        self.assertIsNone(self.node.observation()[0])
        self.node.clock=9.
        self.assertIsNone(self.node.observation()[0])
        self.node.clock=10.
        self.node.vehicles[1]['sample_time_s']=9.8
        self.assertIsNone(self.node.observation()[0])
        self.node.history[0].clear()
        self.assertIsNone(self.node.observation()[0])

    def test_clock_not_advancing_suppresses_risk(self):
        self.feed()
        self.node.clock_advanced=time.monotonic()-2
        self.assertEqual(self.node.observation()[1],'Simulation clock not advancing')

    def test_controls_validate_order_and_do_not_alter_vehicle_state(self):
        self.feed()
        before=self.node.observation()[1]
        self.node.control(String(data=json.dumps(dict(model='CA',inner_percent=30,middle_percent=60))))
        self.assertEqual(self.node.model,'CA')
        self.assertEqual(self.node.settings['layer_fractions'],[.3,.6,1.])
        self.node.control(String(data=json.dumps(dict(model='CV',inner_percent=80,middle_percent=20))))
        self.assertEqual(self.node.model,'CA')
        self.assertEqual(self.node.observation()[1],before)

    def test_invalid_estimator_clears_history(self):
        self.feed()
        self.node.position(VehicleLocalPosition(),0)
        self.assertIsNone(self.node.vehicles[0])
        self.assertEqual(len(self.node.history[0]),0)

    def test_envelope_selector_is_validated_without_changing_observations(self):
        self.feed()
        before=self.node.observation()[1]
        self.node.control(String(data=json.dumps(dict(envelope_model='symmetric'))))
        self.assertEqual(self.node.settings['envelope_model'],'symmetric')
        self.node.control(String(data=json.dumps(dict(envelope_model='directional'))))
        self.assertEqual(self.node.settings['envelope_model'],'directional')
        self.node.control(String(data=json.dumps(dict(envelope_model='invalid',model='CA'))))
        self.assertEqual(self.node.settings['envelope_model'],'directional')
        self.assertEqual(self.node.model,'CV')
        self.assertEqual(self.node.observation()[1],before)

    def test_camera_selection_is_independent_of_predictor_settings(self):
        before=list(self.node.settings['layer_fractions'])
        self.node.control(String(data='{"camera_index":2}'))
        self.assertEqual(self.node.settings['layer_fractions'],before)
        self.assertEqual(self.node.model,'CV')

    def test_saving_layers_preserves_unrelated_settings(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'settings.json'
            path.write_text(json.dumps(dict(self.node.settings,unrelated='preserved')))
            self.node.settings_path=path
            self.node.control(String(data=json.dumps(dict(
                inner_percent=30,middle_percent=60,show_layers=False,save_layers=True))))
            saved=json.loads(path.read_text())
            self.assertEqual(saved['layer_fractions'],[.3,.6,1.])
            self.assertFalse(saved['show_layers'])
            self.assertEqual(saved['unrelated'],'preserved')
            self.assertIn('saved',self.node.control_status)

    def test_bad_visibility_does_not_partially_change_controls(self):
        self.node.control(String(data=json.dumps(dict(
            model='CA',inner_percent=30,middle_percent=60,show_layers='bad'))))
        self.assertEqual(self.node.model,'CV')
        self.assertEqual(self.node.settings['layer_fractions'],[.25,.5,1.])


if __name__=='__main__':unittest.main()
