"""Replay/RViz contracts, including backward seek and late subscription."""
import csv
from pathlib import Path
import sys
import tempfile
import time
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
try:
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray
    from race_replay_view import Replay, ReplayNode, Markers, rviz_config, make_layer_controls
except ImportError:
    raise unittest.SkipTest('Source ROS Jazzy to run RViz replay tests.')


class ReplayViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[],domain_id=178)

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        paths = []
        for vehicle in (1,2):
            path = Path(self.temp.name)/f'vehicle_{vehicle}.csv'
            with path.open('w') as stream:
                writer = csv.writer(stream)
                writer.writerow(['timestamp_sample_us','est_world_x_m','est_world_y_m','est_world_z_m'])
                for t in np.arange(0,5.01,0.05):
                    x = t*t if vehicle == 1 else 15-t*t
                    writer.writerow([round(t*1e6),x,vehicle,25.])
            paths.append(path)
        self.replay = Replay(paths,dict(pair_clearance_m=4.,pair_axes_m=[4.,4.,4.],
            response_s=0.5,uncertainty_growth_mps=0.,heading_speed_floor_mps=0.5,
            history_s=0.5,max_gap_s=0.15))

    def test_directional_marker_uses_risk_extents_and_nested_layer_boundaries(self):
        from builtin_interfaces.msg import Time
        markers=Markers('test',Time())
        shape=dict(shape='directional',issue_extents_m=[14.,6.,5.,4.,4.,4.])
        markers.envelope((0.,0.,0.),shape,0.,[.25,.5,1.],True,(1.,1.,1.,1.),.05)
        outer=markers.items[-1]
        self.assertAlmostEqual(max(p.x for p in outer.points),14.)
        self.assertAlmostEqual(min(p.x for p in outer.points),-6.)
        self.assertAlmostEqual(max(p.y for p in outer.points),5.)
        self.assertAlmostEqual(min(p.y for p in outer.points),-4.)
        boundaries=[m for m in markers.items if m.ns.endswith('_boundary')]
        self.assertEqual(len(boundaries),3)
        for marker,fraction in zip(boundaries,(.25,.5,1.)):
            self.assertAlmostEqual(max(p.x for p in marker.points),14*fraction)
        self.assertEqual(len([m for m in markers.items if m.type==Marker.TRIANGLE_LIST]),3)

    def test_future_observations_do_not_change_snapshot_predictor(self):
        before = self.replay.snapshot(1.,'CA')
        for t,p in self.replay.streams:
            p[t > 1.01] += 1000.
        after = self.replay.snapshot(1.,'CA')
        for a,b in zip(before['paths'],after['paths']):
            np.testing.assert_allclose(a,b)
        self.assertEqual(before['envelope'],after['envelope'])

    def test_backward_seek_is_repeatable_and_models_differ(self):
        before = self.replay.snapshot(1.,'CA')
        self.replay.snapshot(2.,'CV')
        after = self.replay.snapshot(1.,'CA')
        np.testing.assert_allclose(before['paths'],after['paths'])
        self.assertEqual(before['envelope'],after['envelope'])
        self.assertFalse(np.allclose(before['paths'],self.replay.snapshot(1.,'CV')['paths']))

    def test_gaps_remove_predictions_and_rviz_uses_fixed_comparison_centres(self):
        node = ReplayNode(self.replay)
        self.addCleanup(node.destroy_node)
        centres = node.centres[:]
        node.render(1.,'CV');node.render(2.,'CA');node.render(1.,'CV')
        self.assertEqual(centres,node.centres)
        for i,(t,p) in enumerate(self.replay.streams):
            keep = (t < 0.9) | (t > 1.4)
            self.replay.streams[i] = t[keep],p[keep]
        self.assertIsNone(self.replay.snapshot(1.2,'CV'))
        self.assertIn('TELEMETRY GAP',node.render(1.2,'CV'))

    def test_late_rviz_receives_paused_snapshot(self):
        publisher = ReplayNode(self.replay)
        self.addCleanup(publisher.destroy_node)
        publisher.render(1.,'CA')
        subscriber = rclpy.create_node('replay_view_test_listener')
        self.addCleanup(subscriber.destroy_node)
        received = []
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscription = subscriber.create_subscription(
            MarkerArray,'/race_replay/envelopes',received.append,qos)
        deadline = time.monotonic()+3
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(subscriber,timeout_sec=0.05)
        self.assertTrue(received,'Paused replay must survive a late RViz subscription.')
        markers = received[-1].markers
        self.assertEqual(markers[0].action,Marker.DELETEALL)
        self.assertTrue(all(m.header.frame_id == 'envelope_comparison' for m in markers[1:]))
        arrows = [m for m in markers if m.type == Marker.ARROW and m.action == Marker.ADD]
        self.assertEqual(len(arrows),2)
        for arrow,centre in zip(arrows,publisher.centres):
            self.assertAlmostEqual(arrow.pose.position.x,centre[0])
            self.assertAlmostEqual(arrow.pose.orientation.z,np.sqrt(0.5))
        self.assertTrue(any('Normalized clearance' in m.text for m in markers))
        fills = [m for m in markers if m.type == Marker.TRIANGLE_LIST]
        self.assertEqual(len(fills),6)
        self.assertTrue(all(len(m.points)%3 == 0 for m in fills))
        # Paused redraw must use new radii on the wire, not stale layer markers.
        self.replay.settings['layer_fractions'] = [0.3,0.6,1.]
        expected = self.replay.snapshot(1.,'CA')['envelope']['per_vehicle'][0]['issue_semi_axes_m'][0]*0.3
        received.clear()
        publisher.render(1.,'CA')
        deadline = time.monotonic()+3
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(subscriber,timeout_sec=0.05)
        self.assertTrue(received)
        boundary = next(m for m in received[-1].markers if m.ns == 'layer_1_boundary')
        self.assertAlmostEqual(boundary.points[0].x,expected)
        subscriber.destroy_subscription(subscription)

    def test_live_layer_sliders_ordering_visibility_and_explicit_save(self):
        import json
        from PyQt5 import QtWidgets
        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        changed = []
        settings_path = Path(self.temp.name)/'settings.json'
        settings_path.write_text(json.dumps(dict(self.replay.settings,unrelated='preserve')))
        widget = make_layer_controls(self.replay,lambda:changed.append(True),settings_path)
        try:
            widget.inner_slider.setValue(30)
            widget.middle_slider.setValue(60)
            app.processEvents()
            self.assertEqual(self.replay.settings['layer_fractions'],[0.3,0.6,1.])
            self.assertIn('Layer 3: 60–100%',widget.ranges.text())
            self.assertLess(widget.inner_slider.maximum(),widget.middle_slider.value())
            self.assertGreater(widget.middle_slider.minimum(),widget.inner_slider.value())
            self.assertEqual(json.loads(settings_path.read_text())['layer_fractions'],[0.25,0.5,1.])
            widget.visible.setChecked(False)
            self.assertFalse(self.replay.settings['show_layers'])
            widget.save_button.click()
            saved = json.loads(settings_path.read_text())
            self.assertEqual(saved['layer_fractions'],[0.3,0.6,1.])
            self.assertEqual(saved['unrelated'],'preserve')
            self.assertFalse(saved['show_layers'])
            self.assertTrue(changed)
            widget.reset_button.click()
            self.assertEqual(self.replay.settings['layer_fractions'],[0.25,0.5,1.])
        finally:
            widget.close()

    def test_rviz_configs_use_top_down_views_and_separate_frames(self):
        for frame in ('replay_world','envelope_comparison'):
            config = rviz_config(frame,'/race_replay/test',(0,0),10,'test',0)
            manager = config['Visualization Manager']
            self.assertEqual(manager['Global Options']['Fixed Frame'],frame)
            self.assertEqual(manager['Views']['Current']['Class'],'rviz_default_plugins/TopDownOrtho')
            self.assertEqual(manager['Views']['Current']['Scale'],10)


if __name__ == '__main__':
    unittest.main()
