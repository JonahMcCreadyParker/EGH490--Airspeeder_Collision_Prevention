"""Directional pair-boundary geometry and measured-motion invariants."""
from pathlib import Path
import sys
import unittest
import argparse
import csv
import json
import tempfile
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from directional_envelope import LateralSmoother, directional_envelope, geometry, selected_envelope
from risk_baseline import heading_envelope


def state(position=(0.,0.,0.),velocity=(20.,0.,0.),acceleration=(0.,0.,0.)):
    return tuple(np.array(x,dtype=float) for x in (position,velocity,acceleration))


class DirectionalEnvelopeTests(unittest.TestCase):
    def test_offline_report_serialises_raw_vs_smoothed_entry_comparison(self):
        from replay_risk_baseline import run
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);paths=[]
            for vehicle in (0,1):
                path=root/f'vehicle_{vehicle}.csv';paths.append(path)
                with path.open('w',newline='') as stream:
                    writer=csv.writer(stream)
                    writer.writerow(['timestamp_sample_us','est_world_x_m','est_world_y_m','est_world_z_m'])
                    for t in np.arange(0,5.01,.05):
                        writer.writerow([round(t*1e6),10*t,vehicle*8,25])
            args=argparse.Namespace(positions=paths,output=root/'report',history_s=.5,
                interval_s=.5,max_gap_s=.15,pair_clearance_m=4.,response_s=.5,
                uncertainty_growth_mps=0.,pair_lateral_clearance_m=None,pair_vertical_clearance_m=None,
                heading_speed_floor_mps=.5,forward_time_s=.5,rear_time_s=.1,lateral_time_s=1.,
                lateral_uncertainty_m=[0.,0.],lateral_release_s=1.,lateral_smoothing_max_gap_s=.75)
            run(args)
            report=json.loads((args.output/'baseline_report.json').read_text())
            self.assertEqual(report['accepted_windows'],5)
            for model in ('CV','CA','CT'):
                self.assertEqual(report['lateral_smoothing_effect'][model]['delayed_or_lost_entries'],0)

    def test_independent_lateral_horizon_and_signed_uncertainty(self):
        own=state(acceleration=(0,10,0))
        extents=[]
        for lateral_s in (.5,1.):
            e=geometry(own,[0.,1.],'CT',np.array([4]*3),.5,.1,0.,.5,lateral_s)[2][0]
            extents.append(e)
        self.assertEqual(extents[0][0],extents[1][0])
        self.assertGreater(extents[1][2],extents[0][2])
        self.assertEqual(extents[1][3],4.)
        result=directional_envelope([state(),state((40,0,0))],[0.,2.],'CV',[4]*3,
                                    lateral_uncertainty_m=(1.,2.))
        np.testing.assert_allclose(result['per_vehicle'][0]['issue_extents_m'][2:4],[5.,6.])

    def test_release_uses_observation_time_and_immediate_expansion(self):
        for step in (.1,.25):
            smoother=LateralSmoother()
            smoother.update(0.,np.full((2,2),4.),'CT',1.,.75)
            for stamp in np.arange(step,1.001,step):
                result=smoother.update(float(stamp),np.zeros((2,2)),'CT',1.,.75)
            np.testing.assert_allclose(result,4*np.exp(-1.),atol=1e-12)
            expanded=smoother.update(1.1,np.full((2,2),8.),'CT',1.,.75)
            np.testing.assert_array_equal(expanded,8.)
            paused=smoother.update(1.1,np.full((2,2),8.),'CT',1.,.75)
            np.testing.assert_array_equal(paused,expanded)

    def test_release_resets_on_seek_model_change_or_gap(self):
        for stamp,key in ((.5,'CA'),(1.1,'CT'),(2.,'CA')):
            smoother=LateralSmoother()
            smoother.update(1.,np.full((2,2),8.),'CA',1.,.75)
            result=smoother.update(stamp,np.zeros((2,2)),key,1.,.75)
            np.testing.assert_array_equal(result,0.)

    def test_smoothed_geometry_contains_raw_and_does_not_delay_analytic_entry(self):
        smoother=LateralSmoother()
        # Establish lateral margin while turning, then continue straight.
        turn=[state(acceleration=(0,10,0)),state((40,7,0))]
        directional_envelope(turn,np.linspace(0,2,41),'CA',[4]*3,lateral_s=1.,
            lateral_release_s=1.,smoother=smoother,issue_time_s=1.)
        straight=[state(),state((20,6,0),(0,0,0))]
        result=directional_envelope(straight,np.linspace(0,2,41),'CA',[4]*3,lateral_s=1.,
            lateral_release_s=1.,smoother=smoother,issue_time_s=1.1)
        self.assertTrue(result['lateral_smoothing_active'])
        vehicle=result['per_vehicle'][0]
        self.assertGreater(vehicle['issue_extents_m'][2],vehicle['raw_issue_extents_m'][2])
        for layer in vehicle['layers']:
            self.assertGreaterEqual(layer['issue_extents_m'][2],4*layer['outer_fraction'])
        if result['raw_first_entry_s'] is not None:
            self.assertIsNotNone(result['first_entry_s'])
            self.assertLessEqual(result['first_entry_s'],result['raw_first_entry_s']+1e-8)

    def test_retention_does_not_invent_orientation_when_stationary(self):
        smoother=LateralSmoother()
        directional_envelope([state(acceleration=(0,10,0)),state((40,0,0))],[0.,2.],
            'CA',[4]*3,lateral_s=1.,lateral_release_s=1.,smoother=smoother,issue_time_s=1.)
        stopped=directional_envelope([state(velocity=(0,0,0)),state((40,0,0))],[0.,2.],
            'CA',[4]*3,lateral_s=1.,lateral_release_s=1.,smoother=smoother,issue_time_s=1.1)
        self.assertTrue(stopped['per_vehicle'][0]['isotropic_fallback'])
        np.testing.assert_allclose(stopped['per_vehicle'][0]['issue_extents_m'],4.)

    def test_speed_extends_front_more_than_rear(self):
        shapes=[]
        for speed in (10.,20.):
            result=directional_envelope([state(velocity=(speed,0,0)),state((50,0,0))],
                                        [0.,2.],'CV',[4.,4.,4.])
            shapes.append(result['per_vehicle'][0]['issue_extents_m'])
        np.testing.assert_allclose(shapes[0],[9.,5.,4.,4.,4.,4.])
        np.testing.assert_allclose(shapes[1],[14.,6.,4.,4.,4.,4.])

    def test_intruder_velocity_does_not_shape_own_boundary(self):
        own=state();extents=[]
        for intruder in (state((30,0,0),(20,0,0)),state((30,0,0),(0,30,0))):
            extents.append(directional_envelope([own,intruder],[0.,2.],'CV',[4]*3)
                           ['per_vehicle'][0]['issue_extents_m'])
        np.testing.assert_array_equal(*extents)

    def test_turn_expands_toward_predicted_turn_side(self):
        for sign in (-1.,1.):
            own=state(acceleration=(0,sign*10,0))
            e=directional_envelope([own,state((50,0,0))],[0.,2.],'CT',[4]*3)['per_vehicle'][0]['issue_extents_m']
            self.assertGreater(e[2] if sign>0 else e[3],4.)
            self.assertEqual(e[3] if sign>0 else e[2],4.)
            headings=geometry(own,[0.,1.],'CT',np.array([4]*3),.5,.1,0.,.5)[1]
            self.assertAlmostEqual(headings[1],sign*.5)

    def test_retains_base_margin_and_nested_radial_layers(self):
        result=directional_envelope([state(acceleration=(0,10,0)),state((5,1,0))],
                                    np.linspace(0,2,41),'CT',[4,3,2])
        e=np.array(result['per_vehicle'][0]['issue_extents_m'])
        self.assertTrue(np.all(e>=np.array([4,4,3,3,2,2])))
        vehicle=result['per_vehicle'][0]
        for layer,fraction in zip(vehicle['layers'],(.25,.5,1.)):
            np.testing.assert_allclose(layer['issue_extents_m'],e*fraction)
        durations=[layer['breach_duration_s'] for layer in vehicle['layers']]
        self.assertEqual(durations,sorted(durations))
        self.assertAlmostEqual(sum(layer['region_duration_s'] for layer in vehicle['layers']),durations[-1])

    def test_rotation_translation_and_pair_swap_invariance(self):
        states=[state(acceleration=(0,10,0)),state((20,5,1),(10,5,0))]
        t=np.linspace(0,2,41)
        original=directional_envelope(states,t,'CT',[4]*3)
        angle=1.2;c=np.cos(angle);s=np.sin(angle);rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        moved=[(rotation@p+np.array([100,-30,10]),rotation@v,rotation@a) for p,v,a in states]
        transformed=directional_envelope(moved,t,'CT',[4]*3)
        swapped=directional_envelope(states[::-1],t,'CT',[4]*3)
        self.assertAlmostEqual(original['minimum_normalized_clearance'],transformed['minimum_normalized_clearance'])
        self.assertAlmostEqual(original['minimum_normalized_clearance'],swapped['minimum_normalized_clearance'])
        for a,b in zip(original['per_vehicle'],transformed['per_vehicle']):
            np.testing.assert_allclose(a['issue_extents_m'],b['issue_extents_m'],atol=1e-12)

    def test_zero_allowance_reduces_to_original_cv_base_ellipsoid(self):
        states=[state(),state((20,2,0),(10,0,0))]
        offsets=np.linspace(0,2,41)
        a=directional_envelope(states,offsets,'CV',[4,3,2],forward_s=0,rear_s=0)
        b=heading_envelope(states,offsets,'CV',[4,3,2],0.)
        self.assertAlmostEqual(a['minimum_normalized_clearance'],b['minimum_normalized_clearance'])
        self.assertAlmostEqual(a['first_entry_s'],b['first_entry_s'])

    def test_stationary_fallback_and_vertical_growth(self):
        shapes=geometry(state(velocity=(0,0,2)),[0.,1.],'CV',np.array([4]*3),.5,.1,0.,.5)
        np.testing.assert_allclose(shapes[2],5.)
        self.assertTrue(shapes[3].all())
        e=geometry(state(velocity=(20,0,2)),[0.,1.],'CV',np.array([4]*3),.5,.1,0.,.5)[2]
        self.assertEqual(e[0,4],5.);self.assertEqual(e[0,5],4.)

    def test_analytic_head_on_entry_and_region_order(self):
        states=[state(velocity=(0,0,0)),state((20,0,0),(-20,0,0))]
        result=directional_envelope(states,np.linspace(0,2,41),'CV',[4]*3)
        self.assertAlmostEqual(result['first_entry_s'],.3,places=8)
        layers=result['per_vehicle'][1]['layers']
        entries=[layer['first_entry_s'] for layer in layers]
        self.assertEqual(entries,sorted(entries,reverse=True))

    def test_curved_checks_converge_with_prediction_step(self):
        states=[state(acceleration=(0,10,0)),state((18,5,0),(5,0,0))]
        results=[directional_envelope(states,np.linspace(0,2,n),'CT',[4]*3) for n in (41,81,161)]
        clearances=[r['minimum_normalized_clearance'] for r in results]
        self.assertLess(abs(clearances[0]-clearances[-1]),.003)
        entries=[r['first_entry_s'] for r in results]
        if entries[-1] is not None:
            self.assertIsNotNone(entries[0]);self.assertLess(abs(entries[0]-entries[-1]),.01)

    def test_invalid_settings_rejected_and_legacy_dispatch_preserved(self):
        states=[state(),state((30,0,0))]
        for kwargs in (dict(rear_s=1),dict(forward_s=-1),dict(heading_speed_floor=0)):
            with self.assertRaises(ValueError):
                directional_envelope(states,[0.,2.],'CV',[4]*3,**kwargs)
        settings=dict(pair_axes_m=[4]*3,response_s=.5,uncertainty_growth_mps=0.,
                      heading_speed_floor_mps=.5,layer_fractions=[.25,.5,1.])
        result=selected_envelope(states,[0.,2.],'CV',settings)
        self.assertEqual(result['model'],'symmetric')


if __name__=='__main__':unittest.main()
