"""Independent analytic encounters and causal replay checks; no flight claims."""
import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from risk_baseline import state_from_history, predict, observed_at, pair_risk, envelope_metrics, heading_envelope


class RiskBaselineTests(unittest.TestCase):
    def encounter(self):
        return [(np.array([0.,0,0]),np.array([1.,0,0]),np.zeros(3)),
                (np.array([10.,0,0]),np.array([-1.,0,0]),np.zeros(3))]

    def test_heading_head_on_entry(self):
        result = heading_envelope(self.encounter(),np.linspace(0,4,81),'CV',(2,2,2),1.)
        self.assertAlmostEqual(result['first_entry_s'],3.)
        for vehicle in result['per_vehicle']:
            np.testing.assert_allclose(vehicle['issue_semi_axes_m'],[4,2,2])
            self.assertAlmostEqual(vehicle['breach_duration_s'],1.)
            self.assertFalse(vehicle['isotropic_fallback'])

    def test_nested_layer_entry_times_and_disjoint_region_durations(self):
        result = heading_envelope(self.encounter(),np.linspace(0,6,61),'CV',
                                  (4,4,4),0.,layer_fractions=(0.25,0.5,1.))
        for vehicle in result['per_vehicle']:
            self.assertIsNone(vehicle['current_layer'])
            for layer,entry,axis in zip(vehicle['layers'],(4.5,4.,3.),(1.,2.,4.)):
                self.assertAlmostEqual(layer['first_entry_s'],entry)
                self.assertAlmostEqual(layer['region_duration_s'],1.)
                np.testing.assert_allclose(layer['issue_semi_axes_m'],[axis]*3)
            self.assertAlmostEqual(sum(l['region_duration_s'] for l in vehicle['layers']),
                                   vehicle['breach_duration_s'])

    def test_adjusting_layers_keeps_outer_envelope_and_predictions_unchanged(self):
        states = self.encounter()
        states[1] = (np.array([2.2,0,0]),states[1][1],states[1][2])
        kwargs = dict(states=states,offsets=[0.,1.],model='CV',pair_axes=(4,3,2),response_s=0.)
        a = heading_envelope(**kwargs,layer_fractions=(0.25,0.5,1.))
        b = heading_envelope(**kwargs,layer_fractions=(0.3,0.6,1.))
        self.assertEqual(a['per_vehicle'][0]['current_layer'],3)
        self.assertEqual(b['per_vehicle'][0]['current_layer'],2)
        for old,new in zip(a['per_vehicle'],b['per_vehicle']):
            self.assertEqual(old['issue_semi_axes_m'],new['issue_semi_axes_m'])
            self.assertEqual(old['first_entry_s'],new['first_entry_s'])
            self.assertEqual(old['minimum_normalized_clearance'],new['minimum_normalized_clearance'])

    def test_layer_boundaries_must_be_ordered_inside_full_envelope(self):
        for fractions in ((0.5,0.25,1.),(0,0.5,1.),(0.5,0.5,1.),
                          (0.25,0.5,0.9),(0.25,float('nan'),1.),(0.25,0.5)):
            with self.assertRaises(ValueError):
                heading_envelope(self.encounter(),[0.,2.],'CV',(4,4,4),0.,
                                 layer_fractions=fractions)

    def test_heading_sphere_reduction_and_pair_swap(self):
        states = self.encounter()
        offsets = np.linspace(0,4,81)
        result = heading_envelope(states,offsets,'CV',(2,2,2),0.)
        fixed = pair_risk(states,offsets,'CV',2.,0.)['fixed']
        self.assertAlmostEqual(result['first_entry_s'],fixed['first_entry_s'])
        self.assertAlmostEqual(result['minimum_normalized_clearance'],
                               fixed['minimum_clearance_m']/2.)
        swapped = heading_envelope(states[::-1],offsets,'CV',(2,2,2),0.)
        self.assertAlmostEqual(swapped['first_entry_s'],result['first_entry_s'])

    def test_heading_rotation_invariance(self):
        states = self.encounter()
        angle = 0.73
        c,s = np.cos(angle),np.sin(angle)
        rotation = np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        rotated = [tuple(rotation@x for x in state) for state in states]
        a = heading_envelope(states,[0.,4.],'CV',(2,1,3),1.)
        b = heading_envelope(rotated,[0.,4.],'CV',(2,1,3),1.)
        self.assertAlmostEqual(a['first_entry_s'],b['first_entry_s'])
        self.assertAlmostEqual(a['minimum_normalized_clearance'],b['minimum_normalized_clearance'])

    def test_heading_lateral_crossing_inflates_lateral_axis(self):
        states = [(np.zeros(3),np.array([1.,0,0]),np.zeros(3)),
                  (np.array([0.,10,0]),np.array([1.,-2,0]),np.zeros(3))]
        result = heading_envelope(states,np.linspace(0,4,81),'CV',(2,2,2),1.)
        first = result['per_vehicle'][0]
        np.testing.assert_allclose(first['issue_semi_axes_m'],[2,4,2])
        self.assertAlmostEqual(first['first_entry_s'],3.)

    def test_heading_stationary_fallback_and_invalid_parameters(self):
        states = self.encounter()
        states[0] = (states[0][0],np.zeros(3),np.zeros(3))
        result = heading_envelope(states,[0.,2.],'CV',(2,1,3),1.)
        self.assertTrue(result['per_vehicle'][0]['isotropic_fallback'])
        np.testing.assert_allclose(result['per_vehicle'][0]['issue_semi_axes_m'],[4,4,4])
        for axes in ((0,1,1),(1,np.nan,1),(1,1)):
            with self.assertRaises(ValueError):
                heading_envelope(states,[0.,2.],'CV',axes,1.)
        with self.assertRaises(ValueError):
            heading_envelope(states,[0.,0.],'CV',(1,1,1),1.)

    def test_ca_entry_converges_to_analytic_accelerating_encounter(self):
        # Stationary ownship; intruder follows x=10-t^2. Radius 2 is
        # first entered at sqrt(8), independently of discretisation.
        states = [(np.zeros(3),np.zeros(3),np.zeros(3)),
                  (np.array([10.,0,0]),np.zeros(3),np.array([-2.,0,0]))]
        errors = []
        for step in (0.1,0.05,0.025):
            result = heading_envelope(states,np.linspace(0,3,round(3/step)+1),
                                      'CA',(2,2,2),0.)
            errors.append(abs(result['first_entry_s']-np.sqrt(8)))
        self.assertLess(errors[-1],errors[0])
        self.assertLess(errors[-1],0.0001)

    def test_causal_fit_and_predictor_errors(self):
        t = np.arange(0,3.01,0.05)
        p = np.column_stack((t*t,3*t,0*t))
        state = state_from_history(t,p,1.)
        changed = p.copy()
        changed[t > 1.] += 10000
        for a,b in zip(state,state_from_history(t,changed,1.)):
            np.testing.assert_allclose(a,b)
        truth = observed_at(t,p,[2.])
        np.testing.assert_allclose(predict(state,[1.],'CA'),truth,atol=1e-10)
        self.assertAlmostEqual(np.linalg.norm(predict(state,[1.],'CV')-truth),1.)

    def test_no_extrapolation_or_gap_bridging(self):
        t = np.array([0.,0.1,1.,1.1])
        p = np.zeros((4,3))
        self.assertIsNone(observed_at(t,p,[2.]))
        self.assertIsNone(observed_at(t,p,[0.5]))
        self.assertIsNone(state_from_history(t,p,1.1))

    def test_swept_crossing_entry_and_duration(self):
        # Pass right through between samples: entry at .4, exit at .6.
        result = envelope_metrics([0.,1.],np.array([[-10.,0,0],[10.,0,0]]),[2.,2.])
        self.assertAlmostEqual(result['first_entry_s'],0.4)
        self.assertAlmostEqual(result['breach_duration_s'],0.2)
        self.assertAlmostEqual(result['minimum_clearance_m'],-2.)

    def test_vertical_clearance_and_tangency(self):
        relative = np.array([[-10.,0,3.],[10.,0,3.]])
        self.assertIsNone(envelope_metrics([0.,1.],relative,[2.,2.])['first_entry_s'])
        result = envelope_metrics([0.,1.],relative,[3.,3.])
        self.assertAlmostEqual(result['first_entry_s'],0.5)
        self.assertEqual(result['breach_duration_s'],0.)

    def test_closing_inflation_symmetry_and_divergence(self):
        a = (np.array([0.,0,0]),np.array([1.,0,0]),np.zeros(3))
        b = (np.array([10.,0,0]),np.array([-1.,0,0]),np.zeros(3))
        offsets = np.linspace(0,4,81)
        risk = pair_risk([a,b],offsets,'CV',2.,1.)
        self.assertEqual(risk,pair_risk([b,a],offsets,'CV',2.,1.))
        self.assertAlmostEqual(risk['fixed']['first_entry_s'],4.)
        self.assertAlmostEqual(risk['dynamic']['first_entry_s'],3.)
        a = (a[0],-a[1],a[2])
        b = (b[0],-b[1],b[2])
        risk = pair_risk([a,b],offsets,'CV',2.,1.)
        self.assertEqual(risk['closing_speed_mps'],0.)
        self.assertIsNone(risk['dynamic']['first_entry_s'])


if __name__ == '__main__':
    unittest.main()
