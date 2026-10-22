"""Analytic/numerical checks for standard IMM interaction and causal replay."""
from pathlib import Path
from dataclasses import asdict
import json
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from imm_predictor import (IMM, IMMSettings, RecordedIMM, combine, motion,
                            transition_matrix, correct, process_noise)


class IMMTests(unittest.TestCase):
    def test_continuous_markov_transitions_normalise_and_compose(self):
        settings=IMMSettings()
        a=transition_matrix(.04,settings);b=transition_matrix(.08,settings)
        np.testing.assert_allclose(a@b,transition_matrix(.12,settings),atol=1e-15)
        np.testing.assert_allclose(a.sum(axis=1),1.)
        np.testing.assert_array_equal(transition_matrix(0.,settings),np.eye(3))
        self.assertTrue(np.all(a>=0))

    def test_between_model_disagreement_increases_combined_covariance(self):
        mean,covariance=combine(np.array([[0.,0.],[10.,0.]]),
                               np.array([np.eye(2),np.eye(2)]),np.array([.5,.5]))
        np.testing.assert_array_equal(mean,[5.,0.])
        np.testing.assert_array_equal(covariance,[[26.,0.],[0.,1.]])

    def test_motion_jacobians_against_finite_differences(self):
        for model in ('CV','CA','CT'):
            for omega in (0.,1e-8,.4,-.4):
                state=np.array([5.,-3.,4.,10.,2.,1.,.5,2.,.1,omega])
                _,jacobian=motion(state,.7,model)
                for column in range(10):
                    delta=np.zeros(10);delta[column]=1e-5
                    numeric=(motion(state+delta,.7,model)[0]-motion(state-delta,.7,model)[0])/2e-5
                    np.testing.assert_allclose(jacobian[:,column],numeric,atol=2e-9)

    def test_analytic_ct_circle_and_zero_rate(self):
        state=np.array([0.,0.,3.,10.,0.,2.,0.,0.,0.,.5])
        result,_=motion(state,2.,'CT')
        np.testing.assert_allclose(result[:3],[20*np.sin(1.),20*(1-np.cos(1.)),7.],atol=1e-12)
        state[9]=0.
        np.testing.assert_allclose(motion(state,2.,'CT')[0][:6],motion(state,2.,'CV')[0][:6])

    def test_gaussian_likelihood_penalises_residual_and_diffuse_fit(self):
        settings=IMMSettings();x=np.zeros(10);p=np.eye(10)
        _,_,good=correct(x,p,np.zeros(3),settings)
        _,_,bad=correct(x,p,np.array([10.,0.,0.]),settings)
        _,_,diffuse=correct(x,p*100,np.zeros(3),settings)
        self.assertGreater(good,bad);self.assertGreater(good,diffuse)

    def test_process_covariances_positive_semidefinite(self):
        for model in ('CV','CA','CT'):
            for dt in (.01,.05,2.):
                q=process_noise(dt,model,IMMSettings())
                np.testing.assert_allclose(q,q.T,atol=1e-15)
                self.assertGreaterEqual(np.linalg.eigvalsh(q).min(),-1e-12)

    def test_persistent_turn_updates_probabilities_and_covariance(self):
        omega=.4;speed=10.
        initial=(np.zeros(3),np.array([speed,0.,0.]),np.array([0.,speed*omega,0.]))
        imm=IMM(initial,0.)
        for stamp in np.arange(.05,10.01,.05):
            imm.observe(stamp,np.array([speed*np.sin(omega*stamp)/omega,
                                       speed*(1-np.cos(omega*stamp))/omega,0.]))
            self.assertAlmostEqual(imm.weights.sum(),1.)
            self.assertTrue(np.isfinite(imm.weights).all())
            self.assertTrue(np.all(imm.weights>=0))
        self.assertGreater(imm.weights[2],imm.weights[0])
        forecast,covariance,_=imm.forecast([0.,1.,2.])
        self.assertTrue(np.isfinite(forecast).all())
        for p in covariance:
            np.testing.assert_allclose(p,p.T,atol=1e-10)
            self.assertGreaterEqual(np.linalg.eigvalsh(p).min(),-1e-10)

    def test_forecast_does_not_mutate_filter(self):
        imm=IMM((np.zeros(3),np.array([10.,0.,0.]),np.zeros(3)),0.)
        before=[imm.means.copy(),imm.covariances.copy(),imm.weights.copy()]
        first=imm.forecast([.5,1.,2.])[0]
        imm.forecast([5.])
        np.testing.assert_array_equal(first,imm.forecast([.5,1.,2.])[0])
        for old,new in zip(before,[imm.means,imm.covariances,imm.weights]):
            np.testing.assert_array_equal(old,new)

    def test_unannounced_straight_to_turn_changes_model_preference(self):
        imm=IMM((np.zeros(3),np.array([10.,0.,0.]),np.zeros(3)),0.)
        for stamp in np.arange(.05,8.01,.05):
            imm.observe(stamp,np.array([10*stamp,0.,0.]))
        straight_weights=imm.weights.copy()
        for stamp in np.arange(8.05,20.01,.05):
            tau=stamp-8.
            imm.observe(stamp,np.array([80+20*np.sin(.5*tau),20*(1-np.cos(.5*tau)),0.]))
        self.assertGreater(straight_weights[0],straight_weights[2])
        self.assertGreater(imm.weights[2],imm.weights[0])

    def test_forecast_low_switch_rate_circle_limit_and_step_convergence(self):
        state=(np.zeros(3),np.array([10.,0.,0.]),np.array([0.,4.,0.]))
        imm=IMM(state,0.,IMMSettings(switch_rate_per_s=1e-10))
        imm.weights=np.array([0.,0.,1.])
        expected=[25*np.sin(.8),25*(1-np.cos(.8)),0.]
        np.testing.assert_allclose(imm.forecast([2.])[0][0],expected,atol=1e-7)
        forecasts=[]
        for step in (.05,.025):
            candidate=IMM(state,0.,IMMSettings(forecast_step_s=step))
            candidate.weights=np.array([.1,.1,.8])
            forecasts.append(candidate.forecast([2.])[0][0])
        self.assertLess(np.linalg.norm(forecasts[0]-forecasts[1]),.05)

    def test_editable_settings_match_documented_defaults(self):
        path=Path(__file__).resolve().parents[1]/'simulation/replay/imm_baseline.json'
        self.assertEqual(json.loads(path.read_text()),asdict(IMMSettings()))

    def test_gap_and_seek_reset_and_rebuild_reproducibly(self):
        t=np.r_[np.arange(0.,2.01,.05),np.arange(3.,5.01,.05)]
        positions=np.column_stack((10*t,0*t,0*t))
        replay=RecordedIMM(t,positions)
        first=replay.advance(1.).forecast([1.])[0]
        self.assertIsNone(replay.advance(2.5))
        self.assertIsNone(replay.advance(3.1))
        self.assertIsNotNone(replay.advance(4.))
        self.assertEqual(replay.resets,1)
        np.testing.assert_array_equal(first,replay.advance(1.).forecast([1.])[0])
        self.assertEqual(replay.resets,2)

    def test_future_observations_cannot_affect_probability_or_forecast(self):
        t=np.arange(0.,3.01,.05);p=np.column_stack((10*t,0*t,0*t))
        changed=p.copy();changed[t>1.]=1e8
        a=RecordedIMM(t,p).advance(1.);b=RecordedIMM(t,changed).advance(1.)
        np.testing.assert_allclose(a.weights,b.weights,rtol=0,atol=1e-12)
        np.testing.assert_allclose(a.forecast([.5,2.])[0],b.forecast([.5,2.])[0],rtol=0,atol=1e-10)

    def test_invalid_parameters_and_observations_rejected(self):
        for value in (0.,-1.,float('nan')):
            with self.assertRaises(ValueError):IMMSettings(measurement_std_m=value)
        imm=IMM((np.zeros(3),np.ones(3),np.zeros(3)),1.)
        for stamp in (1.,0.,float('nan')):
            with self.assertRaises(ValueError):imm.observe(stamp,np.zeros(3))
        with self.assertRaises(ValueError):imm.forecast([-1.])


if __name__=='__main__':unittest.main()
