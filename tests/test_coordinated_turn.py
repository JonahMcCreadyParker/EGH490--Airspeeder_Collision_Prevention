"""Analytic CT checks, separate from flight-performance claims."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from risk_baseline import predict, coordinated_turn_rate, state_from_history, pair_risk


class CoordinatedTurnTests(unittest.TestCase):
    def test_exact_circle_both_directions_and_vertical_cv(self):
        t=np.array([0.,.5,1.,1.5,2.])
        for omega in (-.6,.6):
            p=np.array([30.,-20.,5.]);v=np.array([10.,0.,2.])
            state=(p,v,np.array([0.,10*omega,99.]))
            expected=p+np.column_stack((10*np.sin(omega*t)/omega,
                                       10*(1-np.cos(omega*t))/omega,2*t))
            np.testing.assert_allclose(predict(state,t,'CT'),expected,atol=1e-12)
            self.assertAlmostEqual(coordinated_turn_rate(state),omega)

    def test_rotation_translation_invariance(self):
        angle=1.1
        rotation=np.array([[np.cos(angle),-np.sin(angle),0],
                           [np.sin(angle),np.cos(angle),0],[0,0,1]])
        state=(np.array([1.,2.,3.]),np.array([8.,4.,1.]),np.array([-2.,4.,7.]))
        shift=np.array([100.,-80.,5.]);t=[0.,1.,2.]
        transformed=(rotation@state[0]+shift,rotation@state[1],rotation@state[2])
        np.testing.assert_allclose(predict(transformed,t,'CT'),
                                   predict(state,t,'CT')@rotation.T+shift,atol=1e-12)

    def test_straight_tangential_and_tiny_turn_limits(self):
        p=np.zeros(3);v=np.array([10.,0.,1.]);t=[0.,1.,2.]
        for lateral in (0.,1e-14):
            state=(p,v,np.array([30.,lateral,50.]))
            np.testing.assert_allclose(predict(state,t,'CT'),predict(state,t,'CV'),atol=1e-12)

    def test_stationary_and_low_speed_cv_fallback(self):
        for speed in (0.,.49):
            state=(np.zeros(3),np.array([speed,0.,2.]),np.array([50.,100.,70.]))
            self.assertEqual(coordinated_turn_rate(state),0.)
            np.testing.assert_array_equal(predict(state,[0.,1.,2.],'CT'),predict(state,[0.,1.,2.],'CV'))

    def test_ct_beats_cv_ca_for_ideal_steady_turn(self):
        state=(np.zeros(3),np.array([10.,0.,0.]),np.array([0.,6.,0.]))
        actual=np.array([10*np.sin(1.2)/.6,10*(1-np.cos(1.2))/.6,0.])
        errors={model:np.linalg.norm(predict(state,[2.],model)[0]-actual) for model in ('CV','CA','CT')}
        self.assertLess(errors['CT'],1e-12)
        self.assertGreater(errors['CV'],1.)
        self.assertGreater(errors['CA'],1.)

    def test_causal_fit_does_not_read_future(self):
        t=np.arange(0.,2.01,.05)
        p=np.column_stack((20*np.sin(.5*t),20*(1-np.cos(.5*t)),t))
        state=state_from_history(t,p,1.)
        before=predict(state,[.5,1.,2.],'CT')
        p[t>1.]=1e8
        np.testing.assert_array_equal(before,predict(state_from_history(t,p,1.),[.5,1.,2.],'CT'))

    def test_curved_path_crossing_and_step_convergence(self):
        moving=(np.zeros(3),np.array([10.,0.,0.]),np.array([0.,6.,0.]))
        target=predict(moving,[1.],'CT')[0]
        stationary=(target,np.zeros(3),np.zeros(3))
        entries=[]
        for count in (41,81,161):
            risk=pair_risk([moving,stationary],np.linspace(0.,2.,count),'CT',.2,0.)
            self.assertIsNotNone(risk['fixed']['first_entry_s'])
            entries.append(risk['fixed']['first_entry_s'])
            self.assertIn('cv_cpa',risk)
        self.assertLess(abs(entries[-1]-entries[0]),.002)


if __name__=='__main__':unittest.main()
