"""Future observations score forecasts; they never alter issued predictions."""
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from live_prediction_errors import LivePredictionErrors


class ErrorScoringTests(unittest.TestCase):
    def test_acceleration_errors_and_future_only_matching(self):
        tracker=LivePredictionErrors()
        state=(np.array([1.,0,0]),np.array([2.,0,0]),np.array([2.,0,0]))
        tracker.issue(1.,[state,state])
        self.assertEqual(tracker.report(),[])
        for t in np.arange(1.,3.01,.05):
            for vehicle in (0,1):tracker.observe(vehicle,float(t),(float(t*t),0.,0.))
        rows=tracker.report()
        self.assertEqual(len(rows),24)
        for row in rows:
            expected=0. if row['model']=='CA' else row['horizon_s']**2
            self.assertAlmostEqual(row['rmse_m'],expected,places=8)
            self.assertEqual(row['count'],1)
        tracker.issue(1.,[state,state])
        self.assertTrue(all(row['count']==1 for row in tracker.report()))

    def test_missing_future_bracket_is_not_scored(self):
        tracker=LivePredictionErrors()
        state=(np.zeros(3),np.zeros(3),np.zeros(3))
        tracker.issue(1.,[state,state])
        for t in (1.,3.1):
            tracker.observe(0,t,(0.,0.,0.))
        self.assertEqual(tracker.report(),[])
        self.assertGreater(tracker.dropped,0)


if __name__=='__main__':unittest.main()
