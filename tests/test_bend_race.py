"""Race geometry and pacing invariants; these do not simulate flight."""
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from bend_race_geometry import desired_gap, follower_rate, offset_route
from bend_lap_geometry import Trajectory, load_lap, smooth_guide_lap
from bend_waypoint_acceptance import planned_passages


class RaceTests(unittest.TestCase):
    def test_gap_and_derivative_bounds(self):
        for i in range(1201):
            t=i/10
            gap, derivative=desired_gap(t)
            self.assertGreaterEqual(gap,6); self.assertLessEqual(gap,22)
            numerical=(desired_gap(t+0.001)[0]-desired_gap(t-0.001)[0])/0.002
            self.assertAlmostEqual(derivative,numerical,places=6)

    def test_pacing_closes_and_opens_gap_without_overspeed(self):
        self.assertGreater(follower_rate(0.6,0.1,20,15,20,0),0.6)
        self.assertLess(follower_rate(0.6,0.1,20,15,-20,0),0.6)
        rate=1
        for i in range(100):
            updated=follower_rate(rate,0.05,25,100,100,0)
            self.assertTrue(0 <= updated <= 1)
            self.assertLessEqual(abs(updated-rate),0.007500001)
            rate=updated

    def test_measured_distance_cap_reduces_closing_near_six_metres(self):
        far=follower_rate(0.8,0.1,20,15,10,-1,30,3)
        near=follower_rate(0.8,0.1,20,15,10,-1,6,3)
        self.assertGreater(far,near)

    def test_invalid_settings(self):
        for args in ((14,12,60),(14,8,0),(math.nan,8,60)):
            with self.assertRaises(ValueError): desired_gap(0,*args)
        with self.assertRaises(ValueError): offset_route([(0,0,25),(100,0,25)],2)

    def test_offset_preserves_endpoints_height_and_waypoint_margin(self):
        raw=load_lap(Path(__file__).resolve().parents[1]/'simulation/routes/bend_lap_path_raw.csv')
        centre=[(x,y,25) for x,y in smooth_guide_lap(raw)]
        shifted=offset_route(centre)
        self.assertEqual(centre[0],shifted[0]);self.assertEqual(centre[-1],shifted[-1])
        self.assertLessEqual(max(math.dist(a,b) for a,b in zip(centre,shifted)),1.000001)
        self.assertTrue(all(p[2]==25 for p in shifted))
        plan=Trajectory(shifted,25,1.75,3.5)
        passages=planned_passages([(x,y,25) for x,y,z in raw],plan)
        self.assertLess(max(d for d,s in passages),1.25)
        self.assertGreater(min(plan.speeds[120:-120]),0)


if __name__=='__main__': unittest.main()
