import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from bend_lap_geometry import (WorldFrame, LocalFrame, Trajectory, load_lap, rounded_lap,
                               smooth_guide_lap, _NaturalSpline, scaled_acceleration)
from bend_waypoint_acceptance import WaypointMonitor, planned_passages, closest_segment


class GuideTrajectoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.raw = load_lap(ROOT/"simulation/routes/bend_lap_path_raw.csv")
        cls.curve = smooth_guide_lap(cls.raw)
        cls.plan = Trajectory([(x,y,25.) for x,y in cls.curve],25.,1.75,3.5)

    def test_centres_and_distinct_closure(self):
        centres = [(x,y,25.) for x,y,_ in self.raw]
        passages = planned_passages(centres,self.plan)
        self.assertEqual(len(passages),len(self.raw))
        self.assertLess(max(d for d,s in passages),1e-6)
        self.assertEqual(passages[0][1],0)
        self.assertEqual(passages[-1][1],self.plan.distance[-1])
        self.assertTrue(all(a[1]<b[1] for a,b in zip(passages,passages[1:])))

    def test_curve_inside_local_raw_corridor(self):
        # Each emitted interval follows its raw segment in route order.
        segment=0
        for point in self.curve:
            while segment < len(self.raw)-2 and math.dist(point,self.raw[segment+1][:2])<1e-7:
                segment+=1
            d,_=closest_segment(point,self.raw[segment][:2],self.raw[segment+1][:2])
            self.assertLessEqual(d,3.+1e-7)

    def test_continuous_first_and_second_derivatives(self):
        s=_NaturalSpline([0.,2.,5.,9.],[(0.,0.),(1.,2.),(4.,1.),(7.,3.)])
        for i in range(len(s.coefficients)-1):
            h0=s.knots[i+1]-s.knots[i];h1=s.knots[i+2]-s.knots[i+1]
            for j in range(2):
                a,b,c,d=s.coefficients[i][j];e,f,g,h=s.coefficients[i+1][j]
                self.assertAlmostEqual(a+b+c+d,h)
                self.assertAlmostEqual((3*a+2*b+c)/h0,g/h1)
                self.assertAlmostEqual((6*a+2*b)/h0**2,2*f/h1**2)

    def test_speed_limits_and_no_interior_stops(self):
        p=self.plan
        self.assertEqual(p.speeds[0],0.)
        self.assertEqual(p.speeds[-1],0.)
        self.assertGreater(min(p.speeds[1:-1]),0.)
        self.assertLessEqual(max(p.speeds),25.)
        for i in range(len(p.points)-1):
            self.assertLessEqual(abs(p.speeds[i+1]**2-p.speeds[i]**2),3.5*(p.distance[i+1]-p.distance[i])+1e-7)
        for i in range(1,len(p.points)-1):
            a,b,c=p.points[i-1:i+2]
            u=[b[j]-a[j] for j in range(2)];v=[c[j]-b[j] for j in range(2)]
            k=2*abs(u[0]*v[1]-u[1]*v[0])/(math.hypot(*u)*math.hypot(*v)*math.dist(a[:2],c[:2]))
            self.assertLessEqual(p.speeds[i]**2*k,3.5+1e-7)

    def test_planned_improvement_against_original(self):
        baseline=Trajectory([(x,y,25.) for x,y in rounded_lap(self.raw)],25.,2.,3.5)
        variation=lambda p:sum(abs(b-a) for a,b in zip(p.speeds,p.speeds[1:]))
        self.assertLess(self.plan.duration,baseline.duration)
        self.assertLess(variation(self.plan),variation(baseline))

    def test_geographic_conversion_preserved(self):
        world=WorldFrame.from_sdf(ROOT/"simulation/worlds/bend_px4.sdf")
        frame=LocalFrame(world,-35.308,139.511,4.6)
        for p in [(0.,0.,25.),(-457.378,-47.9825,25.),(400.,700.,25.)]:
            self.assertLess(math.dist(p,frame.from_ned(frame.to_ned(p))),1e-5)

    def test_acceleration_feedforward_straight_and_scaling(self):
        p=Trajectory([(0.,0.,0.),(100.,0.,0.)],10.,2.,3.5)
        self.assertAlmostEqual(p.acceleration_at(1.)[0],2.)
        self.assertAlmostEqual(scaled_acceleration(p,1.,.5)[0],.5)
        self.assertEqual(p.acceleration_at(p.duration),(0.,0.,0.))
        self.assertLessEqual(math.hypot(*scaled_acceleration(p,3.,1.,limit_mps2=1.)),1.+1e-9)
        for t in range(math.ceil(self.plan.duration)):
            self.assertTrue(all(math.isfinite(a) for a in self.plan.acceleration_at(t)))

    def test_invalid_trajectory_inputs(self):
        for value in [math.nan, math.inf, -1., 0.]:
            with self.assertRaises(ValueError):Trajectory([(0.,0.,0.),(1.,0.,0.)],maximum_speed=value)
        with self.assertRaises(ValueError):Trajectory([(0.,0.,0.),(math.nan,0.,0.)])

    def test_invalid_curve_configuration(self):
        for value in [0.,-1.,math.nan,math.inf]:
            with self.assertRaises(ValueError):smooth_guide_lap(self.raw,corridor_m=value)
            with self.assertRaises(ValueError):smooth_guide_lap(self.raw,spacing_m=value)


class PassageTests(unittest.TestCase):
    def monitor(self,centres=None,stations=None):
        centres=centres or [(0.,0.,25.),(10.,0.,25.),(0.,0.,25.)]
        stations=stations or [0.,10.,20.]
        return WaypointMonitor(centres,[(0.,s) for s in stations],.5)

    def test_fast_between_sample_pass(self):
        m=self.monitor()
        m.observe(1000000,(-1.,0.,25.),0.)
        m.observe(1100000,(1.,0.,25.),1.)
        r=m.report()['waypoints'][0]
        self.assertEqual(r['status'],'passed')
        self.assertGreater(r['sample_closest_distance_m'],.5)
        self.assertAlmostEqual(r['measured_closest_distance_m'],0.)
        self.assertEqual(r['closest_timestamp_us'],1050000)
        self.assertEqual(r['evidence'],'linear_segment_estimate')

    def test_sphere_not_box_or_xy_disk(self):
        for point in [(0.4,.4,25.4),(0.,0.,25.6)]:
            m=self.monitor();m.observe(1000000,point,0.)
            self.assertNotEqual(m.report()['waypoints'][0]['status'],'passed')

    def test_missing_waypoint_does_not_collect_later_out_of_order(self):
        m=self.monitor()
        m.observe(1000000,(10.,0.,25.),0.)
        m.observe(1300000,(10.,0.,25.),10.)
        r=m.report()['waypoints']
        self.assertEqual(r[0]['status'],'missed')
        self.assertEqual(r[1]['status'],'passed')
        self.assertFalse(m.report()['all_passed'])

    def test_closure_not_counted_on_departure(self):
        m=self.monitor();m.observe(1000000,(0.,0.,25.),0.)
        r=m.report()['waypoints']
        self.assertEqual(r[0]['status'],'passed')
        self.assertEqual(r[-1]['status'],'incomplete')

    def test_gap_does_not_interpolate(self):
        m=self.monitor();m.observe(1000000,(-1.,0.,25.),0.)
        m.observe(1300000,(1.,0.,25.),1.)
        self.assertNotEqual(m.report()['waypoints'][0]['status'],'passed')
        self.assertEqual(m.gaps,1)

    def test_duplicate_reversed_and_reset_timestamps(self):
        m=self.monitor();m.observe(1000000,(-1.,0.,25.),0.)
        m.observe(1000000,(0.,0.,25.),0.)
        m.observe(900000,(0.,0.,25.),0.)
        self.assertEqual(m.rejected_timestamps,2)
        m.break_segment();m.observe(1100000,(1.,0.,25.),1.)
        self.assertNotEqual(m.report()['waypoints'][0]['status'],'passed')

    def test_altitude_centre_uses_flight_height(self):
        m=self.monitor();m.observe(1000000,(0.,0.,4.3064),0.)
        self.assertNotEqual(m.report()['waypoints'][0]['status'],'passed')

    def test_ordered_complete_lap(self):
        m=self.monitor()
        for i,(p,s) in enumerate([((0.,0.,25.),0.),((10.,0.,25.),10.),((0.,0.,25.),20.)]):
            m.observe(1000000+i*300000,p,s)
        self.assertTrue(m.report(True)['all_passed'])
        self.assertEqual(m.report(True)['passed'],3)

    def test_invalid_radius_and_gap(self):
        for value in [0.,-1.,math.inf,math.nan]:
            with self.assertRaises(ValueError):WaypointMonitor([(0.,0.,25.)],[(0.,0.)],value)
            with self.assertRaises(ValueError):WaypointMonitor([(0.,0.,25.)],[(0.,0.)],.5,value)


if __name__ == '__main__':unittest.main()
