"""Route-specific cautious approach; no simulator or ROS graph is controlled."""
import json, math, os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_route_policy import JunctionApproachPolicy

def point(distance, junction=False):
    return dict(route_distance_m=distance, junction=junction)

class JunctionApproachTests(unittest.TestCase):
    def policy(self):
        return JunctionApproachPolicy([point(0),point(50),point(60,True),point(70,True),point(80),point(200)],200)
    def test_brakes_before_front_enters_and_holds_until_rear_clears(self):
        p=self.policy()
        self.assertIsNone(p.cap(19.9));self.assertEqual(p.cap(20),10)
        self.assertEqual(p.cap(42.7),10)
        for s in (50,60,80,84.99,85):self.assertEqual(p.cap(s),10)
        self.assertIsNone(p.cap(85.01))
    def test_next_lap_and_end_wrap_preserve_same_limits(self):
        p=JunctionApproachPolicy([point(0),point(60),point(90,True),point(100)],100)
        self.assertEqual(p.cap(2),10);self.assertEqual(p.cap(102),10)
        self.assertIsNone(p.cap(10));self.assertIsNone(p.cap(110))
    def test_duplicate_segment_boundary_keeps_junction(self):
        p=JunctionApproachPolicy([point(0),point(60),point(60,True),point(70),point(100)],100)
        self.assertEqual(p.cap(60),10)
    def test_explicit_legacy_cap_and_equal_caps_preserve_phase(self):
        p=self.policy()
        self.assertEqual(p.phase(40),'approach');self.assertEqual(p.phase(60),'traversal')
        legacy=JunctionApproachPolicy([point(0),point(50),point(60,True),point(80),point(200)],200,approach_kmh=4)
        self.assertEqual(legacy.cap(40),4);self.assertEqual(legacy.cap(60),10)
        for value in (0,-1,21,math.nan,math.inf):
            with self.assertRaises(ValueError):JunctionApproachPolicy([point(0),point(100)],100,approach_kmh=value)
    def test_exit_profile_only(self):
        points = [point(0),point(50),point(60,True),point(80),point(200)]
        p = JunctionApproachPolicy(points,200,30,30,approach_exit=True)
        self.assertEqual([p.cap(s) for s in (10,40,60,90)], [None,30,30,None])
        with self.assertRaises(ValueError):
            JunctionApproachPolicy(points,200,30,30)
        with self.assertRaises(ValueError):
            JunctionApproachPolicy(points,200,30,31,approach_exit=True)

    def test_no_junction_does_not_lower_open_road_speed(self):
        p=JunctionApproachPolicy([point(0),point(100)],100)
        for s in (0,50,99,100,150):self.assertIsNone(p.cap(s))
    def test_invalid_reference_or_progress_fails_explicitly(self):
        for rows,length in [([point(0),point(20),point(10)],20),([point(1),point(20)],20),([point(0),point(math.nan)],20),([point(0),point(20)],0)]:
            with self.assertRaises(ValueError):JunctionApproachPolicy(rows,length)
        for s in (-1,math.nan,math.inf):
            with self.assertRaises(ValueError):self.policy().cap(s)
    def test_actual_failure_locations_are_slowed_and_ring_stays_open(self):
        path=Path(os.environ.get('TOWN05_ROUTE_PATH',str(Path(__file__).resolve().parents[2]/'scenarios/bus/town05_bus_route.json')))
        r=json.loads(path.read_text());p=JunctionApproachPolicy([x for s in r['segments'] for x in s['points']],r['length_m'])
        for s in (145.,390.):self.assertEqual(p.cap(s),10)
        for s in (162.4,166.86,416.15,328.2):self.assertEqual(p.cap(s),10)
        for s in (700,900,1100,1300):self.assertIsNone(p.cap(s))
    def test_station_policy_and_lower_existing_caps_remain_authoritative(self):
        try:from carla_bus_demand_service import BusDemandService
        except ModuleNotFoundError as exc:self.skipTest(str(exc))
        n=SimpleNamespace(ego=object(),args=SimpleNamespace(station_slow_kmh=10.),demands=[],stop_index=0,
                          progress_m=40,junction_approach_policy=self.policy(),diagnostic_paths={})
        with patch('carla_bus_demand_service.speed',return_value=1.):
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,20,'route'),(10.,'junction_cautious_approach'))
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,2,'route')[0],2)
            n.progress_m=60
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,20,'route')[0],10)
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,2,'route')[0],2)
            n.progress_m=100;n.demands=[SimpleNamespace(distance_m=105)]
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,20,'route'),(10.,'station_slow_approach_or_pass'))
            n.demands=[]
            now = SimpleNamespace(nanoseconds=10**9)
            n.get_clock=lambda:SimpleNamespace(now=lambda:now)
            stamp=SimpleNamespace(sec=1,nanosec=0)
            point=SimpleNamespace(distance=23.)
            stop=SimpleNamespace(behavior=3,STOP=3,control_points=[point])
            n.diagnostic_paths['/planning/planning_factors/traffic_light']=SimpleNamespace(
                header=SimpleNamespace(stamp=stamp),factors=[stop])
            for distance, expected in [(36.,30.),(23.,20.),(15.,15.),(-1.,30.)]:
                point.distance=distance
                self.assertEqual(BusDemandService.adjust_course_speed_cap(n,30,'route')[0],expected)
            point.distance=5.;now.nanoseconds+=400000000
            self.assertEqual(BusDemandService.adjust_course_speed_cap(n,30,'route')[0],30.)

if __name__=='__main__':unittest.main()
