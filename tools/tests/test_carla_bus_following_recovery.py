import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_following import FollowingSpeedRecovery


class FollowingRecoveryTests(unittest.TestCase):
    def test_recorded_ring_exit_release_does_not_jump_from_four_to_thirty(self):
        limiter = FollowingSpeedRecovery()
        self.assertAlmostEqual(limiter.update(548, 3.9231098, 1332.8), 3.9231098)
        self.assertLess(limiter.update(548, 30., 1333.0), 4.65)
        self.assertLess(limiter.update(548, 30., 1334.4), 9.7)
        self.assertEqual(limiter.update(548, 30., 1342.), 30.)

    def test_immediate_zero_and_lower_limits_remain_authoritative(self):
        limiter = FollowingSpeedRecovery()
        self.assertEqual(limiter.update(1, 30., 0.), 30.)
        self.assertEqual(limiter.update(1, 0., .2), 0.)
        self.assertAlmostEqual(limiter.update(1, 20., .4), .72)
        self.assertEqual(limiter.update(1, .1, .6), .1)
        self.assertEqual(limiter.update(1, 0., .8), 0.)

    def test_clearance_recovery_cannot_raise_collision_ceiling(self):
        limiter = FollowingSpeedRecovery()
        values = [(0.,0.),(.2,2.),(.4,1.),(.7,4.),(1.,0.),(1.5,30.),(2.,1.)]
        for t, cap in values:
            self.assertLessEqual(limiter.update(1, cap, t), cap)

    def test_adjacent_unrestricted_vehicle_keeps_its_road_speed(self):
        limiter = FollowingSpeedRecovery()
        limiter.update(1, 0., 10.)
        self.assertEqual(limiter.update(2, 30., 10.), 30.)
        self.assertEqual(limiter.update(2, 20., 10.2), 20.)
        self.assertEqual(limiter.update(1, 20., 10.), 0.)

    def test_invalid_clock_or_limits_fail(self):
        limiter = FollowingSpeedRecovery(); limiter.update(1, 20., 10.)
        for cap, t in [(20.,9.),(-1.,10.),(math.nan,10.),(20.,math.inf)]:
            with self.assertRaises(ValueError): limiter.update(1, cap, t)

    def test_red_light_standstill_resets_unchanged_nominal_ceiling(self):
        limiter = FollowingSpeedRecovery()
        self.assertEqual(limiter.update(232, 20., 1370., 20.), 20.)
        self.assertAlmostEqual(limiter.update(232, 20., 1376., 0.), .9)
        self.assertAlmostEqual(limiter.update(232, 20., 1378.3, 0.), .9)
        self.assertAlmostEqual(limiter.update(232, 20., 1378.55, .64), 1.8)
        self.assertAlmostEqual(limiter.update(232, 20., 1378.75, 3.52), 2.52)

    def test_launch_allowance_does_not_override_obstacle_braking(self):
        limiter = FollowingSpeedRecovery()
        self.assertAlmostEqual(limiter.update(1, 20., 0., 0.), .9)
        self.assertEqual(limiter.update(1, 0., .25, 0.), 0.)
        self.assertAlmostEqual(limiter.update(1, 20., .5, 0.), .9)
        self.assertEqual(limiter.update(1, .1, .75, .05), .1)

    def test_cruising_vehicle_and_other_actor_are_unchanged(self):
        limiter = FollowingSpeedRecovery()
        self.assertEqual(limiter.update(1, 20., 0., 18.), 20.)
        self.assertEqual(limiter.update(1, 30., 5., 29.), 30.)
        self.assertAlmostEqual(limiter.update(2, 30., 5., 0.), .9)
        self.assertEqual(limiter.update(1, 30., 5.25, 29.), 30.)

    def test_invalid_measured_speed_fails(self):
        limiter = FollowingSpeedRecovery()
        for speed in [-1., math.nan, math.inf]:
            with self.assertRaises(ValueError): limiter.update(1, 20., 0., speed)


if __name__ == '__main__': unittest.main()
