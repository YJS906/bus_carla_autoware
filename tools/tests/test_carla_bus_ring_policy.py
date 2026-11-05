import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_ring_policy import RingPolicy


class RingPolicyTest(unittest.TestCase):
    def test_no_lane_changes_through_entire_ring(self):
        p = RingPolicy()
        for s in range(0, 900, 5):
            self.assertIsNone(p.observe(s, -1, .4, .01, s))
        self.assertEqual(p.stage, 'inner_cruise')

    def test_wrong_lane_stops_before_curve(self):
        for lane in (-2, -3):
            with self.assertRaisesRegex(RuntimeError, 'departed its lane'):
                RingPolicy().observe(130, lane, 0, 0, 30)
            with self.assertRaises(ValueError):
                RingPolicy().accepted(lane)

    def test_stop_before_center_crosses_lane_edge(self):
        for offset in (-1.21, 1.21):
            with self.assertRaisesRegex(RuntimeError, 'before lane departure'):
                RingPolicy().observe(165, -1, offset, .04, 30)
        self.assertIsNone(RingPolicy().observe(165, -1, 1.19, .04, 30))

    def test_selected_speed_keeps_first_lane_and_boundary_guard(self):
        p = RingPolicy(40.)
        self.assertEqual(p.cap_kmh(400),40.)
        with self.assertRaises(RuntimeError):p.observe(400,-2,0.,0.,10.)
        with self.assertRaises(RuntimeError):p.observe(400,-1,1.21,0.,10.)
        for value in (0.,-1.,51.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):RingPolicy(value)
    def test_entry_and_exit_speed_caps(self):
        p = RingPolicy()
        self.assertEqual(p.cap_kmh(40), 20)
        self.assertEqual(p.cap_kmh(400), 20)
        self.assertEqual(p.cap_kmh(700), 20)


if __name__ == '__main__':
    unittest.main()
