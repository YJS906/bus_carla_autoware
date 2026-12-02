import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from types import SimpleNamespace
from carla_bus_ring_policy import RingPolicy, RingCollisionScene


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


class RingIncidentTest(unittest.TestCase):
    def setUp(self):
        node = SimpleNamespace(args=SimpleNamespace(ring_speed_kmh=25), result={}, course_traffic=None)
        self.scene = RingCollisionScene(node)

    def test_requires_observed_passage_before_return(self):
        self.assertIsNone(self.scene.observe(self.scene.outbound_request_s - 2, -1, 0, 0, 0))
        self.assertEqual(self.scene.observe(self.scene.outbound_request_s, -1, 0, 0, 1), -2)
        self.scene.accepted(-2)
        with self.assertRaisesRegex(RuntimeError, 'No observed'):
            self.scene.observe(self.scene.return_request_s, -2, 0, 0, 20)

    def test_rejects_wrong_lane_at_incident(self):
        with self.assertRaisesRegex(RuntimeError, 'second lane'):
            self.scene.observe(self.scene.first_car_s, -1, 0, 0, 10)
        with self.assertRaisesRegex(RuntimeError, 'permitted lanes'):
            self.scene.observe(self.scene.first_car_s, -3, 0, 0, 10)

    def test_fixed_wreck_reports_translation_and_rotation(self):
        anchor = SimpleNamespace(location=object(), rotation=SimpleNamespace(
            pitch=0., yaw=179.99, roll=0.))
        drift = .003
        current = SimpleNamespace(location=SimpleNamespace(distance=lambda _: drift),
                                  rotation=SimpleNamespace(pitch=0., yaw=-179.99, roll=0.))
        actor = SimpleNamespace(is_alive=True, get_transform=lambda: current)
        self.scene.actors = [(actor, anchor)]
        placement = dict(max_drift_m=0., max_rotation_drift_deg=0.)
        self.scene.evidence['incident_actors'] = [placement]
        self.scene.observe(250., -1, 0., 0., 1.)
        self.assertAlmostEqual(placement['max_rotation_drift_deg'], .02)
        drift = .02
        with self.assertRaisesRegex(RuntimeError, 'displaced'):
            self.scene.observe(250., -1, 0., 0., 2.)
        self.assertEqual(placement['max_drift_m'], .02)
        drift = 0.
        current.rotation.pitch = .2
        with self.assertRaisesRegex(RuntimeError, 'rotated'):
            self.scene.observe(250., -1, 0., 0., 3.)

    def test_one_slow_sample_keeps_the_maneuver_below_target(self):
        self.scene.passed = self.scene.returned = True
        self.scene.evidence['returned_to_first_s'] = self.scene.return_request_s + 50.
        rows = [dict(native_s=s, sim_time=s, lane=-1, lane_center_right_offset_m=1.,
                     speed_mps=v) for s, v in ((335., 5.), (336., 4.), (self.scene.return_request_s + 20, 5.))]
        with self.assertRaisesRegex(RuntimeError, '15 km/h'):
            self.scene.verify_maneuvers(rows)
        self.assertEqual(self.scene.evidence['lane_change_speeds']['return']['minimum_kmh'], 18.)

    def test_adjacent_traffic_must_be_present_during_approach_to_incident(self):
        start = self.scene.outbound_request_s
        before, after = [dict(native_s=s, sim_time=t, rear_xyz=[0., 0., 0.], yaw_deg=0.)
                         for t, s in [(1., start - 5), (2., start + 5)]]
        follower = dict(id=1, road=37, lane=-2, xyz=[-50., 3.5, 0.], speed_kmh=23.,
                        ring_direction_matches=True)
        through = dict(follower, id=2, lane=-3, xyz=[15., 7., 0.])
        snapshots = [dict(sim_time=1., vehicles=[through]), dict(sim_time=2., vehicles=[follower])]
        with self.assertRaisesRegex(RuntimeError, 'Missing moving'):
            self.scene.verify_adjacent_traffic([before, after], snapshots)
        snapshots[-1]['vehicles'].append(through)
        self.scene.verify_adjacent_traffic([before, after], snapshots)
        self.assertEqual(len(self.scene.evidence['adjacent_traffic']), 2)

    def test_emergency_during_fast_merge_requires_review(self):
        self.scene.passed = self.scene.returned = True
        self.scene.evidence['returned_to_first_s'] = self.scene.return_request_s + 40
        self.scene.node.result['hazard_events'] = [dict(emergency=True, message_sim_time=2.)]
        rows = [dict(native_s=s, lane=-1, lane_center_right_offset_m=1., speed_mps=5.,
                     sim_time=t) for t, s in [(1., self.scene.outbound_request_s + 20),
                                               (3., self.scene.return_request_s + 20)]]
        with self.assertRaisesRegex(RuntimeError, 'Emergency diagnostic'):
            self.scene.verify_maneuvers(rows)


if __name__ == '__main__':
    unittest.main()
