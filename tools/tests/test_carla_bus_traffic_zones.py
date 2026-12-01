import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_traffic_zones import RedSignalApproaches, continuing_lanes


class ContinuingLanesTest(unittest.TestCase):
    def test_removes_connector_that_only_leads_out_of_zone(self):
        graph={'city':{'connector','loop'},'connector':{'ring'},
               'ring':{'ring'},'loop':{'city'}}
        self.assertEqual(continuing_lanes(graph,{'city','connector','loop'}),{'city','loop'})

    def test_prunes_dead_end_recursively_without_reversing_edges(self):
        graph={'a':{'b'},'b':{'c'},'c':set(),'cycle':{'cycle'}}
        self.assertEqual(continuing_lanes(graph,set(graph)),{'cycle'})


class RedSignalApproachesTest(unittest.TestCase):
    @staticmethod
    def lane(lane_id, s):
        return SimpleNamespace(road_id=44, section_id=0, lane_id=lane_id, s=s,
                               is_junction=False, previous=lambda _: [])

    def test_red_stops_the_approaching_front_on_both_directions(self):
        for lane_id in (1, -1):
            light = Mock(id=120)
            light.get_state.return_value = 'Red'
            light.get_stop_waypoints.return_value = [self.lane(lane_id, 25.)]
            policy = RedSignalApproaches([light])
            query = lambda distance: policy.approach(self.lane(lane_id, 25.+lane_id*distance), 2., 20., 11)
            self.assertIsNone(query(25.))
            self.assertGreater(query(10.)['ceiling_kmh'], query(5.)['ceiling_kmh'])
            self.assertEqual(query(3.)['ceiling_kmh'], 0.)
            self.assertEqual(query(1.)['ceiling_kmh'], 0.)
            self.assertIsNone(policy.approach(self.lane(lane_id, 25.+lane_id), 2., 20., 12))
            self.assertIsNone(query(-1.))
            self.assertIsNone(policy.approach(self.lane(-lane_id, 25.), 2., 20.))
            for state in ('Green', 'Yellow'):
                light.get_state.return_value = state
                self.assertIsNone(query(3.))

    def test_signal_before_road_seam_requires_a_unique_continuation(self):
        stop = self.lane(-2, 1.)
        upstream = self.lane(-2, 30.)
        upstream.road_id = 16
        stop.previous = lambda _: [upstream]
        upstream.next = lambda _: [stop]
        light = Mock(id=137)
        light.get_stop_waypoints.return_value = [stop]
        light.get_state.return_value = 'Red'
        policy = RedSignalApproaches([light])
        self.assertEqual(policy.approach(upstream, 1., 20.)['front_distance_m'], 1.)
        upstream.next = lambda _: [stop, self.lane(-1, 1.)]
        self.assertIsNone(RedSignalApproaches([light]).approach(upstream, 1., 20.))


if __name__=='__main__':unittest.main()
