"""Run in CARLA/ROS runtime; verify real route selection with a branching fixture."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import carla
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_course_traffic import CourseTraffic

class ZoneRoutesTest(unittest.TestCase):
    def fixture(self,zone):
        def waypoint(road,x):
            w=Mock(road_id=road,lane_id=-1,is_junction=False)
            w.transform=carla.Transform(carla.Location(x=x));w.next.return_value=[w]
            return w
        ring=waypoint(2344,20);urban=waypoint(2358,10);start=waypoint(37,0)
        start.next.return_value=[urban,ring]
        traffic=CourseTraffic.__new__(CourseTraffic)
        traffic.node=SimpleNamespace(wmap=Mock(),args=SimpleNamespace(),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=0)))
        traffic.node.wmap.get_waypoint.return_value=start
        traffic.actor_zones={7:zone};traffic.report={'route_refreshes':[]};traffic.tm=Mock()
        traffic.route_distance=lambda location:location.x
        actor=Mock(id=7);actor.get_location.return_value=carla.Location()
        return traffic,actor

    def test_departure_lead_released_once_across_service_restarts(self):
        traffic, actor = self.fixture('urban')
        traffic.node.event = Mock()
        traffic.report['departure_lead'] = {'id': actor.id, 'released_sim_time': None}
        traffic.release_departure_lead()
        traffic.release_departure_lead()
        traffic.node.event.assert_called_once_with('departure_lead_released', actor_id=actor.id)
        self.assertEqual(traffic.report['departure_lead']['released_sim_time'], 0.)

    def test_ring_keeps_closed_native_branch_despite_city_branch_nearer_bus(self):
        traffic,actor=self.fixture('ring');traffic.refresh_route(actor)
        points=traffic.tm.set_path.call_args.args[1]
        self.assertTrue(points);self.assertTrue(all(p.x==20 for p in points))

    def test_urban_uses_city_branch(self):
        traffic,actor=self.fixture('urban');traffic.refresh_route(actor)
        self.assertTrue(all(p.x==10 for p in traffic.tm.set_path.call_args.args[1]))

    def test_spawn_route_uses_known_lane_before_actor_snapshot_arrives(self):
        traffic,actor=self.fixture('ring')
        initial=traffic.node.wmap.get_waypoint.return_value
        traffic.node.wmap.get_waypoint.side_effect=AssertionError('Snapshot not available yet')
        traffic.refresh_route(actor,initial_waypoint=initial)
        traffic.node.wmap.get_waypoint.assert_not_called()
        self.assertTrue(all(p.x==20 for p in traffic.tm.set_path.call_args.args[1]))

    def test_approach_refresh_keeps_existing_committed_turn(self):
        traffic,actor=self.fixture('urban')
        origin=traffic.node.wmap.get_waypoint.return_value
        junction=Mock(is_junction=True)
        origin.next.return_value=[junction]
        self.assertIsNone(traffic.refresh_route(actor))
        traffic.tm.set_path.assert_not_called()
        self.assertEqual(traffic.report['route_refresh_deferred'][0]['reason'], 'junction_approach')

    def test_first_route_is_not_deferred_at_approach(self):
        traffic,actor=self.fixture('urban')
        origin=traffic.node.wmap.get_waypoint.return_value
        original=origin.next.return_value
        origin.next.side_effect=lambda distance: [Mock(is_junction=True)] if distance==2 else original
        traffic.refresh_route(actor, initial_waypoint=origin)
        traffic.tm.set_path.assert_called_once()

if __name__=='__main__':unittest.main()
