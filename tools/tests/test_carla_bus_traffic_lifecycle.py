"""Run inside the CARLA/ROS runtime."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import carla
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_course_traffic import CourseTraffic
from carla_bus_following import FollowingSpeedRecovery

class TrafficLifecycleTest(unittest.TestCase):
    def hold_fixture(self):
        traffic=CourseTraffic.__new__(CourseTraffic)
        client=Mock();client.apply_batch_sync.return_value=[SimpleNamespace(error='')]
        traffic.node=SimpleNamespace(ego=Mock(),carla=client)
        traffic.tm=Mock();traffic.tm_port=8000;traffic.refresh_route=Mock()
        traffic.report={'following_hold_events':[]}
        traffic.following_holds={};traffic.following_hold_started={};traffic.caps={7:20.}
        traffic.resume_checks={};traffic.resume_attempts={};traffic.next_route_refresh={}
        traffic.resume_path_matches=Mock(return_value=True)
        actor=Mock(id=7)
        actor.get_location.return_value=carla.Location()
        actor.get_velocity.return_value=carla.Vector3D()
        actor.get_control.return_value=carla.VehicleControl(throttle=.85,brake=0.,steer=.2)
        return traffic,actor

    def test_zero_cap_holds_existing_actor_without_pid_creep_or_deletion(self):
        traffic,actor=self.hold_fixture()
        for t in [10.,10.2,10.4]:
            self.assertEqual(traffic.apply_following_cap(actor,0.,t),0.)
        actor.set_autopilot.assert_called_once_with(False,8000)
        actor.destroy.assert_not_called()
        actor.apply_control.assert_not_called()
        self.assertEqual(traffic.node.carla.apply_batch_sync.call_count,3)
        self.assertTrue(all(call.args[1] is False for call in traffic.node.carla.apply_batch_sync.call_args_list))
        self.assertEqual(actor.get_control().throttle,0.)
        self.assertEqual(actor.get_control().brake,1.)
        self.assertAlmostEqual(actor.get_control().steer,.2)
        traffic.tm.set_desired_speed.assert_not_called()

    def test_failed_brake_rpc_is_fatal(self):
        traffic,actor=self.hold_fixture()
        traffic.node.carla.apply_batch_sync.return_value=[SimpleNamespace(error='actor missing')]
        with self.assertRaisesRegex(RuntimeError,'Could not brake'):
            traffic.apply_following_cap(actor,0.,10.)

    def test_hold_requires_continuously_clear_ceiling_and_restores_tm_rules(self):
        traffic,actor=self.hold_fixture()
        traffic.apply_following_cap(actor,0.,10.)
        traffic.apply_following_cap(actor,20.,10.2)
        traffic.apply_following_cap(actor,0.,10.6)
        traffic.apply_following_cap(actor,20.,11.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.4),0.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.6),.01)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.8),20.)
        self.assertNotIn(actor.id,traffic.following_holds)
        actor.set_autopilot.assert_any_call(True,8000)
        traffic.tm.ignore_lights_percentage.assert_called_with(actor,0)
        traffic.tm.ignore_vehicles_percentage.assert_called_with(actor,0)
        traffic.tm.collision_detection.assert_called_with(actor,traffic.node.ego,True)
        traffic.refresh_route.assert_called_once_with(actor,resume_anchor_distance=4.)
        self.assertEqual([r['event'] for r in traffic.report['following_hold_events']],
                         ['brake_hold','tm_resume_check','tm_resume'])
        self.assertEqual(traffic.next_route_refresh[actor.id],41.8)

    def test_rejected_resume_returns_to_brakes_after_bounded_verification(self):
        traffic,actor=self.hold_fixture()
        traffic.resume_path_matches.return_value=False
        traffic.tm.get_all_actions.return_value=[]
        traffic.apply_following_cap(actor,0.,10.)
        traffic.apply_following_cap(actor,20.,10.2)
        traffic.apply_following_cap(actor,20.,10.8)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.),.01)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.5),0.)
        self.assertIn(actor.id,traffic.following_holds)
        self.assertNotIn(actor.id,traffic.resume_checks)
        self.assertEqual(traffic.resume_attempts[actor.id],1)
        self.assertEqual(actor.get_control().brake,1.)
        self.assertTrue(all(c.args[1]==.01 for c in traffic.tm.set_desired_speed.call_args_list))

    def test_verification_movement_is_bounded_and_never_uses_zero_tm_target(self):
        traffic,actor=self.hold_fixture()
        traffic.apply_following_cap(actor,0.,10.)
        traffic.apply_following_cap(actor,20.,10.2)
        traffic.apply_following_cap(actor,20.,10.8)
        self.assertTrue(all(c.args[1]>0. for c in traffic.tm.set_desired_speed.call_args_list))
        actor.get_location.return_value=carla.Location(x=.051)
        with self.assertRaisesRegex(RuntimeError,'moved before route verification'):
            traffic.apply_following_cap(actor,20.,11.)
        actor.set_autopilot.assert_called_with(False,8000)
        self.assertEqual(actor.get_control().brake,1.)

    def test_patched_tm_holds_and_resumes_without_losing_registration_or_route(self):
        traffic,actor=self.hold_fixture()
        traffic.zero_target_brake_fix=True
        self.assertEqual(traffic.apply_following_cap(actor,0.,10.),0.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,10.2),0.)
        self.assertEqual(traffic.apply_following_cap(actor,0.,10.6),0.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.),0.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.4),0.)
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.6),20.)
        self.assertEqual([c.args[1] for c in traffic.tm.set_desired_speed.call_args_list],[0.,20.])
        actor.set_autopilot.assert_not_called()
        actor.destroy.assert_not_called()
        traffic.refresh_route.assert_not_called()
        traffic.node.carla.apply_batch_sync.assert_not_called()
        self.assertEqual([e['event'] for e in traffic.report['following_hold_events']],['brake_hold','tm_resume'])
        self.assertTrue(all(e['registration_retained'] for e in traffic.report['following_hold_events']))

    def test_patched_tm_keeps_brakes_until_actor_has_stopped(self):
        traffic,actor=self.hold_fixture();traffic.zero_target_brake_fix=True
        traffic.apply_following_cap(actor,0.,10.)
        traffic.apply_following_cap(actor,20.,10.2)
        actor.get_velocity.return_value=carla.Vector3D(x=.3)
        self.assertEqual(traffic.apply_following_cap(actor,20.,10.9),0.)
        actor.get_velocity.return_value=carla.Vector3D()
        self.assertEqual(traffic.apply_following_cap(actor,20.,11.1),20.)
        actor.set_autopilot.assert_not_called()

    def test_speed_recovery_preserves_follower_release_handshake(self):
        traffic, actor = self.hold_fixture()
        traffic.zero_target_brake_fix = True
        traffic.speed_recovery = FollowingSpeedRecovery()
        cap = traffic.recover_speed_ceiling(actor, 0., 0., 0.)
        self.assertEqual(traffic.apply_following_cap(actor, cap, 0.), 0.)
        outputs = []
        for i in range(1, 9):
            t = i * .25
            cap = traffic.recover_speed_ceiling(actor, 20., t, 0.)
            outputs.append(traffic.apply_following_cap(actor, cap, t))
        self.assertEqual(outputs[:4], [0., 0., 0., 0.])
        self.assertGreater(outputs[4], 2.)
        self.assertNotIn(actor.id, traffic.following_holds)
        self.assertEqual([e['event'] for e in traffic.report['following_hold_events']],
                         ['brake_hold', 'tm_resume'])
        cap = traffic.recover_speed_ceiling(actor, 0., 2.25, .1)
        self.assertEqual(traffic.apply_following_cap(actor, cap, 2.25), 0.)
        actor.destroy.assert_not_called()
        actor.set_autopilot.assert_not_called()

    def test_independent_signal_stop_still_reanchors_launch_ceiling(self):
        traffic, actor = self.hold_fixture()
        traffic.zero_target_brake_fix = True
        traffic.speed_recovery = FollowingSpeedRecovery()
        for i in range(20):
            cap = traffic.recover_speed_ceiling(actor, 20., i * .25, 0.)
            self.assertAlmostEqual(traffic.apply_following_cap(actor, cap, i * .25), .9)
        self.assertFalse(traffic.following_holds)
        cap = traffic.recover_speed_ceiling(actor, 20., 5., .5)
        self.assertAlmostEqual(cap, 1.8)
        traffic.apply_following_cap(actor, cap, 5.)
        self.assertFalse(traffic.following_holds)

    def test_route_check_rejects_recorded_wrong_junction_branch(self):
        def wp(road,lane,x,y,yaw):
            return SimpleNamespace(road_id=road,lane_id=lane,
                transform=carla.Transform(carla.Location(x,y,0),carla.Rotation(yaw=yaw)))
        origin=wp(1071,1,-130.241,2.866,359.86)
        anchor=wp(1071,1,-126.241,2.857,359.86)
        seed=wp(994,1,-129.807,2.966,218.39)
        wrong_exit=wp(2,-1,-143.174,-.602,179.86)
        corrected=wp(1071,1,-126.385,2.857,359.86)
        actor=SimpleNamespace(get_location=lambda:origin.transform.location)
        route=dict(origin=origin,anchor=anchor,reseed=True)
        self.assertFalse(CourseTraffic.resume_path_matches(actor,[('Left',seed),('LaneFollow',wrong_exit)],route))
        self.assertTrue(CourseTraffic.resume_path_matches(actor,[('Left',seed),('Straight',corrected)],route))
        crossing=wp(1046,-1,-128.32,2.33,88.92)
        self.assertFalse(CourseTraffic.resume_path_matches(actor,[('Left',seed),('Straight',crossing)],route))

    def fixture(self, strict):
        traffic=CourseTraffic.__new__(CourseTraffic)
        traffic.node=SimpleNamespace(args=SimpleNamespace(traffic_actor_loss_fatal=strict),event=Mock())
        live=SimpleNamespace(id=1,is_alive=True)
        gone=SimpleNamespace(id=2,is_alive=False)
        traffic.actors=[live,gone];traffic.caps={1:20.,2:20.}
        traffic.report={'unexpected_actor_loss':[]}
        return traffic

    def test_service_keeps_live_traffic_and_reports_loss_once(self):
        traffic=self.fixture(False)
        traffic.prune_missing_actors(90.)
        traffic.prune_missing_actors(91.)
        self.assertEqual([a.id for a in traffic.actors],[1])
        self.assertEqual(traffic.caps,{1:20.})
        self.assertEqual(len(traffic.report['unexpected_actor_loss']),1)
        self.assertTrue(traffic.report['unexpected_actor_loss'][0]['service_continues'])

    def test_diagnostic_still_fails_on_actor_loss(self):
        traffic=self.fixture(True)
        with self.assertRaisesRegex(RuntimeError,'disappeared'):
            traffic.prune_missing_actors(90.)

    def test_import_path_selects_native_exit_without_ambiguous_junction_points(self):
        def waypoint(x, junction, successors):
            return SimpleNamespace(is_junction=junction,road_id=1,lane_id=-1,
                transform=SimpleNamespace(location=SimpleNamespace(x=x,y=0.,z=0.)),
                next=Mock(return_value=successors))
        exit_lane=waypoint(30.,False,[])
        inside=waypoint(20.,True,[exit_lane])
        entrance=waypoint(10.,True,[inside])
        different_exit=waypoint(100.,False,[])
        start=waypoint(0.,False,[entrance,different_exit])
        traffic=CourseTraffic.__new__(CourseTraffic)
        traffic.tm=SimpleNamespace(set_path=Mock())
        traffic.report={'route_refreshes':[]}
        traffic.route_distance=lambda location: abs(location.x-10.)
        traffic.node=SimpleNamespace(wmap=SimpleNamespace(get_waypoint=lambda _:start),
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=123000000000)))
        actor=SimpleNamespace(id=7,get_location=lambda:start.transform.location)
        # Initial placement installs its route even near a junction; periodic
        # refreshes intentionally retain the existing route in that window.
        traffic.refresh_route(actor,initial_waypoint=start)
        traffic.tm.set_path.assert_called_once_with(actor,[exit_lane.transform.location],True)
        self.assertEqual(traffic.report['route_refreshes'][0]['path_xyz'],[[30.,0.,0.]])

    def test_periodic_refresh_keeps_existing_route_at_recorded_crossing_projection(self):
        # Attempt 26: the southbound turning car projected onto the westbound
        # connector once stopped. A nearest-lane refresh replaced its east exit.
        location=carla.Location(29.457348,187.575363,0.)
        crossing=SimpleNamespace(is_junction=True,road_id=2343,lane_id=4,next=Mock())
        traffic=CourseTraffic.__new__(CourseTraffic)
        traffic.tm=Mock();traffic.report={'route_refreshes':[]}
        traffic.node=SimpleNamespace(wmap=SimpleNamespace(get_waypoint=lambda _:crossing),
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=803800000000)))
        actor=SimpleNamespace(id=1827,get_location=lambda:location)
        self.assertIsNone(traffic.refresh_route(actor))
        crossing.next.assert_not_called()
        traffic.tm.set_path.assert_not_called()
        traffic.tm.set_desired_speed.assert_not_called()
        self.assertEqual(traffic.report['route_refreshes'],[])
        self.assertEqual(traffic.report['route_refresh_deferred'][0]['reason'],'inside_junction')

if __name__=='__main__':unittest.main()
