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
    def test_green_key_only_requests_next_unpassed_red_once(self):
        from unittest.mock import patch
        t = CourseTraffic.__new__(CourseTraffic)
        t.node = Mock(progress_m=79., result={'signal_crossings': [{'group_id': 35817}]})
        first, second, third = Mock(), Mock(), Mock()
        t.signal_stops = [(82., 35817, first, [first]), (162., 36025, second, [second]),
                          (240., 36249, third, [third])]
        t.green_requests, t.report, t.held_green = {}, {}, None
        with patch('carla_bus_course_traffic.GreenRequest') as request:
            for state in (carla.TrafficLightState.Green, carla.TrafficLightState.Yellow):
                second.get_state.return_value = state
                t.request_green()
                request.assert_not_called()
            second.get_state.return_value = carla.TrafficLightState.Red
            t.request_green()
            t.request_green()
            request.assert_called_once()
            self.assertEqual(request.call_args.args[3], 36025)
            request.return_value.thread.start.assert_called_once()
        first.get_state.assert_not_called()
        third.get_state.assert_not_called()

    def test_green_request_inserts_one_phase_then_restores_timers(self):
        from carla_bus_signal_timing import GreenRequest
        state = carla.TrafficLightState
        group = [Mock(id=i) for i in range(3)]
        target, cross, other = group
        clock, transitions = [0.], []
        world = Mock()
        world.get_snapshot.return_value.timestamp.elapsed_seconds = 0.
        def tick(timeout):
            clock[0] = round(clock[0] + .05, 2)
            world.get_snapshot.return_value.timestamp.elapsed_seconds = clock[0]
        world.wait_for_tick.side_effect = tick
        for light in group:
            light.get_pole_index.return_value = light.id
            light.get_state.return_value = state.Red
            light.get_elapsed_time.return_value = 0.
            light.get_green_time.return_value = 20. if light is target else 5.
            light.get_yellow_time.return_value = 3.
            light.get_red_time.return_value = 2.
        cross.get_state.side_effect = lambda: (
            state.Green if clock[0] < .1 else state.Yellow if clock[0] < 3.1 else state.Red)
        cross.get_elapsed_time.side_effect = lambda: max(0., clock[0] - 3.1)
        target.set_state.side_effect = lambda color: transitions.append((color, clock[0]))
        record = {}
        job = GreenRequest(world, target, group, 35817, record)
        job.transition()
        self.assertEqual([c for c, _ in transitions[:3]], [state.Green, state.Yellow, state.Red])
        self.assertTrue(5.1 <= transitions[0][1] < 5.3)
        self.assertAlmostEqual(record['yellow_s'] - record['green_s'], 20., delta=.15)
        self.assertAlmostEqual(record['red_s'] - record['yellow_s'], 3., delta=.15)
        self.assertGreaterEqual(record['released_s'] - record['red_s'], 2.)
        target.set_green_time.assert_called_with(20.)
        target.set_yellow_time.assert_called_with(3.)
        cross.set_green_time.assert_called_with(5.)
        for light in group:
            light.set_red_time.assert_called_with(2.)
            light.freeze.assert_not_called()

    def test_route_green_priority_excludes_held_junction_and_return_leg(self):
        lights = {}
        for uid in (2431, 2430, 2421, 2420, 2419, 2400):
            light = Mock(id=uid)
            light.get_opendrive_id.return_value = str(uid)
            light.get_green_time.return_value = 10.
            light.get_yellow_time.return_value = 3.
            light.get_red_time.return_value = 2.
            light.is_frozen.return_value = False
            light.set_green_time.side_effect = lambda s, l=light: setattr(l.get_green_time, 'return_value', s)
            lights[uid] = light
        lines = []
        for x, group in [(1, (2431, 2430)), (3, (2421, 2420, 2419)), (5, (2400,))]:
            actor = lights[group[0]]
            actor.get_group_traffic_lights.return_value = [lights[i] for i in group]
            lines.append(({'group_id': x}, actor, (x,-1,0), (x,1,0), [(1,0)]))
        t = CourseTraffic.__new__(CourseTraffic)
        t.node = Mock(by_id={'S06': {'route_distance_m': 4}})
        t.node.reference = [dict(route_distance_m=x, carla=dict(x=x,y=0,z=0)) for x in (0,2,4,6)]
        t.node.signal_audit.lines = lines
        t.held_green = (lights[2431], lights[2430])
        t.sensors, t.actors, t.tm_process, t.report = [], [], None, {}
        t.apply_route_priority()
        self.assertEqual([l.get_green_time() for l in lights.values()], [10,10,20,5,5,10])
        t.cleanup()
        self.assertTrue(all(l.get_green_time() == 10 for l in lights.values()))
        for uid in (2431, 2430, 2400):
            lights[uid].set_green_time.assert_not_called()

    def test_36599_waits_for_native_green_before_spawn_and_restores(self):
        state = carla.TrafficLightState
        target, cross, next_light = Mock(id=85), Mock(id=84), Mock(id=133)
        for light, uid in [(target, '2431'), (cross, '2430'), (next_light, '2421')]:
            light.get_opendrive_id.return_value = uid
        target.get_group_traffic_lights.return_value = [cross, target]
        target.get_green_time.return_value = 10.
        target.set_green_time.side_effect = lambda s: setattr(target.get_green_time, 'return_value', s)
        target.get_yellow_time.return_value = 3.
        target.get_red_time.return_value = 2.
        target.is_frozen.return_value = False
        target.get_state.return_value = state.Red
        cross.get_state.return_value = state.Green
        traffic = CourseTraffic.__new__(CourseTraffic)
        traffic.node = Mock(args=SimpleNamespace(hold_36599_green=True, traffic_count=80))
        traffic.node.signal_audit.lines = [
            ({'group_id': 36473}, next_light), ({'group_id': 36599}, target)]
        traffic.report = {}
        traffic.spawn_dense = Mock()
        traffic.sensors, traffic.actors, traffic.tm_process = [], [], None

        def wait(predicate, timeout, description):
            traffic.spawn_dense.assert_not_called()
            self.assertFalse(predicate())
            target.get_state.return_value = state.Green
            self.assertFalse(predicate())
            cross.get_state.return_value = state.Red
            self.assertTrue(predicate())

        traffic.node.until.side_effect = wait
        traffic.spawn()
        traffic.node.until.assert_called_once()
        traffic.spawn_dense.assert_called_once_with(80)
        self.assertGreater(target.get_green_time(), 5400.)
        self.assertTrue(traffic.green_36599_active())
        target.get_state.return_value = state.Yellow
        traffic.last_sample = 0.
        traffic.node.get_clock.return_value.now.return_value.nanoseconds = 10**9
        with self.assertRaisesRegex(RuntimeError, '36599'):
            traffic.sample()
        traffic.cleanup()
        self.assertEqual(target.get_green_time(), 10.)
        self.assertTrue(traffic.report['signal_timing']['restored'])
        for light in (target, cross, next_light):
            light.freeze.assert_not_called()
            light.set_state.assert_not_called()
        for light in (cross, next_light):
            light.set_green_time.assert_not_called()

    def test_exit_green_changes_only_road_37_and_restores(self):
        from unittest.mock import MagicMock
        lights = []
        for uid in (2432, 2433, 2434):
            light = Mock(id=uid, type_id='traffic.traffic_light')
            light.get_opendrive_id.return_value = str(uid)
            light.get_green_time.return_value = 10.
            light.get_yellow_time.return_value = 3.
            light.get_red_time.return_value = 2.
            light.set_green_time.side_effect = lambda seconds, l=light: setattr(
                l.get_green_time, 'return_value', seconds)
            light.is_frozen.return_value = False
            lights.append(light)
        lights[0].get_stop_waypoints.return_value = [
            SimpleNamespace(road_id=37, lane_id=i) for i in (-1,-2,-3)]
        directory = MagicMock()
        (directory/'carla_traffic_signals.json').read_text.return_value = (
            '{"groups":[{"opendrive_id":"2432"},{"opendrive_id":"2433"},{"opendrive_id":"2434"}]}')
        traffic = CourseTraffic.__new__(CourseTraffic)
        traffic.node = Mock(args=SimpleNamespace(exit_green_seconds=30., map_dir=directory,
                                                 traffic_count=92), study_scene=None)
        traffic.node.ego.get_velocity.return_value = carla.Vector3D()
        actors = MagicMock()
        actors.filter.return_value = lights
        traffic.node.world.get_actors.return_value = actors
        traffic.report = {}
        traffic.spawn_dense = Mock()
        traffic.spawn()
        self.assertEqual([l.get_green_time() for l in lights], [30.,10.,10.])
        traffic.signal_timing.restore()
        self.assertEqual([l.get_green_time() for l in lights], [10.,10.,10.])
        for light in lights[1:]:
            light.set_green_time.assert_not_called()
        lights[0].get_stop_waypoints.return_value = []
        with self.assertRaisesRegex(RuntimeError, 'Unexpected R05'):
            traffic.spawn()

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
        traffic.node=SimpleNamespace(args=SimpleNamespace(ring_intervention=False),
            wmap=SimpleNamespace(get_waypoint=lambda _:start),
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
