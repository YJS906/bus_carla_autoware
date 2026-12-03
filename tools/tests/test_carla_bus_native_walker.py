import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import carla
from shapely.geometry import Polygon

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_native_walker import NativeCrossingMotion, NativeWalkerPump


class Actor:
    bounding_box = carla.BoundingBox(carla.Location(), carla.Vector3D(.3, .3, .9))

    def __init__(self, calls):
        self.location = carla.Location(-2, 0, 1)
        self.calls = calls

    def get_location(self):
        return self.location

    def get_transform(self):
        return carla.Transform(self.location)

    def apply_control(self, control):
        self.calls.append(('physical_speed', control.speed))

    def set_collisions(self, enabled):
        self.calls.append(('collision', enabled))

    def set_simulate_physics(self, enabled):
        self.calls.append(('physics', enabled))


class Controller:
    def __init__(self, calls):
        self.calls = calls

    def start(self):
        self.calls.append(('start',))

    def stop(self):
        self.calls.append(('stop',))

    def set_max_speed(self, speed):
        self.calls.append(('native_speed', speed))

    def go_to_location(self, goal):
        self.calls.append(('goal', goal))


class NativeMotionTest(unittest.TestCase):
    def make_motion(self, departure=0):
        self.calls = []
        self.actor = Actor(self.calls)
        self.motion = NativeCrossingMotion(
            self.actor, Controller(self.calls), [carla.Location(), carla.Location(10, 0)],
            carla.Location(13, 0), Polygon([(0,-1),(10,-1),(10,1),(0,1)]),
            1.3, apply_control=self.actor.apply_control, departure_distance=departure)
        self.motion.start_approach(0.)
        return self.motion

    def test_snapshot_pose_is_used_with_snapshot_time(self):
        motion=self.make_motion()
        frozen=SimpleNamespace(get_transform=lambda:carla.Transform(carla.Location(-2,0,1)))
        # Actor cache may already contain a later frame while this snapshot is
        # being processed. It must not be paired with the older timestamp.
        self.actor.location=carla.Location(20,0,1)
        motion.update(.1,snapshot_state=frozen)
        self.assertEqual(motion.previous[1],(-2.,0.,1.))
        jumped=SimpleNamespace(get_transform=lambda:carla.Transform(carla.Location(20,0,1)))
        with self.assertRaisesRegex(RuntimeError,'Discontinuous pedestrian motion'):
            motion.update(.15,snapshot_state=jumped)

    def release(self, motion):
        motion.update(0., release=True)
        self.assertFalse(any(c[0]=='start' for c in self.calls))
        self.actor.location = carla.Location(-.4, 0, 1)
        motion.update(1.5)
        motion.update(1.9)
        self.assertEqual(motion.state, 'ready')
        self.assertFalse(any(c[0]=='goal' for c in self.calls))
        motion.update(2., release=True)

    def test_precise_curb_start_does_not_release_from_old_half_metre_zone(self):
        motion = self.make_motion()
        motion.curb_arrival_distance = .1
        self.actor.location = carla.Location(-.4, 0, 1)
        motion.update(1.5, release=True)
        self.assertEqual(motion.state, 'approaching')
        self.assertNotIn(('start',), self.calls)
        self.actor.location = carla.Location(-.05, 0, 1)
        motion.update(2.)
        motion.update(2.4, release=True)
        self.assertEqual(motion.state, 'crossing')
        self.assertEqual(self.calls.count(('start',)), 1)

    def test_sidewalk_waypoint_is_reached_before_curb_release(self):
        motion = self.make_motion()
        motion.approach_waypoints = [carla.Location(-2, 2, 1)]
        motion.update(0., release=True)
        self.assertEqual(motion.state, 'approaching')
        self.assertNotIn(('start',), self.calls)
        self.actor.location = carla.Location(-2, 1.95, 1)
        motion.update(2.)
        self.assertFalse(motion.approach_waypoints)
        self.assertEqual(motion.state, 'approaching')
        self.actor.location = carla.Location(-.4, 0, 1)
        motion.update(4.)
        motion.update(4.4, release=True)
        self.assertEqual(motion.state, 'crossing')

    def test_release_requires_approach_and_collision_restoration(self):
        motion = self.make_motion()
        self.release(motion)
        self.assertEqual(motion.state, 'crossing')
        labels = [c[0] for c in self.calls]
        self.assertLess(labels.index('start'), labels.index('collision'))
        self.assertLess(labels.index('collision'), labels.index('goal'))

    def test_wrong_way_crossing_cannot_evade_painted_road_guard(self):
        motion=self.make_motion()
        motion.is_sidewalk=lambda p: abs(p.y)<.5 and p.x<0
        self.release(motion)
        self.actor.location=carla.Location(-.4,2,1)
        with self.assertRaisesRegex(RuntimeError,'left the painted crossing'):
            motion.update(4.)

    def test_presentation_walker_clears_paint_before_parking_on_sidewalk(self):
        motion = self.make_motion()
        motion.physical_road = True
        motion.clear_marked_exit = True
        motion.is_sidewalk = lambda point: point.x > 9.5
        motion.state = 'crossing'
        motion.since = 0.
        self.actor.location = carla.Location(10.1, 0, 1)
        self.assertEqual(motion.update(1.), 'crossing')
        self.actor.location = carla.Location(10.5, 0, 1)
        self.assertEqual(motion.update(1.5), 'leaving')
        self.actor.location = carla.Location(11., 0, 1)
        self.assertEqual(motion.update(2.), 'finished')

    def test_oblique_exit_uses_measured_sidewalk_before_surveyed_endpoint(self):
        motion = self.make_motion()
        motion.physical_road = True
        motion.clear_marked_exit = True
        motion.is_sidewalk = lambda point: point.y > 1.0
        motion.state = 'crossing'
        motion.since = 0.
        self.actor.location = carla.Location(8.5, 1.4, 1)
        self.assertEqual(motion.update(1.), 'leaving')

    def test_physical_group_reaches_departure_strip_before_turning(self):
        motion=self.make_motion(departure=3.6)
        motion.physical_road=True
        motion.is_sidewalk=lambda p: True
        motion.state='crossing'
        motion.since=0.
        self.actor.location=carla.Location(10.7,0,1)
        motion.update(1.)
        self.assertEqual(motion.state,'crossing')
        self.actor.location=carla.Location(12.,0,1)
        motion.update(2.5)
        self.assertEqual(motion.state,'leaving')

    def test_sidewalk_queue_does_not_start_navigation_behind_the_curb(self):
        motion = self.make_motion()
        motion.approach_target = carla.Location(-.8,0)
        motion.update(0.)
        self.actor.location = carla.Location(-1.2,0,1)
        motion.update(1.)
        motion.update(1.4)
        self.assertEqual(motion.state,'ready')
        self.assertFalse(motion.active)
        self.assertNotIn(('start',),self.calls)
        motion.start_curb_approach(1.5)
        motion.update(1.5)
        self.actor.location = carla.Location(-.4,0,1)
        motion.update(2.5)
        motion.update(2.9)
        self.assertEqual(motion.state,'ready')
        self.assertFalse(motion.active)
        self.assertFalse(any(c[0]=='goal' for c in self.calls))
        motion.update(3.,release=True)
        self.assertEqual(motion.state,'crossing')

    def test_native_route_is_not_started_during_long_sidewalk_wait(self):
        motion=self.make_motion()
        motion.update(0.)
        self.actor.location=carla.Location(-.4,0,1)
        motion.update(1.5)
        motion.update(120.)
        self.assertEqual(motion.state,'ready')
        self.assertNotIn(('start',),self.calls)
        motion.update(120.1,release=True)
        self.assertTrue(motion.active)
        self.assertEqual(self.calls.count(('start',)),1)
        self.assertTrue(any(c[0]=='goal'for c in self.calls))

    def test_crossing_refreshes_only_owned_goal_until_full_body_completion(self):
        motion = self.make_motion()
        self.release(motion)
        initial_goals = len([c for c in self.calls if c[0] == 'goal'])
        motion.update(2.5)
        self.assertEqual(len([c for c in self.calls if c[0] == 'goal']), initial_goals)
        motion.update(3.1)
        goals = [c[1] for c in self.calls if c[0] == 'goal']
        self.assertEqual(len(goals), initial_goals + 1)
        self.assertTrue(all(g == motion.goal for g in goals))
        self.assertEqual(self.calls.count(('start',)), 1)
        self.assertNotIn(('collision', False), self.calls)
        self.actor.location = carla.Location(10.95, 0, 1)
        motion.update(13.)
        self.assertEqual(motion.state, 'finished')
        self.calls.clear()
        motion.update(14.)
        self.assertFalse(any(c[0] == 'goal' for c in self.calls))

    def test_completion_requires_whole_body_exit_and_restores_physics(self):
        motion = self.make_motion()
        self.release(motion)
        self.actor.location = carla.Location(9.9, 0, 1)
        self.assertEqual(motion.update(10.), 'crossing')
        self.actor.location = carla.Location(10.95, 0, 1)
        self.assertEqual(motion.update(11.), 'finished')
        self.assertIn(('stop',), self.calls)
        self.assertIn(('physics', True), self.calls)
        self.calls.clear()
        motion.update(11.1)
        self.assertEqual(self.calls, [('physical_speed', 0.)])

    def test_group_departure_keeps_walking_after_road_clear(self):
        motion = self.make_motion(5.4)
        self.release(motion)
        self.actor.location = carla.Location(13., 0, 1)
        self.assertEqual(motion.update(13.), 'leaving')
        self.assertIn(('stop',), self.calls)
        self.assertFalse(motion.active)
        self.assertAlmostEqual(self.calls[-1][1],1.3,places=6)
        self.assertEqual(self.calls[-1][0],'physical_speed')
        self.actor.location = carla.Location(13., 4.2, 1)
        self.assertEqual(motion.update(17.), 'finished')

    def test_physical_road_keeps_collision_enabled_motion_through_exit_curb(self):
        motion=self.make_motion()
        motion.physical_road=True
        motion.update(0.)
        self.actor.location=carla.Location(-.4,0,1)
        motion.update(1.5)
        motion.update(1.9)
        motion.update(2.,release=True)
        self.assertEqual(motion.state,'crossing')
        self.assertFalse(any(call[0]=='start' for call in self.calls))
        self.actor.location=carla.Location(9.3,0,1)
        motion.update(10.)
        self.assertFalse(motion.active)
        self.assertNotIn(('start',),self.calls)
        self.assertNotIn(('collision',False),self.calls)
        self.assertNotIn(('physics',False),self.calls)
        self.assertEqual(self.calls[-1][0],'physical_speed')
        self.assertAlmostEqual(self.calls[-1][1],1.3,places=6)
        self.assertEqual(motion.state,'crossing')

    def test_physical_return_exit_command_keeps_pointing_to_surveyed_goal(self):
        calls=[];actor=Actor(calls);actor.location=carla.Location(24.49,-100.913,1.)
        controls=[]
        motion=NativeCrossingMotion(actor,Controller(calls),
            [carla.Location(40.106,-100.694),carla.Location(23.754,-100.920)],
            carla.Location(21.754,-100.948),
            Polygon([(23,-102),(41,-102),(41,-99),(23,-99)]),1.3,
            apply_control=controls.append,physical_road=True,
            is_sidewalk=lambda point:point.x<23.7)
        motion.state='crossing';motion.since=0.
        self.assertEqual(motion.update(12.),'crossing')
        self.assertLess(controls[-1].direction.x,-.99)
        self.assertGreater(controls[-1].speed,0.)
        self.assertNotIn(('start',),calls)
        # Reaching the curb with one vertex still on the road is not completion.
        actor.location=carla.Location(23.5,-100.93,1.)
        self.assertEqual(motion.update(13.),'crossing')
        actor.location=carla.Location(23.3,-100.93,1.)
        self.assertEqual(motion.update(14.),'finished')

    def test_diagonal_exit_requires_every_body_vertex_on_sidewalk(self):
        motion=self.make_motion()
        self.release(motion)
        motion.physical_road=True
        motion.is_sidewalk=lambda point:point.x>9.
        self.actor.location=carla.Location(9.2,0.,1.)
        self.assertEqual(motion.update(10.),'crossing')
        self.actor.location=carla.Location(9.5,0.,1.)
        self.assertEqual(motion.update(11.),'finished')

    def test_departure_goal_uses_fixed_sidewalk_anchor(self):
        motion=self.make_motion(5.4)
        motion.departure_anchor=carla.Location(11.5,0.,0.)
        self.release(motion)
        self.actor.location=carla.Location(13.,.5,1.)
        self.assertEqual(motion.update(13.),'leaving')
        self.assertAlmostEqual(motion.departure_goal.x,11.5)
        self.assertAlmostEqual(motion.departure_goal.y,5.4,places=5)

    def test_off_paint_requires_positive_sidewalk_evidence(self):
        motion = self.make_motion()
        self.actor.location = carla.Location(5, 2, 1)
        motion.is_sidewalk = lambda position: True
        motion.update(1.)
        motion.is_sidewalk = lambda position: False
        with self.assertRaisesRegex(RuntimeError, 'painted crossing'):
            motion.update(1.1)

    def test_off_crosswalk_and_discontinuous_motion_fail(self):
        motion = self.make_motion()
        self.actor.location = carla.Location(5, 2, 1)
        with self.assertRaisesRegex(RuntimeError, 'painted crossing'):
            motion.update(10.)
        motion = self.make_motion()
        motion.update(0.)
        self.actor.location = carla.Location(5, 0, 1)
        with self.assertRaisesRegex(RuntimeError, 'Discontinuous'):
            motion.update(.1)


class NativePumpTest(unittest.TestCase):
    def test_navigation_failure_is_not_silently_ignored(self):
        def fail(timeout):
            raise RuntimeError('snapshot stream failed')
        report={}
        pump=NativeWalkerPump(SimpleNamespace(wait_for_tick=fail),report)
        pump.start()
        pump.thread.join(1.)
        with self.assertRaisesRegex(RuntimeError,'snapshot stream failed'):
            pump.check()
        self.assertEqual(report['error'],'snapshot stream failed')
        pump.stop()


if __name__ == '__main__':
    unittest.main()
