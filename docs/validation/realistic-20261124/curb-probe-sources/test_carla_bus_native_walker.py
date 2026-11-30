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

    def release(self, motion):
        motion.update(0., release=True)
        self.assertFalse(any(c[0]=='start' for c in self.calls))
        self.actor.location = carla.Location(-.4, 0, 1)
        motion.update(1.5)
        motion.update(1.9)
        self.assertEqual(motion.state, 'ready')
        self.assertFalse(any(c[0]=='goal' for c in self.calls))
        motion.update(2., release=True)

    def test_release_requires_approach_and_collision_restoration(self):
        motion = self.make_motion()
        self.release(motion)
        self.assertEqual(motion.state, 'crossing')
        labels = [c[0] for c in self.calls]
        self.assertLess(labels.index('start'), labels.index('collision'))
        self.assertLess(labels.index('collision'), labels.index('goal'))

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
        self.actor.location = carla.Location(11.7, 0, 1)
        self.assertEqual(motion.update(12.), 'leaving')
        self.assertNotIn(('stop',), self.calls)
        self.actor.location = carla.Location(11.7, 4.2, 1)
        self.assertEqual(motion.update(16.), 'finished')

    def test_physical_road_uses_native_only_at_exit_curb(self):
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
        self.assertTrue(motion.active)
        self.assertIn(('start',),self.calls)
        self.assertIn(('collision',True),self.calls)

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
        self.actor.location=carla.Location(11.7,.5,1.)
        self.assertEqual(motion.update(12.),'leaving')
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
