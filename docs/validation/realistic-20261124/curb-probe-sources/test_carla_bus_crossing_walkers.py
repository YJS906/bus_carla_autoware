"""Run with the CARLA Python environment; transition contracts, not live-road proof."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import carla
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_crossing_walkers import CrossingWalkers, sidewalk_approach
from carla_bus_crossing_policy import safe_to_enter


class Actor:
    id=7
    is_alive=True
    bounding_box=carla.BoundingBox(carla.Location(),carla.Vector3D(.3,.3,.9))
    def __init__(self, location):self.location=location;self.controls=[]
    def get_location(self):return self.location
    def get_transform(self):return carla.Transform(self.location)
    def get_velocity(self):return carla.Vector3D()
    def apply_control(self,control):self.controls.append(control)


class CrossingWalkersTest(unittest.TestCase):
    def test_departing_front_does_not_hide_rear_body_on_crosswalk(self):
        vehicle = Actor(carla.Location(2, 0))
        vehicle.bounding_box = carla.BoundingBox(carla.Location(), carla.Vector3D(2, .3, .8))
        walkers = CrossingWalkers(SimpleNamespace(world=None, result={}), {}, 1)
        observations = walkers.approaches(
            {'polygon': [[-1, -1], [1, -1], [1, 1], [-1, 1]]}, [vehicle])
        self.assertFalse(observations[0].approaching)
        self.assertEqual(observations[0].distance_to_crossing_m, 0)
        self.assertFalse(safe_to_enter(observations))

    def test_return_queue_reverses_without_changing_actor_identity(self):
        walkers=CrossingWalkers(SimpleNamespace(world=None,result={}),{},1)
        rows=[{'ordinal':i,'count':3,'cycle':0} for i in range(3)]
        self.assertEqual([walkers.rank(r) for r in rows],[0,1,2])
        for row in rows:row['cycle']=1
        self.assertEqual([walkers.rank(r) for r in rows],[2,1,0])

    def test_road_crossing_without_sidewalk_exit_is_incomplete(self):
        walkers=CrossingWalkers(SimpleNamespace(world=None,result={}),{},1)
        walkers.rows=[{'actor':Actor(carla.Location())}]
        walkers.report['events']=[dict(event='finished',id=7,cycle=0)]
        with self.assertRaises(RuntimeError):walkers.validate_completion(1)
        self.assertFalse(walkers.report['physical_crossings_complete'])
        walkers.report['events'].append(dict(event='sidewalk_exit_finished',id=7,cycle=0))
        walkers.validate_completion(1)
        self.assertTrue(walkers.report['physical_crossings_complete'])

    def test_missing_sidewalk_fails_before_spawn(self):
        world=SimpleNamespace(cast_ray=lambda *_:[])
        with self.assertRaises(ValueError):
            sidewalk_approach(world,carla.Location(),carla.Location(10,0))

    def test_cleanup_does_not_depend_on_fresh_actor_snapshot(self):
        calls=[]
        client=SimpleNamespace(apply_batch_sync=lambda commands,tick:
            calls.append((commands,tick)) or [SimpleNamespace(error='')])
        walkers=CrossingWalkers(SimpleNamespace(world=None,result={},carla=client),{},1)
        walkers.rows=[{'actor':SimpleNamespace(id=123,is_alive=False)}]
        walkers.cleanup()
        self.assertEqual(len(calls[0][0]),1)
        self.assertFalse(calls[0][1])
        self.assertEqual(walkers.rows,[])


if __name__=='__main__':unittest.main()
