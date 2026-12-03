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
    def test_midblock_stop_credit_matches_one_fresh_pedestrian(self):
        ns = SimpleNamespace
        header = ns(stamp=ns(sec=10, nanosec=0))
        object_id = ns(uuid=list(range(16)))
        walker = ns(object_id=object_id, classification=[ns(label=7, PEDESTRIAN=7, probability=1.)],
                    kinematics=ns(initial_pose_with_covariance=ns(pose=ns(position=ns(x=3., y=-5.)))))
        risk = ns(object_id=object_id, is_safe=False)
        factor = ns(behavior=3, STOP=3, safety_factors=ns(factors=[risk]))
        message = ns(header=header, factors=[factor])
        objects = ns(header=header, objects=[walker, walker])
        node = ns(world=None, result={}, get_clock=lambda: ns(now=lambda: ns(nanoseconds=10**10)),
                  last={'objects': objects}, latest_factors={'obstacle_stop': message})
        walkers = CrossingWalkers(node, {}, 1)
        actor = Actor(carla.Location(3., 5.))
        def observe():
            walkers.record_midblock_stop_cause(actor, actor.get_location(), 95)
            return walkers.report.get('midblock_stop_cause')
        self.assertIsNone(observe())
        objects.objects.pop()
        header.stamp.sec = 9
        self.assertIsNone(observe())
        header.stamp.sec = 10
        risk.is_safe = True
        self.assertIsNone(observe())
        risk.is_safe = False
        self.assertEqual(observe()['object_uuid'], bytes(range(16)).hex())

    def test_group_spacing_uses_observed_progress_in_each_direction(self):
        actor = Actor(carla.Location(14., 2.))
        snapshot = SimpleNamespace(find=lambda _: actor)
        row = dict(actor=actor, state='crossing',
                   path=[carla.Location(10., 2.), carla.Location(20., 2.)])
        self.assertFalse(CrossingWalkers.predecessor_has_space(row, snapshot))
        actor.location.x = 16.
        self.assertTrue(CrossingWalkers.predecessor_has_space(row, snapshot))
        row['path'].reverse()
        self.assertFalse(CrossingWalkers.predecessor_has_space(row, snapshot))
        row['state'] = 'leaving'
        self.assertTrue(CrossingWalkers.predecessor_has_space(row, snapshot))

    def test_departure_goals_follow_arrival_order_not_spawn_order(self):
        walkers=CrossingWalkers(SimpleNamespace(world=None,result={}),{},1)
        rows=[dict(actor=SimpleNamespace(id=i),crossing={'native_index':61},cycle=0) for i in range(3)]
        self.assertAlmostEqual(walkers.departure_distance(rows[1]),8.4)
        self.assertAlmostEqual(walkers.departure_distance(rows[2]),6.)
        self.assertAlmostEqual(walkers.departure_distance(rows[0]),3.6)
        self.assertAlmostEqual(walkers.departure_distance(rows[1]),8.4)
        rows[0]['cycle']=1
        self.assertAlmostEqual(walkers.departure_distance(rows[0]),8.4)

    def test_group_prepares_before_first_person_is_released(self):
        snapshot=SimpleNamespace(timestamp=SimpleNamespace(elapsed_seconds=100.),frame=1)
        world=SimpleNamespace(get_snapshot=lambda:snapshot,
            get_actors=lambda:SimpleNamespace(filter=lambda _:[]))
        ego=Actor(carla.Location(-30,0))
        node=SimpleNamespace(world=world,result={},ego=ego,length=2000.,progress_m=0.,
                             event=lambda *args,**kwargs:None)
        walkers=CrossingWalkers(node,{},1)
        walkers.enabled=True;walkers.nav_pump=SimpleNamespace(check=lambda:None)
        walkers.survey_segment=lambda *args:None
        crossing={'native_index':61,'route_distance_m':50.,
                  'polygon':[[0,-1.25],[20,-1.25],[20,1.25],[0,1.25]]}
        class Motion:
            state='staging';length=20.;active=False
            approach_target=carla.Location()
            approach_waypoints=[]
            def start_approach(self,now):self.state='approaching'
            def update(self,now,release=False,snapshot_state=None):
                assert not release
                return self.state
        for i,offset in enumerate((0.,.7,-.7)):
            actor=Actor(carla.Location(-2,offset));actor.id=100+i
            walkers.rows.append(dict(actor=actor,crossing=crossing,cycle=0,ordinal=i,
                count=3,speed=1.3,mode='group',motion=Motion(),started=None,
                path=[carla.Location(0,offset),carla.Location(20,offset)]))
        snapshot.find=lambda actor_id: next(SimpleNamespace(get_transform=r["actor"].get_transform)
            for r in walkers.rows if r["actor"].id==actor_id)
        walkers.sample()
        self.assertEqual([r['state'] for r in walkers.rows],['approaching']*3)
        self.assertTrue(all(r['started'] is None for r in walkers.rows))
        self.assertEqual(len([e for e in walkers.report['events']
                              if e['event']=='sidewalk_approach_started']),3)

    def test_bus_route_turn_into_crossing_is_not_ignored(self):
        vehicle = Actor(carla.Location(0, 10))
        vehicle.get_velocity = lambda: carla.Vector3D(3, 0, 0)
        walkers = CrossingWalkers(SimpleNamespace(world=None, result={}, ego=vehicle), {}, 1)
        crossing = {'polygon': [[-1,-1],[1,-1],[1,1],[-1,1]]}
        self.assertFalse(walkers.approaches(crossing,[vehicle])[0].approaching)
        observations = walkers.approaches(crossing,[vehicle],ego_route_gap_m=20)
        self.assertTrue(observations[0].approaching)
        self.assertFalse(safe_to_enter(observations))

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
