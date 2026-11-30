import json,sys,time
from pathlib import Path
from types import SimpleNamespace
import carla
from shapely.geometry import Point,Polygon
sys.path.insert(0,'/home/a/carla_pp/tools')
from carla_bus_crossing_walkers import CrossingWalkers
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5)
vehicles=list(w.get_actors().filter('vehicle.*'))
assert len(vehicles)==1 and vehicles[0].get_velocity().length()<.05
assert not list(w.get_actors().filter('walker.*'))
node=SimpleNamespace(args=SimpleNamespace(host='localhost',port=2000),world=w,carla=c,result={},ego=vehicles[0],length=2500.,progress_m=-1000.,event=lambda *args,**kw:None)
inventory=json.load(open('/home/a/carla_pp/scenarios/bus/town05_bus_crosswalks.json'))
manager=CrossingWalkers(node,inventory,20261124)
if '--only-55' in sys.argv:manager.cases=((55,'before_arrival',1),)
result={'success':False,'errors':[],'purpose':'isolated actual CrossingWalkers integration; stationary bus, no NPCs'}
try:
 manager.spawn()
 if '--spawn-only' not in sys.argv:
  for _ in range(20):w.wait_for_tick(5)
  for cycle in range(2):
   for index in sorted({r['crossing']['native_index'] for r in manager.rows},key=lambda index:next(r['crossing']['route_distance_m'] for r in manager.rows if r['crossing']['native_index']==index)):
    peers=[r for r in manager.rows if r['crossing']['native_index']==index];row=peers[0]
    gap=70 if row['mode']=='before_arrival' else 40
    node.progress_m=cycle*node.length+row['crossing']['route_distance_m']-gap
    start=w.get_snapshot().timestamp.elapsed_seconds
    while not all(r['state']=='finished' and r['cycle']==cycle for r in peers):
     w.wait_for_tick(5);manager.sample()
     if w.get_snapshot().timestamp.elapsed_seconds-start>100:raise RuntimeError(f'Manager crossing timeout: {index}/{cycle}')
    node.progress_m=cycle*node.length+row['crossing']['route_distance_m']+25
    w.wait_for_tick(5);manager.sample()
  manager.validate_completion(2)
 result['success']=True
except Exception as exc:result['errors'].append(repr(exc))
finally:
 result['manager_report']=manager.report
 try:manager.cleanup()
 except Exception as exc:result['errors'].append(repr(exc));result['success']=False
 w.wait_for_tick(5)
 result['remaining_walkers']=[a.id for a in w.get_actors().filter('walker.*')]
 result['remaining_controllers']=[a.id for a in w.get_actors().filter('controller.ai.walker')]
 # Independent post-cleanup ground audit, without actor self-occlusion.
 polygons={row['id']:Polygon(next(c['polygon'] for c in inventory['crossings'] if c['native_index']==row['crosswalk'])) for row in manager.report['walkers']}
 ground_cache={};bad=[]
 for sample in manager.report['samples']:
  xyz=tuple(sample['xyz'])
  if xyz not in ground_cache:
   point=carla.Location(*xyz)
   ground_cache[xyz]=next((str(h.label) for h in w.cast_ray(point+carla.Location(z=3),point-carla.Location(z=3)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)
  ground=ground_cache[xyz]
  if ground is None or (ground in ('Roads','RoadLines') and polygons[sample['id']].distance(Point(xyz[0],xyz[1]))>.1):bad.append(sample)
 result['ground_audit']={'unique_positions':len(ground_cache),'bad_samples':bad}
 if bad:result['success']=False;result['errors'].append('Post-cleanup road/crosswalk audit failed')
 name='pedestrian-manager-spawn' if '--spawn-only' in sys.argv else 'pedestrian-manager-two-cycles'
 if '--only-55' in sys.argv:name+='-55-physical-road'
 Path('/home/a/carla_pp/docs/validation/realistic-20261124/'+name+'.json').write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps({k:v for k,v in result.items() if k!='manager_report'}))
