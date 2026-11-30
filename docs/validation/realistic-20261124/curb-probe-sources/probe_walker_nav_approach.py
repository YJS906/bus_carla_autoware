"""Isolated native navigation probe. Refuses populated/driving scenes.
Does not control the bus. Standard AI disables CharacterMovement; restore actor
collision BEFORE navigation release. This is not a rigid-body walking test.
"""
import carla,json,math,sys
from pathlib import Path
sys.path.insert(0,'/home/a/carla_pp/tools')
from shapely.geometry import Point,Polygon
from carla_bus_crossing_walkers import sidewalk_approach
index,reverse=map(int,sys.argv[1:3]);cross_factor=float(sys.argv[3])
r=json.load(open('/tmp/pedestrian2-first-walker.json'))
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5)
vehicles=list(w.get_actors().filter('vehicle.*'))
assert len(vehicles)<=1 and all(a.get_velocity().length()<.05 for a in vehicles), 'Not an isolated stationary scene'
assert not list(w.get_actors().filter('walker.*')), 'Existing pedestrians: refuse probe'
w.set_pedestrians_seed(20261124);w.set_pedestrians_cross_factor(cross_factor)
fixture=next(x for x in json.load(open('/home/a/carla_pp/scenarios/bus/town05_bus_crosswalks.json'))['crossings'] if x['native_index']==index)
ends=fixture['sidewalk_ends'][::(-1 if reverse else 1)]
ends=[carla.Location(e['x'],e['y'],e['z']) for e in ends]
staging=[sidewalk_approach(w,ends[0],ends[1]),sidewalk_approach(w,ends[1],ends[0])]
r['path']=[[e.x,e.y,e.z] for e in ends];r['sidewalk_staging']=[[e.x,e.y,e.z] for e in staging]
r['crosswalk']=index;r['reverse']=reverse;r['native_navigation_seed']=20261124;r['native_cross_factor']=cross_factor
area=Polygon([(p[0],p[1]) for p in fixture['polygon']]);owned=[];a=None;controller=None
report={'fixture':r,'motion':'native Recast/Detour kinematic, actor collision re-enabled before release','samples':[],'success':False,'errors':[]}
try:
 b=w.get_blueprint_library().find(r['blueprint']);b.set_attribute('role_name','isolated_nav_collision_probe');b.set_attribute('is_invincible','false')
 start=carla.Location(*r['sidewalk_staging'][0]);start.z+=1
 a=w.spawn_actor(b,carla.Transform(start,carla.Rotation(yaw=-90)));owned.append(a.id);w.wait_for_tick(5)
 approach_target=carla.Location(*r['path'][0]);approach_end=w.get_snapshot().timestamp.elapsed_seconds+15
 report['manual_approach_samples']=[]
 while True:
  snap=w.wait_for_tick(5);pos=a.get_location();dx,dy=approach_target.x-pos.x,approach_target.y-pos.y;distance=math.hypot(dx,dy)
  report['manual_approach_samples'].append({'t':snap.timestamp.elapsed_seconds,'xyz':[pos.x,pos.y,pos.z],'curb_distance_m':distance})
  if distance<=.5:break
  if snap.timestamp.elapsed_seconds>approach_end:raise RuntimeError('Physical sidewalk approach failed')
  a.apply_control(carla.WalkerControl(direction=carla.Vector3D(dx/distance,dy/distance,0),speed=r['speed_mps']))
 a.apply_control(carla.WalkerControl(speed=0.))
 controller=w.spawn_actor(w.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=a);owned.append(controller.id);w.wait_for_tick(5)
 report['handoff_samples']=[{'t':w.get_snapshot().timestamp.elapsed_seconds,'xyz':[a.get_location().x,a.get_location().y,a.get_location().z]}]
 controller.start();controller.set_max_speed(0.);a.set_collisions(True)
 for _ in range(20):
  snap=w.wait_for_tick(5);pos=a.get_location();entry={'t':snap.timestamp.elapsed_seconds,'xyz':[pos.x,pos.y,pos.z]};previous=report['handoff_samples'][-1]
  if math.dist(entry['xyz'],previous['xyz'])>r['speed_mps']*(entry['t']-previous['t'])+.1:raise RuntimeError('Discontinuous physical-to-navigation handoff')
  report['handoff_samples'].append(entry)
 pos=a.get_location();hits=w.cast_ray(pos+carla.Location(x=-1),pos+carla.Location(x=1))
 report['collision_query_labels']=[str(h.label) for h in hits]
 if not any(str(h.label)=='Pedestrians' for h in hits):raise RuntimeError('Walker is not visible to collision trace after enabling collisions')
 target=carla.Location(*r['sidewalk_staging'][1]);controller.go_to_location(target);controller.set_max_speed(r['speed_mps'])
 end=w.get_snapshot().timestamp.elapsed_seconds+60;previous=None
 while w.get_snapshot().timestamp.elapsed_seconds<end:
  snap=w.wait_for_tick(5);pos=a.get_location();t=snap.timestamp.elapsed_seconds
  distance=math.hypot(target.x-pos.x,target.y-pos.y)
  row={'frame':snap.frame,'t':t,'xyz':[pos.x,pos.y,pos.z],'remaining_m':distance,'velocity_mps':a.get_velocity().length()}
  report['samples'].append(row)
  if previous:
   delta=math.dist(row['xyz'],previous['xyz']);dt=t-previous['t']
   if dt<=0 or delta>r['speed_mps']*dt+.1:raise RuntimeError('Navigation motion discontinuity')
  previous=row
  curb=carla.Location(*r['path'][1]);origin=carla.Location(*r['path'][0]);length=math.hypot(curb.x-origin.x,curb.y-origin.y)
  beyond=((pos.x-curb.x)*(curb.x-origin.x)+(pos.y-curb.y)*(curb.y-origin.y))/length
  exit_margin=math.hypot(a.bounding_box.extent.x,a.bounding_box.extent.y)+.5
  if beyond>=exit_margin:
   report['arrival_beyond_curb_m']=beyond;report['required_exit_margin_m']=exit_margin
   report['arrival_footprint']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   controller.set_max_speed(0.)
   report['success']=True;break
 if not report['success']:raise RuntimeError('Did not reach opposite sidewalk')
except Exception as exc:
 report['errors'].append(repr(exc))
finally:
 if controller:
  try:controller.stop()
  except Exception as exc:report['errors'].append('stop: '+repr(exc))
 try:
  results=c.apply_batch_sync([carla.command.DestroyActor(i) for i in reversed(owned)],False);w.wait_for_tick(5)
  report['cleanup_errors']=[x.error for x in results if x.has_error()]
 except Exception as exc:report['errors'].append('cleanup: '+repr(exc))
 # Audit static ground after removing the owned walker: casting through the
 # collision-enabled actor during movement can occlude the ground itself.
 ground_failures=[]
 for row in report['samples']:
  pos=carla.Location(*row['xyz'])
  ground=[h for h in w.cast_ray(pos+carla.Location(z=2),pos-carla.Location(z=3)) if str(h.label) in ('Roads','RoadLines','Sidewalks')]
  row['ground']=str(ground[0].label) if ground else None
  if not ground or (row['ground'] in ('Roads','RoadLines') and area.distance(Point(pos.x,pos.y))>.1):ground_failures.append(row['frame'])
 if ground_failures or (report['samples'] and report['samples'][-1]['ground']!='Sidewalks'):
  report['success']=False;report['errors'].append('Static ground/crosswalk audit failed')
 report['ground_audit_failed_frames']=ground_failures
 if report.get('arrival_footprint'):
  labels=[]
  for x,y in report['arrival_footprint']:
   hits=w.cast_ray(carla.Location(x,y,3),carla.Location(x,y,-1))
   labels.append(next((str(h.label) for h in hits if str(h.label) in ('Roads','RoadLines','Sidewalks')),None))
  report['arrival_footprint_ground']=labels
  if any(x!='Sidewalks' for x in labels):report['success']=False;report['errors'].append('Arrival footprint is not entirely sidewalk')
 Path(f'/home/a/carla_pp/docs/validation/realistic-20261124/pedestrian-nav-approach-{index}-{reverse}-{cross_factor:g}.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({'success':report['success'],'errors':report['errors'],'last':report['samples'][-1] if report['samples'] else None,'collision_query_labels':report.get('collision_query_labels')}))
