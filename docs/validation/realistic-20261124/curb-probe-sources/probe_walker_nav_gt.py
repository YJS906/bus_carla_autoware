"""Isolated native navigation probe. Refuses populated/driving scenes.
Does not control the bus. Standard AI disables CharacterMovement; restore actor
collision BEFORE navigation release. This is not a rigid-body walking test.
"""
import carla,json,math,sys,importlib.util
from std_msgs.msg import Header
spec=importlib.util.spec_from_file_location('nav_gt', '/tmp/nav-gt-test/src/autoware_carla_interface/modules/ground_truth_objects.py')
gt=importlib.util.module_from_spec(spec);spec.loader.exec_module(gt)
converter=gt.GroundTruthObjects()
from pathlib import Path
sys.path.insert(0,'/home/a/carla_pp/tools')
from shapely.geometry import Point,Polygon
r=json.load(open('/tmp/pedestrian2-first-walker.json'))
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5)
vehicles=list(w.get_actors().filter('vehicle.*'))
assert len(vehicles)<=1 and all(a.get_velocity().length()<.05 for a in vehicles), 'Not an isolated stationary scene'
assert not list(w.get_actors().filter('walker.*')), 'Existing pedestrians: refuse probe'
fixture=next(x for x in json.load(open('/tmp/nav-gt-test/town05_bus_crosswalks.json'))['crossings'] if x['native_index']==46)
area=Polygon([(p[0],p[1]) for p in fixture['polygon']]);owned=[];a=None;controller=None
report={'fixture':r,'motion':'native Recast/Detour kinematic, actor collision re-enabled before release','samples':[],'success':False,'errors':[]}
try:
 b=w.get_blueprint_library().find(r['blueprint']);b.set_attribute('role_name','isolated_nav_collision_probe');b.set_attribute('is_invincible','false')
 start=carla.Location(*r['sidewalk_staging'][0]);start.z+=1
 a=w.spawn_actor(b,carla.Transform(start,carla.Rotation(yaw=-90)));owned.append(a.id);w.wait_for_tick(5)
 controller=w.spawn_actor(w.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=a);owned.append(controller.id);w.wait_for_tick(5)
 controller.start();controller.set_max_speed(0.);a.set_collisions(True)
 for _ in range(20):w.wait_for_tick(5)
 pos=a.get_location();hits=w.cast_ray(pos+carla.Location(x=-1),pos+carla.Location(x=1))
 report['collision_query_labels']=[str(h.label) for h in hits]
 if not any(str(h.label)=='Pedestrians' for h in hits):raise RuntimeError('Walker is not visible to collision trace after enabling collisions')
 target=carla.Location(*r['sidewalk_staging'][1]);controller.go_to_location(target);controller.set_max_speed(r['speed_mps'])
 end=w.get_snapshot().timestamp.elapsed_seconds+60;previous=None
 while w.get_snapshot().timestamp.elapsed_seconds<end:
  snap=w.wait_for_tick(5);pos=a.get_location();t=snap.timestamp.elapsed_seconds
  state=snap.find(a.id);pos=state.get_transform().location
  actors=list(w.get_actors())
  assert next(x for x in actors if x.id==controller.id).parent.id==a.id
  converted=converter.build(actors,snap,vehicles[0].id,Header(frame_id='map'))
  ped=next(o for o in converted.objects if o.classification[0].label==gt.ObjectClassification.PEDESTRIAN)
  speed=gt.np.linalg.norm(gt.vector(ped.kinematics.twist_with_covariance.twist.linear))
  distance=math.hypot(target.x-pos.x,target.y-pos.y)
  row={'frame':snap.frame,'t':t,'xyz':[pos.x,pos.y,pos.z],'remaining_m':distance,'velocity_mps':state.get_velocity().length(), 'converted_speed_mps':float(speed), 'stationary':ped.kinematics.is_stationary}
  report['samples'].append(row)
  if previous:
   delta=math.dist(row['xyz'],previous['xyz']);dt=t-previous['t']
   expected=delta/dt
   row['pose_delta_speed_mps']=expected
   if abs(speed-expected)>.01:raise RuntimeError('GT velocity does not match observed displacement')
   if expected>.1 and ped.kinematics.is_stationary:raise RuntimeError('Moving walker incorrectly stationary')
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
 Path('/tmp/nav-gt-test/live-result.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({'success':report['success'],'errors':report['errors'],'last':report['samples'][-1] if report['samples'] else None,'collision_query_labels':report.get('collision_query_labels')}))
