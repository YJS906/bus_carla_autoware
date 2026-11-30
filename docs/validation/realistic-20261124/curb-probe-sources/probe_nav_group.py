import carla,json,math,sys
from pathlib import Path
from shapely.geometry import Point,Polygon
sys.path.insert(0,'/home/a/carla_pp/tools')
from carla_bus_crossing_walkers import sidewalk_approach,footprint
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5)
vehicles=list(w.get_actors().filter('vehicle.*'))
assert len(vehicles)==1 and vehicles[0].get_velocity().length()<.05
assert not list(w.get_actors().filter('walker.*'))
w.set_pedestrians_seed(20261124);w.set_pedestrians_cross_factor(0.)
fixture=next(x for x in json.load(open('/home/a/carla_pp/scenarios/bus/town05_bus_crosswalks.json'))['crossings'] if x['native_index']==61)
area=Polygon([(p[0],p[1]) for p in fixture['polygon']]);ends=[carla.Location(e['x'],e['y'],e['z']) for e in fixture['sidewalk_ends']]
if int(sys.argv[1]):ends.reverse()
dx,dy=ends[1].x-ends[0].x,ends[1].y-ends[0].y;length=math.hypot(dx,dy);dx/=length;dy/=length
rows=[];owned=[];report={'seed':20261124,'cross_factor':0,'reverse':int(sys.argv[1]),'success':False,'errors':[],'rows':[],'minimum_pair_gap_m':float('inf')}
for i,offset in enumerate((-.9,0,.9)):
 path=[p+carla.Location(x=-dy*offset,y=dx*offset) for p in ends];staging=[sidewalk_approach(w,path[0],path[1]),sidewalk_approach(w,path[1],path[0])]
 rows.append({'path':path,'staging':staging,'ordinal':i,'controller':None,'samples':[],'done':False,'released':False})
try:
 for row in rows:
  bp=w.get_blueprint_library().find('walker.pedestrian.0044');bp.set_attribute('is_invincible','false')
  row['actor']=w.spawn_actor(bp,carla.Transform(row['staging'][0]+carla.Location(z=1),carla.Rotation(yaw=math.degrees(math.atan2(dy,dx)))));owned.append(row['actor'].id)
 for _ in range(20):w.wait_for_tick(5)
 deadline=w.get_snapshot().timestamp.elapsed_seconds+15
 while True:
  snap=w.wait_for_tick(5);all_ready=True
  for row in rows:
   a=row['actor'];pos=a.get_location();target=row['path'][0];vx,vy=target.x-pos.x,target.y-pos.y;distance=math.hypot(vx,vy)
   if distance<=.5:a.apply_control(carla.WalkerControl(speed=0.))
   else:
    all_ready=False;a.apply_control(carla.WalkerControl(direction=carla.Vector3D(vx/distance,vy/distance,0),speed=1.3))
  if all_ready:break
  if snap.timestamp.elapsed_seconds>deadline:raise RuntimeError('Physical group approach failed')
 for row in rows:
  ai=w.spawn_actor(w.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=row['actor']);owned.append(ai.id);row['controller']=ai
  w.wait_for_tick(5);ai.start();ai.set_max_speed(0.);row['actor'].set_collisions(True)
 for _ in range(20):w.wait_for_tick(5)
 start=w.get_snapshot().timestamp.elapsed_seconds
 while True:
  snap=w.wait_for_tick(5);now=snap.timestamp.elapsed_seconds
  for row in rows:
   a=row['actor'];ai=row['controller'];pos=a.get_location()
   if not row['released'] and now-start>=2*row['ordinal']:
    ai.go_to_location(row['staging'][1]);ai.set_max_speed(1.3);row['released']=True;row['release_time']=now
   beyond=(pos.x-row['path'][1].x)*dx+(pos.y-row['path'][1].y)*dy
   if row['released'] and not row['done'] and beyond>=math.hypot(a.bounding_box.extent.x,a.bounding_box.extent.y)+.5:
    ai.set_max_speed(0.);row['done']=True;row['arrival']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   sample={'t':now,'xyz':[pos.x,pos.y,pos.z]};row['samples'].append(sample)
   if len(row['samples'])>1:
    prev=row['samples'][-2]
    if math.dist(sample['xyz'],prev['xyz'])>1.3*(now-prev['t'])+.1:raise RuntimeError('Discontinuous group motion')
  for i in range(3):
   for j in range(i):
    gap=footprint(rows[i]['actor']).distance(footprint(rows[j]['actor']));report['minimum_pair_gap_m']=min(report['minimum_pair_gap_m'],gap)
    if gap<.01:raise RuntimeError('Walker footprints overlap')
  if all(row['done'] for row in rows):report['success']=True;break
  if now-start>60:raise RuntimeError('Group crossing timeout')
except Exception as exc:report['errors'].append(repr(exc))
finally:
 for row in rows:
  if row['controller']:
   try:row['controller'].stop()
   except Exception as exc:report['errors'].append(repr(exc))
 results=c.apply_batch_sync([carla.command.DestroyActor(i) for i in reversed(owned)],False);w.wait_for_tick(5)
 report['cleanup_errors']=[x.error for x in results if x.has_error()]
 for row in rows:
  bad=0
  for sample in row['samples']:
   p=carla.Location(*sample['xyz']);hits=w.cast_ray(p+carla.Location(z=2),p-carla.Location(z=3));ground=next((str(h.label) for h in hits if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)
   sample['ground']=ground
   if ground is None or (ground in ('Roads','RoadLines') and area.distance(Point(p.x,p.y))>.1):bad+=1
  labels=[]
  for x,y in row.get('arrival',[]):
   labels.append(next((str(h.label) for h in w.cast_ray(carla.Location(x,y,3),carla.Location(x,y,-1)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None))
  if bad or len(labels)!=8 or any(x!='Sidewalks' for x in labels):report['success']=False;report['errors'].append('Group crossing ground/arrival audit failed')
  report['rows'].append({k:v for k,v in row.items() if k not in ('actor','controller','path','staging')})
 Path(f'/home/a/carla_pp/docs/validation/realistic-20261124/pedestrian-nav-group-{sys.argv[1]}.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
