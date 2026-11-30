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
for i,offset in enumerate((0.,1.2,-1.2)):
 shifted=[p+carla.Location(x=-dy*offset,y=dx*offset) for p in ends]
 start=sidewalk_approach(w,shifted[0],shifted[1])
 end=sidewalk_approach(w,ends[1],ends[0])+carla.Location(x=dx,y=dy)
 for n in range(21):
  f=n/20;point=ends[1]*(1-f)+end*f
  assert any(str(h.label)=='Sidewalks' for h in w.cast_ray(point+carla.Location(z=3),point-carla.Location(z=2))), 'Deeper egress not sidewalk'
 # Check the entire diagonal sidewalk approach before creating any actors.
 target=ends[0]-carla.Location(x=dx*.5,y=dy*.5)
 for n in range(21):
  f=n/20;point=start*(1-f)+target*f
  hits=w.cast_ray(point+carla.Location(z=3),point-carla.Location(z=2))
  assert any(str(h.label)=='Sidewalks' for h in hits), 'Queue approach is not sidewalk'
 rows.append({'path':ends,'staging':[start,end],'ordinal':i,'controller':None,'samples':[],'done':False,'released':False,'state':'waiting'})
leave_sign=1 if dx>0 else -1
for lateral in (-.6,0,.6,1.2,1.8,2.4,3.,3.6,4.2,4.8,5.4,6.):
 for depth in (1.2,1.5,1.8):
  p=ends[1]+carla.Location(x=dx*depth-dy*lateral*leave_sign,y=dy*depth+dx*lateral*leave_sign)
  assert any(str(h.label)=='Sidewalks' for h in w.cast_ray(p+carla.Location(z=3),p-carla.Location(z=2))), 'Departure strip not sidewalk'
try:
 for row in rows:
  bp=w.get_blueprint_library().find('walker.pedestrian.0044');bp.set_attribute('is_invincible','false')
  row['actor']=w.spawn_actor(bp,carla.Transform(row['staging'][0]+carla.Location(z=1),carla.Rotation(yaw=math.degrees(math.atan2(dy,dx)))));owned.append(row['actor'].id)
 for _ in range(20):w.wait_for_tick(5)
 start=w.get_snapshot().timestamp.elapsed_seconds
 while True:
  snap=w.wait_for_tick(5);now=snap.timestamp.elapsed_seconds
  for row in rows:
   a=row['actor'];pos=a.get_location();i=row['ordinal']
   if row['state']=='waiting' and (i==0 or rows[i-1].get('release_time',float('inf'))+2<=now):
    row['state']='approaching';row['approach_time']=now
   if row['state']=='approaching':
    target=row['path'][0];vx,vy=target.x-pos.x,target.y-pos.y;distance=math.hypot(vx,vy)
    if distance<=.5:
     a.apply_control(carla.WalkerControl(speed=0.))
     ai=w.spawn_actor(w.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=a);owned.append(ai.id);row['controller']=ai
     w.wait_for_tick(5);ai.start();ai.set_max_speed(0.);a.set_collisions(True);row['state']='preparing';row['ready_time']=now
    else:
     a.apply_control(carla.WalkerControl(direction=carla.Vector3D(vx/distance,vy/distance,0),speed=1.3))
     if now-row['approach_time']>15:raise RuntimeError('Physical queue approach failed')
   if row['state']=='preparing' and now-row['ready_time']>=.3:
    row['controller'].go_to_location(row['staging'][1]);row['controller'].set_max_speed(1.3);row['released']=True;row['release_time']=now;row['state']='crossing'
   beyond=(pos.x-row['path'][1].x)*dx+(pos.y-row['path'][1].y)*dy
   if row['state']=='crossing' and beyond>=math.hypot(a.bounding_box.extent.x,a.bounding_box.extent.y)+1.2:
    row['state']='leaving';row['leave_goal']=[pos.x-dy*(5.4-1.2*i)*leave_sign,pos.y+dx*(5.4-1.2*i)*leave_sign];row['controller'].go_to_location(carla.Location(*row['leave_goal'],row['staging'][1].z));row['arrival']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   if row['state']=='leaving':
    vx,vy=row['leave_goal'][0]-pos.x,row['leave_goal'][1]-pos.y;distance=math.hypot(vx,vy)
    if distance<1.35:
     row['controller'].set_max_speed(0.);row['controller'].stop();row['controller_stopped']=True;a.set_simulate_physics(True);a.set_collisions(True);a.apply_control(carla.WalkerControl(speed=0.));row['done']=True;row['state']='finished';row['departure']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   sample={'t':now,'xyz':[pos.x,pos.y,pos.z],'state':row['state']};row['samples'].append(sample)
   if len(row['samples'])>1:
    prev=row['samples'][-2]
    if math.dist(sample['xyz'],prev['xyz'])>1.3*(now-prev['t'])+.1:raise RuntimeError('Discontinuous queue motion')
  for i in range(3):
   for j in range(i):
    gap=footprint(rows[i]['actor']).distance(footprint(rows[j]['actor']));report['minimum_pair_gap_m']=min(report['minimum_pair_gap_m'],gap)
    if gap<.01:raise RuntimeError('Walker footprints overlap')
  if all(row['done'] for row in rows):report['success']=True;break
  if now-start>75:raise RuntimeError('Queue crossing timeout')
except Exception as exc:report['errors'].append(repr(exc))
finally:
 for row in rows:
  if row['controller'] and not row.get('controller_stopped'):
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
  for x,y in row.get('arrival',[])+row.get('departure',[]):
   labels.append(next((str(h.label) for h in w.cast_ray(carla.Location(x,y,3),carla.Location(x,y,-1)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None))
  if bad or len(labels)!=16 or any(x!='Sidewalks' for x in labels):report['success']=False;report['errors'].append('Group crossing ground/arrival audit failed')
  report['rows'].append({k:v for k,v in row.items() if k not in ('actor','controller','path','staging')})
 Path(f'/home/a/carla_pp/docs/validation/realistic-20261124/pedestrian-nav-queue-nativeexit-{sys.argv[1]}.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
