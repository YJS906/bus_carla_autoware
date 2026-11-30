import carla,json,math,sys
from pathlib import Path
from shapely.geometry import Point,Polygon
sys.path.insert(0,'/home/a/carla_pp/tools')
from carla_bus_crossing_walkers import sidewalk_approach,footprint
from carla_bus_native_walker import NativeCrossingMotion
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
return_goal=sidewalk_approach(w,ends[0],ends[1])-carla.Location(x=dx,y=dy)
cycle=0
try:
 for row in rows:
  bp=w.get_blueprint_library().find('walker.pedestrian.0044');bp.set_attribute('is_invincible','false')
  row['actor']=w.spawn_actor(bp,carla.Transform(row['staging'][0]+carla.Location(z=1),carla.Rotation(yaw=math.degrees(math.atan2(dy,dx)))));owned.append(row['actor'].id)
 for _ in range(20):w.wait_for_tick(5)
 for row in rows:
  ai=w.spawn_actor(w.get_blueprint_library().find('controller.ai.walker'),carla.Transform(),attach_to=row['actor']);owned.append(ai.id);row['controller']=ai
  row['motion']=NativeCrossingMotion(row['actor'],ai,ends,row['staging'][1],area,1.3,apply_control=lambda control,a=row['actor']: c.apply_batch([carla.command.ApplyWalkerControl(a.id,control)]),departure_distance=5.4-1.2*row['ordinal'],departure_sign=leave_sign,is_sidewalk=lambda p: next((str(h.label) for h in w.cast_ray(p+carla.Location(z=2),p-carla.Location(z=3)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)=='Sidewalks')
 w.wait_for_tick(5)
 start=w.get_snapshot().timestamp.elapsed_seconds
 while True:
  snap=w.wait_for_tick(5);now=snap.timestamp.elapsed_seconds
  for row in rows:
   a=row['actor'];pos=a.get_location();i=row['ordinal']
   motion=row['motion']
   if motion.state=='staging' and (i==0 or rows[i-1].get('release_time',float('inf'))+2<=now):
    motion.start_approach(now)
   previous=motion.state
   row['state']=motion.update(now,release=True)
   if previous!='crossing' and row['state']=='crossing':row['release_time']=now
   if previous=='crossing' and row['state']=='leaving':row['arrival']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   if row['state']=='finished' and not row['done']:
    row['done']=True;row['controller_stopped']=True;row['departure']=[[v.x,v.y] for v in a.bounding_box.get_world_vertices(a.get_transform())]
   sample={'t':now,'xyz':[pos.x,pos.y,pos.z],'state':row['state'],'cycle':cycle};row['samples'].append(sample)
   if len(row['samples'])>1:
    prev=row['samples'][-2]
    if math.dist(sample['xyz'],prev['xyz'])>1.3*(now-prev['t'])+.1:raise RuntimeError('Discontinuous queue motion')
  for i in range(3):
   for j in range(i):
    gap=footprint(rows[i]['actor']).distance(footprint(rows[j]['actor']));report['minimum_pair_gap_m']=min(report['minimum_pair_gap_m'],gap)
    if gap<.01:raise RuntimeError('Walker footprints overlap')
  if all(row['done'] for row in rows):
   if cycle==1:report['success']=True;break
   for row in rows:
    row['cycle0_arrival']=row['arrival'];row['cycle0_departure']=row['departure']
   cycle=1;ends=list(reversed(ends));dx=-dx;dy=-dy;leave_sign=-leave_sign
   rows.reverse()
   for i,row in enumerate(rows):
    pos=row['actor'].get_location();target=ends[0]-carla.Location(x=dx*.5,y=dy*.5)
    for n in range(31):
     point=pos*(1-n/30)+target*(n/30)
     ground=next((str(h.label) for h in w.cast_ray(point+carla.Location(z=3),point-carla.Location(z=3)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)
     if ground!='Sidewalks':raise RuntimeError('Return approach is not sidewalk')
    row['ordinal']=i;row['done']=False;row['controller_stopped']=False;row.pop('release_time',None)
    row['motion']=NativeCrossingMotion(row['actor'],row['controller'],ends,return_goal,area,1.3,apply_control=lambda control,a=row['actor']: c.apply_batch([carla.command.ApplyWalkerControl(a.id,control)]),departure_distance=5.4-1.2*i,departure_sign=leave_sign,is_sidewalk=lambda p: next((str(h.label) for h in w.cast_ray(p+carla.Location(z=2),p-carla.Location(z=3)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None)=='Sidewalks')
   start=now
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
  for x,y in row.get('arrival',[])+row.get('departure',[])+row.get('cycle0_arrival',[])+row.get('cycle0_departure',[]):
   labels.append(next((str(h.label) for h in w.cast_ray(carla.Location(x,y,3),carla.Location(x,y,-1)) if str(h.label) in ('Roads','RoadLines','Sidewalks')),None))
  if bad or len(labels)!=32 or any(x!='Sidewalks' for x in labels):report['success']=False;report['errors'].append('Group crossing ground/arrival audit failed')
  report['rows'].append({k:v for k,v in row.items() if k not in ('actor','controller','path','staging','motion')})
 Path(f'/home/a/carla_pp/docs/validation/realistic-20261124/pedestrian-native-helper-two-cycles-{sys.argv[1]}.json').write_text(json.dumps(report,indent=2)+'\n')
 print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
