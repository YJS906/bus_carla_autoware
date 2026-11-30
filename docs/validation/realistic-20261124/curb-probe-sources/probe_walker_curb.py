import carla,json,math,time
from pathlib import Path
r=json.load(open('/tmp/pedestrian2-first-walker.json'))
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5)
b=w.get_blueprint_library().find(r['blueprint']);b.set_attribute('role_name','crossing_curb_probe')
a=None;rows=[]
try:
 start=carla.Location(*r['sidewalk_staging'][0]);start.z+=1
 a=w.spawn_actor(b,carla.Transform(start,carla.Rotation(yaw=-90)))
 w.wait_for_tick(5);target=carla.Location(*r['sidewalk_staging'][1]);end=w.get_snapshot().timestamp.elapsed_seconds+35
 while w.get_snapshot().timestamp.elapsed_seconds<end:
  snap=w.wait_for_tick(5);p=a.get_location();dx=target.x-p.x;dy=target.y-p.y;dist=math.hypot(dx,dy)
  rows.append({'frame':snap.frame,'t':snap.timestamp.elapsed_seconds,'xyz':[p.x,p.y,p.z],'remaining_m':dist})
  if dist<.15:break
  a.apply_control(carla.WalkerControl(direction=carla.Vector3D(dx/dist,dy/dist,0),speed=r['speed_mps']))
 print('last',rows[-1])
finally:
 if a:c.apply_batch_sync([carla.command.DestroyActor(a.id)],False);w.wait_for_tick(5)
 Path('/home/a/carla_pp/docs/validation/realistic-20261124/pedestrian2-curb-probe.json').write_text(json.dumps({'fixture':r,'samples':rows},indent=2)+'\n')
