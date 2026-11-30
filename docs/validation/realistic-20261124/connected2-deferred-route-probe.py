import carla,json,subprocess,os,time
from pathlib import Path
fixture=json.load(open('/tmp/connected2-route-fixture.json'))
c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();w.wait_for_tick(5);m=w.get_map()
log=open('/tmp/tm-route-helper.log','w');p=subprocess.Popen(['/opt/carla-bus/bin/carla_bus_traffic_manager','8051'],stdout=log,stderr=log,env=dict(os.environ,CARLA_BUS_PRESERVE_BLOCKED_ACTORS='1'))
a=None;result={'fixture':fixture,'samples':[],'test':'isolated NPC route import drive; bus not driven'}
try:
 for _ in range(100):
  if 'traffic_manager_ready' in Path('/tmp/tm-route-helper.log').read_text():break
  if p.poll() is not None:raise RuntimeError('helper exited')
  time.sleep(.1)
 else:raise RuntimeError('helper not ready')
 tm=c.get_trafficmanager(8051)
 wp=m.get_waypoint(carla.Location(*fixture['xyz']));t=carla.Transform(carla.Location(*fixture['xyz']),carla.Rotation(yaw=68.57649230957031));t.location.z+=.3
 bp=w.get_blueprint_library().find('vehicle.audi.a2');bp.set_attribute('role_name','route_import_diagnostic')
 a=w.spawn_actor(bp,t);w.wait_for_tick(5)
 tm.set_desired_speed(a,0);tm.auto_lane_change(a,False);a.set_autopilot(True,8051)
 old=json.load(open('/tmp/connected2-old-route-fixture.json'))
 tm.set_path(a,[carla.Location(*xyz) for xyz in old['path_xyz'][5:]],True)
 for _ in range(40):w.wait_for_tick(5)
 from carla_bus_course_traffic import CourseTraffic
 from types import SimpleNamespace
 traffic=CourseTraffic.__new__(CourseTraffic)
 traffic.node=SimpleNamespace(wmap=m,get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=0)))
 traffic.report={}
 traffic.tm=tm
 outcome=traffic.refresh_route(a)
 if outcome is not None:raise RuntimeError('Expected approach deferral')
 result['refresh_deferred']=traffic.report
 tm.set_desired_speed(a,20)
 for i in range(1600):
  s=w.wait_for_tick(5)
  if i%10==0:
   actions=tm.get_all_actions(a)
   result['samples'].append({'frame':s.frame,'xyz':[a.get_location().x,a.get_location().y,a.get_location().z],'native_road':m.get_waypoint(a.get_location()).road_id,'native_lane':m.get_waypoint(a.get_location()).lane_id,'actions':[{'action':str(ac),'road':pt.road_id,'lane':pt.lane_id,'xyz':[pt.transform.location.x,pt.transform.location.y,pt.transform.location.z]} for ac,pt in actions]})
 print(json.dumps(result))
finally:
 if a is not None:a.destroy()
 p.terminate();p.wait(10);log.close()
 Path('/tmp/connected2-route-import-probe.json').write_text(json.dumps(result,indent=2)+'\n')
