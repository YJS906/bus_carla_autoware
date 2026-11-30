#!/usr/bin/env python3
"""Compare executable forward poses to recorded planner corridors, read-only.

This is a planner-geometry diagnostic, not an independent road/obstacle audit or
proof of dynamic safety. Curvature change is a proxy, not the deployed filter.
"""
import argparse,json,math
from pathlib import Path
import yaml
from shapely.geometry import Polygon

def point(r):return (r['pose']['position']['x'],r['pose']['position']['y'])
def curvature(a,b,c):
 den=math.dist(a,b)*math.dist(b,c)*math.dist(a,c)
 return 2*((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))/den if den>1e-12 else 0.
def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('replay',type=Path);p.add_argument('--fixtures',type=Path,required=True);p.add_argument('--vehicle',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--forward-distance',type=float,default=25.,help='Forward arc distance to audit, in metres');a=p.parse_args()
 if a.forward_distance<=0:p.error('--forward-distance must be positive')
 d=json.loads(a.replay.read_text());fixtures=json.loads(a.fixtures.read_text());v=yaml.safe_load(a.vehicle.read_text())['/**']['ros__parameters'];corners=[(x,y)for x in [-v['rear_overhang'],v['wheel_base']+v['front_overhang']]for y in [-v['wheel_tread']/2-v['right_overhang'],v['wheel_tread']/2+v['left_overhang']]];corners=[corners[i]for i in [0,2,3,1]];rows=[]
 for m,index in zip(d['trajectory_history'],d['trajectory_fixture_indices']):
  f=fixtures[index];path=f['/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path'];pose=f['/localization/kinematic_state']['pose']['pose'];ego=(pose['position']['x'],pose['position']['y']);pts=m['points']
  if not pts:continue
  near=min(range(len(pts)),key=lambda i:math.dist(point(pts[i]),ego));poly=Polygon([(r['x'],r['y'])for r in path['left_bound']]+[(r['x'],r['y'])for r in reversed(path['right_bound'])]);row={'fixture':index,'stamp':m['header']['stamp'],'corridor_valid':poly.is_valid,'nearest_speed_mps':pts[near]['longitudinal_velocity_mps'],'max_moving_body_outside_m2':0.,'max_any_body_outside_m2':0.,'max_forward_steer_change_rad_per_m':0.};distance=0.;selected=[]
  for i in range(near,len(pts)):
   if i>near:distance+=math.dist(point(pts[i-1]),point(pts[i]))
   if distance>a.forward_distance:break
   r=pts[i];selected.append(point(r));q=r['pose']['orientation'];yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2));x,y=point(r)
   if poly.is_valid:
    body=Polygon([(x+math.cos(yaw)*u-math.sin(yaw)*z,y+math.sin(yaw)*u+math.cos(yaw)*z)for u,z in corners]);outside=body.difference(poly).area;row['max_any_body_outside_m2']=max(row['max_any_body_outside_m2'],outside)
    if r['longitudinal_velocity_mps']>.01:
     row['max_moving_body_outside_m2']=max(row['max_moving_body_outside_m2'],outside)
     if outside>0 and 'first_moving_outside' not in row:
      row['first_moving_outside']={'ahead_m':distance,'outside_m2':outside,'xy':[x,y],'point_index':i}
  # Fixed four-sample span approximates2m for normal0.5m output; report asproxy.
  k=[]
  for i in range(1,len(selected)-1):k.append(curvature(selected[max(0,i-4)],selected[i],selected[min(len(selected)-1,i+4)]))
  if len(k)>1:row['max_forward_steer_change_rad_per_m']=max(abs(math.atan(v['wheel_base']*b)-math.atan(v['wheel_base']*c))/max(1e-6,math.dist(selected[i+1],selected[i+2]))for i,(b,c)in enumerate(zip(k,k[1:])))
  rows.append(row)
 out={'scope':__doc__,'forward_distance_m':a.forward_distance,'frames':len(rows),'all_inputs_published_in_order':d.get('published_fixture_indices')==list(range(len(fixtures))),'invalid_corridors':sum(not r['corridor_valid']for r in rows),'rows':rows};a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:x for k,x in out.items()if k not in ['scope','rows']}))
if __name__=='__main__':main()
