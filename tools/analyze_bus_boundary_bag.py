#!/usr/bin/env python3
"""Read recorded path bounds and actual odometry, with explicit timestamp age.

Plan-boundary comparison only: not proof of paved surface or traffic legality.
Run in ROS runtime with shapely. Never publishes messages.
"""
import argparse
import json
import math
from pathlib import Path
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
from shapely.geometry import Polygon,box

PATH='/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path'
ODOM='/localization/kinematic_state'
MPT='/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/debug/mpt_traj'


def stamp(message):return message.header.stamp.sec+message.header.stamp.nanosec/1e9


def footprint(pose,corners):
 q=pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 return Polygon([(pose.position.x+math.cos(yaw)*x-math.sin(yaw)*y,
                  pose.position.y+math.sin(yaw)*x+math.cos(yaw)*y) for x,y in corners])


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--output',type=Path,required=True)
 p.add_argument('--vehicle',type=Path,default=Path('/opt/carla-config/vehicle_profiles/fusorosa/vehicle_info.param.yaml'))
 p.add_argument('--fixture-output',type=Path)
 p.add_argument('--region',type=float,nargs=4,metavar=('XMIN','YMIN','XMAX','YMAX'))
 p.add_argument('--start',type=float,default=-math.inf)
 p.add_argument('--end',type=float,default=math.inf)
 p.add_argument('--sample-period',type=float,default=.15,
                help='Minimum sample interval; use 0 to retain brief boundary events')
 args=p.parse_args();v=yaml.safe_load(args.vehicle.read_text())['/**']['ros__parameters']
 x0,x1=-v['rear_overhang'],v['wheel_base']+v['front_overhang'];y0,y1=-v['wheel_tread']/2-v['right_overhang'],v['wheel_tread']/2+v['left_overhang']
 corners=[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=args.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in (PATH,ODOM,MPT)}
 reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
 latest={};rows=[];fixtures=[];last_sample=-math.inf;previous_bound=None
 while reader.has_next():
  topic,data,_=reader.read_next()
  if topic not in types:continue
  message=deserialize_message(data,types[topic]);latest[topic]=message
  if topic!=PATH or ODOM not in latest:continue
  odom=latest[ODOM];t=stamp(message)
  if t<args.start or t>args.end:continue
  if t-last_sample<args.sample_period:continue
  last_sample=t;pos=odom.pose.pose.position
  xmin,ymin,xmax,ymax=args.region or [-200,45,-160,100]
  if not (xmin<pos.x<xmax and ymin<pos.y<ymax):continue
  bound=Polygon([(p.x,p.y) for p in message.left_bound]+[(p.x,p.y) for p in reversed(message.right_bound)])
  row={'t':t,'odom_age_s':t-stamp(odom),'xy':[pos.x,pos.y],'speed_mps':odom.twist.twist.linear.x,'boundary_valid':bound.is_valid}
  if bound.is_valid:
   body=footprint(odom.pose.pose,corners);row['actual_outside_m2']=body.difference(bound).area;row['actual_boundary_clearance_m']=body.distance(bound.boundary)
   region=box(*(args.region or [-200,65,-170,100]));local=bound.intersection(region)
   row['local_boundary_change_m2']=local.symmetric_difference(previous_bound).area if previous_bound is not None else None
   previous_bound=local
   if MPT in latest and latest[MPT].points:
    points=latest[MPT].points;i=min(range(len(points)),key=lambda i:(points[i].pose.position.x-pos.x)**2+(points[i].pose.position.y-pos.y)**2)
    plan=footprint(points[i].pose,corners);row['plan_age_s']=t-stamp(latest[MPT]);row['nearest_plan_outside_m2']=plan.difference(bound).area
    row['nearest_plan_xy']=[points[i].pose.position.x,points[i].pose.position.y]
   if args.fixture_output:
    fixtures.append({PATH:message_to_ordereddict(message),ODOM:message_to_ordereddict(odom)})
  rows.append(row)
 args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(rows,indent=2)+'\n')
 if args.fixture_output:args.fixture_output.write_text(json.dumps(fixtures)+'\n')
 outside=[r for r in rows if r.get('actual_outside_m2',0)>.001]
 print(json.dumps({'samples':len(rows),'first_outside':outside[:1],'maximum_actual_outside_m2':max((r.get('actual_outside_m2',0) for r in rows),default=None)}))

if __name__=='__main__':main()
