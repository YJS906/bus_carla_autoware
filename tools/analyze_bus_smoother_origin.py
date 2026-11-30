#!/usr/bin/env python3
"""Read-only alignment audit of recorded smoother stages and nearby odometry.

The reconstructed origin uses nearest position; recorded callback timing and
soft yaw constraints can differ. This diagnoses candidates, not a safety proof.
"""
import argparse
import json
import math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

PREFIX='/planning/scenario_planning/velocity_smoother/debug/trajectory_'
TOPICS={PREFIX+x:x for x in ('external_velocity_limited','lateral_acc_filtered','steering_rate_limited')}
ODOM='/localization/kinematic_state'
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
def xy(p):return (p.x,p.y)
def nearest(points,pos):return min(range(len(points)),key=lambda i:math.dist(xy(points[i].pose.position),pos))
def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--start',type=float,required=True);p.add_argument('--end',type=float,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 kinds={t.name:get_message(t.type)for t in reader.get_all_topics_and_types()if t.name in TOPICS or t.name==ODOM};reader.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
 frames={};odom=None;rows=[]
 while reader.has_next():
  topic,data,_=reader.read_next();m=deserialize_message(data,kinds[topic]);t=stamp(m)
  if topic==ODOM:odom=m;continue
  if t<a.start or t>a.end:continue
  key=(m.header.stamp.sec,m.header.stamp.nanosec);frame=frames.setdefault(key,{})
  frame[TOPICS[topic]]=m
  if len(frame)!=3 or odom is None:continue
  ext=frame['external_velocity_limited'].points;lat=frame['lateral_acc_filtered'].points;steer=frame['steering_rate_limited'].points
  if not ext or not lat or len(lat)!=len(steer):continue
  pos=xy(odom.pose.pose.position);ei=nearest(ext,pos);origin=nearest(lat,xy(ext[ei].pose.position));ni=nearest(lat,pos)
  geometry_equal=all(xy(l.pose.position)==xy(s.pose.position)for l,s in zip(lat,steer))
  window=[]
  for i in range(max(0,min(origin,ni)-3),min(len(lat),max(origin,ni)+5)):
   window.append({'index':i,'xy':xy(lat[i].pose.position),'lateral_kmh':lat[i].longitudinal_velocity_mps*3.6,'steering_kmh':steer[i].longitudinal_velocity_mps*3.6})
  rows.append({'stamp':t,'odom_stamp':stamp(odom),'odom_age_s':t-stamp(odom),'ego_xy':pos,'speed_kmh':odom.twist.twist.linear.x*3.6,'external_nearest_index':ei,'external_nearest_xy':xy(ext[ei].pose.position),'reconstructed_origin_index':origin,'lateral_nearest_index':ni,'geometry_equal':geometry_equal,'nearest_lateral_kmh':lat[ni].longitudinal_velocity_mps*3.6,'nearest_steering_kmh':steer[ni].longitudinal_velocity_mps*3.6,'window':window})
  del frames[key]
 a.output.write_text(json.dumps({'scope':__doc__,'rows':rows},indent=2)+'\n')
 print(json.dumps({'paired_frames':len(rows),'nearest_behind_origin':sum(r['lateral_nearest_index']<r['reconstructed_origin_index']for r in rows),'nearest_steering_reduced':sum(r['nearest_steering_kmh']<r['nearest_lateral_kmh']-.1 for r in rows)}))
if __name__=='__main__':main()
