#!/usr/bin/env python3
"""Read-only recorded vehicle motion inventory to select braking/turning replays."""
import argparse
import collections
import json
import math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('bag');p.add_argument('--start',type=float,required=True)
p.add_argument('--end',type=float,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
objects='/perception/object_recognition/objects'
types={t.name:get_message(t.type) for t in r.get_all_topics_and_types() if t.name in ('/clock',objects)}
r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
clock=None;histories=collections.defaultdict(list)
while r.has_next():
 topic,raw,_=r.read_next()
 if topic!='/clock' and (clock is None or clock<a.start-1):continue
 m=deserialize_message(raw,types[topic])
 if topic=='/clock':
  clock=m.clock.sec+m.clock.nanosec/1e9
  if clock>a.end+.5:break
  continue
 t=m.header.stamp.sec+m.header.stamp.nanosec/1e9
 if not a.start<=t<=a.end:continue
 for o in m.objects:
  if not o.classification or max(o.classification,key=lambda c:c.probability).label not in (1,2,3):continue
  k=o.kinematics;q=k.initial_pose_with_covariance.pose.orientation;v=k.initial_twist_with_covariance.twist.linear
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  pos=k.initial_pose_with_covariance.pose.position
  histories[bytes(o.object_id.uuid).hex()].append({'t':t,'speed':math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),'yaw':yaw,'xy':[pos.x,pos.y]})
summary=[]
for uid,rows in histories.items():
 categories={'braking':[],'turning':[]};previous=0
 for i,row in enumerate(rows):
  while previous+1<i and rows[previous+1]['t']<=row['t']-.5:previous+=1
  old=rows[previous];dt=row['t']-old['t']
  if not .45<=dt<=.55:continue
  acceleration=(row['speed']-old['speed'])/dt;dy=row['yaw']-old['yaw']
  omega=abs(math.atan2(math.sin(dy),math.cos(dy))/dt)
  if acceleration<-.5:categories['braking'].append(row['t'])
  if omega>.1 and row['speed']>.5:categories['turning'].append(row['t'])
 summary.append({'uuid':uid,'rows':len(rows),'start':rows[0]['t'],'end':rows[-1]['t'],**categories})
summary.sort(key=lambda r:min(len(r['braking']),len(r['turning'])),reverse=True)
a.output.write_text(json.dumps({'cases':summary,'motion':histories,'limits':'Offline motion classification only; no future input or vehicle commands.'},indent=2)+'\n')
print(json.dumps([{k:(len(v) if isinstance(v,list) else v) for k,v in row.items()} for row in summary[:8]]))
