#!/usr/bin/env python3
"""Extract latest odometry, objects and path around a simulation timestamp; read only."""
import argparse,json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag');p.add_argument('--time',type=float,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--extra-topic',action='append',default=[]);a=p.parse_args()
topics=['/clock','/localization/kinematic_state','/perception/object_recognition/objects','/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path']
topics=list(dict.fromkeys(topics+a.extra_topic))
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''));kinds={t.name:get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics};r.set_filter(rosbag2_py.StorageFilter(topics=topics));clock=None;latest={}
while r.has_next():
 t,d,_=r.read_next()
 if t=='/clock':
  m=deserialize_message(d,kinds[t]);clock=m.clock.sec+m.clock.nanosec/1e9
  if clock>a.time:break
 elif clock is not None and clock>=a.time-1:latest[t]=message_to_ordereddict(deserialize_message(d,kinds[t]))
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'requested_sim_time':a.time,'messages':latest})+'\n');print(json.dumps({'topics':list(latest),'output':str(a.output)}))
