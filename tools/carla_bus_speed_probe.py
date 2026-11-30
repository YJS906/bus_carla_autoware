#!/usr/bin/env python3
"""Read-only speed-planning stage probe. Writes bounded local summaries, no commands."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

TOPICS={
 '/localization/kinematic_state':'nav_msgs/msg/Odometry',
 '/control/command/control_cmd':'autoware_control_msgs/msg/Control',
 '/planning/trajectory':'autoware_planning_msgs/msg/Trajectory',
 '/planning/scenario_planning/lane_driving/behavior_planning/path':'autoware_planning_msgs/msg/Path',
 '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/debug/mpt_traj':'autoware_planning_msgs/msg/Trajectory',
 '/planning/scenario_planning/lane_driving/motion_planning/path_smoother/path':'autoware_planning_msgs/msg/Path'}
for stage in ('external_velocity_limited','lateral_acc_filtered',
              'steering_rate_limited','time_resampled'):
 TOPICS['/planning/scenario_planning/velocity_smoother/debug/trajectory_'+stage] = 'autoware_planning_msgs/msg/Trajectory'
TOPICS['/planning/scenario_planning/velocity_smoother/trajectory'] = 'autoware_planning_msgs/msg/Trajectory'

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=120)
 args=p.parse_args();rclpy.init();node=Node('bus_speed_readonly_probe',parameter_overrides=[Parameter('use_sim_time',value=True)])
 last={};received={};subs=[]
 def receive(topic,msg):last[topic]=msg;received[topic]=time.monotonic()
 qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
 for topic,kind in TOPICS.items():subs.append(node.create_subscription(get_message(kind),topic,lambda msg,t=topic:receive(t,msg),qos))
 args.output.parent.mkdir(parents=True,exist_ok=True);end=time.monotonic()+args.duration;next_sample=0
 with args.output.open('w') as output:
  while time.monotonic()<end:
   rclpy.spin_once(node,timeout_sec=.1);now=time.monotonic()
   if now<next_sample or '/localization/kinematic_state' not in last:continue
   next_sample=now+1;odom=last['/localization/kinematic_state'];pos=odom.pose.pose.position
   row={'sim_time':node.get_clock().now().nanoseconds/1e9,'xy':[pos.x,pos.y],
        'speed_kmh':odom.twist.twist.linear.x*3.6,'stages':{}}
   for topic,msg in last.items():
    if hasattr(msg,'points') and msg.points:
     points=msg.points;index=min(range(len(points)),key=lambda i:(points[i].pose.position.x-pos.x)**2+(points[i].pose.position.y-pos.y)**2)
     selected=[];distance=0.
     for i in range(index,min(index+100,len(points))):
      if i>index:
       a,b=points[i-1].pose.position,points[i].pose.position;distance+=math.hypot(b.x-a.x,b.y-a.y)
      if distance>25:break
      selected.append([round(distance,2),round(points[i].longitudinal_velocity_mps*3.6,3)])
     row['stages'][topic]={'age_wall_s':now-received[topic],
       'header_stamp':message_to_ordereddict(msg.header.stamp),
       'nearest_point_index':index,
       'nearest_point_distance_m':math.hypot(points[index].pose.position.x-pos.x,points[index].pose.position.y-pos.y),
       'ahead_distance_speed_kmh':selected}
    elif topic.endswith('control_cmd'):row['control']=message_to_ordereddict(msg)
   output.write(json.dumps(row)+'\n');output.flush()
 node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
