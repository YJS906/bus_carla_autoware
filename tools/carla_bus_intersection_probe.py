#!/usr/bin/env python3
"""Read-only intersection and dynamic-stop evidence; no control/planning inputs."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.parameter import Parameter
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

PREFIX='/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/debug/intersection/'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--duration',type=float,default=1200.)
    args=parser.parse_args()
    rclpy.init(); node=rclpy.create_node('bus_intersection_readonly_probe',
        parameter_overrides=[Parameter('use_sim_time',value=True)])
    last={};subs=[];args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('w') as stream:
        def receive(stage,msg):
            stamp=msg.stamp.sec+msg.stamp.nanosec/1e9
            lane=msg.data[0] if msg.data else None
            key=(stage,lane)
            if stamp-last.get(key,-1e9)<.5:return
            last[key]=stamp
            stream.write(json.dumps({'stage':stage,'sim_time':stamp,'lane_id':lane,
                'message':message_to_ordereddict(msg)})+'\n');stream.flush()
        kind=get_message('autoware_internal_debug_msgs/msg/Float64MultiArrayStamped')
        for stage in ('ego_ttc','object_ttc'):
            subs.append(node.create_subscription(kind,PREFIX+stage,
                lambda msg,s=stage:receive(s,msg),10))
        def receive_dynamic(topic,msg):
            # Marker headers deliberately carry time zero. Use the subscribed
            # simulation clock and retain the source topic, not a wall timestamp.
            stamp=node.get_clock().now().nanoseconds/1e9
            if stamp<=0:return
            if stamp-last.get(topic,-1e9)<.1:return
            last[topic]=stamp
            markers=[message_to_ordereddict(m) for m in msg.markers
                     if m.ns in ('collisions','rear_collisions') and
                     m.action==m.ADD and m.type==m.TEXT_VIEW_FACING]
            # An empty array is evidence that the decision map was cleared.
            # Text contains UUID prefixes, not complete IDs; correlate them
            # with recorded objects and reject ambiguous prefix matches.
            stream.write(json.dumps({'stage':'dynamic_obstacle_stop',
                'sim_time':stamp,'source_topic':topic,'markers':markers})+'\n')
            stream.flush()
        dynamic_topics=set();next_discovery=0.
        end=time.monotonic()+args.duration
        try:
            while time.monotonic()<end:
                now=time.monotonic()
                if now>=next_discovery:
                    next_discovery=now+1.
                    for topic,types in node.get_topic_names_and_types():
                        if (topic.endswith('/dynamic_obstacle_stop/debug_markers') and
                            'visualization_msgs/msg/MarkerArray' in types and topic not in dynamic_topics):
                            subs.append(node.create_subscription(get_message('visualization_msgs/msg/MarkerArray'),
                                topic,lambda msg,t=topic:receive_dynamic(t,msg),10))
                            dynamic_topics.add(topic)
                rclpy.spin_once(node,timeout_sec=.1)
        except KeyboardInterrupt:pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__=='__main__':main()
