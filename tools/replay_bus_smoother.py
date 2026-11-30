#!/usr/bin/env python3
"""Replay recorded speed inputs on isolated domain 211; never controls CARLA.

Recorded speed-limit constraints and operation mode are used when available.
Older bags use the explicitly supplied cap and autonomous-mode assumption.
Output is diagnostic evidence, not a safety verdict.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import yaml
import rclpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile,DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag');p.add_argument('--params',required=True,type=Path)
    p.add_argument('--start',required=True,type=float);p.add_argument('--end',required=True,type=float)
    p.add_argument('--cap-kmh',required=True,type=float);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--prefix',type=Path,default=Path('/opt/carla_overlay'))
    a=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='211':raise RuntimeError('Requires isolated ROS_DOMAIN_ID=211')
    params=next(iter(yaml.safe_load(a.params.read_text()).values()))['ros__parameters']
    params.update(use_sim_time=True,publish_debug_trajs=True)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    paramfile=a.output.with_suffix('.yaml');paramfile.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={t.name:t.type for t in reader.get_all_topics_and_types()}
    mapping={'/clock':'/clock','/localization/kinematic_state':'/localization/kinematic_state',
             '/localization/acceleration':'/velocity_smoother/input/acceleration',
             '/planning/scenario_planning/scenario_selector/trajectory':'/velocity_smoother/input/trajectory'}
    limit_source=next((name for name in (
        '/planning/scenario_planning/max_velocity',
        '/planning/scenario_planning/current_max_velocity') if name in types),None)
    mode_source='/system/operation_mode/state' if '/system/operation_mode/state' in types else None
    recorded_controls={name for name in (limit_source,mode_source) if name}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(mapping)+sorted(recorded_controls)))
    messages=[];clock=0.;latest={}
    while reader.has_next():
        topic,data,_=reader.read_next()
        if topic not in mapping and topic not in recorded_controls:continue
        if topic in recorded_controls:
            latest[topic]=deserialize_message(data,get_message(types[topic]))
            continue
        if topic=='/clock':
            msg=deserialize_message(data,get_message(types[topic]));clock=msg.clock.sec+msg.clock.nanosec/1e9
            if clock>a.end:break
        elif clock<a.start-1:continue
        else:msg=deserialize_message(data,get_message(types[topic]))
        latest[topic]=msg
        if topic.endswith('scenario_selector/trajectory') and clock>=a.start:
            messages.append((clock,dict(latest)))
    rclpy.init();node=rclpy.create_node('bus_smoother_replay');rows=[];stamp=[0.];sequence=[0];received=Counter();missing=[]
    pubs={t:node.create_publisher(get_message(types[t]),target,10) for t,target in mapping.items()}
    output_topics=['output/trajectory','debug/trajectory_external_velocity_limited',
                   'debug/trajectory_lateral_acc_filtered','debug/trajectory_steering_rate_limited',
                   'debug/trajectory_time_resampled','debug/merged_filtered_trajectory']
    def receive(name,message):
        received[(name,message.header.stamp.sec,message.header.stamp.nanosec)]+=1
        rows.append({'input_sequence':sequence[0],'input_time':stamp[0],
                     'stage':name,'message':message_to_ordereddict(message)})
    subs=[node.create_subscription(get_message('autoware_planning_msgs/msg/Trajectory'),
          '/velocity_smoother/'+name,lambda m,n=name:receive(n,m),10)
          for name in output_topics]
    mode_type=get_message('autoware_adapi_v1_msgs/msg/OperationModeState')
    mode_pub=node.create_publisher(mode_type,'/velocity_smoother/input/operation_mode_state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mode=mode_type();mode.mode=2;mode.is_autoware_control_enabled=True
    limit_type=get_message(types[limit_source] if limit_source else
                           'autoware_internal_planning_msgs/msg/VelocityLimit')
    limit_pub=node.create_publisher(limit_type,'/velocity_smoother/input/external_velocity_limit_mps',10)
    limit=limit_type();limit.max_velocity=a.cap_kmh/3.6
    with a.output.with_suffix('.log').open('w') as log:
        env=dict(os.environ);env['LD_LIBRARY_PATH']=str(a.prefix/'lib')+':'+env.get('LD_LIBRARY_PATH','')
        proc=subprocess.Popen([str(a.prefix/'lib/autoware_velocity_smoother/velocity_smoother_node'),
              '--ros-args','--params-file',str(paramfile)],env=env,stdout=log,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+10
            while pubs[next(t for t in mapping if t.endswith('trajectory'))].get_subscription_count()==0:
                if proc.poll() is not None:raise RuntimeError('Smoother exited; inspect log')
                if time.monotonic()>end:raise RuntimeError('Smoother discovery timeout')
                rclpy.spin_once(node,timeout_sec=.1)
            for sequence[0],(clock,state) in enumerate(messages):
                stamp[0]=clock
                for recorded_topic in recorded_controls:
                    if recorded_topic not in state:
                        raise RuntimeError('Missing recorded latched input: '+recorded_topic)
                mode_pub.publish(state[mode_source] if mode_source else mode)
                limit_pub.publish(state[limit_source] if limit_source else limit)
                for topic in list(mapping)[:-1]:
                    if topic in state:pubs[topic].publish(state[topic])
                rclpy.spin_once(node,timeout_sec=.02)
                topic=list(mapping)[-1]
                header=state[topic].header.stamp
                expected={(name,header.sec,header.nanosec) for name in output_topics}
                previous={key:received[key] for key in expected}
                pubs[topic].publish(state[topic])
                until=time.monotonic()+3.
                while any(received[key]<=previous[key] for key in expected) and time.monotonic()<until:
                    rclpy.spin_once(node,timeout_sec=.01)
                absent=[key for key in expected if received[key]<=previous[key]]
                if absent:missing.append({'input_sequence':sequence[0],
                    'stamp':[header.sec,header.nanosec], 'stages':[name for name,_,_ in absent]})
        finally:
            proc.send_signal(signal.SIGINT);proc.wait(timeout=10)
            a.output.write_text(json.dumps({'assumptions':{'fallback_cap_kmh':a.cap_kmh if not limit_source else None,'autonomous_mode':True if not mode_source else None,'recorded_limit_topic':limit_source,'recorded_mode_topic':mode_source},
                'inputs':len(messages),'missing_stage_messages':missing,'rows':rows})+'\n')
            node.destroy_node();rclpy.shutdown()
    print(json.dumps({'inputs':len(messages),'output_messages':len(rows)}))


if __name__=='__main__':main()
