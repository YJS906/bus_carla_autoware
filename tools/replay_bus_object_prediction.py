#!/usr/bin/env python3
"""Isolated deployed predictor replay from captured GT prediction inputs.

Requires ROS_DOMAIN_ID=211. Reconstructs tracked kinematics from initial fields;
this isolates prediction, and does not reproduce tracking or intersection policy.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from autoware_map_msgs.msg import LaneletMapBin
from autoware_perception_msgs.msg import TrackedObject, TrackedObjects, PredictedObjects
from rosgraph_msgs.msg import Clock
import yaml


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fixture', type=Path, required=True)
    p.add_argument('--map', type=Path, required=True)
    p.add_argument('--params', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--min-velocity', type=float)
    p.add_argument('--use-acceleration', action='store_true')
    p.add_argument('--acceleration-half-life', type=float)
    p.add_argument('--predictor-prefix', type=Path,
                   default=Path('/opt/autoware/autoware_map_based_prediction'))
    a = p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '211':
        raise RuntimeError('Replay requires isolated ROS_DOMAIN_ID=211')
    rows = json.loads(a.fixture.read_text())['rows']
    params = next(iter(yaml.safe_load(a.params.read_text()).values()))['ros__parameters']
    params['use_sim_time'] = True
    if a.min_velocity is not None:
        params['min_velocity_for_map_based_prediction'] = a.min_velocity
    if a.use_acceleration:
        params['use_vehicle_acceleration'] = True
    if a.acceleration_half_life is not None:
        if not 0 < a.acceleration_half_life < float('inf'):
            p.error('--acceleration-half-life must be finite and positive')
        params['acceleration_exponential_half_life'] = a.acceleration_half_life
    param_file = a.output.with_suffix('.yaml')
    param_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    result = {'parameters': params, 'rows': [],
              'limitations': ['Single vehicle only; tracked orientation availability reconstructed as AVAILABLE from GT contract.',
                              'No traffic signal history supplied; this replay assesses vehicle prediction only.',
                              'No controller or vehicle command publishers; no CARLA connection.']}
    rclpy.init()
    node = rclpy.create_node('isolated_bus_prediction_replay')
    map_pub = node.create_publisher(LaneletMapBin, '/vector_map',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    obj_pub = node.create_publisher(TrackedObjects, '/prediction_replay/input/objects', 1)
    clock_pub = node.create_publisher(Clock, '/clock', 1)
    received = {}
    def receive(m):
        received[(m.header.stamp.sec, m.header.stamp.nanosec)] = message_to_ordereddict(m)
    sub = node.create_subscription(PredictedObjects, '/prediction_replay/output/objects', receive, 10)
    command = [str(a.predictor_prefix/'lib/autoware_map_based_prediction/map_based_prediction'),
               '--ros-args', '-r', '__node:=prediction_replay', '--params-file', str(param_file)]
    log = a.output.with_suffix('.log').open('w')
    env = dict(os.environ)
    env['LD_LIBRARY_PATH'] = str(a.predictor_prefix/'lib') + ':' + env.get('LD_LIBRARY_PATH','')
    result['predictor_prefix'] = str(a.predictor_prefix)
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env)
    try:
        deadline = time.monotonic() + 20
        while obj_pub.get_subscription_count() == 0:
            if proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Predictor failed to subscribe; inspect replay log')
            rclpy.spin_once(node, timeout_sec=.1)
        map_pub.publish(deserialize_message(a.map.read_bytes(), LaneletMapBin))
        # Map parsing is asynchronous. Retry the first input until output confirms readiness.
        for row in rows:
            src = row['object']; k = src['kinematics']
            obj = TrackedObject()
            set_message_fields(obj, {key: copy.deepcopy(src[key]) for key in
                                    ('object_id', 'existence_probability', 'classification', 'shape')})
            set_message_fields(obj.kinematics, {
                'pose_with_covariance': copy.deepcopy(k['initial_pose_with_covariance']),
                'twist_with_covariance': copy.deepcopy(k['initial_twist_with_covariance']),
                'acceleration_with_covariance': copy.deepcopy(k['initial_acceleration_with_covariance']),
                'orientation_availability': 2,
                'is_stationary': abs(k['initial_twist_with_covariance']['twist']['linear']['x']) < .05})
            ns = round(row['object_stamp_s'] * 1e9)
            msg = TrackedObjects(); msg.header.frame_id = 'map'
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
            msg.objects = [obj]
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            clk = Clock(); clk.clock = msg.header.stamp
            deadline = time.monotonic() + 15
            while key not in received:
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f'No prediction at {key}')
                clock_pub.publish(clk); obj_pub.publish(msg)
                end = time.monotonic() + .2
                while key not in received and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.02)
            result['rows'].append({'object_stamp_s': row['object_stamp_s'], 'prediction': received.pop(key)})
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill(); proc.wait()
        log.close(); node.destroy_node(); rclpy.shutdown()
        a.output.write_text(json.dumps(result) + '\n')
    print(json.dumps({'rows': len(result['rows']), 'output': str(a.output)}))


if __name__ == '__main__':
    main()
