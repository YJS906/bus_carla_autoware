#!/usr/bin/env python3
"""Decode recorded MPC diagnostics with source-defined indices; no ROS publication.

Tracking errors are controller observations, not independent collision/road proof.
"""
import argparse
import hashlib
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

FIELDS = ['steering_command_rad', 'mpc_steering_rad', 'feedforward_steering_rad',
          'raw_feedforward_steering_rad', 'measured_steering_rad', 'lateral_error_m',
          'actual_yaw_rad', 'reference_yaw_rad', 'yaw_error_rad', 'reference_speed_mps',
          'actual_speed_mps', 'command_yaw_rate_rps', 'measured_steer_yaw_rate_rps',
          'reference_yaw_rate_rps', 'feedforward_curvature_1pm', 'curvature_1pm',
          'predicted_steering_rad', 'predicted_yaw_rate_rps', 'iterations',
          'solver_runtime_s', 'objective']

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('bag')
p.add_argument('--start', type=float, required=True)
p.add_argument('--end', type=float, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
diag = '/control/trajectory_follower/lateral/diagnostic'
odom = '/localization/kinematic_state'
topics = ['/clock', diag, odom, '/vehicle/status/steering_status']
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
       rosbag2_py.ConverterOptions('', ''))
kinds = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
if diag not in kinds:
    raise RuntimeError('MPC diagnostics were not recorded')
r.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
clock = None
latest = {}
rows = []
while r.has_next():
    topic, data, received = r.read_next()
    m = deserialize_message(data, kinds[topic])
    if topic == '/clock':
        clock = m.clock.sec + m.clock.nanosec / 1e9
        if clock > a.end:
            break
        continue
    if clock is None:
        continue
    if topic != diag:
        latest[topic] = {'received_sim_time': clock, 'message': message_to_ordereddict(m)}
    elif a.start <= clock <= a.end:
        if len(m.data) != len(FIELDS):
            raise RuntimeError(f'Unexpected diagnostic layout: {len(m.data)} values')
        rows.append({'sim_time': clock, 'bag_received_ns': received,
                     'stamp': message_to_ordereddict(m.stamp),
                     'diagnostic': dict(zip(FIELDS, m.data)), 'inputs': dict(latest)})
source = Path(__file__).resolve().parents[1] / 'carla_overlay/src/autoware_mpc_lateral_controller/src/mpc.cpp'
a.output.write_text(json.dumps({'scope': __doc__, 'schema_function': 'MPC::generateDiagData',
    'schema_source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(), 'rows': rows}) + '\n')
print(json.dumps({'frames': len(rows), 'output': str(a.output)}))
