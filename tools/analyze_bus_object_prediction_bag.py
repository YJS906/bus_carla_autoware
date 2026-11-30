#!/usr/bin/env python3
"""Read-only object prediction timing audit; run with the recorded ROS types.

Future observed positions are used only for offline prediction error measurement.
They are never fed back to planning or used as a runtime oracle.
"""
import argparse
import bisect
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

OBJECTS = '/perception/object_recognition/objects'
ODOM = '/localization/kinematic_state'
TOPICS = [OBJECTS, ODOM, '/clock', '/control/command/control_cmd',
          '/control/trajectory_follower/control_cmd',
          '/control/trajectory_follower/longitudinal/diagnostic',
          '/planning/planning_factors/intersection',
          '/planning/planning_factors/dynamic_obstacle_stop',
          '/planning/planning_factors/path_optimizer']


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--uuid', required=True)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--end', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    target = bytes.fromhex(args.uuid.replace('-', ''))
    if len(target) != 16:
        parser.error('UUID must contain 16 bytes')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in TOPICS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    latest, rows = {}, []
    clock = None
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != '/clock' and (clock is None or clock < args.start - 1):
            continue
        message = deserialize_message(raw, types[topic])
        if topic == '/clock':
            clock = seconds(message.clock)
            if clock > args.end + 0.5:
                break
            continue
        if topic != OBJECTS:
            if clock is not None and clock >= args.start - 1:
                latest[topic] = {'received_clock_s': clock,
                                 'message': message_to_ordereddict(message)}
            continue
        t = seconds(message.header.stamp)
        if not args.start <= t <= args.end:
            continue
        matches = [o for o in message.objects if bytes(o.object_id.uuid) == target]
        if not matches:
            continue
        obj = matches[0]
        k = obj.kinematics
        position = k.initial_pose_with_covariance.pose.position
        rows.append({'object_stamp_s': t, 'received_clock_s': clock,
                     'position': [position.x, position.y, position.z],
                     'object': message_to_ordereddict(obj),
                     'context': {name: value for name, value in latest.items()
                                 if name != OBJECTS}})
    rows.sort(key=lambda r: r['object_stamp_s'])
    times = [r['object_stamp_s'] for r in rows]
    for row in rows:
        comparisons = []
        for branch_index, branch in enumerate(row['object']['kinematics']['predicted_paths']):
            dt = branch['time_step']['sec'] + branch['time_step']['nanosec'] / 1e9
            if dt <= 0:
                continue
            for horizon in (1., 2., 3.):
                index = round(horizon / dt)
                if index >= len(branch['path']) or abs(index * dt - horizon) > 1e-6:
                    continue
                future = row['object_stamp_s'] + horizon
                i = bisect.bisect_left(times, future)
                candidates = [j for j in (i - 1, i) if 0 <= j < len(rows)]
                if not candidates:
                    continue
                nearest = min(candidates, key=lambda j: abs(times[j] - future))
                error_dt = times[nearest] - future
                if abs(error_dt) > .051:
                    continue
                predicted = branch['path'][index]['position']
                actual = rows[nearest]['position']
                comparisons.append({'branch': branch_index, 'confidence': branch['confidence'],
                                    'horizon_s': horizon, 'observation_time_error_s': error_dt,
                                    'predicted_xy': [predicted['x'], predicted['y']],
                                    'observed_xy': actual[:2],
                                    'position_error_m': math.hypot(predicted['x'] - actual[0],
                                                                   predicted['y'] - actual[1])})
        row['offline_future_errors'] = comparisons
    args.output.write_text(json.dumps({'uuid': target.hex(), 'rows': rows,
        'limitations': ['Observed positions are GT-derived tracked object inputs, not sensor truth.',
                        'Context retains its receive clock and original headers; asynchronous topics are not frame-exact.',
                        'Future errors do not alone establish collision risk or a safe counterfactual.']}) + '\n')
    print(json.dumps({'rows': len(rows), 'output': str(args.output)}))


if __name__ == '__main__':
    main()
