#!/usr/bin/env python3
"""Read-only state timestamp/coherence audit and stop-response measurements.

Odometry finite differences require unique state per stamp. For an incoherent
bag, report the ambiguity instead of silently dropping same-stamp speed changes.
ROS acceleration is filtered and is not a native per-substep force measurement.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--end', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    odom = '/localization/kinematic_state'
    accel = '/localization/acceleration'
    pose = '/sensing/gnss/pose_with_covariance'
    twist = '/sensing/vehicle_velocity_converter/twist_with_covariance'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[odom, accel, pose, twist]))
    states = defaultdict(list)
    accelerations = {}
    poses, twists = defaultdict(list), defaultdict(list)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not args.start <= stamp / 1e9 <= args.end:
            continue
        if topic == odom:
            p = msg.pose.pose.position
            states[stamp].append({'v': msg.twist.twist.linear.x,
                                  'position': [p.x, p.y, p.z]})
        elif topic == accel:
            accelerations[stamp] = msg.accel.accel.linear.x
        elif topic == pose:
            p = msg.pose.pose.position
            poses[stamp].append([p.x, p.y, p.z])
        else:
            twists[stamp].append(msg.twist.twist.linear.x)
    ambiguous = {stamp: rows for stamp, rows in states.items()
                 if len({json.dumps(r, sort_keys=True) for r in rows}) > 1}
    fd = []
    if not ambiguous:
        samples = sorted((stamp, rows[0]) for stamp, rows in states.items())
        for (ta, a), (tb, b) in zip(samples, samples[1:]):
            fd.append({'time': tb / 1e9, 'dt_s': (tb - ta) / 1e9,
                       'from_v': a['v'], 'to_v': b['v'],
                       'acceleration_mps2': (b['v'] - a['v']) / ((tb - ta) / 1e9)})
    unmatched = []
    if poses and twists:
        for stamp, rows in states.items():
            for row in rows:
                if row['position'] not in poses[stamp] or row['v'] not in twists[stamp]:
                    unmatched.append(stamp / 1e9)
    result = {
        'scope': 'Timestamp consistency and filtered ROS/state response only; no full-route, physical-body or sensor-perception verdict.',
        'odometry_messages': sum(map(len, states.values())),
        'unique_stamps': len(states),
        'stamps_with_multiple_messages': sum(len(x) > 1 for x in states.values()),
        'stamps_with_conflicting_states': len(ambiguous),
        'conflict_examples': [{'time': stamp / 1e9, 'states': rows}
                              for stamp, rows in list(ambiguous.items())[:3]],
        'input_pose_twist_evidence_present': bool(poses and twists),
        'output_not_matching_same_stamp_inputs': unmatched if poses and twists else None,
        'odometry_fd_valid': bool(states) and not ambiguous,
        'minimum_odometry_fd_acceleration': min(fd, key=lambda r: r['acceleration_mps2']) if fd else None,
        'minimum_filtered_ros_acceleration_mps2': min(accelerations.values()) if accelerations else None,
    }
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
