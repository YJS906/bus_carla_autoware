#!/usr/bin/env python3
"""Compare successive planning corridors at the same measured bus pose from a ROS bag."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from shapely.geometry import Point, Polygon
import yaml


ODOMETRY = '/localization/kinematic_state'
LANE_DRIVING = '/planning/scenario_planning/lane_driving'
PATHS = [
    LANE_DRIVING + '/behavior_planning/path_with_lane_id',
    LANE_DRIVING + '/behavior_planning/path',
    LANE_DRIVING + '/motion_planning/path_smoother/path',
]


def timestamp(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def footprint(pose, corners):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    return Polygon([(pose.position.x + x*c - y*s, pose.position.y + x*s + y*c)
                    for x, y in corners])


def read_window(bag, start, end):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()
             if topic.name in [ODOMETRY, *PATHS]}
    if ODOMETRY not in types or not set(PATHS).intersection(types):
        raise ValueError('Missing odometry or planning path in the recording')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    odometry, paths = [], defaultdict(list)
    while reader.has_next():
        name, data, _ = reader.read_next()
        msg = deserialize_message(data, types[name])
        t = timestamp(msg.header.stamp)
        if name == ODOMETRY and start - .1 <= t <= end + .1:
            odometry.append((t, msg))
        elif name != ODOMETRY and start <= t <= end:
            paths[name].append((t, msg))
    if not odometry:
        raise ValueError('No measured poses in this simulation-time window')
    return sorted(odometry, key=lambda x: x[0]), paths


def compare(odometry, paths, corners):
    stamps = [item[0] for item in odometry]
    rows = []
    for name, messages in paths.items():
        previous = None
        for t, msg in sorted(messages, key=lambda item: item[0]):
            i = bisect_left(stamps, t)
            nearest = min(range(max(0, i-1), min(len(stamps), i+1)), key=lambda j: abs(stamps[j]-t))
            stamp, odom = odometry[nearest]
            row = dict(topic=name, stamp_s=t, odometry_delta_s=stamp-t)
            rows.append(row)
            xy = [(p.x, p.y) for p in msg.left_bound] + [(p.x, p.y) for p in reversed(msg.right_bound)]
            corridor = Polygon(xy) if len(xy) >= 3 else None
            if (corridor is None or not corridor.is_valid or corridor.area <= 0 or
                    abs(t-stamp) > .06 or msg.header.frame_id != odom.header.frame_id):
                row['unavailable'] = True
                previous = None
                continue
            body = footprint(odom.pose.pose, corners)
            row['body_outside_m2'] = body.difference(corridor).area
            row['corner_outside_m'] = {
                label: corridor.distance(Point(x, y))
                for label, (x, y) in zip(
                    ('front_left', 'front_right', 'rear_right', 'rear_left'),
                    body.exterior.coords)
            }
            row['speed_mps'] = odom.twist.twist.linear.x
            if previous is not None:
                row['previous_stamp_s'] = previous[0]
                row['same_body_outside_previous_m2'] = body.difference(previous[1]).area
            previous = (t, corridor)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('vehicle_info', type=Path)
    parser.add_argument('start', type=float)
    parser.add_argument('end', type=float)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if not args.start < args.end:
        parser.error('end must be after start')
    v = yaml.safe_load(args.vehicle_info.read_text())['/**']['ros__parameters']
    front = v['wheel_base'] + v['front_overhang']
    back = -v['rear_overhang']
    left = v['wheel_tread']/2 + v['left_overhang']
    right = -v['wheel_tread']/2 - v['right_overhang']
    corners = [(front, left), (front, right), (back, right), (back, left)]
    poses, paths = read_window(args.bag, args.start, args.end)
    rows = compare(poses, paths, corners)
    if not rows:
        raise ValueError('No planning paths in this simulation-time window')
    args.output.write_text(json.dumps(rows, indent=2) + '\n')


if __name__ == '__main__':
    main()
