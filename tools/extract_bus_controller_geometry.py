#!/usr/bin/env python3
"""Read-only full trajectory/odometry fixtures for lateral geometry diagnostics.

This records arrival order and header ages, not controller internal state.
"""
import argparse
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('bag')
p.add_argument('--start', type=float, required=True)
p.add_argument('--end', type=float, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--extra-topic', action='append', default=[],
               help='Include latest recorded message and arrival time with each trajectory')
a = p.parse_args()
topics = ['/clock', '/planning/trajectory', '/localization/kinematic_state']
topics = list(dict.fromkeys(topics + a.extra_topic))
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
       rosbag2_py.ConverterOptions('', ''))
kinds = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
r.set_filter(rosbag2_py.StorageFilter(topics=topics))
clock = None
odom = None
rows = []
latest = {}
while r.has_next():
    topic, data, received = r.read_next()
    m = deserialize_message(data, kinds[topic])
    if topic == '/clock':
        clock = m.clock.sec + m.clock.nanosec / 1e9
        if clock > a.end:
            break
    elif topic == '/localization/kinematic_state':
        odom = m
    elif topic in a.extra_topic:
        latest[topic] = {'received_sim_time': clock, 'bag_received_ns': received,
                         'message': message_to_ordereddict(m)}
    elif topic == '/planning/trajectory' and clock is not None and a.start <= clock <= a.end and odom is not None:
        rows.append({'sim_time': clock, 'bag_received_ns': received,
                     'trajectory': message_to_ordereddict(m),
                     'odometry': message_to_ordereddict(odom),
                     **({'extra_topics': dict(latest)} if a.extra_topic else {})})
a.output.write_text(json.dumps(rows) + '\n')
print(json.dumps({'frames': len(rows), 'output': str(a.output)}))
