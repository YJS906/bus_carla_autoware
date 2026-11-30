#!/usr/bin/env python3
"""Read-only timing evidence; recorded arrivals do not establish callback causality."""
import argparse
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag')
    p.add_argument('--start', type=float, required=True)
    p.add_argument('--end', type=float, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    names = {'/clock', '/planning/trajectory', '/system/emergency/hazard_status',
             '/localization/kinematic_state', '/control/command/control_cmd'}
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in names or 'processing_time_ms' in t.name}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(kinds)))
    clock = None
    rows = []
    while reader.has_next():
        topic, data, received = reader.read_next()
        if topic == '/clock':
            m = deserialize_message(data, kinds[topic])
            clock = m.clock.sec + m.clock.nanosec / 1e9
            if clock > a.end:
                break
            continue
        if clock is None or not a.start <= clock <= a.end:
            continue
        m = deserialize_message(data, kinds[topic])
        row = {'topic': topic, 'sim_time': clock, 'bag_received_ns': received}
        if topic == '/planning/trajectory':
            row['header'] = message_to_ordereddict(m.header)
            row['points'] = len(m.points)
        elif topic == '/localization/kinematic_state':
            row['speed_mps'] = m.twist.twist.linear.x
        else:
            row['message'] = message_to_ordereddict(m)
        rows.append(row)
    a.output.write_text(json.dumps({'rows': rows, 'scope': __doc__}) + '\n')
    print(json.dumps({'rows': len(rows), 'output': str(a.output)}))


if __name__ == '__main__':
    main()
