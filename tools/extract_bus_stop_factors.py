"""Extract time-stamped stop control points from a city-service MCAP bag (ROS runtime)."""
import argparse
import json

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def extract(directory, output):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=directory, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
              if t.name.startswith('/planning/planning_factors/')}
    if not topics:
        raise ValueError('No planning factor channels in bag')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    with open(output, 'w') as stream:
        while reader.has_next():
            name, raw, _ = reader.read_next()
            msg = deserialize_message(raw, topics[name])
            stamp = msg.header.stamp
            controls = []
            for f in msg.factors:
                if f.behavior != f.STOP:
                    continue
                for point in f.control_points:
                    controls.append([f.detail, point.pose.position.x, -point.pose.position.y,
                                     point.distance, len(f.safety_factors.factors)])
            stream.write(json.dumps([stamp.sec + stamp.nanosec * 1e-9,
                                     name.rsplit('/', 1)[-1], controls]) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()
    extract(args.bag, args.output)
