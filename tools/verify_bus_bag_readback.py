#!/usr/bin/env python3
"""Deserialize every stored ROS message and compare counts with finalized metadata.

Storage readability/count agreement does not establish sensor accuracy, delivery
completeness at the publisher, or safe driving.
"""
import argparse
import collections
import json
from pathlib import Path
import time
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    metadata=yaml.safe_load((args.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected={r['topic_metadata']['name']:r['message_count'] for r in metadata['topics_with_message_count']}
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag),storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('',''))
    kinds={r.name:get_message(r.type) for r in reader.get_all_topics_and_types()}
    counts=collections.Counter();total=0;start=time.monotonic()
    while reader.has_next():
        topic,data,_=reader.read_next()
        deserialize_message(data,kinds[topic]);counts[topic]+=1;total+=1
        if total%100000==0:print(json.dumps({'messages_read':total,'elapsed_s':time.monotonic()-start}),flush=True)
    mismatches=[{'topic':t,'expected':expected.get(t,0),'actual':counts[t]}
                for t in sorted(set(expected)|set(counts)) if expected.get(t,0)!=counts[t]]
    report={'scope':__doc__,'messages':total,'metadata_messages':metadata['message_count'],
            'all_deserialized':True,'count_mismatches':mismatches,
            'topic_counts':dict(sorted(counts.items())),'elapsed_s':time.monotonic()-start}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['scope','topic_counts']}))
    if mismatches or total!=metadata['message_count']:raise RuntimeError('Bag counts differ from metadata')


if __name__=='__main__':main()
