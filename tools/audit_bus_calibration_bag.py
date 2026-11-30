#!/usr/bin/env python3
"""Audit emergency status during a calibration; run in the ROS environment."""
import argparse
import json
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--bag',required=True)
p.add_argument('--control',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args();control=json.loads(a.control.read_text())
start=next(e['sim_time'] for e in control['events'] if e['event']=='engage_bus')
end=next(e['sim_time'] for e in reversed(control['events']) if e['event']=='stop')
topic='/system/emergency/hazard_status'
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in reader.get_all_topics_and_types()}
if topic not in types:raise RuntimeError('Hazard status was not recorded')
reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
kind=get_message(types[topic]);stamps=[];emergencies=[];last_key=None
while reader.has_next():
    _,data,_=reader.read_next();m=deserialize_message(data,kind)
    stamp=m.stamp.sec+m.stamp.nanosec/1e9
    if not start<=stamp<=end:continue
    stamps.append(stamp)
    s=m.status
    if s.emergency or s.emergency_holding:
        details=message_to_ordereddict(s)
        # Retain the causal faults, without repeating all normal diagnostics.
        details.pop('diag_no_fault',None)
        key=json.dumps(details,sort_keys=True)
        if key!=last_key:emergencies.append({'stamp':stamp,'status':details})
        last_key=key
    else:last_key=None
stamps.sort();gaps=[b-a for a,b in zip(stamps,stamps[1:]) if b-a>.5]
coverage=bool(stamps) and stamps[0]-start<=.25 and end-stamps[-1]<=.25 and not gaps
result={'interval_ros_s':[start,end],'hazard_messages':len(stamps),'coverage_complete':coverage,
        'maximum_gap_s':max((b-a for a,b in zip(stamps,stamps[1:])),default=None),
        'emergency_events':emergencies,'ordinary_stop_comparison_valid':coverage and not emergencies,
        'limits':['No emergency-status event is necessary but not sufficient for final safety/comfort acceptance.',
                  'An emergency invalidates comparison as ordinary braking; its cause still requires diagnosis.']}
a.output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({'hazard_messages':len(stamps),'coverage_complete':coverage,'emergency_events':len(emergencies)}))
