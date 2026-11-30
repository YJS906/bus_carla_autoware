#!/usr/bin/env python3
"""Read-only ROS bag speed-stage evidence around a braking event (ROS runtime)."""
import argparse
import json
import math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag');p.add_argument('--start',type=float,required=True)
    p.add_argument('--end',type=float,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--include-geometry', action='store_true',
                   help='Include the same ahead samples poses for read-only curvature analysis')
    a=p.parse_args();reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    kinds={t.name:get_message(t.type) for t in reader.get_all_topics_and_types()}
    last={};received={};rows=[];clock=None;next_sample=a.start
    while reader.has_next():
        topic,data,_=reader.read_next()
        if not (topic=='/clock' or topic=='/localization/kinematic_state' or
                topic=='/perception/object_recognition/objects' or
                topic=='/control/command/control_cmd' or topic.startswith('/planning/')):
            continue
        if topic!='/clock' and (clock is None or clock<a.start-1):
            continue
        msg=deserialize_message(data,kinds[topic])
        if topic=='/clock':
            clock=msg.clock.sec+msg.clock.nanosec/1e9
            if clock>a.end+.5:break
        if clock is None:continue
        if topic.endswith('/debug/dynamic_obstacle_stop/trajectory'):
            # dynamictrace1 uses the existing base-class publisher: our stamped
            # smoothed input is followed by the base class's unstamped module
            # output. Preserve both; latest-message caching would hide the input.
            stamp=msg.header.stamp
            topic += '/smoothed_input' if stamp.sec or stamp.nanosec else '/module_output'
        last[topic]=msg;received[topic]=clock
        if topic!='/localization/kinematic_state' or clock<next_sample:continue
        next_sample=clock+.099
        pos=msg.pose.pose.position
        row={'sim_time':clock,'xy':[pos.x,pos.y], 'speed_mps':msg.twist.twist.linear.x,
             'ego_pose':message_to_ordereddict(msg.pose.pose),'stages':{}}
        for name,message in last.items():
            if hasattr(message,'points') and message.points:
                points=[getattr(point, "point", point) for point in message.points]
                index=min(range(len(points)),key=lambda i:math.hypot(points[i].pose.position.x-pos.x,points[i].pose.position.y-pos.y))
                ahead=[];geometry=[];distance=0.
                for i in range(index,len(points)):
                    if i>index:
                        prev,cur=points[i-1].pose.position,points[i].pose.position
                        distance+=math.hypot(cur.x-prev.x,cur.y-prev.y)
                    if distance>25:break
                    ahead.append([distance,points[i].longitudinal_velocity_mps])
                    if a.include_geometry:
                        geometry.append(message_to_ordereddict(points[i].pose))
                row['stages'][name]={'received_age_sim_s':clock-received[name],'ahead_distance_speed_mps':ahead}
                if a.include_geometry:
                    row['stages'][name]['ahead_poses']=geometry
            elif name=='/control/command/control_cmd':row['control']=message_to_ordereddict(message)
            elif name.endswith('/dynamic_obstacle_stop/debug_markers'):
                objects_topic='/perception/object_recognition/objects'
                objects=last.get(objects_topic)
                decisions=[]
                for marker in message.markers:
                    if (marker.ns not in ('collisions','rear_collisions') or
                        marker.action!=marker.ADD or marker.type!=marker.TEXT_VIEW_FACING):continue
                    prefix=marker.text.split('\n',1)[0]
                    matches=[o for o in objects.objects
                             if bytes(o.object_id.uuid).hex().startswith(prefix)] if objects else []
                    decisions.append({'namespace':marker.ns,'text':marker.text,
                        'collision_position':message_to_ordereddict(marker.pose.position),
                        'uuid_prefix':prefix,'uuid_match_count':len(matches),
                        'objects':[message_to_ordereddict(o) for o in matches]})
                row['dynamic_stop']={'received_age_sim_s':clock-received[name],
                    'objects_age_sim_s':clock-received[objects_topic] if objects else None,
                    'decisions':decisions}
            elif name.endswith(('/behavior_path_planner/debug/lane_change_left',
                                '/behavior_path_planner/debug/lane_change_right')):
                row.setdefault('lane_change_debug', {})[name] = {
                    'received_age_sim_s': clock-received[name],
                    'text_markers': [
                        {'namespace': marker.ns, 'id': marker.id, 'text': marker.text,
                         'pose': message_to_ordereddict(marker.pose)}
                        for marker in message.markers
                        if marker.action == marker.ADD and
                        marker.type == marker.TEXT_VIEW_FACING]}
            elif name.startswith('/planning/planning_factors/'):
                row[name]=message_to_ordereddict(message)
        rows.append(row)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(rows)+'\n')
    print(json.dumps({'rows':len(rows),'output':str(a.output)}))


if __name__=='__main__':main()
