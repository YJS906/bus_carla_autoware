"""Join native body centre, rear axle and planner paths on a mapped straight lane."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
from statistics import median

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

PLANNING = '/planning/scenario_planning/lane_driving/motion_planning/'
TOPICS = {PLANNING + 'path_smoother/path': 'reference', PLANNING + 'path_optimizer/trajectory': 'optimized'}


def projection(line, xy):
    nearest = None
    for start, end in zip(line, line[1:]):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = math.hypot(dx, dy)
        if length < .01:
            continue
        u = max(0., min(1., ((xy[0]-start[0])*dx+(xy[1]-start[1])*dy)/length**2))
        px, py = start[0]+u*dx, start[1]+u*dy
        distance = math.hypot(xy[0]-px, xy[1]-py)
        if nearest is None or distance < nearest[0]:
            nearest = distance, (px, py), (-dy/length, dx/length)
    return nearest


def audit(directory, route, road, lane):
    run = json.loads((directory/'service/service.json').read_bytes())
    samples = [s for s in run['samples'] if (s['road'],s['lane']) == (road,lane)
               and s['phase'] == 'DRIVING' and s['speed_mps'] >= 1.]
    records = {s['native_frame']:s for s in samples}
    observations = []
    with (directory/'native.jsonl').open() as trace:
        for line in trace:
            native = json.loads(line)
            service = records.get(native['native_frame'])
            if service is None:
                continue
            verts = native['native_body_vertices_world']
            observations.append((service, [sum(v[i] for v in verts)/len(verts) for i in (0,1)]))
    route_points = [p for seg in route['segments'] for p in seg['points'] if
                    (p['road_id'], p['lane_id']) == (road,lane) and not p['junction']]
    rows = []
    for service, body in observations:
        arc = service['progress_m']
        candidates = [p for p in route_points if abs(p['route_distance_m']-arc)<15]
        if len(candidates)<3 or any(abs((p['carla']['yaw_deg']-candidates[0]['carla']['yaw_deg']+180)%360-180)>2 for p in candidates):
            continue
        line = [(p['carla']['x'],p['carla']['y']) for p in candidates]
        rear = service['rear_xyz'][:2]
        near = projection(line, rear)
        if near is None or near[0]>2.:
            continue
        _, origin, normal = near
        rows.append(dict(t=service['sim_time'], native_frame=service['native_frame'], m=arc,
                         origin=origin, normal=normal, rear=rear, body=body))
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory/'bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types = {t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in TOPICS or t.name=='/clock'}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    stamps=[r['t'] for r in rows]
    clock = None
    while rows and reader.has_next():
        name, raw, _ = reader.read_next()
        if name=='/clock':
            stamp=deserialize_message(raw,types[name]).clock
            clock=stamp.sec+stamp.nanosec*1e-9
            if clock>stamps[-1]+.5:
                break
            continue
        if clock is None:
            continue
        if bisect_left(stamps,clock) == bisect_left(stamps,clock+.5):
            continue
        msg = deserialize_message(raw,types[name])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        first, last = bisect_left(stamps,max(stamp,clock)),bisect_left(stamps,stamp+.5)
        if first==last:
            continue
        points = [(p.pose.position.x,-p.pose.position.y) for p in msg.points]
        for row in rows[first:last]:
            point = projection(points,row['origin'])
            if point and point[0]<4:
                key=TOPICS[name]
                if stamp >= row.get(key+'_stamp',float('-inf')):
                    row[key],row[key+'_stamp']=point[1],stamp
    offsets=[]
    for row in rows:
        if not all(k in row for k in TOPICS.values()):
            continue
        x,y=row['origin']
        nx,ny=row['normal']
        offsets.append(dict(frame=row['native_frame'],progress_m=row['m'],**{
            key:(row[key][0]-x)*nx+(row[key][1]-y)*ny for key in ('rear','body','reference','optimized')}))
    return dict(road=road,lane=lane,units='signed metres right of route centre',
                samples=len(offsets),max_planner_age_s=.5,
                medians={k:median(r[k] for r in offsets) for k in ('body','rear','reference','optimized')} if offsets else {},
                rows=offsets)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    p.add_argument('route',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--road',type=int,required=True)
    p.add_argument('--lane',type=int,required=True)
    args=p.parse_args()
    result=audit(args.directory,json.loads(args.route.read_bytes()),args.road,args.lane)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
