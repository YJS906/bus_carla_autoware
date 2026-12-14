"""Summarize an intervention without ROS, CARLA or the wheel connected."""
import argparse
import gzip
import json
import math
from pathlib import Path

from shapely.geometry import LineString, MultiPoint


def project(point,center,axis):
    return sum((point[i]-center[i])*axis[i] for i in (0,1))


def queue_geometry(frame, ego, lane, group):
    """Measure parallel traffic in the same native snapshot, before any contact."""
    body = MultiPoint([v[:2] for v in ego['vertices']]).convex_hull
    right = lane['right']
    offset = project((body.centroid.x, body.centroid.y), lane['center'], right)
    for actor in frame['actors']:
        if (actor['road'] != ego['road'] or abs(actor['lane'] - ego['lane']) != 1
                or actor['lane'] * ego['lane'] <= 0 or not actor['type'].startswith('vehicle.')
                or math.dist(actor['xyz'], ego['xyz']) > 20):
            continue
        other = MultiPoint([v[:2] for v in actor['vertices']]).convex_hull
        gap = body.distance(other)
        row = group.setdefault('adjacent_vehicles', {}).setdefault(str(actor['id']), {})
        if gap < row.get('minimum_box_distance_m', math.inf):
            row.update(minimum_box_distance_m=gap, frame=frame['frame'],
                       ros_clock=frame.get('ros_clock'), center_right_m=offset,
                       other_lane=actor['lane'], road=actor['road'])
        if body.intersection(other).area > 0:
            row.setdefault('first_box_overlap_frame', frame['frame'])


def analyze(records, traffic_contacts=()):
    results={}
    phases={}
    stops=[]
    events=[]
    collisions=[]
    gaps={}
    previous={}
    first_frame = None
    last_auto_path=None
    counts={}
    def metric(group,name,val):
        if val is not None:group[name]=min(group.get(name,val),val)
    for row in records:
        kind=row.get('kind','frame')
        f=row.get('data',row)
        counts[kind]=counts.get(kind,0)+1
        if kind=='driver':
            for k in ('wheel_deg','accelerator','brake','gear'):
                if k in f:
                    limits=results.setdefault('driver_ranges',{}).setdefault(k,[f[k],f[k]])
                    limits[:]=[min(limits[0],f[k]),max(limits[1],f[k])]
        if kind=='collision':collisions.append(f)
        if kind in ('mode','x','response','request','blocked'):events.append(f)
        if kind!='frame':continue
        ros=f['ros']
        mode=ros.get('mode',{}).get('value',{}).get('mode')
        phase={2:'AUTO',3:'LOCAL'}.get(mode,'other')
        group=phases.setdefault(phase,{'frames':0,'rear_cleared':False})
        group['frames']+=1
        if first_frame is None:
            first_frame = f['frame']
        if 'first_npc_sensor_contact' not in results:
            contact = min((c for c in traffic_contacts if c['other_id'] == f['ego']
                           and first_frame <= c['frame'] <= f['frame']),
                          key=lambda c: c['frame'], default=None)
            if contact:
                results['first_npc_sensor_contact'] = contact
        lane=f['lane1']
        if lane is None:continue
        ego=next(a for a in f['actors'] if a['id']==f['ego'])
        if 'first_npc_sensor_contact' not in results:
            queue_geometry(f, ego, lane, group)
        wrecks=[a for a in f['actors'] if a['role']=='ring_incident']
        if not wrecks:continue
        center=lane['center'];right=lane['right'];axis=lane['forward'];half=lane['width']/2
        ev=ego['vertices']
        wv=[p for wreck in wrecks for p in wreck['vertices']]
        eb=MultiPoint([p[:2] for p in ev]).convex_hull
        per_wreck=group.setdefault('wreck_gap_by_id_m',{})
        distances=[]
        for wreck in wrecks:
            distance=eb.distance(MultiPoint([p[:2] for p in wreck['vertices']]).convex_hull)
            metric(per_wreck,str(wreck['id']),distance)
            distances.append(distance)
        gap=min(distances)
        metric(group,'min_wreck_body_gap_m',gap)
        # At this named straight the native lane centres and edges are parallel.
        wleft=min(project(p,center,right) for p in wv)
        group['max_wreck_intrusion_m']=max(group.get('max_wreck_intrusion_m',0),half-wleft,0)
        e_lat=[project(p,center,right) for p in ev]
        group['max_projected_body_width_m']=max(group.get('max_projected_body_width_m',0),max(e_lat)-min(e_lat))
        metric(group,'approach_or_pass_lane_margin_m',half-max(abs(y) for y in e_lat))
        metric(group,'mapped_lane_width_m',2*half)
        metric(group,'available_in_lane_m',min(half,wleft)+half)
        nose=max(project(p,center,axis) for p in ev)
        tail=min(project(p,center,axis) for p in ev)
        near=min(project(p,center,axis) for p in wv)
        far=max(project(p,center,axis) for p in wv)
        if tail>far and previous.get('approached'):group['rear_cleared']=True
        if nose<near:previous['approached']=True
        if nose>=near and tail<=far:
            metric(group,'passing_lane_edge_margin_m',half-max(abs(project(p,center,right)) for p in ev))
        for a in f['actors']:
            if a['id']==ego['id'] or a['role']=='ring_incident':continue
            if any(math.dist(a['xyz'],w['xyz'])<25 for w in wrecks):
                first=gaps.setdefault(str(a['id']),{'first_xyz':a['xyz'],'phases':[], 'max_displacement_m':0})
                if phase not in first['phases']:first['phases'].append(phase)
                first['max_displacement_m']=max(first['max_displacement_m'],math.dist(a['xyz'],first['first_xyz']))
        # The bridge GameTime clock and CARLA elapsed_seconds have different origins.
        # Older baseline files only have contemporaneous odometry as a clock proxy.
        clock=f.get('ros_clock')
        if clock is None and 'ros_clock' not in f and ros.get('odom',{}).get('age_wall_s',99)<.25:
            clock=ros['odom']['stamp']
            results['baseline_clock_proxy']='odometry header; not an exact CARLA frame association'
        if f.get('clock_age_wall_s',0) is not None and f.get('clock_age_wall_s',0)>.25:clock=None
        def fresh(msg):
            return (msg and msg['stamp'] is not None and clock is not None and -.1 <= clock-msg['stamp'] <= .5
                    and msg['frame'] in ('map','/map'))
        plan=ros.get('behavior')
        if fresh(plan):
            # Intersect the left/right polylines with the same native transverse section.
            def xy_ros_to_native(points):return [(p[0],-p[1]) for p in points]
            section=LineString([(center[0]+d*right[0],center[1]+d*right[1]) for d in (-20,20)])
            bounds=[]
            for side in ('left','right'):
                pts=xy_ros_to_native(plan['value'][side])
                if len(pts)>1:
                    hit=LineString(pts).intersection(section)
                    if hit.geom_type=='Point':bounds.append(hit)
            if len(bounds)==2 and nose>=near-12 and tail<=far:
                metric(group,'planned_corridor_min_m',bounds[0].distance(bounds[1]))
        traj=ros.get('trajectory')
        if phase=='AUTO' and fresh(traj):
            points=traj['value']['points']
            if len(points)>1:last_auto_path=LineString([(p[0],-p[1]) for p in points])
        odom=ros.get('odom')
        if phase=='LOCAL' and fresh(odom) and last_auto_path and nose>=near and tail<=far:
            from shapely.geometry import Point
            p=odom['value']['pose']['pose']['position']
            actual=Point(p['x'],-p['y'])
            along=last_auto_path.project(actual)
            if 0<along<last_auto_path.length:
                group['max_rear_to_last_auto_path_m']=max(group.get('max_rear_to_last_auto_path_m',0),
                                                          actual.distance(last_auto_path))
        if f['speed_mps']<.1 and phase=='AUTO':
            factors={k:[dict(detail=v['detail'],distances=[p['distance'] for p in v['control_points']],
                             targets=v.get('safety_factors',{}).get('factors',[])) for v in m['value']['factors']]
                     for k,m in ros.items() if k.startswith('/planning/planning_factors/')
                     and m['stamp'] is not None and clock is not None and -.1 <= clock-m['stamp']<=.5}
            ids={bytes(target['object_id']['uuid']).hex() for factors_here in factors.values()
                 for factor in factors_here for target in factor['targets']}
            associations=[]
            objects=ros.get('objects')
            if fresh(objects):
                for obj in objects['value']:
                    if obj['uuid'] not in ids:continue
                    p=obj['pose']['position']
                    nearest=sorted((math.dist(a['xyz'][:2],(p['x'],-p['y'])),a['id'],a['role'])
                                   for a in f['actors'])
                    associations.append(dict(uuid=obj['uuid'],nearest_actor=nearest[:2],
                        method='2D nearest centre, ROS y inverted; distances in metres'))
            if not stops or f['sim']-stops[-1]['end_sim']>1 or stops[-1]['modules']!=sorted(factors):
                stops.append(dict(start_sim=f['sim'],end_sim=f['sim'],modules=sorted(factors),
                                  frame=f['frame'],body_gap_m=gap,evidence=factors,target_candidates=associations))
            else:stops[-1]['end_sim']=f['sim']
    results.update(samples=counts, phases=phases, autonomous_stops=stops,
                   transitions=events,collision_events=collisions,nearby_traffic=gaps)
    return results


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('path',type=Path,nargs='?')
    args=p.parse_args()
    path=args.path
    if not path:
        root=Path(__file__).resolve().parents[1]/'log/interventions'
        if not (root/'latest').exists():
            p.exit(1,'아직 저장된 실제 개입 사건이 없습니다.\n')
        path=root/(root/'latest').read_text().strip()
    if path.is_dir():path=path/'records.jsonl'
    service = path.parent / 'service.json'
    summary = path.parent / 'summary.json'
    if summary.is_file():
        folder = json.loads(summary.read_text()).get('scenario_folder')
        if folder:
            service = Path(folder) / 'service.json'
    traffic_contacts = []
    if service.is_file():
        traffic_contacts = json.loads(service.read_text()).get('course_traffic', {}).get('collisions', [])
    with (gzip.open(path,'rt') if path.suffix=='.gz' else path.open()) as stream:
        print(json.dumps(analyze((json.loads(line) for line in stream if line.endswith('\n')), traffic_contacts),
                         ensure_ascii=False,indent=2))
