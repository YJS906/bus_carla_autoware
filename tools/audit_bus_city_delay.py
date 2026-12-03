"""Account for urban stop/slow time and find the longest junction and clear-road episodes."""
import argparse
import bisect
from collections import defaultdict
import json
import math
from pathlib import Path

from carla_bus_traffic_zones import RING_ROADS

ROOT = Path(__file__).resolve().parents[1]


def audit(run, factor_file, first_city=False):
    route = json.loads((ROOT / 'scenarios/bus/town05_bus_route.json').read_bytes())
    points = sorted((p for seg in route['segments'] for p in seg['points']),
                    key=lambda p: p['route_distance_m'])
    arcs = [p['route_distance_m'] for p in points]
    crossings = json.loads((ROOT / 'scenarios/bus/town05_bus_crosswalks.json').read_bytes())
    cross_arcs = [w['route_distance_m'] for w in crossings['crossings']]
    stations = [s['distance_m'] for s in run['comparison_plan']]
    stations.extend([0., route['length_m']])
    intervals = run['junction_approach_policy']['junction_intervals_m']
    traffic = run['course_traffic']['samples']
    times = [s['sim_time'] for s in traffic]
    factors = defaultdict(list)
    with factor_file.open() as f:
        for line in f:
            t, module, controls = json.loads(line)
            factors[module].append((t, controls))
    for values in factors.values():
        values.sort(key=lambda s: s[0])
    stamps = {k: [x[0] for x in values] for k, values in factors.items()}
    totals = defaultdict(float)
    junctions = defaultdict(float)
    junction_times = {}
    episodes = []
    open_seconds = open_distance = 0.
    end_time = None
    if first_city:
        end_time = next(e['sim_time'] for e in run['events']
                        if e['event']=='loop_anchor_passed' and e['anchor']=='R01')
    for i, (a, b) in enumerate(zip(run['samples'], run['samples'][1:])):
        t, d = a['sim_time'], a['progress_m']
        if end_time is not None and t >= end_time:
            break
        end = b['sim_time'] if end_time is None else min(b['sim_time'], end_time)
        dt = end - t
        if (not first_city and a['road'] in RING_ROADS) or dt <= 0:
            continue
        v = (b['speed_mps'] + a['speed_mps']) / 2.
        x, y, z = a['rear_xyz']
        active = []
        for k, values in factors.items():
            j = bisect.bisect_right(stamps[k], t) - 1
            if j >= 0 and t - values[j][0] <= .5:
                active.extend(k for _, px, py, dist, _ in values[j][1]
                              if math.hypot(px-x, py-y) <= 8 and -3 <= dist <= 8)
        p = points[min(len(arcs)-1, bisect.bisect_left(arcs, d))]
        yaw = math.radians(p['carla']['yaw_deg'])
        j = bisect.bisect_left(times, t)
        snap = min(traffic[max(j-1, 0):j+1], key=lambda s: abs(t-s['sim_time']), default=None)
        known = snap and abs(t-snap['sim_time']) < .4 and len(snap['vehicles']) >= 40
        front = []
        if known:
            for car in snap['vehicles']:
                cx, cy, cz = car['xyz']
                dx, dy = cx-x, cy-y
                along = dx*math.cos(yaw)+dy*math.sin(yaw)
                lateral = -dx*math.sin(yaw)+dy*math.cos(yaw)
                if abs(cz-z) < 3 and 0 < along < 35 and abs(lateral) < 4:
                    front.append(car)
        junction = next((n for n,(lo,hi) in enumerate(intervals) if lo-25 <= d <= hi+3), None)
        ahead = points[bisect.bisect_left(arcs, d):bisect.bisect_right(arcs, d+25)]
        straight = ahead and all(abs((q['carla']['yaw_deg']-p['carla']['yaw_deg']+180)%360-180)<8 for q in ahead)
        clear = (dt <= .5 and known and not front and straight and junction is None and
                 a['phase']=='DRIVING' and all(abs(d-s)>25 for s in stations+cross_arcs))
        if clear:
            dist = (b['distance_m'] - a['distance_m']) * dt / (b['sim_time']-t)
            open_seconds += dt
            open_distance += dist
            if not episodes or episodes[-1]['last_index'] != i:
                episodes.append(dict(start_s=t,start_m=d,road=a['road'],seconds=0.,distance_m=0.))
            e = episodes[-1]
            e.update(last_index=i+1,end_s=t+dt,end_m=b['progress_m'])
            e['seconds'] += dt
            e['distance_m'] += dist
        if a['phase']=='DWELLING':
            cause = 'service_dwell'
        elif dt>.5:
            cause = 'sample_gap'
        elif v*3.6 >= 10:
            cause = 'at_least_10_kmh'
        elif 'traffic_light' in active:
            cause = 'signal_stop_control'
        elif 'crosswalk' in active:
            cause = 'crosswalk_stop_control'
        elif front and any(k in a['active_stop_modules'] for k in ('obstacle_stop','obstacle_cruise')):
            cause = 'front_vehicle_with_obstacle_factor'
        elif active:
            cause = '+'.join(sorted(set(active)))
        elif clear:
            cause = 'clear_straight_slow'
        else:
            cause = 'unattributed'
        state = 'stopped' if v < .1 else 'moving'
        totals[(state,cause)] += dt
        if junction is not None and v*3.6 < 10:
            junctions[(junction, cause)] += dt
            junction_times.setdefault(junction, [t, end])[1] = end
    for e in episodes:
        e.pop('last_index')
        e['mean_kmh'] = 3.6*e['distance_m']/e['seconds']
    jrows = []
    for n in sorted({n for n,_ in junctions}):
        causes = {c:s for (idx,c),s in junctions.items() if idx==n}
        jrows.append(dict(interval_m=intervals[n],seconds=sum(causes.values()),causes=causes,
                          first_slow_sim_s=junction_times[n][0],last_slow_sim_s=junction_times[n][1]))
    return dict(scope='departure through first R01 gate' if first_city else 'all non-ring native roads',
                urban_seconds_by_state_and_cause={state:{c:s for (k,c),s in totals.items() if k==state}
                 for state in ['moving','stopped']},clear_straight_seconds=open_seconds,
                clear_straight_distance_m=open_distance,
                clear_straight_mean_kmh=3.6*open_distance/open_seconds if open_seconds else None,
                clear_episodes=sorted(episodes,key=lambda e:e['mean_kmh']),
                junctions=sorted(jrows,key=lambda e:-e['seconds']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ['report','factors','output']:
        parser.add_argument(name,type=Path)
    parser.add_argument('--first-city', action='store_true', help='End at the first recorded R01 gate')
    args=parser.parse_args()
    args.output.write_text(json.dumps(audit(json.loads(args.report.read_bytes()),args.factors,args.first_city),indent=2)+'\n')
