#!/usr/bin/env python3
"""Read-only speed attribution by native road; does not infer unimpeded traffic."""
import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path
from carla_bus_traffic_zones import RING_ROADS

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('report', type=Path)
p.add_argument('--native-roads', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
raw = a.report.read_bytes()
run = json.loads(raw)
native = json.loads(a.native_roads.read_text())
totals = defaultdict(lambda: dict(seconds=0., distance_m=0., moving_seconds=0.,
    moving_distance_m=0., moving_below_10kmh_seconds=0., stopped_seconds=0.,
    service_seconds=0., no_reported_stop_factor_moving_seconds=0.))
excluded = defaultdict(float)
samples = run.get('samples', [])
for x, y in zip(samples, samples[1:]):
    dt = y['sim_time'] - x['sim_time']
    ds = y['distance_m'] - x['distance_m']
    if dt <= 0 or ds < 0:
        excluded['invalid_pairs'] += 1
        continue
    if dt > .5:
        excluded['gap_seconds'] += dt
        continue
    if x['road'] != y['road']:
        excluded['road_transition_seconds'] += dt
        continue
    if x['road'] in RING_ROADS:
        continue
    r = totals[x['road']]
    r['seconds'] += dt
    r['distance_m'] += ds
    moving = (x['speed_mps'] + y['speed_mps']) / 2 >= .1
    if moving:
        r['moving_seconds'] += dt
        r['moving_distance_m'] += ds
        if (x['speed_mps'] + y['speed_mps']) / 2 < 10/3.6:
            r['moving_below_10kmh_seconds'] += dt
        if not x.get('active_stop_modules') and not y.get('active_stop_modules'):
            r['no_reported_stop_factor_moving_seconds'] += dt
    else:
        r['stopped_seconds'] += dt
    if x.get('phase') == y.get('phase') == 'DWELLING':
        r['service_seconds'] += dt
rows = []
for road, r in totals.items():
    r.update(road=road, native=native['roads'].get(str(road)),
             average_kmh=3.6*r['distance_m']/r['seconds'],
             moving_average_kmh=3.6*r['moving_distance_m']/r['moving_seconds']
             if r['moving_seconds'] else None)
    rows.append(r)
rows.sort(key=lambda r: r['moving_below_10kmh_seconds'], reverse=True)
out = dict(scope=__doc__, source_sha256=hashlib.sha256(raw).hexdigest(),
           native_map=native['map'], xodr_sha256=native['xodr_sha256'],
           excluded=dict(excluded), rows=rows,
           limitation='No factor is not proof of no traffic. Road ID does not establish '
                      'straight geometry, visibility, free space or adequate speed.')
a.output.write_text(json.dumps(out, indent=2)+'\n')
print(json.dumps(rows[:8]))
