#!/usr/bin/env python3
"""Compare recorded CARLA bus footprints to surveyed crosswalks during each crossing."""
import argparse
import json
from pathlib import Path

from shapely.geometry import MultiPoint, Polygon


def audit(report, inventory, native_trace):
    polygons = {c['native_index']: Polygon([p[:2] for p in c['polygon']])
                for c in inventory['crossings']}
    walkers = report['crossing_walkers']['walkers']
    episodes = {
        (walker['crosswalk'], walker['id'], cycle): dict(
            crosswalk=walker['crosswalk'], actor=walker['id'], cycle=cycle,
            frames=0, missing_frames=0, overlapping_frames=0, min_clearance_m=None,
            first_subsequent_bus_entry_s=None)
        for walker in walkers for cycle in range(report['requested_laps'])
    }
    if not episodes:
        raise ValueError('Missing scheduled pedestrian crossings')
    for event in report['crossing_walkers']['events']:
        if event['event'] not in ('started', 'finished'):
            continue
        key = (event['crosswalk'], event['id'], event['cycle'])
        if key not in episodes or event['event'] in episodes[key]:
            raise ValueError(f"Unexpected or duplicate {event['event']} event for {key}")
        episodes[key][event['event']] = event['sim_time']
    timed = [e for e in episodes.values() if 'started' in e and 'finished' in e]
    if any(e['finished'] <= e['started'] for e in timed):
        raise ValueError('Road exit must follow road entry')
    first_frame, last_frame = (report['samples'][index]['native_frame'] for index in (0, -1))
    trace_start = previous_frame = previous_time = None
    with native_trace.open() as stream:
        for line in stream:
            row = json.loads(line)
            frame, stamp = row['native_frame'], row['native_sim_time']
            if not first_frame <= frame <= last_frame:
                continue
            if trace_start is None:
                trace_start = stamp
            elif frame <= previous_frame or stamp <= previous_time:
                raise ValueError('Native frame and clock must increase within the service run')
            relevant = [e for e in timed if e['started'] <= stamp and
                        e['first_subsequent_bus_entry_s'] is None]
            if relevant:
                body = MultiPoint([p[:2] for p in row['native_body_vertices_world']]).convex_hull
                for e in relevant:
                    if previous_time is not None and previous_time < e['finished']:
                        e['missing_frames'] += max(0, frame - previous_frame - 1)
                    distance = body.distance(polygons[e['crosswalk']])
                    if stamp <= e['finished']:
                        e['frames'] += 1
                        e['overlapping_frames'] += int(distance == 0)
                        if e['min_clearance_m'] is None or distance < e['min_clearance_m']:
                            e['min_clearance_m'] = distance
                    elif distance == 0:
                        e['first_subsequent_bus_entry_s'] = stamp
            previous_frame, previous_time = frame, stamp
    for e in episodes.values():
        e['road_crossing_covered'] = ('started' in e and 'finished' in e and trace_start is not None and trace_start <= e['started'] and
                                      previous_time >= e['finished'] and e['missing_frames'] == 0 and
                                      e['frames'] > 0)
        entry = e['first_subsequent_bus_entry_s']
        e['seconds_from_exit_to_bus_entry'] = None if entry is None else entry - e['finished']
    return list(episodes.values())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('service', 'inventory', 'native_trace', 'output'):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    result = audit(json.loads(args.service.read_text()), json.loads(args.inventory.read_text()),
                   args.native_trace)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
