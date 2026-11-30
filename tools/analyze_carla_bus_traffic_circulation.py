#!/usr/bin/env python3
"""Conservative recorded-traffic circulation audit; never rewrites raw map labels."""
import argparse
import json
import math
from pathlib import Path

RING_ORDER = (37, 2344, 38, 12, 34, 35, 2035, 36)


def audit(traffic):
    tracks = {}
    for sample in traffic.get('samples', []):
        for vehicle in sample['vehicles']:
            if vehicle.get('assigned_zone') == 'ring':
                tracks.setdefault(vehicle['id'], []).append((sample['sim_time'], vehicle))
    result = []
    for actor_id, rows in sorted(tracks.items()):
        distance = 0.
        mismatches, cycles, gaps = [], [], []
        previous = None
        # Count only between observed 36->37 entries. Initial partial laps do
        # not count. Any missing sample, reversed lane or unexpected road
        # invalidates the pending cycle, including ambiguous junction labels.
        start = None
        expected = None
        previous_road = None
        for timestamp, vehicle in rows:
            road = vehicle['road']
            valid = road in RING_ORDER and vehicle['lane'] < 0
            if previous:
                dt = timestamp - previous[0]
                distance += math.dist(vehicle['xyz'], previous[1]['xyz'])
                if dt <= 0 or dt > 1.:
                    gaps.append({'time': timestamp, 'seconds': dt})
                    start = expected = previous_road = None
            if not valid:
                mismatches.append({'time': timestamp, 'road': road, 'lane': vehicle['lane']})
                start = expected = previous_road = None
            elif road != previous_road:
                if start is not None and road != expected:
                    start = None
                if road == 37 and previous_road == 36:
                    if start is not None:
                        cycles.append({'start': start, 'end': timestamp, 'seconds': timestamp-start})
                    start = timestamp
                expected = RING_ORDER[(RING_ORDER.index(road)+1) % len(RING_ORDER)]
                previous_road = road
            previous = timestamp, vehicle
        duration = rows[-1][0]-rows[0][0]
        result.append({'actor_id': actor_id, 'sample_count': len(rows),
                       'observed_seconds': duration, 'sampled_distance_m': distance,
                       'average_kmh': 3.6*distance/duration if duration > 0 else None,
                       'complete_ordered_cycles': cycles, 'raw_zone_or_direction_mismatches': mismatches,
                       'sample_gaps': gaps})
    return {'ring_actors': result,
            'minimum_complete_ordered_cycles': min((len(r['complete_ordered_cycles']) for r in result), default=None),
            'note': 'Conservative observed 36->37 entry-to-entry cycles in native road order; '
                    'raw junction projection mismatches invalidate that cycle. '
                    'This is sampled traffic movement evidence, not continuous road containment or bus safety certification.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit(json.loads(args.report.read_text()).get('course_traffic', {}))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({'actors': len(result['ring_actors']),
                      'minimum_complete_ordered_cycles': result['minimum_complete_ordered_cycles']}))
