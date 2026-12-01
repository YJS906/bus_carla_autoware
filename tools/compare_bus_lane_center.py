#!/usr/bin/env python3
"""Compare moving rear-axle positions on matching five-metre sections of the Town05 route."""
import argparse
import bisect
from collections import defaultdict
import json
import math
from pathlib import Path
from statistics import mean, median


def route_bins(report, points, arcs):
    values = defaultdict(list)
    for sample in report['samples']:
        if sample['phase'] != 'DRIVING' or sample['speed_mps'] < 1.0:
            continue
        progress = sample['progress_m']
        first = bisect.bisect_left(arcs, progress - 12.0)
        last = min(bisect.bisect_right(arcs, progress + 12.0), len(points) - 1)
        x, y, _ = sample['rear_xyz']
        candidates = []
        for i in range(first, last):
            a, b = points[i:i + 2]
            if a['junction'] or b['junction']:
                continue
            key = (sample['road'], sample['lane'])
            if any((p['road_id'], p['lane_id']) != key for p in (a, b)):
                continue
            start, end = a['carla'], b['carla']
            dx, dy = end['x'] - start['x'], end['y'] - start['y']
            length = math.hypot(dx, dy)
            if not 0.05 <= length <= 5.0:
                continue
            vx, vy = x - start['x'], y - start['y']
            fraction = (vx * dx + vy * dy) / length**2
            if 0.0 <= fraction <= 1.0:
                offset = (dx * vy - dy * vx) / length
                arc = arcs[i] + fraction * (arcs[i + 1] - arcs[i])
                candidates.append((abs(offset), offset, (*key, int(arc // 5))))
        if candidates:
            _, offset, key = min(candidates)
            values[key].append(offset)
    return {key: median(rows) for key, rows in values.items()}


def statistics(offsets):
    ordered = sorted(abs(v) for v in offsets)
    return dict(signed_right_mean_m=mean(offsets), absolute_mean_m=mean(ordered),
                absolute_p95_m=ordered[math.ceil(0.95 * len(ordered)) - 1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('--route', type=Path, default=Path(__file__).resolve().parents[1] /
                        'scenarios/bus/town05_bus_route.json')
    args = parser.parse_args()
    route = json.loads(args.route.read_bytes())
    points = sorted((p for seg in route['segments'] for p in seg['points']),
                    key=lambda p: p['route_distance_m'])
    arcs = [p['route_distance_m'] for p in points]
    old, new = [route_bins(json.loads(path.read_bytes()), points, arcs)
                for path in (args.reference, args.candidate)]
    common = sorted(old.keys() & new.keys())
    if not common:
        parser.error('No common moving nonjunction route sections were observed')
    def compare(keys):
        return dict(bins=len(keys), reference=statistics([old[k] for k in keys]),
                    candidate=statistics([new[k] for k in keys]))
    groups = defaultdict(list)
    for key in common:
        groups[key[:2]].append(key)
    print(json.dumps(dict(reference_report=str(args.reference), candidate_report=str(args.candidate),
                          method=__doc__, minimum_speed_mps=1.0, common=compare(common),
                          by_lane=[dict(road=k[0], lane=k[1], **compare(keys))
                                   for k, keys in groups.items()]), indent=2))


if __name__ == '__main__':
    main()
