"""Measure rear-axle speed through the central 10–90% of a same-road lane change."""
import argparse
import json
from pathlib import Path

import carla


def audit(report, native_map, target_kmh=15.0):
    if not 0 < target_kmh < float("inf"):
        raise ValueError("Expected positive, finite target speed")
    if report['map_name'] != native_map.name:
        raise ValueError('Recorded map differs from the live OpenDRIVE map')
    samples = report['samples']
    changes = []
    for i, (previous, current) in enumerate(zip(samples, samples[1:]), 1):
        road, source, target = current['road'], previous['lane'], current['lane']
        if previous['road'] != road or source * target <= 0 or abs(target-source) != 1:
            continue

        def fraction(row):
            if row['road'] != road or row['lane'] not in (source, target):
                return None
            x, y, z = row['rear_xyz']
            wp = native_map.get_waypoint(carla.Location(x, y, z))
            if wp is None or wp.road_id != road:
                return None
            a = native_map.get_waypoint_xodr(road, source, wp.s)
            b = native_map.get_waypoint_xodr(road, target, wp.s)
            if not a or not b:
                return None
            a, b = a.transform.location, b.transform.location
            dx, dy = b.x-a.x, b.y-a.y
            if dx*dx + dy*dy < 1.0:
                return None
            return ((x-a.x)*dx+(y-a.y)*dy)/(dx*dx+dy*dy)

        central = []
        endpoints = []
        for index, step in ((i-1, -1), (i, 1)):
            covered = False
            while 0 <= index < len(samples):
                row = samples[index]
                progress = fraction(row)
                if progress is None:
                    break
                if (step < 0 and progress <= .1) or (step > 0 and progress >= .9):
                    covered = True
                    break
                if not .1 <= progress <= .9:
                    break
                central.append(row)
                index += step
            endpoints.append(covered)
        speeds = [r['speed_mps']*3.6 for r in central]
        acceleration = [r['longitudinal_acceleration_mps2'] for r in central
                        if r.get('longitudinal_acceleration_mps2') is not None]
        jerk = [abs(r['longitudinal_jerk_mps3']) for r in central
                if r.get('longitudinal_jerk_mps3') is not None]
        changes.append(dict(road=road, source_lane=source, target_lane=target,
                            route_m=current.get('progress_m', current.get('distance_m')), central_samples=len(central),
                            covers_both_endpoints=all(endpoints),
                            min_kmh=min(speeds, default=None), max_kmh=max(speeds, default=None),
                            boundary_kmh=current['speed_mps']*3.6,
                            target_kmh=target_kmh,
                            meets_target=(min(speeds) >= target_kmh if all(endpoints) and speeds else None),
                            min_accel_mps2=min(acceleration, default=None),
                            max_abs_jerk_mps3=max(jerk, default=None),
                            target_fraction=sum(v >= target_kmh for v in speeds)/len(speeds) if speeds else None))
    return changes


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--target-kmh', type=float, default=15.)
    args = parser.parse_args()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5.)
    print(json.dumps(audit(json.loads(args.report.read_bytes()), client.get_world().get_map(), args.target_kmh), indent=2))
