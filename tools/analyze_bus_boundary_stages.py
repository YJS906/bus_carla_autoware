#!/usr/bin/env python3
"""Inspect opt-in boundary stage CSVs; diagnostic geometry, not road-safety proof.

Run in the ROS image (PyYAML + Shapely). Coordinates, including obstacle margins,
come from the actual C++ pipeline; this does not publish or change any boundary.
"""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
import yaml
from shapely.geometry import Polygon
from shapely.ops import unary_union


def inspect(path, vehicle):
    points = defaultdict(list)
    polygons = {'B': defaultdict(list), 'V': defaultdict(list)}
    ego = None
    for row in csv.reader(path.open()):
        if not row or row[0].startswith('#'):
            continue
        key = row[0]
        if key in polygons:
            polygons[key][int(row[1])].append(tuple(map(float, row[2:4])))
        elif key == 'E':
            ego = list(map(float, row[1:]))
        else:
            points[key].append(tuple(map(float, row[1:3])))
    result = {'file': str(path), 'stages': {}, 'note': 'Plan geometry only; no independent road or timing proof.'}
    if ego is None:
        result['error'] = 'No ego pose; requires outside-stage capture format.'
        return result
    x, y, _, qx, qy, qz, qw = ego
    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    front = vehicle['wheel_base'] + vehicle['front_overhang']
    rear = -vehicle['rear_overhang']
    left = vehicle['wheel_tread']/2 + vehicle['left_overhang']
    right = -vehicle['wheel_tread']/2 - vehicle['right_overhang']
    body = Polygon([(x+math.cos(yaw)*a-math.sin(yaw)*b, y+math.sin(yaw)*a+math.cos(yaw)*b)
                    for a, b in [(front,left),(front,right),(rear,right),(rear,left)]])
    def measure(coords):
        if len(coords) < 3:
            return {'valid': False, 'reason': 'missing points'}
        poly = Polygon(coords)
        data = {'valid': poly.is_valid}
        if poly.is_valid:
            data.update(area_m2=poly.area, ego_outside_m2=body.difference(poly).area,
                        ego_boundary_clearance_m=body.distance(poly.boundary))
        return data
    # Keep the final right bound fixed to locate changes to the left bound.
    for key in ['O','M','X','L','F']:
        result['stages'][key] = measure(points[key] + list(reversed(points['f'])))
    result['road_ceiling'] = measure(points['C'] + list(reversed(points['c'])))
    result['half_corridors'] = {key: measure(points[key] + list(reversed(points['P'])))
                               for key in ['L','F','C']}
    result['ego_xy'] = [x,y]
    result['object_intersections'] = []
    clearances=[]
    invalid_objects=0
    for index, coords in polygons['B'].items():
        poly = Polygon(coords)
        if not poly.is_valid:
            invalid_objects+=1
            result['object_intersections'].append({'index': index, 'invalid': True})
        else:
            clearances.append(body.distance(poly))
            if body.intersects(poly):
                result['object_intersections'].append({'index': index, 'area_m2': body.intersection(poly).area})
    result['minimum_buffered_object_clearance_m']=min(clearances) if clearances else None
    result['invalid_object_polygons']=invalid_objects
    refs = [Polygon(c) for c in polygons['V'].values()]
    if refs and all(p.is_valid for p in refs):
        result['ego_outside_reference_union_m2'] = body.difference(unary_union(refs)).area
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures', type=Path)
    parser.add_argument('--vehicle', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    vehicle = yaml.safe_load(args.vehicle.read_text())['/**']['ros__parameters']
    files = sorted(args.captures.glob('stages-*.csv')) if args.captures.is_dir() else [args.captures]
    rows = [inspect(p, vehicle) for p in files]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows, indent=2)+'\n')
    print(json.dumps({'captures': len(rows), 'output': str(args.output)}))


if __name__ == '__main__':
    main()
