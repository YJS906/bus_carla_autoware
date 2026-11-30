#!/usr/bin/env python3
"""Read-only crossing survey: native polygons, route intersections, sidewalk ends.

Candidates are geometry evidence, not permission to release a pedestrian.
No actors, world ticks, signal changes, or vehicle controls are issued.
"""
import argparse
import json
from pathlib import Path

import carla
from shapely.geometry import LineString, Point, Polygon


def closed_polygons(points):
    ring = []
    for point in points:
        ring.append(point)
        if len(ring) > 2 and point.distance(ring[0]) < .01:
            yield ring
            ring = []
    if ring:
        raise ValueError('Native crosswalk list contains an unclosed polygon')


def survey(world, route):
    wmap = world.get_map()
    if 'Town05' not in wmap.name:
        raise ValueError('Town05 world required')
    points = [p for seg in route['segments'] for p in seg['points']]
    line = LineString([(p['carla']['x'], p['carla']['y']) for p in points])
    result = {'map': wmap.name, 'read_only': True, 'crossings': [],
              'warning': 'Geometry candidates only; traffic priority and live walking paths unverified.'}
    for index, ring in enumerate(closed_polygons(wmap.get_crosswalks())):
        polygon = Polygon([(p.x, p.y) for p in ring])
        if not polygon.is_valid or not polygon.intersects(line):
            continue
        rectangle = list(polygon.minimum_rotated_rectangle.exterior.coords)[:4]
        edges = [(rectangle[i], rectangle[(i+1)%4]) for i in range(4)]
        shortest = min(range(4), key=lambda i: LineString(edges[i]).length)
        ends = [tuple((a+b)/2 for a,b in zip(*edges[i]))
                for i in (shortest, (shortest+2)%4)]
        dx,dy = ends[1][0]-ends[0][0],ends[1][1]-ends[0][1]
        length = (dx*dx+dy*dy)**.5
        z = sum(p.z for p in ring)/len(ring)
        sidewalks = []
        for end, sign in zip(ends, (-1,1)):
            found = None
            # Search outward along the crossing axis, not an arbitrary nearby sidewalk.
            for offset in (.0,.5,1.,1.5,2.,2.5,3.,4.):
                location = carla.Location(x=end[0]+sign*dx/length*offset,
                                          y=end[1]+sign*dy/length*offset,z=z)
                hits = world.cast_ray(location+carla.Location(z=3), location-carla.Location(z=2))
                ground = next((h.location for h in hits if str(h.label)=='Sidewalks'),None)
                if ground is not None:
                    found = {'x':ground.x,'y':ground.y,'z':ground.z,'outward_offset_m':offset}
                    break
            sidewalks.append(found)
        nearest = min(points, key=lambda p: polygon.distance(
            Point(p['carla']['x'],p['carla']['y'])))
        result['crossings'].append({'native_index':index,'polygon':[(p.x,p.y,p.z) for p in ring],
            'axis_ends':ends,'axis_length_m':length,'sidewalk_ends':sidewalks,
            'both_sidewalks_verified':all(s is not None for s in sidewalks),
            'route_distance_m':nearest['route_distance_m'],
            'road_id':nearest['road_id'],'lane_id':nearest['lane_id']})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route',type=Path,default=Path('scenarios/bus/town05_bus_route.json'))
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    client = carla.Client('127.0.0.1',2000);client.set_timeout(10)
    result = survey(client.get_world(),json.loads(args.route.read_text()))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'route_crossings':len(result['crossings']),
                      'verified_sidewalk_pairs':sum(c['both_sidewalks_verified'] for c in result['crossings'])}))


if __name__ == '__main__':
    main()
