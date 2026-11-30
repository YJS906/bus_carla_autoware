#!/usr/bin/env python3
"""Check recorded ring traffic positions and directions on the native Town05 lane geometry."""

import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path

from carla_bus_traffic_zones import RING_ROADS, lane_key


class RingLanes:
    """Spatial index of the directed lane centerline segments, in CARLA coordinates."""

    cell_m = 5.0

    def __init__(self, world_map):
        lanes = defaultdict(dict)
        waypoints = world_map.generate_waypoints(1.0)
        for entry, end in world_map.get_topology():
            waypoints.extend((entry, end))
        for waypoint in waypoints:
            if waypoint.road_id in RING_ROADS and waypoint.lane_id < 0:
                lanes[lane_key(waypoint)][waypoint.s] = waypoint
        self.cells = defaultdict(list)
        for points in lanes.values():
            ordered = sorted(points.items())
            for (_, a), (_, b) in zip(ordered, ordered[1:]):
                pa, pb = a.transform.location, b.transform.location
                dx, dy, dz = pb.x-pa.x, pb.y-pa.y, pb.z-pa.z
                length = math.hypot(dx, dy)
                if length < 0.001 or length > 1.1:
                    continue
                f = a.transform.get_forward_vector()
                angle = math.atan2(dy, dx)
                if dx*f.x + dy*f.y < 0:
                    angle += math.pi
                width = min(a.lane_width, b.lane_width) / 2
                segment = (pa.x, pa.y, pa.z, dx, dy, dz, length, width, angle)
                for x in range(self.cell(min(pa.x, pb.x)-width), self.cell(max(pa.x, pb.x)+width)+1):
                    for y in range(self.cell(min(pa.y, pb.y)-width), self.cell(max(pa.y, pb.y)+width)+1):
                        self.cells[x, y].append(segment)

    def cell(self, value):
        return math.floor(value / self.cell_m)

    def direction_at(self, xyz):
        x, y, z = xyz
        closest = None
        for sx, sy, sz, dx, dy, dz, length, half_width, angle in self.cells[self.cell(x), self.cell(y)]:
            fraction = min(1., max(0., ((x-sx)*dx + (y-sy)*dy) / length**2))
            distance = math.hypot(x-sx-fraction*dx, y-sy-fraction*dy)
            if distance > half_width or abs(z-sz-fraction*dz) > 2.0:
                continue
            if closest is None or distance < closest[0]:
                closest = distance, angle
        return closest


def difference_deg(angle, reference):
    return abs(math.degrees(math.remainder(angle-reference, 2*math.pi)))


def audit(traffic, lanes):
    ids = {int(key) for key, value in traffic['zone_assignment'].items() if value == 'ring'}
    if not ids or not traffic['samples']:
        raise ValueError('Missing ring assignments or traffic observations')
    previous = {}
    distance_by_id = defaultdict(float)
    anomalies = []
    raw_mismatches = []
    checked = moving = 0
    max_heading = max_motion = 0.
    for sample in traffic['samples']:
        stamp = sample['sim_time']
        vehicles = {v['id']: v for v in sample['vehicles'] if v['id'] in ids}
        for missing in sorted(ids - vehicles.keys()):
            anomalies.append(dict(time=stamp, actor=missing, reason='missing from sample'))
            previous.pop(missing, None)
        for ident, vehicle in vehicles.items():
            position = vehicle['xyz']
            previous_observation = previous.get(ident)
            previous[ident] = (stamp, position)
            checked += 1
            match = lanes.direction_at(position)
            if match is None:
                anomalies.append(dict(time=stamp, actor=ident, reason='no directed ring lane at position'))
                continue
            offset, direction = match
            heading = difference_deg(math.radians(vehicle['yaw_deg']), direction)
            max_heading = max(max_heading, heading)
            motion = None
            if previous_observation:
                last, (x, y, _) = previous_observation
                dx, dy = position[0]-x, position[1]-y
                if 0 < stamp-last <= 1.0:
                    distance = math.hypot(dx, dy)
                    distance_by_id[ident] += distance
                    if distance >= .25:
                        moving += 1
                        motion = difference_deg(math.atan2(dy, dx), direction)
                        max_motion = max(max_motion, motion)
                else:
                    anomalies.append(dict(time=stamp, actor=ident, reason='time gap', delta_s=stamp-last))
            record = dict(time=stamp, actor=ident, road=vehicle['road'], lane=vehicle['lane'],
                          distance_to_ring_center_m=offset, heading_difference_deg=heading,
                          displacement_difference_deg=motion)
            if heading >= 90 or (motion is not None and motion >= 90):
                anomalies.append(dict(record, reason='opposite direction'))
            if not vehicle['zone_matches'] or not vehicle['ring_direction_matches']:
                raw_mismatches.append(record)
    return dict(ring_ids=sorted(ids), observations=checked, motions_over_25cm=moving,
                travel_m=dict(sorted(distance_by_id.items())), max_heading_difference_deg=max_heading,
                max_displacement_difference_deg=max_motion, anomalies=anomalies,
                raw_lane_projection_mismatches=raw_mismatches,
                scope='Sampled actor origins, headings and displacements on directed ring lanes. '
                      'Short displacements use heading only. This does not audit NPC body clearance.')


def main():
    import carla
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('service', type=Path)
    p.add_argument('output', type=Path)
    args = p.parse_args()
    raw = args.service.read_bytes()
    run = json.loads(raw)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(10)
    world_map = client.get_world().get_map()
    if world_map.name.split('/')[-1] not in ('Town05', 'Town05_Opt') or world_map.name != run['map_name']:
        raise ValueError(f"Recorded map {run['map_name']} differs from current map {world_map.name}")
    report = audit(run['course_traffic'], RingLanes(world_map))
    report.update(map=world_map.name, opendrive_sha256=hashlib.sha256(world_map.to_opendrive().encode()).hexdigest(),
                  service_sha256=hashlib.sha256(raw).hexdigest())
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(f"{len(report['ring_ids'])} assigned vehicles, {report['observations']} observations, "
          f"{len(report['anomalies'])} anomalies")


if __name__ == '__main__':
    main()
