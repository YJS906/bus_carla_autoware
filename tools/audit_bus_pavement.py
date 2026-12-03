"""Sample the recorded body perimeter against the current Town05 static road mesh."""
import argparse
from bisect import bisect_left
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import carla
from shapely.geometry import MultiPoint


def survey(directory, world):
    report = json.loads((directory / 'service/service.json').read_bytes())
    native_map = world.get_map()
    if native_map.name != report['map_name']:
        raise ValueError('Recorded and live maps differ')
    samples = report['samples']
    frames = [s['native_frame'] for s in samples]
    previous = None
    hits = Counter()
    unlabelled_before_surface = 0
    episodes = []
    poses = 0
    off_pavement = False
    with (directory / 'native.jsonl').open() as trace:
        for line in trace:
            row = json.loads(line)
            frame = row['native_frame']
            if not frames[0] <= frame <= frames[-1]:
                continue
            body = row['native_body_vertices_world']
            if (previous and frame != frames[-1] and
                    max(math.dist(a, b) for a, b in zip(body, previous)) < .5):
                continue
            previous = body
            poses += 1
            polygon = MultiPoint([p[:2] for p in body]).convex_hull
            points = list(polygon.exterior.coords)
            # Fit the bottom plane so uphill and elevated surfaces remain distinct.
            a, b, c = body[0], body[2], body[4]
            bx, by, bz = (b[i] - a[i] for i in range(3))
            cx, cy, cz = (c[i] - a[i] for i in range(3))
            det = bx * cy - by * cx
            zx, zy = (bz * cy - by * cz) / det, (bx * cz - bz * cx) / det
            probes = [(polygon.centroid.x, polygon.centroid.y)]
            for start, end in zip(points, points[1:]):
                count = max(1, math.ceil(math.dist(start, end) / .8))
                for i in range(count):
                    probes.append(tuple(v + (w-v)*i/count for v, w in zip(start, end)))
            invalid = []
            for x, y in probes:
                z = a[2] + zx*(x-a[0]) + zy*(y-a[1])
                ray = world.cast_ray(carla.Location(x,y,z+.7), carla.Location(x,y,z-.7))
                surface = 'NO_CLASSIFIED_GROUND'
                for h in ray:
                    label = str(h.label)
                    if label == 'NONE':
                        unlabelled_before_surface += 1
                    elif label not in ('Car','Truck','Bus','Motorcycle','Bicycle','Rider','Pedestrians'):
                        surface = label
                        break
                hits[surface] += 1
                if surface not in ('Roads','RoadLines'):
                    invalid.append(dict(x=x,y=y,z=z,label=surface))
            if invalid:
                distance = samples[min(bisect_left(frames, frame), len(frames)-1)]['progress_m']
                if not off_pavement:
                    episodes.append(dict(start_frame=frame, start_m=distance, first=invalid[0]))
                episodes[-1].update(end_frame=frame, end_m=distance)
            off_pavement = bool(invalid)
    return dict(map=native_map.name,
                xodr_sha256=hashlib.sha256(native_map.to_opendrive().encode()).hexdigest(),
                scope='Body perimeter and centroid, surface samples only', inspected_poses=poses,
                pose_step_m=.5, perimeter_spacing_m=.8, ray_half_height_m=.7,
                service_frame_range=[frames[0],frames[-1]], labels=dict(hits),
                unlabelled_hits_before_classified_ground=unlabelled_before_surface,
                non_road_episodes=episodes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(10.)
    result = survey(args.directory, client.get_world())
    (args.directory / 'pavement.json').write_text(json.dumps(result, indent=2)+'\n')
