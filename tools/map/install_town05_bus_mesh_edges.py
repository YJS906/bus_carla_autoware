#!/usr/bin/env python3
"""Install measured physical junction edges without moving or reclassifying lanes."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
SOURCE = 'carla_mesh_junction_road_edge_v1'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def tags(element):
    return {tag.get('k'): tag.get('v') for tag in element.findall('tag')}


def candidate(text, proof):
    if proof['source'] != SOURCE or proof['coordinate_frame'] != 'map_ros_x_y':
        raise ValueError('Unsupported physical-edge proof')
    root = ET.fromstring(text)
    existing = {int(e.get('id')): e for e in root if e.get('id') is not None}
    old_elements = [ET.tostring(e) for e in root]
    additions = []
    for segment in proof['segments']:
        points = segment['points']
        if len(points) < 2 or any(len(p) != 3 or not all(map(math.isfinite, p)) for p in points):
            raise ValueError('Invalid measured geometry')
        if any(math.dist(a, b) > 0.5 for a, b in zip(points, points[1:])):
            raise ValueError('Physical-edge sampling gap')
        first, way_id = segment['node_id_start'], segment['way_id']
        nodes = []
        for i, (x, y, z) in enumerate(points):
            # Town05Bus uses local Cartesian map tags. Geodetic fields are retained
            # for OSM validity; the runtime LocalCartesian projector reads local_x/y.
            node = ET.Element('node', id=str(first + i), lat='0', lon='0', version='1', visible='true')
            for key, value in [('local_x', x), ('local_y', y), ('ele', z), ('source', SOURCE)]:
                ET.SubElement(node, 'tag', k=key, v=str(value))
            nodes.append(node)
        way = ET.Element('way', id=str(way_id), version='1', visible='true')
        for i in range(len(points)):
            ET.SubElement(way, 'nd', ref=str(first + i))
        for key, value in [('type', 'curbstone'), ('source', SOURCE), ('name', segment['name'])]:
            ET.SubElement(way, 'tag', k=key, v=value)
        for element in [*nodes, way]:
            identifier = int(element.get('id'))
            if identifier in existing:
                old = existing[identifier]
                if old.tag != element.tag or tags(old) != tags(element) or [x.attrib for x in old.findall('nd')] != [x.attrib for x in element.findall('nd')]:
                    raise ValueError(f'Existing map ID conflict: {identifier}')
            else:
                root.append(element)
                existing[identifier] = element
                additions.append(identifier)
    # No existing node, lane bound, relation, permission or stop line is edited.
    if [ET.tostring(e) for e in list(root)[:len(old_elements)]] != old_elements:
        raise AssertionError('Existing map content changed')
    return ET.tostring(root, encoding='unicode'), additions


def install(directory, proof_path, xodr):
    path = directory / 'lanelet2_map.osm'
    proof = json.loads(proof_path.read_text())
    if digest(xodr) != proof['xodr_sha256']:
        raise ValueError('Physical-edge proof does not match the Town05 OpenDRIVE map')
    updated, added = candidate(path.read_text(), proof)
    if not added:
        print('Measured physical junction edges already present')
        return
    for name in ('selfcar-carla-autoware', 'selfcar-carla-signals'):
        status = subprocess.run(['docker', 'inspect', '-f', '{{.State.Running}}', name], capture_output=True, text=True)
        if status.returncode == 0 and status.stdout.strip() == 'true':
            raise RuntimeError('Stop the CARLA Autoware runtime before installing physical map edges')
    names = ('lanelet2_map.osm', 'carla_traffic_signals.json', 'carla_map_report.json')
    backup = directory / 'backups' / ('bus-mesh-edges-' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    backup.mkdir(parents=True)
    for name in names:
        shutil.copy2(directory / name, backup / name)
    try:
        path.write_text(updated)
        for name in names[1:]:
            data = json.loads((directory / name).read_text())
            data['map_sha256'] = digest(path)
            (directory / name).write_text(json.dumps(data, indent=2) + '\n')
    except BaseException:
        for name in names:
            shutil.copy2(backup / name, directory / name)
        raise
    report = dict(source=SOURCE, map_sha256=digest(path), proof_sha256=digest(proof_path),
                  added_ids=added, existing_geometry_modified=False, routing_modified=False,
                  backup=str(backup))
    (directory / 'carla_bus_mesh_edge_report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, required=True)
    parser.add_argument('--proof', type=Path, default=ROOT / 'config/carla/bus/town05_mesh_road_edges.json')
    parser.add_argument('--xodr', type=Path, default=Path('/home/a/CARLA/0.9.16/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05_Opt.xodr'))
    args = parser.parse_args()
    install(args.map_dir, args.proof, args.xodr)
