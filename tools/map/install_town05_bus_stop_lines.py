"""Align Town05Bus signal lines with the upstream edge of the CARLA road paint."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

from shapely.geometry import LineString, Polygon

from move_town05_stop_lines import digest, replace_stop_nodes, tags

PAINT = Path(__file__).resolve().parents[2] / 'config/carla/bus/town05_signal_paint.csv'
FILES = ('lanelet2_map.osm', 'carla_traffic_signals.json', 'carla_map_report.json')


def align(data, manifest, survey=PAINT):
    if digest(data) != manifest['map_sha256'] or manifest['map_name'] != 'Town05':
        raise ValueError('Expected a matching Town05 map and signal manifest')
    with survey.open() as stream:
        rows = list(csv.DictReader(stream))
    groups = {g['group_id']: g['stop_line_id'] for g in manifest['groups']}
    if len(groups) != 54 or len(rows) != 54 or groups != {
            int(row['group_id']): int(row['stop_line_id']) for row in rows}:
        raise ValueError('Signal inventory differs from the surveyed map')
    root = ET.fromstring(data)
    xy = {}
    for node in root.findall('node'):
        attr = tags(node)
        xy[node.get('id')] = (float(attr['local_x']), float(attr['local_y']))
    ways = {w.get('id'): [n.get('ref') for n in w.findall('nd')] for w in root.findall('way')}
    usage = Counter(n for refs in ways.values() for n in refs)
    crossings = []
    for rel in root.findall('relation'):
        if tags(rel).get('subtype') == 'crosswalk' and tags(rel).get('type') == 'regulatory_element':
            way = rel.find('member[@role="crosswalk_polygon"]').get('ref')
            crossings.append(Polygon([xy[n] for n in ways[way]]))
    if not crossings:
        raise ValueError('Missing crosswalk geometry')
    changes = {}
    for row in rows:
        wid = row['stop_line_id']
        refs = ways[wid]
        if len(refs) != 2 or any(usage[n] != 1 for n in refs):
            raise ValueError(f'Unexpected stop line nodes for {wid}')
        a, b = (xy[n] for n in refs)
        x, y = float(row['carla_x']), -float(row['carla_y'])
        fx, fy = float(row['forward_x']), -float(row['forward_y'])
        dx, dy = (a[0]+b[0])/2-x, (a[1]+b[1])/2-y
        along = dx*fx+dy*fy
        edge = min(map(float, row['near_edge_m_by_lane'].split()))
        if (not 0 < edge < 8 or abs(math.hypot(fx,fy)-1) > 1e-6 or
                abs(dx*fy-dy*fx) > 1e-5 or abs((b[0]-a[0])*fx+(b[1]-a[1])*fy) > 1e-5):
            raise ValueError(f'Unexpected paint reference for {wid}')
        # Use the closest lane and preserve at least 10 cm to the mapped
        # pedestrian polygon along the full width, including skewed crossings.
        base = [(px-along*fx, py-along*fy) for px, py in (a,b)]
        original = LineString(base)
        clearance = min(original.distance(c) for c in crossings)
        shift = min(edge, clearance-.101)
        if shift <= 0:
            raise ValueError(f'No crosswalk clearance for {wid}')
        if abs(along-shift) < 1e-6:
            continue
        if abs(along) > 1e-6:
            raise ValueError(f'Preserving unrecognized stop line edit at {wid}')
        changes.update((n, (px+shift*fx, py+shift*fy)) for n, (px,py) in zip(refs,base))
    return replace_stop_nodes(data, root, changes) if changes else data


def install(directory):
    path = directory / FILES[0]
    data = path.read_bytes()
    metadata = {name: json.loads((directory/name).read_text()) for name in FILES[1:]}
    output = align(data, metadata[FILES[1]])
    if output == data:
        print('Town05Bus signal lines already aligned')
        return
    for name in ('selfcar-carla-autoware', 'selfcar-carla-signals'):
        result = subprocess.run(['docker','inspect','-f','{{.State.Running}}',name],
                                capture_output=True, text=True)
        if result.stdout.strip() == 'true':
            raise RuntimeError('Stop the CARLA Autoware runtime before changing its map')
    backup = directory/'backups'/datetime.now(timezone.utc).strftime('signal-paint-%Y%m%dT%H%M%S%fZ')
    backup.mkdir(parents=True)
    for name in FILES:
        shutil.copy2(directory/name, backup/name)
    try:
        path.write_bytes(output)
        metadata[FILES[2]]['bus_signal_paint'] = dict(
            survey_sha256=digest(PAINT.read_bytes()), count=54, reference='upstream paint edge')
        for name, record in metadata.items():
            record['map_sha256'] = digest(output)
            (directory/name).write_text(json.dumps(record, indent=2)+'\n')
    except BaseException:
        for name in FILES:
            shutil.copy2(backup/name, directory/name)
        raise
    print('Aligned 54 signal stop lines. Backup:', backup)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, required=True)
    install(parser.parse_args().map_dir)
