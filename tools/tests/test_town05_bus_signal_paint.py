"""Check the shipped Town05Bus lanelet map against the CARLA paint survey."""
import csv
import gzip
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip('shapely')
from shapely.geometry import LineString, Polygon

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/map'))
from install_town05_bus_stop_lines import PAINT, align, digest, tags


def test_signal_paint_bundle():
    folder = ROOT / 'maps/Town05Bus'
    manifest = json.loads((folder / 'manifest.json').read_text())
    signals = json.loads((folder / 'carla_traffic_signals.json').read_text())
    report = json.loads((folder / 'carla_map_report.json').read_text())
    data = gzip.decompress((folder / 'lanelet2_map.osm.gz').read_bytes())
    assert digest(data) == manifest['files']['lanelet2_map.osm'] == report['map_sha256']
    assert report['bus_signal_paint']['survey_sha256'] == digest(PAINT.read_bytes())
    assert align(data, signals) == data
    root = ET.fromstring(data)
    points = {n.get('id'): (float(tags(n)['local_x']), -float(tags(n)['local_y']))
              for n in root.findall('node')}
    ways = {w.get('id'): [points[n.get('ref')] for n in w.findall('nd')]
            for w in root.findall('way')}
    crossings = [Polygon(ways[m.get('ref')]) for m in root.findall(
        'relation/member[@role="crosswalk_polygon"]')]
    assert crossings
    with PAINT.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 54
    for row in rows:
        line = LineString(ways[row['stop_line_id']])
        assert min(line.distance(c) for c in crossings) >= .1
        offset = ((line.centroid.x - float(row['carla_x'])) * float(row['forward_x']) +
                  (line.centroid.y - float(row['carla_y'])) * float(row['forward_y']))
        closest = min(map(float, row['near_edge_m_by_lane'].split()))
        assert 0 < offset <= closest + 1e-6
        if row['group_id'] in ('35817', '36025', '36615'):
            assert math.isclose(offset, closest, abs_tol=1e-5)
