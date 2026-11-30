#!/usr/bin/env python3
"""Read-only full-body comparison against sampled native Driving-lane strips.

This is a conservative diagnostic model, not a physical curb/mesh verdict.
No lane is widened, no gap is filled, and elevated roads are kept separate.
Outside area requires physical-surface investigation; native-map agreement alone
is not proof of every mesh triangle or continuous-time road containment.
"""
from collections import defaultdict
import hashlib
import math

from shapely.geometry import MultiPoint, Polygon, mapping
from shapely.ops import unary_union
from shapely.strtree import STRtree


class NativeLaneSurface:
    def __init__(self, records, metadata=None):
        self.records = records
        self.metadata = metadata or {}
        self.polygons = [Polygon(r['xy']) for r in records]
        if not records or any(not p.is_valid or p.area <= 0 for p in self.polygons):
            raise ValueError('Expected nonempty valid native lane strips')
        if any(len(r['z_range']) != 2 or not all(math.isfinite(v) for v in r['z_range'])
               or r['z_range'][0] > r['z_range'][1] for r in records):
            raise ValueError('Invalid native height range')
        self.tree = STRtree(self.polygons)

    @classmethod
    def from_carla_map(cls, native_map, spacing=.25):
        if not math.isfinite(spacing) or not 0 < spacing <= .5:
            raise ValueError('Native strip spacing must be in (0, 0.5] metres')
        groups = defaultdict(list)
        points = list(native_map.generate_waypoints(spacing))
        points.extend(p for pair in native_map.get_topology() for p in pair)
        for p in points:
            if str(p.lane_type) != 'Driving':
                continue
            groups[(p.road_id, p.section_id, p.lane_id)].append(p)
        strips, gaps = [], []
        for key, waypoints in groups.items():
            unique = {round(p.s, 6): p for p in waypoints}
            ordered = [p for _, p in sorted(unique.items())]
            for a, b in zip(ordered, ordered[1:]):
                if b.s-a.s > 2*spacing+.01:
                    gaps.append({'lane':key, 's_range':[a.s,b.s]})
                    continue
                if a.lane_width <= 0 or b.lane_width <= 0:
                    raise ValueError('Invalid native Driving lane width')
                ta,tb = a.transform,b.transform
                ar,br = ta.get_right_vector(),tb.get_right_vector()
                xy = [[t.location.x+sign*r.x*width/2, t.location.y+sign*r.y*width/2]
                      for t,r,width,sign in ((ta,ar,a.lane_width,-1),
                          (ta,ar,a.lane_width,1),(tb,br,b.lane_width,1),
                          (tb,br,b.lane_width,-1))]
                polygon = Polygon(xy)
                if not polygon.is_valid or polygon.area <= 1e-10:
                    gaps.append({'lane':key,'s_range':[a.s,b.s],'reason':'degenerate_strip'})
                    continue
                strips.append({'lane':key,'s_range':[a.s,b.s],'xy':xy,
                               'z_range':[min(ta.location.z,tb.location.z),
                                          max(ta.location.z,tb.location.z)]})
        return cls(strips, {'map_name':native_map.name,'spacing_m':spacing,
            'xodr_sha256':hashlib.sha256(native_map.to_opendrive().encode()).hexdigest(),
            'strips':len(strips),'native_lane_groups':len(groups),'unfilled_gaps':gaps,
            'scope':'Sampled native Driving-lane geometry, not physical mesh certification'})

    def inspect(self, vertices, height_margin=.5):
        if len(vertices) != 8 or any(len(p)!=3 or not all(math.isfinite(v) for v in p)
                                      for p in vertices):
            raise ValueError('Expected eight finite world-space native body vertices')
        if not math.isfinite(height_margin) or not 0 <= height_margin <= .5:
            raise ValueError('Invalid elevation matching margin')
        body = MultiPoint([(p[0],p[1]) for p in vertices]).convex_hull
        if body.geom_type != 'Polygon' or not body.is_valid or body.area <= 0:
            raise ValueError('Degenerate body footprint')
        bottom = sorted(p[2] for p in vertices)[:4]
        candidates = [int(i) for i in self.tree.query(body)
            if self.records[int(i)]['z_range'][1] >= min(bottom)-height_margin
            and self.records[int(i)]['z_range'][0] <= max(bottom)+height_margin]
        surface = unary_union([self.polygons[i] for i in candidates])
        outside = body.difference(surface)
        return {'body_area_m2':body.area,'outside_native_driving_area_m2':outside.area,
                'fully_inside_native_strip_union':surface.covers(body),
                'height_margin_m':height_margin,'body_bottom_z_range':[min(bottom),max(bottom)],
                'native_candidate_strips':len(candidates),
                'native_candidate_lanes':sorted({tuple(self.records[i]['lane']) for i in candidates}),
                'outside_geometry':mapping(outside) if not outside.is_empty else None}
