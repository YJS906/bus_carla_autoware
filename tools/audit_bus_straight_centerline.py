#!/usr/bin/env python3
"""Read-only native full-body clearance audit for one straight solid centerline.

Reports signed clearances, not a whole-route lane/road compliance certificate.
Only aligned poses whose complete body lies within this native segment are used.
"""
import argparse
import json
import math
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('native',type=Path)
    parser.add_argument('--boundary',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--service-report',type=Path,help='Limit to native frames actually sampled by this service trial')
    args=parser.parse_args()
    frame_range=None
    if args.service_report:
        report=json.loads(args.service_report.read_text())
        frames=[r['native_frame'] for r in report['samples'] if 'native_frame' in r]
        if not frames:raise ValueError('Service report has no native frame join')
        frame_range=[min(frames),max(frames)]
    boundary=json.loads(args.boundary.read_text());points=boundary['samples']
    if not points or any(p['left_marking']!='SolidSolid' for p in points):
        raise ValueError('This audit requires a native double-solid straight centerline')
    origin=points[0]['edge_xyz'];right=points[0]['right_xy']
    norm=math.hypot(*right);right=[v/norm for v in right];forward=[right[1],-right[0]]
    def along(p):return (p[0]-origin[0])*forward[0]+(p[1]-origin[1])*forward[1]
    def lateral(p):return (p[0]-origin[0])*right[0]+(p[1]-origin[1])*right[1]
    residual=max(abs(lateral(p['edge_xyz'])) for p in points)
    if residual>.001:raise ValueError('Native boundary is curved; do not apply straight-line audit')
    start,end=min(along(p['edge_xyz']) for p in points),max(along(p['edge_xyz']) for p in points)
    rows=[];read=0;partial=0
    with args.native.open() as stream:
        for line in stream:
            if not line.endswith('\n'):
                partial+=1;break
            row=json.loads(line);read+=1
            if 'native_body_vertices_world' not in row:continue
            if frame_range and not frame_range[0]<=row['native_frame']<=frame_range[1]:continue
            position=row['xyz'];yaw=math.radians(row['native_rotation_rpy'][2])
            alignment=math.cos(yaw)*forward[0]+math.sin(yaw)*forward[1]
            if alignment<math.cos(math.radians(20)) or abs(lateral(position))>10 or abs(position[2]-origin[2])>1:continue
            body=row['native_body_vertices_world'];arcs=[along(p) for p in body]
            if min(arcs)<start or max(arcs)>end:continue
            rows.append({'native_frame':row['native_frame'],'native_sim_time':row['native_sim_time'],
                         'speed_mps':row['speed_mps'],'minimum_signed_clearance_m':min(lateral(p) for p in body),
                         'xyz':position})
    negative=[r for r in rows if r['minimum_signed_clearance_m']<0]
    report={'scope':__doc__,'road':boundary['road'],'lane':boundary['lane'],
            'native_centerline_straightness_residual_m':residual,
            'service_native_frame_range':frame_range,
            'read_samples':read,'partial_tail_lines_ignored':partial,'eligible_samples':len(rows),
            'negative_clearance_samples':len(negative),'first_negative':negative[:1],
            'minimum_signed_clearance_m':min((r['minimum_signed_clearance_m'] for r in rows),default=None),
            'rows':rows}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('scope','rows')}))


if __name__=='__main__':main()
