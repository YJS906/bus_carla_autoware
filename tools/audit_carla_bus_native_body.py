#!/usr/bin/env python3
"""Audit recorded native body vertices against native lane strips, never drive.

An outside result is a diagnostic requiring physical mesh investigation. This
program does not certify road safety or change the bus, world or map settings.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

from carla_bus_native_lane_surface import NativeLaneSurface


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',type=Path,required=True)
    p.add_argument('--surface-cache',type=Path,required=True)
    p.add_argument('--build-native-cache',action='store_true')
    p.add_argument('--spacing',type=float,default=.25)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.build_native_cache:
        if a.surface_cache.exists():raise FileExistsError(a.surface_cache)
        import carla
        client=carla.Client('127.0.0.1',2000);client.set_timeout(10)
        world=client.get_world();world.wait_for_tick(10)
        surface=NativeLaneSurface.from_carla_map(world.get_map(),a.spacing)
        a.surface_cache.parent.mkdir(parents=True,exist_ok=True)
        with gzip.open(a.surface_cache,'xt') as f:
            json.dump({'metadata':surface.metadata,'records':surface.records},f)
    else:
        with gzip.open(a.surface_cache,'rt') as f:cache=json.load(f)
        surface=NativeLaneSurface(cache['records'],cache['metadata'])
    a.output.parent.mkdir(parents=True,exist_ok=True)
    evidence=a.output.with_suffix('.frames.jsonl')
    samples=missing=outside=0;maximum=0.;frame_gaps=[];previous=None;worst=[]
    digest=hashlib.sha256()
    with a.input.open('rb') as source,evidence.open('x') as target:
        for line in source:
            digest.update(line);row=json.loads(line);samples+=1
            if 'native_body_vertices_world' not in row:
                missing+=1;continue
            frame=row['native_frame']
            if previous is not None and frame!=previous+1:
                frame_gaps.append([previous,frame])
            previous=frame
            result=surface.inspect(row['native_body_vertices_world'])
            result.update(native_frame=frame,native_sim_time=row['native_sim_time'],ego_id=row['ego_id'])
            target.write(json.dumps(result)+'\n')
            area=result['outside_native_driving_area_m2'];maximum=max(maximum,area)
            if area>0:outside+=1
            worst.append({'native_frame':frame,'native_sim_time':row['native_sim_time'],
                          'outside_area_m2':area,'lanes':result['native_candidate_lanes']})
            worst=sorted(worst,key=lambda x:x['outside_area_m2'],reverse=True)[:10]
    report={'scope':'Native Driving-lane strip diagnostic; NOT physical road-mesh certification',
            'input':str(a.input),'input_sha256':digest.hexdigest(),'surface_cache':str(a.surface_cache),
            'surface_metadata':surface.metadata,'samples':samples,'missing_body_samples':missing,
            'audited_samples':samples-missing,'samples_with_any_outside_area':outside,
            'maximum_outside_native_area_m2':maximum,'frame_gaps':frame_gaps,'worst_samples':worst,
            'acceptance_proven':False,
            'limitations':['Piecewise native-lane strips approximate OpenDRIVE, not the rendered curb mesh.',
                           'Outside regions require native/physical surface comparison; no tolerance is used to erase them.',
                           'Finite recorded frames do not alone certify continuous-time swept-body containment.']}
    a.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k]for k in ('samples','audited_samples','samples_with_any_outside_area','maximum_outside_native_area_m2','acceptance_proven')}))


if __name__=='__main__':main()
