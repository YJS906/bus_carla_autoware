#!/usr/bin/env python3
"""Isolated physical pedestrian round trips with a parked bus and no traffic.

Artificial route progress triggers ordinary before-arrival release. Actual
vehicle clearance checks remain active. This verifies locomotion and sidewalk
completion only, never Autoware yielding, traffic interaction or bus completion.
"""
import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import carla
from shapely.geometry import Point,Polygon
from carla_bus_crossing_walkers import CrossingWalkers


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',type=int,default=2000,help='CARLA RPC port for the isolated locomotion bench')
    p.add_argument('--crossings',type=int,nargs='+',choices=sorted((CrossingWalkers.physical_crossings | {61}) - {CrossingWalkers.midblock}),default=[46,55])
    p.add_argument('--group-size',type=int,choices=(1,3),default=1,
                   help='Before-arrival physical queue/departure bench; not moving-bus group release coverage')
    p.add_argument('--passed-group',action='store_true',
                   help='Advance the bench route progress beyond the crossing after the leader starts; bus remains parked')
    p.add_argument('--cycles',type=int,default=2)
    p.add_argument('--seed',type=int,default=20261124)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.passed_group and a.group_size != 3:p.error('--passed-group requires a group of three')
    if a.cycles<2:raise ValueError('At least a complete outward and return crossing is required')
    if a.output.exists():raise FileExistsError(a.output)
    root=Path(__file__).resolve().parents[1]
    inventory_path=root/'scenarios/bus/town05_bus_crosswalks.json'
    inventory=json.loads(inventory_path.read_text())
    client=carla.Client('127.0.0.1',a.port);client.set_timeout(10)
    world=client.get_world();world.wait_for_tick(5)
    vehicles=list(world.get_actors().filter('vehicle.*'))
    if len(vehicles)!=1 or vehicles[0].attributes.get('role_name')!='ego_vehicle' or vehicles[0].get_velocity().length()>=.05:
        raise RuntimeError('Requires exactly one stationary ego and no NPC vehicles')
    if list(world.get_actors().filter('walker.*')) or list(world.get_actors().filter('controller.ai.walker')):
        raise RuntimeError('Existing pedestrians/controllers would contaminate the isolated bench')
    events=[]
    node=SimpleNamespace(args=SimpleNamespace(host='127.0.0.1',port=a.port),world=world,carla=client,
                         result={},ego=vehicles[0],length=2500.,progress_m=-1000.,
                         event=lambda name,**kw:events.append(dict(event=name,**kw)))
    manager=CrossingWalkers(node,inventory,a.seed)
    manager.cases=tuple((i,'before_arrival',a.group_size)for i in a.crossings)
    result={'success':False,'errors':[],'purpose':__doc__,'seed':a.seed,'cycles':a.cycles,
            'crossings':a.crossings,'group_size':a.group_size,'passed_group':a.passed_group,'ego_id':node.ego.id,'events':events,
            'source_sha256':{str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest()
                for f in (Path(__file__),root/'tools/carla_bus_native_walker.py',
                          root/'tools/carla_bus_crossing_walkers.py',root/'tools/carla_bus_crossing_policy.py',inventory_path)}}
    try:
        manager.spawn()
        for _ in range(20):world.wait_for_tick(5)
        for cycle in range(a.cycles):
            for index in a.crossings:
                group=[r for r in manager.rows if r['crossing']['native_index']==index]
                row=group[0]
                if a.passed_group:
                    for member in group:
                        member['mode']='before_arrival' if manager.rank(member)==0 else 'group'
                node.progress_m=cycle*node.length+row['crossing']['route_distance_m']-70
                start=world.get_snapshot().timestamp.elapsed_seconds
                while not all(r['state']=='finished' and r['cycle']==cycle for r in group):
                    world.wait_for_tick(5)
                    if node.ego.get_velocity().length()>=.05:raise RuntimeError('Bus moved during locomotion-only bench')
                    manager.sample()
                    if a.passed_group and (index,cycle) in manager.first:
                        node.progress_m=cycle*node.length+row['crossing']['route_distance_m']+1.
                    if world.get_snapshot().timestamp.elapsed_seconds-start>100:
                        raise RuntimeError(f'Crossing bench timeout: {index}/{cycle}')
                node.progress_m=cycle*node.length+row['crossing']['route_distance_m']+25
                world.wait_for_tick(5);manager.sample()
        manager.validate_completion(a.cycles)
        if a.passed_group:
            starts=[e for e in manager.report['events'] if e['event']=='started' and e['route_gap_m']<0]
            if len(starts)!=2*a.cycles*len(a.crossings):
                raise RuntimeError('Expected both waiting members to enter after the bench progress passed')
        result['success']=True
    except Exception as error:
        result['errors'].append(repr(error))
    finally:
        result['manager_report']=manager.report
        try:manager.cleanup()
        except Exception as error:result['errors'].append(repr(error));result['success']=False
        world.wait_for_tick(5)
        result['remaining_walkers']=[x.id for x in world.get_actors().filter('walker.*')]
        result['remaining_controllers']=[x.id for x in world.get_actors().filter('controller.ai.walker')]
        if result['remaining_walkers'] or result['remaining_controllers']:result['success']=False
        # Post-cleanup semantic rays are not occluded by the owned pedestrians.
        polygons={r['id']:Polygon(next(c['polygon']for c in inventory['crossings']if c['native_index']==r['crosswalk']))
                  for r in manager.report['walkers']}
        cache={};bad=[]
        for sample in manager.report['samples']:
            xyz=tuple(sample['xyz'])
            if xyz not in cache:
                pos=carla.Location(*xyz)
                cache[xyz]=next((str(h.label)for h in world.cast_ray(pos+carla.Location(z=3),pos-carla.Location(z=3))
                                 if str(h.label)in('Roads','RoadLines','Sidewalks')),None)
            label=cache[xyz]
            if label is None or (label in ('Roads','RoadLines') and polygons[sample['id']].distance(Point(xyz[:2]))>.1):
                bad.append(sample)
        result['ground_audit']={'unique_positions':len(cache),'bad_samples':bad}
        if bad:result['success']=False;result['errors'].append('Physical ground/crosswalk audit failed')
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k]for k in ('success','errors','remaining_walkers','remaining_controllers')}))
    if not result['success']:raise SystemExit(1)


if __name__=='__main__':main()
