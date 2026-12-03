#!/usr/bin/env python3
"""Offline evidence summary; never equates completion with strict safety success."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from carla_bus_traffic_zones import RING_ROADS

def quantiles(values):
    values=sorted(v for v in values if v is not None and math.isfinite(v))
    if not values:return None
    return {'count':len(values),'min':values[0],'p05':values[int((len(values)-1)*.05)],
            'median':values[len(values)//2],'p95':values[int((len(values)-1)*.95)],'max':values[-1]}


def summarize(run):
    samples=run.get('samples',[])
    totals={k:{'seconds':0.,'distance_m':0.} for k in ('urban_all','urban_moving','urban_stopped','urban_service','ring_all')}
    terminal=run.get('terminal')
    presentation=terminal in ('R06','S06')
    first_ring=next((e for e in run.get('events',[]) if e.get('event')=='loop_anchor_passed'
                     and e.get('anchor')=='R01'),None) if presentation else None
    first_city={k:{'seconds':0.,'distance_m':0.} for k in ('all','moving','stopped','service')}
    gaps=[]
    for a,b in zip(samples,samples[1:]):
        dt=b['sim_time']-a['sim_time'];distance=b['distance_m']-a['distance_m']
        if dt<=0 or distance<0:continue
        if dt>.5:gaps.append({'start':a['sim_time'],'seconds':dt})
        urban=a['road'] not in RING_ROADS
        keys=['urban_all' if urban else 'ring_all']
        if urban:
            keys.append('urban_moving' if (a['speed_mps']+b['speed_mps'])/2>=.1 else 'urban_stopped')
            if a.get('phase')=='DWELLING':keys.append('urban_service')
        if first_ring and a['sim_time'] < first_ring['sim_time']:
            duration=min(dt, first_ring['sim_time']-a['sim_time'])
            groups=['all','moving' if (a['speed_mps']+b['speed_mps'])/2 >= .1 else 'stopped']
            if a.get('phase')=='DWELLING':groups.append('service')
            for key in groups:
                first_city[key]['seconds']+=duration
                first_city[key]['distance_m']+=distance*duration/dt
        for key in keys:
            totals[key]['seconds']+=dt;totals[key]['distance_m']+=distance
    for row in (*totals.values(), *first_city.values()):
        row['average_kmh']=3.6*row['distance_m']/row['seconds'] if row['seconds'] else None
    traffic=run.get('course_traffic',{})
    counts=[len(s['vehicles']) for s in traffic.get('samples',[])]
    zone_samples=[s for s in traffic.get('samples',[])
                  if s['vehicles'] and all('actual_zone' in v for v in s['vehicles'])]
    zone_audit=None
    if zone_samples:
        zone_audit={
            'audited_samples':len(zone_samples),
            'minimum_actual_count':{zone:min(sum(v['actual_zone']==zone for v in s['vehicles'])
                                           for s in zone_samples) for zone in ('urban','ring')},
            'assignment_mismatch_samples':sum(v.get('zone_matches') is False
                                             for s in zone_samples for v in s['vehicles']),
            'ring_direction_mismatch_samples':sum(v.get('ring_direction_matches') is False
                                                 for s in zone_samples for v in s['vehicles'])}
    signals=run.get('signal_crossings',[])
    crossings=run.get('crossing_walkers',{})
    return {'run_completed':run.get('success') is True,'result':run.get('result'),'error':run.get('error'),
        'route_scope':f'original S01 to {terminal}' if presentation else run.get('course'),
        'first_city_through_R01_gate':dict(end_event=first_ring,statistics=first_city) if first_ring else None,
        'completed_laps':run.get('completed_laps',0),'speed_statistics':totals,
        'speed_note':'Time-weighted distance/time. Urban includes junctions; moving excludes only speeds below 0.1m/s, not slow traffic. No unimpeded-road claim.',
        'peak_kmh':max((s['speed_mps']*3.6 for s in samples),default=None),
        'sample_gaps_over_0_5s':gaps,'native_acceleration_mps2':quantiles([s.get('longitudinal_acceleration_mps2') for s in samples]),
        'native_jerk_mps3':quantiles([s.get('longitudinal_jerk_mps3') for s in samples]),
        'minimum_traffic_count':min(counts) if counts else None,'traffic_seed':traffic.get('scenario_seed'),
        'traffic_zone_audit':zone_audit,
        'traffic_actor_loss':traffic.get('unexpected_actor_loss',[]),
        'bus_collisions':run.get('collisions',[]),'npc_collisions':traffic.get('collisions',[]),
        'signal_crossing_count':len(signals),'signal_violations':[s for s in signals if s.get('violation')],
        'signal_phase_transitions':[s for s in signals if s.get('phase_transition')],
        'hazard_events':run.get('hazard_events',[]),'service_events':run.get('service_events',[]),
        'crossing_coverage':crossings.get('physical_crossings_complete'),
        'strict_goal_proven':False,
        'outstanding_evidence':['independent full-body road-boundary audit','cause classification for hard braking and low speed',
                                'pedestrian yielding and restart audit',
                                (f'S01 to {terminal} with >=40 vehicles and evidenced interactions' if presentation else
                                 'one full service lap with >=40 vehicles and evidenced interactions')]}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();data=args.report.read_bytes();result=summarize(json.loads(data))
    result['source_sha256']=hashlib.sha256(data).hexdigest()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('run_completed','completed_laps','speed_statistics','minimum_traffic_count','strict_goal_proven')}))


if __name__=='__main__':main()
