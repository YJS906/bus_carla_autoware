#!/usr/bin/env python3
"""Summarize same-frame native comfort observations; no acceptance verdict.

Exploratory events flag >0.25m/s loss per sample below1.5m/s, with dt<=0.1s.
These search criteria are NOT frozen ride-comfort pass/fail thresholds.
"""
import argparse
import json
from pathlib import Path
import statistics


def read_rows(path):
    rows=[];incomplete=0
    for line in path.read_text().splitlines():
        try:rows.append(json.loads(line))
        except json.JSONDecodeError:incomplete+=1
    return rows,incomplete


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',type=Path,required=True)
    p.add_argument('--service-log',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();rows,incomplete=read_rows(a.input)
    offsets=[];events=[]
    if a.service_log:
        service,_=read_rows(a.service_log)
        offsets=[r['native_sim_time']-r['sim_time'] for r in service if 'native_sim_time'in r and 'sim_time'in r]
        events=[r for r in service if r.get('event') in ['service_completed','stop_observation_started','stop_observation_ended','crossing_started','crossing_finished','random_bell_pressed','course_speed_cap']]
    offset=statistics.median(offsets) if offsets else None
    valid=[];groups=[]
    for previous,row in zip(rows,rows[1:]):
        dt=row['native_sim_time']-previous['native_sim_time']
        if not 0<dt<=.1:continue
        acceleration=(row['speed_mps']-previous['speed_mps'])/dt
        valid.append(acceleration)
        if 0.25<previous['speed_mps']<=1.5 and row['speed_mps']-previous['speed_mps']<-.25:
            sample={'native_sim_time':row['native_sim_time'],'frame':row['native_frame'],
                'previous_speed_mps':previous['speed_mps'],'speed_mps':row['speed_mps'],
                'dt_s':dt,'speed_derivative_mps2':acceleration,
                'reported_acceleration_mps2':row['acceleration_mps2'],
                'previous_brake':previous['brake'],'brake':row['brake'],'throttle':row['throttle'],
                'gear':row['gear'],'hand_brake':row['hand_brake'],
                'control_same_observed_frame':row['control_same_observed_frame'],
                'approx_ros_sim_time':row['native_sim_time']-offset if offset is not None else None}
            if groups and row['native_sim_time']-groups[-1][-1]['native_sim_time']<=.5:groups[-1].append(sample)
            else:groups.append([sample])
    summaries=[]
    for group in groups:
        worst=min(group,key=lambda r:r['speed_derivative_mps2'])
        if offset is not None:
            nearest=min(events,key=lambda e:abs(e['sim_time']-worst['approx_ros_sim_time'])) if events else None
            worst['nearest_service_event']=nearest
        worst['samples_in_episode']=len(group);summaries.append(worst)
    result={'input':str(a.input),'samples':len(rows),'incomplete_json_lines':incomplete,
        'sample_time_span_s':rows[-1]['native_sim_time']-rows[0]['native_sim_time'] if rows else 0,
        'control_same_frame_fraction':sum(r['control_same_observed_frame']for r in rows)/len(rows) if rows else None,
        'minimum_speed_derivative_mps2':min(valid)if valid else None,
        'maximum_speed_derivative_mps2':max(valid)if valid else None,
        'native_minus_ros_median_s':offset,'low_speed_velocity_loss_episodes':summaries,
        'limits':['Exploratory event search, not final ride-comfort or safety verdict.',
                  'Control is cached actor data; same observed frame does not prove internal solver actuation timing.',
                  'ROS time association uses median service-frame offset; inspect exact bag/native frame evidence before causal claims.']}
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'samples':len(rows),'episodes':len(summaries),'minimum_speed_derivative_mps2':result['minimum_speed_derivative_mps2']}))


if __name__=='__main__':main()
