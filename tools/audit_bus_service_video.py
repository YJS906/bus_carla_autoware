"""Locate service, crossings, and a recorded lead-car stop/restart in the chase video."""
import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path

from audit_bus_comfort_windows import audit as audit_comfort


def nearest_index(sorted_values, value):
    i = min(bisect_left(sorted_values, value), len(sorted_values)-1)
    return i-1 if i and value-sorted_values[i-1] < sorted_values[i]-value else i


def audit(directory):
    run = json.loads((directory/'service/service.json').read_bytes())
    crosswalks = json.loads((directory/'crosswalk.json').read_bytes())
    with (directory/'drive.mp4.frames.csv').open() as stream:
        index = [(int(video),int(frame),float(stamp)) for video,frame,stamp in csv.reader(stream)]
    frames = [frame for _,frame,_ in index]
    native_stamps = [stamp for _,_,stamp in index]
    samples = run['samples']
    sim_times = [s['sim_time'] for s in samples]

    def video_time(axis, value):
        if value is None or not axis[0] <= value <= axis[-1]:
            return None
        return index[nearest_index(axis,value)][0]/10.

    def sim_to_video(stamp):
        sample = samples[nearest_index(sim_times,stamp)]
        return video_time(frames,sample['native_frame'])

    restarts = {e['key']:e['sim_time'] for e in run['restart_events']}
    service = [dict(station=e['station'], reasons=e['reasons'], boarded=e['boarded'],
                    hold_s=e['hold_sim_s'], completed_video_s=sim_to_video(e['sim_time']),
                    restart_video_s=sim_to_video(restarts[e['key']]) if e['key'] in restarts else None)
               for e in run['service_events']]
    crossings = [dict(crosswalk=e['crosswalk'], actor=e['actor'],
                      entry_video_s=video_time(native_stamps,e.get('started')),
                      exit_video_s=video_time(native_stamps,e.get('finished')),
                      subsequent_bus_entry_video_s=video_time(native_stamps,e['first_subsequent_bus_entry_s']),
                      overlapping_frames=e['overlapping_frames'], observed=e['road_crossing_covered'])
                 for e in crosswalks]
    lines = [dict(group=e['group_id'], state=e['state'], phase_transition=e['phase_transition'],
                  violation=e['violation'], video_s=video_time(frames,e['frame']))
             for e in run['signal_crossings']]
    lead = run['course_traffic'].get('departure_lead')
    evidence = {}
    if lead:
        # Restrict to the observed same-lane departure episode. A later meeting
        # with the same actor after it leaves this lane cannot count as a restart.
        for row in run['course_traffic']['samples']:
            t = row['sim_time']
            if t < sim_times[0]:
                continue
            if t > sim_times[0]+60:
                break
            sample = samples[nearest_index(sim_times,t)]
            other = next((v for v in row['vehicles'] if v['id']==lead['id']), None)
            if other is None or abs(sample['sim_time']-t)>.4:
                continue
            ego = row['following_ego']
            x,y = ego['origin_xy']
            dx,dy = other['xyz'][0]-x,other['xyz'][1]-y
            hx,hy = ego['heading']
            aligned = ((other['road'],other['lane'])==(sample['road'],sample['lane']) and
                       other.get('relative_direction')=='same' and
                       0<dx*hx+dy*hy<30 and abs(dy*hx-dx*hy)<2.2)
            if not aligned:
                evidence.clear()
                continue
            bus_kmh = sample['speed_mps']*3.6
            stage = None
            if not evidence and bus_kmh>1.8:
                stage = 'approaching'
            elif 'approaching' in evidence and 'stopped' not in evidence and bus_kmh<.36 and other['speed_kmh']<.4:
                stage = 'stopped'
            elif 'stopped' in evidence and bus_kmh>2 and other['speed_kmh']>3:
                stage = 'moving_again'
            if stage:
                evidence[stage] = dict(video_s=sim_to_video(t), sim_s=t, bus_kmh=bus_kmh,
                                       lead_kmh=other['speed_kmh'], body_gap_m=other['bbox_clearance_m'])
                if stage=='moving_again':
                    break
    result = dict(start_video_s=sim_to_video(sim_times[0]),end_video_s=sim_to_video(sim_times[-1]),
                service=service,signal_lines=lines,crossings=crossings,
                departure_lead_id=lead['id'] if lead else None,departure_lead=evidence)
    if run.get('terminal') == 'R06':
        result['ring_stages'] = [
            dict(stage=e['stage'], native_s=e['native_s'], video_s=sim_to_video(e['sim_time']))
            for e in run['events'] if e['event']=='ring_stage']
        result['route_anchors'] = [
            dict(anchor=e['anchor'], progress_m=e['progress_m'], video_s=sim_to_video(e['sim_time']))
            for e in run['events'] if e['event']=='loop_anchor_passed']
        walkers = run['crossing_walkers']
        for walker in walkers['walkers']:
            if walker['mode'] != 'jaywalking':
                continue
            rows = [r for r in walkers['samples'] if r['id']==walker['id'] and r['cycle']==0]
            crossed = [r for r in rows if r['state']=='crossing']
            if not crossed:
                continue
            start = crossed[0]
            stopped = next((r for r in crossed if r['ego_speed_mps'] < .1 and r['brake'] > .05), None)
            restart = next((r for r in rows if stopped and r['t'] > stopped['t']
                            and r['ego_speed_mps'] > 1.), None)
            response = [s['longitudinal_acceleration_mps2'] for s in samples
                        if stopped and start['native_frame'] <= s['native_frame'] <= stopped['native_frame']
                        and s.get('longitudinal_acceleration_mps2') is not None]
            result['jaywalker'] = dict(actor_id=walker['id'], entry_kmh=start['ego_speed_mps']*3.6,
                entry_video_s=video_time(frames,start['native_frame']),
                stop_video_s=video_time(frames,stopped['native_frame']) if stopped else None,
                restart_video_s=video_time(frames,restart['native_frame']) if restart else None,
                minimum_person_body_gap_m=min(r['ego_clearance_m'] for r in crossed),
                recorded_minimum_acceleration_to_stop_mps2=min(response,default=None),
                stop_factor=walkers.get('midblock_stop_cause'))
            if stopped:
                section = dict(run, samples=[start, stopped])
                with (directory/'native.jsonl').open() as trace:
                    comfort = audit_comfort(section, trace)
                result['jaywalker']['native_braking_to_stop'] = dict(
                    minimum_mps2=comfort['acceleration_mps2']['minimum'],
                    measured_window_s=.05, missing_frames=comfort['missing_frames'],
                    hard_brakes=comfort['acceleration_mps2']['episodes'])
    return result


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    result=audit(args.directory)
    (args.directory/'video-events.json').write_text(json.dumps(result,indent=2)+'\n')
