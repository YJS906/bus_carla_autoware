"""Locate service, crossings, and a recorded lead-car stop/restart in the chase video."""
import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path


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
    return dict(start_video_s=sim_to_video(sim_times[0]),end_video_s=sim_to_video(sim_times[-1]),
                service=service,signal_lines=lines,crossings=crossings,
                departure_lead_id=lead['id'] if lead else None,departure_lead=evidence)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    result=audit(args.directory)
    (args.directory/'video-events.json').write_text(json.dumps(result,indent=2)+'\n')
