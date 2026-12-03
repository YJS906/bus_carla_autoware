"""Match junction traversals, near-stops, native signal crossings and recorded video frames."""
import argparse
from bisect import bisect_left, bisect_right
import csv
import gzip
import json
import math
import subprocess
from pathlib import Path


def nearest(index, values, value):
    i = min(len(index) - 1, bisect_left(index, value))
    if i and abs(index[i-1]-value) < abs(index[i]-value):
        i -= 1
    return values[i]


def match_stop_targets(junctions, samples, factor_file):
    # Match CARLA rear-axle coordinates to the stop pose, not simply to a
    # non-empty planning-factor topic (a far red signal can be active).
    packets = []
    with factor_file.open() as stream:
        for line in stream:
            t, module, points = json.loads(line)
            if points:
                packets.append((t, module, points))
    packets.sort(key=lambda row: row[0])
    times = [row[0] for row in packets]
    sample_times = [row['sim_time'] for row in samples]
    for junction in junctions:
        for event in junction['near_stop_episodes']:
            start = event['sim_time']
            sample = nearest(sample_times, samples, start)
            x, y = sample['rear_xyz'][:2]
            matches = {}
            for t, module, points in packets[bisect_left(times,start-5):bisect_right(times,start+.5)]:
                for detail, px, py, dist, _ in points:
                    if math.hypot(x-px,y-py)>2. or not -4 <= dist <= 25:
                        continue
                    matches.setdefault((module,detail), round(t-start,3))
            event['matched_stop_targets'] = [dict(module=m, detail=detail, first_s_relative=dt)
                for (m,detail),dt in sorted(matches.items(),key=lambda item:item[1])]


def audit(directory, factor_file=None):
    report = json.loads((directory / 'service/service.json').read_bytes())
    samples = report['samples']
    route = json.loads((Path(__file__).resolve().parents[1] / 'scenarios/bus/town05_bus_route.json').read_bytes())
    points = sorted((p for seg in route['segments'] for p in seg['points']), key=lambda p:p['route_distance_m'])
    arcs = [p['route_distance_m'] for p in points]
    frames = [s['native_frame'] for s in samples]
    with (directory / 'drive.mp4.frames.csv').open() as stream:
        video = [(int(row[1]), int(row[0])) for row in csv.reader(stream)]
    native_frames = [row[0] for row in video]
    # The chase-camera writer emits a constant frame rate independently of CARLA ticks.
    rate = subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0',
        '-show_entries','stream=r_frame_rate','-of','csv=p=0',directory/'drive.mp4'], text=True)
    num, den = map(int, rate.strip().split('/'))
    def timestamp(frame):
        return round(nearest(native_frames,video,frame)[1]*den/num,2)
    crossings = []
    for c in report['signal_crossings']:
        s = nearest(frames,samples,c['frame'])
        crossings.append(dict(group=c['group_id'],line=c['stop_line_id'],state=c['state'],
                              progress_m=s['progress_m'],native_frame=c['frame'],front_xy=c.get('front_xy'),video_s=timestamp(c['frame'])))
    results = []
    for lo,hi in report['junction_approach_policy']['junction_intervals_m']:
        pairs = [(a,b) for a,b in zip(samples,samples[1:]) if lo<=a['progress_m']<hi]
        if not pairs:
            continue
        first,last = pairs[0][0],pairs[-1][1]
        yaw = [nearest(arcs,points,p)['carla']['yaw_deg'] for p in (lo,hi)]
        delta = (yaw[1]-yaw[0]+180)%360-180
        headings = [p['carla']['yaw_deg'] for p in points if lo <= p['route_distance_m'] <= hi]
        excursion = max((abs((h-yaw[0]+180)%360-180) for h in headings), default=0.)
        if delta > 25:
            turn = 'right'
        elif delta < -25:
            turn = 'left'
        elif excursion > 25:
            turn = 'compound'
        else:
            turn = 'through'
        stopped = 0.
        gap_seconds = 0.
        episodes = []
        current = None
        for a,b in pairs:
            dt = b['sim_time']-a['sim_time']
            if max(a['speed_mps'],b['speed_mps']) < 1/3.6 and dt<=.5:
                if current is None:
                    current = dict(sim_time=a['sim_time'], video_s=timestamp(a['native_frame']),progress_m=a['progress_m'],seconds=0.)
                    episodes.append(current)
                current['seconds'] += dt
            else:
                current = None
            if dt > .5:
                gap_seconds += dt
            elif .5*(a['speed_mps']+b['speed_mps'])<.1:
                stopped += dt
        dt = last['sim_time']-first['sim_time']
        # A nearby signal is an association for review, not a cause of a stop.
        signals = [c for c in crossings if lo-25<=c['progress_m']<=lo+3]
        results.append(dict(start_m=lo,end_m=hi,turn=turn, sample_gap_s=gap_seconds,
            heading_change_deg=delta,approach_crossings=signals,video_start_s=timestamp(first['native_frame']),
            elapsed_s=dt,stopped_s=stopped,mean_kmh=3.6*(last['distance_m']-first['distance_m'])/dt,
            minimum_kmh=min(a['speed_mps']*3.6 for a,b in pairs),near_stop_episodes=episodes))
    factor_file = factor_file or directory/'factors.jsonl'
    if factor_file.exists():
        match_stop_targets(results, samples, factor_file)
    snapshots=[]
    for path in sorted((directory/'service/stops').glob('*.json*')):
        if path.suffix not in ('.json', '.gz'):
            continue
        data = path.read_bytes()
        r=json.loads(gzip.decompress(data) if path.suffix == '.gz' else data)
        controls=[dict(module=k,detail=f['detail'],distance_m=p['distance'],evidence=f['safety_factors']['detail'])
                  for k,v in r['factors'].items() if v['age_wall_s']<=.6
                  for f in v['message']['factors'] if f['behavior']==3 for p in f['control_points']
                  if -3<=p['distance']<=8]
        snapshots.append(dict(file=path.name,progress_m=r['progress_m'],sim_time=r['sim_time'],controls=controls))
    sample_times = [row['sim_time'] for row in samples]
    for stop in snapshots:
        s = nearest(sample_times, samples, stop['sim_time'])
        stop.update(video_s=timestamp(s['native_frame']), rear_xyz=s['rear_xyz'], road=s['road'], lane=s['lane'])
        related = [(j, c) for j in results for c in j['approach_crossings']
                   if c['progress_m']-25 <= stop['progress_m'] <= j['end_m']+3]
        if related:
            j, c = min(related, key=lambda pair: abs(stop['progress_m']-pair[1]['progress_m']))
            stop['group'] = c['group']
            stop['front_passed_line_video_s'] = c['video_s']
            stop['phase'] = ('before_stop_line' if s['native_frame'] < c['native_frame'] else
                             'exit' if stop['progress_m'] >= j['end_m']-7.31 else 'after_entry')
        else:
            stop['phase'] = 'outside_associated_signal'
    for junction in results:
        for event in junction['near_stop_episodes']:
            sample = nearest(sample_times, samples, event['sim_time'])
            event.update(road=sample['road'], lane=sample['lane'], rear_xyz=sample['rear_xyz'])
            signals = junction['approach_crossings']
            if signals:
                signal = min(signals, key=lambda c: abs(c['progress_m']-event['progress_m']))
                event.update(signal_group=signal['group'], stop_line=signal['line'],
                             front_passed_line_video_s=signal['video_s'])
                event['phase'] = ('before_stop_line' if sample['native_frame'] < signal['native_frame']
                                  else 'exit' if event['progress_m'] >= junction['end_m']-7.31
                                  else 'after_entry')
            else:
                event['phase'] = 'outside_associated_signal'
            event['stop_snapshots'] = [
                stop['file'] for stop in snapshots
                if event['sim_time'] - 0.5 <= stop['sim_time'] <= event['sim_time'] + event['seconds'] + 0.5
                and abs(stop['progress_m'] - event['progress_m']) <= 2.0]
    return dict(junctions=results,signal_crossings=crossings,stop_snapshots=snapshots)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--factors',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    (args.output or args.directory/'junctions.json').write_text(json.dumps(audit(args.directory,args.factors),indent=2)+'\n')
