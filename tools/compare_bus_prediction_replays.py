#!/usr/bin/env python3
"""Offline recorded-motion error comparison; no simulator or command publisher.

Future observations are used solely to score predictions. Categories use past
observed velocity/yaw, and do not establish scenario or safety coverage alone.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import statistics


def nearest(rows, times, stamp, tolerance=.026):
    i = bisect.bisect_left(times, stamp)
    options = [j for j in (i-1, i) if 0 <= j < len(times)]
    if not options:
        return None
    j = min(options, key=lambda j: abs(times[j]-stamp))
    return rows[j] if abs(times[j]-stamp) <= tolerance else None


def speed(row):
    v = row['object']['kinematics']['initial_twist_with_covariance']['twist']['linear']
    return math.sqrt(sum(v[k]**2 for k in ('x','y','z')))


def yaw(row):
    q = row['object']['kinematics']['initial_pose_with_covariance']['pose']['orientation']
    return math.atan2(2*(q['w']*q['z']+q['x']*q['y']), 1-2*(q['y']**2+q['z']**2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture', type=Path, required=True)
    parser.add_argument('--replays', type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    truth = sorted(json.loads(args.fixture.read_text())['rows'],key=lambda r:r['object_stamp_s'])
    times = [r['object_stamp_s'] for r in truth]
    result = {'fixture':str(args.fixture),'replays':{},'limitations':[
        'Offline GT-derived positions, not sensor perception validation.',
        'Highest-confidence predicted branch (first on ties), not hindsight best branch.',
        'Motion categories: trailing 0.5s speed change >0.5 m/s2 or <-0.5 m/s2; yaw rate >0.1 rad/s with speed >0.5 m/s.',
        'Position errors do not prove safe intersection behavior, yielding or bus control.']}
    for path in args.replays:
        scores = {}
        for row in json.loads(path.read_text())['rows']:
            t=row['object_stamp_s']; current=nearest(truth,times,t)
            if current is None:
                continue
            categories=['all']; past=nearest(truth,times,t-.5)
            if past is not None:
                dt=t-past['object_stamp_s']
                acceleration=(speed(current)-speed(past))/dt
                delta=yaw(current)-yaw(past)
                omega=abs(math.atan2(math.sin(delta),math.cos(delta))/dt)
                if acceleration > .5: categories.append('accelerating')
                if acceleration < -.5: categories.append('braking')
                if omega > .1 and speed(current) > .5: categories.append('turning')
            objects=row['prediction']['objects']
            if len(objects)!=1:
                raise ValueError('Expected single-vehicle isolated replay')
            branches=objects[0]['kinematics']['predicted_paths']
            if not branches:
                continue
            branch=max(branches,key=lambda p:p['confidence'])
            dt=branch['time_step']['sec']+branch['time_step']['nanosec']/1e9
            if dt<=0:
                raise ValueError('Nonpositive prediction timestep')
            for horizon in (1,2,3):
                future=nearest(truth,times,t+horizon)
                index=round(horizon/dt)
                if future is None or index>=len(branch['path']) or abs(index*dt-horizon)>1e-6:
                    continue
                p=branch['path'][index]['position']; actual=future['position']
                error=math.hypot(p['x']-actual[0],p['y']-actual[1])
                for category in categories:
                    scores.setdefault(category,{}).setdefault(str(horizon),[]).append(error)
        result['replays'][str(path)]={c:{h:{'n':len(v),'mean_m':statistics.mean(v),
            'max_m':max(v),'p95_m':sorted(v)[min(len(v)-1,math.ceil(.95*len(v))-1)]}
            for h,v in horizons.items()} for c,horizons in scores.items()}
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
