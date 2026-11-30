#!/usr/bin/env python3
"""Offline fit of observed acceleration persistence, excluding held-out vehicles.

Reads the compact motion inventory; no runtime oracle, ROS or simulator access.
Fit describes this traffic sample only and needs independent replay validation.
"""
import argparse
import json
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inventory',type=Path,required=True)
    p.add_argument('--exclude',nargs='+',required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    data=json.loads(a.inventory.read_text())
    profiles={h:[] for h in [.1,.25,.5,1.,2.,2.5]}
    actors=0
    for uid,rows in data['motion'].items():
        if uid in a.exclude:continue
        actors+=1;estimates={}
        for i,row in enumerate(rows):
            if i<10 or abs(row['t']-rows[i-10]['t']-.5)>.01:continue
            times=[x['t']-row['t'] for x in rows[i-10:i+1]]
            mean=sum(times)/len(times)
            v=[x['speed'] for x in rows[i-10:i+1]];vm=sum(v)/len(v)
            den=sum((t-mean)**2 for t in times)
            estimates[i]=sum((t-mean)*(s-vm) for t,s in zip(times,v))/den
        for i,acceleration in estimates.items():
            if abs(acceleration)<.5 or rows[i]['speed']<.5:continue
            for horizon in profiles:
                j=i+round(horizon/.05)
                if j not in estimates or abs(rows[j]['t']-rows[i]['t']-horizon)>.01:continue
                profiles[horizon].append((acceleration,estimates[j]))
    lags={str(h):{'n':len(v),
        'least_squares_retained_acceleration':sum(x*y for x,y in v)/sum(x*x for x,y in v),
        'same_sign_fraction':sum(x*y>0 for x,y in v)/len(v)} for h,v in profiles.items() if v}
    if not lags:raise ValueError('No eligible recorded acceleration samples')
    loss=lambda half_life:sum(v['n']*(2**(-float(t)/half_life)-v['least_squares_retained_acceleration'])**2 for t,v in lags.items())
    best=min((i/100 for i in range(5,501)),key=loss)
    result={'actors':actors,'excluded_replay_uuids':sorted(a.exclude),'lags':lags,
        'fitted_half_life_s':best,
        'fit_method':'Least-squares exponential retention weighted by sample count;0.05..5.00s grid step0.01s.',
        'scope':'Recorded20Hz motion, trailing0.5s scalar-speed regression; abs(a)>0.5m/s2 andspeed>0.5m/s; held-out actors excluded. Descriptive fit, not safety proof.'}
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({'actors':actors,'half_life_s':best}))


if __name__=='__main__':main()
