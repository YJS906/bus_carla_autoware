#!/usr/bin/env python3
"""Summarize recorded Autoware intersection timing diagnostics; no safety verdict."""
import argparse
import json
from pathlib import Path

def summarize(row):
    if row['stage']=='dynamic_obstacle_stop':
        return {'sim_time':row['sim_time'],'stage':row['stage'],
                'source_topic':row['source_topic'],
                'decisions':[{'namespace':m['ns'],'text':m['text'],
                              'position':m['pose']['position']} for m in row['markers']]}
    msg=row['message']; dims=msg['layout']['dim']; data=msg['data']
    result={k:row[k] for k in ('sim_time','stage','lane_id')}
    if len(dims)<2:return dict(result,error='missing dimensions')
    a,b=dims[0]['size'],dims[1]['size']
    if len(data)!=a*b:return dict(result,error='dimension mismatch',size=len(data),shape=[a,b])
    if row['stage']=='ego_ttc':
        if a!=5 or not b:return dict(result,error='unexpected ego array shape')
        times,distances,x,y=[data[i*b:(i+1)*b] for i in range(1,5)]
        result.update(end_time_s=times[-1],distance_m=distances[-1],end_xy=[x[-1],y[-1]],
            arrival_samples=[{'distance_m':distances[i],'time_s':times[i],'xy':[x[i],y[i]]}
                for target in (0,5,10,15,20,25,30,40,50,75)
                for i in [min(range(b),key=lambda j:abs(distances[j]-target))]
                if target<=distances[-1]])
    else:
        keys=['x','y','yaw','length','width','speed_mps','collision','object_enter_s',
              'object_exit_s','ego_start_s','ego_start_m','ego_end_s','ego_end_m',
              'object_enter_x','object_enter_y','object_exit_x','object_exit_y']
        result['objects']=[dict(zip(keys,data[i*b:i*b+len(keys)])) for i in range(1,a)]
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path)
    p.add_argument('--start',type=float,default=0);p.add_argument('--end',type=float,default=float('inf'))
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();rows=[]
    for line in a.input.open():
        row=json.loads(line)
        if a.start<=row['sim_time']<=a.end:rows.append(summarize(row))
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(rows)+'\n')
    print(json.dumps({'rows':len(rows),'invalid':sum('error'in r for r in rows),'output':str(a.output)}))
if __name__=='__main__':main()
