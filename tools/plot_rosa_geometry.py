"""Plot a static measure_rosa_geometry scan and evaluate parallel clearance (metres)."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def interval(rail_left, vehicle_left, vehicle_right, obstacle_right, hard, nominal):
    # CARLA +Y points right. Empty intervals remain empty, never clipped to zero.
    return rail_left + hard - vehicle_left, obstacle_right - nominal - vehicle_right


def plot(out, stop, actor):
    data = json.loads((out/'geometry.json').read_text())
    hard = float(next(line.split(':')[1] for line in (out/'path_optimizer.yaml').read_text().splitlines()
                      if 'hard_clearance_from_road:' in line))
    nominal = json.loads((out/'margins.json').read_text())['obstacle_stop.obstacle_filtering.lateral_margin.nominal.default']
    cfg = data['profile']
    t = np.array(data['transform'])
    snap = json.loads(stop.read_text())
    other = next(v for v in snap['actors'] if v['id']==actor)
    # Transform adjacent static vehicle from the approach to the lineup frame.
    yaw = np.deg2rad(other['yaw'])
    c, s = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c,-s],[s,c]])
    def local(xy):
        return (np.array(xy)-t[:2,3])@t[:2,:2]
    corners = np.array([[-1,-1],[1,-1],[1,1],[-1,1],[-1,-1]])
    box = local((corners*other['bbox_extent'][:2]+other['bbox_location'][:2])@rot.T+other['xyz'][:2])
    sm = next(v for k,v in snap.items() if k.endswith('smoother/path'))
    bound = local([[v['x'],-v['y']] for v in sm['left_bound']])
    lane, width = data['lane'][-2:]
    scan = np.load(out/'scan.npz')
    p,r = scan['mesh'],scan['rays']
    bus = r[r[:,3]==1]
    wall = r[(r[:,3]==0)&(r[:,2]==.63)]
    wheels = np.array(data['wheels'])
    front = bus[(bus[:,2]==.63)&(abs(bus[:,0]-wheels[0,0])<.1)]
    x = wheels[0,0]
    if not box[:,0].min()<x<box[:,0].max() or abs(box[0,1]-box[1,1])>.02:
        raise ValueError('Need a parallel stopped vehicle alongside front axle')
    rail = np.interp(x,wall[:,0],wall[:,1])
    left,right = -cfg['wheel_tread']/2-cfg['left_overhang'],cfg['wheel_tread']/2+cfg['right_overhang']
    observed = front[:,1].min(),front[:,1].max()
    lo,hi = interval(rail-lane,*observed,box[:,1].min()-lane,hard,nominal)
    result = dict(front_ray_limits=observed,rail_from_center=rail-lane,car_edge_from_center=box[:,1].min()-lane,
                  required_min_right_offset=lo,allowed_max_right_offset=hi,deficit=lo-hi,
                  symmetric_front_contact_width=observed[1]-observed[0],plan_width=right-left,
                  box_clearance_at_wheel=rail*-1+left,front_wheel_gap=observed[0]-rail,
                  front_wheel_car_gap=box[:,1].min()-observed[1])
    for title,q in [('lower',p[p[:,2]<1.25]),('whole',p)]:
        result[title]=[q.min(axis=0).tolist(),q.max(axis=0).tolist()]
    (out/'cross_section.json').write_text(json.dumps(result,indent=2))
    fig,(ax,side)=plt.subplots(2,1,figsize=(12,9),layout='constrained')
    b,e = np.array(data['bbox'])
    ax.scatter(*p[::15,:2].T,s=.12,color='#377fa2',label='Visible mesh')
    ax.scatter(*bus[:,:2].T,s=.6,c='#dd7300',label='Bus ray hits')
    ax.plot(*(corners*e[:2]+b[:2]).T,'--',color='black',label='Actor box')
    for pad,style in [(0,'-'),(hard,':')]:
        ax.plot(corners[:,0]*(e[0]+pad)+b[0],corners[:,1]*((right-left)/2+pad)+(right+left)/2,
                style,color='#a00050',label='Plan + %.2f m'%pad)
    for i in (-1,0,1):
        ax.axhline(lane+i*width/2,color='grey',ls=':' if not i else '-')
    ax.plot(*wall[:,:2].T,color='red',lw=2,label='Rail at wheel height')
    ax.plot(*bound.T,'--',color='green',label='Smoother boundary')
    ax.plot(*box.T,color='#442288',label='Adjacent Tesla box')
    ax.scatter(*wheels[:,:2].T,marker='+',c='black',s=90)
    ax.set(xlim=(-6,5),ylim=(3.2,-4),xlabel='Forward (m)',ylabel='Right (m)',title='R05 static lineup | actor coordinates')
    ax.set_aspect('equal')
    ax.legend(loc='center left',bbox_to_anchor=(1, .5),markerscale=3)
    side.scatter(*p[::5,1:3].T,s=.1,color='#377fa2')
    side.scatter(*front[:,1:3].T,c='orange')
    side.plot([rail,rail],[0,1.25],c='red',lw=4)
    side.axvline(left,color='#a00050')
    side.axvline(right,color='#a00050')
    side.axvline(lane,color='grey',ls=':')
    side.set(xlabel='Right (m)',ylabel='Height (m)',title='All visible surfaces projected end-on | front-wheel ray hits at 0.63 m')
    side.set_aspect('equal')
    fig.savefig(out/'geometry.png',dpi=160)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('out',type=Path)
    ap.add_argument('stop',type=Path)
    ap.add_argument('actor',type=int)
    args=ap.parse_args()
    plot(args.out,args.stop,args.actor)
