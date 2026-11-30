#!/usr/bin/env python3
"""Read a native lane's complete left boundary, without ticking or controlling CARLA."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import carla


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--road',type=int,required=True)
    parser.add_argument('--lane',type=int,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    client=carla.Client('127.0.0.1',2000);client.set_timeout(10)
    native=client.get_world().get_map()
    road=ET.fromstring(native.to_opendrive()).find(f"road[@id='{args.road}']")
    if road is None:raise ValueError('Native road does not exist')
    length=float(road.attrib['length']);rows=[]
    # get_topology pairs need not delimit the entire road. Sample the native
    # OpenDRIVE s extent and let get_waypoint_xodr resolve lane availability.
    for s in sorted(set([0.,length]+[i*.5 for i in range(int(length/.5)+1)])):
        w=native.get_waypoint_xodr(args.road,args.lane,s)
        if w is None or w.is_junction:continue
        t=w.transform;right=t.get_right_vector();p=t.location
        rows.append({'s':s,'edge_xyz':[p.x-right.x*w.lane_width/2,p.y-right.y*w.lane_width/2,p.z],
                     'right_xy':[right.x,right.y],'yaw_deg':t.rotation.yaw,
                     'left_marking':str(w.left_lane_marking.type),'lane_width_m':w.lane_width})
    if not rows:raise ValueError('No eligible nonjunction lane samples')
    args.output.write_text(json.dumps({'map':native.name,'road':args.road,'lane':args.lane,
        'road_length_m':length,'edge':'native left boundary; permitted side is lane right',
        'samples':rows},indent=2)+'\n')


if __name__=='__main__':main()
