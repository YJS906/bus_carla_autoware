#!/usr/bin/env python3
"""Observe native bus snapshots/control at simulator tick rate; never tick or drive.

Control is a cached actor value, not part of ActorSnapshot. Record the frame
range around its read so consumers can exclude observations spanning two frames.
Native frame IDs join this stream to the service report without ROS clock guesses.
"""
import argparse
import json
import math
from pathlib import Path
import time
import carla


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration',type=float,default=7600)
    p.add_argument('--telemetry',action='store_true',help='Also read engine/wheel telemetry; observational RPC only')
    a=p.parse_args()
    client=carla.Client('127.0.0.1',2000);client.set_timeout(5)
    world=client.get_world();world.wait_for_tick(5)
    egos=[x for x in world.get_actors().filter('vehicle.*') if x.attributes.get('role_name')=='ego_vehicle']
    if len(egos)!=1:raise RuntimeError('Expected exactly one ego vehicle')
    ego=egos[0];previous=None;count=0;deadline=time.monotonic()+a.duration
    box=ego.bounding_box
    box_record={'location_xyz':[box.location.x,box.location.y,box.location.z],
                'extent_xyz':[box.extent.x,box.extent.y,box.extent.z],
                'rotation_rpy':[box.rotation.roll,box.rotation.pitch,box.rotation.yaw]}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('x') as output:
        while time.monotonic()<deadline:
            snapshot=world.wait_for_tick(5);state=snapshot.find(ego.id)
            if state is None:raise RuntimeError('Ego disappeared; do not attach to a replacement silently')
            control=ego.get_control()
            telemetry=ego.get_telemetry_data() if a.telemetry else None
            after=world.get_snapshot()
            velocity=state.get_velocity();accel=state.get_acceleration();transform=state.get_transform();forward=transform.get_forward_vector()
            speed=velocity.x*forward.x+velocity.y*forward.y+velocity.z*forward.z
            longitudinal_accel=accel.x*forward.x+accel.y*forward.y+accel.z*forward.z
            stamp=snapshot.timestamp.elapsed_seconds
            row={'native_frame':snapshot.frame,'native_sim_time':stamp,'ego_id':ego.id,
                'xyz':[transform.location.x,transform.location.y,transform.location.z],
                'native_rotation_rpy':[transform.rotation.roll,transform.rotation.pitch,transform.rotation.yaw],
                'native_bounding_box':box_record,
                'native_body_vertices_world':[[p.x,p.y,p.z] for p in box.get_world_vertices(transform)],
                'speed_mps':speed,'velocity_world':[velocity.x,velocity.y,velocity.z],
                'acceleration_mps2':longitudinal_accel,'native_acceleration_world':[accel.x,accel.y,accel.z],
                'throttle':control.throttle,'brake':control.brake,'gear':control.gear,
                'hand_brake':control.hand_brake,'reverse':control.reverse,
                'control_read_end_frame':after.frame,'control_same_observed_frame':after.frame==snapshot.frame}
            if telemetry is not None:
                row['telemetry']={name:getattr(telemetry,name) for name in
                    ('speed','steer','throttle','brake','engine_rpm','gear','drag')}
                row['telemetry']['wheels']=[{name:getattr(wheel,name) for name in
                    ('omega','torque','long_force','lat_force','long_slip','lat_slip',
                     'tire_load','tire_friction','normalized_tire_load')} for wheel in telemetry.wheels]
            if previous is not None:
                dt=stamp-previous[0];row['dt_s']=dt
                if 0<dt<=.1:
                    row['speed_derivative_mps2']=(speed-previous[1])/dt
                    row['acceleration_derivative_mps3']=(longitudinal_accel-previous[2])/dt
            previous=(stamp,speed,longitudinal_accel)
            output.write(json.dumps(row)+'\n');count+=1
            if count%20==0:output.flush()
    print(json.dumps({'samples':count,'output':str(a.output)}))


if __name__=='__main__':main()
