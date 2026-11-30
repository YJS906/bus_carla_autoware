#!/usr/bin/env python3
"""Open-loop bus pedal calibration in an otherwise empty CARLA world.

This is actuator measurement, not Autoware driving validation. Temporarily
owns the synchronous tick only when no ego/other vehicles or pedestrians exist.
Restores world settings and destroys its own actor/sensor in finally.
"""
import argparse
import json
import math
from pathlib import Path
import statistics

import carla


def measured_stop(samples, hold_s=.5, speed_limit_mps=.1):
    """First sustained stop; distance follows the observed actor positions."""
    distance = 0.
    arrival = None
    for index, sample in enumerate(samples):
        if index:
            previous = samples[index - 1]
            distance += math.hypot(sample['x'] - previous['x'], sample['y'] - previous['y'])
        if sample['planar_speed_mps'] > speed_limit_mps:
            arrival = None
            continue
        if arrival is None:
            arrival = (sample['t'], distance)
        if sample['t'] - arrival[0] >= hold_s - 1e-7:
            return {'time_s': arrival[0] - samples[0]['t'], 'distance_m': arrival[1],
                    'confirmed_hold_s': sample['t'] - arrival[0]}
    return None


def run(output, speeds=(2.78,5.56), acceleration_pedal=.65, extended=False,
        mass_kg=None, brake_pedals=None, throttle_pedals=None, port=2000, observation_s=1.,
        vehicle_blueprint='vehicle.mitsubishi.fusorosa', world_step=.05, physics_step=None):
    client=carla.Client('127.0.0.1',port);client.set_timeout(10)
    world=client.get_world()
    if world.get_map().name.rsplit('/',1)[-1] not in ('Town05','Town05_Opt'):
        raise RuntimeError('Town05 is required')
    original=world.get_settings()
    if original.synchronous_mode:
        raise RuntimeError('Existing synchronous tick owner; refusing calibration')
    # A newly connected client can have an empty dynamic actor cache until its first tick.
    world.wait_for_tick(10)
    actors=world.get_actors()
    if actors.filter('vehicle.*') or actors.filter('walker.pedestrian.*'):
        raise RuntimeError('Calibration requires an empty world; no actors will be removed')
    bus=sensor=None;collisions=[];active=[False]
    result={'purpose':'open_loop_pedal_calibration_not_autoware_validation','cases':[],
            'vehicle_blueprint':vehicle_blueprint,'rpc_port':port,'observation_s':observation_s,'mass_override_kg':mass_kg,'changes_adopted_for_ego':False}
    try:
        settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=world_step
        if physics_step is not None:
            settings.substepping=True
            settings.max_substeps=math.ceil(world_step/physics_step-1e-9)
            settings.max_substep_delta_time=physics_step
        world.apply_settings(settings)
        settings=world.get_settings()
        if abs(settings.fixed_delta_seconds-world_step)>1e-7:
            raise RuntimeError('Requested world timestep was not applied')
        if physics_step is not None and (not settings.substepping or
                abs(settings.max_substep_delta_time-physics_step)>1e-7 or
                settings.max_substeps!=math.ceil(world_step/physics_step-1e-9)):
            raise RuntimeError('Requested physics substeps were not applied')
        result['world_settings']={'fixed_delta_seconds':settings.fixed_delta_seconds,
            'substepping':settings.substepping,
            'max_substep_delta_time':settings.max_substep_delta_time,
            'max_substeps':settings.max_substeps}
        native=world.get_map();wp=native.get_waypoint_xodr(37,-2,330)
        origin=wp.transform;origin.location.z+=.4
        bp=world.get_blueprint_library().find(vehicle_blueprint)
        bp.set_attribute('role_name','bus_actuation_probe')
        bus=world.spawn_actor(bp,origin)
        physics=bus.get_physics_control()
        result['original_mass_kg']=physics.mass
        if mass_kg is not None:
            physics.mass=mass_kg
            bus.apply_physics_control(physics)
            # Applying physics is asynchronous. Verify the completed simulator
            # frame rather than immediately reading the old physics state.
            world.tick()
        measured=bus.get_physics_control()
        if mass_kg is not None and abs(measured.mass-mass_kg)>.01:
            raise RuntimeError('Requested diagnostic mass was not applied')
        result['measured_mass_kg']=measured.mass
        result['wheel_physics']=[{'radius_cm':w.radius,'tire_friction':w.tire_friction,
            'max_brake_torque':w.max_brake_torque} for w in measured.wheels]
        sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=bus)
        sensor.listen(lambda e:collisions.append({'frame':e.frame,'actor':e.other_actor.type_id}) if active[0] else None)
        forward=wp.transform.get_forward_vector()
        world.get_spectator().set_transform(carla.Transform(
            origin.location+carla.Location(x=20,y=-20,z=12),carla.Rotation(pitch=-25,yaw=135)))
        def speed():
            v=bus.get_velocity();return v.x*forward.x+v.y*forward.y+v.z*forward.z
        def tick(pedal,brake=0):
            bus.apply_control(carla.VehicleControl(throttle=pedal,brake=brake))
            world.tick()
        controls=[('brake',x) for x in ((0,.005,.01,.02,.04,.06,.1,.2,.4,.8)
            if brake_pedals is None else brake_pedals)]+[('throttle',x) for x in (
            (.1,.2,.3,.4,.5,.6) if throttle_pedals is None else throttle_pedals)]
        if extended: controls += [('throttle',x) for x in (.7,.8,.9,1.)]
        for target in speeds:
            for kind,pedal in controls:
                active[0]=False
                for _ in range(round(1.5/world_step)):tick(0,1)
                bus.set_transform(origin)
                bus.set_target_velocity(carla.Vector3D())
                bus.set_target_angular_velocity(carla.Vector3D())
                for _ in range(round(1.5/world_step)):tick(0,1)
                before=len(collisions)
                active[0]=True
                reached=False
                for _ in range(round(20/world_step)):
                    tick(acceleration_pedal)
                    if speed()>=target:
                        reached=True;break
                if not reached:raise RuntimeError('Bus failed to accelerate to calibration speed')
                samples=[]
                for i in range(round(observation_s/settings.fixed_delta_seconds)+1):
                    snap=world.get_snapshot()
                    a=bus.get_acceleration();velocity=bus.get_velocity()
                    v=velocity.x*forward.x+velocity.y*forward.y+velocity.z*forward.z
                    samples.append({'t':snap.timestamp.elapsed_seconds,'speed_mps':v,
                        'planar_speed_mps':math.hypot(velocity.x,velocity.y),
                        'acceleration_mps2':a.x*forward.x+a.y*forward.y+a.z*forward.z,
                        'gear':bus.get_control().gear,'x':bus.get_location().x,'y':bus.get_location().y})
                    tick(pedal if kind=='throttle' else 0,pedal if kind=='brake' else 0)
                active[0]=False
                # Skip the first 0.1s of actuator transition. Exclude stopped
                # samples: zero speed cannot reveal additional brake torque.
                values=[(b['speed_mps']-a['speed_mps'])/(b['t']-a['t'])
                        for a,b in zip(samples,samples[1:]) if
                        .1-1e-7<=a['t']-samples[0]['t']<.5-1e-7 and b['speed_mps']>.5]
                record={'kind':kind,'pedal':pedal,'target_speed_mps':target,
                        'mean_acceleration_mps2':statistics.mean(values) if values else None,
                        'samples':samples,'collisions':collisions[before:]}
                if kind == 'brake':
                    record['sustained_stop'] = measured_stop(samples)
                # Include terminal low-speed behaviour in the diagnostic report;
                # the moving-only fit above intentionally cannot describe it.
                transitions=[{'from_speed_mps':a['speed_mps'],'to_speed_mps':b['speed_mps'],
                    'dt_s':b['t']-a['t'],
                    'acceleration_mps2':(b['speed_mps']-a['speed_mps'])/(b['t']-a['t'])}
                    for a,b in zip(samples,samples[1:])]
                record['minimum_sampled_acceleration_mps2']=min(
                    row['acceleration_mps2'] for row in transitions)
                record['worst_braking_transition']=min(transitions,key=lambda x:x['acceleration_mps2'])
                result['cases'].append(record)
                output.write_text(json.dumps(result,indent=2)+'\n')
                print(kind,pedal,'speed',target,'accel',record['mean_acceleration_mps2'],flush=True)
                if record['collisions']:raise RuntimeError('Collision during calibration')
        result['complete']=True
    finally:
        active[0]=False
        if sensor:sensor.stop();sensor.destroy()
        if bus:bus.destroy()
        world.apply_settings(original)
        result['cleanup']={'actors_destroyed':True,'original_world_settings_restored':True}
        output.write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--speeds',type=float,nargs='+',default=[2.78,5.56])
    parser.add_argument('--acceleration-pedal',type=float,default=.65)
    parser.add_argument('--extended',action='store_true')
    parser.add_argument('--vehicle-blueprint', choices=['vehicle.mitsubishi.fusorosa','vehicle.tesla.model3'],
                        default='vehicle.mitsubishi.fusorosa',help='Vehicle used only in the empty calibration world')
    parser.add_argument('--mass-kg',type=float,
                        help='Diagnostic override on the owned probe only; never changes an ego or saved profile')
    parser.add_argument('--brake-pedals',type=float,nargs='*')
    parser.add_argument('--throttle-pedals',type=float,nargs='*')
    parser.add_argument('--port',type=int,default=2000,help='RPC port of the empty calibration world')
    parser.add_argument('--observation-s',type=float,default=1.,
                        help='Sample duration per pedal after reaching target speed')
    parser.add_argument('--world-step',type=float,default=.05,help='World tick in seconds, isolated calibration only')
    parser.add_argument('--physics-step',type=float,help='Maximum physics timestep; at most 16 substeps per tick')
    args=parser.parse_args();args.output.parent.mkdir(parents=True,exist_ok=True)
    if not .01<=args.world_step<=.05:
        parser.error('World tick must be within [0.01,0.05] seconds')
    if args.physics_step is not None and not args.world_step/16<=args.physics_step<=args.world_step:
        parser.error('Physics timestep must fit between 1 and 16 substeps per world tick')
    if not 1<=args.port<=65535 or not .5<=args.observation_s<=10:
        parser.error('Expected a valid RPC port and observation time from 0.5 to 10 seconds')
    if any(not math.isfinite(v) or not 0<v<=14 for v in args.speeds):
        parser.error('Calibration speeds must be in (0,14] m/s')
    if not 0<args.acceleration_pedal<=1:parser.error('Invalid acceleration pedal')
    if args.mass_kg is not None and (not math.isfinite(args.mass_kg) or not 1000<=args.mass_kg<=20000):
        parser.error('Diagnostic mass must be finite and in [1000,20000] kg')
    for pedals in (args.brake_pedals,args.throttle_pedals):
        if pedals is not None and any(not math.isfinite(x) or not 0<=x<=1 for x in pedals):
            parser.error('Pedals must be finite and in [0,1]')
    if args.brake_pedals==[] and args.throttle_pedals==[] and not args.extended:
        parser.error('At least one control case is required')
    run(args.output,args.speeds,args.acceleration_pedal,args.extended,
        args.mass_kg,args.brake_pedals,args.throttle_pedals,args.port,args.observation_s,args.vehicle_blueprint,
        args.world_step,args.physics_step)
