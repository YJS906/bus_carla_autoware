#!/usr/bin/env python3
"""Run isolated Autoware calibration repeats and archive owned observers.

Use the host CARLA virtualenv. Never starts/restarts the simulator, changes
physics, drives the ego directly or continues after a failed calibration.
"""
import argparse
import json
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time
import carla

CONTAINER='selfcar-carla-autoware'
TOPICS=['/clock','/localization/kinematic_state','/localization/acceleration',
        '/control/command/control_cmd','/control/command/actuation_cmd',
        '/vehicle/status/velocity_status','/vehicle/status/gear_status',
        '/system/emergency/hazard_status','/system/operation_mode/state',
        '/planning/scenario_planning/scenario_selector/trajectory',
        '/planning/scenario_planning/velocity_smoother/trajectory',
        '/planning/trajectory','/diagnostics']
SETUP='source /opt/ros/jazzy/setup.bash && source /opt/autoware/setup.bash && source /opt/selfcar_overlay/setup.bash && source /opt/carla_overlay/setup.bash && '


def recorder_command(image, directory, token, topics=TOPICS):
    """One owned recorder, writing compressed MCAP directly to the host."""
    return ['docker','run','--rm','--name',token,'--network','host','--ipc','host',
            '-e','RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
            '-e','CYCLONEDDS_URI=file:///home/aw/cyclonedds.xml',
            '-v',str(directory.resolve())+':/recorded','--entrypoint','bash',image,
            '-lc',SETUP+f'exec ros2 bag record --storage-preset-profile zstd_fast '
            f'--node-name {token} -o /recorded/bag '+' '.join(topics)]


def wait_for_recorder(process, logfile, timeout=30, required=None):
    deadline=time.monotonic()+timeout
    if required is None:
        required=['/clock','/system/emergency/hazard_status',
                  '/planning/scenario_planning/velocity_smoother/trajectory']
    while time.monotonic()<deadline:
        if process.poll() is not None:
            raise RuntimeError('Recorder exited before calibration; inspect recorder.log')
        text=logfile.read_text()
        if all(f"Subscribed to topic '{topic}'" in text for topic in required):
            return
        time.sleep(.1)
    raise RuntimeError('Recorder did not subscribe to required evidence topics')


def run(args):
    client=carla.Client('127.0.0.1',2000);client.set_timeout(5)
    for repeat in range(args.first,args.first+args.count):
        check=subprocess.run(['docker','exec',CONTAINER,'pgrep','-f',
                             '^python3 /tmp/bus-tools/carla_bus_(control_validation|lap|service).py'],
                             stdout=subprocess.DEVNULL)
        if check.returncode!=1:
            raise RuntimeError('Another bus test is active or process inventory failed')
        world=client.get_world();snapshot=world.wait_for_tick(5)
        vehicles=world.get_actors().filter('vehicle.*')
        if len(vehicles)!=1 or world.get_actors().filter('walker.pedestrian.*'):
            raise RuntimeError('Calibration requires only the ego, no walkers')
        ego=vehicles[0]
        if ego.attributes.get('role_name')!='ego_vehicle' or ego.get_velocity().length()>=.05:
            raise RuntimeError('Expected a stationary ego before calibration')
        settings=world.get_settings()
        if (not settings.synchronous_mode or not settings.substepping or
            abs(settings.fixed_delta_seconds-args.world_step)>1e-8 or
            abs(settings.max_substep_delta_time-args.physics_step)>1e-8):
            raise RuntimeError('Runtime timing does not match requested experiment')
        directory=Path(f'{args.prefix}-r{repeat}');directory.mkdir(parents=True,exist_ok=False)
        token=f'stop_calibration_{time.time_ns()}'
        metadata={'frame':snapshot.frame,'native_sim_time':snapshot.timestamp.elapsed_seconds,
                  'vehicle_id':ego.id,'physics':str(ego.get_physics_control()),
                  'world':{k:getattr(settings,k) for k in ('synchronous_mode','fixed_delta_seconds',
                       'substepping','max_substep_delta_time','max_substeps')},
                  'runtime_image':subprocess.check_output(['docker','inspect',CONTAINER,'--format','{{.Config.Image}}'],text=True).strip()}
        (directory/'physics-metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        commands={'recorder':recorder_command(metadata['runtime_image'],directory,token),
                  'native_probe':[sys.executable,'tools/carla_bus_native_comfort_probe.py','--telemetry',
                      '--duration','700','--output',str(directory/'native-comfort.jsonl')],
                  'driver':['./scripts/carla/validate_bus_control','speed',str(directory),'30','-2']}
        (directory/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
        processes={};logs={};codes={};driver_error=None
        try:
            for name,command in commands.items():
                logs[name]=(directory/f'{name}.log').open('w')
                processes[name]=subprocess.Popen(command,stdout=logs[name],stderr=subprocess.STDOUT)
                if name=='recorder':
                    wait_for_recorder(processes[name],directory/'recorder.log')
            (directory/'processes.json').write_text(json.dumps({k:v.pid for k,v in processes.items()},indent=2)+'\n')
            codes['driver']=processes['driver'].wait()
        except BaseException as error:
            driver_error=error
            if 'driver' in processes and processes['driver'].poll() is None:
                processes['driver'].send_signal(signal.SIGINT)
                codes['driver']=processes['driver'].wait(timeout=45)
        finally:
            if 'recorder' in processes and processes['recorder'].poll() is None:
                subprocess.run(['docker','kill','--signal','SIGINT',token],check=False)
            if 'native_probe' in processes and processes['native_probe'].poll() is None:
                processes['native_probe'].send_signal(signal.SIGINT)
            for name in ('recorder','native_probe'):
                if name in processes:codes[name]=processes[name].wait(timeout=45)
            for log in logs.values():log.close()
        bag=directory/'bag'
        local={p.name:p.stat().st_size for p in bag.iterdir()} if bag.exists() else {}
        (directory/'archive-status.json').write_text(json.dumps({'exit_codes':codes,
             'bag_saved_directly_to_host':True,'bag_files':local,
             'observer_stop':'intentional after driver terminal or setup failure'},indent=2)+'\n')
        if driver_error:raise driver_error
        if not (bag/'metadata.yaml').is_file() or not list(bag.glob('*.mcap')):
            raise RuntimeError('Missing finalized bag or metadata')
        if codes.get('driver')!=0 or codes.get('recorder')!=0 or codes.get('native_probe') not in (0,130,-2):
            raise RuntimeError(f'Calibration or recording failed: {codes}; preserved {directory}')
        subprocess.run(['python3','tools/analyze_bus_stop_calibration.py','--control',str(directory/'speed.json'),
                        '--native',str(directory/'native-comfort.jsonl'),'--output',str(directory/'analysis.json')],check=True)
        shutil.copyfile('tools/audit_bus_calibration_bag.py',directory/'audit-source.py')
        subprocess.run(['docker','run','--rm','--network','none','--entrypoint','bash',
                        '-v',str(directory.resolve())+':/recorded',metadata['runtime_image'],
                        '-lc',SETUP+'python3 /recorded/audit-source.py --bag /recorded/bag '
                        '--control /recorded/speed.json --output /recorded/emergency-audit.json'],check=True)
        audit=json.loads((directory/'emergency-audit.json').read_text())
        if not audit['ordinary_stop_comparison_valid']:
            raise RuntimeError(f'Emergency or incomplete hazard coverage; stop suite for review: {directory}')
        print(json.dumps({'completed':str(directory)}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--prefix',required=True)
    p.add_argument('--first',type=int,default=1)
    p.add_argument('--count',type=int,default=3)
    p.add_argument('--world-step',type=float,required=True)
    p.add_argument('--physics-step',type=float,required=True)
    args=p.parse_args()
    if args.first<1 or args.count<1:raise ValueError('Positive repeat/count required')
    run(args)
