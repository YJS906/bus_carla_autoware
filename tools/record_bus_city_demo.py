#!/usr/bin/env python3
"""Run the fixed Town05 service demonstration and preserve synchronized evidence."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

from run_bus_stop_calibration_suite import CONTAINER, TOPICS, recorder_command, wait_for_recorder

ROOT = Path(__file__).resolve().parents[1]
PLANNING = '/planning/scenario_planning/lane_driving'
INTERSECTION = PLANNING + '/behavior_planning/behavior_velocity_planner/debug/intersection'
CITY_TOPICS = TOPICS + [
    PLANNING + '/behavior_planning/behavior_path_planner/debug/total_time/processing_time_ms',
    PLANNING + '/motion_planning/path_optimizer/debug/processing_time_ms',
    '/control/trajectory_follower/longitudinal/diagnostic',
    '/vehicle/status/steering_status', '/control/trajectory_follower/control_cmd',
    PLANNING + '/motion_planning/path_smoother/path',
    PLANNING + '/motion_planning/path_optimizer/trajectory',
    '/planning/planning_validator/validation_status',
    '/perception/object_recognition/objects', '/perception/traffic_light_recognition/traffic_signals',
    '/planning/planning_factors/obstacle_stop', '/planning/planning_factors/obstacle_cruise',
    '/planning/planning_factors/obstacle_slow_down',
    '/planning/planning_factors/road_user_stop', '/planning/planning_factors/run_out',
    '/planning/planning_factors/out_of_lane', '/planning/planning_factors/path_optimizer',
    '/planning/planning_factors/intersection',
    '/planning/planning_factors/dynamic_obstacle_stop',
    '/planning/planning_factors/lane_change_right', '/planning/planning_factors/lane_change_left',
    PLANNING + '/behavior_planning/path',
    '/planning/planning_factors/crosswalk',
    '/planning/planning_factors/traffic_light',
    INTERSECTION + '/ego_ttc', INTERSECTION + '/object_ttc', '/rosout',
]


def run(directory, city_through_traffic, smooth_npc_red_approaches=False, ring_speed_kmh=None, video=False, departure_queue_seconds=None, ring_collision_scene=False, presentation=False, finish_at_s06=False, button_start=False):
    directory.mkdir(parents=True, exist_ok=False)
    image = subprocess.check_output(
        ['docker', 'inspect', CONTAINER, '--format', '{{.Config.Image}}'], text=True).strip()
    token = f'city_service_evidence_{time.time_ns()}'
    recorder = recorder_command(image, directory, token, CITY_TOPICS)
    native = [sys.executable, str(ROOT/'tools/carla_bus_native_comfort_probe.py'),
              '--telemetry', '--output', str(directory/'native.jsonl')]
    drive = [str(ROOT/'scripts/carla/run_bus_city_demo'), str(directory/'service')]
    if button_start:
        drive.extend(['--button-start', '--close-panel-on-finish'])
    else:
        drive.append('--headless')
    if presentation or finish_at_s06:
        drive.append('--presentation')
    if finish_at_s06:
        drive.append('--finish-at-s06')
    if ring_collision_scene:
        drive.append('--ring-collision-scene')
    if departure_queue_seconds is not None:
        drive.extend(['--departure-lead', '--departure-queue-seconds', str(departure_queue_seconds)])
    if city_through_traffic:
        drive.append('--city-through-traffic')
    if smooth_npc_red_approaches:
        drive.append('--smooth-npc-red-approaches')
    if ring_speed_kmh is not None:
        drive.extend(['--ring-speed-kmh', str(ring_speed_kmh)])
    camera = [sys.executable, str(ROOT/'tools/record_bus_chase_camera.py'), str(directory)]
    (directory/'commands.json').write_text(json.dumps(
        {'recorder': recorder, 'native': native, 'service': drive, 'camera': camera if video else None}, indent=2) + '\n')
    with (directory/'recorder.log').open('w') as bag_log, (directory/'native.log').open('w') as native_log:
        bag = subprocess.Popen(recorder, stdout=bag_log, stderr=subprocess.STDOUT)
        probe = None
        try:
            wait_for_recorder(bag, directory/'recorder.log', required=['/clock', '/localization/kinematic_state'])
            probe = subprocess.Popen(native, stdout=native_log, stderr=subprocess.STDOUT)
            for _ in range(100):
                if probe.poll() is not None:
                    raise RuntimeError('Native observer exited before departure; see native.log')
                if (directory/'native.jsonl').exists() and (directory/'native.jsonl').stat().st_size:
                    break
                time.sleep(.1)
            else:
                raise RuntimeError('No native frames received before departure')
            with ExitStack() as resources:
                service_log = resources.enter_context((directory/'service.log').open('w'))
                if video:
                    camera_log = resources.enter_context((directory/'film.log').open('w'))
                    film = subprocess.Popen(camera, stdout=camera_log, stderr=subprocess.STDOUT)
                    def finish_film():
                        if film.poll() is None:
                            film.send_signal(signal.SIGINT)
                        if film.wait(timeout=30):
                            raise RuntimeError('Camera recording failed; see film.log')
                    resources.callback(finish_film)
                    index = directory/'drive.mp4.frames.csv'
                    for _ in range(150):
                        if film.poll() is not None:
                            raise RuntimeError('Camera exited before departure')
                        if index.exists() and index.stat().st_size:
                            break
                        time.sleep(.1)
                    else:
                        raise RuntimeError('No video frames before departure')
                driver = subprocess.run(drive, stdout=service_log, stderr=subprocess.STDOUT)
        finally:
            if probe is not None and probe.poll() is None:
                probe.send_signal(signal.SIGINT)
            if bag.poll() is None:
                subprocess.run(['docker','kill','--signal','SIGINT',token], check=False)
            bag_code = bag.wait(timeout=60)
            probe_code = probe.wait(timeout=30) if probe is not None else None
    report = directory/'service/service.json'
    if bag_code or probe_code not in (0, 130, -signal.SIGINT) or not (directory/'bag/metadata.yaml').is_file():
        raise RuntimeError(f'Evidence collection failed (bag {bag_code}, native {probe_code}); see {directory}')
    if report.is_file():
        subprocess.run([sys.executable, str(ROOT/'tools/analyze_carla_bus_realistic.py'), str(report),
                        '--output', str(directory/'offline.json')], check=True)
        if not json.loads(report.read_bytes()).get('samples'):
            print('No driving frames were recorded. See service.log for the departure failure.', file=sys.stderr)
            return driver.returncode or 1
        subprocess.run([sys.executable, str(ROOT/'tools/audit_bus_comfort_windows.py'), str(report),
                        str(directory/'native.jsonl'), str(directory/'comfort.json')], check=True)
        subprocess.run([sys.executable, str(ROOT/'tools/audit_bus_crosswalk_yield.py'), str(report),
                        str(ROOT/'scenarios/bus/town05_bus_crosswalks.json'), str(directory/'native.jsonl'),
                        str(directory/'crosswalk.json')], check=True)
        if (presentation or finish_at_s06) and video:
            subprocess.run([sys.executable, str(ROOT/'tools/audit_bus_service_video.py'),
                            str(directory)], check=True)
    return driver.returncode if report.is_file() else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--departure-queue-seconds', type=float,
                        help='Stage a same-lane lead before departure and release its TM speed after this delay')
    parser.add_argument('--ring-collision-scene', action='store_true')
    parser.add_argument('--presentation', action='store_true', help='Record the original course through R06')
    parser.add_argument('--finish-at-s06', action='store_true', help='Record through passenger service at S06')
    parser.add_argument('--button-start', action='store_true', help='Wait for one departure click on the passenger panel')
    parser.add_argument('--video', action='store_true', help='Record chase camera and frame index')
    parser.add_argument('--city-through-traffic', action='store_true')
    parser.add_argument('--smooth-npc-red-approaches', action='store_true')
    parser.add_argument('--ring-speed-kmh', type=float,
                        help='Ring cruise target in km/h, up to the demonstration ceiling of 30')
    args = parser.parse_args()
    if args.ring_speed_kmh is not None and not 0 < args.ring_speed_kmh <= 30:
        parser.error('Ring speed must be positive and no greater than 30 km/h')
    sys.exit(run(args.directory.resolve(), args.city_through_traffic,
                 args.smooth_npc_red_approaches, args.ring_speed_kmh, args.video, args.departure_queue_seconds,
                 args.ring_collision_scene,args.presentation,args.finish_at_s06,args.button_start))
