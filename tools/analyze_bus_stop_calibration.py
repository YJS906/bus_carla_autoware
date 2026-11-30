#!/usr/bin/env python3
"""Join native frames to an Autoware calibration interval; no comfort verdict."""
import argparse
import json
import statistics
from pathlib import Path


def summarize(control, native):
    samples = control['samples']
    if not samples:
        raise ValueError('Calibration has no driving samples')
    first, last = samples[0]['frame'], samples[-1]['frame']
    rows = [r for r in native if first <= r['native_frame'] <= last]
    changes = []
    for prev, row in zip(rows, rows[1:]):
        dt = row['native_sim_time'] - prev['native_sim_time']
        if row['native_frame'] != prev['native_frame'] + 1 or not 0 < dt <= .1:
            continue
        changes.append(dict(frame=row['native_frame'], previous_frame=prev['native_frame'],
                            before_mps=prev['speed_mps'], after_mps=row['speed_mps'],
                            acceleration_mps2=(row['speed_mps']-prev['speed_mps'])/dt,
                            jerk_mps3=(row['acceleration_mps2']-prev['acceleration_mps2'])/dt,
                            previous_brake=prev['brake'], brake=row['brake'],
                            throttle=row['throttle'], gear=row['gear'],
                            hand_brake=row['hand_brake'],
                            same_observed_frame=prev['control_same_observed_frame'] and row['control_same_observed_frame']))
    if not changes:
        raise ValueError('No adjacent native frames inside calibration')
    low = [r for r in changes if .05 < r['before_mps'] <= 1.5]
    worst = min(low, key=lambda r:r['acceleration_mps2']) if low else None
    window = [r for r in rows if worst and abs(r['native_frame']-worst['frame']) <= 8]
    nearest = min(samples, key=lambda r:abs(r['frame']-worst['frame'])) if worst else None
    # Keep raw peaks above; report every possible 50 ms sampling phase for
    # finer recordings, without selecting a favorable phase.
    adjacent_dt = [b['native_sim_time']-a['native_sim_time'] for a,b in zip(rows,rows[1:])
                   if b['native_frame']==a['native_frame']+1]
    nominal_dt = statistics.median(adjacent_dt)
    stride = round(.05/nominal_dt)
    comparisons = []
    if stride >= 1 and abs(stride*nominal_dt-.05) < 1e-6:
        for phase in range(stride):
            selected = [r for r in rows if r['native_frame'] % stride == phase]
            accelerations = [(b['speed_mps']-a['speed_mps'])/(b['native_sim_time']-a['native_sim_time'])
                             for a,b in zip(selected,selected[1:])
                             if b['native_frame']-a['native_frame']==stride
                             and abs(b['native_sim_time']-a['native_sim_time']-.05)<1e-6]
            comparisons.append(dict(frame_phase=phase, intervals=len(accelerations),
                                    minimum_acceleration_mps2=min(accelerations) if accelerations else None))
    return dict(calibration_result={k:control.get(k) for k in (
        'success','result','error','travel_distance_m','max_speed_mps','cruise_hold_s',
        'max_centreline_error_m','final_goal_error_m','stop_hold_s','collisions')},
        driving_frame_interval=[first,last], native_samples=len(rows),
        missing_native_frames=last-first+1-len({r['native_frame'] for r in rows}),
        minimum_acceleration_mps2=min(r['acceleration_mps2'] for r in changes),
        maximum_absolute_jerk_mps3=max(abs(r['jerk_mps3']) for r in changes),
        observed_frame_interval_s=nominal_dt, comparison_50ms_phases=comparisons,
        worst_low_speed_loss=worst, native_window=window,
        nearest_control_sample=nearest,
        limits=['Driving frame interval excludes initial placement and final cleanup.',
                'Low-speed selection is diagnostic, not a frozen acceptance threshold.',
                'Nearest control sample contains cached ROS command; native frame proximity does not prove command application timing.',
                'Wheel telemetry is sampled once per world tick, not every physics substep.',
                'Goal-stop success alone does not establish comfort or final traffic qualification.'])


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--control', type=Path, required=True)
    p.add_argument('--native', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    native = [json.loads(line) for line in a.native.read_text().splitlines() if line.strip()]
    result = summarize(json.loads(a.control.read_text()), native)
    a.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('calibration_result','minimum_acceleration_mps2','worst_low_speed_loss')}))
