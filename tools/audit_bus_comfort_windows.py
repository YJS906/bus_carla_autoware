#!/usr/bin/env python3
"""Score the fixed city bus comfort criteria at every native-frame alignment."""
import argparse
from collections import deque
import json
import math
from pathlib import Path


def audit(report, trace):
    samples = report['samples']
    frame_key = 'native_frame' if 'native_frame' in samples[0] else 'frame'
    first, last = (samples[i][frame_key] for i in (0, -1))
    step = report['fixed_delta_seconds']
    acceleration_steps, jerk_steps = [round(seconds / step) for seconds in (.05, .25)]
    for count, seconds in ((acceleration_steps, .05), (jerk_steps, .25)):
        if count < 1 or abs(count * step - seconds) > 1e-6:
            raise ValueError(f'Cannot measure {seconds}s windows with world tick {step}')

    history = deque(maxlen=2 * jerk_steps + 1)
    previous = None
    observed = 0
    measures = {name: {'windows': 0, 'flagged': 0, 'minimum': None, 'maximum': None,
                       'episodes': []} for name in ('acceleration_mps2', 'jerk_mps3')}

    def record(name, frame, value, lower, upper):
        stats = measures[name]
        stats['windows'] += 1
        for key, op in (('minimum', min), ('maximum', max)):
            stats[key] = value if stats[key] is None else op(stats[key], value)
        if lower <= value <= upper:
            return
        stats['flagged'] += 1
        episodes = stats['episodes']
        if not episodes or episodes[-1]['end_frame'] != frame - 1:
            episodes.append({'start_frame': frame, 'end_frame': frame,
                             'minimum': value, 'maximum': value})
        episode = episodes[-1]
        episode['end_frame'] = frame
        episode['minimum'] = min(episode['minimum'], value)
        episode['maximum'] = max(episode['maximum'], value)
        return episode

    for line in trace:
        row = json.loads(line)
        frame, stamp, speed = row['native_frame'], row['native_sim_time'], row['speed_mps']
        if not first <= frame <= last:
            continue
        if row['ego_id'] != report['ego_id'] or not all(map(math.isfinite, (speed, stamp))):
            raise ValueError(f'Invalid native observation at frame {frame}')
        if previous is not None:
            delta = frame - previous[0]
            if delta < 1 or abs(stamp - previous[1] - delta * step) > max(1e-6, delta * 1e-7):
                raise ValueError(f'Native clock or frame inconsistency at {frame}')
            if delta != 1:
                history.clear()
        previous = frame, stamp
        history.append(speed)
        observed += 1
        if len(history) > acceleration_steps:
            start_speed = history[-1 - acceleration_steps]
            if max(start_speed, speed) > .1:
                acceleration = (speed - start_speed) / .05
                episode = record('acceleration_mps2', frame, acceleration, -3., math.inf)
                if (episode is not None and acceleration == episode['minimum'] and
                        ('peak_window' not in episode or
                         acceleration < episode['peak_window']['acceleration_mps2'])):
                    episode['peak_window'] = {
                        'start_frame': frame - acceleration_steps, 'end_frame': frame,
                        'start_speed_kmh': start_speed * 3.6, 'end_speed_kmh': speed * 3.6,
                        'acceleration_mps2': acceleration,
                        'end_brake': row.get('brake') if row.get('control_same_observed_frame') else None,
                    }
        if len(history) == history.maxlen and max(history) > .1:
            jerk = (speed - 2 * history[jerk_steps] + history[0]) / .25**2
            record('jerk_mps3', frame, jerk, -3.1, 2.2)
    return {'first_frame': first, 'last_frame': last, 'native_tick_s': step,
            'observed_frames': observed, 'missing_frames': last - first + 1 - observed,
            **measures}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('report', 'native_trace', 'output'):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    with args.native_trace.open() as stream:
        result = audit(json.loads(args.report.read_text()), stream)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
