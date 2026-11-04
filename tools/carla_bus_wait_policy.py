"""Evidence required to keep observing a traffic wait past the service watchdog.

This changes neither a planner decision nor a vehicle command. The 120-second
no-progress observation remains recorded; only a fresh, identified traffic stop
can keep the trial alive. Geometry/diagnostic faults never qualify.
"""
import math


def near_stop(factor):
    return any(math.isfinite(point.get('distance', math.inf)) and
               -.1 <= point['distance'] <= 2.
               for point in factor.get('control_points', []))


def native_signal_stop(pose, signals, front_offset, stop_margin=1., restart_suppression=False):
    q = pose['orientation']
    yaw = math.atan2(2*(q['w']*q['z']+q['x']*q['y']),
                     1-2*(q['y']**2+q['z']**2))
    point = pose['position']
    # ROS map y is the opposite of CARLA y. Match the physical stop line,
    # not the bus rear-axle stop pose and not an unrelated nearby red lamp.
    x = point['x'] + (front_offset+stop_margin)*math.cos(yaw)
    y = -(point['y'] + (front_offset+stop_margin)*math.sin(yaw))
    heading = math.cos(yaw), -math.sin(yaw)
    for signal in signals:
        if signal['state'] not in ('Red', 'Yellow'):
            continue
        if not any(heading[0]*dx+heading[1]*dy > .5 for dx, dy in signal['directions']):
            continue
        start, end = signal['start'], signal['end']
        dx, dy = end[0]-start[0], end[1]-start[1]
        length2 = dx*dx+dy*dy
        if length2 < 1e-8 or abs(point['z']-start[2]) > 2.:
            continue
        t = ((x-start[0])*dx+(y-start[1])*dy)/length2
        if 0 <= t <= 1 and math.hypot(x-start[0]-t*dx, y-start[1]-t*dy) <= .25:
            return dict(kind='native_signal', group_id=signal['group_id'], state=signal['state'])
        # The native traffic-light module holds the CURRENT pose when stopped
        # 0.5--1.0 m behind its nominal target. In that case the factor no longer
        # reports the nominal stop pose. Match only this existing directed window
        # and only when the caller has a fresh zero-distance traffic-light factor.
        # This is watchdog evidence; it never changes a planner or control command.
        determinant = heading[0]*dy-heading[1]*dx
        if restart_suppression and abs(determinant) > 1e-8:
            gap = ((start[0]-x)*dy-(start[1]-y)*dx)/determinant
            u = ((start[0]-x)*heading[1]-(start[1]-y)*heading[0])/determinant
            if .5 < gap < 1. and 0 <= u <= 1:
                return dict(kind='native_signal', group_id=signal['group_id'],
                            state=signal['state'], restart_suppression_gap_m=gap)
    return None


def traffic_wait_evidence(factors, object_ids, signals, front_offset):
    """Factors are {module: {age: seconds, message: PlanningFactorArray dict}}."""
    for name in ('path_optimizer', 'out_of_lane'):
        if factors.get(name, {}).get('message', {}).get('factors'):
            return None  # A traffic wait must not conceal a geometry stop.
    supported = {'traffic_light', 'intersection', 'obstacle_stop', 'dynamic_obstacle_stop',
                 'obstacle_cruise', 'obstacle_slow_down'}
    if any(name not in supported and any(near_stop(f) for f in data['message'].get('factors', []))
           for name, data in factors.items()):
        return None
    for name in ('traffic_light', 'intersection', 'obstacle_stop', 'dynamic_obstacle_stop'):
        data = factors.get(name)
        if not data or not 0 <= data['age'] <= .5:
            continue
        for factor in data['message'].get('factors', []):
            if not near_stop(factor):
                continue
            if name == 'traffic_light':
                for point in factor['control_points']:
                    reason = native_signal_stop(
                        point['pose'], signals, front_offset,
                        restart_suppression=abs(point.get('distance', math.inf)) < .1)
                    if reason:
                        return reason
                continue
            hazards = []
            for risk in factor.get('safety_factors', {}).get('factors', []):
                uid = tuple(risk.get('object_id', {}).get('uuid', []))
                if not risk.get('is_safe', True) and uid in object_ids and risk.get('points'):
                    start, end = risk.get('ttc_begin', 0.), risk.get('ttc_end', 0.)
                    if math.isfinite(start) and math.isfinite(end) and 0 <= start <= end:
                        hazards.append(dict(uuid=list(uid), ttc_begin=start, ttc_end=end))
            if hazards:
                return dict(kind='tracked_collision_risk', module=name, hazards=hazards)
    return None


class ProgressWatchdog:
    def __init__(self):
        self.progress_wall = None
        self.last_normal_wall = None

    def observe(self, now, progress_wall, reason, allow_release_grace=True, motion_confirmed=False):
        if progress_wall != self.progress_wall:
            self.progress_wall = progress_wall
            self.last_normal_wall = None
        if reason is not None:
            self.last_normal_wall = now
        duration = now-progress_wall
        if duration <= 120:
            return None
        if reason is not None:
            return dict(kind='identified_traffic_wait', duration_wall_s=duration, evidence=reason)
        if allow_release_grace and self.last_normal_wall is not None and motion_confirmed:
            return dict(kind='traffic_release_motion', duration_wall_s=duration)
        # Give the already stopped bus one short normal command-pipeline interval
        # after a traffic constraint clears. Do not reset its progress clock.
        if (allow_release_grace and self.last_normal_wall is not None and
                now-self.last_normal_wall <= 3.):
            return dict(kind='traffic_release_pending', duration_wall_s=duration,
                        clear_wall_s=now-self.last_normal_wall)
        raise RuntimeError('No progress for 120 seconds without a verified current traffic stop')
