"""Evidence required to keep observing a traffic wait past the service watchdog.

This changes neither a planner decision nor a vehicle command. The 120-second
no-progress observation remains recorded; only a fresh, identified traffic stop
can keep the trial alive. Concurrent geometry stops remain explicit unresolved
constraints; they never qualify by themselves. Diagnostic faults never qualify.
"""
import math
import time


def coherent_observation_clock(clock_ns, source_stamps_ns, pump, timeout=.1,
                               monotonic=time.monotonic):
    """Let already delivered DDS data's /clock callback catch up, with a bound.

    No timestamp is changed and no simulation tick is requested. A truly future
    source or a stopped clock still fails the ordinary freshness checks.
    """
    deadline = monotonic() + timeout
    while True:
        now_ns = clock_ns()
        if max(source_stamps_ns(), default=now_ns) <= now_ns:
            return now_ns
        remaining = deadline - monotonic()
        if remaining <= 0:
            return now_ns
        pump(remaining)


def source_age_ns(now_ns, stamp_sec, stamp_nanosec):
    """Subtract ROS timestamps as integers before converting the difference.

    Equal stamps must have age zero; floating subtraction at 700.950010444 s
    produced -1.4e-14 s and incorrectly rejected a fresh red-signal wait.
    A genuinely future-dated stamp, even one nanosecond ahead, stays negative.
    """
    return (now_ns - (stamp_sec * 1_000_000_000 + stamp_nanosec)) / 1_000_000_000


def evidence_age(receipt_age, source_age):
    """A new delivery does not make an old (or future-dated) input fresh."""
    if not math.isfinite(source_age) or source_age < 0:
        return math.inf
    return max(receipt_age, source_age)


def near_stop(factor):
    # PlanningFactor also carries steering/turn-indicator ranges. Their default
    # control-point velocity is zero, but TURN_LEFT/RIGHT are not stop commands.
    # Keep UNKNOWN, missing behavior and SLOW_DOWN conservative.
    if factor.get('behavior') in (1, 4, 5, 6, 7):
        return False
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


def _yaw(pose):
    q = pose['orientation']
    return math.atan2(2*(q['w']*q['z']+q['x']*q['y']),
                      1-2*(q['y']**2+q['z']**2))


def _line_gap(point, heading, signal, require_segment=True):
    """Directed distance to a native stop-line segment; None on another approach."""
    start, end = signal['start'], signal['end']
    dx, dy = end[0]-start[0], end[1]-start[1]
    det = heading[0]*dy-heading[1]*dx
    if abs(det) < 1e-8 or abs(point[2]-start[2]) > 2.:
        return None
    if not any(heading[0]*x+heading[1]*y > .5 for x, y in signal['directions']):
        return None
    gap = ((start[0]-point[0])*dy-(start[1]-point[1])*dx)/det
    u = ((start[0]-point[0])*heading[1]-(start[1]-point[1])*heading[0])/det
    return gap if not require_segment or 0 <= u <= 1 else None


def physical_stop_evidence(point, signals, front_offset, ego_pose, front_corners,
                           module, intersection_stop_margin=3., signal_stop_margin=1.):
    """Identify an overshot nominal target while the whole front is BEFORE the line.

    The intersection bound is its configured default_stopline_margin, not an
    extension of the negative planning-factor distance range. This only labels
    an observation; the nominal target overshoot remains explicitly recorded.
    """
    if ego_pose is None or not front_corners or point.get('distance', 0.) >= -.1:
        return None
    pose = point['pose']
    yaw, ego_yaw = _yaw(pose), _yaw(ego_pose)
    if math.cos(yaw-ego_yaw) < .98:
        return None
    p, ego = pose['position'], ego_pose['position']
    along = (p['x']-ego['x'])*math.cos(yaw)+(p['y']-ego['y'])*math.sin(yaw)
    if not math.isfinite(point['distance']) or abs(along-point['distance']) > .25:
        return None
    heading = math.cos(ego_yaw), -math.sin(ego_yaw)
    target_front = (p['x']+front_offset*math.cos(yaw),
                    -(p['y']+front_offset*math.sin(yaw)), p['z'])
    for signal in signals:
        if module == 'traffic_light' and signal['state'] not in ('Red', 'Yellow'):
            continue
        target_gap = _line_gap(target_front, heading, signal)
        if target_gap is None:
            continue
        if module == 'traffic_light':
            if abs(target_gap-signal_stop_margin) > .25:
                continue
        elif not 0 <= target_gap <= intersection_stop_margin:
            continue
        centre = tuple(sum(p[i] for p in front_corners)/len(front_corners) for i in range(3))
        if _line_gap(centre, heading, signal) is None:
            continue
        # A wide body may overhang the painted line's endpoint. Once the
        # approach is matched, check both corners against its physical plane.
        gaps = [_line_gap(corner, heading, signal, False) for corner in front_corners]
        if any(gap is None or gap < 0 or gap > target_gap+.25 for gap in gaps):
            continue
        return dict(group_id=signal['group_id'], state=signal['state'],
                    front_stop_line_gap_m=min(gaps),
                    nominal_target_overshoot_m=-along)
    return None


def handover_stop_reason(message, receipt_age, now_ns):
    """Display-only warning for a fresh optimizer stop at the handover pose."""
    if message is None or not 0 <= receipt_age <= .5:
        return ''
    stamp = message.header.stamp
    if not 0 <= source_age_ns(now_ns, stamp.sec, stamp.nanosec) <= .5:
        return ''
    for factor in message.factors:
        if factor.detail != 'outside_drivable_area':
            continue
        if any(-2. <= point.distance <= 2. for point in factor.control_points):
            return '경로 경계 여유 부족'
    return ''


def geometry_stop_context(factors):
    """Retain current geometry stops, distinguishing them from unknown/stale data."""
    ahead, current = [], []
    for name in ('path_optimizer', 'out_of_lane'):
        data = factors.get(name, {})
        for factor in data.get('message', {}).get('factors', []):
            points = factor.get('control_points', [])
            if (not 0 <= data.get('age', math.inf) <= .5 or not points or
                    any(not math.isfinite(p.get('distance', math.inf)) for p in points)):
                return False, ahead, current
            target = current if any(p['distance'] <= 2. for p in points) else ahead
            target.append(dict(module=name, detail=factor.get('detail'),
                               distances_m=[p['distance'] for p in points]))
    return True, ahead, current


def geometry_wait_context(factors):
    known, ahead, current = geometry_stop_context(factors)
    return known and not current, ahead


def traffic_wait_evidence(factors, object_ids, signals, front_offset,
                          ego_pose=None, front_corners=None, observe_concurrent_geometry=False,
                          signal_stop_margin=1.):
    """Fresh traffic evidence only. Does not alter Autoware stop/release decisions."""
    known_geometry, ahead_geometry, current_geometry = geometry_stop_context(factors)
    if not known_geometry or (current_geometry and not observe_concurrent_geometry):
        return None
    supported = {'traffic_light', 'intersection', 'obstacle_stop', 'dynamic_obstacle_stop',
                 'obstacle_cruise', 'obstacle_slow_down', 'path_optimizer', 'out_of_lane'}
    if any(name not in supported and any(near_stop(f) for f in data['message'].get('factors', []))
           for name, data in factors.items()):
        return None

    def with_geometry(reason):
        if current_geometry:
            # This is explicitly NOT a normal wait or a resolved geometry fault.
            # The independently proven traffic reason prevents departure anyway.
            # Once it clears, geometry alone cannot extend the progress watchdog.
            reason = dict(kind='concurrent_traffic_and_geometry_stop', traffic=reason,
                          current_geometry_stops=current_geometry,
                          geometry_resolved=False)
        if ahead_geometry:
            reason['ahead_geometry_stops'] = ahead_geometry
        return reason

    for name in ('traffic_light', 'intersection', 'obstacle_stop', 'dynamic_obstacle_stop'):
        data = factors.get(name)
        if not data or not 0 <= data['age'] <= .5:
            continue
        for factor in data['message'].get('factors', []):
            if factor.get('behavior') in (1, 4, 5, 6, 7):
                continue
            physical = None
            if name in ('traffic_light', 'intersection'):
                physical = next((e for p in factor.get('control_points', [])
                                 if (e := physical_stop_evidence(
                                     p, signals, front_offset, ego_pose, front_corners, name,
                                     signal_stop_margin=signal_stop_margin))), None)
            if not near_stop(factor) and physical is None:
                continue
            if name == 'traffic_light':
                if physical:
                    return with_geometry(dict(kind='native_signal', **physical))
                for point in factor['control_points']:
                    reason = native_signal_stop(
                        point['pose'], signals, front_offset, stop_margin=signal_stop_margin,
                        restart_suppression=abs(point.get('distance', math.inf)) < .1)
                    if reason:
                        if ego_pose is not None and front_corners:
                            heading = math.cos(_yaw(ego_pose)), -math.sin(_yaw(ego_pose))
                            line = next(s for s in signals if s['group_id'] == reason['group_id'])
                            centre = tuple(sum(p[i] for p in front_corners)/len(front_corners)
                                           for i in range(3))
                            if _line_gap(centre, heading, line) is None:
                                continue
                            gaps = [_line_gap(corner, heading, line, False)
                                    for corner in front_corners]
                            if any(gap is None or gap < 0 for gap in gaps):
                                continue
                            reason['front_stop_line_gap_m'] = min(gaps)
                        return with_geometry(reason)
                continue
            hazards = []
            for risk in factor.get('safety_factors', {}).get('factors', []):
                uid = tuple(risk.get('object_id', {}).get('uuid', []))
                if not risk.get('is_safe', True) and uid in object_ids and risk.get('points'):
                    start, end = risk.get('ttc_begin', 0.), risk.get('ttc_end', 0.)
                    if math.isfinite(start) and math.isfinite(end) and 0 <= start <= end:
                        hazards.append(dict(uuid=list(uid), ttc_begin=start, ttc_end=end))
            if hazards:
                return with_geometry(dict(kind='tracked_collision_risk', module=name,
                                          hazards=hazards, physical_stop=physical))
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
            kind = ('observing_traffic_wait_with_geometry_stop'
                    if reason['kind'] == 'concurrent_traffic_and_geometry_stop'
                    else 'identified_traffic_wait')
            return dict(kind=kind, duration_wall_s=duration, evidence=reason)
        if allow_release_grace and self.last_normal_wall is not None and motion_confirmed:
            return dict(kind='traffic_release_motion', duration_wall_s=duration)
        # Give the already stopped bus one short normal command-pipeline interval
        # after a traffic constraint clears. Do not reset its progress clock.
        if (allow_release_grace and self.last_normal_wall is not None and
                now-self.last_normal_wall <= 3.):
            return dict(kind='traffic_release_pending', duration_wall_s=duration,
                        clear_wall_s=now-self.last_normal_wall)
        raise RuntimeError('No progress for 120 seconds without a verified current traffic stop')
