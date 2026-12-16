"""Owned, signal-obeying traffic for the bus course; the bridge owns all ticks."""
import math
import random
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import time

import carla
import yaml

from carla_closed_loop_validation import polygon, polygon_distance, speed, xyz, perceived_object_count
from carla_bus_following import (
    FollowingSpeedRecovery, following_speed_limit, planning_footprint_local_corners,
    predictive_following_speed_limit, turn_follower_ceiling)
from carla_bus_signal_timing import GreenRequest, SignalTimingProfile, route_signal_visits
from carla_bus_traffic_zones import RING_ROADS, RedSignalApproaches, lane_key, through_exit, zone_lane_sets


# (road, same-direction lane/s, opposite-direction lane/s). Native legal lanes.
PLACEMENTS = (
    (44, -2, 6., 1, 55.), (5, -2, 40., 1, 15.),
    (1, 2, 15., -1, 40.), (16, 2, 12., -1, 36.),
    (29, -2, 15., 1, 40.), (0, -2, 15., 1, 40.),
    (40, -2, 10., 1, 30.), (37, -3, 350., 2, 450.),
)

class CourseTraffic:
    def __init__(self, node):
        self.node = node
        self.actors = []
        self.actor_zones = {}
        self.route_slots = {}
        self.predeparture_queue = set()
        self.approach_offsets = {}
        self.awaiting_first_tm_command = set()
        self.through_vehicles = set()
        self.zone_lanes = (zone_lane_sets(node.wmap)
                           if getattr(node.args,'ring_traffic_count',None) is not None else {})
        self.caps = {}
        self.sensors = []
        self.last_sample = -math.inf
        self.report = dict(spawned=[], skipped=[], samples=[], encounters={}, collisions=[],
                           following_cap_samples=0, unexpected_actor_loss=[], nonfinite_controls=[], cleanup_removed_ids=[],
                           route_refreshes=[])
        node.result['course_traffic'] = self.report
        self.dense_candidates = None
        self.route_points = [p for segment in getattr(node, 'course', {}).get('segments', [])
                             for p in segment['points'][::10]]
        # Keep the departure lead on the original S01--S03 approach. Near a
        # fork, two legal connectors can share the same first metres.
        self.departure_route_points = []
        if getattr(node.args, 'finish_at_s06', False) or getattr(node.args, 'presentation_traffic', False):
            for segment in getattr(node, 'course', {}).get('segments', []):
                self.departure_route_points.extend(segment['points'])
                if segment.get('to') == 'S03':
                    break
        self.next_route_refresh = {}
        self.following_holds = {}
        self.turn_approaches = []
        if getattr(node.args, 's06_autoware', False):
            for start, end in node.junction_approach_policy.junctions:
                if not any(reason == 'tight_turn' and b == end
                           for _, b, _, reason in node.turn_zones):
                    continue
                entry = min(node.reference, key=lambda p: abs(p['route_distance_m'] - start))
                yaw = math.radians(entry['carla']['yaw_deg'])
                self.turn_approaches.append((start - 15., end, entry['carla'],
                                             math.cos(yaw), math.sin(yaw), entry['lane_width_m']/2))
        self.report['turn_follower_samples'] = 0
        self.explicit_brake_actors = set()
        self.following_hold_started = {}
        self.resume_checks = {}
        self.resume_attempts = {}
        self.report['following_hold_events'] = []
        # Match the bus planner's object buffer. A narrower NPC reserve lets
        # adjacent followers enter that buffer and lock both vehicles at rest.
        self.following_lateral_clearance = .75
        self.report['following_lateral_clearance_m'] = self.following_lateral_clearance
        vehicle_info_path = Path('/opt/carla-config/vehicle_profiles/fusorosa/vehicle_info.param.yaml')
        vehicle_info_text = vehicle_info_path.read_text()
        vehicle_info = yaml.safe_load(vehicle_info_text)['/**']['ros__parameters']
        self.planning_footprint_corners = planning_footprint_local_corners(
            vehicle_info, node.base_offset)
        self.report['following_bus_envelope'] = dict(
            policy='native_3d_box_union_deployed_planning_footprint',
            vehicle_info_sha256=hashlib.sha256(vehicle_info_text.encode()).hexdigest(),
            planner_local_corners=self.planning_footprint_corners)
        self.speed_recovery = FollowingSpeedRecovery(1.0)
        self.report['following_recovery_acceleration_mps2'] = 1.0
        self.report['standstill_recovery_threshold_kmh'] = 0.2
        self.report['standstill_recovery_launch_allowance_s'] = 0.25
        self.report['standstill_recovery_excludes_owned_brake_holds'] = True
        self.report['following_recovery_limited_samples'] = 0
        self.tm_port = 8000
        self.tm_process = None
        self.tm_log = None
        self.zero_target_brake_fix = False
        self.signal_timing = None
        self.held_green = None
        self.green_requests = {}
        self.green_feedback = ''
        self.red_approaches = None
        if getattr(node.args, 'smooth_npc_red_approaches', False):
            self.red_approaches = RedSignalApproaches(node.world.get_actors().filter('traffic.traffic_light'))
            self.report['npc_red_approach'] = dict(
                indexed_lanes=len(self.red_approaches.stops),
                deceleration_mps2=self.red_approaches.deceleration_mps2,
                stopping_gap_m=self.red_approaches.stopping_gap_m,
                response_time_s=self.red_approaches.response_time_s)
        helper = Path('/opt/carla-bus/bin/carla_bus_traffic_manager')
        if helper.is_file():
            self.start_owned_traffic_manager(helper)
        else:
            self.tm = node.carla.get_trafficmanager(self.tm_port)
        # Set before registering any actors. CARLA also resets signal phases here;
        # this must never run during an active trial.
        self.seed = getattr(node.args, 'traffic_seed', 20261103)
        initial_seed = self.report.get('traffic_manager', {}).get('seed')
        if initial_seed != self.seed:
            self.tm.set_random_device_seed(self.seed)
        self.report['scenario_seed'] = self.seed
        self.report['seed_initial_light_reset'] = initial_seed != self.seed

    def start_owned_traffic_manager(self, helper):
        """Use an isolated, patched TM; never take over another TM process."""
        self.tm_port = 8050
        with socket.socket() as probe:
            if probe.connect_ex(('127.0.0.1', self.tm_port)) == 0:
                raise RuntimeError('The dedicated bus traffic-manager port is already in use')
        output = Path(getattr(self.node.args, 'output', f'/tmp/bus-traffic-{os.getpid()}.json'))
        log_path = output.with_suffix('.traffic-manager.log')
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.tm_log = log_path.open('w')
        try:
            self.tm_process = subprocess.Popen([str(helper), str(self.tm_port)],
                stdout=self.tm_log, stderr=subprocess.STDOUT,
                env=dict(os.environ, CARLA_BUS_PRESERVE_BLOCKED_ACTORS='1'))
            deadline = time.monotonic() + 15.
            ready = None
            while time.monotonic() < deadline:
                if self.tm_process.poll() is not None:
                    raise RuntimeError('Dedicated traffic manager exited during startup')
                for line in log_path.read_text().splitlines():
                    try:
                        value = json.loads(line)
                    except ValueError:
                        continue
                    if value.get('event') == 'traffic_manager_ready':
                        ready = value
                if ready:
                    break
                time.sleep(.1)
            if not ready or not ready.get('zero_target_brake_fix'):
                raise RuntimeError('Patched traffic manager readiness was not confirmed')
            if not ready.get('preserve_blocked_actors'):
                raise RuntimeError('Traffic manager must retain blocked trial actors')
            self.tm = self.node.carla.get_trafficmanager(self.tm_port)
            self.zero_target_brake_fix = True
            self.report['traffic_manager'] = dict(
                port=self.tm_port, pid=self.tm_process.pid, executable=str(helper),
                sha256=hashlib.sha256(helper.read_bytes()).hexdigest(),
                zero_target_brake_fix=True, preserve_blocked_actors=True, log=str(log_path),
                seed=ready.get('seed'), initial_light_reset=ready.get('initial_light_reset', False))
        except BaseException:
            if self.tm_process and self.tm_process.poll() is None:
                self.tm_process.terminate()
                self.tm_process.wait(timeout=10)
            self.tm_log.close()
            raise

    def apply_persistent_tm_cap(self, actor, cap, now):
        """Retain TM's route/PID registration while a zero target applies brakes."""
        held = actor.id in self.following_holds
        if cap <= 0.0 and not held:
            self.following_holds[actor.id] = None
            self.following_hold_started[actor.id] = now
            self.report['following_hold_events'].append(dict(
                actor_id=actor.id, sim_time=now, event='brake_hold', registration_retained=True))
            held = True
        if held:
            if cap >= 2.0:
                ready = self.following_holds[actor.id]
                if ready is None:
                    self.following_holds[actor.id] = now
                elif now - ready >= .5 and speed(actor) < .1:
                    del self.following_holds[actor.id]
                    del self.following_hold_started[actor.id]
                    held = False
                    self.report['following_hold_events'].append(dict(
                        actor_id=actor.id, sim_time=now, event='tm_resume', cap_kmh=cap,
                        registration_retained=True))
            else:
                self.following_holds[actor.id] = None
        applied_cap = 0.0 if held else max(.01, cap)
        if self.caps[actor.id] != applied_cap:
            self.tm.set_desired_speed(actor, applied_cap)
            self.caps[actor.id] = applied_cap
        return applied_cap

    def recover_speed_ceiling(self, actor, cap, now, actual_speed_kmh):
        # An owned following hold requires a continuously clear >=2 km/h
        # ceiling before releasing its brakes. Its stationary speed is caused
        # by those brakes, not by an independent TM traffic-light stop.
        # Preserve the existing ceiling ramp until that handshake completes;
        # otherwise re-anchoring at zero would prevent release indefinitely.
        measured = None if (actor.id in self.following_holds or
                            actor.id in self.resume_checks) else actual_speed_kmh
        return self.speed_recovery.update(actor.id, cap, now, measured)

    def apply_following_cap(self, actor, cap, now):
        """Brake an owned follower while retaining all signal/collision rules.

        The patched server keeps the actor registered and preserves its route.
        Older runtimes use explicit braking and verify the route on re-registration.
        The actor and its collision sensor remain present throughout.
        """
        if not math.isfinite(cap):
            raise RuntimeError(f'Non-finite following speed limit for traffic actor {actor.id}')
        if (getattr(self, 'zero_target_brake_fix', False) and
                actor.id not in getattr(self, 'explicit_brake_actors', ())):
            return self.apply_persistent_tm_cap(actor, cap, now)
        pending = self.resume_checks.get(actor.id)
        if pending is not None:
            # Registration inside a junction can seed TM with a nearby crossing
            # lane. Bound any movement while checking the imported route.
            moved = math.dist(xyz(actor.get_location()), pending['start_xyz'])
            if moved > .05:
                actor.set_autopilot(False, self.tm_port)
                control = actor.get_control()
                control.throttle, control.brake = 0.0, 1.0
                self.node.carla.apply_batch_sync(
                    [carla.command.ApplyVehicleControl(actor.id, control)], False)
                raise RuntimeError(f'Traffic actor {actor.id} moved before route verification: {moved:.3f} m')
            if cap >= 2.0 and now - pending['started'] >= .15:
                actions = self.tm.get_all_actions(actor)
                if self.resume_path_matches(actor, actions, pending['route']):
                    self.tm.set_desired_speed(actor, cap)
                    self.caps[actor.id] = cap
                    del self.resume_checks[actor.id]
                    self.resume_attempts.pop(actor.id, None)
                    self.next_route_refresh[actor.id] = now + 30.
                    self.report['following_hold_events'].append(dict(
                        actor_id=actor.id, sim_time=now, event='tm_resume', cap_kmh=cap,
                        route_verified=True, verification_movement_m=moved))
                    return cap
                if now - pending['started'] < .6:
                    return pending['cap_kmh']
                self.resume_attempts[actor.id] = self.resume_attempts.get(actor.id, 0) + 1
                self.report['following_hold_events'].append(dict(
                    actor_id=actor.id, sim_time=now, event='tm_resume_rejected',
                    actions=[dict(action=str(action), road=wp.road_id, lane=wp.lane_id,
                                  xyz=xyz(wp.transform.location), yaw=wp.transform.rotation.yaw)
                             for action, wp in actions]))
            elif cap >= 2.0:
                return pending['cap_kmh']
            actor.set_autopilot(False, self.tm_port)
            del self.resume_checks[actor.id]
            self.following_holds[actor.id] = None
            self.following_hold_started[actor.id] = now
            cap = 0.0
        held = actor.id in self.following_holds
        if cap <= 0.0 and not held:
            actor.set_autopilot(False, self.tm_port)
            self.following_holds[actor.id] = None
            self.following_hold_started[actor.id] = now
            self.report['following_hold_events'].append(dict(
                actor_id=actor.id, sim_time=now, event='brake_hold'))
            held = True
        if held:
            if cap >= 2.0:
                ready = self.following_holds[actor.id]
                if ready is None:
                    self.following_holds[actor.id] = now
                elif now - ready >= .5 and speed(actor) < .1:
                    # TM 0.9.16 normalizes its PID error by target speed. Zero
                    # corrupts its PID history with NaN/Inf even at standstill.
                    # A positive 0.01 km/h verification target avoids that input;
                    # actual zero-speed holds still use explicit brakes above.
                    verification_cap = .01
                    self.tm.set_desired_speed(actor, verification_cap)
                    self.caps[actor.id] = verification_cap
                    self.tm.ignore_lights_percentage(actor, 0)
                    self.tm.ignore_signs_percentage(actor, 0)
                    self.tm.ignore_vehicles_percentage(actor, 0)
                    self.tm.ignore_walkers_percentage(actor, 0)
                    self.tm.collision_detection(actor, self.node.ego, True)
                    self.tm.distance_to_leading_vehicle(actor, 4.)
                    self.tm.auto_lane_change(actor, False)
                    actor.set_autopilot(True, self.tm_port)
                    offsets = (4., 3., 5., 2.)
                    attempt = self.resume_attempts.get(actor.id, 0)
                    if attempt >= len(offsets):
                        actor.set_autopilot(False, self.tm_port)
                        raise RuntimeError(f'Cannot restore native route for traffic actor {actor.id}')
                    route = self.refresh_route(actor, resume_anchor_distance=offsets[attempt])
                    self.resume_checks[actor.id] = dict(
                        started=now, route=route, start_xyz=xyz(actor.get_location()),
                        cap_kmh=verification_cap)
                    del self.following_holds[actor.id]
                    del self.following_hold_started[actor.id]
                    self.report['following_hold_events'].append(dict(
                        actor_id=actor.id, sim_time=now, event='tm_resume_check',
                        cap_kmh=verification_cap))
                    return verification_cap
            else:
                self.following_holds[actor.id] = None
            control = actor.get_control()
            control.throttle = 0.0
            control.brake = 1.0
            # Vehicle.apply_control caches the last command on this client. TM
            # can change the server control without updating that cache, causing
            # a repeated identical hold command to be silently skipped after a
            # TM handoff. The batch RPC always sends the brake command. False
            # explicitly leaves world ticking to the bridge.
            responses = self.node.carla.apply_batch_sync(
                [carla.command.ApplyVehicleControl(actor.id, control)], False)
            if len(responses) != 1 or responses[0].error:
                raise RuntimeError(f'Could not brake held traffic actor {actor.id}')
            return 0.0
        applied_cap = max(.01, cap)
        if self.caps[actor.id] != applied_cap:
            self.tm.set_desired_speed(actor, applied_cap)
            self.caps[actor.id] = applied_cap
        return applied_cap

    def route_distance(self, location):
        return min(math.dist((location.x, location.y, location.z),
                             (p['carla']['x'], p['carla']['y'], p['carla']['z']))
                   for p in self.route_points)

    @staticmethod
    def resume_path_matches(actor, actions, route):
        if not actions:
            return False
        def aligned(wp, reference):
            return (wp.road_id == reference.road_id and wp.lane_id == reference.lane_id and
                    math.cos(math.radians(wp.transform.rotation.yaw -
                                          reference.transform.rotation.yaw)) > .8)
        first = actions[0][1]
        if aligned(first, route['origin']):
            return True
        # TM retains one nearest cached point before connecting the imported
        # anchor. Accept it only at the current position, followed by the exact
        # intended native lane/direction, not an unrelated nearby connector.
        return (route['reseed'] and len(actions) >= 2 and
                first.transform.location.distance(actor.get_location()) < 1.0 and
                aligned(actions[1][1], route['anchor']) and
                actions[1][1].transform.location.distance(route['anchor'].transform.location) < 2.0)

    def departure_successor(self, origin, choices):
        """Resolve overlapping connector entrances using the ordered native route."""
        loc = origin.transform.location
        here = [p for p in self.departure_route_points
                if (p['road_id'], p['lane_id']) == (origin.road_id, origin.lane_id)
                and math.hypot(loc.x-p['carla']['x'], loc.y-p['carla']['y']) <= 2.0]
        if not here:
            return None
        arc = min(here, key=lambda p: math.hypot(loc.x-p['carla']['x'], loc.y-p['carla']['y']))['route_distance_m']
        for p in self.departure_route_points:
            if not arc < p['route_distance_m'] <= arc + 22.0:
                continue
            for wp in choices:
                if (p['road_id'], p['lane_id']) == (wp.road_id, wp.lane_id):
                    return wp
        return None

    def refresh_route(self, actor, resume_anchor_distance=None, initial_waypoint=None):
        """Use native lane successors, preferring branches close to the bus course."""
        wp = initial_waypoint or self.node.wmap.get_waypoint(actor.get_location())
        junction_ahead = (initial_waypoint is None and resume_anchor_distance is None and
                          not wp.is_junction and any(
                              candidate.is_junction for distance in range(2, 21, 2)
                              for candidate in wp.next(float(distance))))
        if (wp.is_junction or junction_ahead) and resume_anchor_distance is None:
            # An overlapping junction connector can be nearer than the lane
            # actually being followed. Keep TM's existing connected route until
            # the actor has left the junction; do not replace it from that
            # ambiguous spatial projection. This never changes traffic priority
            # or removes a stopped vehicle.
            # TM also caches the selected turn before the native waypoint is
            # inside the junction. Replacing a right-turn route with a straight
            # route 2 m before entry produced an incompatible retained buffer
            # in connected2. Retain the existing 300 m route through this 20 m
            # approach window. Initial placement still supplies a route, and
            # explicit legacy re-registration uses its separate verification.
            self.report.setdefault('route_refresh_deferred', []).append(dict(
                actor_id=actor.id, sim_time=self.node.get_clock().now().nanoseconds/1e9,
                reason='inside_junction' if wp.is_junction else 'junction_approach',
                road=wp.road_id, lane=wp.lane_id,
                xyz=xyz(actor.get_location())))
            return None
        origin = wp
        zone=getattr(self,'actor_zones',{}).get(actor.id)
        allowed=getattr(self,'zone_lanes',{}).get(zone)
        def legal_choices(choices):
            if allowed is None:return choices
            result=[choice for choice in choices if lane_key(choice) in allowed]
            if not result:
                raise RuntimeError(
                    f'No continuing {zone} route for actor {actor.id}: '
                    f'origin={lane_key(origin)}, candidates={[lane_key(c) for c in choices]}; '
                    'preserve actor and fail trial')
            return result
        def preference(choice):
            in_ring=choice.road_id in RING_ROADS
            wrong_zone=(zone=='ring' and (not in_ring or choice.lane_id>=0)) or (zone=='urban' and in_ring)
            return (wrong_zone,self.route_distance(choice.transform.location))
        def select_successor(choices):
            if len(choices) == 1:
                return choices[0]
            if actor.id == self.report.get('departure_lead', {}).get('id'):
                following = self.departure_successor(wp, choices)
                if following is not None:
                    return following
                return min(choices, key=preference)
            if zone != 'urban' or not getattr(self.node.args, 'distributed_city_routes', False):
                return min(choices, key=preference)
            by_distance = [(self.route_distance(c.transform.location), c) for c in choices]
            closest = min(d for d, _ in by_distance)
            # The 65 m corridor is also used for initial city placement. Fall
            # back to the nearest continuation outside it, so cars return.
            nearby = [c for d, c in by_distance if d <= 65.]
            if not nearby:
                return next(c for d, c in by_distance if d == closest)
            if actor.id in self.through_vehicles:
                straight = through_exit(wp, nearby)
                if straight is not None:
                    return straight
            nearby.sort(key=lambda c: (lane_key(c), c.s))
            # Stable per car and incoming lane across periodic TM refreshes.
            key = f'{self.seed}/{self.route_slots[actor.id]}/{lane_key(wp)}'
            return random.Random(key).choice(nearby)

        anchor = wp
        points = []
        reseed = resume_anchor_distance is not None and wp.is_junction
        if reseed:
            choices = wp.next(resume_anchor_distance)
            if not choices:
                raise RuntimeError('No native continuation for traffic handoff')
            anchor = select_successor(legal_choices(choices))
            points.append(anchor.transform.location)
        if (getattr(self.node.args, 'ring_intervention', False) and zone == 'ring'
                and allowed and lane_key(wp) not in allowed and not reseed):
            # TM can take the urban off-ramp. Route the same actor back through
            # connected forward lanes before extending its normal ring path.
            from collections import deque
            frontier = deque([(wp, [])])
            seen = set()
            while frontier:
                candidate, route = frontier.popleft()
                if lane_key(candidate) in allowed:
                    points.extend(step.transform.location for step in route if not step.is_junction)
                    wp = candidate
                    self.report.setdefault('ring_reentries', []).append(dict(
                        actor_id=actor.id, origin=lane_key(origin), entry=lane_key(wp),
                        sim_time=self.node.get_clock().now().nanoseconds/1e9))
                    break
                key = (lane_key(candidate), round(candidate.s / 4))
                if key in seen or len(route) >= 120:
                    continue
                seen.add(key)
                for step in candidate.next(8.):
                    frontier.append((step, route + [step]))
        for _ in range(30):
            choices = wp.next(10.)
            if not choices:
                break
            choices=legal_choices(choices)
            wp = select_successor(choices)
            # TM maps imported locations to its coarse waypoint cache. Inside a
            # junction, a nearby crossing/turning branch can be nearer than the
            # intended straight branch and introduce a disconnected steering
            # target. Specify native non-junction lanes; TM connects the chosen
            # entrance and exit through its own junction topology.
            if not wp.is_junction:
                points.append(wp.transform.location)
        if points:
            self.tm.set_path(actor, points, True)
            self.report['route_refreshes'].append(dict(
                actor_id=actor.id, sim_time=self.node.get_clock().now().nanoseconds/1e9,
                xyz=xyz(actor.get_location()), path_xyz=[xyz(p) for p in points],
                resume_anchor=xyz(anchor.transform.location) if reseed else None))
        return dict(origin=origin, anchor=anchor, reseed=reseed)

    def release_departure_lead(self):
        lead = self.report.get('departure_lead')
        if lead and lead['released_sim_time'] is None:
            now = self.node.get_clock().now().nanoseconds / 1e9
            earliest = lead.setdefault('release_due_sim_time', now + getattr(
                self.node.args, 'departure_queue_seconds', 0.))
            if now < earliest:
                return
            lead['released_sim_time'] = now
            self.node.event('departure_lead_released', actor_id=lead['id'])

    def spawn_dense(self, target):
        """Add only owned vehicles near the course, without moving existing actors."""
        n = self.node
        ring_target=getattr(n.args,'ring_traffic_count',None)
        exit_demo = getattr(n.args, 'ring_exit_signal', False)
        lineup = getattr(n.args, "lineup_exit", False) or getattr(n.args, "approach_exit", False)
        exit_slots = {}
        if exit_demo:
            # OpenDRIVE 38 faces the bus straight on. Road 27 faces the bus
            # after its left turn. Positive lanes on both approach decreasing s.
            layout = (
                ('opposing', 38, 2, (12, 28, 44, 60)),
                ('opposing', 38, 3, (20, 36, 52)),
                ('city_approach', 27, 1, (9, 15, 21)),
                ('city_approach', 27, 2, (11.5, 18.5)),
                ('ring', 37, -1, (745, 760)),
                # Only change the initial longitudinal slot. Let the normal TM
                # and wide-bus following rules determine the actual red queue.
                ('ring', 37, -2, (764, 772) if getattr(n.args, 'staggered_exit', False)
                 else (772, 805.5 if lineup else 794)),
                ('ring', 37, -3, (760, 776, 805.5 if lineup else 798)),
            )
            for zone, road, lane, positions in layout:
                for position in positions:
                    exit_slots[road, lane, position] = zone
        extra_count = sum(zone != 'ring' for zone in exit_slots.values())
        departure_wp = None
        if self.dense_candidates is None:
            roads = {p['road_id'] for p in self.route_points}
            self.dense_candidates = [wp for wp in n.wmap.generate_waypoints(18.)
                if not wp.is_junction
                and ((wp.road_id in roads and self.route_distance(wp.transform.location)<18.)
                     or (ring_target is not None and wp.road_id not in RING_ROADS
                         and self.route_distance(wp.transform.location)<65.
                         and wp.transform.location.z<3.))
                and all(not q.is_junction for q in wp.next(10.) + wp.previous(10.))]
            self.dense_candidates.sort(key=lambda wp: (wp.road_id, wp.lane_id, wp.s))
            random.Random(self.seed).shuffle(self.dense_candidates)
            if getattr(n.args, 'two_ring_incidents', False) and ring_target == 30:
                # Most through traffic uses the open lane around a two-site
                # closure. Keep traffic in both obstructed lanes as well.
                sites = [wp for wp in n.wmap.generate_waypoints(26.)
                         if wp.road_id in RING_ROADS and not wp.is_junction
                         and lane_key(wp) in self.zone_lanes['ring']]
                rng = random.Random(self.seed)
                sites.sort(key=lambda wp: (wp.road_id, wp.lane_id, wp.s))
                rng.shuffle(sites)
                self.dense_candidates = [wp for wp in self.dense_candidates
                                         if wp.road_id not in RING_ROADS] + sites
            if getattr(n.args, 'ring_collision_scene', False) and ring_target == 10:
                # Keep the accident queue in lane one while normal traffic circulates
                # in the adjacent lanes. The bus starts at s=200 on road 37.
                first_lane_slots = (400, 425) if getattr(n.args, 'ring_incident_queue', False) else (568, 765)
                slots = [(-2, 12), (-2, 690), (-2, 536), (-2, 725),
                         (-3, 75), (-3, 153), (-3, 332), (-3, 620),
                         (-1, first_lane_slots[0]), (-1, first_lane_slots[1])]
                self.dense_candidates = [wp for wp in self.dense_candidates
                                         if wp.road_id not in RING_ROADS]
                ring_slots = [(37, lane, s) for lane, s in slots]
                if getattr(n.args, 'demand_service', False):
                    # The service bus reaches the incident after several urban
                    # stops. Spread through traffic around the entire directed
                    # loop at departure so both outer lanes do not start as a
                    # single platoon on the west side of Town05.
                    ring_slots = [(37, -2, 125), (37, -2, 510), (38, -2, 95), (34, -2, 115),
                                  (37, -3, 180), (37, -3, 545), (38, -3, 160), (34, -3, 175),
                                  (37, -1, 568), (37, -1, 765)]
                    if getattr(n.args, 'presentation', False) or getattr(n.args, 'presentation_traffic', False):
                        # After the S03 and S04 dwells the first two lane-two cars
                        # previously bracketed the incident by more than 230 m.
                        # Stagger their departure positions on the same TM circuit.
                        ring_slots[:2] = [(37, -2, 325), (37, -2, 480)]
                        if getattr(n.args, 'finish_at_s06', False) or getattr(n.args, 'presentation_traffic', False):
                            # Keep the lane-two follower in the accident scene,
                            # with an additional 40 m headway at initial staging
                            # before the service bus merges off the ring.
                            ring_slots[3] = (34, -2, 75)
                self.dense_candidates.extend(n.wmap.get_waypoint_xodr(*slot)
                                             for slot in reversed(ring_slots))
            if exit_demo:
                # Spawn these queues first. Keep other vehicles distributed
                # around their ordinary routes instead of packing the exit.
                for road, lane, s in sorted(exit_slots, reverse=True):
                    wp = n.wmap.get_waypoint_xodr(road, lane, s)
                    if wp is None or wp.is_junction or wp.lane_type != carla.LaneType.Driving:
                        raise RuntimeError(f'Invalid exit approach slot {road}/{lane}/{s}')
                    self.dense_candidates.append(wp)
            if getattr(n.args, 'departure_lead', False):
                # S01 is road 44, lane -2, s=30. Stage the sedan on the same
                # straight before any bus motion; TM owns its entire drive.
                departure_wp = n.wmap.get_waypoint_xodr(44, -2, 54.)
                if departure_wp is None or departure_wp.is_junction or speed(n.ego) > .1:
                    raise RuntimeError('Departure lead requires a stationary S01 start')
                bus_wp = n.wmap.get_waypoint(n.ego.get_location())
                if getattr(n.args, 'diagnostic_start_s04', False) or getattr(n.args, 'diagnostic_start_ring', False):
                    # Retain the original S01 lead slot on segment tests.
                    station = n.by_id[n.args.start_anchor]
                    if (bus_wp.road_id, bus_wp.lane_id) != (station['road_id'], station['lane_id']):
                        raise RuntimeError('Segment test must start on its selected anchor lane')
                elif lane_key(bus_wp) != lane_key(departure_wp) or not 20 <= 54. - bus_wp.s <= 30:
                    raise RuntimeError('Departure lead position does not match the current start')
                self.dense_candidates.append(departure_wp)
        occupied = [a.get_location() for a in n.world.get_actors().filter('vehicle.*')]
        library = n.world.get_blueprint_library()
        zone_counts={'urban':0,'ring':0}
        if exit_demo:
            zone_counts.update(opposing=0, city_approach=0)
        staged = {}
        ring_lanes = {-1: 0, -2: 0, -3: 0}
        split_ring = getattr(n.args, 'two_ring_incidents', False) and ring_target == 30
        initial_ring_quota = {-1: 7, -2: 3, -3: 20}
        # Both incidents close lane one. Vehicles starting between them join
        # the second queue. Five at the first left only 37 m from entry to
        # the last sedan, including the bus nose and its 30 m lateral shift.
        first_approach_count = 0
        while self.dense_candidates and len(self.actors) < target:
            wp = self.dense_candidates.pop()
            zone='ring' if wp.road_id in RING_ROADS else 'urban'
            slot = (wp.road_id, wp.lane_id, round(wp.s, 2))
            staged_zone = exit_slots.get(slot)
            if staged_zone:
                if slot in staged:
                    continue
                zone = staged_zone
            if ring_target is not None:
                if zone in self.zone_lanes and lane_key(wp) not in self.zone_lanes[zone]:
                    continue
                if zone=='ring' and (wp.lane_id>=0 or zone_counts['ring']>=ring_target):
                    continue
                if zone=='urban' and zone_counts['urban']>=target-ring_target-extra_count:
                    continue
            if split_ring and zone == 'ring' and (
                    wp.lane_id not in initial_ring_quota or
                    ring_lanes[wp.lane_id] >= initial_ring_quota[wp.lane_id]):
                continue
            first_approach = (split_ring and zone == 'ring' and wp.lane_id == -1 and
                              not (wp.road_id == 37 and 80. < wp.s < 465.))
            if first_approach and first_approach_count >= 3:
                continue
            t = wp.transform
            is_departure_lead = wp is departure_wp
            ego_exclusion = 8. if staged_zone == 'ring' else 35.
            # Road 27 has parallel straight lanes: the five staggered sedans
            # have at least 6 m longitudinal spacing within each lane.
            spawn_gap = 4. if staged_zone in ('city_approach', 'ring') else 8. if staged_zone else 14.
            # Adjacent front rows are intentionally side by side. Use native
            # spawn collision checks and verify actual box separation below.
            front_row = lineup and slot in ((37, -2, 805.5), (37, -3, 805.5))
            if not front_row and ((not is_departure_lead and t.location.distance(n.ego.get_location()) < ego_exclusion) or
                    any(t.location.distance(p) < spawn_gap for p in occupied)):
                continue
            reference = min(self.route_points, key=lambda p: math.hypot(
                t.location.x-p['carla']['x'], t.location.y-p['carla']['y']))
            difference = math.radians(t.rotation.yaw-reference['carla']['yaw_deg'])
            direction = 'same' if math.cos(difference) > 0 else 'opposite'
            bp = library.find('vehicle.tesla.model3' if direction == 'same' else 'vehicle.audi.a2')
            bp.set_attribute('role_name', 'bus_course_' + direction)
            if bp.has_attribute('color'):
                bp.set_attribute('color', '30,100,220' if direction == 'same' else '210,50,40')
            t.location.z += .25
            actor = n.world.try_spawn_actor(bp, t)
            if actor is None:
                self.report['skipped'].append(dict(road=wp.road_id, lane=wp.lane_id,
                                                  native_s=wp.s, reason='occupied_dense_spawn'))
                continue
            self.actors.append(actor)
            if front_row:
                # An actor handle can exist before its first world transform.
                snap = n.world.wait_for_tick(5.)
                if not snap.find(actor.id):
                    raise RuntimeError('Missing front-row pose in initial snapshot')
                def footprint(vehicle):
                    pose = snap.find(vehicle.id).get_transform()
                    vertices = vehicle.bounding_box.get_world_vertices(pose)
                    return [(vertices[j].x, vertices[j].y) for j in (0, 2, 6, 4)]
                body = footprint(actor)
                gap = min(polygon_distance(body, footprint(other))
                          for other in [n.ego, *self.actors[:-1]])
                if not math.isfinite(gap) or gap <= 0:
                    raise RuntimeError('Overlapping initial lineup')
                n.event('lineup_vehicle', actor=actor.id, lane=wp.lane_id, minimum_gap_m=gap)
            if staged_zone:
                staged[slot] = actor.id
            if is_departure_lead:
                self.report['departure_lead'] = dict(id=actor.id, road=wp.road_id, lane=wp.lane_id,
                    native_s=wp.s, initial_centre_distance_m=t.location.distance(n.ego.get_location()),
                    released_sim_time=None)
            if ring_target is not None:
                self.actor_zones[actor.id]=zone
                self.route_slots[actor.id]=len(self.actors)-1
                if (zone == 'urban' and getattr(n.args, 'city_through_traffic', False)
                        and zone_counts['urban'] % 3 != 2):
                    self.through_vehicles.add(actor.id)
                zone_counts[zone]+=1
                if split_ring and zone == 'ring':
                    ring_lanes[wp.lane_id] += 1
                    if first_approach:
                        first_approach_count += 1
            occupied.append(t.location)
            sensor = n.world.spawn_actor(library.find('sensor.other.collision'),
                                         carla.Transform(), attach_to=actor)
            self.sensors.append(sensor)
            sensor.listen(lambda e, actor_id=actor.id: self.report['collisions'].append(dict(
                actor_id=actor_id, other_id=e.other_actor.id, other_type=e.other_actor.type_id,
                frame=e.frame, impulse=xyz(e.normal_impulse))))
            self.tm.ignore_lights_percentage(actor, 0)
            self.tm.ignore_signs_percentage(actor, 0)
            self.tm.ignore_vehicles_percentage(actor, 0)
            self.tm.ignore_walkers_percentage(actor, 0)
            self.tm.collision_detection(actor, n.ego, True)
            self.tm.distance_to_leading_vehicle(actor, 4.)
            # Through traffic keeps its assigned circuit lane. Discretionary
            # overtakes followed by TM's return to its imported path left a
            # sedan diagonal across lanes two and three in the accident queue.
            self.tm.auto_lane_change(actor, False)
            cap = 0. if is_departure_lead else (30. if wp.road_id == 37 else 20.)
            cap = self.incident_traffic_cap(wp, cap)
            if getattr(n.args, 'shared_exit', False) and staged_zone:
                cap = 0.
                self.predeparture_queue.add(actor.id)
            self.tm.set_desired_speed(actor, cap)
            self.caps[actor.id] = cap
            actor.set_autopilot(True, self.tm_port)
            if not is_departure_lead:
                self.awaiting_first_tm_command.add(actor.id)
            if ring_target is not None:
                # Install the zone route immediately; otherwise later actors
                # can follow TM's random junction choice before the sample loop
                # reaches its bounded batch of route refreshes.
                self.refresh_route(actor, initial_waypoint=wp)
                self.next_route_refresh[actor.id]=n.get_clock().now().nanoseconds/1e9+30.
            self.report['spawned'].append(dict(id=actor.id, type=actor.type_id,
                initial_direction=direction, road=wp.road_id, lane=wp.lane_id, native_s=wp.s,
                initial_xyz=xyz(t.location)))
        if departure_wp is not None and 'departure_lead' not in self.report:
            raise RuntimeError('Reserved departure lead could not be placed before driving')
        self.report['requested_count'] = target
        self.report['distributed_city_routes'] = getattr(n.args, 'distributed_city_routes', False)
        self.report['city_through_vehicle_ids'] = sorted(self.through_vehicles)
        if ring_target is not None:
            self.report['zone_assignment']=dict(self.actor_zones)
            self.report['initial_zone_counts']=zone_counts
            if split_ring:
                self.report['initial_ring_lane_counts'] = dict(ring_lanes)
            expected = {'urban': target-ring_target-extra_count, 'ring': ring_target}
            if exit_demo:
                expected.update(opposing=7, city_approach=5)
                if staged.keys() != exit_slots.keys():
                    raise RuntimeError(f'Missing exit queue positions: {exit_slots.keys()-staged.keys()}')
                n.event('exit_queues_ready', vehicles=[
                    dict(zone=exit_slots[key], road=key[0], lane=key[1], s=key[2], actor=actor)
                    for key, actor in staged.items()])
            if zone_counts != expected:
                raise RuntimeError(f'Could not populate required traffic zones: {zone_counts}')
        n.event('course_traffic_density', requested=target, live=len(self.actors),
                remaining_candidates=len(self.dense_candidates))

    def refresh_signals(self):
        # The first snapshot may already be in flight when the RPC is sent.
        self.node.world.wait_for_tick(5)
        self.node.world.wait_for_tick(5)

    def apply_route_priority(self):
        n = self.node
        end = n.by_id['S06']['route_distance_m']
        lights, visits = route_signal_visits(
            n.signal_audit.lines, [p for p in n.reference if p['route_distance_m'] <= end])
        ids = {a.id: g['group_id'] for g, a, *_ in n.signal_audit.lines}
        self.signal_stops = sorted(
            (distance, ids[i], lights[i], [lights[k] for k in group])
            for group, rows in visits.items() for distance, i in rows)
        route, cross = [], []
        for group, rows in visits.items():
            # The permanent green owns its entire intersection.
            if self.held_green and self.held_green[0].id in group:
                continue
            approaches = {actor_id for _, actor_id in rows}
            for actor_id in group:
                (route if actor_id in approaches else cross).append(lights[actor_id])
        report = self.report.setdefault('route_green_priority', {})
        self.priority_profiles = [
            SignalTimingProfile(route, 20., report.setdefault('route', {}), refresh=self.refresh_signals),
            SignalTimingProfile(cross, 5., report.setdefault('cross', {}), refresh=self.refresh_signals,
                                allow_shorter=True)]
        for profile in self.priority_profiles:
            profile.apply()
        n.event('route_green_priority', **report)

    def request_green(self):
        n = self.node
        passed = {row['group_id'] for row in n.result['signal_crossings']}
        for distance, identity, target, group in self.signal_stops:
            if identity in passed or distance < n.progress_m:
                continue
            prior = self.green_requests.get(identity)
            if prior and prior.thread.is_alive():
                return f'{identity}번 · 이미 요청 처리 중'
            if target.get_state() != carla.TrafficLightState.Red:
                return f'{identity}번 · 적색일 때만 요청 가능'
            if self.held_green and self.held_green[0].id == target.id:
                return f'{identity}번 · 녹색 고정'
            record = dict(group_id=identity, progress_m=n.progress_m)
            self.report.setdefault('green_requests', []).append(record)
            request = GreenRequest(n.world, target, group, identity, record)
            self.green_requests[identity] = request
            n.event('manual_green_request', **record)
            request.thread.start()
            return request
        return '전방에 대상 신호 없음'

    def hold_36599_green(self):
        n = self.node
        matches = [actor for group, actor, *_ in n.signal_audit.lines
                   if group['group_id'] == 36599 and str(actor.get_opendrive_id()) == '2431']
        if len(matches) != 1:
            raise RuntimeError('Expected Town05 signal 36599 (OpenDRIVE 2431)')
        light = matches[0]
        others = [a for a in light.get_group_traffic_lights() if a.id != light.id]
        if [str(a.get_opendrive_id()) for a in others] != ['2430']:
            raise RuntimeError('Unexpected cross traffic for signal 36599')

        # freeze() affects the entire map. Extend only the native green phase
        # beyond the run so CARLA keeps the conflicting approach red itself.
        report = self.report.setdefault('signal_timing', {})
        report.update(group_id=36599, hold_green=True)
        self.signal_timing = SignalTimingProfile([light], 2.0 ** 24, report, refresh=self.refresh_signals)
        self.signal_timing.apply()
        self.held_green = (light, others[0])
        n.until(self.green_36599_active, 120, 'signal 36599 green before traffic spawn')
        n.event('fixed_signal_timing', **report)

    def green_36599_active(self):
        light, other = self.held_green
        return (light.get_state() == carla.TrafficLightState.Green and
                other.get_state() == carla.TrafficLightState.Red and
                light.get_green_time() == self.signal_timing.green_seconds)

    def spawn(self):
        n = self.node
        if getattr(n.args, 'hold_36599_green', False):
            self.hold_36599_green()
        if getattr(n.args, 'route_green_priority', False):
            self.apply_route_priority()
        green_seconds = getattr(n.args, 'traffic_green_seconds', None)
        exit_green = getattr(n.args, 'exit_green_seconds', None)
        if exit_green is not None:
            green_seconds = exit_green
        if green_seconds is not None:
            others = [a for a in n.world.get_actors()
                      if a.type_id.startswith(('vehicle.', 'walker.')) and a.id != n.ego.id]
            if exit_green is not None:
                # The ring intervention fixture is parked before traffic is spawned.
                scene = getattr(n, 'study_scene', None)
                parked = {a.id for a, _ in getattr(scene, 'actors', []) if speed(a) < .05}
                others = [a for a in others if a.id not in parked]
            if others or speed(n.ego) >= .05:
                raise RuntimeError('Signal scenario requires a parked ego and no other participants before spawn')
            manifest = json.loads((n.args.map_dir/'carla_traffic_signals.json').read_text())
            selected = {str(g['opendrive_id']) for g in manifest['groups']}
            if exit_green is not None:
                if '2432' not in selected:
                    raise RuntimeError('R05 exit light missing from signal map')
                selected = {'2432'}
            lights = [a for a in n.world.get_actors().filter('traffic.traffic_light')
                      if str(a.get_opendrive_id()) in selected]
            if {str(a.get_opendrive_id()) for a in lights} != selected:
                raise RuntimeError('Mapped traffic light actors are incomplete')
            if exit_green is not None and (len(lights) != 1 or
                    {(wp.road_id, wp.lane_id) for wp in lights[0].get_stop_waypoints()} !=
                    {(37, -1), (37, -2), (37, -3)}):
                raise RuntimeError('Unexpected R05 exit light or stop lanes')
            timing_report = self.report.setdefault('signal_timing', {})
            self.signal_timing = SignalTimingProfile(
                lights, green_seconds, timing_report, refresh=lambda: n.world.wait_for_tick(5))
            self.signal_timing.apply()
            n.event('fixed_signal_timing', **timing_report)
        if getattr(n.args, 'traffic_count', None) is not None:
            self.spawn_dense(n.args.traffic_count)
            return
        library = n.world.get_blueprint_library()
        layout = n.args.traffic_layout
        placements = PLACEMENTS if layout == 'course' else PLACEMENTS[:1]
        for road, same_lane, same_s, opposite_lane, opposite_s in placements:
            for direction, lane, s in (
                ('same', same_lane, same_s), ('opposite', opposite_lane, opposite_s)
            ):
                if layout == 'following' and direction != 'same':
                    continue
                if layout == 'opposing' and direction != 'opposite':
                    continue
                wp = n.wmap.get_waypoint_xodr(road, lane, s)
                if not wp or wp.is_junction or wp.lane_type != carla.LaneType.Driving:
                    raise RuntimeError(f'Invalid traffic placement {road}/{lane}/{s}')
                t = wp.transform
                if t.location.distance(n.ego.get_location()) < 18:
                    if n.start_index != 0:
                        # Section diagnostics start at a different station. Keep the same
                        # exclusion distance and explicitly report omitted spawn positions.
                        row = dict(road=road, lane=lane, native_s=s, reason='near_section_start')
                        self.report['skipped'].append(row)
                        n.event('course_traffic_spawn_skipped', **row)
                        continue
                    raise RuntimeError('Traffic spawn is too close to the stopped bus')
                # Newly spawned actors can report a zero transform until the next snapshot.
                if any(t.location.distance(carla.Location(*r['initial_xyz'])) < 9
                       for r in self.report['spawned']):
                    raise RuntimeError('Traffic spawn spacing is too small')
                t.location.z += .25
                bp = library.find('vehicle.tesla.model3' if direction == 'same' else 'vehicle.audi.a2')
                bp.set_attribute('role_name', 'bus_course_' + direction)
                if bp.has_attribute('color'):
                    bp.set_attribute('color', '30,100,220' if direction == 'same' else '210,50,40')
                actor = n.world.try_spawn_actor(bp, t)
                if actor is None:
                    raise RuntimeError(f'Traffic spawn blocked at {road}/{lane}/{s}')
                self.actors.append(actor)  # record ownership before any fallible configuration
                sensor = n.world.spawn_actor(library.find('sensor.other.collision'),
                                             carla.Transform(), attach_to=actor)
                self.sensors.append(sensor)
                sensor.listen(lambda e, actor_id=actor.id: self.report['collisions'].append(dict(
                    actor_id=actor_id, other_id=e.other_actor.id,
                    other_type=e.other_actor.type_id, frame=e.frame,
                    impulse=xyz(e.normal_impulse))))
                self.tm.ignore_lights_percentage(actor, 0)
                self.tm.ignore_signs_percentage(actor, 0)
                self.tm.ignore_vehicles_percentage(actor, 0)
                self.tm.ignore_walkers_percentage(actor, 0)
                self.tm.collision_detection(actor, n.ego, True)
                self.tm.distance_to_leading_vehicle(actor, 4.)
                self.tm.auto_lane_change(actor, False)
                cap = 40. if road == 37 else 20.
                self.tm.set_desired_speed(actor, cap)
                self.caps[actor.id] = cap
                actor.set_autopilot(True, self.tm_port)
                self.report['spawned'].append(dict(
                    id=actor.id, type=actor.type_id, initial_direction=direction,
                    road=road, lane=lane, native_s=s, initial_xyz=xyz(t.location)))
        n.event('course_traffic_spawned', count=len(self.actors), layout=layout,
                same=sum(r['initial_direction']=='same' for r in self.report['spawned']),
                opposite=sum(r['initial_direction']=='opposite' for r in self.report['spawned']))

    def prune_missing_actors(self, now):
        for actor in list(self.actors):
            if actor.is_alive:
                continue
            strict = getattr(self.node.args, 'traffic_actor_loss_fatal', True)
            row = dict(actor_id=actor.id, sim_time=now, service_continues=not strict)
            self.report['unexpected_actor_loss'].append(row)
            self.node.event('course_traffic_actor_lost', **row)
            if strict:
                raise RuntimeError(f'Owned traffic actor {actor.id} disappeared during validation')
            # Ambient service traffic may be removed by the simulator. Preserve
            # the bus route and record the loss once; never hide a bus collision.
            self.actors.remove(actor)
            self.caps.pop(actor.id, None)

    def incident_traffic_cap(self, wp, default):
        if (getattr(self.node.args, 'ring_collision_scene', False) and
                wp.road_id == 37 and wp.lane_id == -2):
            return min(default, 24.)
        return default

    def sample(self):
        n = self.node
        for request in getattr(self, 'green_requests', {}).values():
            if request.error:
                raise RuntimeError(f'Signal {request.group_id} request failed: {request.error}')
        if self.tm_process is not None and self.tm_process.poll() is not None:
            raise RuntimeError('Dedicated traffic manager exited during the trial')
        now = n.get_clock().now().nanoseconds / 1e9
        if now - self.last_sample < .2:
            return
        self.last_sample = now
        if self.held_green and not self.green_36599_active():
            raise RuntimeError('Signal 36599 green hold lost during service')
        ego_t = n.ego.get_transform()
        ef = ego_t.get_forward_vector()
        ego_poly = polygon(n.ego)
        bus_velocity = n.ego.get_velocity()
        bus_yaw_rate = math.radians(n.ego.get_angular_velocity().z)
        # Following only needs projection extrema, so retaining every vertex
        # preserves the convex hull of the native and planner envelopes.
        following_ego_vertices = list(ego_poly)
        for corner in self.planning_footprint_corners:
            point = ego_t.transform(carla.Location(*corner))
            following_ego_vertices.append((point.x, point.y))
        rows = []
        self.prune_missing_actors(now)
        incoming = next((a for a in self.turn_approaches
                         if a[0] <= n.progress_m % n.length <= a[1]), None)
        route_updates = 0
        # Use the same native observations for each follower and its leader.
        # Signed OpenDRIVE progress orders cars on one directed lane only.
        states = {}
        city_lanes = {}
        for actor in self.actors:
            t = actor.get_transform()
            wp = n.wmap.get_waypoint(t.location)
            states[actor.id] = (t, wp, actor.get_velocity(), polygon(actor))
            if self.actor_zones.get(actor.id) == 'urban' and not wp.is_junction:
                city_lanes.setdefault(lane_key(wp), []).append(
                    (wp.s if wp.lane_id < 0 else -wp.s, actor.id))
        city_leaders = {}
        for lane in city_lanes.values():
            lane.sort()
            city_leaders.update((a[1], b[1]) for a, b in zip(lane, lane[1:]))
        for actor in self.actors:
            t, wp, velocity, car_body = states[actor.id]
            if getattr(n.args, 'two_ring_incidents', False) and self.actor_zones.get(actor.id) == 'ring':
                # Queue toward the inner side of lane two before the signed closure.
                # Leave at least 0.25 m between the nominal body and the lane stripe.
                offset = 0.
                if wp.road_id == 37 and wp.lane_id == -2:
                    ramp = max(0., min(1., (wp.s - 315.) / 45., (500. - wp.s) / 20.))
                    available = max(0., wp.lane_width / 2. - actor.bounding_box.extent.y - .25)
                    offset = -round(min(.48, available) * ramp, 2)
                if offset != self.approach_offsets.get(actor.id, 0.):
                    self.tm.vehicle_lane_offset(actor, offset)
                    self.approach_offsets[actor.id] = offset
            dense = self.dense_candidates is not None
            nominal_cap = self.incident_traffic_cap(wp, (30. if dense else 40.) if wp.road_id == 37 else 20.)
            if (dense and route_updates < 4 and actor.id not in self.following_holds and
                    actor.id not in self.resume_checks and
                    now >= self.next_route_refresh.get(actor.id, -1)):
                refreshed = self.refresh_route(actor)
                self.next_route_refresh[actor.id] = now + (30. if refreshed else 1.)
                route_updates += 1
            f = t.get_forward_vector()
            car_yaw_rate = math.radians(actor.get_angular_velocity().z)
            forecast_velocity = (velocity.x, velocity.y)
            if actor.id in self.following_holds or actor.id in self.resume_checks:
                # A stopped follower must not infer "clear" solely because its
                # own zero velocity removes the predicted encroachment. Probe a
                # conservative departure (2 m/s average over the 2 s horizon)
                # before handing propulsion back to TM.
                departure_speed = min(nominal_cap / 3.6, max(2., math.hypot(*forecast_velocity)))
                forecast_velocity = (departure_speed * f.x, departure_speed * f.y)
            cap = nominal_cap if abs(t.location.z - ego_t.location.z) >= 2 else 3.6 * predictive_following_speed_limit(
                car_body, following_ego_vertices, (f.x, f.y), (ef.x, ef.y),
                (t.location.x, t.location.y), (ego_t.location.x, ego_t.location.y),
                forecast_velocity, (bus_velocity.x, bus_velocity.y),
                car_yaw_rate, bus_yaw_rate, nominal_cap / 3.6,
                lateral_clearance=self.following_lateral_clearance)
            turn_cap = None
            if incoming and abs(t.location.z - ego_t.location.z) < 2.:
                _, _, entry, fx, fy, half_lane = incoming
                across = (t.location.y-entry['y'])*fx - (t.location.x-entry['x'])*fy
                if abs(across) < half_lane and f.x*fx + f.y*fy > .96:
                    turn_cap = 3.6 * turn_follower_ceiling(
                        car_body, following_ego_vertices, (fx, fy), nominal_cap/3.6)
                    if turn_cap < cap - .1:
                        self.report['turn_follower_samples'] += 1
                    cap = min(cap, turn_cap)
            if cap < nominal_cap - .1:
                self.report['following_cap_samples'] += 1
            actual_speed_kmh = speed(actor) * 3.6
            approach = None
            if self.red_approaches is not None:
                box = actor.bounding_box
                approach = self.red_approaches.approach(wp, box.location.x + box.extent.x, nominal_cap, actor.id)
            approach_cap = min(cap, approach['ceiling_kmh']) if approach else cap
            traffic_cap = approach_cap
            leader_id = city_leaders.get(actor.id)
            if leader_id is not None:
                leader, _, lead_velocity, lead_body = states[leader_id]
                heading = leader.get_forward_vector()
                traffic_cap = 3.6 * following_speed_limit(
                    car_body, lead_body, (f.x, f.y), (heading.x, heading.y),
                    (lead_velocity.x, lead_velocity.y), traffic_cap / 3.6)
            if actor.id in self.predeparture_queue:
                traffic_cap = 0.
            if actor.id in self.awaiting_first_tm_command:
                control = actor.get_control()
                if (actual_speed_kmh > 1. or control.gear != 0 or control.brake > .01
                        or control.throttle > .01):
                    self.awaiting_first_tm_command.discard(actor.id)
                elif traffic_cap >= 3. and not actor.is_at_traffic_light():
                    # A few new actors were still in neutral with all native
                    # inputs zero after settling, despite being assigned a TM
                    # route at spawn. Register again after the world snapshot
                    # contains the actor. Never restart an active follower.
                    actor.set_autopilot(True, self.tm_port)
                    self.refresh_route(actor, initial_waypoint=wp)
                    self.awaiting_first_tm_command.discard(actor.id)
                    self.report.setdefault('startup_registration_retries', []).append(dict(
                        actor_id=actor.id, sim_time=now, native_s=wp.s, road=wp.road_id,
                        lane=wp.lane_id, cap_kmh=traffic_cap))
            recovered_cap = self.recover_speed_ceiling(actor, traffic_cap, now, actual_speed_kmh)
            if recovered_cap < traffic_cap - .01:
                self.report['following_recovery_limited_samples'] += 1
            lead = self.report.get('departure_lead')
            if (lead and actor.id == lead['id'] and lead['released_sim_time'] is None
                    and 'release_due_sim_time' in lead and now >= lead['release_due_sim_time']):
                self.release_departure_lead()
            if lead and actor.id == lead['id'] and lead['released_sim_time'] is None:
                # Initial staging only. Keep regular TM signal and collision checks.
                applied_cap = 0.
            else:
                applied_cap = self.apply_following_cap(actor, recovered_cap, now)
            distance = t.location.distance(ego_t.location)
            row = dict(id=actor.id, xyz=xyz(t.location), speed_kmh=actual_speed_kmh,
                       road=wp.road_id, lane=wp.lane_id, distance_to_bus_m=distance,
                       desired_speed_kmh=applied_cap, following_ceiling_kmh=cap,
                       recovery_ceiling_kmh=recovered_cap, nominal_speed_kmh=nominal_cap)
            if turn_cap is not None:
                row['turn_follower_kmh'] = turn_cap
            if approach:
                row['red_approach'] = approach
            if leader_id is not None and traffic_cap < approach_cap - .01:
                row['city_leader_id'] = leader_id
                row['city_following_ceiling_kmh'] = traffic_cap
            if dense and distance < 40. and actual_speed_kmh < 1.:
                row['in_signal_trigger'] = actor.is_at_traffic_light()
                if row['in_signal_trigger']:
                    signal = actor.get_traffic_light()
                    row['signal_id'] = signal.id if signal is not None else None
                    row['signal_state'] = str(actor.get_traffic_light_state())
            assigned=getattr(self,'actor_zones',{}).get(actor.id)
            if assigned:
                row['assigned_zone']=assigned
                row['actual_zone']='ring' if wp.road_id in RING_ROADS else 'urban'
                row['zone_matches']=row['actual_zone']==assigned
                row['ring_direction_matches']=assigned!='ring' or wp.lane_id<0
            control = actor.get_control()
            if (actor.id in self.following_hold_started and
                    now - self.following_hold_started[actor.id] > .3 and
                    (control.throttle > .01 or control.brake < .9)):
                n.event('course_traffic_hold_not_applied', actor_id=actor.id,
                        throttle=control.throttle, brake=control.brake)
                if not self.zero_target_brake_fix or actor.id in self.explicit_brake_actors:
                    raise RuntimeError(f'Brake hold not applied to traffic actor {actor.id}')
                # If TM fails to apply the zero-speed request, physically brake
                # this NPC. Use the existing verified route handoff on release.
                actor.set_autopilot(False, self.tm_port)
                self.explicit_brake_actors.add(actor.id)
                self.following_hold_started[actor.id] = now
                self.apply_following_cap(actor, 0., now)
                n.event('course_traffic_explicit_brake', actor_id=actor.id)
            row.update(throttle=control.throttle, brake=control.brake, steer=control.steer,
                       yaw_deg=t.rotation.yaw, following_brake_hold=actor.id in self.following_holds)
            if not all(math.isfinite(v) for v in (control.throttle, control.brake, control.steer)):
                self.report['nonfinite_controls'].append(dict(sim_time=now, **row))
                n.event('course_traffic_nonfinite_control', actor_id=actor.id)
                raise RuntimeError(f'Non-finite control on traffic actor {actor.id}')
            if distance < 35 and abs(t.location.z - ego_t.location.z) < 2:
                f = t.get_forward_vector()
                dot = f.x*ef.x + f.y*ef.y
                direction = 'same' if dot > .8 else 'opposite' if dot < -.8 else 'crossing'
                gap = polygon_distance(ego_poly, polygon(actor))
                row.update(relative_direction=direction, bbox_clearance_m=gap)
                row.update(forecast_velocity_xy=forecast_velocity, yaw_rate_rad=car_yaw_rate,
                           following_polygon=polygon(actor))
                if gap < .05:
                    row.update(ego_polygon=ego_poly, actor_polygon=polygon(actor))
                key = f'{actor.id}:{direction}'
                record = self.report['encounters'].get(key)
                if record is None:
                    record = dict(actor_id=actor.id, direction=direction,
                                  first_sim_time=now, minimum_bbox_clearance_m=gap,
                                  maximum_npc_speed_kmh=row['speed_kmh'])
                    self.report['encounters'][key] = record
                    n.event('traffic_encounter', **record)
                record['minimum_bbox_clearance_m'] = min(record['minimum_bbox_clearance_m'], gap)
                record['maximum_npc_speed_kmh'] = max(record['maximum_npc_speed_kmh'], row['speed_kmh'])
                record['last_sim_time'] = now
            rows.append(row)
        # Continue managing and checking every actor while the departure panel is
        # open. Store occasional parked-scene samples until the rider starts.
        samples = self.report['samples']
        if getattr(n, 'phase', None) != 'READY' or not samples or now - samples[-1]['sim_time'] >= 30.:
            objects = n.last.get('objects')
            samples.append(dict(sim_time=now, vehicles=rows,
                perceived_objects=perceived_object_count(objects) if objects else 0,
                following_ego=dict(native_polygon=ego_poly, vertices=following_ego_vertices,
                    origin_xy=[ego_t.location.x, ego_t.location.y], heading=[ef.x, ef.y],
                    velocity_xy=[bus_velocity.x, bus_velocity.y], yaw_rate_rad=bus_yaw_rate)))
        if any(c['other_id'] == n.ego.id for c in self.report['collisions']):
            if not getattr(n.args, 'g29_manual', False):
                raise RuntimeError('NPC collision sensor reported contact with bus')
            n.result['collision_free'] = False
        return rows

    def cleanup(self):
        errors = []
        for request in getattr(self, 'green_requests', {}).values():
            request.close()
        for sensor in self.sensors:
            try:
                if sensor.is_alive:
                    sensor.stop()
                    if not sensor.destroy():
                        raise RuntimeError(f'Could not remove traffic collision sensor {sensor.id}')
            except RuntimeError as exc:
                errors.append(str(exc))
        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.set_autopilot(False, self.tm_port)
                    if not actor.destroy():
                        raise RuntimeError(f'Could not remove owned traffic actor {actor.id}')
                self.report['cleanup_removed_ids'].append(actor.id)
            except RuntimeError as exc:
                errors.append(str(exc))
        if self.tm_process is not None:
            try:
                self.tm.shut_down()
            except RuntimeError as exc:
                errors.append(str(exc))
            finally:
                if self.tm_process.poll() is None:
                    self.tm_process.terminate()
                    try:
                        self.tm_process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        self.tm_process.kill()
                        self.tm_process.wait(timeout=5)
                        errors.append('Dedicated traffic manager required forced termination')
                self.report['traffic_manager']['cleanup_exit_code'] = self.tm_process.returncode
                self.tm_log.close()
        for profile in reversed(getattr(self, 'priority_profiles', [])):
            try:
                profile.restore()
            except RuntimeError as exc:
                errors.append(str(exc))
        if getattr(self, 'signal_timing', None) is not None:
            try:
                self.signal_timing.restore()
            except RuntimeError as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('; '.join(errors))
