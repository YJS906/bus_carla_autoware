#!/usr/bin/env python3
"""S09-S10-S01 bell demonstration, using only Autoware routes for motion.

S10 is the only service stop in this first-stage demonstration. S01 is a
diagnostic terminal. Late requests are explicitly rejected, never silently
consumed or claimed to be carried over to an unimplemented service station.
"""
import argparse
import json
import math
from pathlib import Path
import queue
import signal
import threading
import time
import yaml

import carla
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import SingleThreadedExecutor
from tier4_vehicle_msgs.msg import ActuationCommandStamped
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_adapi_v1_msgs.srv import ClearRoute, SetRoutePoints
from rosidl_runtime_py.convert import message_to_ordereddict

from carla_bus_traffic_zones import add_course_traffic_arguments, validate_course_traffic_arguments
from carla_bus_lap import BusLap
from carla_closed_loop_validation import speed, xyz
from carla_bus_service_policy import ServicePolicy, acceptance_distance, route_progress
from carla_bus_wait_policy import (ProgressWatchdog, coherent_observation_clock, evidence_age,
    geometry_stop_context, source_age_ns, traffic_wait_evidence)


class Channel:
    def __init__(self):
        self.commands = queue.Queue()
        self.lock = threading.Lock()
        self.status = {'phase': 'PREPARING', 'message': '연결 및 정지 상태 확인 중'}
        self.done = threading.Event()

    def publish(self, **values):
        with self.lock:
            self.status.update(values, heartbeat=time.monotonic())

    def snapshot(self):
        with self.lock:
            return dict(self.status)


class BusService(BusLap):
    def __init__(self, args, channel):
        super().__init__(args)
        self.channel = channel
        self.policy = ServicePolicy()
        by_id = {a['id']: a for a in self.course['anchors']}
        self.start_anchor, self.station, self.terminal = (by_id[k] for k in ('S09', 'S10', 'S01'))
        if [(s['from'], s['to']) for s in self.course['segments'][-2:]] != [('S09', 'S10'), ('S10', 'S01')]:
            raise RuntimeError('Service demo requires S09-S10-S01 in route order')
        self.reference = self.course['segments'][-2]['points'] + self.course['segments'][-1]['points']
        self.phase = 'PREPARING'
        self.message = ''
        self.progress_m = self.start_anchor['route_distance_m']
        self.travel_m = 0.
        self.last_position = None
        self.last_moving_position = None
        self.last_progress_wall = time.monotonic()
        self.last_clock = None
        self.last_clock_wall = time.monotonic()
        self.last_print = 0.
        self.auto_bell_sent = False
        self.passed_station = False
        self.restart_origin = None
        self.stop_observed_since = None
        self.stop_capture_stage = 0
        self.stop_capture_index = 0
        self.stop_factor_signature = None
        self.stop_factor_changed_at = None
        self.stop_change_capture_count = 0
        self.progress_watchdog = ProgressWatchdog()
        # Match the active vehicle profile when classifying a red-light wait.
        signal_config = Path('/opt/autoware/autoware_launch/share/autoware_launch/config/'
                             'planning/scenario_planning/lane_driving/behavior_planning/'
                             'behavior_velocity_planner/traffic_light.param.yaml')
        self.signal_stop_margin = yaml.safe_load(signal_config.read_text())[
            '/**']['ros__parameters']['traffic_light']['stop_margin']
        self.result['signal_stop_margin_m'] = self.signal_stop_margin
        self.wait_watchdog_report_wall = 0.
        self.wait_reason_key = None
        self.result['traffic_wait_watchdog'] = []
        self.result.update(case='bus_service', full_course=False, service_station='S10',
                           terminal='S01', service_events=[], bell_events=[], restart_verified=False,
                           service_goal_reference='rear axle / base_link, 0.45 m inward from lane centre',
                           stop_tolerance=dict(longitudinal_m=1.5, lateral_m=.65, speed_mps=.05),
                           late_request_policy='ignore late new inputs; no carry-over')

    def start_actuation_monitor(self):
        # Capturing an 80-actor stop snapshot can occupy the service executor.
        # Receive native actuator commands independently of that diagnostic I/O.
        self.destroy_subscription(self.actuation_subscription)
        self.actuation_monitor = rclpy.create_node('bus_service_actuation_monitor')
        self.actuation_subscription = self.actuation_monitor.create_subscription(
            ActuationCommandStamped, '/control/command/actuation_cmd', self.on_actuation, 1)
        self.actuation_executor = SingleThreadedExecutor()
        self.actuation_executor.add_node(self.actuation_monitor)
        self.actuation_thread = threading.Thread(target=self.actuation_executor.spin, daemon=True)
        self.actuation_thread.start()

    def stop_actuation_monitor(self):
        self.actuation_executor.shutdown()
        self.actuation_thread.join()
        self.actuation_monitor.destroy_node()

    def ui(self):
        velocity = speed(self.ego)
        remaining = self.service_remaining()
        accepting = self.accepting_requests()
        connected = (time.monotonic()-self.received.get('odom', 0) < 2 and
                     time.monotonic()-self.actuation_received < 2)
        self.channel.publish(phase=self.phase, message=self.message,
                             connected=connected,
                             requested=self.policy.requested, served=self.policy.completed,
                             accepting=accepting and remaining > acceptance_distance(velocity),
                             speed_kmh=velocity*3.6, remaining_m=remaining,
                             dwell_s=self.policy.remaining_s,
                             next_stop='S01 · 시험 종료' if self.passed_station or self.policy.completed else 'S10 · 서부 남단')

    def service_remaining(self):
        return self.station['route_distance_m'] - self.progress_m

    def accepting_requests(self):
        return self.phase in ('READY', 'DRIVING') and not self.passed_station

    def bell_pending(self):
        return self.policy.requested

    def commands(self):
        start = False
        while True:
            try:
                command = self.channel.commands.get_nowait()
            except queue.Empty:
                break
            source = command.get('source', 'unspecified') if isinstance(command, dict) else 'unspecified'
            command = command.get('action') if isinstance(command, dict) else command
            if command == 'start' and self.phase == 'READY':
                start = True
            elif command == 'bell':
                if self.args.random_bell_seed is not None and source != 'random_test':
                    self.event('manual_bell_ignored_during_random_test', source=source)
                    continue
                remaining = self.service_remaining()
                outcome = self.policy.ring(remaining, speed(self.ego),
                    accepting=self.accepting_requests())
                self.message = {'accepted': 'S10 하차 요청 접수',
                                'already_requested': 'S10 하차 요청이 이미 접수되어 있습니다',
                                'too_late': 'S10 접수 마감 · 하차벨 무시'}[outcome]
                row = dict(outcome=outcome, source=source, remaining_m=remaining, speed_mps=speed(self.ego),
                           sim_time=self.get_clock().now().nanoseconds/1e9)
                self.result['bell_events'].append(row)
                self.event('bell_request', **row)
        return start

    def observe(self):
        self.spin(.1)
        def source_stamps():
            stamps = [self.last[k].header.stamp
                      for k in ('odom', 'objects', 'trajectory') if k in self.last]
            if self.latest_hazard_status is not None:
                stamps.append(self.latest_hazard_status.stamp)
            stamps.extend(message.header.stamp for message in self.latest_factors.values())
            return [s.sec*1_000_000_000+s.nanosec for s in stamps]
        sim_ns = coherent_observation_clock(
            lambda: self.get_clock().now().nanoseconds, source_stamps,
            lambda remaining: rclpy.spin_once(self, timeout_sec=remaining))
        now = time.monotonic()
        sim = sim_ns/1e9
        if self.carla.get_world().id != self.world_id:
            raise RuntimeError('CARLA world changed')
        for key in ('odom', 'trajectory', 'objects'):
            if now-self.received.get(key, 0) > 2.:
                raise RuntimeError('Stale input: '+key)
        if now-self.actuation_received > 1.:
            raise RuntimeError('Stale actuation input')
        if self.last_clock is not None and sim < self.last_clock:
            raise RuntimeError('Simulation clock moved backwards')
        if sim != self.last_clock:
            self.last_clock_wall = now
        if now-self.last_clock_wall > 2.:
            raise RuntimeError('Simulation clock stopped')
        self.last_clock = sim
        rear = self.rear_pose()
        velocity = speed(self.ego)
        control = self.ego.get_control()
        self.capture_stop(velocity, now, sim)
        values = (*xyz(rear), velocity, control.throttle, control.brake, control.steer)
        if not all(math.isfinite(v) for v in values):
            raise RuntimeError('Non-finite position or control')
        if self.collisions:
            if not getattr(self.args, 'g29_manual', False):
                raise RuntimeError('Collision during service demonstration')
            self.result['collision_free'] = False
        if not self.planner_managed_speed and velocity > self.args.speed_kmh/3.6+.5:
            raise RuntimeError('Service demonstration speed cap exceeded')
        if self.last_position is not None:
            self.travel_m += rear.distance(self.last_position)
        self.last_position = rear
        self.update_progress(rear)
        if self.last_moving_position is None or rear.distance(self.last_moving_position) > 1.:
            self.last_moving_position = rear
            self.last_progress_wall = now
        wait_reason, wait_inputs_healthy = self.traffic_wait_context(velocity, now, sim_ns)
        traffic = wait_reason.get('traffic', wait_reason) if wait_reason else None
        wait_key = (json.dumps((wait_reason['kind'], traffic.get('group_id'),
                               traffic.get('state'), traffic.get('module'),
                               [x['uuid'] for x in traffic.get('hazards', [])],
                               [(x['module'], x.get('detail'))
                                for x in wait_reason.get('current_geometry_stops', [])]))
                    if wait_reason else None)
        if wait_key != self.wait_reason_key:
            self.event('traffic_wait_evidence', evidence=wait_reason,
                       input_status=self.wait_input_status if wait_reason is None else None,
                       progress_m=self.progress_m)
            self.wait_reason_key = wait_key
        watchdog = self.progress_watchdog.observe(
            now, self.last_progress_wall, wait_reason,
            allow_release_grace=wait_inputs_healthy,
            motion_confirmed=(velocity >= .1 and rear.distance(self.last_moving_position) > .1))
        if watchdog and now-self.wait_watchdog_report_wall >= 10.:
            self.event('traffic_wait_watchdog_observation', **watchdog)
            self.result['traffic_wait_watchdog'].append(dict(sim_time=sim, **watchdog))
            self.wait_watchdog_report_wall = now
        for crossing in self.signal_audit.sample(self.ego):
            self.result['signal_crossings'].append(crossing)
            self.event('signal_stop_line_crossing', **crossing)
            if crossing['violation']:
                raise RuntimeError('Red/unknown signal stop-line crossing')
        wp = self.wmap.get_waypoint(rear)
        row = dict(sim_time=sim, rear_xyz=xyz(rear), speed_mps=velocity,
                   road=wp.road_id, lane=wp.lane_id, distance_m=self.travel_m,
                   progress_m=self.progress_m, phase=self.phase,
                   mode=self.last['mode'].mode, matches=[])
        snapshot=self.world.get_snapshot()
        actor_snapshot=snapshot.find(self.ego.id)
        if actor_snapshot is None:
            raise RuntimeError('Ego missing from comfort measurement snapshot')
        acceleration=actor_snapshot.get_acceleration()
        transform=actor_snapshot.get_transform()
        forward=transform.get_forward_vector()
        snapshot_velocity=actor_snapshot.get_velocity()
        longitudinal_acceleration=(acceleration.x*forward.x+acceleration.y*forward.y+
                                   acceleration.z*forward.z)
        row.update(native_frame=snapshot.frame,native_sim_time=snapshot.timestamp.elapsed_seconds,
                   native_snapshot_speed_mps=snapshot_velocity.length(),
                   native_snapshot_longitudinal_speed_mps=(snapshot_velocity.x*forward.x+
                       snapshot_velocity.y*forward.y+snapshot_velocity.z*forward.z),
                   native_snapshot_actor_xyz=xyz(transform.location),
                   longitudinal_acceleration_mps2=longitudinal_acceleration,
                   throttle=control.throttle,brake=control.brake,steer=control.steer,
                   active_stop_modules=[name for name,message in self.latest_factors.items()
                                        if message.factors])
        previous=getattr(self,'previous_comfort_sample',None)
        dt=snapshot.timestamp.elapsed_seconds-previous[0] if previous else 0.
        row['longitudinal_jerk_mps3']=(longitudinal_acceleration-previous[1])/dt if 0<dt<=.5 else None
        row['comfort_sample_gap_s']=dt if previous else None
        if previous is None or dt>0:
            self.previous_comfort_sample=(snapshot.timestamp.elapsed_seconds,longitudinal_acceleration)
        self.result['samples'].append(row)
        if now-self.last_print >= 10:
            self.event('service_progress', **row)
            self.last_print = now
        if self.restart_origin is not None and not self.result['restart_verified']:
            if rear.distance(self.restart_origin) > 5 and velocity > .5:
                self.result['restart_verified'] = True
                self.event('service_restart_verified', distance_m=rear.distance(self.restart_origin))
        return sim, rear, velocity, wp

    def traffic_wait_context(self, velocity, wall, sim_ns):
        """Read-only evidence; never releases a stop, clears a fault or resets progress."""
        hazard = self.latest_hazard_status
        mode = self.last.get('mode')
        age = lambda stamp: source_age_ns(sim_ns, stamp.sec, stamp.nanosec)
        self.wait_input_status = dict(sim_ns=sim_ns, phase=self.phase,
            source_ages={k:age(self.last[k].header.stamp)
                         for k in ('odom', 'objects', 'trajectory') if k in self.last},
            hazard_age=age(hazard.stamp) if hazard is not None else None)
        if (hazard is None or mode is None or self.phase != 'DRIVING' or
                mode.mode != OperationModeState.AUTONOMOUS or
                not mode.is_autoware_control_enabled or mode.is_in_transition):
            return None, False
        if (not 0 <= age(hazard.stamp) <= .5 or hazard.status.level >= 2 or
                hazard.status.emergency or hazard.status.emergency_holding or
                any(evidence_age(wall-self.received.get(k, 0),
                                 age(self.last[k].header.stamp)) > .5
                    for k in ('odom', 'objects', 'trajectory'))):
            return None, False
        factors = {name: dict(age=evidence_age(wall-self.factor_received[name],
                                    age(message.header.stamp)),
                              message=message_to_ordereddict(message))
                   for name, message in self.latest_factors.items()}
        known_geometry, ahead_geometry, current_geometry = geometry_stop_context(factors)
        self.wait_input_status.update(current_geometry_stops=current_geometry,
                                      ahead_geometry_stops=ahead_geometry,
                                      geometry_input_known=known_geometry)
        if not known_geometry:
            return None, False
        if velocity >= .1:
            return None, not current_geometry
        control = self.ego.get_control()
        if control.throttle > .01 or control.brake <= 0:
            return None, not current_geometry
        ids = {tuple(o.object_id.uuid) for o in self.last['objects'].objects}
        signals = [dict(group_id=group['group_id'], state=str(actor.get_state()),
                        start=start, end=end, directions=directions)
                   for group, actor, start, end, directions in self.signal_audit.lines]
        transform = self.ego.get_transform()
        forward = transform.get_forward_vector()
        rear = self.rear_pose()
        offset = ((rear.x-transform.location.x)*forward.x +
                  (rear.y-transform.location.y)*forward.y +
                  (rear.z-transform.location.z)*forward.z)
        front_offset = self.ego.bounding_box.location.x+self.ego.bounding_box.extent.x-offset
        # Native asymmetric body front, rather than a rear-axle distance alone.
        bbox = self.ego.bounding_box
        corners = []
        for side in (-1., 1.):
            corner = transform.transform(carla.Location(
                bbox.location.x+bbox.extent.x,
                bbox.location.y+side*bbox.extent.y, 0.))
            corners.append((corner.x, corner.y, rear.z))
        ego_pose = message_to_ordereddict(self.last['odom'].pose.pose)
        reason = traffic_wait_evidence(factors, ids, signals, front_offset, ego_pose, corners,
                                      observe_concurrent_geometry=True,
                                      signal_stop_margin=self.signal_stop_margin)
        # A farther geometry stop remains visible in the evidence and must not
        # acquire traffic-release grace after the current traffic reason clears.
        return reason, not ahead_geometry and not current_geometry

    def capture_stop(self, velocity, wall, sim):
        """Record current evidence before the no-progress watchdog, without changing motion."""
        if velocity >= .1 or self.phase != 'DRIVING':
            if self.stop_observed_since is not None:
                self.event('stop_observation_ended', duration_wall_s=wall-self.stop_observed_since,
                           phase=self.phase, speed_mps=velocity)
            self.stop_observed_since = None
            self.stop_capture_stage = 0
            self.stop_factor_signature = None
            self.stop_factor_changed_at = None
            return
        if self.stop_observed_since is None:
            self.stop_observed_since = wall
            self.stop_capture_index += 1
            self.stop_change_capture_count = 0
        signature = tuple(sorted(
            (name, tuple(factor.detail for factor in message.factors))
            for name, message in self.latest_factors.items() if message.factors))
        if self.stop_factor_signature is not None and signature != self.stop_factor_signature:
            self.event('stop_reason_changed', previous=self.stop_factor_signature,
                       current=signature, progress_m=self.progress_m)
            self.stop_factor_changed_at = wall
        self.stop_factor_signature = signature
        thresholds = (3., 10., 30., 90.)
        elapsed = wall-self.stop_observed_since
        scheduled_due = (self.stop_capture_stage < len(thresholds) and
                         elapsed >= thresholds[self.stop_capture_stage])
        changed_due = (self.stop_factor_changed_at is not None and
                       wall-self.stop_factor_changed_at >= 3.)
        if not scheduled_due and not changed_due:
            return
        if scheduled_due:
            self.stop_capture_stage += 1
            capture_label = str(self.stop_capture_stage)
        else:
            self.stop_change_capture_count += 1
            capture_label = f'reason-{self.stop_change_capture_count}'
        self.stop_factor_changed_at = None
        active = {key: {'age_wall_s': wall-self.factor_received[key],
                        'message': message_to_ordereddict(value)}
                  for key,value in self.latest_factors.items()}
        data = {key: message_to_ordereddict(value) for key,value in self.diagnostic_paths.items()}
        for key, topic in [('odom','/localization/kinematic_state'),
                           ('objects','/perception/object_recognition/objects'),
                           ('trajectory','/planning/trajectory'),('control','/control/command/control_cmd')]:
            if key in self.last:
                data[topic] = message_to_ordereddict(self.last[key])
        data.update(sim_time=sim, phase=self.phase, elapsed_wall_s=elapsed,
                    factors=active, progress_m=self.progress_m,
                    recent_signal_crossings=self.result.get('signal_crossings', [])[-8:],
                    hazard=message_to_ordereddict(self.latest_hazard_status)
                           if self.latest_hazard_status is not None else None,
                    operation_mode=message_to_ordereddict(self.last['mode']),
                    bell_pending=self.bell_pending())
        control=self.ego.get_control()
        data['native_control']={'throttle':control.throttle,'brake':control.brake,
                                'steer':control.steer,'gear':control.gear}
        data['signals']=[{'group_id':group['group_id'],'state':str(actor.get_state()),
                          'start':start,'end':end}
                         for group,actor,start,end,_ in self.signal_audit.lines]
        actors=[]
        for actor in self.world.get_actors().filter('vehicle.*'):
            t=actor.get_transform();v=actor.get_velocity();b=actor.bounding_box
            actors.append(dict(id=actor.id,type=actor.type_id,role=actor.attributes.get('role_name'),
                xyz=xyz(t.location),yaw=t.rotation.yaw,velocity=xyz(v),
                bbox_extent=xyz(b.extent),bbox_location=xyz(b.location)))
        data['actors']=actors
        folder=self.args.output.with_suffix('')
        folder=folder.with_name(folder.name+'-stops')
        folder.mkdir(parents=True,exist_ok=True)
        path=folder/f'{self.stop_capture_index:03d}-{capture_label}.json'
        path.write_text(json.dumps(data)+'\n')
        self.event('stop_snapshot', file=str(path), elapsed_wall_s=elapsed, progress_m=self.progress_m,
            current_factors={key:[{'detail':f.detail,'distances':[p.distance for p in f.control_points]}
                                 for f in value.factors]
                             for key,value in self.latest_factors.items()
                             if wall-self.factor_received[key]<1 and value.factors})

    def update_progress(self, rear):
        self.progress_m = max(self.progress_m, route_progress(self.reference, rear.x, rear.y))

    def station_errors(self, rear):
        p = self.pose(self.station).position
        yaw = self.station['carla']['yaw_deg']*math.pi/180
        dx, dy = rear.x-p.x, rear.y+p.y
        return dx*math.cos(yaw)+dy*math.sin(yaw), -dx*math.sin(yaw)+dy*math.cos(yaw)

    def commit_station_route(self):
        remaining = self.service_remaining()
        if remaining <= acceptance_distance(speed(self.ego)):
            raise RuntimeError('Bell retained but S10 route could not be committed before request deadline')
        if not self.can_request_reroute():
            self.message = 'S10 요청 유지 · 경로 변경 가능 상태를 기다리는 중'
            return False
        request = SetRoutePoints.Request()
        request.header.frame_id = 'map'
        request.header.stamp = self.get_clock().now().to_msg()
        request.goal = self.pose(self.station)
        requested = time.monotonic()
        self.call(self.change_route_client, request, 'set_service_goal')
        self.until(lambda: self.received.get('route', 0) > requested, 10, 'service route')
        self.until(lambda: self.received.get('trajectory', 0) > requested, 10, 'service trajectory')
        self.result['legs'].append(message_to_ordereddict(self.last['route']))
        self.policy.committed = True
        self.message = 'S10 정차 경로 승인 · 접근 중'
        return True

    def drive(self, service_goal):
        started = time.monotonic()
        terminal_since = None
        blocked_since = None
        while time.monotonic()-started < self.args.duration:
            sim, rear, velocity, wp = self.observe()
            if (self.args.bell_after_m is not None and not self.auto_bell_sent and
                    self.travel_m >= self.args.bell_after_m):
                self.channel.commands.put('bell')
                self.auto_bell_sent = True
            self.commands()
            if self.policy.requested and not self.policy.committed:
                if self.commit_station_route():
                    service_goal = True
            if (not service_goal and not self.policy.completed and not self.passed_station and
                    self.progress_m > self.station['route_distance_m']+2):
                self.passed_station = True
                self.result['visited_stops'].append('S10')
                self.event('station_passed_without_service', station='S10', lane=wp.lane_id, speed_mps=velocity)
                self.message = '하차 요청 없음 · S10 통과'
            if service_goal:
                longitudinal, lateral = self.station_errors(rear)
                lane_ok = wp.road_id == self.station['road_id'] and wp.lane_id == self.station['lane_id']
                complete = self.policy.observe(sim, velocity, longitudinal, lateral, lane_ok)
                dwelling = self.policy.stopped_since is not None
                new_phase = 'DWELLING' if dwelling else 'DRIVING'
                if new_phase != self.phase and dwelling:
                    self.event('service_dwell_started', station='S10', longitudinal_error_m=longitudinal,
                               lateral_error_m=lateral, road=wp.road_id, lane=wp.lane_id)
                self.phase = new_phase
                if complete:
                    row = dict(station='S10', hold_sim_s=sim-self.policy.stopped_since,
                               longitudinal_error_m=longitudinal, lateral_error_m=lateral,
                               speed_mps=velocity, road=wp.road_id, lane=wp.lane_id)
                    self.policy.complete()
                    self.result['service_events'].append(row)
                    self.result['visited_stops'].append('S10')
                    self.event('service_completed', **row)
                    self.phase = 'RESTARTING'
                    self.message = 'S10 서비스 완료 · 하차 요청 해제 · 재출발 준비'
                    self.ui()
                    self.stop()
                    self.call(self.clear_client, ClearRoute.Request(), 'clear_service_route')
                    self.restart_origin = rear
                    return 'served'
            else:
                p = self.pose(self.terminal).position
                goal_error = rear.distance(carla.Location(p.x, -p.y, p.z))
                if goal_error < 1.5 and velocity < .05:
                    if terminal_since is None:
                        terminal_since = sim
                    if sim-terminal_since >= 5:
                        if not (self.passed_station or self.policy.completed):
                            raise RuntimeError('S10 was not visited')
                        self.result['visited_stops'].append('S01')
                        self.result['terminal_goal_error_m'] = goal_error
                        self.event('terminal_stop', station='S01', goal_error_m=goal_error)
                        return 'terminal'
                else:
                    terminal_since = None
            mode = self.last['mode'].mode
            valid_goal_stop = ((self.phase == 'DWELLING' or terminal_since is not None) and
                               mode == OperationModeState.STOP)
            if mode != OperationModeState.AUTONOMOUS and not valid_goal_stop:
                raise RuntimeError('Left autonomous mode during service demonstration')
            control = self.ego.get_control()
            if velocity < .1 and control.throttle > .4 and control.brake < .05:
                blocked_since = blocked_since or time.monotonic()
                if time.monotonic()-blocked_since > 12:
                    raise RuntimeError('Drive torque blocked for 12 seconds')
            else:
                blocked_since = None
            self.ui()
        raise RuntimeError('Service leg timed out')

    def run(self):
        self.initialise()
        self.phase = 'READY'
        self.message = 'S10 하차벨을 누른 뒤 출발하거나, 출발 후 접수 가능 거리에서 누르세요'
        if self.args.bell:
            self.channel.commands.put('bell')
        if self.args.auto_start:
            self.channel.commands.put('start')
        while True:
            self.spin(.1)
            start = self.commands()
            self.ui()
            if start:
                if time.monotonic()-self.received.get('odom', 0) > 1 or time.monotonic()-self.actuation_received > 1:
                    raise RuntimeError('Cannot depart: stale localization or actuation')
                break
        self.phase = 'DRIVING'
        if self.policy.requested:
            self.submit([self.station])
            self.policy.committed = True
        else:
            self.submit([self.station, self.terminal])
        outcome = self.drive(self.policy.committed)
        if outcome == 'served':
            # Recheck fresh inputs before issuing a new route/engage command.
            self.observe()
            self.submit([self.terminal])
            self.phase = 'DEPARTED'
            self.drive(False)
            if not self.result['restart_verified']:
                raise RuntimeError('Service restart was not verified')
        self.result.update(success=True, result='service_demo_completed',
                           travel_distance_m=self.travel_m,
                           service_completed=self.policy.completed,
                           bell_pending=self.policy.requested)


def execute(args, channel):
    node = None
    try:
        if args.demand_service:
            from carla_bus_demand_service import BusDemandService
            node = BusDemandService(args, channel)
        elif args.continuous:
            from carla_bus_loop_service import BusLoopService
            node = BusLoopService(args, channel)
        else:
            node = BusService(args, channel)
        node.start_actuation_monitor()
        node.run()
    except Exception as exc:
        print(repr(exc), flush=True)
        channel.publish(phase='ERROR', message=str(exc))
        if node:
            node.result.update(success=False, result='interrupted' if args.interrupted else 'error',
                               error=repr(exc), bell_pending=node.bell_pending(),
                               service_completed=node.policy.completed)
            node.result['failure_context'] = {
                key: message_to_ordereddict(value) for key, value in node.diagnostic_paths.items()}
    finally:
        args.cleaning = True
        args.interrupted = False
        if node:
            if hasattr(node, 'intervention_session'):
                from std_msgs.msg import String
                reason = node.result.get('error') or node.result.get('result') or 'session ended'
                node.intervention_session.publish(String(data='end '+str(reason)))
            node.phase = 'CLEANUP'
            channel.publish(phase='CLEANUP', message='버스 정지와 경로 해제 확인 중')
            try:
                node.cleanup()
            except Exception as exc:
                node.result.update(success=False, cleanup_error=repr(exc))
            if getattr(args, 'g29_manual', False) and node.result.get('collision_free') is False:
                node.result['success'] = False
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(node.result, ensure_ascii=False, indent=2)+'\n')
            ok = node.result['success']
            channel.publish(phase='DONE' if ok else 'ERROR', requested=node.bell_pending(),
                            served=node.policy.completed, accepting=False,
                            message=('S06 정류장 도착 · 승하차 완료' if args.finish_at_s06 else '순환로 출구 R06 시연 완료' if args.presentation else f"연속 순환 검증 완료 · {node.result.get('completed_laps',0)}바퀴" if args.continuous else
                                    '시험 완료 · S10 서비스 정차 후 재출발 확인' if node.policy.completed else
                                     '시험 완료 · S10 서비스 정차 없이 통과') if ok else
                                    node.result.get('error', '정리 실패 · 결과 파일 확인'))
            if hasattr(node, 'actuation_thread'):
                node.stop_actuation_monitor()
            node.destroy_node()
        channel.done.set()
    return 0 if node and node.result['success'] else 1


def panel(args, channel):
    import tkinter as tk
    from tkinter import ttk
    root = tk.Tk()
    root.title('Town05 버스 · 하차벨 시범 운행')
    root.attributes('-topmost', True)
    navy, surface, muted = '#0c1726', '#17293d', '#b5c7da'
    white, mint, amber = '#f5f8fc', '#5be3c0', '#ffca46'
    root.configure(bg=navy)
    style = ttk.Style(root)
    style.theme_use('clam')

    def label(parent, value, size=20, color=white, bold=False, **options):
        font = ('Noto Sans CJK KR', -size, 'bold' if bold else 'normal')
        return tk.Label(parent, text=value, font=font, bg=parent['bg'], fg=color,
                        anchor='w', padx=0, pady=0, **options)

    def button_style(name, size, bg, fg, hover, pressed):
        style.configure(name, background=bg, foreground=fg, font=('Noto Sans CJK KR', -size, 'bold'),
                        borderwidth=0, relief='flat', padding=0, anchor='center', width=1)
        style.map(name, background=[('disabled', '#25374b'), ('pressed', pressed), ('active', hover)],
                  foreground=[('disabled', '#a2b4c8')])

    button_style('Bell.TButton', 32, amber, navy, '#ffda77', '#e5ac21')
    button_style('Received.TButton', 32, '#c62c43', white, '#d83850', '#a91f36')
    style.map('Received.TButton', foreground=[('disabled', white)],
              background=[('disabled', '#ac243b'), ('pressed', '#a91f36'), ('active', '#d83850')])
    button_style('Start.TButton', 22, '#12634f', white, '#167861', '#0d5141')
    button_style('Stop.TButton', 22, '#502633', '#ffbec6', '#703040', '#8c233a')

    frame = tk.Frame(root, bg=navy)
    frame.pack(fill='both', expand=True, padx=24, pady=20)
    header = tk.Frame(frame, bg=navy)
    header.pack(fill='x')
    icon = tk.Canvas(header, width=38, height=40, bg=navy, highlightthickness=0)
    icon.pack(side='left', padx=(0, 10))
    for x in (7, 25):
        icon.create_rectangle(x, 30, x+5, 37, fill=mint, outline='')
    icon.create_rectangle(4, 3, 34, 32, fill=mint, outline='')
    icon.create_rectangle(8, 10, 30, 22, fill=navy, outline='')
    icon.create_line(14, 6, 24, 6, fill=navy, width=2)
    for x in (9, 25):
        icon.create_oval(x, 25, x+4, 29, fill=navy, outline='')
    label(header, '버스 하차벨', 27, bold=True).pack(side='left')
    phase_label = label(header, '', 23, mint, True)
    phase_label.pack(side='right')
    if args.s06_autoware:
        route = 'S01 → S06    /    Autoware · G29'
    elif args.s06_comparison:
        route = 'S01 → S06    /    CARLA 비교 주행'
    elif args.r05_comparison:
        route = 'R05 → R06    /    CARLA 비교 시험 · AUTO 검증 제외'
    elif args.presentation or args.finish_at_s06:
        route = 'S01 → 순환로 → ' + ('S06' if args.finish_at_s06 else 'R06')
    elif args.demand_service:
        route = '전체 코스    /    수요 응답 운행'
    elif args.continuous:
        route = '전체 코스 순환    /    S10 선택 정차'
    else:
        route = 'S09 → S10 선택 정차 → S01'
    label(frame, route, 19, muted).pack(fill='x', pady=(4, 16))

    metrics = tk.Frame(frame, bg=surface, padx=20, pady=14)
    metrics.pack(fill='x')
    metrics.columnconfigure(0, weight=1)
    label(metrics, '다음 정류장', 20, muted).grid(row=0, column=0, sticky='w')
    label(metrics, '현재 속도  (km/h)', 20, muted).grid(row=0, column=1, sticky='e')
    station = label(metrics, '—', 46, mint, True)
    station.grid(row=1, column=0, sticky='w')
    velocity = label(metrics, '—', 46, white, True)
    velocity.grid(row=1, column=1, sticky='e')
    tk.Frame(metrics, bg='#364b61', height=1).grid(row=2, columnspan=2, sticky='ew', pady=9)
    previous = label(metrics, '', 19, muted)
    previous.grid(row=3, column=0, sticky='w')
    service = label(metrics, '', 19, white, True)
    service.grid(row=3, column=1, sticky='e')
    passengers = []
    if args.demand_service:
        counts = tk.Frame(frame, bg=surface, pady=10)
        counts.pack(fill='x', pady=(8, 0))
        for column, title in enumerate(('다음 정류장 대기', '전체 대기', '탑승 완료')):
            counts.columnconfigure(column, weight=1, uniform='counts')
            label(counts, title, 18, muted).grid(row=0, column=column)
            number = label(counts, '—', 25, bold=True)
            number.grid(row=1, column=column)
            passengers.append(number)

    notice = tk.Frame(frame, bg=navy, height=118)
    notice.pack(fill='both', expand=True, pady=10)
    notice.pack_propagate(False)
    detail = label(notice, '', 19, muted, justify='left', wraplength=536)
    detail.pack(fill='x', expand=True)
    automatic_test = args.random_bell_seed is not None
    def send_bell(source):
        if not automatic_test:
            channel.commands.put(dict(action='bell',source=source))
    bell = ttk.Button(frame, text='하차벨', style='Bell.TButton', command=lambda: send_bell('button'))
    bell.pack(fill='x', ipady=16)
    controls = tk.Frame(frame, bg=navy)
    controls.pack(fill='x', pady=(12, 0))
    for col in range(2):
        controls.columnconfigure(col, weight=1, uniform='controls')
    restart_requested = False
    def start_drive():
        nonlocal restart_requested
        if args.panel_replay and channel.done.is_set() and channel.snapshot()['phase'] == 'DONE':
            restart_requested = True
            root.destroy()
        else:
            channel.commands.put('start')
    start_title = 'RViz AUTO 출발' if args.manual_engage else '시험 운행 출발'
    start = ttk.Button(controls, text=start_title, style='Start.TButton', command=start_drive)
    start.grid(row=0, column=0, sticky='ew', ipady=12, padx=(0, 6))
    def request_stop():
        if args.r05_comparison or args.s06_comparison:
            Path('/tmp/carla-r05-comparison/active').unlink(missing_ok=True)
        if not args.cleaning:
            args.interrupted = True
    stop = ttk.Button(controls, text='시험 중단 · 버스 정지', style='Stop.TButton', command=request_stop)
    stop.grid(row=0, column=1, sticky='ew', ipady=12, padx=(6, 0))
    root.update_idletasks()
    root.minsize(600, frame.winfo_reqheight()+40)
    root.geometry('+40+80')
    key_down = False
    release_job = None
    def press(_):
        nonlocal key_down, release_job
        if release_job is not None:
            root.after_cancel(release_job)
            release_job = None
        if not key_down and not bell.instate(['disabled']):
            send_bell('keyboard_space')
        key_down = True
        return 'break'
    def release(_):
        nonlocal release_job
        def reset():
            nonlocal key_down, release_job
            key_down = False
            release_job = None
        release_job = root.after(30, reset)
        return 'break'
    root.bind('<KeyPress-space>', press)
    root.bind('<KeyRelease-space>', release)
    if args.route_green_priority:
        green_down = False
        green_release = None

        def green_press(_):
            nonlocal green_down, green_release
            if green_release is not None:
                root.after_cancel(green_release)
                green_release = None
            if not green_down and channel.snapshot()['phase'] in ('DRIVING', 'DWELLING', 'RESTARTING'):
                channel.commands.put('green')
            green_down = True
            return 'break'

        def green_reset():
            nonlocal green_down, green_release
            green_down = False
            green_release = None

        def green_up(_):
            nonlocal green_release
            green_release = root.after(40, green_reset)
            return 'break'

        for key in ('g', 'G'):
            root.bind(f'<KeyPress-{key}>', green_press)
            root.bind(f'<KeyRelease-{key}>', green_up)
        root.bind('<FocusOut>', lambda _: green_reset(), add='+')
    def close():
        request_stop()
        if channel.done.is_set():
            root.destroy()
        else:
            root.after(100, close)
    root.protocol('WM_DELETE_WINDOW', close)
    labels = dict(PREPARING='준비 중', READY='출발 대기', STARTING='출발 준비', DRIVING='주행 중',
                  WAITING_AUTO='RViz AUTO 대기', DWELLING='승하차 중', RESTARTING='재출발 준비',
                  DEPARTED='S01로 이동', CLEANUP='정지 확인 중', DONE='운행 완료', ERROR='중단 / 오류')
    announced_ready = False
    def refresh():
        nonlocal announced_ready
        if args.close_panel_on_finish and channel.done.is_set():
            root.destroy()
            return
        s = channel.snapshot()
        stale = time.monotonic()-s.get('heartbeat', 0) > 3 or not s.get('connected', False)
        phase = s['phase']
        if s.get('requested') and phase in ('READY', 'WAITING_AUTO', 'DRIVING', 'DWELLING'):
            bell.configure(style='Received.TButton', text='하차 요청 접수  ·  '+(s.get('bell_target') or 'S10'))
        else:
            bell.configure(style='Bell.TButton', text='자동 시험 · 수동 입력 잠금' if automatic_test else '하차벨  ·  Space')
        bell.state(['!disabled'] if not automatic_test and not stale and (s.get('accepting') or s.get('requested')) and
                   phase in ('READY', 'WAITING_AUTO', 'DRIVING', 'DWELLING') else ['disabled'])
        ready = phase == 'READY' and not stale and not args.manual_engage
        if args.close_panel_on_finish and ready and not announced_ready:
            print(json.dumps(dict(event='departure_button_ready', window_id=start.winfo_id())), flush=True)
            announced_ready = True
        replay = args.panel_replay and phase == 'DONE' and channel.done.is_set()
        start.state(['!disabled'] if ready or replay else ['disabled'])
        start.configure(text='다시 운행' if replay else start_title)
        finished_loop = args.continuous and phase == 'DONE'
        phase_label.configure(text=labels.get(phase, phase), fg='#ff8896' if phase == 'ERROR' else mint)
        next_stop = '운행 완료' if finished_loop else s.get('next_stop', '—')
        station.configure(text=next_stop, font=('Noto Sans CJK KR', -46 if len(next_stop) < 6 else -27, 'bold'))
        velocity.configure(text=f"{s['speed_kmh']:.1f}" if 'speed_kmh' in s else '—')
        history = '최근 통과  ' + s.get('current_stop', '—') if args.continuous else '하차 요청'
        if args.continuous and not args.presentation:
            history += f"   ·   {s.get('completed_laps', 0)}회 완료" if finished_loop else f"   ·   {s.get('lap_number', 1)}회차"
        previous.configure(text=history)
        request = '접수 완료' if s.get('requested') else '요청 없음'
        service.configure(text='운행 완료' if finished_loop else s.get('service_reason', request))
        for number, key in zip(passengers, ('waiting_passengers', 'total_waiting_passengers', 'boarded_passengers')):
            number.configure(text=f"{s[key]}명" if key in s else '—')
        lines = []
        if phase == 'DWELLING':
            lines.append(f"승하차 남은 시간  {s.get('dwell_s', 5):.1f}초")
        elif phase == 'DRIVING' and s.get('stop_reason'):
            lines.append(s['stop_reason'])
        if args.r05_comparison and phase == 'STARTING':
            lines.append(s.get('message') or '출발 요청 접수 · 운행 준비 중')
        elif args.r05_comparison:
            state = Path('/tmp/carla-r05-comparison/status').read_text().strip()
            lines.append({'waiting':'정지선 대기 · 다음 녹색에 CARLA 비교 시작',
                          'comparison':'CARLA 경로 추종 중',
                          'complete':'CARLA 비교 종료', 'interrupted':'비교 중단',
                          'cancelled':'비교 해제'}.get(state,'접근은 Autoware · 녹색 후 CARLA 목표 30 km/h'))
        else:
            lines.append(s.get('message', ''))
        if stale and not channel.done.is_set():
            lines.insert(0, '연결 확인 중 · 출발 및 하차벨 잠금')
        warning = stale or (phase == 'DRIVING' and s.get('stop_reason'))
        detail.configure(text='\n'.join(filter(None, lines)), fg=amber if warning else muted)
        root.after(100, refresh)
    result = []
    worker = threading.Thread(target=lambda: result.append(execute(args, channel)), daemon=False)
    worker.start()
    refresh()
    root.mainloop()
    worker.join()
    return 75 if restart_requested else result[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--map-dir', type=Path, default=Path('/home/aw/autoware_data/maps/Town05Bus'))
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--auto-start', action='store_true')
    parser.add_argument('--close-panel-on-finish', action='store_true', help='Close the panel after writing the service report')
    parser.add_argument('--ring-intervention', action='store_true')
    parser.add_argument('--ring-demo-placement', action='store_true',
                        help='Stage the five adjacent-lane cars with room for the bus to pass in lane one')
    parser.add_argument('--g29-manual', action='store_true', help='Allow interactive LOCAL takeover during demand service')
    parser.add_argument('--panel-replay', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--with-traffic', action='store_true',
                        help='Spawn owned moving vehicles along the full course')
    parser.add_argument('--traffic-layout', choices=['course', 'following', 'opposing'], default='course')
    parser.add_argument('--traffic-count', type=int,
                        help='Requested vehicles near the bus route (1..160), with --with-traffic')
    parser.add_argument('--ring-collision-scene', action='store_true',
                        help='Stage the two fixed road 37 wrecks during a single demand-service lap')
    add_course_traffic_arguments(parser)
    parser.add_argument('--hold-36599-green', action='store_true',
                        help='Keep Town05 road 14 green throughout the service run')
    parser.add_argument('--route-green-priority', action='store_true',
                        help='Give S01-S06 approaches 20 s green and competing approaches 5 s')
    parser.add_argument('--exit-green-seconds', type=float,
                        help='Town05 R05 approach only, change the green duration of the road 37 signal')
    parser.add_argument('--traffic-green-seconds', type=float,
                        help='Fixed mapped-signal green duration for this owned scenario; restored on cleanup')
    parser.add_argument('--manual-engage', action='store_true',
                        help='Prepare demand-service routes and wait for RViz AUTO at every departure')
    parser.add_argument('--bell', action='store_true', help='Inject a bell request before departure')
    parser.add_argument('--bell-after-m', type=float, help='Inject one bell after measured travel distance')
    parser.add_argument('--continuous', action='store_true', help='Full course with rolling route handoffs and S10 service')
    parser.add_argument('--demand-service', action='store_true', help='All stations: waiting passengers OR bell; implies continuous')
    parser.add_argument('--planner-managed-speed', action='store_true', help='Leave the bus speed to Autoware and mapped limits in demand service')
    starts = parser.add_mutually_exclusive_group()
    starts.add_argument('--diagnostic-start-s04', action='store_true', help='Segment test from S04 before S05 service')
    parser.add_argument('--bus-heading-cost', action='store_true',
                        help='Scale optimizer heading cost by the bus rear overhang during service')
    parser.add_argument('--s06-autoware', action='store_true', help='Autoware S01-S06 service with G29 and fixed passenger counts')
    parser.add_argument('--s06-comparison',action='store_true')
    parser.add_argument('--r05-comparison', action='store_true')
    parser.add_argument('--approach-exit', action='store_true', help='Keep R05 approach, queue adjacent cars at the stop line')
    parser.add_argument('--lineup-exit', action='store_true', help='Initial placement only: three stopped lanes at R05')
    parser.add_argument('--staggered-exit', action='store_true', help='Stage both lane-two vehicles behind the bus at R05')
    parser.add_argument('--shared-exit', action='store_true', help='Stage the R05 queues until the next natural red approach')
    parser.add_argument('--ring-exit-signal', action='store_true', help='Start at R05 before the signal into the city, with opposing traffic')
    parser.add_argument('--ring-signal-approach', action='store_true')
    starts.add_argument('--diagnostic-start-ring', action='store_true', help='Segment test from the road 36 feeder through S06')
    parser.add_argument('--finish-at-s06', action='store_true', help='End the presentation after S06 passenger dwell')
    parser.add_argument('--presentation', action='store_true', help='S01 to the R06 ring exit, with a midblock pedestrian and the ring incident')
    parser.add_argument('--departure-queue-seconds', type=float, default=0.,
                        help='Initial lead vehicle waiting time after autonomous departure')
    parser.add_argument('--departure-lead', action='store_true',
                        help='Stage one city sedan on the S01 lane and join normal traffic at departure')
    parser.add_argument('--crossing-walkers', action='store_true',
                        help='Surveyed unsignalized crossing pedestrians; requires demand service')
    parser.add_argument('--two-ring-incidents', action='store_true', help='Stage both straight-section crashes')
    parser.add_argument('--midblock-only', action='store_true',
                        help='Spawn only the S04 unmarked crossing pedestrian in the presentation')
    parser.add_argument('--demo-signal-timing', action='store_true',
                        help='Demo: route green25/yellow3/red8, other directions red; restore on exit')
    parser.add_argument('--service-stops', type=Path)
    parser.add_argument('--passenger-stops', help='Waiting passengers, e.g. S03:2,S06:1; empty string creates none')
    parser.add_argument('--laps', type=int, default=0, help='Continuous validation laps; 0 runs until stopped')
    parser.add_argument('--random-bell-seed', type=int, help='Reproducible request/no-request comparison, requires --laps >= 2')
    parser.add_argument('--speed-kmh', type=float)
    parser.add_argument('--urban-speed-kmh', type=float, default=30.,
                        help='Urban ceiling, also bounded by --speed-kmh (default: 30)')
    parser.add_argument('--ring-speed-kmh', type=float, default=30.,
                        help='Ring ceiling, also bounded by --speed-kmh (default: 30)')
    parser.add_argument('--junction-approach-kmh', type=float, default=10.,
                        help='Junction approach ceiling; signals and collision stops still apply')
    parser.add_argument('--junction-traversal-kmh', type=float, default=10.,
                        help='Junction traversal ceiling; curvature and other lower limits still apply')
    parser.add_argument('--station-slow-kmh', type=float, default=10.,
                        help='Station approach/pass ceiling; requested stops still require full stop (max20)')
    parser.add_argument('--duration', type=float)
    args = parser.parse_args()
    if args.s06_autoware and (not args.finish_at_s06 or not (args.g29_manual or (args.headless and args.auto_start)) or
                               args.s06_comparison or args.r05_comparison or args.diagnostic_start_ring):
        parser.error('S06 Autoware requires G29 or automated validation and S01 start without comparison control')
    if args.s06_comparison and (not args.finish_at_s06 or args.approach_exit or not args.midblock_only or not args.two_ring_incidents):
        parser.error('S06 comparison requires full presentation corridor')
    if args.r05_comparison and not args.approach_exit:
        parser.error('Comparison requires R05 approach')
    validate_course_traffic_arguments(parser, args)
    if args.planner_managed_speed and not args.demand_service:
        parser.error('--planner-managed-speed requires demand service')
    if args.diagnostic_start_s04 and not (args.finish_at_s06 and args.demand_service and args.headless):
        parser.error('--diagnostic-start-s04 requires headless S06 demand validation')
    if args.diagnostic_start_ring and not (args.finish_at_s06 and args.demand_service and ((args.headless and args.two_ring_incidents) or args.ring_intervention)):
        parser.error('--diagnostic-start-ring requires headless two-incident S06 demand validation')
    if args.two_ring_incidents and not (args.presentation and args.ring_collision_scene):
        parser.error('--two-ring-incidents requires the presentation ring incident')
    if args.midblock_only and not (args.presentation and args.crossing_walkers):
        parser.error('--midblock-only requires --presentation and --crossing-walkers')
    if args.finish_at_s06 and not args.presentation:
        parser.error('--finish-at-s06 requires --presentation')
    if args.presentation and not (args.ring_collision_scene and args.crossing_walkers and args.laps == 1):
        parser.error('--presentation requires the ring incident, crossing walkers and one service run')
    if args.ring_collision_scene and not (args.demand_service and args.laps == 1 and
            args.with_traffic and args.traffic_layout == 'course' and not args.demo_signal_timing):
        parser.error('The service incident requires one demand-service lap with normal course traffic')
    if args.crossing_walkers and (not args.demand_service or args.demo_signal_timing):
        parser.error('--crossing-walkers requires demand service without demo signals')
    if args.demo_signal_timing and (not args.demand_service or args.traffic_green_seconds is not None):
        parser.error('--demo-signal-timing requires --demand-service without fixed green override')
    if args.route_green_priority and not (args.finish_at_s06 and args.demand_service):
        parser.error('--route-green-priority requires S06 demand service')
    if (args.hold_36599_green or args.route_green_priority) and (
            not args.with_traffic or args.demo_signal_timing or
            args.traffic_green_seconds is not None or args.exit_green_seconds is not None):
        parser.error('Route signals require traffic without another signal timing override')
    junction_max = 30. if args.approach_exit else 20.
    for name, maximum in [('urban_speed_kmh', 30.), ('ring_speed_kmh', 50.),
                          ('junction_approach_kmh', junction_max), ('junction_traversal_kmh', junction_max),
                          ('station_slow_kmh', 20.)]:
        value = getattr(args, name)
        if not math.isfinite(value) or not 0 < value <= maximum:
            parser.error(f'--{name.replace("_", "-")} must be finite and in (0,{maximum:g}]')
    if args.exit_green_seconds is not None and (
            not args.approach_exit or not args.with_traffic or args.demo_signal_timing or
            args.traffic_green_seconds is not None or not 0 < args.exit_green_seconds <= 90):
        parser.error('--exit-green-seconds requires approach-exit traffic, no other timing override and (0,90] seconds')
    if args.traffic_green_seconds is not None and (not args.with_traffic or
            not math.isfinite(args.traffic_green_seconds) or not 0 < args.traffic_green_seconds <= 90):
        parser.error('--traffic-green-seconds requires --with-traffic and a finite duration in (0,90]')
    if args.traffic_count is not None and (not args.with_traffic or
            args.traffic_layout != 'course' or not 1 <= args.traffic_count <= 160):
        parser.error('--traffic-count requires --with-traffic --traffic-layout course and 1..160')
    if not 0 <= args.departure_queue_seconds <= 60 or (args.departure_queue_seconds and not args.departure_lead):
        parser.error('Departure queue requires a staged lead and 0 to 60 seconds')
    if args.departure_lead and not (args.demand_service and args.with_traffic and
            args.traffic_layout == 'course' and args.traffic_count and args.ring_traffic_count is not None
            and args.ring_traffic_count < args.traffic_count):
        parser.error('--departure-lead requires demand service with a city and ring traffic allocation')
    if args.manual_engage and (not args.demand_service or args.auto_start or args.headless or
                               args.random_bell_seed is not None):
        parser.error('--manual-engage requires interactive --demand-service without automatic testing')
    if args.demand_service:
        args.continuous = True
        args.service_stops = args.service_stops or args.route.with_name('town05_bus_service_stops.json')
    elif args.service_stops is not None or args.passenger_stops is not None:
        parser.error('Passenger and service-stop options require --demand-service')
    args.speed_kmh = args.speed_kmh if args.speed_kmh is not None else (50 if args.continuous else 20)
    args.duration = args.duration if args.duration is not None else (5400 if args.continuous else 240)
    if not 0 < args.speed_kmh <= (50 if args.continuous else 20):
        parser.error('Speed limit: 20 km/h for short demo, 50 km/h for full course')
    if args.laps < 0 or (args.laps and not args.continuous):
        parser.error('--laps requires --continuous and must be nonnegative')
    if args.random_bell_seed is not None and (not args.continuous or args.laps < (1 if args.demand_service else 2) or args.bell):
        parser.error('Random testing requires finite laps (demand >= 1, S10 loop >= 2), without --bell')
    if args.continuous and args.bell_after_m is not None:
        parser.error('Use --random-bell-seed for continuous bell injection')
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be finite and positive')
    if args.headless and not args.auto_start:
        parser.error('--headless requires --auto-start')
    if args.bell_after_m is not None and (not math.isfinite(args.bell_after_m) or args.bell_after_m < 0):
        parser.error('bell-after-m must be a nonnegative finite distance')
    if args.bell and args.bell_after_m is not None:
        parser.error('Choose one bell injection mode')
    if args.approach_exit and args.lineup_exit:
        parser.error('Choose approach or static lineup')
    if (args.lineup_exit or args.approach_exit) and (args.staggered_exit or not (
            args.shared_exit and args.ring_exit_signal and args.diagnostic_start_ring)):
        parser.error('--lineup-exit requires the shared R05 start without staggering')
    if args.staggered_exit and not (args.shared_exit and args.ring_exit_signal and args.diagnostic_start_ring):
        parser.error('--staggered-exit requires the shared R05 signal scenario')
    args.case='bus_service'; args.minimum_peak_kmh=0.; args.cruise_hold_s=0.
    args.host='127.0.0.1'; args.port=2000; args.input_mode='ground_truth'
    args.start_anchor='S01' if args.continuous else 'S09'
    if args.diagnostic_start_s04:
        args.start_anchor='S04'
    elif args.diagnostic_start_ring:
        args.start_anchor='RING_SIGNAL_APPROACH' if args.ring_signal_approach else 'RING_ENTRY'
        if args.ring_exit_signal:
            args.start_anchor='R05'
    args.end_anchor='S01'; args.resume_current_pose=False
    args.stop_at_all_stops=False; args.preflight=False
    args.traffic_actor_loss_fatal=args.random_bell_seed is not None
    args.interrupted=False; args.cleaning=False
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(*_):
        if not args.cleaning:
            args.interrupted = True
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        channel = Channel()
        return execute(args, channel) if args.headless else panel(args, channel)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
