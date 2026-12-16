"""Full-course stop demand: waiting passengers OR a latched alighting request."""
import hashlib
from pathlib import Path
import json
import math
import queue
import time

import carla
from std_msgs.msg import String
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_adapi_v1_msgs.srv import ClearRoute
from autoware_internal_planning_msgs.msg import VelocityLimit, VelocityLimitClearCommand
from autoware_planning_msgs.srv import SetPreferredPrimitive

from carla_bus_demand_policy import StopDemand, approach_cap, bell_target, comparison_plan, passenger_counts, rolling_horizon
from carla_bus_lap import BusLap
from carla_bus_wait_policy import handover_stop_reason
from carla_bus_loop_policy import landmarks_between
from carla_bus_loop_service import BusLoopService
from carla_bus_passengers import WaitingPassengers
from carla_bus_stop_props import apply as place_bus_shelters
from carla_bus_service_profile import StationManeuverProfile, PlanningSpeedProfile
from carla_bus_service_policy import MIN_BELL_DISTANCE_M, acceptance_distance
from carla_bus_signal_timing import RouteSignalTimingProfile
from carla_bus_route_policy import CentralUrbanMergePolicy, JunctionApproachPolicy, turn_preparation_zones, preparing_ring_shift
from carla_closed_loop_validation import SENDER, speed


class BusDemandService(BusLoopService):
    def __init__(self, args, channel):
        self.manual_active = False
        self.passengers = None
        self.demo_signal_timing = None
        self.maneuver_profile = None
        self.planning_speed_profile = None
        super().__init__(args, channel)
        self.recorder_status = ('', 0.)
        if args.g29_manual:
            self.create_subscription(String, '/g29/intervention/status', self.record_status, 1)
            self.intervention_session = self.create_publisher(String, '/g29/intervention/session', 1)
        self.junction_approach_policy = JunctionApproachPolicy(
            self.reference, self.length,
            approach_kmh=getattr(args, 'junction_approach_kmh', 10.),
            traversal_kmh=getattr(args, 'junction_traversal_kmh', 10.),
            approach_exit=getattr(args, 'approach_exit', False))
        self.exit_speed_profile = self.planner_managed_speed and getattr(args, 'approach_exit', False)
        self.last_service_cap = None
        self.turn_zones = []
        if getattr(args, 's06_autoware', False):
            policy = self.junction_approach_policy
            self.turn_zones = turn_preparation_zones(
                self.reference, policy.junctions, policy.clearance_m)
            self.result['turn_preparation_zones'] = self.turn_zones
        self.result['junction_approach_policy'] = self.junction_approach_policy.configuration()
        self.result['zone_speed_caps_kmh'] = dict(
            urban=min(args.speed_kmh, getattr(args, 'urban_speed_kmh', 30.)),
            ring=min(args.speed_kmh, getattr(args, 'ring_speed_kmh', 20.)))
        config = json.loads(args.service_stops.read_text())
        if config['route_sha256'] != hashlib.sha256(args.route.read_bytes()).hexdigest():
            raise ValueError('Service goals do not match the selected route')
        self.goals = {a['id']:a for a in config['stops']}
        ids = [a['id'] for a in self.course['stops'][1:]]+['S01']
        if set(self.goals) != set(ids):
            raise ValueError('Expected one service goal for every station')
        cycles = args.laps or math.ceil(args.duration*args.speed_kmh/3.6/self.length)+2
        if args.random_bell_seed is not None:
            counts, comparison = comparison_plan(args.random_bell_seed, ids, cycles)
        else:
            counts = passenger_counts('S03:2,S06:1,S09:2', ids)
            comparison = [dict(circuit=c+1,station=name,bell=False,
                               expected_waiting=counts[name] if c==0 else 0,trigger_fraction=.1)
                          for c in range(cycles) for name in ids]
        if args.passenger_stops is not None:
            extended = getattr(args, 's06_comparison', False) or getattr(args, 's06_autoware', False)
            counts = passenger_counts(args.passenger_stops, ids, extended=extended)
            for row in comparison:
                row['expected_waiting'] = counts[row['station']] if row['circuit']==1 else 0
        self.presentation = getattr(args, 'presentation', False)
        if self.presentation:
            # R06 is an inner-lane through point. At rest the full footprint
            # requires more space on the median side than the centre affords.
            # The validated stopping pose stays in this lane, 1 m past R06.
            exit_anchor = self.by_id['R06']
            pose = exit_anchor['ros_map']
            yaw = pose['yaw_rad']
            x = pose['x'] + math.cos(yaw) + .55 * math.sin(yaw)
            y = pose['y'] + math.sin(yaw) - .55 * math.cos(yaw)
            self.end_anchor = dict(exit_anchor,
                ros_map=dict(pose, x=x, y=y),
                carla=dict(exit_anchor['carla'], x=x, y=-y),
                route_distance_m=exit_anchor['route_distance_m'] + 1.)
            comparison = [r for r in comparison if r['station'] != 'S01' and
                          self.goals[r['station']]['route_distance_m'] < self.end_anchor['route_distance_m']]
            self.result.update(full_course=False, requested_laps=0, terminal='R06',
                               stop_reason='Stop past the original R06 ring exit',
                               presentation_stop_pose=self.end_anchor)
        if getattr(args, 'finish_at_s06', False):
            self.end_anchor = self.goals['S06']
            counts['S06'] = max(1, counts['S06'])
            comparison.append(dict(circuit=1, station='S06', bell=False,
                                   expected_waiting=counts['S06'], trigger_fraction=.1))
            self.result.update(terminal='S06', stop_reason='End after S06 passenger dwell',
                               presentation_stop_pose=self.end_anchor)
        self.waiting_counts = counts
        self.comparison = comparison
        self.demands = []
        previous = -6.
        for row in comparison:
            name = row['station']
            cycle = row['circuit']-1+(name=='S01')
            distance = cycle*self.length+self.goals[name]['route_distance_m']
            key = f'{cycle}:{name}'
            demand = StopDemand(key,name,distance,waiting=counts[name])
            self.demands.append(demand)
            begin = max(0.,previous+9.)
            end = distance-35.
            if end <= begin:
                raise ValueError('Stations are too close for the automatic request fixture')
            row.update(key=key,cycle=cycle,distance_m=distance,
                       trigger_progress_m=begin+(end-begin)*row['trigger_fraction'])
            previous = distance
        self.stop_index = 0
        self.injected_requests = set()
        self.current_station = 'S01'
        self.station = self.goals[self.demands[0].station]
        self.policy = self.demands[0].dwell
        self.last_passenger_sample = 0.
        self.service_restart_key = None
        self.result.update(case='bus_demand_service',service_station='all',
                           stop_policy='waiting_passengers OR bell',
                           slow_pass_cap_kmh=getattr(args,'station_slow_kmh',10.),
                           waiting_passenger_configuration=counts,comparison_plan=comparison,
                           service_goal_configuration=config,station_passes=[],
                           random_bell_schedule=[],late_request_policy='ignore late new inputs; no carry-over',
                           minimum_bell_distance_m=MIN_BELL_DISTANCE_M,
                           passenger_input='owned stationary CARLA walkers in designated sidewalk areas (GT)')

        if getattr(args, 'diagnostic_start_s04', False) or getattr(args, 'diagnostic_start_ring', False):
            self.start_anchor = self.by_id[args.start_anchor]
            self.current_station = args.start_anchor
            self.tracker.value = self.progress_m = self.start_anchor['route_distance_m']
            self.next_sequence = self.start_index + 1
            self.stop_index = next(i for i, demand in enumerate(self.demands) if demand.distance_m > self.progress_m)
            self.station = self.goals[self.current_demand.station]
            self.policy = self.current_demand.dwell
            self.result.update(start_anchor=args.start_anchor, validation_scope=f'{args.start_anchor} to S06 segment')

    @property
    def current_demand(self):
        return self.demands[self.stop_index] if self.stop_index<len(self.demands) else None

    def bell_pending(self):
        return any(d.bell for d in self.demands[self.stop_index:])

    def goal_anchor(self, name):
        return self.end_anchor if name=='TEST_END' else self.goals.get(name,self.by_id.get(name))

    def future_anchors(self, goal_id, cycle):
        goal = self.goal_anchor(goal_id)
        target = cycle*self.length+goal['route_distance_m']
        remaining = [a for _,a in landmarks_between(self.anchors,self.length,self.progress_m+9.,target)
                     if a['id']!=goal['id']]
        return remaining+[goal]

    def goal_distance(self):
        return self.goal_cycle*self.length+self.goal_anchor(self.goal_id)['route_distance_m']-self.progress_m

    def prefer_station_lanes(self, anchors):
        # Intermediate stations have no active demand. Keep the mission
        # planner's connected exit lane instead of forcing a curb-side merge
        # that can remain active until after the next request's turn deadline.
        BusLap.prefer_station_lanes(self,anchors[-1:])
        completed = self.result['service_events']
        if anchors[-1]['id'] == 'S06' and completed and completed[-1]['station'] == 'S05':
            self.prefer_s05_exit()
        if anchors[-1]['id']=='S06' or not any(a['id']=='S06' for a in anchors):
            return
        # R06's curved median needs the proven outer approach. Finish that
        # approach before S06, retaining its inner exit lane when not serving.
        # Extending the outer preference through S06 delayed its left-turn
        # preparation until a route replacement could only select a reverse start.
        route=self.last['route'];station=self.by_id['S06']['lanelet_id']
        index=next((i for i,s in enumerate(route.segments)
                    if any(p.id==station for p in s.primitives)),None)
        if index is None:return
        request=SetPreferredPrimitive.Request(uuid=route.uuid,
            preferred_primitives=[s.preferred_primitive for s in route.segments])
        target=next(p for p in route.segments[index].primitives if p.id==station)
        changed=[]
        for i in range(index-1,-1,-1):
            start=self.lane_endpoints[target.id][0]
            target=next((p for p in route.segments[i].primitives
                         if self.lane_endpoints[p.id][1]==start),None)
            if target is None:break
            if request.preferred_primitives[i].id!=target.id:
                request.preferred_primitives[i]=target;changed.append(target.id)
        if changed:
            self.call(self.preferred_client,request,'S06_through_approach')
            self.event('S06_through_approach_lanes',approach_lanelets=changed,
                       station_exit_lanelet=request.preferred_primitives[index].id)
            self.spin(.5)

    def prefer_s05_exit(self):
        # The S05 service lane continues straight through the first signal.
        # Leave the downstream merge to the behavior planner on road 14.
        route = self.last['route']
        chain = (3597, 26226, 3351)
        choices = [section.preferred_primitive for section in route.segments]
        indices = []
        for lane in chain:
            for i, section in enumerate(route.segments):
                primitive = next((p for p in section.primitives if p.id == lane), None)
                if primitive is not None:
                    choices[i] = primitive
                    indices.append(i)
                    break
        if len(indices) != len(chain) or indices != list(range(indices[0], indices[0]+len(chain))):
            return
        if any(self.lane_endpoints[a][1] != self.lane_endpoints[b][0]
               for a, b in zip(chain, chain[1:])):
            raise RuntimeError('S05 exit lanelets are disconnected')
        request = SetPreferredPrimitive.Request(uuid=route.uuid, preferred_primitives=choices)
        self.call(self.preferred_client, request, 'prefer_S05_connected_exit')
        self.until(lambda: all(self.last['route'].segments[i].preferred_primitive.id == lane
                               for i, lane in zip(indices, chain)), 10, 'confirmed S05 exit route')
        self.event('s05_connected_exit', lanelets=list(chain))

    def observe(self):
        observation=super().observe()
        if self.exit_speed_profile:
            _, rear, _, wp = observation
            self.update_speed_limit(wp, rear)
        elif self.planner_managed_speed and getattr(self.args, 'finish_at_s06', False):
            self.update_station_approach_speed(observation[3])
        if self.incident:
            _, rear, _, waypoint = observation
            if waypoint.road_id == 37:
                delta = rear - waypoint.transform.location
                right = waypoint.transform.rotation.get_right_vector()
                self.result['samples'][-1].update(
                    native_s=waypoint.s, yaw_deg=self.ego.get_transform().rotation.yaw,
                    lane_center_right_offset_m=delta.x * right.x + delta.y * right.y)
            elif waypoint.road_id != 36 and self.incident.returned and self.incident.original_parameters:
                self.incident.restore_profile()
        if self.demo_signal_timing and not self.args.cleaning:
            self.demo_signal_timing.update(self.progress_m)
        velocity=self.ego.get_velocity()
        forward=self.ego.get_transform().get_forward_vector()
        signed=velocity.x*forward.x+velocity.y*forward.y+velocity.z*forward.z
        self.result['samples'][-1]['signed_speed_mps']=signed
        if signed < -.2 and not (self.args.g29_manual and self.last['mode'].mode == OperationModeState.LOCAL):
            raise RuntimeError('Reverse motion is prohibited during bus service')
        return observation

    def update_station_approach_speed(self, wp):
        # After the S04 straight, the inner-only left turn leads directly into
        # the mandatory curb merge for S05. The accepted preparation target was 1.90 m/s.
        # Have Autoware plan this speed before the turn, while braking room exists.
        demand = self.current_demand
        needed = bool(demand and demand.station == 'S05' and demand.required and
                      35. <= demand.distance_m - self.progress_m <= 80.)
        cap, reason = (1.85, 'station') if needed else (None, None)
        for start, end, ceiling, zone in self.turn_zones:
            if start <= self.progress_m % self.length <= end and (cap is None or ceiling < cap):
                cap, reason = ceiling, zone
        if (cap is None and getattr(self.args, 's06_autoware', False) and
                wp.road_id == 37 and hasattr(self.incident, 'transitions') and
                preparing_ring_shift(self.incident.transitions, self.incident.step, wp.s)):
            # Match the preferred speed before requesting the adjacent lane.
            # Otherwise the curve exit can accelerate above the feasible shift
            # speed during the last few metres of preparation.
            cap, reason = 5.85, 'ring_shift_preparation'
        if cap == self.last_service_cap:
            return
        stamp = self.get_clock().now().to_msg()
        if cap is not None:
            self.limit_pub.publish(VelocityLimit(stamp=stamp, sender=SENDER, max_velocity=cap))
        else:
            self.clear_limit_pub.publish(VelocityLimitClearCommand(stamp=stamp, sender=SENDER, command=True))
        if cap == 1.85 or self.last_service_cap == 1.85:
            self.event('s05_curb_merge_speed', active=needed, progress_m=self.progress_m)
        self.last_service_cap = cap
        self.limit_sent = cap is not None
        self.event('service_speed_ceiling', reason=reason, speed_mps=cap, progress_m=self.progress_m)

    def has_passed_station(self, station):
        return self.progress_m%self.length >= self.by_id[station]['route_distance_m']-9.

    def adjust_course_speed_cap(self, cap, reason):
        velocity = speed(self.ego)
        for demand in self.demands[max(0,self.stop_index-1):self.stop_index+1]:
            slow = approach_cap(demand.distance_m-self.progress_m,velocity,
                                slow_kmh=getattr(self.args,'station_slow_kmh',10.))
            if slow is not None and slow < cap:
                # Preserve the actual limiting reason when curvature or another
                # course constraint already imposes a lower speed ceiling.
                cap, reason = slow, 'station_slow_approach_or_pass'
        junction_cap = self.junction_approach_policy.cap(self.progress_m)
        if junction_cap is not None and junction_cap < cap:
            cap = junction_cap
            reason = ('junction_bounded_traversal' if self.junction_approach_policy.phase(self.progress_m) == 'traversal'
                      else 'junction_cautious_approach')
        signal = self.diagnostic_paths.get('/planning/planning_factors/traffic_light')
        if signal:
            stamp = signal.header.stamp
            age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
            if 0 <= age <= .35:
                distance = min((point.distance for factor in signal.factors
                                if factor.behavior == factor.STOP
                                for point in factor.control_points if point.distance >= 0),
                               default=float('inf'))
                # At 30 km/h a comfortable 1 m/s² stop needs 35 m. Start
                # reducing the service ceiling while that stop is still ahead.
                # Autoware controls the final braking distance and release.
                if distance <= 35.:
                    approach = 15. if distance <= 20. else 20.
                    if approach < cap:
                        cap, reason = approach, 'planned_signal_stop_approach'
        return cap,reason

    def select_goal(self):
        if self.args.laps and self.current_demand is None:
            return 'TEST_END',0 if self.presentation else self.args.laps
        for demand,row in zip(self.demands[self.stop_index:],self.comparison[self.stop_index:]):
            if demand.required and demand.distance_m-self.progress_m < self.length-80.:
                return demand.station,row['cycle']
        if self.presentation:
            return 'TEST_END',0
        return rolling_horizon(self.progress_m,self.length,self.by_id['S08']['route_distance_m'],self.args.laps)

    def sample_passengers(self, force=False):
        if not force and time.monotonic()-self.last_passenger_sample<.5:
            return
        self.waiting_counts = self.passengers.sample()
        self.last_passenger_sample = time.monotonic()
        for demand in self.demands[self.stop_index:]:
            demand.waiting = self.waiting_counts[demand.station]

    def commands(self):
        start = False
        while True:
            try: command = self.channel.commands.get_nowait()
            except queue.Empty: break
            source = command.get('source','unspecified') if isinstance(command,dict) else 'unspecified'
            expected = command.get('expected_key') if isinstance(command,dict) else None
            action = command.get('action') if isinstance(command,dict) else command
            if action=='start' and self.phase=='READY':
                start=True
            elif action == 'green' and self.args.route_green_priority and self.phase in (
                    'DRIVING', 'DWELLING', 'RESTARTING'):
                self.course_traffic.green_feedback = self.course_traffic.request_green()
            elif action=='bell':
                if self.args.random_bell_seed is not None and source!='random_test':
                    self.event('manual_bell_ignored_during_random_test',source=source)
                    continue
                if self.phase not in ('READY','WAITING_AUTO','DRIVING','DWELLING'):
                    continue
                velocity = speed(self.ego)
                pending = self.demands[self.stop_index:]
                target,outcome=bell_target(pending,self.progress_m,
                                          velocity,dwelling=self.phase=='DWELLING')
                candidate = target or next((d for d in pending if not d.dwell.completed), None)
                remaining = candidate.distance_m-self.progress_m if candidate else None
                if expected and (target is None or target.key!=expected):
                    raise RuntimeError('Random bell could not reach its planned station')
                if target:
                    target.bell=True
                    self.message=f'{target.station} 하차 요청 '+('접수 유지' if outcome=='already_requested' else '접수')
                elif outcome=='too_late':
                    self.message = (f'{candidate.station} 30m 이내 · 하차벨 무시'
                                    if remaining <= MIN_BELL_DISTANCE_M else
                                    f'{candidate.station} 하차벨 무시 · 접수 거리 부족')
                else:self.message='검증 종료 구간 · 새 하차 요청 접수 종료'
                row=dict(outcome=outcome,source=source,station=target.station if target else None,
                         key=target.key if target else None,progress_m=self.progress_m,
                         remaining_m=remaining,
                         ignored_station=candidate.station if outcome=='too_late' else None,
                         speed_mps=velocity,acceptance_distance_m=acceptance_distance(velocity),
                         sim_time=self.get_clock().now().nanoseconds/1e9)
                self.result['bell_events'].append(row)
                self.event('bell_request',**row)
        return start

    def record_status(self, msg):
        self.recorder_status = (msg.data, time.monotonic())

    def ui(self):
        if self.demo_signal_timing and not self.args.cleaning:
            self.demo_signal_timing.check()
        demand=self.current_demand
        velocity=speed(self.ego)
        bell=next((d for d in self.demands[self.stop_index:] if d.bell),None)
        reason=''
        reasons=demand.reasons if demand else []
        label='승차 + 하차' if len(reasons)==2 else '승차' if reasons==['waiting_passengers'] else '하차' if reasons else '요청 없음 · 서행 통과'
        if self.phase=='DWELLING':reason=label+' · 5초 대기'
        elif self.phase=='READY':reason='출발 대기'
        elif self.phase=='WAITING_AUTO':reason='노선 경로 설정 완료 · RViz AUTO 대기'
        elif self.phase=='RESTARTING':reason='승하차 완료 · 재출발 준비'
        elif velocity<.1:
            reason='교통·경로 조건 대기'
            message=self.diagnostic_paths.get('/planning/planning_factors/traffic_light')
            if message:
                stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9
                sim=self.get_clock().now().nanoseconds/1e9
                if 0<=sim-stamp<1 and any(0<=p.distance<25 for f in message.factors for p in f.control_points):
                    reason='신호 대기'
            if self.goal_id=='TEST_END' and self.goal_distance()<15:reason='검증 종료점 정차'
        now=time.monotonic()
        connected=now-self.received.get('odom',0)<2
        if self.phase=='READY':
            # The start button creates the first route. A fresh runtime cannot
            # publish actuation before that route exists; requiring it here
            # locks both the button and route creation indefinitely. Only allow
            # preparation with fresh localization and a stationary STOP state.
            # OperationModeState is latched and published on changes, so its
            # receipt age is not a heartbeat. submit() still
            # checks the trajectory, actuation and AUTO availability afterwards.
            mode=self.last.get('mode')
            connected=bool(connected and mode is not None and mode.mode==OperationModeState.STOP and
                           not mode.is_in_transition and velocity<.05)
        else:
            connected=connected and now-self.actuation_received<2
        info = ''
        if self.args.g29_manual:
            self.intervention_session.publish(String(data='active'))
            text, seen = self.recorder_status
            mode = self.last.get('mode')
            control_mode = {1:'STOP',2:'AUTO',3:'LOCAL',4:'REMOTE'}.get(mode.mode if mode else 0,'?')
            info = '제어  ' + control_mode + '      /      기록기  ' + (text if now-seen < 4 else '응답 대기')
            if self.phase == 'DRIVING' and velocity < .1:
                warning = handover_stop_reason(
                    self.latest_factors.get('path_optimizer'),
                    now - self.factor_received.get('path_optimizer', -math.inf),
                    self.get_clock().now().nanoseconds)
                if warning:
                    reason = warning + (' · 신호 대기' if reason == '신호 대기' else '')
                    if self.manual_active:
                        info = warning + '\n' + info
        green = getattr(self.course_traffic, 'green_feedback', '')
        if not isinstance(green, str):
            green = f'{green.group_id}번 · {green.status}'
        self.channel.publish(phase=self.phase, green_feedback=green,
            message='\n'.join(filter(None, ('G29 수동 운전 · X로 AUTO 복귀 요청' if self.manual_active
                                           else self.message, info))),
            connected=connected,
            requested=bell is not None,bell_target=bell.station if bell else None,
            accepting=demand is not None and self.phase in ('READY','WAITING_AUTO','DRIVING','DWELLING'),
            speed_kmh=velocity*3.6,dwell_s=demand.dwell.remaining_s if demand else 0,
            current_stop=self.current_station,next_stop=demand.station if demand else '검증 종료',
            waiting_passengers=demand.waiting if demand else 0,
            total_waiting_passengers=sum(self.waiting_counts.values()),
            boarded_passengers=self.passengers.boarded if self.passengers else 0,
            service_reason=label,stop_reason=reason,
            lap_number=self.lap_count+1,completed_laps=self.lap_count)

    def process_landmarks(self, rear, velocity, wp):
        while True:
            index=self.next_sequence%len(self.anchors)
            cycle=self.next_sequence//len(self.anchors)
            anchor=self.anchors[index]
            active=self.current_demand
            servicing=active and active.station==anchor['id'] and (active.required or active.dwell.completed)
            margin=2. if index==0 or servicing else -8.
            if self.progress_m<cycle*self.length+anchor['route_distance_m']+margin:break
            self.event('loop_anchor_passed',anchor=anchor['id'],cycle=cycle+1,
                       road=wp.road_id,lane=wp.lane_id,progress_m=self.progress_m)
            if anchor['kind']=='stop':
                self.result['visited_stops'].append(anchor['id'])
                self.pending_station_exits.append(anchor['lanelet_id'])
            if index==0:
                self.lap_count=cycle
                row=dict(lap=cycle,sim_time=self.get_clock().now().nanoseconds/1e9,
                         speed_mps=velocity,mode=self.last['mode'].mode,travel_distance_m=self.travel_m)
                self.result['lap_crossings'].append(row)
                self.result['completed_laps']=cycle
                self.event('lap_completed_through_S01',**row)
                self.urban_merge_policy=CentralUrbanMergePolicy();self.ring_policy=None
            self.next_sequence+=1

    def start_autonomous(self):
        if self.exit_speed_profile:
            # current_max_velocity is published only after a trajectory exists.
            self.until(lambda: 'velocity_limit' in self.last and
                       self.last['velocity_limit'].max_velocity <= self.applied_cap/3.6+.01,
                       10, 'exit approach speed ceiling')
        if not getattr(self.args, 'manual_engage', False):
            return super().start_autonomous()
        self.until(lambda: self.last['mode'].is_autonomous_mode_available, 30, 'AUTO available')
        self.until(lambda: time.monotonic()-self.actuation_received<1, 10, 'actuation')
        self.phase = 'WAITING_AUTO'
        self.event('manual_auto_ready', goal=self.goal_id, cycle=self.goal_cycle)
        while True:
            self.spin(.1)
            self.sample_passengers()
            self.commands()
            # Waiting for the operator is intentional, not a stalled drive.
            self.last_progress_wall = time.monotonic()
            self.observe()
            self.message = 'RViz에서 AUTO를 누르세요 · 정차 후 재출발도 직접 AUTO'
            self.ui()
            mode = self.last['mode']
            if (time.monotonic()-self.received.get('mode', 0) < 2 and
                    mode.mode == OperationModeState.AUTONOMOUS and
                    mode.is_autoware_control_enabled and not mode.is_in_transition):
                break
        self.case_running = True
        self.phase = 'DRIVING'
        self.event('manual_auto_observed', goal=self.goal_id, cycle=self.goal_cycle)

    def prepare_demo_signals(self):
        if getattr(self.args, 'demo_signal_timing', False) and self.demo_signal_timing is None:
            if any(a.id!=self.ego.id for a in self.world.get_actors().filter('vehicle.*')):
                raise RuntimeError('Prepare demo signals before spawning owned traffic')
            self.demo_signal_timing=RouteSignalTimingProfile(
                self.world, self.signal_audit.lines, self.reference, self.length,
                self.result.setdefault('demo_signal_timing', {}),
                event=self.event)
            self.demo_signal_timing.start(self.progress_m)

    def run(self):
        full = getattr(self.args,'s06_comparison',False)
        comparison = full or getattr(self.args, 'r05_comparison', False)
        if comparison:
            base = Path('/tmp/carla-r05-comparison')
            if not (base/'status').exists():
                raise RuntimeError('CARLA comparison bridge unavailable')
            # The bridge runs as aw and cannot signal the root GUI. Validate
            # bridge liveness under its own uid, GUI liveness by heartbeat.
            bridges = [f.parent.name for f in Path('/proc').glob('[0-9]*/cmdline')
                       if b'/opt/carla_overlay/lib/autoware_carla_interface/autoware_carla_interface' in
                       f.read_bytes().split(b'\0')[:2]]
            if len(bridges) != 1:
                raise RuntimeError('Expected one CARLA bridge')
            bridge_pid = bridges[0]
            self.comparison_token = str(time.monotonic_ns())
            self.result.update(unassisted=False, comparison_token=self.comparison_token)
            engaged = False
        if self.exit_speed_profile:
            self.result.update(speed_cap_kmh=self.args.speed_kmh,
                               planning_speed_profile=dict(source='autoware', scenario_limits=True))
            self.result['junction_approach_policy']['applied'] = True
        elif self.planner_managed_speed:
            self.result.update(speed_cap_kmh=None, zone_speed_caps_kmh=None, slow_pass_cap_kmh=None,
                               planning_speed_profile=dict(source='autoware', scenario_limits=False))
            self.result['junction_approach_policy']['applied'] = False
        else:
            self.planning_speed_profile = PlanningSpeedProfile(self)
            self.planning_speed_profile.activate()
        self.maneuver_profile = StationManeuverProfile(self)
        self.initialise(before_traffic=self.maneuver_profile.activate)
        if self.exit_speed_profile:
            # Use the existing velocity-limit publisher and its cleanup sender.
            # The planner can still choose any lower speed or require a stop.
            rear = self.rear_pose()
            self.limit_sent = True
            self.update_speed_limit(self.wmap.get_waypoint(rear), rear)
        self.prepare_demo_signals()
        self.passengers=WaitingPassengers(self.world,self.course,self.waiting_counts,self.event)
        shelters = place_bus_shelters(self.world, self.passengers.placements.values())
        self.result['stop_shelters'] = shelters
        self.event('stop_shelters_ready', count=len(shelters))
        self.result['passengers']=self.passengers.records
        self.passengers.spawn();self.sample_passengers(force=True)
        if getattr(self.args, 'crossing_walkers', False):
            from carla_bus_crossing_walkers import CrossingWalkers
            inventory=json.loads(self.args.route.with_name('town05_bus_crosswalks.json').read_text())
            self.crossing_walkers=CrossingWalkers(self,inventory,self.args.traffic_seed)
            self.crossing_walkers.spawn()
        self.phase='READY';self.message=''
        self.event('demand_comparison_plan',seed=self.args.random_bell_seed,plan=self.comparison)
        if self.args.bell:self.channel.commands.put('bell')
        if self.args.auto_start:self.channel.commands.put('start')
        while True:
            if getattr(self.args, 'manual_engage', False):
                # Control output requires a route on a freshly started runtime.
                # start_autonomous checks it after submit has prepared that route.
                self.until(lambda: time.monotonic()-self.received.get('odom', 0)<1,
                           10, 'fresh localization')
                break
            self.spin(.1);self.sample_passengers();start=self.commands();self.ui()
            if start:break
        if getattr(self.args, 'shared_exit', False):
            signal = next(light for light in self.world.get_actors().filter('traffic.traffic_light*')
                          if str(light.get_opendrive_id()) == '2432')
            self.phase = 'STARTING'
            self.message = '출발 요청 접수 · 다음 적색 신호 시작까지 대기 중'
            self.ui()
            self.until(lambda: str(signal.get_state()) == 'Red' and signal.get_elapsed_time() < 4.,
                       150, 'natural red at R05')
            self.message = '적색 주기 시작 · 경로 생성 및 AUTO 연결 중'
            self.course_traffic.predeparture_queue.clear()
            self.event('shared_exit_trial_start', signal='2432', state='Red')
        # A fresh runtime does not produce control/actuation until its first
        # route exists. Localization is required to construct that route;
        # start_autonomous still requires fresh actuation before engaging, and
        # observe keeps the same freshness checks throughout the drive.
        if time.monotonic()-self.received.get('odom',0)>1:
            raise RuntimeError('Cannot prepare departure route with stale localization')
        self.phase='DRIVING'
        self.goal_id,self.goal_cycle=self.select_goal()
        if full:
            if not (base/'tracker.py').exists():
                raise RuntimeError('Missing S06 simulation controller')
            self.result.update(controller='CARLA service comparison',autoware_validation=False)
            self.submit(self.future_anchors('S06',0))
        else:
            self.submit(self.future_anchors(self.goal_id,self.goal_cycle))
        started=time.monotonic();terminal_since=None;blocked_since=None
        while time.monotonic()-started<self.args.duration:
            sim,rear,velocity,wp=self.observe()
            if comparison:
                mode = self.last['mode'].mode
                if self.args.interrupted or mode == OperationModeState.LOCAL or (
                        engaged and mode != OperationModeState.AUTONOMOUS):
                    (base/'active').unlink(missing_ok=True)
                    comparison = False
                elif mode == OperationModeState.AUTONOMOUS:
                    token = self.comparison_token
                    temp = base/'active.tmp'
                    extra = ''
                    if full:
                        goal = self.select_goal()[0]
                        if goal not in self.goals:
                            raise RuntimeError('Missing service destination')
                        extra = ' '+goal+''.join(' '+str(r['actor'].id) for r in self.crossing_walkers.rows)
                    temp.write_text(f'{bridge_pid} {self.ego.id} {self.world_id} {token} {time.monotonic()}{extra}')
                    temp.replace(base/'active')
                    state = (base/'status').read_text().strip()
                    self.result['samples'][-1]['comparison_state'] = state
                    if state == 'comparison':
                        engaged = True
                        if not full:
                            self.commands()
                            self.ui()
                            continue
                    if engaged and state in ('complete','interrupted','cancelled'):
                        self.result.update(success=False, result='r05_comparison_'+state, unassisted=False)
                        self.event('comparison_end', state=state)
                        return
            if self.args.g29_manual:
                local = self.last['mode'].mode == OperationModeState.LOCAL
                if local != self.manual_active:
                    self.manual_active = local
                    self.result.setdefault('driver_transitions', []).append(dict(
                        local=local, sim_time=sim, progress_m=self.progress_m))
                    self.result['unassisted'] = False
                    self.event('driver_mode_changed', local=local, progress_m=self.progress_m)
                if local:
                    self.last_progress_wall = time.monotonic()
                    self.commands()
                    self.ui()
                    continue
            self.sample_passengers();self.process_landmarks(rear,velocity,wp)
            current=self.current_demand
            if current and self.progress_m>current.distance_m+8.:
                if current.required:raise RuntimeError('Passed a requested station without service: '+current.key)
                row=dict(key=current.key,station=current.station,served=current.dwell.completed,
                         progress_m=self.progress_m,speed_mps=velocity,waiting=current.waiting)
                self.result['station_passes'].append(row)
                self.event('demand_station_pass',**row)
                self.current_station=current.station
                self.stop_index+=1;current=self.current_demand
            if current:
                self.station=self.goals[current.station];self.policy=current.dwell
            for row in self.comparison:
                if row['bell'] and row['key'] not in self.injected_requests and self.progress_m>=row['trigger_progress_m']:
                    self.channel.commands.put(dict(action='bell',source='random_test',expected_key=row['key']))
                    self.injected_requests.add(row['key'])
                    self.event('random_bell_pressed',station=row['station'],key=row['key'],progress_m=self.progress_m)
            self.commands()
            desired=self.select_goal()
            if desired!=(self.goal_id,self.goal_cycle):
                if full:
                    self.goal_id,self.goal_cycle=desired
                    changed=True
                else:
                    changed=self.handoff(*desired)
                desired_remaining=desired[1]*self.length+self.goal_anchor(desired[0])['route_distance_m']-self.progress_m
                if not changed and ((current and current.required and current.distance_m-self.progress_m<20.) or
                                    self.goal_distance()<25. or desired_remaining<25.):
                    raise RuntimeError('Could not safely change route before station deadline')
            if current and current.required and (self.goal_id,self.goal_cycle)==(current.station,self.comparison[self.stop_index]['cycle']):
                current.commit()
            self.update_ring_policy(wp,rear)
            if not self.planner_managed_speed:
                self.update_speed_limit(wp,rear)
                if velocity>min(self.args.speed_kmh,50 if wp.road_id in (36,37) else 30)/3.6+.5:
                    raise RuntimeError('Road-zone speed cap exceeded')
                for d in self.demands[max(0,self.stop_index-1):self.stop_index+1]:
                    if (abs(d.distance_m-self.progress_m)<10 and
                            velocity>min(self.args.speed_kmh,getattr(self.args,'station_slow_kmh',10.))/3.6+.5):
                        raise RuntimeError('Station slow approach/pass speed exceeded')
            self.update_station_exit(self.future_anchors(self.goal_id,self.goal_cycle))
            if current and current.required and current.dwell.committed:
                longitudinal,lateral=self.station_errors(rear)
                correct=(wp.road_id==self.station['road_id'] and wp.lane_id==self.station['lane_id'] and
                         abs(current.distance_m-self.progress_m)<5)
                complete=current.dwell.observe(sim,velocity,longitudinal,lateral,correct)
                self.phase='DWELLING' if current.dwell.stopped_since is not None else 'DRIVING'
                if self.phase=='DWELLING':
                    self.message=current.station+' 승하차 대기'
                if complete:
                    reasons=current.reasons
                    boarded=self.passengers.board(current.station)
                    event=dict(key=current.key,station=current.station,reasons=reasons,boarded=boarded,
                               sim_time=sim,hold_sim_s=sim-current.dwell.stopped_since,
                               longitudinal_error_m=longitudinal,lateral_error_m=lateral,
                               speed_mps=velocity,road=wp.road_id,lane=wp.lane_id)
                    current.complete();self.sample_passengers(force=True)
                    self.result['service_events'].append(event);self.event('service_completed',**event)
                    if getattr(self.args, 'finish_at_s06', False) and current.station == 'S06':
                        if getattr(self.args, 'two_ring_incidents', False):
                            self.incident.verify_maneuvers(self.result['samples'])
                        self.result.update(success=True, result='s06_carla_comparison_dwell' if full else 's06_arrival_and_dwell',
                            travel_distance_m=self.travel_m, service_completed=True,
                            boarded_passengers=self.passengers.boarded)
                        self.event('s06_arrival_and_dwell', progress_m=self.progress_m)
                        return
                    self.phase='RESTARTING';self.message=current.station+' 승하차 완료 · 재출발'
                    self.ui()
                    next_goal = self.select_goal()
                    mode = self.last['mode']
                    if full:
                        self.goal_id,self.goal_cycle=next_goal
                    elif (mode.mode == OperationModeState.AUTONOMOUS and
                            mode.is_autoware_control_enabled and not mode.is_in_transition and
                            self.handoff(*next_goal)):
                        self.event('service_continued_in_auto', station=current.station)
                    else:
                        # Autoware can declare ARRIVED during the five-second dwell.
                        # A completed route then needs a fresh departure and its readiness checks.
                        self.stop()
                        self.call(self.clear_client, ClearRoute.Request(), 'clear_service_route')
                        self.observe()
                        self.goal_id, self.goal_cycle = next_goal
                        self.submit(self.future_anchors(*next_goal))
                    self.restart_origin=rear;self.result['restart_verified']=False
                    self.service_restart_key=current.key;self.phase='DRIVING'
            if self.service_restart_key and self.result['restart_verified']:
                self.result['restart_events'].append(dict(key=self.service_restart_key,sim_time=sim))
                self.service_restart_key=None
            if self.goal_id=='TEST_END':
                p=self.pose(self.end_anchor).position
                error=rear.distance(carla.Location(p.x,-p.y,p.z))
                if error<1.5 and velocity<.05:
                    terminal_since=sim if terminal_since is None else terminal_since
                    if sim-terminal_since>=5:
                        if self.presentation:
                            exit_anchor = self.by_id['R06']
                            if (wp.road_id != exit_anchor['road_id'] or
                                    wp.lane_id != exit_anchor['lane_id'] or
                                    self.progress_m < exit_anchor['route_distance_m']):
                                raise RuntimeError('Bus stopped before crossing the R06 exit in its designated lane')
                        if self.lap_count!=self.result['requested_laps'] or self.current_demand or self.service_restart_key:
                            raise RuntimeError('Demand validation ended before all stations/restarts were checked')
                        passes={r['key']:r for r in self.result['station_passes']}
                        for row in self.comparison:
                            expected=bool(row['expected_waiting'] or row['bell'])
                            if self.args.random_bell_seed is not None and passes[row['key']]['served']!=expected:
                                raise RuntimeError('Actual station service differs from demand plan')
                        if self.incident:
                            ring_rows = [s for s in self.result['samples'] if 'native_s' in s]
                            self.incident.verify_maneuvers(ring_rows)
                        crossing=getattr(self,'crossing_walkers',None)
                        if crossing:
                            crossing.validate_completion(self.args.laps)
                        self.result.update(success=True,result='presentation_to_R06_completed' if self.presentation else 'demand_service_validation_completed',
                            travel_distance_m=self.travel_m,service_completed=bool(self.result['service_events']),
                            bell_pending=self.bell_pending(),boarded_passengers=self.passengers.boarded)
                        self.event('validation_end_stop',completed_laps=self.lap_count,goal_error_m=error)
                        return
                else:terminal_since=None
            mode=self.last['mode'].mode
            if mode!=OperationModeState.AUTONOMOUS and not (mode==OperationModeState.STOP and
                    (self.phase=='DWELLING' or terminal_since is not None)):
                raise RuntimeError('Left AUTO outside service or validation-end stop')
            control=self.ego.get_control()
            if velocity<.1 and control.throttle>.4 and control.brake<.05:
                blocked_since=blocked_since or time.monotonic()
                if time.monotonic()-blocked_since>12:raise RuntimeError('Drive torque blocked for 12 seconds')
            else:blocked_since=None
            self.ui()
        raise RuntimeError('Demand service validation timed out')

    def cleanup(self):
        if hasattr(self, 'comparison_token'):
            base = Path('/tmp/carla-r05-comparison')
            (base/'active').unlink(missing_ok=True)
            trace = base/(self.comparison_token+'.jsonl')
            if trace.exists():
                frames = self.result['carla_comparison_frames'] = []
                for line in trace.read_text().splitlines():
                    try:
                        frames.append(json.loads(line))
                    except ValueError:
                        self.result['partial_trace'] = True
        crossing=getattr(self,'crossing_walkers',None)
        if crossing:
            crossing.enabled=False
        try:
            super().cleanup()
        finally:
            if crossing:
                crossing.cleanup()
            try:
                if self.passengers:
                    self.passengers.cleanup()
                    self.result['cleanup']['waiting_passengers_removed']=True
            finally:
                try:
                    try:
                        if self.demo_signal_timing:
                            self.demo_signal_timing.restore()
                    finally:
                        if self.maneuver_profile:
                            self.maneuver_profile.restore()
                finally:
                    if self.planning_speed_profile:
                        self.planning_speed_profile.restore()
