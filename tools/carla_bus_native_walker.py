"""Owned pedestrian locomotion; no vehicle controls, world ticks or teleports.

The scenario supplies release permission and surveyed sidewalk goals. Native
navigation is enabled only after a physical sidewalk approach. CARLA disables
walker collision on controller.start(), so restore it before any road release.
"""
import math
import threading

import carla
from shapely.geometry import MultiPoint, Point


class NativeCrossingMotion:
    def __init__(self, actor, controller, path, goal, corridor, speed,
                 *, apply_control, road_speed=None, departure_distance=0., departure_sign=1., event=None, is_sidewalk=None, physical_road=False, departure_anchor=None, approach_target=None, departure_distance_provider=None, departure_clearance=1.2, curb_arrival_distance=.5, approach_waypoints=(), turn_on_sidewalk_entry=False, clear_marked_exit=False, select_sidewalk_exit=None):
        if not math.isfinite(speed) or not 0 < speed <= 2:
            raise ValueError('Invalid pedestrian speed')
        if not math.isfinite(departure_distance) or departure_distance < 0 or departure_sign not in (-1, 1):
            raise ValueError('Invalid sidewalk departure')
        if not corridor.is_valid or corridor.is_empty:
            raise ValueError('Invalid crossing corridor')
        if any(not math.isfinite(v) for p in [*path, *approach_waypoints, goal, *([departure_anchor] if departure_anchor is not None else []), *([approach_target] if approach_target is not None else [])] for v in (p.x, p.y, p.z)):
            raise ValueError('Invalid crossing coordinates')
        # Use a batch RPC callback: Walker.apply_control caches the previous
        # command and may suppress zero after native navigation has moved it.
        self.apply_control = apply_control
        self.actor = actor
        self.controller = controller
        self.path = path
        self.approach_waypoints = list(approach_waypoints)
        self.approach_target = approach_target or path[0]
        self.goal = goal
        self.corridor = corridor
        self.speed = speed
        self.road_speed = speed if road_speed is None else road_speed
        if not math.isfinite(self.road_speed) or not 0 < self.road_speed <= 4.:
            raise ValueError('Invalid road crossing speed')
        self.turn_on_sidewalk_entry = turn_on_sidewalk_entry
        self.clear_marked_exit = clear_marked_exit
        self.select_sidewalk_exit = select_sidewalk_exit
        self.curb_exit_goal = None
        self.departure_anchor = departure_anchor
        self.departure_distance = departure_distance
        self.departure_distance_provider = departure_distance_provider
        if not math.isfinite(departure_clearance) or departure_clearance < 1.2:
            raise ValueError('Invalid full-body departure clearance')
        self.departure_clearance = departure_clearance
        if not math.isfinite(curb_arrival_distance) or not 0 < curb_arrival_distance <= .5:
            raise ValueError('Invalid curb arrival distance')
        self.curb_arrival_distance = curb_arrival_distance
        self.departure_sign = departure_sign
        self.is_sidewalk = is_sidewalk
        self.event = event or (lambda *args, **kwargs: None)
        dx, dy = path[1].x-path[0].x, path[1].y-path[0].y
        self.length = math.hypot(dx, dy)
        if not math.isfinite(self.length) or self.length < 1:
            raise ValueError('Invalid crossing endpoints')
        self.direction = (dx/self.length, dy/self.length)
        self.physical_road = physical_road
        self.state = 'staging'
        self.active = False
        self.previous = None
        self.last_owned_goal_refresh = -math.inf

    def transition(self, state, now):
        self.state = state
        self.since = now
        self.event(state, sim_time=now)

    def start_approach(self, now):
        if self.state != 'staging':
            raise RuntimeError('Approach already started')
        self.transition('approaching', now)

    def start_curb_approach(self, now):
        """Advance a prepared sidewalk queue without invoking road navigation."""
        if self.state != 'ready' or self.active:
            raise RuntimeError('Queue advance requires an inactive ready pedestrian')
        self.approach_target = self.path[0]
        self.transition('approaching', now)

    def stop(self):
        """Leave the same pedestrian in place with physical collision enabled."""
        if self.active:
            self.controller.set_max_speed(0.)
            self.controller.stop()
            self.active = False
            self.actor.set_simulate_physics(True)
            self.actor.set_collisions(True)
        self.apply_control(carla.WalkerControl(speed=0.))

    def update(self, now, *, release=False, snapshot_state=None):
        if not math.isfinite(now):
            raise ValueError('Invalid simulation timestamp')
        # Pair the position with the timestamp of the same simulator snapshot.
        # Live actor reads may advance while geometry/RPC work is in progress.
        observed_transform = (snapshot_state.get_transform() if snapshot_state is not None
                              else self.actor.get_transform())
        pos = observed_transform.location
        xyz = (pos.x, pos.y, pos.z)
        if self.previous:
            previous_time, previous_xyz = self.previous
            dt = now-previous_time
            if dt < 0 or math.dist(xyz, previous_xyz) > max(self.speed, self.road_speed)*dt+.1:
                raise RuntimeError(f'Discontinuous pedestrian motion: dt={dt:.9f}, '
                                   f'distance={math.dist(xyz, previous_xyz):.6f}, '
                                   f'limit={max(self.speed, self.road_speed)*dt+.1:.6f}, previous={previous_xyz}, current={xyz}')
        self.previous = (now, xyz)
        dx, dy = self.direction
        progress = (pos.x-self.path[0].x)*dx+(pos.y-self.path[0].y)*dy
        check_crossing_surface = (0 < progress < self.length or
            (self.state == 'crossing' and self.is_sidewalk is not None))
        if check_crossing_surface and self.corridor.distance(Point(pos.x, pos.y)) > .1:
            # Curb endpoints can extend beyond a trapezoidal painted polygon.
            # Only surveyed sidewalk evidence permits an off-paint approach.
            if self.is_sidewalk is None or not self.is_sidewalk(pos):
                raise RuntimeError('Pedestrian left the painted crossing')

        if self.state in ('staging', 'finished'):
            # A final native command can arrive after the stop RPC. Maintain
            # the owned physical idle command while this actor waits.
            self.apply_control(carla.WalkerControl(speed=0.))
        if self.state == 'approaching':
            target = self.approach_waypoints[0] if self.approach_waypoints else self.approach_target
            if self.approach_waypoints and math.hypot(target.x-pos.x, target.y-pos.y) <= .1:
                self.approach_waypoints.pop(0)
                target = self.approach_waypoints[0] if self.approach_waypoints else self.approach_target
                self.since = now
            vx, vy = target.x-pos.x, target.y-pos.y
            distance = math.hypot(vx, vy)
            curb_target=math.hypot(self.approach_target.x-self.path[0].x,
                                   self.approach_target.y-self.path[0].y)<1e-6
            if not self.approach_waypoints and distance <= (self.curb_arrival_distance if curb_target else .5):
                self.apply_control(carla.WalkerControl(speed=0.))
                self.transition('preparing', now)
            else:
                if now-self.since > 20:
                    raise RuntimeError('Physical sidewalk approach timed out')
                self.apply_control(carla.WalkerControl(
                    direction=carla.Vector3D(vx/distance, vy/distance, 0), speed=self.speed))
        if self.state == 'preparing' and now-self.since >= .3:
            self.transition('ready', now)
        if self.state == 'ready' and release:
            if math.hypot(pos.x-self.path[0].x,pos.y-self.path[0].y) > self.curb_arrival_distance:
                self.start_curb_approach(now)
                return self.state
            # Held agents can acquire a random fallback target. Always restore
            # the scenario's owned goal at the instant release is permitted.
            if not self.physical_road:
                # Do not leave an AI route running at zero speed during the
                # sidewalk wait: native route completion can choose a random
                # successor destination. Activate only for this owned crossing.
                self.controller.start()
                self.active = True
                self.controller.set_max_speed(0.)
                self.actor.set_collisions(True)
                self.controller.go_to_location(self.goal)
                self.controller.set_max_speed(self.road_speed)
                self.last_owned_goal_refresh = now
            self.transition('crossing', now)
        if self.state == 'crossing':
            if not self.physical_road and now-self.last_owned_goal_refresh >= 1.:
                # CARLA can replace a stalled/completed route with a random
                # destination. Keep this scenario's surveyed destination owned
                # until full-body completion. Native avoidance and collision
                # remain active; no actor pose or physical velocity is changed.
                self.controller.go_to_location(self.goal)
                self.last_owned_goal_refresh = now
                self.event('owned_goal_refreshed', sim_time=now)
            if self.physical_road:
                # Keep physical locomotion through the surveyed exit. At the
                # west curb of crossing55, handing over to native navigation
                # reversed a correctly crossing pedestrian toward the far road.
                # No physics/collision disabling, repositioning or goal change.
                if self.active:
                    self.stop()
                target = self.curb_exit_goal or self.goal
                vx,vy=target.x-pos.x,target.y-pos.y
                distance=math.hypot(vx,vy)
                if distance > .05:
                    self.apply_control(carla.WalkerControl(
                        direction=carla.Vector3D(vx/distance,vy/distance,0),speed=self.road_speed))
                else:
                    self.apply_control(carla.WalkerControl(speed=0.))
            margin = math.hypot(self.actor.bounding_box.extent.x,
                                self.actor.bounding_box.extent.y)
            margin += self.departure_clearance if self.departure_distance else .5
            # A surveyed endpoint is not a straight curb boundary. At a
            # diagonal exit, verify the actual whole body on the destination
            # sidewalk instead of waiting for an unreachable projected margin.
            # On an oblique pavement the physical kerb can precede the
            # surveyed centreline endpoint. Require the destination half and
            # every body corner on sidewalk; the paint test below is separate.
            destination_progress = self.length * 0.5 if self.clear_marked_exit else self.length - 1.0
            body_on_exit = (self.physical_road and
                progress >= destination_progress and self.is_sidewalk is not None and
                all(self.is_sidewalk(p) for p in self.actor.bounding_box.get_world_vertices(observed_transform)))
            if body_on_exit and self.clear_marked_exit:
                # Native sidewalk labels and the painted crossing can overlap at an
                # oblique curb. Continue to the already surveyed sidewalk goal.
                vertices = self.actor.bounding_box.get_world_vertices(observed_transform)
                body = MultiPoint([(v.x, v.y) for v in vertices]).convex_hull
                if self.curb_exit_goal is None and self.select_sidewalk_exit:
                    self.curb_exit_goal = self.select_sidewalk_exit(pos, self.direction, self.corridor)
                body_on_exit = body.disjoint(self.corridor)
            if self.departure_distance and not self.turn_on_sidewalk_entry:
                # A group turns along the surveyed sidewalk strip. Keep walking
                # toward the exit until it reaches that strip, not merely the
                # first sidewalk-labelled curb points. Turning earlier at61
                # made a trailing physical walker slide along the slanted curb.
                body_on_exit = body_on_exit and progress-self.length >= margin
            exit_clear = (body_on_exit if self.physical_road and self.is_sidewalk is not None
                          else progress-self.length >= margin)
            if exit_clear:
                self.event('road_cleared', sim_time=now)
                if self.departure_distance:
                    departure_distance=(self.departure_distance_provider() if
                        self.departure_distance_provider is not None else self.departure_distance)
                    if not math.isfinite(departure_distance) or departure_distance <= 0:
                        raise RuntimeError('Invalid departure distance')
                    distance = departure_distance*self.departure_sign
                    anchor=self.departure_anchor or pos
                    self.departure_goal = carla.Location(
                        anchor.x-dy*distance, anchor.y+dx*distance, self.goal.z)
                    inward=(anchor.x-pos.x)*dx+(anchor.y-pos.y)*dy
                    self.departure_via=pos+carla.Location(x=dx*inward,y=dy*inward)
                    # Native navigation can detour back onto the road around
                    # other stopped group members. Once the whole body has
                    # cleared the curb, use the surveyed straight sidewalk
                    # segment with physical pedestrian motion instead.
                    if self.is_sidewalk is not None:
                        for start,end in ((pos,self.departure_via),(self.departure_via,self.departure_goal)):
                            for i in range(21):
                                point=start*(1-i/20)+end*(i/20)
                                if not self.is_sidewalk(point):
                                    raise RuntimeError('Departure segment is not sidewalk')
                    self.stop()
                    self.transition('leaving', now)
                elif self.clear_marked_exit:
                    # Record road exit when the last corner clears the paint.
                    # Keep the pedestrian walking to a distinct parking position.
                    self.departure_via = None
                    self.departure_goal = self.curb_exit_goal or self.goal
                    self.transition('leaving', now)
                else:
                    self.stop()
                    self.transition('finished', now)
            elif now-self.since > 60:
                raise RuntimeError('Native crossing timed out')
        if self.state == 'leaving':
            via=self.departure_via
            if via is not None and math.hypot(via.x-pos.x,via.y-pos.y)<.2:
                self.departure_via=None
            target=self.departure_via or self.departure_goal
            distance = math.hypot(target.x-pos.x, target.y-pos.y)
            parked = self.departure_via is None and distance < 1.35
            if self.clear_marked_exit:
                vertices = self.actor.bounding_box.get_world_vertices(observed_transform)
                body = MultiPoint([(v.x, v.y) for v in vertices]).convex_hull
                parked = body.distance(self.corridor) >= 0.5
                if not parked and distance < 0.05:
                    raise RuntimeError('Surveyed sidewalk goal does not clear marked crossing')
            if parked:
                self.stop()
                self.transition('finished', now)
            elif now-self.since > 20:
                raise RuntimeError('Sidewalk departure timed out')
            else:
                if self.is_sidewalk is not None and not all(
                    self.is_sidewalk(p) for p in self.actor.bounding_box.get_world_vertices(
                        observed_transform)):
                    raise RuntimeError('Departure body left sidewalk')
                self.apply_control(carla.WalkerControl(direction=carla.Vector3D(
                    (target.x-pos.x)/distance,
                    (target.y-pos.y)/distance,0),speed=self.speed))
        return self.state


class NativeWalkerPump:
    """Advance this client's pedestrian navigation while observing bridge ticks.

    CARLA updates client-owned navigation in wait_for_tick, not get_snapshot.
    This world must belong to a dedicated client: another wait_for_tick on the
    same client could update navigation twice in one simulator frame.
    """
    def __init__(self, world, report):
        self.world=world
        self.report=report
        self.stop_requested=threading.Event()
        self.error=None
        self.thread=threading.Thread(target=self.run,name='crossing-navigation',daemon=True)

    def start(self):
        self.thread.start()

    def run(self):
        try:
            while not self.stop_requested.is_set():
                snapshot=self.world.wait_for_tick(5.)
                previous=self.report.get('last_frame')
                if previous is not None:
                    self.report['missed_frames']=self.report.get('missed_frames',0)+max(0,snapshot.frame-previous-1)
                    if snapshot.frame<=previous:raise RuntimeError('Non-increasing pedestrian navigation frame')
                self.report['observed_frames']=self.report.get('observed_frames',0)+1
                self.report['last_frame']=snapshot.frame
                self.report['last_native_time']=snapshot.timestamp.elapsed_seconds
        except Exception as error:
            if not self.stop_requested.is_set():
                self.error=str(error)
                self.report['error']=self.error

    def check(self):
        if self.error or not self.thread.is_alive():
            raise RuntimeError('Pedestrian navigation pump failed: '+str(self.error))

    def stop(self):
        self.stop_requested.set()
        self.thread.join(6.)
        if self.thread.is_alive():raise RuntimeError('Pedestrian navigation pump did not stop')
