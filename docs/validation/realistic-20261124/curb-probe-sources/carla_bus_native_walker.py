"""Owned pedestrian locomotion; no vehicle controls, world ticks or teleports.

The scenario supplies release permission and surveyed sidewalk goals. Native
navigation is enabled only after a physical sidewalk approach. CARLA disables
walker collision on controller.start(), so restore it before any road release.
"""
import math
import threading

import carla
from shapely.geometry import Point


class NativeCrossingMotion:
    def __init__(self, actor, controller, path, goal, corridor, speed,
                 *, apply_control, departure_distance=0., departure_sign=1., event=None, is_sidewalk=None, physical_road=False, departure_anchor=None):
        if not math.isfinite(speed) or not 0 < speed <= 2:
            raise ValueError('Invalid pedestrian speed')
        if not math.isfinite(departure_distance) or departure_distance < 0 or departure_sign not in (-1, 1):
            raise ValueError('Invalid sidewalk departure')
        if not corridor.is_valid or corridor.is_empty:
            raise ValueError('Invalid crossing corridor')
        if any(not math.isfinite(v) for p in [*path, goal, *([departure_anchor] if departure_anchor is not None else [])] for v in (p.x, p.y, p.z)):
            raise ValueError('Invalid crossing coordinates')
        # Use a batch RPC callback: Walker.apply_control caches the previous
        # command and may suppress zero after native navigation has moved it.
        self.apply_control = apply_control
        self.actor = actor
        self.controller = controller
        self.path = path
        self.goal = goal
        self.corridor = corridor
        self.speed = speed
        self.departure_anchor = departure_anchor
        self.departure_distance = departure_distance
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

    def transition(self, state, now):
        self.state = state
        self.since = now
        self.event(state, sim_time=now)

    def start_approach(self, now):
        if self.state != 'staging':
            raise RuntimeError('Approach already started')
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

    def update(self, now, *, release=False):
        if not math.isfinite(now):
            raise ValueError('Invalid simulation timestamp')
        pos = self.actor.get_location()
        xyz = (pos.x, pos.y, pos.z)
        if self.previous:
            previous_time, previous_xyz = self.previous
            dt = now-previous_time
            if dt < 0 or math.dist(xyz, previous_xyz) > self.speed*dt+.1:
                raise RuntimeError('Discontinuous pedestrian motion')
        self.previous = (now, xyz)
        dx, dy = self.direction
        progress = (pos.x-self.path[0].x)*dx+(pos.y-self.path[0].y)*dy
        if 0 < progress < self.length and self.corridor.distance(Point(pos.x, pos.y)) > .1:
            # Curb endpoints can extend beyond a trapezoidal painted polygon.
            # Only surveyed sidewalk evidence permits an off-paint approach.
            if self.is_sidewalk is None or not self.is_sidewalk(pos):
                raise RuntimeError('Pedestrian left the painted crossing')

        if self.state in ('staging', 'finished'):
            # A final native command can arrive after the stop RPC. Maintain
            # the owned physical idle command while this actor waits.
            self.apply_control(carla.WalkerControl(speed=0.))
        if self.state == 'approaching':
            vx, vy = self.path[0].x-pos.x, self.path[0].y-pos.y
            distance = math.hypot(vx, vy)
            if distance <= .5:
                self.apply_control(carla.WalkerControl(speed=0.))
                if not self.physical_road:
                    self.controller.start()
                    self.active = True
                    self.controller.set_max_speed(0.)
                    self.actor.set_collisions(True)
                self.transition('preparing', now)
            else:
                if now-self.since > 20:
                    raise RuntimeError('Physical sidewalk approach timed out')
                self.apply_control(carla.WalkerControl(
                    direction=carla.Vector3D(vx/distance, vy/distance, 0), speed=self.speed))
        if self.state == 'preparing' and now-self.since >= .3:
            self.transition('ready', now)
        if self.state == 'ready' and release:
            # Held agents can acquire a random fallback target. Always restore
            # the scenario's owned goal at the instant release is permitted.
            if not self.physical_road:
                self.controller.go_to_location(self.goal)
                self.controller.set_max_speed(self.speed)
            self.transition('crossing', now)
        if self.state == 'crossing':
            if self.physical_road and not self.active:
                if progress < self.length-.8:
                    vx,vy=self.path[1].x-pos.x,self.path[1].y-pos.y
                    distance=math.hypot(vx,vy)
                    self.apply_control(carla.WalkerControl(direction=carla.Vector3D(vx/distance,vy/distance,0),speed=self.speed))
                else:
                    self.apply_control(carla.WalkerControl(speed=0.))
                    self.controller.start()
                    self.active=True
                    self.actor.set_collisions(True)
                    self.controller.go_to_location(self.goal)
                    self.controller.set_max_speed(self.speed)
            margin = math.hypot(self.actor.bounding_box.extent.x,
                                self.actor.bounding_box.extent.y)
            margin += 1.2 if self.departure_distance else .5
            # A surveyed endpoint is not a straight curb boundary. At a
            # diagonal exit, verify the actual whole body on the destination
            # sidewalk instead of waiting for an unreachable projected margin.
            body_on_exit = (self.physical_road and self.active and
                progress >= self.length-1. and self.is_sidewalk is not None and
                all(self.is_sidewalk(p) for p in self.actor.bounding_box.get_world_vertices(self.actor.get_transform())))
            if body_on_exit or progress-self.length >= margin:
                self.event('road_cleared', sim_time=now)
                if self.departure_distance:
                    distance = self.departure_distance*self.departure_sign
                    anchor=self.departure_anchor or pos
                    self.departure_goal = carla.Location(
                        anchor.x-dy*distance, anchor.y+dx*distance, self.goal.z)
                    self.controller.go_to_location(self.departure_goal)
                    self.transition('leaving', now)
                else:
                    self.stop()
                    self.transition('finished', now)
            elif now-self.since > 60:
                raise RuntimeError('Native crossing timed out')
        if self.state == 'leaving':
            distance = math.hypot(self.departure_goal.x-pos.x, self.departure_goal.y-pos.y)
            if distance < 1.35:
                self.stop()
                self.transition('finished', now)
            elif now-self.since > 20:
                raise RuntimeError('Sidewalk departure timed out')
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
