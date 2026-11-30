"""Owned pedestrian locomotion; no vehicle controls, world ticks or teleports.

The scenario supplies release permission and surveyed sidewalk goals. Native
navigation is enabled only after a physical sidewalk approach. CARLA disables
walker collision on controller.start(), so restore it before any road release.
"""
import math

import carla
from shapely.geometry import Point


class NativeCrossingMotion:
    def __init__(self, actor, controller, path, goal, corridor, speed,
                 *, apply_control, departure_distance=0., departure_sign=1., event=None, is_sidewalk=None, guided_crossing=False):
        if not math.isfinite(speed) or not 0 < speed <= 2:
            raise ValueError('Invalid pedestrian speed')
        if not math.isfinite(departure_distance) or departure_distance < 0 or departure_sign not in (-1, 1):
            raise ValueError('Invalid sidewalk departure')
        if not corridor.is_valid or corridor.is_empty:
            raise ValueError('Invalid crossing corridor')
        if any(not math.isfinite(v) for p in [*path, goal] for v in (p.x, p.y, p.z)):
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
        self.departure_distance = departure_distance
        self.departure_sign = departure_sign
        self.is_sidewalk = is_sidewalk
        self.event = event or (lambda *args, **kwargs: None)
        dx, dy = path[1].x-path[0].x, path[1].y-path[0].y
        self.length = math.hypot(dx, dy)
        if not math.isfinite(self.length) or self.length < 1:
            raise ValueError('Invalid crossing endpoints')
        self.direction = (dx/self.length, dy/self.length)
        self.targets = []
        if guided_crossing:
            dx,dy=self.direction
            for distance in range(3, int(self.length), 3):
                self.targets.append(carla.Location(path[0].x+dx*distance,path[0].y+dy*distance,goal.z))
        self.targets.append(goal)
        self.target_index = 0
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
            self.controller.go_to_location(self.targets[self.target_index])
            self.controller.set_max_speed(self.speed)
            self.transition('crossing', now)
        if self.state == 'crossing':
            target=self.targets[self.target_index]
            if self.target_index+1<len(self.targets) and math.hypot(target.x-pos.x,target.y-pos.y)<1.35:
                self.target_index+=1
                self.controller.go_to_location(self.targets[self.target_index])
            margin = math.hypot(self.actor.bounding_box.extent.x,
                                self.actor.bounding_box.extent.y)
            margin += 1.2 if self.departure_distance else .5
            if progress-self.length >= margin:
                self.event('road_cleared', sim_time=now)
                if self.departure_distance:
                    distance = self.departure_distance*self.departure_sign
                    self.departure_goal = carla.Location(
                        pos.x-dy*distance, pos.y+dx*distance, self.goal.z)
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
