"""Town05 road 37 cruising policy and optional staged incident maneuver."""


class RingPolicy:
    def __init__(self, speed_cap_kmh=20.):
        import math
        if not math.isfinite(speed_cap_kmh) or not 0 < speed_cap_kmh <= 50:
            raise ValueError('Ring speed ceiling must be finite and in (0,50] km/h')
        self.speed_cap_kmh = speed_cap_kmh
        self.stage = 'inner_cruise'

    def observe(self, s, lane, offset, heading_error, sim_time):
        # Mission and preferred primitive already select lane -1. Never request
        # an outer excursion or a compensating return maneuver.
        if s >= 130 and lane != -1:
            raise RuntimeError('First-lane ring route departed its lane; stop diagnostic')
        if s >= 130 and abs(offset) > 1.2:
            raise RuntimeError('First-lane tracking offset exceeds 1.2 m; stop before lane departure')
        return None

    def accepted(self, lane):
        if lane != -1:
            raise ValueError('Only the inner first lane is allowed on the ring')

    def cap_kmh(self, s):
        # Keep the limit through the curve; the former s=130 release accelerated
        # the bus just as it entered the first bend.
        return self.speed_cap_kmh


class RingCollisionScene(RingPolicy):
    """Pre-announced two-car incident on the western straight of Town05 road 37."""
    minimum_change_length = 65.
    obstacle_prepare_speed = 5.
    middle_lanelet = 13361
    outbound_request_s = 314.
    # Finish the pass in lane two and merge back on the next straight.
    return_request_s = 668.
    first_car_s = 451.
    last_car_s = 457.

    def __init__(self, node):
        super().__init__(min(20., node.args.ring_speed_kmh))
        self.node = node
        self.actors = []
        self.stage = 'approach'
        self.passed = self.returned = False
        self.original_parameters = []
        self.evidence = dict(incident_actors=[], passed_actor_ids=[], min_body_gap_m=None,
                             second_lane_entry_s=None, returned_to_first_s=None)
        self.node.result['ring_incident'] = self.evidence

    def prepare_lane_change_profile(self):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        node_name = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
        self.getter = self.node.create_client(GetParameters, node_name + '/get_parameters')
        self.setter = self.node.create_client(SetParametersAtomically, node_name + '/set_parameters_atomically')
        profile = {
            'lane_change.trajectory.min_lane_changing_velocity': 5.,
            'lane_change.obstacle_aware.min_lane_changing_velocity': self.obstacle_prepare_speed,
            'lane_change.trajectory.minimum_lane_change_length': self.minimum_change_length,
        }
        names = list(profile)
        self.node.until(self.getter.service_is_ready, 10, 'lane-change parameters')
        future = self.getter.call_async(GetParameters.Request(names=names))
        self.node.until(future.done, 20, 'read lane-change sampling speeds')
        values = future.result().values
        if len(values) != len(names) or any(v.type != ParameterType.PARAMETER_DOUBLE for v in values):
            raise RuntimeError('Unexpected lane-change speed parameter types')
        self.original_parameters = [Parameter(name=name, value=value) for name, value in zip(names, values)]
        self.evidence['planner_profile'] = profile
        self.set_sampling_speeds([Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=value)) for name, value in profile.items()])

    def set_sampling_speeds(self, parameters):
        from rcl_interfaces.srv import SetParametersAtomically
        self.node.until(self.setter.service_is_ready, 10, 'lane-change parameter setter')
        future = self.setter.call_async(SetParametersAtomically.Request(parameters=parameters))
        self.node.until(future.done, 20, 'update lane-change sampling speeds')
        status = future.result().result
        if not status.successful:
            raise RuntimeError(status.reason)

    def placements(self):
        return [(model, -1, s, angle, -.48) for model, s, angle in [('vehicle.audi.a2', self.first_car_s, 4.),
                                ('vehicle.tesla.model3', self.last_car_s, -7.)]]

    def spawn(self):
        import carla
        for model, lane, s, angle, lateral in self.placements():
            wp = self.node.wmap.get_waypoint_xodr(37, lane, s)
            transform = wp.transform
            # Stage both damaged cars on the median side of lane one, leaving
            # the adjacent through lane open to a full-sized bus.
            right = transform.rotation.get_right_vector()
            transform.location.x += lateral * right.x
            transform.location.y += lateral * right.y
            transform.location.z += 0.15
            transform.rotation.yaw += angle
            blueprint = self.node.world.get_blueprint_library().find(model)
            blueprint.set_attribute('role_name', 'ring_incident')
            vehicle = self.node.world.try_spawn_actor(blueprint, transform)
            if vehicle is None:
                raise RuntimeError(f'Incident spawn occupied at road 37 s={s}')
            self.actors.append((vehicle, None))
            self.evidence['incident_actors'].append(dict(id=vehicle.id, model=model, road=37,
                                                        lane=lane, native_s=s, center_offset_right_m=lateral, yaw_offset_deg=angle))
            vehicle.apply_control(carla.VehicleControl(hand_brake=True, brake=1.))
            if isinstance(self, TwoRingIncidents):
                lights = carla.VehicleLightState
                vehicle.set_light_state(lights(lights.LeftBlinker | lights.RightBlinker | lights.Brake))
            self.node.event('ring_incident_vehicle', actor=vehicle.id, model=model, s=s, lane=lane)
        self.node.spin(1.)
        for i, (actor, _) in enumerate(self.actors):
            # Let the wheels settle before fixing the wreck in world coordinates.
            # Its actor, bounding box and collision queries stay in the scene.
            actor.set_simulate_physics(False)
            actor.set_collisions(True)
            self.node.spin(.1)
            anchor = actor.get_transform()
            self.actors[i] = (actor, anchor)
            self.evidence['incident_actors'][i].update(
                fixed_xyz=[anchor.location.x, anchor.location.y, anchor.location.z],
                fixed_rotation_deg=[anchor.rotation.pitch, anchor.rotation.yaw, anchor.rotation.roll],
                max_drift_m=0., max_rotation_drift_deg=0.)
            corners = actor.bounding_box.get_world_vertices(actor.get_transform())
            center = anchor.transform(actor.bounding_box.location)
            top = carla.Location(center.x, center.y, max(p.z for p in corners) + 1.)
            bottom = carla.Location(center.x, center.y, min(p.z for p in corners))
            hits = self.node.world.cast_ray(top, bottom)
            if not any(hit.label == carla.CityObjectLabel.Car for hit in hits):
                raise RuntimeError('Fixed incident car missing from native collision query')
            self.evidence['incident_actors'][i]['native_collision_query_hit'] = True
            lanes = [self.node.wmap.get_waypoint(p) for p in corners]
            if any(wp is None or (wp.road_id, wp.lane_id) != (37, self.evidence['incident_actors'][i]['lane']) for wp in lanes):
                raise RuntimeError('A staged incident vehicle extends outside its assigned lane')

    def check_fixed_actors(self):
        for (actor, anchor), placement in zip(self.actors, self.evidence['incident_actors']):
            if not actor.is_alive:
                raise RuntimeError('Fixed incident vehicle missing')
            current = actor.get_transform()
            displacement = current.location.distance(anchor.location)
            rotation = max(abs((getattr(current.rotation, axis) - getattr(anchor.rotation, axis)
                                + 180.) % 360. - 180.) for axis in ('pitch', 'yaw', 'roll'))
            placement['max_drift_m'] = max(placement['max_drift_m'], displacement)
            placement['max_rotation_drift_deg'] = max(placement['max_rotation_drift_deg'], rotation)
            if displacement > .01 or rotation > .1:
                raise RuntimeError('Fixed incident vehicle displaced or rotated')

    @staticmethod
    def body(vehicle):
        from shapely.geometry import MultiPoint
        vertices = vehicle.bounding_box.get_world_vertices(vehicle.get_transform())
        return MultiPoint([(v.x, v.y) for v in vertices]).convex_hull

    def observe(self, s, lane, offset, heading_error, sim_time):
        if lane not in (-1, -2):
            raise RuntimeError('Incident maneuver departed the two permitted lanes')
        if s < self.outbound_request_s - 2 and lane != -1:
            raise RuntimeError('Bus did not approach in lane one')
        if lane == -2 and abs(offset) < .6 and self.evidence['second_lane_entry_s'] is None:
            self.evidence['second_lane_entry_s'] = s
        self.check_fixed_actors()
        if self.first_car_s - 8 <= s <= self.last_car_s + 7:
            if lane != -2 or abs(offset) > 1.0:
                raise RuntimeError('Bus did not pass the incident in the second lane')
            bus_body = self.body(self.node.ego)
            for (actor, _), placement in zip(self.actors, self.evidence['incident_actors']):
                gap = bus_body.distance(self.body(actor))
                previous = self.evidence['min_body_gap_m']
                self.evidence['min_body_gap_m'] = gap if previous is None else min(previous, gap)
                if gap <= 0:
                    raise RuntimeError('Incident and bus body envelopes overlap')
                if abs(s - placement['native_s']) < 2 and actor.id not in self.evidence['passed_actor_ids']:
                    self.evidence['passed_actor_ids'].append(actor.id)
            self.passed = len(self.evidence['passed_actor_ids']) == 2
        if self.stage == 'approach' and s >= self.outbound_request_s:
            return -2
        if self.stage == 'bypass' and s >= self.return_request_s:
            if not self.passed:
                raise RuntimeError('No observed second-lane passage')
            return -1
        if self.stage == 'returning' and s >= self.return_request_s + 20 and lane == -1 and abs(offset) < .6:
            self.evidence['returned_to_first_s'] = s
            self.stage = 'complete'
            self.returned = True
        if self.returned and lane != -1:
            raise RuntimeError('Bus left the first lane again after returning')
        return None

    def accepted(self, lane):
        self.stage = 'bypass' if lane == -2 else 'returning'

    def verify_maneuvers(self, samples):
        from statistics import mean
        if not self.passed or not self.returned:
            raise RuntimeError('Incident bypass and return were not both observed')
        self.evidence['lane_change_speeds'] = {}
        for name, lower, upper in [('outbound', self.outbound_request_s, self.first_car_s),
                                   ('return', self.return_request_s, self.evidence['returned_to_first_s'] + 8.)]:
            # Signed native lane offset expressed from lane-one centre. Limit the
            # metric to the moving body of the lane change (10 to 90 percent).
            speeds = []
            for row in samples:
                if not lower <= row['native_s'] <= upper:
                    continue
                offset = row['lane_center_right_offset_m'] + (3.5 if row['lane'] == -2 else 0.)
                if .35 <= offset <= 3.15:
                    speeds.append(3.6 * row['speed_mps'])
            if not speeds:
                raise RuntimeError('Missing measured lane change: ' + name)
            self.evidence['lane_change_speeds'][name] = dict(
                samples=len(speeds), minimum_kmh=min(speeds), mean_kmh=mean(speeds))
        if self.node.course_traffic:
            self.verify_adjacent_traffic(samples, self.node.course_traffic.report['samples'])
        window = [row['sim_time'] for row in samples if
                  self.outbound_request_s <= row['native_s'] <= self.evidence['returned_to_first_s']]
        emergency = [event for event in self.node.result.get('hazard_events', []) if
                     window and event['emergency'] and window[0] <= event['message_sim_time'] <= window[-1]]
        self.evidence['maneuver_emergency_messages'] = len(emergency)
        if any(v['minimum_kmh'] < 15. for v in self.evidence['lane_change_speeds'].values()):
            raise RuntimeError('Lane change completed below the 15 km/h demonstration target')

        if emergency:
            raise RuntimeError('Emergency diagnostic during incident maneuver; review before acceptance')

    def verify_adjacent_traffic(self, samples, traffic):
        import bisect
        import math
        times = [row['sim_time'] for row in samples]
        observed = {}
        for snapshot in traffic:
            index = bisect.bisect_left(times, snapshot['sim_time'])
            if index >= len(samples):
                break
            ego = samples[index]
            if (abs(ego['sim_time'] - snapshot['sim_time']) > .5 or
                    not self.outbound_request_s <= ego['native_s'] <= self.last_car_s + 10):
                continue
            x, y, z = ego['rear_xyz']
            yaw = math.radians(ego['yaw_deg'])
            for vehicle in snapshot['vehicles']:
                vx, vy, vz = vehicle['xyz']
                if (vehicle['road'] != 37 or not vehicle.get('ring_direction_matches', False) or
                        abs(vz - z) > 3 or vehicle['speed_kmh'] < 5):
                    continue
                dx, dy = vx - x, vy - y
                along = dx * math.cos(yaw) + dy * math.sin(yaw)
                distance = math.hypot(dx, dy)
                if distance > 120:
                    continue
                if vehicle['lane'] == -2 and along < -5 and ego['native_s'] <= self.first_car_s:
                    group = 'lane_two_approaching_from_behind'
                elif vehicle['lane'] == -3:
                    group = 'lane_three_through_traffic'
                else:
                    continue
                if group not in observed or observed[group]['distance_m'] > distance:
                    observed[group] = dict(id=vehicle['id'], distance_m=distance,
                                           vehicle_kmh=vehicle['speed_kmh'], bus_s=ego['native_s'])
        self.evidence['adjacent_traffic'] = observed
        if len(observed) != 2:
            raise RuntimeError('Missing moving second-lane follower or third-lane through traffic')

    def restore_profile(self):
        if self.original_parameters:
            self.set_sampling_speeds(self.original_parameters)
            self.original_parameters = []

    def cleanup(self):
        for actor, _ in self.actors:
            if actor.is_alive:
                actor.destroy()
        self.restore_profile()


class TwoRingIncidents(RingCollisionScene):
    """Adjacent-lane changes on the three surveyed straights of road 37."""
    # The first straight is 140 m long and must accommodate both shifts.
    # The planner still enforces its kinematic, collision and gap checks.
    minimum_change_length = 30.  # Fuso profile; retain its complete swept-footprint checks.
    # The Fuso can gain at most 2.31 m/s during the 3 s preparation
    # window. Keep its standard obstacle-aware sample available after a stop.
    obstacle_prepare_speed = 1.
    outer_lanelet = 12544
    # Each request has a deadline before the next bend or collision.
    transitions = (
        (-2, 0., 65., 'first_bypass'), (-1, 80., 140., 'first_return'),
        (-2, 311., 413., 'second_outward'), (-3, 311., 469., 'second_bypass'),
        (-2, 662., 748., 'final_inward'), (-1, 662., 809., 'final_return'),
    )

    def __init__(self, node):
        super().__init__(node)
        self.step = 0
        self.requested = False
        self.entered_target_centre = False
        self.evidence['completed_lane_changes'] = []

    def placements(self):
        return [('vehicle.audi.a2', -1, 69., 10., -.15),
                ('vehicle.tesla.model3', -1, 74., -8., -.05),
                ('vehicle.tesla.model3', -1, 474., 11., .08),
                # Keep the damaged car angled toward its collision partner.
                # The former outer corner pinched the remaining corridor to
                # 4.34 m, narrower than the bus plus its tracking reserve.
                ('vehicle.audi.a2', -2, 477., -9., -.42)]

    def accepted(self, lane):
        target, _, _, stage = self.transitions[self.step]
        if lane != target:
            raise ValueError('Unexpected target lane for ' + stage)
        self.stage = stage
        self.requested = True
        self.entered_target_centre = False

    def observe(self, s, lane, offset, heading_error, sim_time):
        self.check_fixed_actors()
        if lane not in (-1, -2, -3):
            raise RuntimeError('Bus left the three ring lanes')
        if (142 <= s <= 305 and lane != -1) or (505 <= s <= 658 and lane != -3):
            raise RuntimeError('Unexpected bus lane in the ring bend')
        for (actor, _), placement in zip(self.actors, self.evidence['incident_actors']):
            separation = s - placement['native_s']
            if not -8 <= separation <= 8:
                continue
            expected = -2 if placement['native_s'] < 100 else -3
            if lane != expected or abs(offset) > 1.:
                raise RuntimeError('Bus did not clear the staged collision in its bypass lane')
            gap = self.body(self.node.ego).distance(self.body(actor))
            previous = self.evidence['min_body_gap_m']
            self.evidence['min_body_gap_m'] = gap if previous is None else min(previous, gap)
            if gap <= 0:
                raise RuntimeError('Bus and incident vehicle overlap')
            if separation > 0. and actor.id not in self.evidence['passed_actor_ids']:
                # Road-37 s increases with travel here. Compare the bus tail
                # and the wreck nose on the local straight, including yaw.
                wp = self.node.wmap.get_waypoint_xodr(37, lane, placement['native_s'])
                axis = wp.transform.get_forward_vector()
                origin = wp.transform.location
                def extents(vehicle):
                    vertices = vehicle.bounding_box.get_world_vertices(vehicle.get_transform())
                    return [(p.x-origin.x)*axis.x + (p.y-origin.y)*axis.y for p in vertices]
                tail_gap = min(extents(self.node.ego)) - max(extents(actor))
                if tail_gap > 0.:
                    self.evidence['passed_actor_ids'].append(actor.id)
                    placement['tail_clearance_m'] = tail_gap
                    placement['tail_clear_sim_time'] = sim_time
        self.passed = len(self.evidence['passed_actor_ids']) == 4
        if self.step == len(self.transitions):
            return None
        target, begin, end, stage = self.transitions[self.step]
        if s > end:
            raise RuntimeError('Lane change missed its straight section: ' + stage)
        if s < begin:
            return None
        if not self.requested:
            if stage == 'first_return' and not all(
                    actor.id in self.evidence['passed_actor_ids'] for actor, _ in self.actors[:2]):
                return None
            return target
        # A long bus can cross the lane centre before its heading settles.
        # Observe those events in sequence, on the same target lane. Keep
        # checking the actual wreck separation throughout the pass.
        if lane != target:
            self.entered_target_centre = False
        elif abs(offset) < .55:
            self.entered_target_centre = True
        if self.entered_target_centre and abs(offset) < 1. and abs(heading_error) < .07:
            self.evidence['completed_lane_changes'].append(dict(stage=stage, native_s=s, lane=lane))
            if self.step == 0:
                self.evidence['second_lane_entry_s'] = s
            self.step += 1
            self.requested = False
            if self.step == len(self.transitions):
                self.returned = self.passed
                self.stage = 'complete'
                self.evidence['returned_to_first_s'] = s
        return None

    def verify_maneuvers(self, samples):
        if not self.returned or not self.passed or self.step != len(self.transitions):
            raise RuntimeError('Missing observed passage or straight-section lane changes')


class AdjacentLaneIncident(RingCollisionScene):
    """Five stationary cars along lane two of the first ring straight."""
    def placements(self):
        lateral = .30 if self.node.args.ring_demo_placement else -.45
        return [('vehicle.tesla.model3', -2, s, 0., lateral) for s in (78., 88., 98., 108., 118.)]
