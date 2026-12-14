"""Reversible low-speed station maneuver profile; all dynamic checks stay enabled."""
import math

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParametersAtomically


class StationManeuverProfile:
    NODE = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
    PREFIX = 'lane_change.trajectory.'
    LENGTH = PREFIX+'minimum_lane_change_length'
    CHECKS = [PREFIX+'enable_lateral_acceleration_limit', PREFIX+'enable_lateral_jerk_limit']
    BACK = ['start_planner.enable_back', 'start_planner.freespace_planner.astar.use_back']

    def __init__(self, node):
        self.node = node
        self.previous = None
        self.previous_back = None
        self.previous_heading = None
        self.getter = node.create_client(GetParameters, self.NODE+'/get_parameters')
        self.setter = node.create_client(SetParametersAtomically, self.NODE+'/set_parameters_atomically')

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('Station maneuver parameter service unavailable')
        future = client.call_async(request)
        self.node.until(future.done, 10, 'station maneuver parameter response')
        return future.result()

    def read(self):
        return self.call(self.getter, GetParameters.Request(names=[self.LENGTH]+self.CHECKS+self.BACK)).values

    def set_profile(self, value, backward):
        parameters=[Parameter(name=self.LENGTH,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))]
        parameters += [Parameter(name=name,value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL,bool_value=enabled))
            for name,enabled in zip(self.BACK,backward)]
        request = SetParametersAtomically.Request(parameters=parameters)
        result = self.call(self.setter, request).result
        if not result.successful:
            raise RuntimeError('Station maneuver profile rejected: '+result.reason)
        values = self.read()
        if (values[0].double_value != value or not all(v.bool_value for v in values[1:3]) or
                [v.bool_value for v in values[3:]] != list(backward)):
            raise RuntimeError('Station maneuver profile verification failed')

    def set_heading_cost(self, values):
        parameters = [Parameter(name=key, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=value)) for key, value in values.items()]
        result = self.call(self.tracking_setter, SetParametersAtomically.Request(parameters=parameters)).result
        if not result.successful:
            raise RuntimeError('Approach tracking profile rejected: ' + result.reason)

    def activate(self):
        values = self.read()
        if (len(values)!=5 or values[0].type!=ParameterType.PARAMETER_DOUBLE or
                not math.isfinite(values[0].double_value) or values[0].double_value<0 or
                not all(v.type==ParameterType.PARAMETER_BOOL and v.bool_value for v in values[1:3]) or
                not all(v.type==ParameterType.PARAMETER_BOOL for v in values[3:])):
            raise RuntimeError('Station service requires lateral acceleration and jerk checks')
        # This is an additional comfort floor, not a substitute for the planner's
        # speed-dependent acceleration/jerk, footprint, collision and curvature checks.
        self.previous = values[0].double_value
        self.previous_back = [v.bool_value for v in values[3:]]
        self.set_profile(16., [False,False])
        if getattr(self.node.args, 'shared_exit', False) or getattr(self.node.args, 'bus_heading_cost', False):
            name = '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer'
            getter = self.node.create_client(GetParameters, name+'/get_parameters')
            self.tracking_setter = self.node.create_client(SetParametersAtomically, name+'/set_parameters_atomically')
            # A small heading error at standstill can put a long corner outside the boundary.
            # Weight heading by the rear-corner lever arm. Keep the deployed
            # hard clearance and the existing tracking reserve unchanged.
            dimensions = ['rear_overhang', 'mpt.weight.straight_reference_weight']
            rear, lateral = self.call(getter, GetParameters.Request(names=dimensions)).values
            if any(v.type != ParameterType.PARAMETER_DOUBLE or not math.isfinite(v.double_value)
                   or v.double_value <= 0 for v in (rear, lateral)):
                raise RuntimeError('Invalid heading cost inputs')
            targets = {'mpt.weight.yaw_error_weight': lateral.double_value * rear.double_value ** 2}
            current = self.call(getter, GetParameters.Request(names=list(targets))).values
            if len(current) != len(targets) or any(
                    v.type != ParameterType.PARAMETER_DOUBLE or not math.isfinite(v.double_value)
                    for v in current):
                raise RuntimeError('Missing approach tracking parameters')
            original = {key: v.double_value for key, v in zip(targets, current)}
            active = {key: max(value, original[key]) for key, value in targets.items()}
            self.previous_heading = original
            self.set_heading_cost(active)
            self.node.event('bus_heading_cost', original=original, active=active)

        self.node.result['station_maneuver_profile'] = dict(
            parameter=self.LENGTH, previous=self.previous, service_value=16.,
            lateral_acceleration_limit=True, lateral_jerk_limit=True, restored=False,
            backward_parameters=self.BACK,previous_backward=self.previous_back,backward_enabled=False)
        self.node.event('station_maneuver_profile_applied', previous=self.previous, value=16.,
                        previous_backward=self.previous_back,backward_enabled=False)

    def restore(self):
        if self.previous is None:
            return
        if self.previous_heading is not None:
            self.set_heading_cost(self.previous_heading)
            self.previous_heading = None
        self.set_profile(self.previous, self.previous_back)
        self.node.result.setdefault('station_maneuver_profile', {})['restored'] = True
        self.node.event('station_maneuver_profile_restored', value=self.previous,backward=self.previous_back)
        self.previous = None


class PlanningSpeedProfile:
    """Share the service speed ceiling with upstream intersection prediction.

    The candidate limit still reaches the selector, retaining all other lower
    limits. The default topic also reaches behavior velocity planning, which
    otherwise has no knowledge of a service-only candidate. Restore its prior
    value after the stopped trial; preserve any newer external default update.
    """
    NODE = '/planning/scenario_planning/external_velocity_limit_selector'
    TOPIC = '/planning/scenario_planning/max_velocity_default'

    def __init__(self, node):
        from autoware_internal_planning_msgs.msg import VelocityLimit
        self.node = node
        self.previous = None
        self.latest_default = None
        self.last_sent = None
        self.foreign_update = False
        self.active = False
        self.original_publisher = node.limit_pub
        self.publisher = node.create_publisher(VelocityLimit, self.TOPIC, node.latched)
        self.subscription = node.create_subscription(VelocityLimit, self.TOPIC, self.receive, node.latched)
        self.getter = node.create_client(GetParameters, self.NODE+'/get_parameters')

    def receive(self, message):
        self.latest_default = message
        if self.active and self.last_sent is not None and message.sender != self.last_sent.sender:
            sent = self.last_sent.stamp.sec*10**9+self.last_sent.stamp.nanosec
            received = message.stamp.sec*10**9+message.stamp.nanosec
            if received >= sent:
                self.foreign_update = True

    def activate(self):
        from copy import deepcopy
        from autoware_internal_planning_msgs.msg import VelocityLimit
        if not self.getter.wait_for_service(timeout_sec=10):
            raise RuntimeError('Default speed parameter service unavailable')
        future = self.getter.call_async(GetParameters.Request(names=['max_vel']))
        self.node.until(future.done, 10, 'default speed parameter response')
        values = future.result().values
        if (len(values)!=1 or values[0].type!=ParameterType.PARAMETER_DOUBLE or
                not math.isfinite(values[0].double_value) or values[0].double_value<=0):
            raise RuntimeError('Invalid default speed baseline')
        self.node.spin(.3)
        if self.latest_default is not None:
            previous = deepcopy(self.latest_default)
        else:
            previous = VelocityLimit()
            previous.max_velocity = values[0].double_value
            previous.sender = 'carla_closed_loop_restore_default'
        if not math.isfinite(previous.max_velocity) or previous.max_velocity < 0:
            raise RuntimeError('Invalid prior default speed message')
        self.previous = previous
        self.active = True
        self.node.limit_pub = self
        self.node.result['planning_speed_profile'] = dict(
            topic=self.TOPIC, previous_max_velocity_mps=previous.max_velocity,
            previous_message_available=self.latest_default is not None, restored=False)
        self.node.event('planning_speed_profile_applied', previous_max_velocity_mps=previous.max_velocity)

    def publish(self, message):
        from copy import deepcopy
        if not math.isfinite(message.max_velocity) or message.max_velocity < 0:
            raise ValueError('Invalid service speed ceiling')
        if self.active and self.foreign_update:
            raise RuntimeError('Default speed changed externally during owned trial')
        self.original_publisher.publish(message)
        if self.active:
            forwarded = deepcopy(message)
            forwarded.max_velocity = min(forwarded.max_velocity, self.previous.max_velocity)
            if self.previous.use_constraints and not forwarded.use_constraints:
                forwarded.use_constraints = True
                forwarded.constraints = deepcopy(self.previous.constraints)
            self.last_sent = deepcopy(forwarded)
            self.publisher.publish(forwarded)
            self.node.event('planning_speed_limit', max_velocity_mps=forwarded.max_velocity)

    def restore(self):
        from copy import deepcopy
        if not self.active:
            return
        if self.node.result.get('cleanup', {}).get('cap_and_fixtures_retained'):
            self.node.result['planning_speed_profile']['retained_for_stop_recovery'] = True
            return
        self.node.limit_pub = self.original_publisher
        self.active = False
        if self.foreign_update:
            self.node.result['planning_speed_profile']['new_external_default_preserved'] = True
            self.node.event('planning_speed_profile_external_preserved')
            return
        message = deepcopy(self.previous)
        message.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(message)
        self.node.spin(.3)
        # VelocityLimit.max_velocity is float32 on the ROS wire. Compare its
        # encoded value, not the selector's original double-precision parameter.
        import struct
        if (self.latest_default is None or
                struct.pack('<f', self.latest_default.max_velocity) !=
                struct.pack('<f', message.max_velocity)):
            raise RuntimeError('Default speed restoration was not observed')
        self.node.result['planning_speed_profile']['restored'] = True
        self.node.event('planning_speed_profile_restored', max_velocity_mps=message.max_velocity)
