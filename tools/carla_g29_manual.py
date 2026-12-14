"""Local G29 operator for the Autoware AD API."""
import json
import time

from autoware_adapi_v1_msgs.msg import (
    Gear, GearCommand, ManualControlMode, ManualOperatorHeartbeat, OperationModeState,
    PedalsCommand, SteeringCommand,
)
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, SelectManualControlMode
from autoware_vehicle_msgs.msg import VelocityReport
from std_msgs.msg import String
from evdev import ecodes
from rclpy.qos import DurabilityPolicy, QoSProfile


class ManualOperator:
    def __init__(self, node, wheel, max_tire_rad):
        self.node = node
        self.wheel = wheel
        self.max_angle = max_tire_rad
        prefix = '/api/manual/local/'
        self.pedals = node.create_publisher(PedalsCommand, prefix + 'command/pedals', 1)
        self.steering = node.create_publisher(SteeringCommand, prefix + 'command/steering', 1)
        self.gear = node.create_publisher(GearCommand, prefix + 'command/gear',
                                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.heartbeat = node.create_publisher(ManualOperatorHeartbeat, prefix + 'operator/heartbeat', 1)
        self.select = node.create_client(SelectManualControlMode, prefix + 'control_mode/select')
        self.mode_services = {mode: node.create_client(ChangeOperationMode,
                              '/api/operation_mode/change_to_' + mode)
                              for mode in ('local', 'autonomous', 'stop')}
        self.direction = Gear.DRIVE
        self.speed = float('inf')
        self.speed_time = 0.
        node.create_subscription(VelocityReport, '/vehicle/status/velocity_status', self.velocity, 1)
        self.trace = node.create_publisher(String, "/g29/intervention/input", 32)
        self.next_sample = 0.
        self.state = None
        self.pending = None
        self.last_press = float('-inf')
        self.next_select = 0.
        self.fault = False

    def record(self, kind, **data):
        try:
            payload = dict(kind=kind, sim_ns=self.node.get_clock().now().nanoseconds,
                           wall_ns=time.time_ns(), **data)
            self.trace.publish(String(data=json.dumps(payload)))
        except Exception as exc:
            self.node.get_logger().warning(f'Intervention telemetry unavailable: {exc}', once=True)

    def request(self, client, request, label):
        if not client.service_is_ready():
            self.record("response", target=label, success=False, reason="service unavailable")
            self.node.get_logger().warning(f'{label}: service unavailable')
            return
        self.record("request", target=label)
        self.pending = client.call_async(request)
        def finished(future):
            self.pending = None
            try:
                status = future.result().status
                self.record("response", target=label, success=status.success, code=status.code, reason=status.message)
                self.node.get_logger().info(f'{label}: success={status.success} {status.message}')
            except Exception as exc:
                self.record("response", target=label, success=False, reason=str(exc))
                self.node.get_logger().error(f'{label} failed: {exc}')
        self.pending.add_done_callback(finished)

    def velocity(self, msg):
        self.speed = msg.longitudinal_velocity
        self.speed_time = time.monotonic()

    def pedal(self, axis):
        data = self.wheel.device.absinfo(axis)
        return (data.max - data.value) / (data.max - data.min)

    def tick(self, angle):
        now = time.monotonic()
        if not self.pedals.get_subscription_count() and now >= self.next_select and self.pending is None:
            self.next_select = now + 3
            req = SelectManualControlMode.Request()
            req.mode.mode = ManualControlMode.PEDALS
            self.request(self.select, req, 'select pedals')
        throttle = self.pedal(ecodes.ABS_Z)
        brake = self.pedal(ecodes.ABS_RZ)
        if self.state is None or self.state.mode != self.state.LOCAL:
            self.direction = Gear.DRIVE
        stamp = self.node.get_clock().now().to_msg()
        steering = SteeringCommand(stamp=stamp, steering_tire_angle=float(
            -angle * 2 / self.wheel.rotation * self.max_angle))
        if now >= self.next_sample:
            self.record("driver", wheel_deg=angle, accelerator=throttle, brake=brake, gear=self.direction)
            self.next_sample = now + .09
        self.steering.publish(steering)
        self.pedals.publish(PedalsCommand(stamp=stamp, throttle=0. if brake > 0.02 else throttle,
                                          brake=brake))
        self.gear.publish(GearCommand(stamp=stamp, command=Gear(status=self.direction)))
        self.heartbeat.publish(ManualOperatorHeartbeat(stamp=stamp, ready=True))
        try:
            events = list(self.wheel.device.read())
        except BlockingIOError:
            return
        for event in events:
            if event.type != ecodes.EV_KEY or event.value != 1:
                continue
            if event.code in (ecodes.BTN_THUMB, ecodes.BTN_THUMB2):
                state = self.state
                if state and state.mode == state.LOCAL and not state.is_in_transition:
                    if now - self.speed_time <= .5 and abs(self.speed) <= .1 and throttle <= .05:
                        self.direction = Gear.REVERSE if event.code == ecodes.BTN_THUMB else Gear.DRIVE
                        label = 'REVERSE' if self.direction == Gear.REVERSE else 'DRIVE'
                        self.node.get_logger().info(f'G29 gear requested: {label}')
                    else:
                        self.node.get_logger().warning('Stop and release accelerator to change gear')
                continue
            if event.code != ecodes.BTN_TRIGGER or now - self.last_press < .4:
                continue
            self.last_press = now
            state = self.state
            self.record("x", mode=state.mode if state else None, evdev_timestamp=event.timestamp())
            if not state or state.is_in_transition or not state.is_autoware_control_enabled or self.pending:
                self.record("blocked", reason="mode unavailable, transitioning or request pending")
                continue
            if state.mode == state.AUTONOMOUS:
                if throttle > .05 or not self.pedals.get_subscription_count():
                    self.record("blocked", reason="accelerator pressed or pedal subscriber unavailable")
                    self.node.get_logger().warning('Release accelerator before requesting LOCAL')
                    continue
                mode = 'local'
            elif state.mode == state.LOCAL:
                if self.direction == Gear.REVERSE:
                    self.record("blocked", reason="reverse selected")
                    self.node.get_logger().warning('Select DRIVE before requesting AUTO')
                    continue
                mode = 'autonomous'
            else:
                continue
            self.request(self.mode_services[mode], ChangeOperationMode.Request(), mode)

    def disconnected(self):
        if self.fault:
            return
        self.fault = True
        self.node.get_logger().error('G29 input lost. Local operator disabled.')
        stamp = self.node.get_clock().now().to_msg()
        self.pedals.publish(PedalsCommand(stamp=stamp, brake=1.))
        self.heartbeat.publish(ManualOperatorHeartbeat(stamp=stamp, ready=False))
        if self.state and self.state.mode == self.state.LOCAL:
            self.request(self.mode_services['stop'], ChangeOperationMode.Request(), 'stop')
