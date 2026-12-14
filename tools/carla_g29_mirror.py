"""Mirror CARLA Autoware tire-angle commands to a PS3-mode Logitech G29."""
import argparse
from contextlib import closing
import math
import os
import time
from pathlib import Path

import rclpy
from autoware_adapi_v1_msgs.msg import OperationModeState
from evdev import InputDevice, ecodes, ff
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tier4_vehicle_msgs.msg import ActuationCommandStamped


def clamp(value, limit):
    return max(-limit, min(limit, value))


class Wheel:
    def __init__(self, device):
        self.device = device
        if (device.info.vendor, device.info.product) != (0x046D, 0xC24F):
            raise ValueError("Expected a PS3-mode G29 (046d:c24f)")
        if ecodes.FF_CONSTANT not in device.capabilities().get(ecodes.EV_FF, []):
            raise ValueError("G29 constant-force output is unavailable")
        dev = os.fstat(device.fd).st_rdev
        sysdev = Path(f"/sys/dev/char/{os.major(dev)}:{os.minor(dev)}")
        self.rotation = float((sysdev / "device/device/range").read_text())
        if not 0 < self.rotation <= 900:
            raise ValueError("Invalid G29 rotation range")
        self.effect_id = -1

    def angle(self):
        axis = self.device.absinfo(ecodes.ABS_X)
        return ((axis.value - axis.min) / (axis.max - axis.min) - 0.5) * self.rotation

    def force(self, fraction):
        # The kernel stops this effect even if ROS or the control loop stalls.
        effect = ff.Effect(
            ecodes.FF_CONSTANT, self.effect_id, 0xC000, ff.Trigger(0, 0),
            ff.Replay(100, 0), ff.EffectType(ff_constant_effect=ff.Constant(
                round(32767 * fraction), ff.Envelope(0, 0, 0, 0))))
        self.effect_id = self.device.upload_effect(effect)
        self.device.write(ecodes.EV_FF, self.effect_id, 1)

    def stop(self):
        if self.effect_id >= 0:
            self.device.erase_effect(self.effect_id)
            self.effect_id = -1


class Mirror(Node):
    def __init__(self, wheel, options):
        super().__init__("carla_g29_mirror")
        self.wheel = wheel
        self.options = options
        self.target = None
        self.last_command = 0.0
        self.last_sample = time.monotonic()
        self.previous = wheel.angle()
        self.next_report = 0.0
        self.active = False
        self.autonomous = False
        self.reference = self.previous
        self.manual = None
        if getattr(options, 'manual', False):
            from carla_g29_manual import ManualOperator
            self.manual = ManualOperator(self, wheel, options.max_tire_rad)
        self.mode_subscription = self.create_subscription(
            OperationModeState, "/api/operation_mode/state", self.mode_changed,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(ActuationCommandStamped, "/control/command/actuation_cmd",
                                 self.command, 1)
        self.create_timer(0.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def mode_changed(self, msg):
        if self.manual:
            self.manual.state = msg
        self.autonomous = (msg.mode == OperationModeState.AUTONOMOUS
                           and msg.is_autoware_control_enabled and not msg.is_in_transition)
        if not self.autonomous:
            self.target = None
            self.active = False
            self.wheel.stop()

    def command(self, msg):
        angle = msg.actuation.steer_cmd
        # ROS tire angles are positive left. ABS_X increases to the right.
        self.target = (clamp(-angle / self.options.max_tire_rad * self.wheel.rotation / 2,
                             self.options.limit_deg) if self.autonomous and math.isfinite(angle) else None)
        self.last_command = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.manual and self.manual.fault:
            return
        try:
            position = self.wheel.angle()
            if self.manual:
                self.manual.tick(position)
        except OSError:
            if not self.manual:
                raise
            self.manual.disconnected()
            return
        elapsed = max(0.001, now - self.last_sample)
        speed = (position - self.previous) / elapsed
        self.last_sample, self.previous = now, position
        if self.mode_subscription.get_publisher_count() != 1:
            self.autonomous = False
        if not self.autonomous or self.target is None or now - self.last_command > 0.2:
            self.wheel.stop()
            if self.active:
                self.get_logger().info("Command stream ended. Wheel output released.")
            self.active = False
            return
        if not self.active:
            self.reference = position
        self.active = True
        self.reference += clamp(self.target - self.reference, 60 * min(elapsed, 0.05))
        error = self.reference - position
        if self.options.drive:
            if abs(position) > self.options.limit_deg + 5:
                raise RuntimeError("Wheel outside the configured travel envelope")
            if abs(error) <= 1.5:
                self.wheel.stop()
            else:
                effort = math.copysign(0.18, error) + 0.009 * error - 0.0015 * speed
                self.wheel.force(clamp(effort, 0.22))
        if now >= self.next_report:
            self.get_logger().info(f"target_deg={self.target:.2f} actual_deg={position:.2f}")
            self.next_report = now + 0.2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/input/g29")
    parser.add_argument("--max-tire-rad", type=float, required=True)
    parser.add_argument("--limit-deg", type=float, default=450)
    parser.add_argument("--manual", action="store_true", help="enable X-button local operation")
    parser.add_argument("--drive", action="store_true", help="enable bounded motor output")
    options, ros_args = parser.parse_known_args()
    if not (0 < options.max_tire_rad < math.pi / 2 and 0 < options.limit_deg <= 450):
        parser.error("Invalid tire or steering wheel angle limit")
    rclpy.init(args=ros_args)
    try:
        with closing(InputDevice(options.device)) as device:
            wheel = Wheel(device)
            node = Mirror(wheel, options)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            finally:
                wheel.stop()
                node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
