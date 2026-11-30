"""Install only timing plumbing over the audited baseline image.

Do not copy unrelated worktree perception/prediction candidates into this image.
"""
from pathlib import Path
import math
import sys

step = float(sys.argv[1]) if len(sys.argv) > 1 else 0.005
world_step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05
real_tick = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
if not math.isfinite(real_tick) or real_tick <= 0:
    raise ValueError('Wall clock tick interval must be finite and positive')
if world_step not in (0.01, 0.025, 0.05):
    raise ValueError('Diagnostic world step must be 10, 25 or 50 ms')
if not math.isfinite(step) or not 0 < step <= 0.005 or math.ceil(world_step / step - 1e-9) > 16:
    raise ValueError('Unsupported Rosa physics step for the selected world tick')
default_arg = f'\n  <arg name="rosa_physics_step_seconds" default="{step}"/>'


def insert(path, anchor, extra):
    path = Path(path)
    content = path.read_text()
    if content.count(anchor) != 1 or 'rosa_physics_step_seconds' in content:
        raise RuntimeError(f'Unexpected baseline for {path}')
    path.write_text(content.replace(anchor, anchor + extra))


insert('/opt/carla_overlay/lib/python3.12/site-packages/autoware_carla_interface/carla_ros.py',
       '"fixed_delta_seconds": (rclpy.Parameter.Type.DOUBLE, None),',
       f'\n            "rosa_physics_step_seconds": (rclpy.Parameter.Type.DOUBLE, {step}),')
path = Path('/opt/carla_overlay/share/autoware_carla_interface/launch/autoware_carla_interface.launch.xml')
insert(path, '<launch>', default_arg)
s = path.read_text()
anchor = '<param name="fixed_delta_seconds" value="$(var fixed_delta_seconds)" />'
assert s.count(anchor) == 1
path.write_text(s.replace(anchor, anchor + '\n      <param name="rosa_physics_step_seconds" value="$(var rosa_physics_step_seconds)"/>'))
wall_arg = '<arg name="max_real_delta_seconds" default="0.05" />'
content = path.read_text()
if content.count(wall_arg) != 1:
    raise RuntimeError(f'Cannot identify wall clock pacing argument in {path}')
path.write_text(content.replace(wall_arg, wall_arg.replace('0.05', str(real_tick))))
path = Path('/opt/autoware/autoware_launch/share/autoware_launch/launch/e2e_simulator.launch.xml')
insert(path, '<launch>', default_arg + f'\n  <arg name="carla_world_step_seconds" default="{world_step}"/>')
s = path.read_text()
anchor = '<include file="$(find-pkg-share autoware_carla_interface)/launch/autoware_carla_interface.launch.xml">'
assert s.count(anchor) == 1
path.write_text(s.replace(anchor, anchor + '\n        <arg name="rosa_physics_step_seconds" value="$(var rosa_physics_step_seconds)"/>'
                         + '\n        <arg name="fixed_delta_seconds" value="$(var carla_world_step_seconds)"/>'))
