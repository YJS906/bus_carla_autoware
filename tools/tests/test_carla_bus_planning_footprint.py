"""Recorded narrow native-box release must retain the planner's full reserve."""
import json
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_following import planning_footprint_local_corners, predictive_following_speed_limit


def recorded_case():
    return json.loads((Path(__file__).parent / 'fixtures/bus_following_curve327.json').read_text())


def test_recorded_adjacent_follower_cannot_release_using_the_narrower_native_box():
    case = recorded_case()
    args = case['args']
    assert predictive_following_speed_limit(*args, lateral_clearance=.75) == 20 / 3.6
    c, s = args[3]
    bx, by, _ = case['base_offset']
    # Recorded base_link is in ROS; the helper returns actor-local CARLA points.
    actor_x = args[5][0] - (c * bx + s * by)
    actor_y = args[5][1] - (s * bx - c * by)
    native = list(args[1])
    for x, y, _ in planning_footprint_local_corners(case['vehicle_info'], case['base_offset']):
        args[1].append((actor_x + c * x + s * y, actor_y + s * x - c * y))
    assert args[1][:len(native)] == native  # The real body remains represented.
    cap_kmh = predictive_following_speed_limit(*args, lateral_clearance=.75) * 3.6
    assert 4.8 < cap_kmh < 5.2
    # A separated parallel lane must remain available to surrounding traffic.
    args[0] = [(x, y - 20.) for x, y in args[0]]
    args[4] = (args[4][0], args[4][1] - 20.)
    assert predictive_following_speed_limit(*args, lateral_clearance=.75) == 20 / 3.6


def test_invalid_planner_geometry_fails_instead_of_silently_using_the_native_box():
    case = recorded_case()
    for name, value in [('wheel_base', 0.), ('right_overhang', -1.), ('left_overhang', math.nan)]:
        info = dict(case['vehicle_info'], **{name: value})
        with pytest.raises(ValueError):
            planning_footprint_local_corners(info, case['base_offset'])
    with pytest.raises(ValueError):
        planning_footprint_local_corners(case['vehicle_info'], [0., math.inf, 0.])
