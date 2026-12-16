"""Lane change coverage is required before reporting a minimum-speed pass."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import sys
import pytest

spec = importlib.util.spec_from_file_location(
    'lc_speed', Path(__file__).resolve().parents[1]/'audit_bus_lane_change_speed.py')
mod = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, carla=SimpleNamespace(Location=lambda x,y,z: (x,y,z))):
    spec.loader.exec_module(mod)


class Straight:
    name = 'straight'

    def get_waypoint(self, point):
        return SimpleNamespace(road_id=1, s=point[0])

    def get_waypoint_xodr(self, road, lane, s):
        point = SimpleNamespace(x=s, y=3.5*(-lane-1))
        return SimpleNamespace(transform=SimpleNamespace(location=point))


def run(offsets, speeds):
    rows = [dict(road=1, lane=-1 if y < .5 else -2, rear_xyz=(i,3.5*y,0.),
                 distance_m=i, speed_mps=v/3.6)
            for i,(y,v) in enumerate(zip(offsets,speeds))]
    return mod.audit(dict(map_name='straight', samples=rows), Straight())[0]


def test_dip_before_crossing_counts():
    result = run([0,.2,.55,.85,1], [9,12,17,16,8])
    assert result['boundary_kmh'] == pytest.approx(17)
    assert result['min_kmh'] == pytest.approx(12)
    assert result['meets_target'] is False


def test_partial_shift_is_inconclusive():
    assert run([.25,.6,.99], [17]*3)['meets_target'] is None


def test_stop_outside_shift_does_not_depress_speed():
    assert run([0,.3,.65,1], [0,16,16,0])['meets_target'] is True


def test_turn_preparation_limits_tight_turn_but_not_ring_entry():
    from carla_bus_route_policy import turn_preparation_zones
    points = [dict(route_distance_m=m, carla=dict(yaw_deg=yaw), road_id=road)
              for m, yaw, road in [(40, -450, 1), (60, 0, 2), (100, 0, 3), (120, 360, 4),
                                   (200, 0, 5), (234, -90, 6), (244, -90, 37)]]
    junctions = [(40, 65), (100, 125), (200, 239)]
    tight = (21., 65, pytest.approx(3.90882, abs=.001), 'tight_turn')
    assert turn_preparation_zones(points, junctions, 5) == [tight]


def test_ring_planning_speed_floors():
    from carla_bus_ring_policy import RingCollisionScene, TwoRingIncidents
    for scene in (RingCollisionScene, TwoRingIncidents):
        assert 20 <= scene.normal_prepare_speed * 3.6 < 21
        assert 10 <= scene.obstacle_prepare_speed * 3.6 <= scene.normal_prepare_speed * 3.6


def test_preparation_is_limited_to_next_ring_request():
    from carla_bus_route_policy import preparing_ring_shift
    shifts = [(0, 0., 65., 'first'), (-2, 662., 748., 'return')]
    assert not preparing_ring_shift(shifts, 0, 2.)
    assert not preparing_ring_shift(shifts, 1, 616.)
    assert preparing_ring_shift(shifts, 1, 618.)
    assert preparing_ring_shift(shifts, 1, 664.)
    assert not preparing_ring_shift(shifts, 1, 670.)
    assert not preparing_ring_shift(shifts, 2, 665.)
