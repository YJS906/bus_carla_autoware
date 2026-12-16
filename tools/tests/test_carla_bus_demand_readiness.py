"""Fresh-runtime departure must not wait for control before creating a route."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip('carla')
pytest.importorskip('rclpy')
from autoware_adapi_v1_msgs.msg import OperationModeState
from carla_bus_demand_policy import StopDemand
from carla_bus_demand_service import BusDemandService


@pytest.mark.parametrize('phase,odom_age,mode_age,stopped,transition,velocity,actuation_age,expected', [
    ('READY', .1, .1, True, False, 0., 100., True),
    ('READY', 3., .1, True, False, 0., .1, False),
    # Mode is latched and only changes on events; age alone is not disconnection.
    ('READY', .1, 100., True, False, 0., 100., True),
    ('READY', .1, .1, False, False, 0., .1, False),
    ('READY', .1, .1, True, True, 0., .1, False),
    ('READY', .1, .1, True, False, .05, .1, False),
    ('DRIVING', .1, .1, False, False, 2., 100., False),
    ('DRIVING', .1, .1, False, False, 2., .1, True),
    ('WAITING_AUTO', .1, .1, True, False, 0., 100., False),
])
def test_prepare_route_and_driving_require_different_inputs(
        phase, odom_age, mode_age, stopped, transition, velocity, actuation_age, expected):
    status={}
    demand=StopDemand('0:S02', 'S02', 61.371, waiting=1)
    node=SimpleNamespace(
        current_demand=demand, ego=object(), demands=[demand], stop_index=0,
        args=SimpleNamespace(g29_manual=False), manual_active=False, course_traffic=None,
        phase=phase, message='', diagnostic_paths={}, goal_id='S02', demo_signal_timing=None,
        received={'odom':100.-odom_age, 'mode':100.-mode_age},
        actuation_received=100.-actuation_age,
        last={'mode':SimpleNamespace(
            mode=OperationModeState.STOP if stopped else OperationModeState.AUTONOMOUS,
            is_in_transition=transition)},
        channel=SimpleNamespace(publish=lambda **row:status.update(row)),
        current_station='S01', waiting_counts={'S02':1}, passengers=SimpleNamespace(boarded=0),
        lap_count=0)
    with patch('carla_bus_demand_service.speed', return_value=velocity), \
            patch('carla_bus_demand_service.time.monotonic', return_value=100.):
        BusDemandService.ui(node)
    assert status['connected'] is expected
    assert status['phase']==phase
    assert status['total_waiting_passengers']==1


@pytest.mark.parametrize('station_cap,junction_cap,global_cap,expected', [
    (10.,None,30.,10.), (20.,None,30.,20.), (20.,10.,30.,10.),
    (20.,20.,30.,20.), (20.,None,15.,15.),
])
def test_station_and_junction_caps_preserve_the_lowest_limit(
        station_cap,junction_cap,global_cap,expected):
    demand=StopDemand('0:S02','S02',100.,waiting=1)
    node=SimpleNamespace(ego=object(),args=SimpleNamespace(station_slow_kmh=station_cap),
                         demands=[demand],stop_index=0,progress_m=60.,
                         diagnostic_paths={}, junction_approach_policy=SimpleNamespace(
                             cap=lambda p:junction_cap,phase=lambda p:'traversal'))
    with patch('carla_bus_demand_service.speed',return_value=30./3.6):
        cap,_=BusDemandService.adjust_course_speed_cap(node,global_cap,'urban')
    assert cap==expected
    assert demand.required
