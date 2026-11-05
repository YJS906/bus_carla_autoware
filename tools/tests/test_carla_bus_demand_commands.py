"""Exercise the actual bell command handler without a ROS graph or vehicle control."""
from pathlib import Path
import queue
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip('carla')
pytest.importorskip('rclpy')
from carla_bus_demand_policy import StopDemand
from carla_bus_demand_service import BusDemandService


@pytest.mark.parametrize('remaining', [29.70079734508778, 30., 30.01])
def test_bell_command_cannot_change_route_or_latch_next_stop_inside_cutoff(remaining):
    stops = [StopDemand('0:S04', 'S04', 215.744), StopDemand('0:S05', 'S05', 384.092)]
    commands = queue.Queue()
    commands.put({'action': 'bell', 'source': 'button'})
    events = []
    node = SimpleNamespace(
        channel=SimpleNamespace(commands=commands), args=SimpleNamespace(random_bell_seed=None, laps=1),
        phase='DRIVING', ego=object(), demands=stops, stop_index=0,
        progress_m=215.744-remaining, length=2000., current_demand=stops[0],
        comparison=[{'cycle': 0}, {'cycle': 0}], by_id={'S08': {'route_distance_m': 1700.}},
        result={'bell_events': []}, message='',
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2836650042269)),
        event=lambda event, **row: events.append((event, row)))
    before = BusDemandService.select_goal(node)
    with patch('carla_bus_demand_service.speed', return_value=2.):
        assert not BusDemandService.commands(node)
    row = node.result['bell_events'][0]
    if remaining <= 30.:
        assert row['outcome'] == 'too_late'
        assert row['station'] is None and row['ignored_station'] == 'S04'
        assert '무시' in node.message
        assert not any(stop.required for stop in stops)
        assert BusDemandService.select_goal(node) == before
    else:
        assert row['outcome'] == 'accepted' and stops[0].bell
        assert BusDemandService.select_goal(node) == ('S04', 0)
    assert row['remaining_m'] == pytest.approx(remaining)
    assert row['acceptance_distance_m'] == 30.
    assert not stops[1].bell
    assert events == [('bell_request', row)]
