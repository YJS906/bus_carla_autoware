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
        phase='DRIVING', presentation=False, ego=object(), demands=stops, stop_index=0,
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


def test_s05_prefers_connected_exit_and_preserves_downstream_merge():
    from autoware_planning_msgs.msg import LaneletPrimitive, LaneletSegment, LaneletRoute

    route = LaneletRoute()
    for inner, outer in [(3547, 3597), (26197, 26226), (3345, 3351), (3290, 3325)]:
        segment = LaneletSegment()
        segment.primitives = [LaneletPrimitive(id=i, primitive_type='lane') for i in (inner, outer)]
        segment.preferred_primitive = segment.primitives[0]
        route.segments.append(segment)
    def apply_request(client, request, name):
        for section, preferred in zip(route.segments, request.preferred_primitives):
            section.preferred_primitive = preferred
    def wait(predicate, timeout, description):
        assert predicate()
    node = SimpleNamespace(last={'route': route}, lane_endpoints={3597: (1, 2), 26226: (2, 3), 3351: (3, 4)},
                           preferred_client=None, call=apply_request, until=wait, event=lambda *a, **kw: None)
    BusDemandService.prefer_s05_exit(node)
    assert [s.preferred_primitive.id for s in route.segments] == [3597, 26226, 3351, 3290]


def test_s05_merge_speed_request_is_cleared_after_approach():
    from builtin_interfaces.msg import Time
    messages, clears = [], []
    node = SimpleNamespace(current_demand=SimpleNamespace(station='S05', required=True, distance_m=384.),
                           progress_m=310., limit_sent=False, turn_zones=[], last_service_cap=None,
                           args=SimpleNamespace(s06_autoware=False),
                           get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
                           limit_pub=SimpleNamespace(publish=messages.append),
                           clear_limit_pub=SimpleNamespace(publish=clears.append), event=lambda *a, **kw: None)
    BusDemandService.update_station_approach_speed(node, SimpleNamespace(road_id=0))
    BusDemandService.update_station_approach_speed(node, SimpleNamespace(road_id=0))
    assert len(messages) == 1 and messages[0].max_velocity == pytest.approx(1.85)
    node.progress_m = 371.
    BusDemandService.update_station_approach_speed(node, SimpleNamespace(road_id=0))
    assert len(clears) == 1 and clears[0].command and clears[0].sender == messages[0].sender
    assert not node.limit_sent
