from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_wait_policy import ProgressWatchdog, native_signal_stop, traffic_wait_evidence


POSE = dict(position=dict(x=0., y=0., z=0.),
            orientation=dict(x=0., y=0., z=0., w=1.))
SIGNAL = dict(group_id=7, state='Red', start=[8., -3., 0.], end=[8., 3., 0.],
              directions=[(1., 0.)])


def factor(module='intersection', distance=0., age=0., uid=(1, 2)):
    return {module: dict(age=age, message=dict(factors=[dict(
        control_points=[dict(distance=distance, pose=POSE)],
        safety_factors=dict(factors=[dict(object_id=dict(uuid=list(uid)), is_safe=False,
                                         points=[dict(x=20., y=0., z=0.)],
                                         ttc_begin=12., ttc_end=15.)]))]))}


def test_only_matching_native_red_or_yellow_line_qualifies():
    assert native_signal_stop(POSE, [SIGNAL], 7.)['group_id'] == 7
    for change in [dict(state='Green'), dict(state='Unknown'),
                   dict(directions=[(-1., 0.)]),
                   dict(start=[20., -3., 0.], end=[20., 3., 0.]),
                   dict(start=[8., -3., 4.], end=[8., 3., 4.])]:
        assert native_signal_stop(POSE, [dict(SIGNAL, **change)], 7.) is None


def test_distant_unmatched_stale_and_missing_object_reasons_do_not_qualify():
    ids = {(1, 2)}
    assert traffic_wait_evidence(factor(), ids, [], 7.)['kind'] == 'tracked_collision_risk'
    for f in [factor(distance=20.), factor(distance=-1.), factor(age=.6)]:
        assert traffic_wait_evidence(f, ids, [], 7.) is None
    assert traffic_wait_evidence(factor(), set(), [], 7.) is None
    for change in [dict(is_safe=True), dict(ttc_begin=float('nan')), dict(points=[])]:
        f = factor()
        f['intersection']['message']['factors'][0]['safety_factors']['factors'][0].update(change)
        assert traffic_wait_evidence(f, ids, [], 7.) is None


def test_native_restart_suppression_requires_zero_distance_and_directed_window():
    signal = dict(SIGNAL, start=[8.64, -3., 0.], end=[8.64, 3., 0.])
    assert native_signal_stop(POSE, [signal], 7.) is None
    evidence = traffic_wait_evidence(factor(module='traffic_light'), set(), [signal], 7.)
    assert evidence['restart_suppression_gap_m'] == pytest.approx(.64)
    for distance in [.2, 1.]:
        assert traffic_wait_evidence(factor(module='traffic_light', distance=distance),
                                     set(), [signal], 7.) is None
    for change in [dict(state='Green'), dict(directions=[(-1., 0.)]),
                   dict(start=[7.36, -3., 0.], end=[7.36, 3., 0.]),
                   dict(start=[8.4, -3., 0.], end=[8.4, 3., 0.]),
                   dict(start=[9.1, -3., 0.], end=[9.1, 3., 0.]),
                   dict(start=[8.64, 4., 0.], end=[8.64, 6., 0.])]:
        assert native_signal_stop(POSE, [dict(signal, **change)], 7.,
                                   restart_suppression=True) is None


def test_geometry_or_other_stop_cannot_be_hidden_by_a_traffic_wait():
    for module in ['path_optimizer', 'out_of_lane', 'unknown_stop']:
        f = factor()
        f.update(factor(module=module))
        assert traffic_wait_evidence(f, {(1, 2)}, [], 7.) is None


def test_no_evidence_preserves_120_second_failure():
    w = ProgressWatchdog()
    assert w.observe(120., 0., None) is None
    with pytest.raises(RuntimeError):
        w.observe(120.01, 0., None)


def test_verified_wait_is_reported_without_resetting_progress_and_must_clear():
    w = ProgressWatchdog()
    reason = dict(kind='native_signal', group_id=7, state='Red')
    assert w.observe(130., 0., reason)['duration_wall_s'] == 130.
    assert w.progress_wall == 0.
    assert w.observe(132., 0., None)['kind'] == 'traffic_release_pending'
    with pytest.raises(RuntimeError):
        w.observe(133.01, 0., None)


def test_actual_restart_can_reach_original_one_metre_progress_threshold():
    w = ProgressWatchdog()
    w.observe(130., 0., dict(kind='tracked_collision_risk'))
    assert w.observe(134., 0., None, motion_confirmed=True)['kind'] == 'traffic_release_motion'
    assert w.observe(135., 135., None) is None
    assert w.last_normal_wall is None
    with pytest.raises(RuntimeError):
        w.observe(256., 135., None, motion_confirmed=True)


def test_diagnostic_fault_never_gets_release_grace():
    w = ProgressWatchdog()
    w.observe(130., 0., dict(kind='native_signal'))
    with pytest.raises(RuntimeError):
        w.observe(130.1, 0., None, allow_release_grace=False, motion_confirmed=True)
