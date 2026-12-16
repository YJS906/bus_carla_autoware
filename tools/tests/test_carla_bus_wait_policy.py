from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_wait_policy import ProgressWatchdog, native_signal_stop, traffic_wait_evidence


def test_equal_recorded_ros_timestamps_do_not_invalidate_long_red_wait():
    from carla_bus_wait_policy import evidence_age, source_age_ns
    now_ns = 700_950_010_444
    assert now_ns/1e9 - 700 - 950010444*1e-9 < 0  # recorded arithmetic defect
    age = source_age_ns(now_ns, 700, 950010444)
    assert age == 0
    reason = traffic_wait_evidence(factor(age=evidence_age(.02, age)), {(1, 2)}, [], 7.)
    watchdog = ProgressWatchdog()
    assert watchdog.observe(121., 0., reason)['kind'] == 'identified_traffic_wait'
    assert watchdog.progress_wall == 0.
    assert evidence_age(.02, source_age_ns(now_ns, 700, 950010445)) == float('inf')
    assert evidence_age(.02, source_age_ns(now_ns, 700, 350010444)) == .6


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


def test_turn_indicator_range_is_not_an_unknown_stop_but_unknown_stop_still_blocks():
    f = factor(module='traffic_light')
    f.update(factor(module='behavior_path_planner', distance=1.9555035829544067))
    turn = f['behavior_path_planner']['message']['factors'][0]
    for behavior in [6, 7]:
        turn['behavior'] = behavior
        assert traffic_wait_evidence(f, set(), [SIGNAL], 7.)['kind'] == 'native_signal'
    for behavior in [0, 2, 3]:
        turn['behavior'] = behavior
        assert traffic_wait_evidence(f, set(), [SIGNAL], 7.) is None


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


def test_negative_target_needs_physical_front_before_the_matching_line():
    import copy
    ego = copy.deepcopy(POSE)
    ego['position']['x'] = .9
    front = [(7.9, -1., 0.), (7.9, 1., 0.)]
    f = factor(module='traffic_light', distance=-.9)
    reason = traffic_wait_evidence(f, set(), [SIGNAL], 7., ego, front)
    assert reason['nominal_target_overshoot_m'] == pytest.approx(.9)
    assert reason['front_stop_line_gap_m'] == pytest.approx(.1)
    # No distance-only acceptance, crossed corner, other approach or stale factor.
    assert traffic_wait_evidence(f, set(), [SIGNAL], 7., ego) is None
    assert traffic_wait_evidence(f, set(), [SIGNAL], 7., ego,
                                 [(8.01, -1., 0.), (7.9, 1., 0.)]) is None
    assert traffic_wait_evidence(f, set(), [dict(SIGNAL, directions=[(-1., 0.)])],
                                 7., ego, front) is None
    f['traffic_light']['age'] = .6
    assert traffic_wait_evidence(f, set(), [SIGNAL], 7., ego, front) is None


def test_green_intersection_requires_both_tracked_risk_and_physical_stop():
    import copy
    ego = copy.deepcopy(POSE)
    ego['position']['x'] = .7
    front = [(7.7, -1., 0.), (7.7, 1., 0.)]
    green = dict(SIGNAL, state='Green')
    f = factor(distance=-.7)
    reason = traffic_wait_evidence(f, {(1, 2)}, [green], 7., ego, front)
    assert reason['kind'] == 'tracked_collision_risk'
    assert reason['physical_stop']['front_stop_line_gap_m'] == pytest.approx(.3)
    assert traffic_wait_evidence(f, set(), [green], 7., ego, front) is None
    assert traffic_wait_evidence(f, {(1, 2)}, [], 7., ego, front) is None
    f['intersection']['message']['factors'][0]['control_points'][0]['distance'] = -10.
    assert traffic_wait_evidence(f, {(1, 2)}, [green], 7., ego, front) is None


def test_far_geometry_is_reported_separately_but_active_or_stale_geometry_blocks():
    f = factor()
    f.update(factor(module='path_optimizer', distance=30.))
    reason = traffic_wait_evidence(f, {(1, 2)}, [], 7.)
    assert reason['ahead_geometry_stops'][0]['distances_m'] == [30.]
    f['path_optimizer']['age'] = .6
    assert traffic_wait_evidence(f, {(1, 2)}, [], 7.) is None
    f['path_optimizer']['age'] = 0.
    f['path_optimizer']['message']['factors'][0]['control_points'][0]['distance'] = -.7
    assert traffic_wait_evidence(f, {(1, 2)}, [], 7.) is None


def test_new_delivery_cannot_refresh_old_or_future_source_timestamp():
    from carla_bus_wait_policy import evidence_age
    assert evidence_age(.01, .6) == .6
    assert evidence_age(.6, .01) == .6
    assert evidence_age(.01, -.1) == float('inf')
    assert evidence_age(.01, float('nan')) == float('inf')


def test_clock_callback_can_catch_up_without_rewriting_source_or_ticking_world():
    from carla_bus_wait_policy import coherent_observation_clock, source_age_ns
    state = dict(clock=211_550_003_152, wall=0., pumps=0)
    stamp = 211_600_003_153
    def pump(remaining):
        assert 0 < remaining <= .1
        state.update(clock=stamp, wall=.05, pumps=state['pumps']+1)
    now = coherent_observation_clock(lambda: state['clock'], lambda: [stamp], pump,
                                     monotonic=lambda: state['wall'])
    assert now == stamp and state['pumps'] == 1
    assert source_age_ns(now, 211, 600003153) == 0


def test_clock_wait_is_bounded_and_genuinely_future_input_still_rejected():
    from carla_bus_wait_policy import coherent_observation_clock, evidence_age, source_age_ns
    state = dict(wall=0., pumps=0)
    def pump(remaining):
        state['wall'] += remaining
        state['pumps'] += 1
    now = coherent_observation_clock(lambda: 1_000_000_000, lambda: [2_000_000_000], pump,
                                     monotonic=lambda: state['wall'])
    assert now == 1_000_000_000 and state['wall'] == .1 and state['pumps'] == 1
    assert evidence_age(0., source_age_ns(now, 2, 0)) == float('inf')


def test_concurrent_geometry_is_explicit_and_cannot_outlive_verified_traffic_reason():
    f = factor(module='traffic_light')
    f.update(factor(module='path_optimizer', distance=-1.2))
    reason = traffic_wait_evidence(f, set(), [SIGNAL], 7., observe_concurrent_geometry=True)
    assert reason['kind'] == 'concurrent_traffic_and_geometry_stop'
    assert reason['geometry_resolved'] is False
    assert reason['traffic']['kind'] == 'native_signal'
    assert reason['current_geometry_stops'][0]['distances_m'] == [-1.2]
    watchdog = ProgressWatchdog()
    observation = watchdog.observe(180., 0., reason, allow_release_grace=False)
    assert observation['kind'] == 'observing_traffic_wait_with_geometry_stop'
    assert watchdog.progress_wall == 0.
    # A now-green light cannot hide the still-active boundary stop, even for
    # one release-grace cycle and even if the bus starts moving.
    clear = traffic_wait_evidence(f, set(), [dict(SIGNAL, state='Green')], 7.,
                                  observe_concurrent_geometry=True)
    assert clear is None
    with pytest.raises(RuntimeError):
        watchdog.observe(180.1, 0., clear, allow_release_grace=False, motion_confirmed=True)
    # A current geometry stop without independent traffic evidence never extends time.
    del f['traffic_light']
    assert traffic_wait_evidence(f, set(), [SIGNAL], 7.,
                                 observe_concurrent_geometry=True) is None


def test_concurrent_wait_rejects_stale_future_unknown_geometry_and_records_resolution():
    f = factor(module='traffic_light')
    f.update(factor(module='path_optimizer'))
    for age in [.6, -.05, float('inf')]:
        f['path_optimizer']['age'] = age
        assert traffic_wait_evidence(f, set(), [SIGNAL], 7.,
                                     observe_concurrent_geometry=True) is None
    f['path_optimizer']['age'] = 0.
    f['path_optimizer']['message']['factors'][0]['control_points'][0]['distance'] = float('nan')
    assert traffic_wait_evidence(f, set(), [SIGNAL], 7.,
                                 observe_concurrent_geometry=True) is None
    f['path_optimizer']['message']['factors'] = []
    reason = traffic_wait_evidence(f, set(), [SIGNAL], 7., observe_concurrent_geometry=True)
    assert reason['kind'] == 'native_signal' and 'current_geometry_stops' not in reason
    w = ProgressWatchdog()
    w.observe(180., 0., reason)
    assert w.observe(180.1, 0., None)['kind'] == 'traffic_release_pending'
    assert w.observe(183.5, 0., None, motion_confirmed=True)['kind'] == 'traffic_release_motion'
    assert w.observe(184., 184., None) is None


def test_recorded_154m_waits_have_safe_physical_front_but_overshot_nominal_target():
    import json
    cases = json.loads((Path(__file__).parent/'fixtures/bus_wait_154m.json').read_text())
    for case in cases:
        reason = traffic_wait_evidence(
            case['factors'], {tuple(i) for i in case['object_ids']}, case['signals'],
            7.3061648, case['ego_pose'], case['front_corners'])
        assert reason is not None
        physical = reason.get('physical_stop') or reason
        assert physical['front_stop_line_gap_m'] == pytest.approx(.0724893, abs=1e-5)
        assert physical['nominal_target_overshoot_m'] > .66
        # Physically crossing the line must never be relabelled a safe wait.
        crossed = [(x, y+.2, z) for x, y, z in case['front_corners']]
        assert traffic_wait_evidence(
            case['factors'], {tuple(i) for i in case['object_ids']}, case['signals'],
            7.3061648, case['ego_pose'], crossed) is None


def test_handover_warning_requires_fresh_nearby_boundary_stop():
    from types import SimpleNamespace as NS
    from carla_bus_wait_policy import handover_stop_reason
    stamp = NS(sec=39192, nanosec=952044071)
    point = NS(distance=-.96559667)
    factor = NS(detail='outside_drivable_area', control_points=[point])
    msg = NS(header=NS(stamp=stamp), factors=[factor])
    now = 39192952044071
    assert handover_stop_reason(msg, .24, now) == '경로 경계 여유 부족'
    assert not handover_stop_reason(None, 0, now)
    assert not handover_stop_reason(msg, .51, now)
    assert not handover_stop_reason(msg, 0, now + 500000001)
    assert not handover_stop_reason(msg, 0, now - 1)
    for dist in (-8., 3., float('nan')):
        point.distance = dist
        assert not handover_stop_reason(msg, 0, now)
    point.distance = 0.
    factor.detail = 'validated_boundary_stop_horizon'
    assert not handover_stop_reason(msg, 0, now)


def test_bus_signal_evidence_uses_configured_bumper_margin():
    signal = dict(SIGNAL, start=[7.4, -3., 0.], end=[7.4, 3., 0.])
    reason = traffic_wait_evidence(factor(module='traffic_light'), set(), [signal], 7.,
                                   signal_stop_margin=.4)
    assert reason['group_id'] == 7
    assert traffic_wait_evidence(factor(module='traffic_light'), set(), [signal], 7.,
                                 signal_stop_margin=1.5) is None
