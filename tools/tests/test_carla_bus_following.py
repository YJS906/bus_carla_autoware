import sys
import math
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_following import following_speed_limit, predictive_following_speed_limit


def box(x, y, length=4., width=2.):
    return [(x-length/2, y-width/2), (x-length/2, y+width/2),
            (x+length/2, y+width/2), (x+length/2, y-width/2)]


def cap(bus, heading=(1, 0), velocity=(0, 0)):
    return following_speed_limit(box(0, 0), bus, (1, 0), heading, velocity, 20/3.6)


def test_slow_bus_occupying_forward_corridor_requires_braking():
    assert cap(box(12, 0, 10, 4)) == 0
    assert 0 < cap(box(20, 0, 10, 4)) < 20/3.6
    assert cap(box(60, 0, 10, 4)) == 20/3.6


def test_adjacent_bus_only_affects_car_after_body_enters_corridor():
    assert cap(box(15, 3.5, 10, 4)) == 20/3.6
    assert cap(box(15, 2.5, 10, 4)) < 20/3.6


def test_oncoming_crossing_and_bus_behind_do_not_get_following_priority():
    for heading in [(-1, 0), (0, 1)]:
        assert cap(box(12, 0, 10, 4), heading) == 20/3.6
    assert cap(box(-12, 0, 10, 4)) == 20/3.6


def test_moving_leader_and_rotation():
    assert cap(box(20, 0, 10, 4), velocity=(5, 0)) > cap(box(20, 0, 10, 4))
    rotate = lambda p: [(-y, x) for x, y in p]
    assert following_speed_limit(rotate(box(0, 0)), rotate(box(20, 0, 10, 4)),
                                 (0, 1), (0, 1), (0, 0), 20/3.6) == cap(box(20, 0, 10, 4))


def test_angled_adjacent_car_is_not_a_follower_of_the_long_bus():
    # Reproduce the S05/ring-entry deadlock: the adjacent car was 3.93 m
    # laterally separated but pointed 15 degrees toward the bus on a bend.
    angle = math.radians(-15)
    c, s = math.cos(angle), math.sin(angle)
    car = [(-3.5+c*x-s*y, 3.93+s*x+c*y) for x, y in box(0, 0, 3.705, 1.789)]
    assert following_speed_limit(car, box(0, 0, 10.273, 4.04),
                                 (c, s), (1, 0), (0, 0), 20/3.6) == 20/3.6
    # Moving that same car into the bus corridor must restore braking.
    intruding = [(x, y-2.0) for x, y in car]
    assert following_speed_limit(intruding, box(0, 0, 10.273, 4.04),
                                 (c, s), (1, 0), (0, 0), 20/3.6) == 0


def test_forecast_brakes_for_measured_merge_before_current_corridors_overlap():
    # Both bodies currently fit in parallel lanes. The bus is moving into the
    # follower's lane, so looking only at current lateral overlap is too late.
    args = (box(0, 0), box(13, 3.5, 10, 4), (1, 0), (1, 0),
            (0, 0), (13, 3.5), (4, 0), (1, -.5), 0., 0., 20/3.6)
    assert cap(args[1], velocity=(1, -.5)) == 20/3.6
    assert predictive_following_speed_limit(*args) == 0.
    parallel = list(args); parallel[7] = (1, 0)
    assert predictive_following_speed_limit(*parallel) == 20/3.6
    departing = list(args); departing[7] = (1, .5)
    assert predictive_following_speed_limit(*departing) == 20/3.6


def test_forecast_is_rotation_invariant_and_never_raises_current_ceiling():
    rotate = lambda p: [(-y, x) for x, y in p]
    original = predictive_following_speed_limit(
        box(0, 0), box(13, 3.5, 10, 4), (1, 0), (1, 0),
        (0, 0), (13, 3.5), (4, 0), (1, -.5), .01, -.04, 20/3.6)
    rotated = predictive_following_speed_limit(
        rotate(box(0, 0)), rotate(box(13, 3.5, 10, 4)), (0, 1), (0, 1),
        (0, 0), (-3.5, 13), (0, 4), (.5, 1), .01, -.04, 20/3.6)
    assert abs(original - rotated) < 1e-9
    assert original <= cap(box(13, 3.5, 10, 4), velocity=(1, -.5))


def test_stopped_follower_must_check_departure_before_releasing_hold():
    angle = math.radians(-15); c, s = math.cos(angle), math.sin(angle)
    car = [(-3.5+c*x-s*y, 3.93+s*x+c*y) for x, y in box(0, 0, 3.705, 1.789)]
    args = (car, box(0, 0, 10.273, 4.04), (c, s), (1, 0),
            (-3.5, 3.93), (0, 0))
    assert predictive_following_speed_limit(*args, (0, 0), (0, 0), 0, 0, 20/3.6) == 20/3.6
    assert predictive_following_speed_limit(*args, (2*c, 2*s), (0, 0), 0, 0, 20/3.6) == 0


def test_bus_trial_reserve_prevents_adjacent_follower_entering_planner_buffer():
    # Trial38: the adjacent follower stopped only0.36 m from the bus, inside
    # its0.75 m planning buffer. Both controllers then waited for each other.
    car, bus = box(0, 0), box(12, 3.36, 10, 4)
    args = (car, bus, (1, 0), (1, 0), (0, 0), 20/3.6)
    assert following_speed_limit(*args) == 20/3.6
    assert following_speed_limit(*args, lateral_clearance=.75) == 0
    assert following_speed_limit(car, box(20, 3.36, 10, 4), (1, 0), (1, 0),
                                 (0, 0), 20/3.6, lateral_clearance=.75) < 20/3.6
    # Parallel traffic with sufficient lateral space keeps its normal speed.
    assert following_speed_limit(car, box(12, 3.8, 10, 4), (1, 0), (1, 0),
                                 (0, 0), 20/3.6, lateral_clearance=.75) == 20/3.6
    assert predictive_following_speed_limit(
        car, bus, (1, 0), (1, 0), (0, 0), (12, 3.36),
        (4, 0), (0, 0), 0, 0, 20/3.6, lateral_clearance=.75) == 0


def test_turn_follower_reserves_space_until_tail_clears():
    from carla_bus_following import turn_follower_ceiling
    car = box(0., 0.)
    # Rotated bus with its tail still on the inbound lane.
    bus = [(10, -1), (14, -1), (14, 9), (10, 9)]
    assert turn_follower_ceiling(car, bus, (1, 0), 5.) == 1.5
    assert turn_follower_ceiling(car, bus, (1, 0), 1.) == 1.
    assert turn_follower_ceiling(car, [(x,y+3) for x,y in bus], (1, 0), 5.) == 5.
    assert turn_follower_ceiling(car, bus, (-1, 0), 5.) == 5.
    rotate = lambda points: [(-y,x) for x,y in points]
    assert turn_follower_ceiling(rotate(car), rotate(bus), (0, 1), 5.) == 1.5
