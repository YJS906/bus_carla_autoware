"""Defensive following for TM cars approaching a wide, externally controlled bus.

Only a bus physically occupying the car's forward corridor is a lead vehicle.
This does not give the bus priority to merge into an unoccupied adjacent lane.
Units are metres and seconds; the result is a speed ceiling in m/s.
"""
import math


def planning_footprint_local_corners(vehicle_info, base_offset):
    """Project the deployed planner envelope into CARLA actor-local coordinates.

    CARLA's native box can be narrower than the measured conservative planner
    envelope. Following guards use both sets of vertices, never a smaller box.
    """
    names = ('wheel_base', 'wheel_tread', 'front_overhang', 'rear_overhang',
             'left_overhang', 'right_overhang')
    values = {name: float(vehicle_info[name]) for name in names}
    if any(not math.isfinite(v) or v < 0 for v in values.values()):
        raise ValueError('Invalid planner vehicle dimensions')
    if values['wheel_base'] <= 0 or values['wheel_tread'] <= 0:
        raise ValueError('Invalid planner wheel geometry')
    if len(base_offset) != 3 or not all(math.isfinite(v) for v in base_offset):
        raise ValueError('Invalid base_link offset')
    x, y, z = base_offset
    rear = x - values['rear_overhang']
    front = x + values['wheel_base'] + values['front_overhang']
    # Autoware left is CARLA negative y.
    left = y - values['wheel_tread'] / 2 - values['left_overhang']
    right = y + values['wheel_tread'] / 2 + values['right_overhang']
    return [(rear, left, z), (front, left, z),
            (front, right, z), (rear, right, z)]


class FollowingSpeedRecovery:
    """Bound propulsion recovery after a following ceiling; braking is immediate.

    A turning leader can leave the geometric following corridor in one sample.
    Restoring the full road speed at that instant makes TM accelerate abruptly.
    This limits only increases of the desired speed, never a safety decrease.
    Inputs/outputs are km/h; time is the simulator clock.
    """
    def __init__(self, recovery_acceleration_mps2=1.0):
        if not math.isfinite(recovery_acceleration_mps2) or recovery_acceleration_mps2 <= 0:
            raise ValueError('Expected a finite positive recovery acceleration')
        self.rate_kmh_per_second = 3.6 * recovery_acceleration_mps2
        self.previous = {}

    def update(self, actor_id, ceiling_kmh, sim_time, actual_speed_kmh=None):
        if not all(math.isfinite(v) and v >= 0 for v in (ceiling_kmh, sim_time)):
            raise ValueError('Invalid following ceiling or simulation time')
        if actual_speed_kmh is not None and (
                not math.isfinite(actual_speed_kmh) or actual_speed_kmh < 0):
            raise ValueError('Invalid measured NPC speed')
        previous = self.previous.get(actor_id)
        if previous is None:
            applied = ceiling_kmh
        else:
            last_time, last_ceiling = previous
            if sim_time < last_time:
                raise ValueError('Following recovery clock moved backwards')
            applied = min(ceiling_kmh, last_ceiling + self.rate_kmh_per_second * (sim_time-last_time))
        # TM also stops for lights and other NPCs while our following ceiling
        # remains at the road limit. Re-anchor at a measured standstill so a
        # subsequent green does not restore the whole road speed in one step.
        # A small launch allowance prevents a zero-target deadlock. This is a
        # desired-speed ramp, not a claim of hard physical acceleration control.
        if actual_speed_kmh is not None and actual_speed_kmh <= 0.2:
            applied = min(applied, actual_speed_kmh + self.rate_kmh_per_second * 0.25)
        self.previous[actor_id] = (sim_time, applied)
        return applied


def predictive_following_speed_limit(car_polygon, bus_polygon, car_heading, bus_heading,
                                    car_origin, bus_origin, car_velocity, bus_velocity,
                                    car_yaw_rate, bus_yaw_rate, nominal_speed,
                                    lateral_clearance=.25):
    """Apply the same following reserve to measured-motion forecasts over two seconds.

    Adjacent parallel cars retain their own lane. A turn signal alone gives no priority:
    only predicted physical entry into the follower corridor introduces a speed ceiling.
    Positions/velocities are world-frame; yaw rates are radians per second.
    """
    def forecast(points, origin, heading, velocity, rate, duration):
        angle = rate * duration
        c, s = math.cos(angle), math.sin(angle)
        vx, vy = velocity
        if abs(rate) > 1e-6:
            dx = (s * vx - (1 - c) * vy) / rate
            dy = ((1 - c) * vx + s * vy) / rate
        else:
            dx, dy = vx * duration, vy * duration
        ox, oy = origin
        moved = [(ox + dx + c * (x - ox) - s * (y - oy),
                  oy + dy + s * (x - ox) + c * (y - oy)) for x, y in points]
        return moved, (c * heading[0] - s * heading[1],
                       s * heading[0] + c * heading[1]), (c * vx - s * vy, s * vx + c * vy)

    ceiling = nominal_speed
    for duration in (0., .5, 1., 1.5, 2.):
        car, ch, _ = forecast(car_polygon, car_origin, car_heading, car_velocity,
                              car_yaw_rate, duration)
        bus, bh, bv = forecast(bus_polygon, bus_origin, bus_heading, bus_velocity,
                               bus_yaw_rate, duration)
        ceiling = min(ceiling, following_speed_limit(
            car, bus, ch, bh, bv, nominal_speed, lateral_clearance=lateral_clearance))
    return ceiling


def following_speed_limit(car_polygon, bus_polygon, car_heading, bus_heading,
                          bus_velocity, nominal_speed, lateral_clearance=.25):
    if not math.isfinite(lateral_clearance) or lateral_clearance < 0:
        raise ValueError('Lateral clearance must be finite and nonnegative')
    fx, fy = car_heading
    norm = math.hypot(fx, fy)
    fx, fy = fx / norm, fy / norm
    if fx * bus_heading[0] + fy * bus_heading[1] < math.cos(math.pi / 4):
        return nominal_speed
    def project(points):
        return ([x * fx + y * fy for x, y in points],
                [-x * fy + y * fx for x, y in points])
    car_x, car_y = project(car_polygon)
    bus_x, bus_y = project(bus_polygon)
    if (min(bus_y) > max(car_y) + lateral_clearance or
            max(bus_y) < min(car_y) - lateral_clearance or
            (min(bus_x) + max(bus_x)) <= (min(car_x) + max(car_x))):
        return nominal_speed
    # A car alongside a bus can point slightly toward it while following a curve.
    # Projecting the LONG bus on only the car heading then invents a leader.
    # Require overlap in the bus lateral frame as well; keep genuine followers
    # and cars already entering the bus corridor protected.
    bx, by = bus_heading
    bnorm = math.hypot(bx, by)
    bx, by = bx / bnorm, by / bnorm
    car_lateral = [-x * by + y * bx for x, y in car_polygon]
    bus_lateral = [-x * by + y * bx for x, y in bus_polygon]
    if (min(bus_lateral) > max(car_lateral) + lateral_clearance or
            max(bus_lateral) < min(car_lateral) - lateral_clearance):
        return nominal_speed
    gap = min(bus_x) - max(car_x)
    # Include reaction travel and equal-deceleration stopping distance. A 6 m
    # standstill gap gives TM's speed controller room before any physical contact.
    lead_speed = max(0., bus_velocity[0] * fx + bus_velocity[1] * fy)
    decel, reaction, standstill_gap = 2., 1., 6.
    safe_speed = max(0., math.sqrt(max(0., (decel * reaction) ** 2 +
        lead_speed ** 2 + 2 * decel * (gap - standstill_gap))) - decel * reaction)
    return min(nominal_speed, safe_speed)


def turn_follower_ceiling(car_polygon, bus_polygon, heading, nominal_speed, horizon=5.):
    """TM follower reserve until the turning bus tail clears its incoming lane.

    Only called for cars previously following the bus on its approach. Use the
    incoming lane frame even after the bus heading rotates away. Leave the
    ordinary following and TM collision checks intact.
    """
    fx, fy = heading
    magnitude = math.hypot(fx, fy)
    if not math.isfinite(magnitude) or magnitude < 1e-6 or not 0 < horizon < math.inf:
        raise ValueError('Invalid approach heading or time horizon')
    fx, fy = fx/magnitude, fy/magnitude

    def interval(vertices, x, y):
        values = [a*x+b*y for a,b in vertices]
        return min(values), max(values)

    left, right = interval(car_polygon, -fy, fx)
    lower, upper = interval(bus_polygon, -fy, fx)
    if upper < left or lower > right:
        return nominal_speed
    _, nose = interval(car_polygon, fx, fy)
    tail, _ = interval(bus_polygon, fx, fy)
    if tail < nose:
        return nominal_speed  # already alongside, leave collision handling to TM
    # Keep the projected nose behind the occupied corridor for one prediction
    # horizon. This limit can only reduce a traffic car's target speed.
    return min(nominal_speed, max(0., tail - nose - .5) / horizon)
