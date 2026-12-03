"""Deterministic sidewalk-release policy for ordinary crossing scenarios.

This governs pedestrians, never the bus or its safety functions. Once a walker
enters the road it must finish crossing; release checks apply only on the sidewalk.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleApproach:
    distance_to_crossing_m: float
    speed_mps: float
    approaching: bool = True


def safe_to_enter(vehicles, *, reaction_s=1.5, deceleration_mps2=1.0, clearance_m=5.0):
    """Reject manufactured cut-ins inside a vehicle's comfortable stopping range.

Distances must be measured from the front of the actual vehicle footprint to
its crossing conflict area, not from its centre to the pedestrian start point.
Missing/nonfinite data fails closed. This is scenario generation, not proof of
right of way or successful yielding.
"""
    if not all(math.isfinite(x) and x > 0 for x in (reaction_s,deceleration_mps2,clearance_m)):
        raise ValueError('Release parameters must be finite and positive')
    for vehicle in vehicles:
        distance, velocity = vehicle.distance_to_crossing_m, vehicle.speed_mps
        if not math.isfinite(distance) or not math.isfinite(velocity) or velocity < 0:
            return False
        # A departing vehicle can still occupy the crossing with its rear.
        # Heading away is not permission to walk into its current footprint.
        if distance <= 0:
            return False
        if not vehicle.approaching:
            continue
        stopping_range = velocity*reaction_s + velocity**2/(2*deceleration_mps2) + clearance_m
        if distance <= stopping_range:
            return False
    return True


def release_due(mode, route_gap_m, elapsed_since_first_s=0., ordinal=0, *, group_started=False):
    """Three explicit coverage cases; signed route gap prevents repeat after passing."""
    if mode not in ('before_arrival','approaching','group'):
        raise ValueError('Unknown crossing case')
    if not math.isfinite(route_gap_m) or ordinal < 0:
        return False
    lower, upper = (55.,85.) if mode=='before_arrival' else (25.,50.)
    # Multiple walkers keep the same stagger even in an isolated before-arrival
    # locomotion bench. A single walker (ordinal zero) is unchanged.
    if ordinal > 0:
        # Once a group starts, a member who yielded to passing traffic may
        # finish in the next safe gap. Never start a new group after the bus.
        eligible = route_gap_m > 0 or (mode == 'group' and group_started)
        return eligible and math.isfinite(elapsed_since_first_s) and elapsed_since_first_s >= ordinal*2.
    return lower <= route_gap_m <= upper


def moving_approach_window(distance_to_crossing_m, speed_mps, *, release_lead_s=0.):
    """Start an approach case while ego is moving with comfortable stop room.

    Fixed route gaps released the walkers while ego waited at an earlier red
    light or bus stop, giving no actual yielding coverage. Use physical distance
    to the crossing, retaining the safe_to_enter stopping model plus 2 m reserve.
    Other traffic must still independently pass safe_to_enter before release.
    """
    # For a staggered group, reserve travel during the remaining release
    # schedule before starting the first walker. Every release still passes
    # safe_to_enter independently; this never licenses a closer cut-in.
    if not all(math.isfinite(x) for x in (distance_to_crossing_m, speed_mps, release_lead_s)):
        return False
    if release_lead_s < 0:
        return False
    if speed_mps < 0.5:
        return False
    stopping_range = 1.5*speed_mps + speed_mps**2/2.0 + 5.0
    lead_distance = speed_mps * release_lead_s
    lower = stopping_range + 2.0 + lead_distance
    upper = max(stopping_range + 4.0, 6.0*speed_mps + 5.0) + lead_distance
    return lower <= distance_to_crossing_m <= upper


def midblock_approach_window(route_gap_m, footprint_gap_m, speed_mps):
    """Stage the crossing ahead of a moving bus with room for a firm stop."""
    if not all(map(math.isfinite, (route_gap_m, footprint_gap_m, speed_mps))):
        return False
    if not 0 < route_gap_m < 40 or speed_mps < 1.2:
        return False
    stopping_room = 0.8 * speed_mps + speed_mps**2 / (2 * 3.0) + 2.0
    # A brisk, pre-staged incursion with 2.6 s of travel and 2.5 m of space.
    # The independent reaction/braking lower bound and other traffic still veto it.
    return stopping_room < footprint_gap_m <= 2.6 * speed_mps + 2.5


def missing_crossings(walker_ids, events, laps):
    """Every owned walker must physically finish once per requested circuit."""
    finished={(e['id'],e['cycle']) for e in events if e['event']=='finished'}
    return [(actor_id,cycle) for cycle in range(laps) for actor_id in walker_ids
            if (actor_id,cycle) not in finished]
