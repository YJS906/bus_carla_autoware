"""Pure route-graph policy for leaving a passed station in the non-service lap."""


def station_exit_preferences(sections, endpoints, station, protected=()):
    """Choose a connected exit chain to the next forced route segment.

    Keep unpassed stations untouched. Only the next three route sections are
    considered; this is not a broad route rewrite or a lane-change approval.
    """
    start = next((i for i, s in enumerate(sections) if station in s['lanes']), None)
    if start is None:
        return {}
    finish = None
    for i in range(start + 1, min(len(sections), start + 4)):
        if set(sections[i]['lanes']).intersection(protected):
            return {}
        if len(sections[i]['lanes']) == 1:
            finish = i
            break
    if finish is None:
        return {}
    target = sections[finish]['lanes'][0]
    selected = {}
    for i in range(finish - 1, start - 1, -1):
        candidates = [lane for lane in sections[i]['lanes']
                      if endpoints[lane][1] == endpoints[target][0]]
        if not candidates:
            return {}
        preferred = sections[i]['preferred']
        target = preferred if preferred in candidates else candidates[0]
        selected[i] = target
    return {i: lane for i, lane in selected.items() if sections[i]['preferred'] != lane}


class CentralUrbanMergePolicy:
    """Slow the short S04 exit before selecting the bus's lane-change geometry.

    Road 1 is the S04 approach; road 0 is the next straight before the mandatory
    left turn. Intermediate junction road IDs vary with the chosen lane.
    This only lowers the speed ceiling; Autoware still plans and approves motion.
    """
    def __init__(self):
        self.active = False
        self.completed = False
        self.aligned_since = None

    def observe(self, road, lane, offset, heading_error, sim_time, station_passed=False):
        if not self.completed and road == 1:
            self.active = True
        aligned = station_passed and road in (1, 0) and lane == 1 and abs(offset) < .65 and abs(heading_error) < .08
        if self.active and aligned:
            if self.aligned_since is None:
                self.aligned_since = sim_time
            elif sim_time - self.aligned_since >= 1.0:
                self.active = False
                self.completed = True
        else:
            self.aligned_since = None
        return 10.0 if self.active else None


class JunctionApproachPolicy:
    """Cautious junction approach followed by a bounded clearing speed.

    A crossing vehicle can start after an earlier clear prediction. Reduce the
    approach speed while retaining every Autoware collision/stop decision.
    Distances use the directed course reference, so parallel/elevated roads do
    not activate this policy through Euclidean proximity.
    """
    cap_kmh = 10.0
    traversal_cap_kmh = 10.0
    approach_m = 30.0
    clearance_m = 5.0

    def __init__(self, reference, length, approach_kmh=10.0, traversal_kmh=10.0, *, approach_exit=False):
        import math
        maximum = 30 if approach_exit else 20
        if not all(math.isfinite(v) and 0 < v <= maximum for v in (approach_kmh, traversal_kmh)):
            raise ValueError(f'Junction speed ceilings must be finite and in (0,{maximum}] km/h')
        self.cap_kmh = approach_kmh
        self.traversal_cap_kmh = traversal_kmh
        if not math.isfinite(length) or length <= 0:
            raise ValueError('Expected a finite positive course length')
        self.length = length
        points = []
        for point in reference:
            distance = point['route_distance_m']
            if not math.isfinite(distance) or not 0 <= distance <= length:
                raise ValueError('Invalid course distance')
            if points and distance < points[-1]['route_distance_m']:
                raise ValueError('Course reference must be ordered')
            if points and distance == points[-1]['route_distance_m']:
                # Retain a junction flag at either side of a segment boundary.
                points[-1] = dict(points[-1], junction=points[-1]['junction'] or point['junction'])
            else:
                points.append(point)
        if len(points) < 2 or points[0]['route_distance_m'] != 0 or abs(points[-1]['route_distance_m']-length) > .01:
            raise ValueError('Expected a complete closed course reference')
        raw = []
        self.junctions = []
        start = None
        for i, point in enumerate(points):
            if point['junction'] and start is None:
                start = points[max(0, i-1)]['route_distance_m']
            if start is not None and (not point['junction'] or i == len(points)-1):
                self.junctions.append([start, point['route_distance_m']+self.clearance_m])
                raw.append((start-self.approach_m, point['route_distance_m']+self.clearance_m))
                start = None
        self.intervals = []
        for begin, end in raw:
            if self.intervals and begin <= self.intervals[-1][1]:
                self.intervals[-1][1] = max(end, self.intervals[-1][1])
            else:
                self.intervals.append([begin, end])

    def phase(self, progress_m):
        import math
        if not math.isfinite(progress_m) or progress_m < 0:
            raise ValueError('Invalid directed course progress')
        local = progress_m % self.length
        # Once inside, allow the existing curve/collision planners to clear the
        # junction under its selected ceiling. A blanket4km/h cap can leave the long
        # bus occupying the conflict area through the next signal phases.
        # This only selects an upper bound: signals, obstacles and station stops
        # retain authority, and no throttle or steering is commanded here.
        if any(begin <= local+offset <= end
               for begin, end in self.junctions for offset in (-self.length, 0., self.length)):
            return 'traversal'
        if any(begin <= local+offset <= end
               for begin, end in self.intervals for offset in (-self.length, 0., self.length)):
            return 'approach'
        return None

    def cap(self, progress_m):
        return {'traversal': self.traversal_cap_kmh, 'approach': self.cap_kmh,
                None: None}[self.phase(progress_m)]

    def configuration(self):
        return dict(cap_kmh=self.cap_kmh, traversal_cap_kmh=self.traversal_cap_kmh,
                    junction_intervals_m=self.junctions, approach_m=self.approach_m,
                    clearance_m=self.clearance_m, course_intervals_m=self.intervals,
                    source='directed route junction flags; speed ceiling only')


def turn_preparation_zones(reference, junctions, clearance_m):
    """Apply approach caps only to tight turns, leaving ring entry to the planner."""
    import math
    zones = []
    for start, end in junctions:
        exit_m = end - clearance_m
        section = [p for p in reference if start <= p['route_distance_m'] <= exit_m]
        if len(section) < 2:
            continue
        yaw = [p['carla']['yaw_deg'] for p in section]
        turn = abs((yaw[-1] - yaw[0] + 180.) % 360. - 180.)
        if turn < 55.:
            continue
        # Slow before a tight turn where a late yield can consume the remaining
        # stopping distance. Leave the existing station approach constraint intact.
        if exit_m - start <= 23.:
            # Use the mean bend radius for anticipation. Autoware checks the
            # local curvature, steering rate and any lower target independently.
            radius = (exit_m - start) / math.radians(turn)
            ceiling = min(20./3.6, math.sqrt(1.2 * radius))
            zones.append((start - 19., end, ceiling, 'tight_turn'))
    return zones


def preparing_ring_shift(transitions, step, native_s):
    """Anticipate a requested shift on the next straight, without commanding acceleration."""
    if not 0 <= step < len(transitions):
        return False
    _, begin, _, _ = transitions[step]
    return 0 < begin and begin - 45. <= native_s <= begin + 5.
