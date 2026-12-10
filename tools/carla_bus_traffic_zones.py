"""Native directed lane topology for traffic that remains in its assigned zone."""
import math


RING_ROADS = frozenset((36, 37, 2344, 38, 12, 34, 35, 2035))


def lane_key(waypoint):
    return waypoint.road_id, waypoint.section_id, waypoint.lane_id


class RedSignalApproaches:
    """NPC speed ceilings on the directed lane of a native red stop waypoint."""
    deceleration_mps2 = 1.0
    stopping_gap_m = 1.5
    response_time_s = 0.5

    def __init__(self, lights):
        self.stops = {}
        self.active_red = {}
        for light in lights:
            for waypoint in light.get_stop_waypoints():
                self.stops.setdefault(lane_key(waypoint), []).append((waypoint.s, light))
                self.index_upstream(waypoint, light)

    def index_upstream(self, waypoint, light):
        # The same city approach can change OpenDRIVE road IDs a few metres
        # before its red line. Carry the distance across unique directed
        # continuations, stopping at a junction or a choice of exits.
        # The fastest surrounding traffic is capped at 40 km/h; include
        # the front overhang when searching for a braking approach.
        step = 2.0
        reach = (40.0 / 3.6) ** 2 / (2 * self.deceleration_mps2) + 5.0
        seen = {lane_key(waypoint)}
        for index in range(1, math.ceil(reach / step) + 1):
            predecessors = waypoint.previous(step)
            if len(predecessors) != 1 or predecessors[0].is_junction:
                return
            before = predecessors[0]
            successors = before.next(step)
            if len(successors) != 1 or lane_key(successors[0]) != lane_key(waypoint):
                return
            key = lane_key(before)
            if key != lane_key(waypoint):
                if key in seen:
                    return
                seen.add(key)
                sign = -1 if before.lane_id > 0 else 1
                virtual_stop_s = before.s + sign * index * step
                self.stops.setdefault(key, []).append((virtual_stop_s, light))
            waypoint = before

    def approach(self, waypoint, front_extent, nominal_kmh, actor_id=None):
        # OpenDRIVE positive lanes travel towards decreasing reference s.
        direction = -1 if waypoint.lane_id > 0 else 1
        nearest = None
        for stop_s, light in self.stops.get(lane_key(waypoint), ()):
            distance = direction * (stop_s - waypoint.s)
            if distance < 0 or (nearest and distance >= nearest[0]):
                continue
            nearest = distance, light
        if nearest is None or str(nearest[1].get_state()) != 'Red':
            self.active_red.pop(actor_id, None)
            return None
        distance, light = nearest
        gap = distance - front_extent
        # If the front had already crossed when red was first observed,
        # leave junction clearance to TM. A vehicle already approaching on
        # red must continue to hold if its front edges across the line.
        if gap < 0 and self.active_red.get(actor_id) != light.id:
            return None
        free = max(0.0, gap - self.stopping_gap_m)
        a = self.deceleration_mps2
        response = a * self.response_time_s
        cap = 3.6 * (math.sqrt(response**2 + 2 * a * free) - response)
        if cap >= nominal_kmh:
            return None
        if actor_id is not None:
            self.active_red[actor_id] = light.id
        return dict(light_id=light.id, front_distance_m=gap, ceiling_kmh=cap)


def through_exit(incoming, choices):
    """Prefer a legal straight continuation when its junction exit is unambiguous."""
    straight = []
    for choice in choices:
        exit_wp = choice
        for _ in range(20):
            if not exit_wp.is_junction:
                delta = abs((exit_wp.transform.rotation.yaw - incoming.transform.rotation.yaw
                             + 180.) % 360. - 180.)
                if delta <= 20.:
                    straight.append((delta, lane_key(choice), choice.s, choice))
                break
            following = exit_wp.next(3.)
            if len(following) != 1:
                break
            exit_wp = following[0]
    return min(straight, key=lambda item: item[:3])[-1] if straight else None


def continuing_lanes(graph, allowed):
    """Keep lanes with an infinite legal continuation inside the allowed set.

    Iteratively remove dead ends, including connectors that inevitably lead out
    of the zone. No lane changes, reversed edges or teleportation are invented.
    """
    viable=set(graph)&set(allowed)
    while True:
        following={key for key in viable if set(graph[key])&viable}
        if following==viable:return viable
        viable=following


def zone_lane_sets(wmap):
    graph={}
    for entry,exit in wmap.get_topology():
        key=lane_key(entry)
        graph.setdefault(key,set()).update(lane_key(w) for w in exit.next(2.) if lane_key(w)!=key)
    return {
        'urban':continuing_lanes(graph,{k for k in graph if k[0] not in RING_ROADS}),
        'ring':continuing_lanes(graph,{k for k in graph if k[0] in RING_ROADS and k[2]<0})}


def add_course_traffic_arguments(parser):
    parser.add_argument('--presentation-traffic', action='store_true',
                        help='Reuse the S06 demonstration traffic and walker layout on a full lap')
    parser.add_argument('--traffic-seed', type=int, default=20261103,
                        help='Seed for traffic placement and Traffic Manager decisions')
    parser.add_argument('--ring-traffic-count', type=int,
                        help='Reserve this many same-direction continuous ring vehicles; remainder urban')
    parser.add_argument('--distributed-city-routes', action='store_true',
                        help='Distribute city NPC turns across legal branches near the course')
    parser.add_argument('--smooth-npc-red-approaches', action='store_true',
                        help='Ease NPC speed before native red signals on their own approach lanes')
    parser.add_argument('--city-through-traffic', action='store_true',
                        help='Two of every three urban vehicles prefer legal straight junction exits')


def validate_course_traffic_arguments(parser, args):
    if args.city_through_traffic and (not args.distributed_city_routes or args.ring_traffic_count is None):
        parser.error('--city-through-traffic requires distributed city routes and a ring count')
    if args.ring_traffic_count is not None and (not args.with_traffic or
            args.traffic_count is None or not 0 <= args.ring_traffic_count <= args.traffic_count):
        parser.error('--ring-traffic-count requires traffic-count and must lie within it')
    if not 0 <= args.traffic_seed <= 4294967295:
        parser.error('--traffic-seed must be in [0,4294967295]')
