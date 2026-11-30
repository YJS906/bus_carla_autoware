"""Native directed lane topology for traffic that remains in its assigned zone."""
RING_ROADS = frozenset((36, 37, 2344, 38, 12, 34, 35, 2035))


def lane_key(waypoint):
    return waypoint.road_id, waypoint.section_id, waypoint.lane_id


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
    parser.add_argument('--traffic-seed', type=int, default=20261103,
                        help='Seed for traffic placement and Traffic Manager decisions')
    parser.add_argument('--ring-traffic-count', type=int,
                        help='Reserve this many same-direction continuous ring vehicles; remainder urban')
    parser.add_argument('--distributed-city-routes', action='store_true',
                        help='Distribute city NPC turns across legal branches near the course')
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
