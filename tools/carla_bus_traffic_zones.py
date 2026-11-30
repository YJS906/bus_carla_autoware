"""Native directed lane topology for traffic that remains in its assigned zone."""
RING_ROADS = frozenset((36, 37, 2344, 38, 12, 34, 35, 2035))


def lane_key(waypoint):
    return waypoint.road_id, waypoint.section_id, waypoint.lane_id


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
