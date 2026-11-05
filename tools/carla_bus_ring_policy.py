"""Keep Town05 road 37 in the inner first lane, without cruising lane changes."""


class RingPolicy:
    def __init__(self, speed_cap_kmh=20.):
        import math
        if not math.isfinite(speed_cap_kmh) or not 0 < speed_cap_kmh <= 50:
            raise ValueError('Ring speed ceiling must be finite and in (0,50] km/h')
        self.speed_cap_kmh = speed_cap_kmh
        self.stage = 'inner_cruise'

    def observe(self, s, lane, offset, heading_error, sim_time):
        # Mission and preferred primitive already select lane -1. Never request
        # an outer excursion or a compensating return maneuver.
        if s >= 130 and lane != -1:
            raise RuntimeError('First-lane ring route departed its lane; stop diagnostic')
        if s >= 130 and abs(offset) > 1.2:
            raise RuntimeError('First-lane tracking offset exceeds 1.2 m; stop before lane departure')
        return None

    def accepted(self, lane):
        if lane != -1:
            raise ValueError('Only the inner first lane is allowed on the ring')

    def cap_kmh(self, s):
        # Keep the limit through the curve; the former s=130 release accelerated
        # the bus just as it entered the first bend.
        return self.speed_cap_kmh
