"""Validate Rosa numerical integration timing without changing control timing."""
import math


def rosa_substeps(world_step, physics_step):
    """Return required substeps, rejecting unsupported or coarser integration."""
    if not (math.isfinite(world_step) and world_step > 0):
        raise ValueError("World step must be finite and positive")
    if not (math.isfinite(physics_step) and 0 < physics_step <= 0.005):
        raise ValueError("Rosa physics step must be finite, positive and at most 5 ms")
    count = math.ceil(world_step / physics_step - 1e-9)
    if not 1 <= count <= 16:
        raise ValueError("Rosa physics requires 1..16 substeps covering the world tick")
    return count


class GroundTruthSampling:
    """Keep the 20 Hz city-demo observation cadence on a finer physics clock."""

    def __init__(self, period):
        if not math.isfinite(period) or not 0 <= period <= .05:
            raise ValueError('Ground-truth sample period must be between 0 and 50 ms')
        self.period = period
        self.last = None

    def due(self, stamp):
        if not math.isfinite(stamp):
            raise ValueError('Invalid ground-truth timestamp')
        if self.last is not None and 0 <= stamp - self.last < self.period - 1e-7:
            return False
        self.last = stamp
        return True
