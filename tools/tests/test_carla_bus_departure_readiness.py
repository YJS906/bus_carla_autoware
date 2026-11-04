"""Departure-rate regression; run in the CARLA/ROS runtime."""
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock, patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from carla_bus_lap import BusLap, OperationModeState
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(f'CARLA/ROS runtime required: {exc}')


class DepartureReadinessTest(unittest.TestCase):
    def run_departure(self, hz=10., available=True, actuation=True, stale=False):
        clock = [100.]
        next_arrival = [100. + 1./hz]
        mode = SimpleNamespace(is_autonomous_mode_available=available,
            is_autoware_control_enabled=True, mode=OperationModeState.AUTONOMOUS,
            is_in_transition=False)
        node = SimpleNamespace(args=SimpleNamespace(random_bell_seed=20261103),
            last={'mode': mode}, received={'trajectory': 0.},
            trajectory_arrivals=deque(maxlen=256), actuation_received=0.,
            event=Mock(), call=Mock(), auto_client=object(), case_running=False)
        def spin(_):
            # Two 10 Hz messages between outer polls: the previous counter
            # observed only one, incorrectly reporting 5 Hz.
            clock[0] += .2
            while next_arrival[0] <= clock[0] + 1e-9:
                receipt = next_arrival[0] - (1. if stale else 0.)
                node.trajectory_arrivals.append(receipt)
                node.received['trajectory'] = receipt
                next_arrival[0] += 1./hz
            if actuation:
                node.actuation_received = clock[0]
        node.spin = spin
        node.until = lambda predicate, *_: self.assertTrue(predicate())
        with patch('carla_bus_lap.time.monotonic', side_effect=lambda: clock[0]):
            if hz < 6. or not available or not actuation or stale:
                with self.assertRaisesRegex(RuntimeError, 'sustain departure readiness'):
                    BusLap.start_autonomous(node)
                node.call.assert_not_called()
            else:
                BusLap.start_autonomous(node)
                node.call.assert_called_once()
                event = next(c for c in node.event.call_args_list if c.args[0]=='departure_readiness')
                self.assertAlmostEqual(event.kwargs['trajectory_rate_wall_hz'], hz)
                self.assertGreaterEqual(event.kwargs['waited_wall_s'], 10.)
                self.assertGreaterEqual(event.kwargs['stable_wall_s'], 2.)

    def test_counts_callbacks_between_polls(self): self.run_departure()
    def test_rejects_true_low_rate(self): self.run_departure(hz=5.)
    def test_rejects_unavailable_auto(self): self.run_departure(available=False)
    def test_rejects_stale_actuation(self): self.run_departure(actuation=False)
    def test_rejects_stale_trajectory(self): self.run_departure(stale=True)

if __name__ == '__main__': unittest.main()
