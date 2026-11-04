"""Run in the CARLA/ROS runtime; verify manual departures never request AUTO."""
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from carla_bus_demand_service import BusDemandService, OperationModeState
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(f'CARLA/ROS runtime required: {exc}')


class ManualEngageTest(unittest.TestCase):
    def node(self, states):
        def mode(number, enabled=True, transition=False):
            return SimpleNamespace(mode=number, is_autoware_control_enabled=enabled,
                                   is_in_transition=transition, is_autonomous_mode_available=True)
        node = SimpleNamespace(args=SimpleNamespace(manual_engage=True),
                               last={'mode': mode(OperationModeState.STOP)}, received={},
                               actuation_received=time.monotonic(),
                               goal_id='S03', goal_cycle=0, case_running=False,
                               event=Mock(), sample_passengers=Mock(), commands=Mock(),
                               observe=Mock(), ui=Mock(), call=Mock(side_effect=AssertionError('AUTO requested')))
        node.until = lambda predicate, *_: self.assertTrue(predicate())
        def spin(_):
            number, enabled, transition, age = next(states)
            node.last['mode'] = mode(number, enabled, transition)
            node.received['mode'] = time.monotonic()-age
        node.spin = Mock(side_effect=spin)
        return node

    def test_waits_for_fresh_enabled_completed_operator_transition(self):
        auto, stop = OperationModeState.AUTONOMOUS, OperationModeState.STOP
        node = self.node(iter([(stop, True, False, 0), (auto, True, True, 0),
                               (auto, False, False, 0), (auto, True, False, 5),
                               (auto, True, False, 0)]))
        BusDemandService.start_autonomous(node)
        self.assertEqual(node.spin.call_count, 5)
        self.assertEqual(node.commands.call_count, 5)
        self.assertTrue(node.case_running)
        self.assertEqual(node.phase, 'DRIVING')
        node.call.assert_not_called()

    def test_restart_waits_for_operator_again(self):
        auto, stop = OperationModeState.AUTONOMOUS, OperationModeState.STOP
        node = self.node(iter([(stop, True, False, 0), (auto, True, False, 0),
                               (stop, True, False, 0), (auto, True, False, 0)]))
        BusDemandService.start_autonomous(node)
        BusDemandService.start_autonomous(node)
        self.assertEqual(node.spin.call_count, 4)
        node.call.assert_not_called()

    def test_input_failure_aborts_wait_without_engaging(self):
        node = self.node(iter([(OperationModeState.STOP, True, False, 0)]))
        node.observe.side_effect = RuntimeError('Stale input: odom')
        with self.assertRaisesRegex(RuntimeError, 'Stale input'):
            BusDemandService.start_autonomous(node)
        self.assertFalse(node.case_running)
        node.call.assert_not_called()


if __name__ == '__main__':
    unittest.main()
