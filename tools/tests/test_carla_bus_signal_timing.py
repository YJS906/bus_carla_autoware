import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from carla_bus_signal_timing import SignalTimingProfile


class SignalTimingTests(unittest.TestCase):
    def light(self, identity=1, green=10.):
        light = Mock(id=identity)
        light.get_opendrive_id.return_value = str(identity)
        light.get_green_time.return_value = green
        light.get_yellow_time.return_value = 3.
        light.get_red_time.return_value = 2.
        light.is_frozen.return_value = False
        light.set_green_time.side_effect = lambda v: setattr(light.get_green_time, 'return_value', v)
        return light

    def test_fixed_phase_duration_restores_without_phase_forcing(self):
        light = self.light(); report = {}
        profile = SignalTimingProfile([light], 30., report, refresh=lambda: None)
        profile.apply()
        self.assertEqual(light.get_green_time(), 30.)
        self.assertTrue(report['applied'])
        profile.restore(); profile.restore()
        self.assertEqual(light.get_green_time(), 10.)
        self.assertTrue(report['restored'])
        for name in ('set_state', 'freeze', 'set_red_time', 'set_yellow_time', 'reset_group'):
            getattr(light, name).assert_not_called()

    def test_partial_application_failure_restores_every_touched_signal(self):
        first, second = self.light(), self.light(2)
        original = second.set_green_time.side_effect
        def fail(value):
            original(value)
            if value == 30.: raise RuntimeError('RPC failed after application')
        second.set_green_time.side_effect = fail
        report = {}; profile = SignalTimingProfile([first, second], 30., report, refresh=lambda: None)
        with self.assertRaisesRegex(RuntimeError, 'RPC failed'): profile.apply()
        self.assertEqual(first.get_green_time(), 10.)
        self.assertEqual(second.get_green_time(), 10.)
        self.assertFalse(report['applied']); self.assertTrue(report['restored'])

    def test_external_change_is_reported_without_overwriting_it(self):
        light = self.light(); report = {}; profile = SignalTimingProfile([light], 30., report, refresh=lambda: None)
        profile.apply(); light.get_green_time.return_value = 45.
        with self.assertRaisesRegex(RuntimeError, 'externally'): profile.restore()
        self.assertEqual(light.get_green_time(), 45.); self.assertFalse(report['restored'])

    def test_invalid_duration_or_frozen_signal_cannot_be_applied(self):
        for value in (0., -1., math.nan, math.inf, 9.):
            light = self.light()
            with self.assertRaises(ValueError): SignalTimingProfile([light], value, {}, refresh=lambda: None)
            light.set_green_time.assert_not_called()
        light = self.light(); light.is_frozen.return_value = True
        with self.assertRaises(RuntimeError): SignalTimingProfile([light], 30., {}, refresh=lambda: None)
        light.set_green_time.assert_not_called()

    def test_unobserved_application_fails_and_restores_original(self):
        light = self.light(); light.set_green_time.side_effect = None
        report = {}; profile = SignalTimingProfile([light], 30., report, refresh=lambda: None)
        with self.assertRaisesRegex(RuntimeError, 'not verified'): profile.apply()
        self.assertFalse(report['applied']); self.assertTrue(report['restored'])

    def test_cached_native_snapshot_is_refreshed_after_rpc(self):
        light = self.light(); pending = [10.]
        light.set_green_time.side_effect = lambda value: pending.__setitem__(0, value)
        refresh = lambda: setattr(light.get_green_time, 'return_value', pending[0])
        report = {}; profile = SignalTimingProfile([light], 30., report, refresh=refresh)
        profile.apply(); self.assertEqual(light.get_green_time(), 30.)
        profile.restore(); self.assertEqual(light.get_green_time(), 10.)
        self.assertTrue(report['restored'])


if __name__ == '__main__': unittest.main()
