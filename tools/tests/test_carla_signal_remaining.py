import math, unittest
from types import SimpleNamespace
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla_traffic_signal_bridge as bridge
from builtin_interfaces.msg import Time

class RemainingTimeTests(unittest.TestCase):
    def actor(self, state=None, elapsed=8.):
        state = bridge.carla.TrafficLightState.Green if state is None else state
        return SimpleNamespace(is_frozen=lambda:False, get_state=lambda:state,
            get_elapsed_time=lambda:elapsed,get_green_time=lambda:10.,get_yellow_time=lambda:3.)
    def predictions(self, actor, state=None):
        return bridge.signal_predictions(actor,bridge.carla.TrafficLightState.Green if state is None else state,
                                         Time(sec=100,nanosec=500_000_000))
    def test_green_announces_yellow_and_red_with_exact_clock_offset(self):
        p=self.predictions(self.actor())
        self.assertEqual([(x.predicted_stamp.sec,x.predicted_stamp.nanosec) for x in p],[(102,500_000_000),(105,500_000_000)])
        self.assertEqual([x.simultaneous_elements[0].color for x in p],[bridge.TrafficLightElement.AMBER,bridge.TrafficLightElement.RED])
    def test_yellow_only_announces_next_red(self):
        state=bridge.carla.TrafficLightState.Yellow;p=self.predictions(self.actor(state,2.8),state)
        self.assertEqual(len(p),1);self.assertEqual(p[0].predicted_stamp,Time(sec=100,nanosec=700_000_000))
    def test_red_and_unknown_do_not_guess_group_order(self):
        for state in (bridge.carla.TrafficLightState.Red,bridge.carla.TrafficLightState.Unknown):
            self.assertEqual(self.predictions(self.actor(state),state),[])
    def test_invalid_timing_and_frozen_light_omit_predictions(self):
        for elapsed in (-1.,math.nan,math.inf,11.):self.assertEqual(self.predictions(self.actor(elapsed=elapsed)),[])
        actor=self.actor();actor.is_frozen=lambda:True;self.assertEqual(self.predictions(actor),[])
        actor=self.actor();actor.get_yellow_time=lambda:0.;self.assertEqual(self.predictions(actor),[])
    def test_phase_race_and_missing_api_omit_predictions(self):
        actor=self.actor(bridge.carla.TrafficLightState.Yellow)
        self.assertEqual(self.predictions(actor),[])
        self.assertEqual(self.predictions(SimpleNamespace()),[])
    def test_tick_overrun_never_predicts_negative_remaining_time(self):
        p=self.predictions(self.actor(elapsed=10.05));self.assertEqual(p[0].predicted_stamp,Time(sec=100,nanosec=500_000_000));self.assertEqual(p[1].predicted_stamp,Time(sec=103,nanosec=500_000_000))

if __name__=='__main__':unittest.main()
