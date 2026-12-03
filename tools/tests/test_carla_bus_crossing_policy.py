import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_crossing_policy import (
    VehicleApproach, safe_to_enter, release_due, moving_approach_window, midblock_approach_window)

class CrossingPolicyTest(unittest.TestCase):
    def test_midblock_release_requires_motion_and_braking_room(self):
        self.assertTrue(midblock_approach_window(23., 12., 4.))
        self.assertFalse(midblock_approach_window(23., 14., 4.))
        self.assertFalse(midblock_approach_window(23., 6., 4.))
        self.assertFalse(midblock_approach_window(23., 23., 4.))
        self.assertFalse(midblock_approach_window(-1., 14., 4.))
        self.assertFalse(midblock_approach_window(20., 5., 0.))
        self.assertFalse(midblock_approach_window(20., math.nan, 4.))

    def test_group_reserves_travel_during_two_staggered_releases(self):
        speed=2.
        self.assertTrue(moving_approach_window(13.,speed))
        self.assertFalse(moving_approach_window(13.,speed,release_lead_s=4.))
        self.assertTrue(moving_approach_window(21.,speed,release_lead_s=4.))
        # After four seconds at the same speed, the final walker retains
        # the original comfortable release distance; other traffic can veto.
        self.assertTrue(safe_to_enter([VehicleApproach(21.-speed*4.,speed)]))
        self.assertFalse(safe_to_enter([VehicleApproach(21.,speed),VehicleApproach(4.58,0.)]))
        for lead in (-1.,math.nan,math.inf):
            self.assertFalse(moving_approach_window(21.,speed,release_lead_s=lead))

    def test_approach_case_waits_for_bus_motion(self):
        self.assertFalse(moving_approach_window(20,0))
        self.assertFalse(moving_approach_window(50,10/3.6))
        self.assertTrue(moving_approach_window(20,10/3.6))
        self.assertTrue(safe_to_enter([VehicleApproach(20,10/3.6)]))

    def test_faster_approach_requires_more_distance(self):
        self.assertFalse(moving_approach_window(20,20/3.6))
        self.assertTrue(moving_approach_window(36,20/3.6))
        self.assertTrue(safe_to_enter([VehicleApproach(36,20/3.6)]))
        self.assertFalse(safe_to_enter([VehicleApproach(36,20/3.6),VehicleApproach(2,0)]))

    def test_approach_window_rejects_invalid_inputs(self):
        for distance,velocity in [(math.nan,3),(20,math.inf),(20,-1),(-1,3)]:
            self.assertFalse(moving_approach_window(distance,velocity))

    def test_30kmh_vehicle_needs_comfortable_stopping_room(self):
        self.assertFalse(safe_to_enter([VehicleApproach(35,30/3.6)]))
        self.assertTrue(safe_to_enter([VehicleApproach(60,30/3.6)]))

    def test_cross_traffic_can_veto_bus_safe_gap(self):
        self.assertFalse(safe_to_enter([VehicleApproach(60,8),VehicleApproach(8,5)]))

    def test_stopped_vehicle_still_needs_body_clearance(self):
        self.assertFalse(safe_to_enter([VehicleApproach(1,0)]))
        self.assertTrue(safe_to_enter([VehicleApproach(6,0)]))

    def test_invalid_observation_fails_closed(self):
        for value in (math.nan,math.inf):
            self.assertFalse(safe_to_enter([VehicleApproach(value,3)]))
            self.assertFalse(safe_to_enter([VehicleApproach(50,value)]))

    def test_departing_traffic_does_not_block(self):
        self.assertTrue(safe_to_enter([VehicleApproach(10,5,False)]))

    def test_departing_or_parked_body_on_crossing_blocks_release(self):
        self.assertFalse(safe_to_enter([VehicleApproach(0,5,False)]))
        self.assertFalse(safe_to_enter([VehicleApproach(0,0,False)]))

    def test_active_group_waits_for_the_rear_of_the_bus_to_clear(self):
        # Negative rear-axle route gap alone cannot permit a crossing:
        # the bus or another vehicle may still occupy the painted area.
        self.assertTrue(release_due('group', -1., 20., 1, group_started=True))
        self.assertFalse(safe_to_enter([VehicleApproach(0., 2., approaching=False)]))
        self.assertFalse(safe_to_enter([VehicleApproach(4., 2.)]))
        self.assertTrue(safe_to_enter([VehicleApproach(6., 2., approaching=False)]))

    def test_scenarios_and_stagger(self):
        self.assertTrue(release_due('before_arrival',70))
        self.assertFalse(release_due('approaching',70))
        self.assertTrue(release_due('approaching',35))
        self.assertFalse(release_due('group',20,3,2))
        self.assertTrue(release_due('group',20,4,2))
        self.assertFalse(release_due('group',-1,10,2))
        self.assertTrue(release_due('group',-10,20,2,group_started=True))
        self.assertFalse(release_due('group',-10,20,0,group_started=True))
        self.assertFalse(release_due('approaching',-10,20,1,group_started=True))
        self.assertFalse(release_due('before_arrival',70,1.9,1))
        self.assertTrue(release_due('before_arrival',70,2.,1))
        self.assertFalse(release_due('before_arrival',70,3.9,2))
        self.assertTrue(release_due('before_arrival',70,4.,2))

if __name__=='__main__':unittest.main()

class CrossingCoverageTest(unittest.TestCase):
    def test_one_lap_cannot_satisfy_two_laps(self):
        from carla_bus_crossing_policy import missing_crossings
        events=[{'event':'finished','id':1,'cycle':0},{'event':'started','id':1,'cycle':1}]
        self.assertEqual(missing_crossings([1],events,2),[(1,1)])

    def test_missing_group_member_fails(self):
        from carla_bus_crossing_policy import missing_crossings
        self.assertEqual(missing_crossings([1,2],[{'event':'finished','id':1,'cycle':0}],1),[(2,0)])
