import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analyze_carla_bus_realistic import summarize

class SummaryTest(unittest.TestCase):
    def test_time_weighted_speed_keeps_wait_in_overall_average(self):
        rows=[{'sim_time':t,'distance_m':d,'speed_mps':v,'road':1,'phase':'DRIVING'}
              for t,d,v in [(0,0,2),(10,20,2),(20,20,0),(30,20,0)]]
        result=summarize({'samples':rows,'success':True,'completed_laps':2})
        self.assertAlmostEqual(result['speed_statistics']['urban_all']['average_kmh'],2.4)
        self.assertFalse(result['strict_goal_proven'])
        self.assertIsNone(result['minimum_traffic_count'])
        self.assertIsNone(result['native_acceleration_mps2'])

    def test_traffic_minimum_is_actual_not_requested(self):
        result=summarize({'course_traffic':{'requested_count':40,'samples':[{'vehicles':[{}]*40},{'vehicles':[{}]*39}]}})
        self.assertEqual(result['minimum_traffic_count'],39)

    def test_ring_connector_does_not_inflate_city_average(self):
        rows=[{'sim_time':t,'distance_m':d,'speed_mps':v,'road':road}
              for t,d,v,road in [(0,0,10,2344),(10,100,2,1),(20,120,2,1)]]
        stats=summarize({'samples':rows})['speed_statistics']
        self.assertAlmostEqual(stats['urban_all']['average_kmh'],7.2)
        self.assertAlmostEqual(stats['ring_all']['average_kmh'],36.)

if __name__=='__main__':unittest.main()
