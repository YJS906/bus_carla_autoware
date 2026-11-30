import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_carla_bus_traffic_circulation import audit, RING_ORDER


def traffic(roads):
    return {'samples': [{'sim_time': i*.25, 'vehicles': [
        {'id': 1, 'assigned_zone': 'ring', 'road': road, 'lane': -1, 'xyz': [i, 0, 0]}]}
        for i, road in enumerate(roads)]}


class CirculationTest(unittest.TestCase):
    def test_initial_partial_cycle_not_counted(self):
        self.assertEqual(audit(traffic(RING_ORDER+(37,)))['minimum_complete_ordered_cycles'], 0)
        self.assertEqual(audit(traffic(RING_ORDER*2+(37,)))['minimum_complete_ordered_cycles'], 1)

    def test_ambiguous_native_label_is_not_silently_reclassified(self):
        data = traffic((36, 37, 2344, 2363, 38, 12, 34, 35, 2035, 36, 37))
        result = audit(data)
        self.assertEqual(result['minimum_complete_ordered_cycles'], 0)
        self.assertEqual(len(result['ring_actors'][0]['raw_zone_or_direction_mismatches']), 1)

    def test_reversal_and_missing_samples_invalidate_cycle(self):
        for kind in ('lane', 'gap'):
            data = traffic((36,)+RING_ORDER+(37,))
            if kind == 'lane':
                data['samples'][4]['vehicles'][0]['lane'] = 1
            else:
                for row in data['samples'][4:]:
                    row['sim_time'] += 2
            self.assertEqual(audit(data)['minimum_complete_ordered_cycles'], 0)


if __name__ == '__main__':
    unittest.main()
