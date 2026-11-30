import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_traffic_zones import continuing_lanes


class ContinuingLanesTest(unittest.TestCase):
    def test_removes_connector_that_only_leads_out_of_zone(self):
        graph={'city':{'connector','loop'},'connector':{'ring'},
               'ring':{'ring'},'loop':{'city'}}
        self.assertEqual(continuing_lanes(graph,{'city','connector','loop'}),{'city','loop'})

    def test_prunes_dead_end_recursively_without_reversing_edges(self):
        graph={'a':{'b'},'b':{'c'},'c':set(),'cycle':{'cycle'}}
        self.assertEqual(continuing_lanes(graph,set(graph)),{'cycle'})


if __name__=='__main__':unittest.main()
