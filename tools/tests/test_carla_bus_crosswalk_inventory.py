import sys
import unittest
from pathlib import Path
import carla
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_crosswalk_inventory import closed_polygons

class NativePolygonTest(unittest.TestCase):
    def test_separate_closed_polygons_are_not_connected(self):
        first=[carla.Location(x=x,y=y) for x,y in [(0,0),(1,0),(1,1),(0,0)]]
        second=[carla.Location(x=x,y=y) for x,y in [(10,0),(11,0),(11,1),(10,0)]]
        rings=list(closed_polygons(first+second))
        self.assertEqual([len(r) for r in rings],[4,4])
        self.assertEqual(rings[1][0].x,10)

    def test_incomplete_native_polygon_fails_instead_of_inventing_crossing(self):
        with self.assertRaisesRegex(ValueError,'unclosed'):
            list(closed_polygons([carla.Location(),carla.Location(x=3),carla.Location(x=4,y=2)]))

if __name__=='__main__':unittest.main()
