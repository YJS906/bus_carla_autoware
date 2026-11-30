"""Full-body diagnostic geometry must not hide road edges, gaps or overpasses."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from carla_bus_native_lane_surface import NativeLaneSurface


def strip(x0,y0,x1,y1,z=0,lane=1):
    return {'xy':[(x0,y0),(x1,y0),(x1,y1),(x0,y1)],'z_range':[z,z],
            'lane':[1,0,lane]}


def body(x0,y0,x1,y1,z=0):
    return [[x,y,h] for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1)) for h in (z,z+4)]


class NativeLaneSurfaceTest(unittest.TestCase):
    def test_full_body_detects_overhang_even_when_center_is_on_road(self):
        surface=NativeLaneSurface([strip(0,0,20,4)])
        result=surface.inspect(body(5,-.2,15,3.8))
        self.assertAlmostEqual(result['outside_native_driving_area_m2'],2.)
        self.assertFalse(result['fully_inside_native_strip_union'])

    def test_touching_lanes_cover_full_body_without_widening(self):
        surface=NativeLaneSurface([strip(0,0,20,3.5),strip(0,3.5,20,7,lane=2)])
        result=surface.inspect(body(5,1.5,15,5.5))
        self.assertEqual(result['outside_native_driving_area_m2'],0.)
        self.assertTrue(result['fully_inside_native_strip_union'])

    def test_same_xy_overpass_cannot_fill_a_ground_level_gap(self):
        surface=NativeLaneSurface([strip(0,0,20,4,z=8)])
        result=surface.inspect(body(5,0,15,4,z=0))
        self.assertEqual(result['outside_native_driving_area_m2'],40.)
        self.assertEqual(result['native_candidate_strips'],0)

    def test_four_road_corners_do_not_hide_an_internal_gap(self):
        surface=NativeLaneSurface([strip(0,0,9,4),strip(11,0,20,4,lane=2)])
        result=surface.inspect(body(5,0,15,4))
        self.assertEqual(result['outside_native_driving_area_m2'],8.)

    def test_bad_or_incomplete_body_evidence_fails(self):
        surface=NativeLaneSurface([strip(0,0,20,4)])
        with self.assertRaises(ValueError):surface.inspect(body(5,0,15,4)[:4])
        with self.assertRaises(ValueError):surface.inspect(body(5,0,15,4),height_margin=2)


if __name__=='__main__':unittest.main()
