"""Map integrity checks for measured, independent physical edges."""
import copy
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from install_town05_bus_mesh_edges import candidate, ROOT


class PhysicalEdgeTest(unittest.TestCase):
    def setUp(self):
        self.proof = json.loads((ROOT / 'config/carla/bus/town05_mesh_road_edges.json').read_text())
        self.text = '<osm><node id="1" lat="0" lon="0"><tag k="local_x" v="10"/></node><way id="2"><nd ref="1"/><tag k="lane_change" v="no"/></way></osm>'

    def test_preserves_existing_geometry_and_permissions_and_is_idempotent(self):
        result, added = candidate(self.text, self.proof)
        old, new = ET.fromstring(self.text), ET.fromstring(result)
        self.assertEqual([ET.tostring(x) for x in old], [ET.tostring(x) for x in list(new)[:len(old)]])
        self.assertEqual(len(added), 27)
        self.assertEqual(candidate(result, self.proof), (result, []))
        self.assertEqual(new.find("way[@id='90001000']/tag[@k='type']").get('v'), 'curbstone')
        self.assertEqual(len(new.findall('relation')), 0)

    def test_conflicting_user_geometry_is_never_overwritten(self):
        text = self.text.replace('id="1"', 'id="90000000"')
        with self.assertRaisesRegex(ValueError, 'ID conflict'):
            candidate(text, self.proof)

    def test_unverified_sparse_or_nonfinite_geometry_is_rejected(self):
        for value in (float('nan'), 500.0):
            proof = copy.deepcopy(self.proof)
            proof['segments'][0]['points'][1][0] = value
            with self.assertRaises(ValueError):
                candidate(self.text, proof)


if __name__ == '__main__':
    unittest.main()
