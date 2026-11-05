"""Keep painted lane geometry separate from verified physical road limits."""
import copy
import unittest
import xml.etree.ElementTree as ET

from install_town05_bus_straight_margins import candidate, physical_edge_points, PAVED_SOURCE, tags


class PavedMarginTest(unittest.TestCase):
    def setUp(self):
        self.text = '<osm><node id="1"><tag k="local_x" v="0"/><tag k="local_y" v="0"/></node><node id="2"><tag k="local_x" v="10"/><tag k="local_y" v="0"/></node><way id="3"><nd ref="1"/><nd ref="2"/><tag k="type" v="road_border"/><tag k="lane_change" v="no"/></way><relation id="4"><member type="way" ref="3" role="left"/></relation></osm>'
        vertices=[dict(id=1,xyz=[0.,0.,0.],margin_m=1.2),dict(id=2,xyz=[10.,0.,0.],margin_m=1.2)]
        self.proof=dict(source=PAVED_SOURCE,geometry_modified=False,routing_permissions_modified=False,
            proof=[dict(way_id=3,boundary_kind='road_edge',outward_sign=1,vertices=vertices,
                        physical_edge_points=physical_edge_points(vertices,1))])

    def test_preserves_lane_and_permissions_and_adds_real_limit(self):
        result=candidate(self.text,self.proof);root=ET.fromstring(result);old=ET.fromstring(self.text)
        lane=root.find("way[@id='3']")
        self.assertEqual([n.attrib for n in lane.findall('nd')],[n.attrib for n in old.find('way').findall('nd')])
        self.assertEqual(tags(lane)['type'],'line_thin');self.assertEqual(tags(lane)['subtype'],'solid')
        self.assertEqual(tags(lane)['lane_change'],'no')
        self.assertEqual(ET.tostring(root.find('relation')),ET.tostring(old.find('relation')))
        for identifier in ['1','2']:
            for key,value in tags(old.find(f"node[@id='{identifier}']")).items():
                self.assertEqual(tags(root.find(f"node[@id='{identifier}']"))[key],value)
        edge=root.find("way[@id='92000003']")
        self.assertEqual(tags(edge)['type'],'road_border')
        self.assertTrue(all(float(tags(root.find(f"node[@id='{n.get('ref')}']"))['local_y'])==1.2 for n in edge.findall('nd')))
        self.assertEqual(candidate(result,self.proof),result)

    def test_rejects_unverified_or_changed_geometry(self):
        for value in [float('nan'),1.21]:
            p=copy.deepcopy(self.proof);p['proof'][0]['vertices'][0]['margin_m']=value
            with self.assertRaises(ValueError):candidate(self.text,p)
        p=copy.deepcopy(self.proof);p['proof'][0]['physical_edge_points'][0][1]+=0.1
        with self.assertRaises(ValueError):candidate(self.text,p)
        p=copy.deepcopy(self.proof);p['proof'][0]['vertices'][0]['xyz'][0]=float('nan')
        with self.assertRaises(ValueError):candidate(self.text,p)
        with self.assertRaisesRegex(ValueError,'Boundary changed'):
            candidate(self.text.replace('road_border','curbstone'),self.proof)

    def test_preserves_user_changes_and_rejects_id_collision(self):
        result=candidate(self.text,self.proof).replace('v="line_thin"','v="curbstone"')
        with self.assertRaisesRegex(ValueError,'User-modified'):candidate(result,self.proof)
        text=self.text.replace('</osm>','<node id="910030000"/></osm>')
        with self.assertRaisesRegex(ValueError,'ID conflict'):candidate(text,self.proof)


if __name__=='__main__':unittest.main()
