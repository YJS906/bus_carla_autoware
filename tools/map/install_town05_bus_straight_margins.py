#!/usr/bin/env python3
"""Install verified body room while preserving painted lanes and routing geometry.

V3 separates the painted lane edge from a measured independent physical road
limit. Both the path planner and road-departure checker see that same limit.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
SOURCE='carla_paved_straight_v2'
PAVED_SOURCE='carla_paved_body_margin_v3'

def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def physical_edge_points(vertices, sign):
    """The lane's painted geometry stays fixed; create an independent road limit."""
    points = [v['xyz'] for v in vertices]
    offsets = []
    for i, vertex in enumerate(vertices):
        a, b = points[max(0, i-1)], points[min(len(points)-1, i+1)]
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            raise ValueError('Degenerate road edge')
        x,y,z = vertex['xyz']; margin = vertex['margin_m']
        offsets.append([x-sign*dy/length*margin, y+sign*dx/length*margin, z])
    dense = [offsets[0]]
    for a,b in zip(offsets, offsets[1:]):
        count = max(1, math.ceil(math.dist(a,b)/.25))
        dense.extend([[a[j]+(b[j]-a[j])*k/count for j in range(3)] for k in range(1,count+1)])
    return dense



def candidate(text,proof):
    root=ET.fromstring(text);nodes={n.get('id'):n for n in root.findall('node')}
    source=proof.get('source')
    if source not in (SOURCE,'carla_paved_straight_v1',PAVED_SOURCE):
        raise ValueError('Unsupported pavement proof')
    if proof['geometry_modified'] or proof['routing_permissions_modified']:
        raise ValueError('Expected metadata-only proof')
    # Restore only classifications/independent elements owned by the V3 installer.
    for element in list(root):
        if tags(element).get('source') == PAVED_SOURCE:
            root.remove(element)
    for way in root.findall('way'):
        if tags(way).get('bus:margin_source') != PAVED_SOURCE:continue
        original=tags(way).get('bus:original_type')
        if original:
            if (tags(way).get('type'),tags(way).get('subtype'))!=('line_thin','solid'):
                raise ValueError('User-modified painted boundary classification')
            way.find("tag[@k='type']").set('v',original)
            subtype=way.find("tag[@k='subtype']")
            if subtype is not None:way.remove(subtype)
        for tag in list(way.findall('tag')):
            if tag.get('k') in ('bus:original_type','bus:paved_boundary_kind'):way.remove(tag)
    nodes={n.get('id'):n for n in root.findall('node')}
    # Remove only metadata owned by this installer, including withdrawn proof.
    for way in root.findall('way'):
        if tags(way).get('bus:margin_source') not in (SOURCE,'carla_paved_straight_v1',PAVED_SOURCE):continue
        key='bus:margin:'+way.get('id')
        for ref in way.findall('nd'):
            node=nodes[ref.get('ref')]
            for tag in list(node.findall('tag')):
                if tag.get('k')==key:node.remove(tag)
        for tag in list(way.findall('tag')):
            if tag.get('k') in ('bus:margin_source','bus:outward_sign'):way.remove(tag)
    def set_tag(element,key,value):
        old=element.find(f"tag[@k='{key}']")
        if old is None:ET.SubElement(element,'tag',k=key,v=str(value))
        else:old.set('v',str(value))
    for record in proof['proof']:
        wid=str(record['way_id']);way=root.find(f"way[@id='{wid}']")
        if way is None:raise ValueError('Missing boundary: '+wid)
        attr=tags(way);painted=record.get('boundary_kind')=='painted_divider'
        if painted:
            if (attr.get('type'),attr.get('subtype'),attr.get('carla:bus_boundary_source'))!=('line_thin','solid','native_nonjunction_edges_v1'):
                raise ValueError('Painted divider changed: '+wid)
        elif attr.get('type')!='road_border':raise ValueError('Boundary changed: '+wid)
        vertices=record['vertices'];ids=[str(v['id']) for v in vertices]
        if ids!=[n.get('ref') for n in way.findall('nd')]:raise ValueError('Boundary geometry changed: '+wid)
        if record['outward_sign'] not in ((0,) if painted else (-1,1)):raise ValueError('Invalid outward normal')
        for v in vertices:
            node=nodes[str(v['id'])];t=tags(node)
            xyz=[float(t.get(k,0)) for k in ('local_x','local_y','ele')]
            if len(v['xyz'])!=3 or not all(map(math.isfinite,v['xyz'])):raise ValueError('Invalid map point')
            if any(abs(a-b)>1e-6 for a,b in zip(xyz,v['xyz'])):raise ValueError('Map point changed')
            maximum=.5 if painted else (1.2 if source==PAVED_SOURCE else .65)
            if not math.isfinite(v['margin_m']) or not 0<=v['margin_m']<=maximum:raise ValueError('Unverified margin')
            set_tag(node,'bus:margin:'+wid,f"{v['margin_m']:.6f}")
        set_tag(way,'bus:margin_source',source)
        set_tag(way,'bus:outward_sign',record['outward_sign'])
        if source==PAVED_SOURCE:
            set_tag(way,'bus:paved_boundary_kind','painted_divider' if painted else 'road_edge')
        if source==PAVED_SOURCE and not painted:
            points=record.get('physical_edge_points',[])
            expected=physical_edge_points(vertices,record['outward_sign'])
            if len(points)!=len(expected) or any(
                len(p)!=3 or not all(map(math.isfinite,p)) or math.dist(p,q)>1e-6
                for p,q in zip(points,expected)):
                raise ValueError('Physical edge does not match measured strip')
            if attr.get('subtype'):
                raise ValueError('Unexpected road border subtype')
            set_tag(way,'bus:original_type','road_border')
            set_tag(way,'type','line_thin');set_tag(way,'subtype','solid')
            # Existing lane coordinates/centreline and lane-change tags stay fixed.
            first=910000000+int(wid)*10000;edge_id=92000000+int(wid)
            existing={e.get('id') for e in root if e.get('id') is not None}
            new_ids=[str(first+i) for i in range(len(points))]+[str(edge_id)]
            if len(set(new_ids))!=len(new_ids) or any(i in existing for i in new_ids):
                raise ValueError('Physical edge ID conflict')
            for i,(x,y,z) in enumerate(points):
                node=ET.SubElement(root,'node',id=str(first+i),lat='0',lon='0',version='1',visible='true')
                for key,value in [('local_x',x),('local_y',y),('ele',z),('source',PAVED_SOURCE)]:set_tag(node,key,value)
            edge=ET.SubElement(root,'way',id=str(edge_id),version='1',visible='true')
            for i in range(len(points)):ET.SubElement(edge,'nd',ref=str(first+i))
            for key,value in [('type','road_border'),('source',PAVED_SOURCE),('bus:painted_boundary',wid)]:set_tag(edge,key,value)
    return ET.tostring(root,encoding='unicode')


def install(directory,proof_path,xodr=None):
    path=directory/'lanelet2_map.osm';text=path.read_text();proof=json.loads(proof_path.read_text())
    if proof.get('source')==PAVED_SOURCE:
        if xodr is None or digest(xodr)!=proof.get('xodr_sha256'):
            raise ValueError('Pavement proof does not match native OpenDRIVE')
    updated=candidate(text,proof)
    # Compare parsed XML because an XML declaration is not a map change.
    if ET.tostring(ET.fromstring(text))==ET.tostring(ET.fromstring(updated)):
        print('Verified paved body margins already present');return
    for name in ('selfcar-carla-autoware','selfcar-carla-signals'):
        r=subprocess.run(['docker','inspect','-f','{{.State.Running}}',name],capture_output=True,text=True)
        if r.returncode==0 and r.stdout.strip()=='true':raise RuntimeError('Stop runtime before installing map metadata')
    names=('lanelet2_map.osm','carla_traffic_signals.json','carla_map_report.json')
    backup=directory/'backups'/('bus-straight-margins-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    backup.mkdir(parents=True)
    for name in names:shutil.copy2(directory/name,backup/name)
    try:
        path.write_text(updated)
        for name in names[1:]:
            data=json.loads((directory/name).read_text());data['map_sha256']=digest(path)
            (directory/name).write_text(json.dumps(data,indent=2)+'\n')
    except BaseException:
        for name in names:shutil.copy2(backup/name,directory/name)
        raise
    report=dict(source=proof['source'],map_sha256=digest(path),proof_sha256=digest(proof_path),
                geometry_modified=False,routing_permissions_modified=False,
                boundary_count=len(proof['proof']),backup=str(backup))
    (directory/'carla_bus_straight_margin_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--map-dir',type=Path,required=True)
    p.add_argument('--proof',type=Path,default=ROOT/'config/carla/bus/town05_paved_margins.json')
    p.add_argument('--xodr',type=Path,default=Path('/home/a/CARLA/0.9.16/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05_Opt.xodr'))
    a=p.parse_args();install(a.map_dir,a.proof,a.xodr)
