"""Enable tick-matched GT odometry without replacing other installed launch settings."""
from pathlib import Path
import xml.etree.ElementTree as ET


for path in [
    Path('/opt/autoware/autoware_launch/share/autoware_launch/launch/e2e_simulator.launch.xml'),
    Path('/opt/carla_overlay/share/autoware_carla_interface/launch/autoware_carla_interface.launch.xml'),
]:
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(path, parser=parser)
    nodes = tree.findall(".//node[@exec='carla_state_publisher']")
    if len(nodes) != 1:
        raise RuntimeError(f'Expected one GT state publisher in {path}: {len(nodes)}')
    node = nodes[0]
    param = node.find("param[@name='require_matching_timestamps']")
    if param is None:
        param = ET.SubElement(node, 'param', {'name': 'require_matching_timestamps'})
    param.set('value', 'true')
    tree.write(path, encoding='unicode')
    print(path)
