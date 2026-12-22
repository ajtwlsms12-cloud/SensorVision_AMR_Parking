"""Compose the world before Gazebo begins rendering."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
out=Path(sys.argv[2])
tree=ET.parse(root/'worlds'/sys.argv[1])
robot=ET.parse(root/'models/low_amr/model.sdf').find('model')
for obj,folder in [(tree,root/'worlds'),(robot,root/'models/low_amr')]:
    for uri in obj.iter('uri'):
        path=(folder/uri.text).resolve(strict=True)
        uri.text=path.as_uri()
ET.SubElement(robot,'pose').text='-29.7 -36.65 0.002 0 0 -1.5707963267948966'
tree.find('world').append(robot)
if 'sensors' in sys.argv[3:]:
    sys.path.insert(0,str(root/'vision'))
    from sensors import add_sensors
    add_sensors(tree.find('world'),robot)
tree.write(out/'drive.sdf',encoding='utf-8',xml_declaration=True)
config=(root/'config/parking.config').read_text()
(out/'drive.config').write_text(config.replace('0 -37 103 0 1.27 1.5707963','-29.7 -33.75 3.1 0 0.8 -1.57079633'))
