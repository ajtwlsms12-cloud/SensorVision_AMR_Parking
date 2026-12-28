"""Compose the world before Gazebo begins rendering."""
from pathlib import Path
import sys, os
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
out=Path(sys.argv[2])
tree=ET.parse(root/'worlds'/sys.argv[1])
robot=ET.parse(root/'models/low_amr/model.sdf').find('model')
if os.getenv('AMR_PICKUP') == 'wheels':
    from gripper import install
    install(robot)
for obj,folder in [(tree,root/'worlds'),(robot,root/'models/low_amr')]:
    for uri in obj.iter('uri'):
        path=(folder/uri.text).resolve(strict=True)
        uri.text=path.as_uri()
sys.path.insert(0,str(root/'vision'))
if os.getenv('AMR_PICKUP') == 'fleet':
    from fleet import install
    install(tree.find('world'),robot)
elif os.getenv('AMR_PICKUP') == 'twin':
    from twin import selected_car, install
    from fleet import equip, sensor_systems
    install(tree.find('world'),robot,selected_car())
    sensor_systems(tree.find('world'))
    for axle in ('front','rear'):
        equip(tree.find(f"world/model[@name='amr_{axle}']"),'/twin/'+axle,False)
else:
    ET.SubElement(robot,'pose').text='-29.7 -36.65 0.002 0 0 -1.5707963267948966'
    tree.find('world').append(robot)
if 'sensors' in sys.argv[3:] and os.getenv('AMR_PICKUP') not in ('twin','fleet'):
    from sensors import add_sensors
    add_sensors(tree.find('world'),robot)
    if os.getenv('AMR_PICKUP') == 'wheels':
        robot.find(".//sensor[@name='lift_load']/update_rate").text = '500'
tree.write(out/'drive.sdf',encoding='utf-8',xml_declaration=True)
config=(root/'config/parking.config').read_text()
camera='-29.7 -33.75 3.1 0 0.8 -1.57079633'
if os.getenv('AMR_PICKUP')=='twin':
    camera='-25.0 -36.2 6.9 0 .87 -2.56'
elif os.getenv('AMR_PICKUP')=='fleet':
    camera='0 -4 119 0 1.54 1.57079633'
(out/'drive.config').write_text(config.replace('0 -37 103 0 1.27 1.5707963',camera))
