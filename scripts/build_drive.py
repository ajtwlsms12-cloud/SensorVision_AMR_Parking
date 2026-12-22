"""Derive driving mode from lite. Keep the transport car and AMR unchanged."""
from pathlib import Path
import xml.etree.ElementTree as ET
base=Path(__file__).resolve().parent.parent/'worlds'
tree=ET.parse(base/'parking-lite.sdf')
world=tree.find('world')
world.find('physics/max_step_size').text='0.002'
fixed=0
for m in world.findall('model'):
    if not m.get('name').startswith('car_') or m.findtext('static')!='true': continue
    fixed+=1
    body=m.find("link[@name='base']")
    for link in m.findall('link'):
        if link.get('name').startswith('wheel_'):continue
        for c in link.findall('collision'):link.remove(c)
    for name,pose,size in [('body','0 0 0.56','4.6 1.77 0.76'),('roof','-0.19 0 1.2','2.37 1.47 0.57')]:
        c=ET.SubElement(body,'collision',name=name)
        ET.SubElement(c,'pose').text=pose+' 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(c,'geometry'),'box'),'size').text=size
assert fixed==49
print('collision shapes',len(tree.findall('.//collision')))
ET.indent(tree)
tree.write(base/'parking-drive.sdf',encoding='utf-8',xml_declaration=True)