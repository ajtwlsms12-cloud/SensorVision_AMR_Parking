import csv,math
import xml.etree.ElementTree as ET
from pathlib import Path
D=Path(__file__).resolve().parent.parent/'worlds'
rows=list(csv.DictReader((D.parent/'data/bays.csv').open()))
cars={r['model']:r for r in csv.DictReader((D.parent/'data/vehicles.csv').open())}
assert len(rows)==len(set(r['bay'] for r in rows))==250
assert {r['floor'] for r in rows}=={'1'}
assert len(cars)==50 and set(cars)=={'car_'+r['bay'] for r in rows if int(r['occupied'])}
for i,r in enumerate(rows):
    x,y=float(r['x_m']),float(r['y_m'])
    assert abs(x)+1.35<=33.751 and abs(y)+2.65<45
    for q in rows[:i]:
        assert abs(x-float(q['x_m']))>=2.699 or abs(y-float(q['y_m']))>=5.299
print('250 bays, 50 cars; mass',min(float(c['mass_kg']) for c in cars.values()),max(float(c['mass_kg']) for c in cars.values()))
for file,n in [('parking.sdf',50),('parking-lite.sdf',1),('parking-drive.sdf',1)]:
    w=ET.parse(D/file).find('world')
    assert set(m.get('name') for m in w.findall('model'))==set(cars)|{'deck_1'}
    for mesh in w.findall('.//mesh/uri'):assert (D/mesh.text).is_file()
    moving=[m for m in w.findall('model') if m.findtext('static')=='false']
    assert len(moving)==n
    for m in moving:
        assert len(m.findall('link'))==13
        assert len(m.findall("joint[@type='prismatic']"))==8
        assert len(m.findall("joint[@type='revolute']"))==4
        assert len(m.findall('.//collision/geometry/cylinder'))==4
        assert abs(sum(float(t.text) for t in m.findall('link/inertial/mass'))-float(cars[m.get('name')]['mass_kg']))<1e-6
        for j in m.findall("joint[@type='prismatic']"):
            assert float(j.findtext('axis/dynamics/spring_stiffness'))>0
    print(file,n,'dynamic vehicles, checks passed')

