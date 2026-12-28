"""Check a full circuit using an acceleration-limited differential-drive approximation."""
import csv
import math
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
from fleet_drive import target
from fleet import LEGS, LENGTH, NAMES, spawn

with (root/'data/bays.csv').open() as f:
    bays=list(csv.DictReader(f))
assert len(bays)==250
# Each bay opens onto a horizontal leg, with a clear lane beside every row.
for b in bays:
    x,y=float(b['x_m']),float(b['y_m'])
    assert any(a[1]==z[1] and min(a[0],z[0])<x<max(a[0],z[0]) and
               abs(y-a[1])<6.1 for a,z in LEGS)

for dt in (.02,.05,.1):
    agents=[[*spawn(i),0.,0] for i in range(len(NAMES))]
    for _ in range(int(750/dt)):
        for robot in agents:
            leg,x,y,h,v,turns=robot
            new,speed,w=target(leg,(x,y,h))
            v+=max(-.65*dt,min(.65*dt,speed-v))
            h+=w*dt
            x+=v*dt*math.cos(h)
            y+=v*dt*math.sin(h)
            robot[:]=[new,x,y,h,v,turns+(new!=leg)]
            assert abs(x)<40 and abs(y)<38.2
            assert abs(x)>35 or min(abs(y-a) for a in (-36,-18,0,18,36))<2.1
        for i,a in enumerate(agents):
            for b in agents[i+1:]:
                assert math.dist(a[1:3],b[1:3])>2.4
        if min(a[-1] for a in agents)>len(LEGS):
            break
    else:
        raise AssertionError(agents)
    print(f'PASS: {len(agents)} AMRs, {LENGTH:.1f} m circuit, {dt}s time step')
