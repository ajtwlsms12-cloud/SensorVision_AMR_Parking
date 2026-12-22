import gz.math7
import sys,time
from pathlib import Path
import gz.sim8 as sim
import xml.etree.ElementTree as E
import math
path=Path(sys.argv[1]).resolve()
doc=E.parse(path)
cars={m.get('name'):list(map(float,m.findtext('pose').split())) for m in doc.findall('world/model') if m.get('name').startswith('car_')}
f=sim.TestFixture(str(path))
links=[]
steps=int(sys.argv[2])
def pre(info,e):
    if not links:
        w=sim.World(sim.world_entity(e))
        for name in cars:
            m=sim.Model(w.model_by_name(e,name))
            links.append((name,sim.Link(m.link_by_name(e,'base'))))
def post(info,e):
    if info.iterations in (steps//2,steps):
        zs=[];xy=[]
        for name,l in links:
            p=l.world_pose(e).pos()
            zs.append(p.z())
            xy.append(math.hypot(p.x()-cars[name][0],p.y()-cars[name][1]))
        print(info.iterations,'N',len(zs),'z min/max',min(zs),max(zs),'max XY drift',max(xy),'seconds',time.monotonic()-t,flush=True)
f.on_pre_update(pre);f.on_post_update(post);f.finalize()
t=time.monotonic();f.server().run(True,steps,False)
