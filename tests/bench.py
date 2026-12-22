"""Headless, isolated Gazebo bench. Test files and outputs are local."""
import os,sys,csv,math,tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
D=Path(__file__).resolve().parent.parent/'worlds'
os.environ['GZ_PARTITION']='bench_'+str(os.getpid())
os.environ['GZ_SIM_RESOURCE_PATH']=str(D)
from gz.math7 import Vector3d
import gz.sim8 as sim
doc=ET.parse(D/'parking.sdf')
world=doc.find('world')
for m in world.findall('model'):
    if m.get('name') not in ('car_F1-A02','deck_1'):world.remove(m)
world.find('physics/real_time_factor').text='0'
car=world.find("model[@name='car_F1-A02']")
corners=['FL','FR','RL','RR']
links={};joints={};history=[]
def pre(info,e):
    if not links:
        w=sim.World(sim.world_entity(e))
        model=sim.Model(w.model_by_name(e,'car_F1-A02'))
        links['base']=sim.Link(model.link_by_name(e,'base'))
        for k in corners:
            for s in ['susp_','tire_','spin_']:
                joint=sim.Joint(model.joint_by_name(e,s+k))
                joint.enable_position_check(e,True);joints[s+k]=joint
    n=info.iterations
    if 2400<=n<4800:links['base'].add_world_force(e,Vector3d(0,0,-1500))
    if 7200<=n<7500:links['base'].add_world_force(e,Vector3d(0,0,20000))
    if 7420<=n<7500:joints['spin_FL'].set_force(e,[6.])
def post(info,e):
    n=info.iterations
    if n%20:return
    p=links['base'].world_pose(e)
    data={'step':n,'load_N':1500 if 2400<=n<4800 else -20000 if 7200<=n<7500 else 0,
          'base_z_mm':p.pos().z()*1000}
    for k in corners:
        i=1 if k[0]=='F' else -1
        j=1 if k[1]=='L' else -1
        for kind in ['susp_','tire_','spin_']:
            name=kind+k
            q=joints[name].position(e)[0]
            if kind=='spin_':data[name+'_rad']=q
            else:
                ref=float(car.find("joint[@name='"+name+"']/axis/dynamics/spring_reference").text)
                data[name+'_mm']=1000*(q-ref)
        def height(x,y,z):
            return (p.pos()+p.rot().rotate_vector(Vector3d(x,y,z))).z()*1000
        data['pad_'+k+'_mm']=height(i*.91,j*.772,.174)
    data['corridor_mm']=min(height(x,y,z) for x,y,z in [
        (-1.87,-.18,.181),(1.03,-.18,.181),(-1.94,-.25,.192),(1.48,0,.2)])
    history.append(data)
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'bench.sdf'
    doc.write(path)
    f=sim.TestFixture(str(path))
    f.on_pre_update(pre);f.on_post_update(post);f.finalize()
    f.server().run(True,7520,False)
with (D.parent/'results/bench.csv').open('w',newline='') as out:
    writer=csv.DictWriter(out,fieldnames=list(history[0]));writer.writeheader();writer.writerows(history)
a,b,c,d=[history[n//20-1] for n in [2300,4700,7100,7500]]
for r in [a,b,c,d]:
    print({k:round(r[k],4) for k in ['step','susp_FL_mm','tire_FL_mm','pad_FL_mm','corridor_mm','spin_FL_rad','spin_RR_rad']})
assert a['corridor_mm']>b['corridor_mm']>140
assert abs(a['corridor_mm']-c['corridor_mm'])<1
assert all(b['tire_'+s+'_mm']>a['tire_'+s+'_mm'] and b['susp_'+s+'_mm']>a['susp_'+s+'_mm'] for s in corners)
assert abs(d['spin_FL_rad']-d['spin_RR_rad'])>.005

