import math, xml.etree.ElementTree as E
from pathlib import Path
from math import sin,cos,pi
D=Path(__file__).resolve().parent.parent/'models'/'low_amr'
colors={'frame':'171d24','coat':'303942','panel':'222932','well':'0c1117','bolt':'9aa8af','steel':'546474','rubber':'101218','aqua':'24e5fc','white':'eafcff','amber':'ffa919','red':'fa4245','lens':'176788'}
def fmt(p):return ' '.join(f'{i:.8g}' for i in p)
(D/'low.mtl').write_text(''.join(f'newmtl {n}\nKa {v}\nKd {v}\nKs 0.14 0.14 0.14\nNs 18\nillum 2\n' for n,h in colors.items() for v in [fmt([int(h[i:i+2],16)/255 for i in (0,2,4)])]))
faces={}
def face(c,*p):faces.setdefault(c,[]).append(p)
def slab(c,x,y,low,high,length,width,cut=.006,n=0):
    a,b=length/2,width/2
    d=min(cut,a*.65,b*.65)
    xy=[(a-d,-b),(a,-b+d),(a,b-d),(a-d,b),(-a+d,b),(-a,b-d),(-a,-b+d),(-a+d,-b)] if not n else [(a*cos(i*2*pi/n),b*sin(i*2*pi/n)) for i in range(n)]
    l=[(x+u,y+v,low) for u,v in xy];h=[(x+u,y+v,high) for u,v in xy]
    face(c,*reversed(l));face(c,*h)
    for i in range(len(l)):face(c,l[i-1],l[i],h[i],h[i-1])
def disc(c,x,y,z,r,h):slab(c,x,y,z,z+h,2*r,2*r,n=20)
slab('frame',0,0,.025,.114,2.08,.77,.08)
slab('well',0,0,.114,.121,2.048,.754,.07)
for i in range(4):
    x=(i-1.5)*.506
    slab('panel' if i in (0,3) else 'coat',x,0,.121,.13,.5,.74,.035 if i in (0,3) else .012)
    for j in (-1,1):
        for s in (-1,1):disc('bolt',x+.204*j,s*.337,.13,.005,.001)
for s in (-1,1):
    # wheel shrouds, retracted side rails and support plates
    slab('frame',0,s*.46,.033,.128,.38,.2,.041)
    slab('coat',0,s*.46,.128,.137,.342,.175,.03)
    for j in range(-3,4):slab('well',j*.029,s*.46,.137,.138,.013,.092)
    for k in (-1,1):
        x=k*.632
        slab('frame',x,s*.422,.038,.103,.802,.116,.025)
        slab('steel',x,s*.444,.104,.111,.702,.035)
        slab('rubber',x,s*.51,.041,.103,.72,.078,.015)
        slab('coat',x,s*.511,.103,.108,.65,.032)
        for dx in (-.32,.32):
            slab('frame',x+dx,s*.472,.027,.117,.105,.17,.02)
            disc('bolt',x+dx,s*.47,.117,.016,.004)
        disc('steel',k*.847,s*.258,.13,.086,.005)
        disc('rubber',k*.847,s*.258,.135,.074,.005)
        for j in range(6):disc('coat',k*.847+.053*cos(j*pi/3),s*.258+.053*sin(j*pi/3),.1399,.007,.0001)
        for j in range(3):
            slab('amber',k*(.49+j*.034),s*.51,.108,.11,.017,.056)
        slab('well',k*1.041,s*.248,.035,.112,.036,.155)
        slab('aqua' if k==1 else 'red',k*1.059,s*.248,.061,.09,.002,.126)
        for j in range(2):
            slab('white' if k==1 else 'amber',k*1.059,s*(.142+j*.022),.055,.095,.002,.012)
    slab('well',s*1.03,0,.041,.109,.058,.202)
    slab('lens',s*1.059,0,.05,.097,.002,.082)
    for j in (-1,1):slab('aqua',s*1.059,j*.073,.065,.081,.002,.015)
    slab('steel',0,s*.366,.121,.132,1.68,.012)
# Paint the vehicle ID on the top plate
for i,g in enumerate(['010101111101101','100100100100111','111101101101111','010110010010111']):
    for j,ch in enumerate(g):
        if ch=='1':slab('aqua' if i<2 else 'white',.71-(j//3)*.017,(7-i*4-j%3)*.017,.13,.131,.017,.017,.0002)
for k in range(3):
    for s in (-1,1):
        for j in range(6):slab('aqua',.31+.05*k-.011*j,s*(.006+.012*j),.13,.131,.018,.012,.0001)
with (D/'low.obj').open('w') as out:
    out.write('mtllib low.mtl\n')
    count=norm=0
    for c,group in faces.items():
        out.write('g '+c+'\nusemtl '+c+'\n')
        for p in group:
            u,v=[[b-a for a,b in zip(p[0],q)] for q in p[1:3]]
            w=[u[i-2]*v[i-1]-u[i-1]*v[i-2] for i in range(3)]
            out.write('vn '+fmt([a/math.hypot(*w) for a in w])+'\n')
            norm+=1
            for q in p:out.write('v '+fmt(q)+'\n')
            for j in range(2,len(p)):out.write(f'f {count+1}//{norm} {count+j}//{norm} {count+j+1}//{norm}\n')
            count+=len(p)
def tag(e,key,value=None,**attrs):
    t=E.SubElement(e,key,attrs)
    if value is not None:t.text=str(value)
    return t
def pose(t,*p):tag(t,'pose',fmt(p))
def inert(l,m,ix,iy,iz,z=0):
    a=tag(l,'inertial');tag(a,'mass',m);pose(a,0,0,z,0,0,0)
    i=tag(a,'inertia')
    for k,v in zip(('ixx','iyy','izz'),(ix,iy,iz)):tag(i,k,v)
def col(l,n,p,d,mu=.65):
    t=tag(l,'collision',name=n);pose(t,*p,0,0,0)
    g=tag(t,'geometry')
    if isinstance(d,tuple):tag(tag(g,'box'),'size',fmt(d))
    else:tag(tag(g,'sphere'),'radius',d)
    ode=tag(tag(tag(t,'surface'),'friction'),'ode')
    for key in ('mu','mu2'):tag(ode,key,mu)
root=E.Element('sdf',version='1.10')
m=tag(root,'model',name='low_amr')
l=tag(m,'link',name='chassis')
inert(l,114,9,40,49,.073)
v=tag(l,'visual',name='deck_visual')
tag(tag(tag(v,'geometry'),'mesh'),'uri','low.obj')
col(l,'deck',(0,0,.0825),(2.12,.77,.115))
for s,side in [(1,'left'),(-1,'right')]:
    col(l,side+'_cover',(0,.46*s,.131),(.38,.2,.014))
    for k in [-1,1]:
        col(l,f'{side}_arm{k}',(k*.632,s*.472,.073),(.802,.17,.092))
        col(l,f'{side}_support{k}',(k*.885,s*.304,.026),.0255,.001)
    wheel=tag(m,'link',name=side)
    pose(wheel,0,.46*s,.06,0,0,0)
    inert(wheel,3,.0043,.0054,.0043)
    for kind in ('visual','collision'):
        t=tag(wheel,kind,name='tire_'+kind);pose(t,0,0,0,pi/2,0,0)
        g=tag(tag(t,'geometry'),'cylinder');tag(g,'radius',.06);tag(g,'length',.102)
        if kind=='visual':
            mat=tag(t,'material')
            for key in ('ambient','diffuse'):tag(mat,key,'.035 .04 .05 1')
        else:
            ode=tag(tag(tag(t,'surface'),'friction'),'ode')
            for key in ('mu','mu2'):tag(ode,key,.9)
    j=tag(m,'joint',name=side+'_joint',type='revolute')
    tag(j,'parent','chassis');tag(j,'child',side);tag(tag(j,'axis'),'xyz','0 1 0')
p=tag(m,'plugin',filename='gz-sim-diff-drive-system',name='gz::sim::systems::DiffDrive')
for key,val in dict(left_joint='left_joint',right_joint='right_joint',wheel_separation=.92,wheel_radius=.06,topic='/amr/cmd_vel',odom_topic='/amr/odom',odom_publish_frequency=20,max_linear_velocity=1.5,min_linear_velocity=-1.5,max_angular_velocity=.8,min_angular_velocity=-.8,max_linear_acceleration=1,min_linear_acceleration=-1).items():tag(p,key,val)
# Four load pads on a common vertical carriage. All dimensions in metres.
lift=tag(m,'link',name='lift')
inert(lift,32,7.5,14,20,.109)
def block(name,x,y,z,a,b,h,color):
    t=tag(lift,'visual',name=name)
    pose(t,x,y,z,0,0,0)
    tag(tag(tag(t,'geometry'),'box'),'size',fmt((a,b,h)))
    mat=tag(t,'material')
    for k in ('ambient','diffuse'):tag(mat,k,color+' 1')
for s in (-1,1):
    block('beam'+str(s),0,.365*s,.095,1.57,.056,.042,'.18 .22 .26')
    block('cross'+str(s),.64*s,0,.093,.12,1.10,.042,'.95 .48 .05')
    col(lift,'bridge'+str(s),(.64*s,0,.093),(.12,1.10,.042),.8)
    for k in (-1,1):
        name=f'pad_{s}_{k}'
        block(name,.64*k,.493*s,.118,.279,.154,.022,'.96 .53 .08')
        block(name+'_rubber',.64*k,.493*s,.1345,.268,.146,.011,'.045 .05 .06')
        col(lift,name+'_contact',(.64*k,.493*s,.126),(.268,.146,.028),1.05)
# Three nested stages share a target in metres per stage.
for i in range(1,4):
    name='stage'+str(i) if i<3 else 'lift'
    parent='chassis' if i==1 else 'stage'+str(i-1)
    if i<3:
        carriage=tag(m,'link',name=name)
        inert(carriage,7,1.2,3.1,4,.075)
    else:carriage=lift
    for s in (-1,1):
        for k in (-1,1):
            t=tag(carriage,'visual',name=f'ram_{s}_{k}')
            pose(t,k*.64,s*.339,.067,0,0,0)
            cy=tag(tag(t,'geometry'),'cylinder')
            tag(cy,'radius',.055-.009*i);tag(cy,'length',.101)
            mat=tag(t,'material')
            for key in ('ambient','diffuse'):tag(mat,key,'.42 .48 .52 1' if i!=2 else '.15 .20 .24 1')
    j=tag(m,'joint',name='lift_axis'+str(i),type='prismatic')
    tag(j,'parent',parent);tag(j,'child',name)
    axis=tag(j,'axis');tag(axis,'xyz','0 0 1')
    limit=tag(axis,'limit')
    for key,val in dict(lower=-.003,upper=.08,effort=45000).items():tag(limit,key,val)
    p=tag(m,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    for key,val in dict(joint_name='lift_axis'+str(i),use_velocity_commands='true',cmd_max=.025,cmd_min=-.025,topic='/amr/lift',initial_position=0).items():tag(p,key,val)


E.indent(root)
E.ElementTree(root).write(D/'model.sdf')

