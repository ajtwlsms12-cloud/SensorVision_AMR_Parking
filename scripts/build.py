"""Generate the parking world, common car geometry and bay registry (SI)."""
from pathlib import Path
from math import pi, sin, cos, atan2, hypot, sqrt
import csv, hashlib
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parent.parent/'worlds'
W=2.7
MASS=1550
FONT=dict(I='111/010/010/010/111',N='10001/11001/10101/10011/10001',
          O='111/101/101/101/111',U='101/101/101/101/111',T='111/010/010/010/010',
          F='111/100/110/100/100',**{'1':'010/110/010/010/111','2':'111/001/111/100/111',
          '3':'111/001/111/001/111','4':'101/101/111/001/001'})
COLORS=dict(pavement='545f69', bay='697784', concrete='a7b2ba', dark='263342',
    stripe='f4f8f8', yellow='ffc43d', green='1cc5a5', red='ef5150', body='c6d9e3',
    glass='203349', rubber='131a21', rim='82939e', lamp='fffbe6',
    F1='12aa99')
def num(*a):
    return ' '.join(f'{x:.7g}' for x in a)
def rgb(h):
    return [int(h[i:i+2],16)/255 for i in (0,2,4)]
(ROOT/'palette.mtl').write_text(''.join(f'newmtl {k}\nKa {num(*rgb(v))}\nKd {num(*rgb(v))}\nKs 0.05 0.05 0.05\nd 1\nillum 2\n' for k,v in COLORS.items()))

class Mesh:
    def __init__(self):
        self.faces={}
    def face(self,c,*points):
        self.faces.setdefault(c,[]).append(points)
    def box(self,c,x,y,z,a,b,h,tilt=0):
        def p(i,j,k):
            return x+i*a/2,y+(j*b*cos(tilt)-k*h*sin(tilt))/2,z+(j*b*sin(tilt)+k*h*cos(tilt))/2
        v=[p(i,j,k) for k in (-1,1) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
        for face in [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]:
            self.face(c,*(v[i] for i in face))
    def rect(self,c,x,y,z,a,b):
        self.face(c,*[(x+i*a/2,y+j*b/2,z) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))])
    def arrow(self,x,y,z,angle,c='stripe'):
        def pt(a,b):
            return (x+a*cos(angle)-b*sin(angle),y+a*sin(angle)+b*cos(angle),z)
        self.face(c,pt(-1.45,-.17),pt(.25,-.17),pt(.25,.17),pt(-1.45,.17))
        self.face(c,pt(.25,-.78),pt(1.45,0),pt(.25,.78))
    def label(self,text,x,y,scale,sign=1):
        x0=-(sum(len(FONT[ch].split('/')[0])+1 for ch in text)-1)/2
        for ch in text:
            for i,line in enumerate(FONT[ch].split('/')):
                for j,p in enumerate(line):
                    if p=='1': self.rect('stripe',x+sign*(x0+j+.5)*scale,y+sign*(2-i)*scale,.022,scale,scale)
            x0+=len(line)+1
    def save(self,name):
        with (ROOT/name).open('w') as f:
            f.write('mtllib palette.mtl\n')
            n=t=0
            for c,faces in self.faces.items():
                f.write(f'g {c}\nusemtl {c}\n')
                for v in faces:
                    a,b,d=v[:3]
                    u=[i-j for i,j in zip(b,a)]
                    w=[i-j for i,j in zip(d,a)]
                    normal=[u[i-2]*w[i-1]-u[i-1]*w[i-2] for i in range(3)]
                    length=sqrt(sum(q*q for q in normal))
                    t+=1
                    f.write('vn '+num(*(q/length for q in normal))+'\n')
                    for p in v: f.write('v '+num(*p)+'\n')
                    for j in range(2,len(v)):
                        f.write(f'f {n+1}//{t} {n+j}//{t} {n+j+1}//{t}\n')
                    n+=len(v)

def make_car():
    m=Mesh()
    # Longitudinal axis +X. Loft the cabin and the lower body separately.
    def loft(c,sections):
        prev=None
        for x,b,h,w,v in sections:
            ring=[(x,-w,b),(x,w,b),(x,v,h),(x,-v,h)]
            if prev is None: m.face(c,*ring[::-1])
            else:
                for i in range(4): m.face(c,prev[i-1],prev[i],ring[i],ring[i-1])
            prev=ring
        m.face(c,*prev)
    # Leave a physical and visible recess above each tire.
    loft('body',[(-2.30,.29,.76,.81,.82),(-2.06,.26,.89,.86,.88),(-1.78,.26,.93,.88,.9),
                 (-1.77,.69,.93,.88,.90),(-1.05,.69,.94,.88,.9),(-1.04,.25,.94,.89,.9),
                 (1.04,.25,.9,.89,.9),(1.05,.69,.90,.88,.90),(1.77,.69,.84,.88,.90),
                 (1.78,.26,.84,.88,.9),(2.06,.26,.79,.88,.86),(2.3,.29,.67,.8,.79)])
    for sign in (-1,1):
        m.box('dark',1.41*sign,0,.495,.72,1.31,.385)
        m.box('dark',-.17,sign*.783,1.14,.067,.046,.5)
        m.box('dark',0,sign*.9,.6,.012,.006,.55)
        for hx in (-.8,.2):m.box('rim',hx,sign*.904,.81,.17,.012,.024)
    loft('glass',[(-1.78,.86,.95,.83,.82),(-.96,.87,1.45,.86,.69),(-.56,.87,1.5,.86,.69),
                  (.5,.87,1.48,.86,.69),(1.39,.84,.9,.84,.82)])
    m.box('body',-.18,0,1.49,1.38,1.39,.045)
    for s in (-1,1):
        m.box('lamp',2.294,s*.565,.57,.025,.39,.115)
        m.box('red',-2.303,s*.57,.65,.02,.43,.15)
        m.box('body',.81,s*.936,1.02,.21,.15,.105)
    m.box('dark',2.303,0,.425,.02,.85,.23)
    m.box('stripe',-2.31,0,.5,.025,.46,.12)
    m.save('sedan.obj')
make_car()

def tag(e,k,v=None,**kw):
    p=ET.SubElement(e,k,kw)
    if v is not None: p.text=str(v)
    return p
def collision(link,name,xyz,size,mu=.8,tilt=0):
    col=tag(link,'collision',name=name)
    tag(col,'pose',num(*xyz,tilt,0,0))
    tag(tag(tag(col,'geometry'),'box'),'size',num(*size))
    ode=tag(tag(tag(col,'surface'),'friction'),'ode')
    tag(ode,'mu',mu);tag(ode,'mu2',mu)
def visual(link,file):
    v=tag(link,'visual',name='geometry')
    tag(tag(tag(v,'geometry'),'mesh'),'uri',file)
    tag(v,'cast_shadows','false')
def model(name,x,y,z,yaw=0,fixed=True):
    m=tag(world,'model',name=name)
    tag(m,'static',str(fixed).lower())
    tag(m,'pose',num(x,y,z,0,0,yaw))
    return tag(m,'link',name='base')
G=9.80665
AXLE=1.41
TRACK=.825
KT=190000.
CW=22.0
TW=22.0
R=.313
records=[]

def inertia(l,m,xyz,moments):
    a=tag(l,'inertial')
    tag(a,'mass',m);tag(a,'pose',num(*xyz,0,0,0))
    I=tag(a,'inertia')
    for key,val in zip(('ixx','iyy','izz'),moments): tag(I,key,val)

def part(l,n,c,p,d,physical=True):
    v=tag(l,'visual',name='vis_'+n)
    tag(v,'pose',num(*p,0,0,0))
    tag(tag(tag(v,'geometry'),'box'),'size',num(*d))
    mat=tag(v,'material')
    for key in ('ambient','diffuse'):tag(mat,key,num(*rgb(COLORS[c]),1))
    if physical: collision(l,n,p,d)

def cylinder(l,n,c,r,w,offset=0,physical=False):
    for kind in (['visual','collision'] if physical else ['visual']):
        obj=tag(l,kind,name=kind+'_'+n)
        tag(obj,'pose',num(0,offset,0,pi/2,0,0))
        g=tag(tag(obj,'geometry'),'cylinder')
        tag(g,'radius',r);tag(g,'length',w)
        if kind=='visual':
            mat=tag(obj,'material')
            for key in ('ambient','diffuse'):tag(mat,key,num(*rgb(COLORS[c]),1))
        else:
            ode=tag(tag(tag(obj,'surface'),'friction'),'ode')
            for k in ('mu','mu2'):tag(ode,k,.88)

def joint(m,name,a,b,axis,k=0,c=0,ref=0,limits=None,friction=0):
    j=tag(m,'joint',name=name,type='prismatic' if k else 'revolute')
    tag(j,'parent',a);tag(j,'child',b)
    ax=tag(j,'axis');tag(ax,'xyz',axis)
    if limits:
        lim=tag(ax,'limit');tag(lim,'lower',limits[0]);tag(lim,'upper',limits[1])
    dyn=tag(ax,'dynamics')
    tag(dyn,'damping',c)
    if friction:tag(dyn,'friction',friction)
    if k:
        tag(dyn,'spring_reference',ref);tag(dyn,'spring_stiffness',k)

def car(name,x,y,z,yaw):
    l=model(name,x,y,z+.0001,yaw,False)
    parent=world[-1]
    visual(l,'sedan.obj')
    # The body is the sprung mass. The four hubs and tread rings carry their own mass.
    key=hashlib.sha256(name.encode()).digest()
    load=0 if name=='car_F1-A02' else int(key[0]*.48)
    ms=MASS-4*(CW+TW)+load
    cx=(.17*(ms-load)-.83*load)/ms
    cy=(key[1]/255-.5)*.038 if load else 0
    cz=(.58*(ms-load)+.74*load)/ms
    inertia(l,ms,(cx,cy,cz),(460+.3*load,2020+load,2110+load))
    records.append((name,MASS+load,load,ms*cx/(MASS+load),ms*cy/(MASS+load),(ms*cz+4*(CW+TW)*R)/(MASS+load)))
    # Wheel wells left open. Low components are separate contact shapes.
    collision(l,'floorpan',(0,0,.59),(2.1,1.76,.66))
    collision(l,'cabin',(-.19,0,1.2),(2.37,1.47,.57))
    for i in (-1,1):
        collision(l,'hood'+str(i),(i*1.67,0,.74),(1.2,1.77,.14))
        collision(l,'overhang'+str(i),(i*2.035,0,.497),(.53,1.69,.42))
        part(l,'subframe'+str(i),'dark',(i*1.41,0,.246),(.31,1.23,.09))
        part(l,'crossmember'+str(i),'rim',(i*.83,0,.233),(.095,1.38,.06))
        part(l,'sill'+str(i),'dark',(0,i*.788,.235),(2.09,.14,.086))
        part(l,'rail'+str(i),'dark',(0,i*.53,.245),(3.66,.086,.082))
        for j in (-1,1):
            part(l,f'jack_{i}_{j}','rubber',(.91*i,.772*j,.188),(.115,.105,.028))
    part(l,'engine_guard','dark',(1.48,0,.252),(.85,.94,.104))
    part(l,'rear_tank','dark',(-.83,.03,.257),(.68,.89,.107))
    part(l,'tunnel','rim',(0,-.18,.245),(1.95,.23,.056))
    part(l,'exhaust','dark',(-.42,-.18,.208),(2.9,.058,.054))
    part(l,'silencer','rim',(-1.94,-.25,.252),(.48,.32,.12))
    for i in (-1,1):
        for j in (-1,1):
            side=('F' if i==1 else 'R')+('L' if j==1 else 'R')
            k,c=(30500,2100) if i==1 else (25500,1750)
            # Reference preload stays constant across payloads.
            force=(MASS-4*(CW+TW))*G*(1+i*.17/AXLE)/4
            hub='hub_'+side; slide='contact_'+side; wheel='wheel_'+side
            def child(n):
                a=tag(parent,'link',name=n)
                tag(a,'pose',num(i*AXLE,j*TRACK,R,0,0,0))
                return a
            h=child(hub);inertia(h,CW,(0,0,0),(.17,.28,.17))
            cylinder(h,'hub','rim',.186,.225)
            cylinder(h,'center','dark',.071,.231)
            part(h,'arm','rim',(0,-j*.185,-.036),(.095,.24,.05))
            joint(parent,'susp_'+side,'base',hub,'0 0 1',k,c,-force/k,(-.078,.082))
            a=child(slide);inertia(a,1,(0,0,0),(.02,.02,.02))
            joint(parent,'tire_'+side,hub,slide,'0 0 1',KT,700,-(force+CW*G)/KT,(-(force+CW*G)/KT,.029))
            t=child(wheel);inertia(t,TW-1,(0,0,0),(.84,1.46,.84))
            cylinder(t,'tread','rubber',R,.22,physical=True)
            for n in range(5):
                theta=n*2*pi/5
                part(t,'lug'+str(n),'stripe',(.225*cos(theta),j*.111,.225*sin(theta)),(.025,.002,.01),False)
            joint(parent,'spin_'+side,slide,wheel,'0 1 0',c=.14,friction=.5)


root=ET.Element('sdf',version='1.10')
world=tag(root,'world',name='parking')
tag(world,'gravity','0 0 -9.80665')
physics=tag(world,'physics',name='parking_dart',type='ignored')
tag(physics,'max_step_size',.001);tag(physics,'real_time_factor',1)
scene=tag(world,'scene')
tag(scene,'ambient','0.69 0.69 0.69 1');tag(scene,'background','0.77 0.84 0.9 1');tag(scene,'shadows','false')
light=tag(world,'light',name='sun',type='directional')
tag(light,'direction','-0.4 0.3 -1');tag(light,'diffuse','0.55 0.55 0.55 1');tag(light,'cast_shadows','false')
slots=[]
for floor in (1,):
    z=0
    color=f'F{floor}'
    m=Mesh()
    link=model(f'deck_{floor}',0,0,z)
    def solid(c,x,y,h,a,b,d,tilt=0):
        m.box(c,x,y,h,a,b,d,tilt)
        collision(link,'solid_'+str(len(link)),(x,y,h),(a,b,d),.8,tilt)
    solid('pavement',0,0,-.15,84,90,.3)
    solid('concrete',0,44.88,.55,84,.24,1.1)
    solid('concrete',0,-44.88,.55,68,.24,1.1)
    occupied=set(sorted(range(250),key=lambda i:hashlib.sha256(f'park-{floor}-{i}'.encode()).digest())[:50])
    for row in range(10):
        y0=(row//2-2)*18
        s=1 if row%2 else -1
        y=y0+6.05*s
        m.rect('bay',0,y,.003,67.5,5.3)
        m.rect('stripe',0,y+s*2.6,.008,67.5,.1)
        for i in range(26):
            m.rect('stripe',(i-12.5)*W,y,.008,.095,5.3)
        for col in range(25):
            x=(col-12)*W
            i=row*25+col
            name=f'F{floor}-{chr(65+row)}{col+1:02d}'
            yaw=-s*pi/2
            slots.append((name,floor,round(x,2),round(y,2),round(z,2),-s*90,int(i in occupied)))
            if i in occupied: car('car_'+name,x,y,z,yaw)
        if s==1:
            for x in range(-32,33,4): m.rect('yellow',x,y0,.01,2,.09)
            for x in [-25,0,25]:
                m.arrow(x,y0-1.7,.01,0);m.arrow(x,y0+1.7,.01,pi)
    for y in [-27,-9,9,27]:
        for j in range(0,26,5):
            x=(j-12.5)*W
            solid('concrete',x,y,1.65,.44,.44,3.3)
            m.box(color,x,y,1.35,.46,.46,1.6)
            m.box('yellow',x,y,.3,.46,.46,.18)
    for side in (-1,1):
        solid('concrete',side*41.88,0,.55,.24,90,1.1)
        for y in range(-40,41,4): m.rect('yellow',side*37.9,y,.009,.1,2)
        for y in (-18,0,18):
            m.arrow(side*37.9+1.85,y,.011,pi/2)
            m.arrow(side*37.9-1.85,y,.011,-pi/2)
    for side,c in [(-1,'green'),(1,'red')]:
        x=side*38
        solid('pavement',x,-51,-.15,8,12,.3)
        m.rect(c,x,-48,.008,7.8,5.8)
        m.arrow(x,-48,.018,-side*pi/2)
        m.label('IN' if side<0 else 'OUT',x,-53,.58)
        for dx in (-3.82,3.82): solid('dark',x+dx,-44.8,1.58,.3,.3,3.16)
        solid(c,x,-44.8,3,7.94,.34,.32)
    for y in (-44.55,44.55):
        m.box(color,0,y,.82,67.5,.12,.43)
    m.save(f'deck{floor}.obj')
    visual(link,f'deck{floor}.obj')
with (ROOT.parent/'data/bays.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(('bay','floor','x_m','y_m','z_m','yaw_deg','occupied'))
    writer.writerows(slots)
ET.indent(root)
ET.ElementTree(root).write(ROOT/'parking.sdf',encoding='utf-8',xml_declaration=True)
with (ROOT.parent/'data/vehicles.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['model','mass_kg','cargo_kg','nominal_cg_x','nominal_cg_y','nominal_cg_z'])
    w.writerows(records)
for m in world.findall('model'):
    if m.get('name').startswith('car_') and m.get('name')!='car_F1-A02':
        m.find('static').text='true'
        for j in m.findall('joint'): m.remove(j)
        m.find('pose').text=m.findtext('pose').replace(' 0.0001 ',' 0 ')
ET.ElementTree(root).write(ROOT/'parking-lite.sdf',encoding='utf-8',xml_declaration=True)
print('Bays:',len(slots),'Cars:',len(records))
