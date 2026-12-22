"""Quick check of vision/tire_fit.py with computed scans. No Gazebo or ROS needed.

Covers what the simulated parking lot does not contain: other car sizes, steered wheels, hidden
tires, sensor offset and missing rays. Prints errors at the car centre line and heading.
"""
import math,sys,time
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'vision'))
from tire_fit import find_car
from sensors import LIDARS

def rot(a):return np.array([(math.cos(a),math.sin(a)),(-math.sin(a),math.cos(a))])
def box(cx,cy,a,l,w):
    c=np.array([(1,1),(-1,1),(-1,-1),(1,-1)])/2*(l,w)@rot(a)+(cx,cy)
    return [(c[i],c[(i+1)%4]) for i in range(4)]
def car(x,y,a,track=1.65,base=2.82,l=.406,w=.22,steer=0.,skip=()):
    out=[]
    for k,(i,j) in enumerate([(1,1),(1,-1),(-1,1),(-1,-1)]):
        if k in skip:continue
        c=np.array((i*base/2,j*track/2))@rot(a)+(x,y)
        out+=box(*c,a+(steer if i<0 else 0),l,w)          # near axle is the steered one
    return out
def scan(segments,rng,noise=.005,bias=(0,0),drop=0.):
    pts=[]
    s=np.array(segments);p,q=s[:,0],s[:,1]
    for m,b in zip(LIDARS,bias):
        a=np.linspace(-math.pi/2,math.pi/2,361)+m.yaw
        d=np.stack([np.cos(a),np.sin(a)],1);o=np.array((m.x,m.y))
        e=q-p;f=p-o
        den=d[:,None,0]*e[None,:,1]-d[:,None,1]*e[None,:,0]
        with np.errstate(divide='ignore',invalid='ignore'):
            t=(f[:,0]*e[:,1]-f[:,1]*e[:,0])[None]/den
            u=(f[None,:,0]*d[:,None,1]-f[None,:,1]*d[:,None,0])/den
        t=np.where((t>.05)&(u>=0)&(u<=1),t,np.inf).min(1)
        ok=(t<20)&(rng.random(len(t))>=drop)
        pts.append(o+d[ok]*(t[ok]+b+rng.normal(0,noise,ok.sum()))[:,None])
    return np.concatenate(pts)

WALL=[(np.array((9.,-15.)),np.array((9.,15.)))]
def run(name,x,y,a,limit,scene=None,scans=10,**opt):
    """limit: (side mm, angle deg, along mm), or None when no car may be reported."""
    size={k:opt.pop(k) for k in ('track','base','l','w','steer','skip') if k in opt}
    if scene is None:
        side=np.array((0,2.7))@rot(a)
        scene=car(x,y,a,**size)+car(x+side[0],y+side[1],a)+car(x-side[0],y-side[1],a)+WALL
    worst=[0,0,0];lost=0;false=0
    for seed in range(10):
        rng=np.random.default_rng(seed)
        c,why=find_car(np.concatenate([scan(scene,rng,**opt) for _ in range(scans)]),scans)
        if limit is None:false+=c is not None;continue
        if c is None:lost+=1;continue
        dx,dy=c.x-x,c.y-y
        e=(abs(-dx*math.sin(a)+dy*math.cos(a))*1000,abs(math.degrees(c.angle-a)),abs(dx*math.cos(a)+dy*math.sin(a))*1000)
        worst=[max(v,n) for v,n in zip(worst,e)]
    if limit is None:
        ok=not false;print(f"{'ok  ' if ok else 'FAIL'} {name:44} reported a car {false}/10 times, last reason: {why}")
    else:
        ok=not lost and all(v<=n for v,n in zip(worst,limit))
        print(f"{'ok  ' if ok else 'FAIL'} {name:44} side {worst[0]:5.1f} mm  angle {worst[1]:4.2f} deg  along {worst[2]:5.1f} mm  lost {lost}/10")
    return ok

if __name__=='__main__':
    r=math.radians;near=(15,.5,30);t=time.monotonic()
    ok=[run('5.4 m ahead',5.4,0,0,near),
        run('5.4 m, 10 deg',5.4*math.cos(r(10)),5.4*math.sin(r(10)),r(10),near),
        run('just before entry',3.6,0,0,near),
        run('before entry, 0.1 m aside, 2 deg',3.6,.1,r(2),near),
        run('under the car centre',0,0,0,near),
        run('small car (1.48 / 2.40)',3.6,0,0,near,track=1.48,base=2.40,l=.38,w=.18),
        run('large car (1.72 / 3.10)',3.6,0,0,near,track=1.72,base=3.10,l=.46,w=.26),
        run('steered wheels 15 deg',3.6,0,0,near,steer=r(15)),
        run('steered wheels 30 deg',3.6,0,0,near,steer=r(30)),
        run('one far tire hidden',3.6,0,0,near,skip=(0,)),
        run('one near tire hidden',3.6,0,0,near,skip=(2,)),
        run('noise 20 mm',3.6,0,0,near,noise=.02),
        run('30% rays missing',3.6,0,0,near,drop=.3),
        run('range offset +20 mm on both LiDARs',3.6,0,0,near,bias=(.02,.02)),
        run('range offset +60 mm on both LiDARs',3.6,0,0,(15,.5,80),bias=(.06,.06)),
        run('under centre, offset +20 / -20 mm',0,0,0,near,bias=(.02,-.02)),
        run('single scan only',3.6,0,0,near,scans=1),
        run('empty bay between two cars',0,0,0,None,scene=car(5.4,2.7,0)+car(5.4,-2.7,0)+WALL),
        run('only two tires (halfway in)',1.4,0,0,None),
        run('wall and pillars only',0,0,0,None,scene=box(3,1,0,.44,.44)+box(3,-1.2,0,.44,.44)+box(6,1,0,.44,.44)+WALL)]
    print(f'{sum(ok)}/{len(ok)} passed in {time.monotonic()-t:.1f} s')
    sys.exit(not all(ok))
