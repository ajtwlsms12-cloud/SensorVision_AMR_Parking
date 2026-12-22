"""Quick cases for the lift decisions with computed loads. No Gazebo or ROS needed."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'vision'))
from lift_logic import LiftGuard,LoadCell,Motion,Position,G,TOP
def run(name,expect,mass=1550,x=-.15,y=0.,pos=(0,0,0,4,.1),shift=None,stuck=None,lost=None,noise=0.,brake=0.,drive=False,note=''):
    """Load grows from 64 mm to 164 mm lift height. shift=(time after CARRY, dx, dy, mass factor)."""
    rng=np.random.default_rng(1);g,c,o=LiftGuard(),LoadCell(),Motion();h=v=0.;up=None;seen=[];top=0
    for k in range(int(16/.02)):
        t=k*.02
        if k%2==0:g.step(t,t>2,h,Position(*pos) if pos else None,c,o.steady(t))
        want=.8 if drive and up and up+.5<t<up+3 else 0.;a=np.clip((want-v)/.02,-1,1);v+=a*.02;o.add(t,v,0.)
        if not seen or seen[-1]!=g.phase:seen.append(g.phase)
        h+=np.clip(g.target-h,-.0015,.0015)
        if stuck:h=min(h,stuck)
        top=max(top,h)
        if g.phase=='CARRY' and up is None:up=t
        m,xx,yy=mass,x+brake*np.sin(3*t)+.05*a,y
        if shift and up and t>up+shift[0]:xx+=shift[1];yy+=shift[2];m*=shift[3]
        n=m*G*np.clip((h-.064)/.1,0,1)
        if rng.random()<noise:n*=rng.choice([0,3])
        if lost and t>lost:continue
        c.add(t,-314-n,-yy*n,xx*n)
    ok=g.phase==expect and note in g.note and (expect!='REJECT' or h<.002)
    print(f"{'ok  ' if ok else 'FAIL'} {name:34} {' > '.join(seen):48} top {top*1000:3.0f} mm  {g.note}");return ok
T=[run('normal','CARRY'),run('light car 1100 kg','CARRY',mass=1100),run('heavy car 2400 kg','CARRY',mass=2400),
   run('spikes in 30% of samples','CARRY',noise=.3),run('braking moves the centre 10 mm','CARRY',brake=.010),
   run('driving off and stopping at 1 m/s2','CARRY',drive=True),run('slips 40 mm while driving off','SLIP',drive=True,shift=(.7,.04,0,1),note='moved'),
   run('car not seen','REJECT',pos=None,note='not seen'),run('three tires','REJECT',pos=(0,0,0,3,.1),note='3 tires'),
   run('old sighting','REJECT',pos=(0,0,0,4,1.),note='not seen'),run('40 mm along','REJECT',pos=(.04,0,0,4,.1),note='off centre'),
   run('25 mm side','REJECT',pos=(0,.025,0,4,.1),note='off centre'),run('turned 2 deg','REJECT',pos=(0,0,.035,4,.1),note='off centre'),
   run('load 80 mm to the side','REJECT',y=.08,note='load off centre'),run('nothing on the pads','REJECT',mass=0,note='load'),
   run('too heavy 3000 kg','REJECT',mass=3000,note='kg'),run('too light 700 kg','REJECT',mass=700,note='700'),
   run('stuck before the check','REJECT',stuck=.05,note='stuck'),run('stuck at 200 mm','BADLOAD',stuck=.20,note='stuck'),
   run('slips 40 mm sideways','SLIP',shift=(1,0,.04,1),note='moved'),run('slips 40 mm along','SLIP',shift=(1,.04,0,1),note='moved'),
   run('car drops off','SLIP',shift=(1,0,0,.2),note='changed'),run('load sensor silent','SLIP',lost=12,note='no load'),
   run('no load sensor at all','REJECT',lost=.01,note='no load')]
print(f'{sum(T)}/{len(T)} passed');sys.exit(not all(T))
