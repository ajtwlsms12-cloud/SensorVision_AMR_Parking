"""Quick closed loop runs of tracking and driving with computed scans. No Gazebo or ROS needed.

Simulates the robot, wheel odometry with errors and the LiDARs, and drives with
vision/align_logic.py using only vision/car_tracker.py. True positions are used for scoring only.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import math,sys,time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parent.parent/'vision')]
from tire_cases import car as tires,scan
from car_tracker import CarTracker,from_frame,to_frame
from align_logic import Aligner,View

def drive(name,x=-5.4,y=0.,a=0.,expect='DONE',odo=(1.,1.,0.),noise=.005,bias=(0,0),drop=0.,size={},push=None,hide=None,limit=150,seed=1):
    """Car centre is the world origin, its centre line the X axis. odo: speed scale, turn scale, turn drift per metre."""
    rng=np.random.default_rng(seed);rx=np.array((x,y,math.radians(a)));odom=np.zeros(3)
    world=np.array(tires(0,0,0,**size)+tires(0,2.7,0)+tires(0,-2.7,0)+[((3.,-9.),(3.,9.))])
    tracker,logic=CarTracker(),Aligner();merged=[];v=w=0.;cmd=(0.,0.);gap=0;worst=0;deep=0;phases=['ALIGN'];why=[];lost=0
    dt=.05;c=None;pushed=False;sizes=None
    for k in range(int(limit/dt)):
        t=k*dt
        v+=np.clip(cmd[0]-v,-dt,dt);w+=np.clip(cmd[1]-w,-2*dt,2*dt)
        for p,(sv,sw,d) in ((rx,(1,1,0)),(odom,odo)):
            p+=(v*sv*math.cos(p[2])*dt,v*sv*math.sin(p[2])*dt,(w*sw+d*abs(v))*dt)
        if push and not pushed and rx[0]>push[0]:rx[1]+=push[1];rx[2]+=math.radians(push[2]);pushed=True
        if k%2==0:
            R=np.array([(math.cos(rx[2]),-math.sin(rx[2])),(math.sin(rx[2]),math.cos(rx[2]))])
            if hide and hide[0]<rx[0]<hide[1]:pts=np.zeros((0,2))
            else:pts=scan((world-rx[:2])@R,rng,noise=noise,bias=bias,drop=drop)
            A=np.array([(math.cos(odom[2]),math.sin(odom[2])),(-math.sin(odom[2]),math.cos(odom[2]))])
            merged=(merged+[pts@A+odom[:2]])[-5:]
            c,reason=tracker.update(t,(np.concatenate(merged)-odom[:2])@A.T,len(merged),tuple(odom))
            if c:
                n=c.wheels
                err=abs(from_frame(tuple(rx),0,0,0)[1]-c.y) if abs(rx[0])<3.4 else 0
                worst=max(worst,err)
            elif phases[-1]=='ENTER':lost+=1
        if tracker.pose is None:
            cmd=logic.blind(t)
            if logic.phase=='LOST':break
            continue
        qx,qy,qa=from_frame(tuple(odom),*tracker.pose)
        view=View(t,qx*math.cos(qa)+qy*math.sin(qa),qx*math.sin(qa)-qy*math.cos(qa),-qa,n,tracker.seen,abs(v)+abs(w),target=tracker.target)
        cmd=logic.step(view)
        if logic.phase!=phases[-1]:
            phases.append(logic.phase)
            if logic.note and logic.phase in('BACK','FAILED','LOST'):why.append(logic.note)
        # Robot side at both ends against the inner tire faces (true positions)
        if -2.75<rx[0]<2.75:
            half=size.get('track',1.65)/2-size.get('w',.22)/2
            gap=max(gap,max(abs(rx[1]+e*math.sin(rx[2]))+.56*math.cos(rx[2]) for e in(-1.06,1.06))/half)
        if logic.phase in('FAILED','LOST') or logic.phase=='DONE' and logic.note=='ready to lift' and abs(v)<1e-3:break
    e=(rx[0]*1000,rx[1]*1000,math.degrees(rx[2]))
    lift=abs(e[0])<65 and abs(e[1])+780*abs(math.sin(rx[2]))<38      # limits in scripts/drive.py
    ok=logic.phase==expect and gap<1 and (expect!='DONE' or lift)
    return ok,f"{'ok  ' if ok else 'FAIL'} {name:36} {logic.phase:6} along {e[0]:+6.1f} side {e[1]:+6.1f} mm angle {e[2]:+5.2f}  track err {worst*1000:4.1f} mm  unseen {lost}  {t:5.1f} s  {'; '.join(why)}"
def job(a):return drive(a[0],**a[1])

SMALL=dict(track=1.48,base=2.40,l=.38,w=.18);LARGE=dict(track=1.72,base=3.10,l=.46,w=.26)
CASES=[('straight ahead',{}),('30 cm left',dict(y=.3)),('30 cm right',dict(y=-.3)),
       ('turned +10 deg',dict(a=10)),('turned -10 deg',dict(a=-10)),('30 cm left, turned away',dict(y=.3,a=10)),
       ('odometry 3% long, drifting',dict(y=.1,odo=(1.03,.97,.01))),('odometry 3% short, drifting',dict(y=-.1,odo=(.97,1.05,-.01))),
       ('small car',dict(y=.1,size=SMALL)),('large car',dict(y=.1,size=LARGE)),('steered wheels 25 deg',dict(size=dict(steer=math.radians(25)))),
       ('noise 20 mm',dict(y=.1,noise=.02)),('30% rays missing',dict(drop=.3)),('LiDAR offset +20 mm',dict(bias=(.02,.02))),
       ('LiDAR offset +40 / -20 mm',dict(bias=(.04,-.02))),
       ('pushed 50 mm aside while entering',dict(push=(-2.0,.05,0))),('pushed 2 deg while entering',dict(push=(-1.5,0,2))),
       ('slipped 10 deg in front of the car',dict(push=(-4.6,0,10),expect='LOST')),('slipped 1 m to the side',dict(push=(-4.8,.9,0),expect='LOST')),
       ('blind for 0.1 m',dict(hide=(-1.5,-1.4))),('blind from halfway',dict(hide=(-1.5,9),expect='LOST'))]
if __name__=='__main__':
    t=time.monotonic();pick=[c for c in CASES if len(sys.argv)<2 or sys.argv[1] in c[0]]
    with Pool(8) as pool:
        res=[]
        for ok,line in pool.imap(job,pick):print(line,flush=True);res.append(ok)
    print(f'{sum(res)}/{len(res)} passed in {time.monotonic()-t:.0f} s');sys.exit(not all(res))
