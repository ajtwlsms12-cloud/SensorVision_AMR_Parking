"""Gazebo-only axle alignment and coordinated physical roller transport."""
import math
import select
import sys
import time
from functools import partial

from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

from twin import AXLES, TARGET, stroke, selected_car

def clip(x, limit):
    return max(-limit,min(limit,x))


class Pair:
    def __init__(self, spec):
        self.spec = spec
        self.close = stroke(spec)
        self.node = Node()
        self.pose = None
        self.joints = {}
        self.pubs = {}
        self.callbacks = []
        self.state = 'IDLE'
        self.last_keys = ''
        self.stationary = 0.
        self.previous = None
        self.since = 0.
        self.deviation = None
        self.transverse = False
        self.node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',self.receive)
        for name in AXLES:
            prefix = '/twin/'+name
            cb = partial(self.feedback,name)
            self.callbacks.append(cb)
            self.node.subscribe(Model,prefix+'/state',cb)
            self.pubs[name] = (self.node.advertise(prefix+'/cmd_vel',Twist),
                               self.node.advertise(prefix+'/grip/reach',Double),
                               self.node.advertise(prefix+'/grip/close',Double),
                               self.node.advertise(prefix+'/grip/steer',Double))

    def receive(self,m):
        data = {p.name:(p.position.x,p.position.y,p.position.z,
                        2*math.atan2(p.orientation.z,p.orientation.w)) for p in m.pose
                if p.name in (TARGET,'amr_front','amr_rear') or p.name.startswith('wheel_')}
        if all(k in data for k in (TARGET,'amr_front','amr_rear','wheel_FL','wheel_FR','wheel_RL','wheel_RR')):
            self.pose = time.monotonic(),m.header.stamp.sec+m.header.stamp.nsec*1e-9,data

    def feedback(self,name,m):
        self.joints[name] = time.monotonic(),{j.name:j.axis1.position for j in m.joint}

    def ready(self):
        now = time.monotonic()
        return self.pose and now-self.pose[0]<.6 and all(
            name in self.joints and now-self.joints[name][0]<.6 and len(self.joints[name][1])==8
            for name in AXLES)

    def at(self,angle,close,tolerance=.004):
        return all(abs(v-(angle if k.startswith('reach') else close))<tolerance
                   for _,j in self.joints.copy().values() for k,v in j.items() if not k.startswith('steer'))

    def steered(self):
        return all(abs(v-self.transverse*math.pi/2)<.008 for _,j in self.joints.copy().values()
                   for k,v in j.items() if k.startswith('steer'))

    def go(self,state):
        self.since = self.t
        self.state = state

    def stop(self):
        for motor,*_ in self.pubs.values():
            motor.publish(Twist())

    def step(self,keys):
        if not self.ready():
            self.stop()
            return 'WAIT'
        _,self.t,data = self.pose
        x,y,z,yaw = data[TARGET]
        c,s=math.cos(yaw),math.sin(yaw)
        self.car=(x,y,z)
        self.errors=[]
        self.clearance=[]
        self.centres=[]
        for name,axle in zip(AXLES,('F','R')):
            a,b,_,heading = data['amr_'+name]
            l,r = (data['wheel_'+axle+side] for side in ('L','R'))
            dx,dy=a-x,b-y
            self.errors.append((dx*c+dy*s-(l[0]+r[0])/2, -dx*s+dy*c-(l[1]+r[1])/2,
                                math.remainder(heading-yaw-math.pi,2*math.pi)))
            self.clearance.extend([z+wheel[2]-self.spec.radius for wheel in (l,r)])
            self.centres.append((a,b))
        if not self.previous:
            self.stationary=self.t
        else:
            t0,xy=self.previous
            if any(math.dist(a,b)>.012*(self.t-t0)+.00005 for a,b in zip(xy,self.centres)):
                self.stationary=self.t
        self.previous=self.t,self.centres
        still=self.t-self.stationary>.32
        just=set(keys)-set(self.last_keys)
        self.last_keys=keys
        aligned=all(abs(a)<.013 and abs(b)<.025 and abs(h)<.025 for a,b,h in self.errors)
        opened=math.pi/2
        if self.state in ('IDLE','READY','ALIGN'):
            if 'I' in just and still and aligned and self.at(0.,0.):
                self.go('UNFOLD')
            elif 'A' in keys and not aligned:
                self.go('ALIGN')
            else:
                self.go('READY' if aligned and still else 'IDLE')
        if ('K' in just and still and self.steered() and not self.transverse
                and self.state in ('GRIP','CARRY','HOLD','UNFOLD')):
            self.go('RELEASE' if self.state!='UNFOLD' else 'FOLD')
        if self.state=='UNFOLD' and self.at(opened,0.):
            self.go('GRIP' if aligned else 'FOLD')
        good = (min(self.clearance)>.023 and max(self.clearance)-min(self.clearance)<.025
                and all(abs(a)<.05 and abs(b)<.045 and abs(h)<.05 for a,b,h in self.errors))
        if self.state=='GRIP' and self.t-self.since>2.6 and self.at(opened,self.close) and good:
            self.go('CARRY')
        if self.state=='CARRY':
            if self.at(opened,self.close):
                self.deviation=None
            elif self.deviation is None:
                self.deviation=self.t
            if (not good or not self.at(opened,self.close,.018)
                    or self.deviation is not None and self.t-self.deviation>.15):
                self.go('HOLD')
        if self.state=='RELEASE' and self.at(opened,0.) and max(self.clearance)<.012:
            self.go('FOLD')
        if self.state=='FOLD' and self.at(0.,0.):
            self.go('IDLE')
        if self.state in ('GRIP','UNFOLD') and self.t-self.since>7:
            self.go('HOLD' if self.state=='GRIP' else 'FOLD')

        spread = self.state in ('UNFOLD','GRIP','CARRY','RELEASE','HOLD')
        pinch = self.state in ('GRIP','CARRY','HOLD')
        v = ('U' in keys)-('D' in keys)
        lateral = ('L' in keys)-('R' in keys)
        requested = bool(lateral and self.state=='CARRY')
        if still and self.steered():
            self.transverse=requested
        rolling=self.steered() and requested==self.transverse
        for i,name in enumerate(AXLES):
            motor,fold,clamp,steer=self.pubs[name]
            msg=Twist()
            along,side,angle=self.errors[i]
            if not rolling:
                pass
            elif self.state=='ALIGN' and max(abs(e[1]) for e in self.errors)<.10:
                msg.linear.x=clip(along*1.65,min(.60,math.sqrt(.76*abs(along))))
                msg.angular.z=clip(-2*angle+side*msg.linear.x*3,.16)
            elif self.state=='CARRY' and lateral:
                msg.linear.x=(1 if i==0 else -1)*(.27*lateral+clip(.9*side,.025))
            elif self.state=='CARRY' and v:
                msg.linear.x=.42*v+clip((along-self.errors[1-i][0])*.8,.035)
                msg.angular.z=clip(-1.8*angle,.055)
            elif self.state in ('IDLE','READY') and v:
                msg.linear.x=.5*v
            motor.publish(msg)
            steer.publish(Double(data=opened if self.transverse else 0.))
            fold.publish(Double(data=opened if spread else 0.))
            clamp.publish(Double(data=self.close if pinch else 0.))
        if self.state=='CARRY' and not rolling:
            return 'STEERING'
        return self.state


def main():
    pair=Pair(selected_car())
    last=report=0.
    keys=''
    try:
        while True:
            if select.select([sys.stdin],[],[],.025)[0]:
                row=sys.stdin.readline()
                if not row:
                    break
                keys=row.strip()
                last=time.monotonic()
            now=time.monotonic()
            state=pair.step(keys if now-last<.25 else '')
            if now-report>.14 and hasattr(pair,'errors'):
                print(state,'PAIR',round(min(pair.clearance)*1000),
                      *(round(e[0]*1000) for e in pair.errors),flush=True)
                report=now
    finally:
        for _ in range(6):
            pair.stop()
            time.sleep(.03)


if __name__=='__main__':
    main()
