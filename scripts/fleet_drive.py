"""Gazebo transport controller for the one-way inspection circuit."""
import math
import signal
import time
from functools import partial

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan

from fleet import LEGS,NAMES,spawn


def front_clearance(scan):
    gap=math.inf
    for i,d in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_step
        if math.isfinite(d) and abs(d*math.sin(a))<.78:
            gap=min(gap,d*math.cos(a))
    return gap


def target(leg,pose):
    x,y,yaw=pose
    a,b=LEGS[leg]
    if math.hypot(x-b[0],y-b[1])<.14:
        leg=(leg+1)%len(LEGS)
        a,b=LEGS[leg]
    heading=math.atan2(b[1]-a[1],b[0]-a[0])
    dx,dy=b[0]-x,b[1]-y
    distance=dx*math.cos(heading)+dy*math.sin(heading)
    side=dy*math.cos(heading)-dx*math.sin(heading)
    desired=heading+math.atan2(side,max(.3,min(1.1,distance)))
    err=math.remainder(desired-yaw,2*math.pi)
    speed=min(1.05,math.sqrt(.87*max(0,distance)),max(.08,1.45*distance))
    if abs(err)>.24:
        speed=0.
    return leg,speed,max(-.72,min(.72,2.4*err))


class Fleet:
    def __init__(self):
        self.node=Node()
        self.frame=None
        self.scan={}
        self.image={}
        self.leg={n:spawn(i)[0] for i,n in enumerate(NAMES)}
        self.status={n:'WAIT' for n in NAMES}
        self.motors={}
        self.callbacks=[]
        self.paused=False
        self.node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',self.poses)
        for n in NAMES:
            prefix='/fleet/'+n
            self.motors[n]=self.node.advertise(prefix+'/cmd_vel',Twist)
            for kind,topic,method in ((LaserScan,'/scan',self.laser),(Image,'/camera/image',self.camera)):
                cb=partial(method,n)
                self.callbacks.append(cb)
                self.node.subscribe(kind,prefix+topic,cb)

    def poses(self,msg):
        poses={p.name:(p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
               for p in msg.pose if p.name in self.motors}
        if len(poses)==len(NAMES):
            self.frame=(time.monotonic(),msg.header.stamp.sec+1e-9*msg.header.stamp.nsec,poses)

    def laser(self,name,msg):
        if len(msg.ranges)>1:
            self.scan[name]=(msg.header.stamp.sec+1e-9*msg.header.stamp.nsec,front_clearance(msg),msg)

    def camera(self,name,msg):
        if msg.width and len(msg.data)==3*msg.width*msg.height:
            self.image[name]=msg

    def step(self):
        if not self.frame or time.monotonic()-self.frame[0]>1.5:
            self.stop()
            return
        _,t,poses=self.frame
        for n,p in poses.items():
            scan=self.scan.get(n)
            msg=Twist()
            state='WAIT'
            if self.paused:
                state='PAUSE'
            elif scan and -.5<t-scan[0]<1.3:
                self.leg[n],v,w=target(self.leg[n],p)
                # A second guard catches another AMR in the near side blind spot.
                x,y,h=p
                gap=scan[1]
                for other,(ox,oy,_) in poses.items():
                    if n==other:continue
                    ahead=(ox-x)*math.cos(h)+(oy-y)*math.sin(h)
                    lateral=(oy-y)*math.cos(h)-(ox-x)*math.sin(h)
                    if ahead>0 and abs(lateral)<1.45:
                        gap=min(gap,ahead-1.4)
                if gap<1.75 and v>0:
                    state='BLOCKED'
                else:
                    msg.linear.x=v
                    msg.angular.z=w
                    state='DRIVE' if v else 'TURN'
            self.status[n]=state
            self.motors[n].publish(msg)

    def stop(self):
        for n,motor in self.motors.items():
            motor.publish(Twist())
            self.status[n]='WAIT'


def main():
    from fleet_view import monitor
    fleet=Fleet()
    def end(*_):
        raise SystemExit
    signal.signal(signal.SIGTERM,end)
    try:
        monitor(fleet)
    finally:
        for _ in range(5):
            fleet.stop()
            time.sleep(.03)


if __name__=='__main__':
    main()
