"""Manual AMR driver. Gazebo poses guard the simulated demonstration."""
import sys,os,time,math,signal,select,fcntl
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V

TOP=.230
snapshot=None
def receive(m):
    global snapshot
    carposes={};robot=platform=None
    for p in m.pose:
        if p.name=='low_amr':robot=p
        elif p.name=='lift':platform=p
        elif p.name.startswith('car_F1-'):carposes[p.name]=p
    if not robot or not platform or not carposes:return
    r=robot.position
    name=min(carposes,key=lambda k:math.hypot(carposes[k].position.x-r.x,carposes[k].position.y-r.y))
    c=carposes[name].position
    yaw=lambda p:2*math.atan2(p.orientation.z,p.orientation.w)
    angle=yaw(robot)
    dx,dy=c.x-r.x,c.y-r.y
    along=dx*math.cos(angle)+dy*math.sin(angle)
    cross=dy*math.cos(angle)-dx*math.sin(angle)
    err=math.remainder(angle-yaw(carposes[name]),math.pi)
    stamp=m.header.stamp.sec+1e-9*m.header.stamp.nsec
    snapshot=(time.monotonic(),stamp,platform.position.z,along,cross,err,c.z,name[4:],r.x,r.y,angle)

def end(*_):raise SystemExit
def main():
    lock=open(os.environ.get('AMR_LOCK','/tmp/low-amr-drive.lock'),'a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:sys.exit('AMR control already active.')
    node=Node()
    node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',receive)
    pub=node.advertise('/amr/cmd_vel',Twist)
    lift=node.advertise('/amr/lift',Double)
    for sig in [signal.SIGHUP,signal.SIGINT,signal.SIGTERM]:signal.signal(sig,end)
    buf=b'';line='';last=0
    try:
        deadline=time.monotonic()+float(os.getenv("AMR_WAIT", 9))
        while not (snapshot and pub.has_connections() and lift.has_connections()):
            if time.monotonic()>deadline:sys.exit('Restart parking with the updated AMR and press Play.')
            time.sleep(.05)
        print('READY',flush=True)
        target=None;previous=set();stationary=None;old=None;report=0;warn='';until=0
        while True:
            if select.select([0],[],[],.04)[0]:
                data=os.read(0,8192)
                if not data:break
                buf+=data
                if b'\n' in buf:
                    *lines,buf=buf.split(b'\n')
                    line=lines[-1].decode('ascii').strip()
                    last=time.monotonic()
            now=time.monotonic()
            keys=set(line) if now-last<.25 else set()
            fresh=keys-previous;previous=keys
            tm,t,h,dx,dy,da,z,name,x,y,a=snapshot
            if old is None or t<old[0]:stationary=t
            elif t>old[0] and (math.hypot(x-old[1],y-old[2])>.012*(t-old[0]) or abs(math.remainder(a-old[3],2*math.pi))>.025*(t-old[0])):stationary=t
            old=t,x,y,a
            stale=now-tm>1.0
            aligned=abs(dx)<.065 and abs(dy)+.78*abs(math.sin(da))<.038
            down=h<.002;up=h>TOP-.002
            busy=not (down or up) or (target is not None and abs(h-target)>.002)
            stopped=t-stationary>.25
            if fresh & set('IK'):
                if stale or not stopped or keys & set('UDLRA'):
                    warn='STOP';until=now+2
                elif 'K' in fresh:
                    target=0.;until=0
                elif aligned:
                    target=TOP;until=0
                else:warn='ALIGN';until=now+2
            if target is not None:
                lift.publish(Double(data=target/3))
                busy=abs(h-target)>.002
            msg=Twist()
            carried=up and z>.11 and abs(dx)<.14 and abs(dy)<.075
            if not stale and not busy and (down or carried) and not keys & set('IK'):
                if 'A' in keys and down:
                    if abs(dy)<.03 and abs(da)<.012 and abs(dx)<6.5:
                        msg.linear.x=math.copysign(min(.95,abs(dx)*1.50),dx) if abs(dx)>.009 else 0.
                    else:warn='ALIGN';until=now+.5
                else:
                    msg.linear.x=(.80 if up else 1.50)*(('U' in keys)-('D' in keys))
                    msg.angular.z=(.40 if up else .80)*(('L' in keys)-('R' in keys))
            pub.publish(msg)
            if now-report>.15:
                status=('PAUSE' if stale else warn if now<until else 'LIFT' if busy else
                        'CARRY' if carried else 'LOWER' if up else 'MOVING' if not stopped else 'READY' if aligned else 'DRIVE')
                print(status,name,round(h*1000),round(dx*1000),round(dy*1000),flush=True)
                report=now
    finally:
        for _ in range(8):pub.publish(Twist());time.sleep(.03)
if __name__=='__main__':main()

