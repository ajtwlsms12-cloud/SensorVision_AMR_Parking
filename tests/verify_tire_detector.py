"""Isolated Gazebo check of vision/tire_detector.py. Needs: source /opt/ros/jazzy/setup.bash

Places the robot at known positions, without driving, and compares the detected car with the
simulator's true positions. The true positions are used for scoring only.
An argument runs only the cases whose name contains it. Without one, the cases are shared between
two simulations that run at the same time.
"""
import csv,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
root=Path(__file__).resolve().parent.parent
part=None
if len(sys.argv)<2:
    jobs=[subprocess.Popen([sys.executable,__file__,'--part',str(k)]) for k in range(2)]
    bad=sum(bool(j.wait()) for j in jobs)
    print('ALL PASS' if not bad else f'{bad} of 2 parts FAILED');sys.exit(bool(bad))
if sys.argv[1]=='--part':part=int(sys.argv[2])
os.environ['GZ_PARTITION']='tire_test_'+str(os.getpid())
os.environ['ROS_DOMAIN_ID']=str(91+(part or 0))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import rclpy
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from gz.transport13 import Node as GzNode
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V

bays={r['bay']:r for r in csv.DictReader((root/'data/bays.csv').open())}
row=[bays[f'F1-A{i:02d}'] for i in range(1,26)]
busy=[r['occupied']=='1' for r in row]
empty=next(row[i]['bay'] for i in range(1,24) if busy[i-1] and not busy[i])
near=(15,.5,30)
far=(15,.5,60)    # Gazebo's LiDAR reads tires 4-5 m away 1-3 cm too far; distance is measured again up close
# name, bay, distance to bay centre, robot shifted left, robot turned left (deg), limits (side mm, angle deg, along mm)
CASES=[('start position','F1-A02',5.4,0,0,far),
       ('30 cm to the left','F1-A02',5.4,.3,0,far),
       ('30 cm to the right','F1-A02',5.4,-.3,0,far),
       ('turned +10 deg','F1-A02',5.4,0,10,far),
       ('turned -10 deg','F1-A02',5.4,0,-10,far),
       ('30 cm left and -10 deg','F1-A02',5.0,.3,-10,far),
       ('just before entry','F1-A02',3.6,0,0,near),
       ('just before entry, 5 cm, 1 deg','F1-A02',3.6,.05,1,near),
       ('another car, F1-A03','F1-A03',3.6,.05,0,near),
       ('under the car centre','F1-A02',0,0,0,near),
       ('under the car, 2 cm, 0.5 deg','F1-A02',.03,.02,.5,near),
       ('halfway in, two tires visible','F1-A02',1.4,0,0,None),
       ('empty bay '+empty,empty,5.4,0,0,None)]
CASES=CASES[part::2] if part is not None else [c for c in CASES if sys.argv[1] in c[0]]
logname=f'tire_detector_{part or 0}'

truth=[None];sim=[0.];poses=[];status=['']
def on_pose(m):
    for p in m.pose:
        if p.name=='low_amr':truth[0]=(p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
def on_clock(m):sim[0]=m.clock.sec+1e-9*m.clock.nanosec
def spin(wall,until):
    end=time.monotonic()+wall
    while time.monotonic()<end and not until():rclpy.spin_once(node,timeout_sec=.05)
    return until()
def place(x,y,yaw):
    req=Pose();req.name='low_amr';req.position.x=x;req.position.y=y;req.position.z=.002
    req.orientation.z=math.sin(yaw/2);req.orientation.w=math.cos(yaw/2)
    for _ in range(5):                       # the service may answer late while the world is loading
        ok,rep=gz.request('/world/parking/set_pose',req,Pose,Boolean,3000)
        if ok and rep.data:return
    raise RuntimeError('set_pose failed')
procs=[]
signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))
def run(args,log):procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
failed=[];records=[]
with tempfile.TemporaryDirectory() as tmp,open(root/f'results/{logname}.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        run(['gz','sim','-r','-s',tmp+'/drive.sdf'],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false'],log)
        rclpy.init();node=rclpy.create_node('tire_check')
        node.create_subscription(Clock,'/clock',on_clock,rclpy.qos.qos_profile_sensor_data)
        node.create_subscription(PoseStamped,'/target_car/pose',lambda m:poses.append(m),5)
        node.create_subscription(String,'/target_car/status',lambda m:status.__setitem__(0,m.data),5)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose)
        crashed=lambda:'Traceback' in (root/f'results/{logname}.log').read_text(errors='replace')
        spin(45,lambda:(status[0] and truth[0]) or crashed())
        assert status[0] and truth[0],f'no detector output, see results/{logname}.log'
        for name,bay,ahead,left,turn,limit in CASES:
            b=bays[bay];cx,cy=float(b['x_m']),float(b['y_m'])
            yaw=math.radians(float(b['yaw_deg']))+math.pi        # robot faces the front of the car
            c,s=math.cos(yaw),math.sin(yaw)
            place(cx-ahead*c-left*s,cy-ahead*s+left*c,yaw+math.radians(turn))
            t=sim[0];assert spin(20,lambda:sim[0]>t+2.4)         # the tracker gave up the old position
            poses.clear();t=sim[0];assert spin(20,lambda:sim[0]>t+.9)
            x,y,a=truth[0]
            if limit is None:
                ok=not poses and status[0].startswith('NOT FOUND')
                print(f"{'ok  ' if ok else 'FAIL'} {name:34} {status[0]}",flush=True)
            else:
                worst=[0,0,0]
                for m in poses:
                    p=m.pose;ang=2*math.atan2(p.orientation.z,p.orientation.w)
                    ex=x+p.position.x*math.cos(a)-p.position.y*math.sin(a)-cx
                    ey=y+p.position.x*math.sin(a)+p.position.y*math.cos(a)-cy
                    e=(abs(-ex*s+ey*c)*1000,abs(math.degrees(math.remainder(a+ang-yaw,math.pi))),abs(ex*c+ey*s)*1000)
                    signed=(ex*c+ey*s)*1000
                    worst=[max(v,n) for v,n in zip(worst,e)]
                ok=len(poses)>=3 and all(v<=n for v,n in zip(worst,limit))
                print(f"{'ok  ' if ok else 'FAIL'} {name:34} side {worst[0]:4.1f} mm  angle {worst[1]:4.2f} deg  along {worst[2]:5.1f} mm  ({len(poses)} results, last along {signed:+.0f})  {status[0][status[0].find('track'):]}"+('' if poses else '  '+status[0]),flush=True)
                records.append((name,*worst,len(poses)))
            if not ok:failed.append(name)
        with (root/f'results/{logname}.csv').open('w',newline='') as f:
            csv.writer(f).writerows([('case','side_mm','angle_deg','along_mm','results'),*records])
        print('PASS' if not failed else 'FAILED: '+', '.join(failed))
    finally:
        for p in reversed(procs):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for p in procs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
sys.exit(bool(failed))
