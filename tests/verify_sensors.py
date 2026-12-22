"""Isolated check of the AMR sensors through ROS 2. Needs: source /opt/ros/jazzy/setup.bash

Compares what the sensors report with positions known from the generated parking lot.
"""
import math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
root=Path(__file__).resolve().parent.parent
os.environ['GZ_PARTITION']='sensor_test_'+str(os.getpid())
os.environ['ROS_DOMAIN_ID']='83'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo,Image,LaserScan
from tf2_ros import Buffer,TransformListener
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

START=(-29.7,-36.65,-math.pi/2)
msgs={};count={};truth=[None]
def store(name):
    def callback(m):msgs[name]=m;count[name]=count.get(name,0)+1
    return callback
def yaw_of(q):return 2*math.atan2(q.z,q.w)
def on_pose(m):
    for p in m.pose:
        if p.name=='low_amr':truth[0]=(p.position.x,p.position.y,yaw_of(p.orientation))
def spin(seconds,until=lambda:False):
    end=time.monotonic()+seconds
    while time.monotonic()<end and not until():rclpy.spin_once(node,timeout_sec=.05)
    return until()
def points(name):
    """Scan points in base_link, using the published TF."""
    s=msgs[name]
    r=np.array(s.ranges);a=s.angle_min+np.arange(len(r))*s.angle_increment
    ok=np.isfinite(r)
    t=tf.lookup_transform('base_link',s.header.frame_id,Time()).transform
    yaw=yaw_of(t.rotation);x,y=r[ok]*np.cos(a[ok]),r[ok]*np.sin(a[ok])
    return np.stack([t.translation.x+x*math.cos(yaw)-y*math.sin(yaw),t.translation.y+x*math.sin(yaw)+y*math.cos(yaw)],1)
def tire(name,car_x,car_y,facing,side,label):
    """Nearest scan distance to a front tire against the generated geometry."""
    lidar=1.08 if name=='front' else -1.08
    cx=car_x+side*.825;axle=car_y+facing*1.41
    chord=math.sqrt(.313**2-(.313-.075)**2)            # tire half length at scan height
    wy=axle+(chord if START[1]>axle else -chord)       # face turned to the robot
    bx,by=START[1]-wy,cx-START[0]                      # world -> base_link at yaw -90 deg
    p=points(name);near=p[(abs(p[:,1]-by)<.09)&(abs(p[:,0]-bx)<.3)]
    assert len(near)>=3,(label,'not seen',len(near))
    seen=near[:,0].min() if bx>0 else near[:,0].max()
    print(f'{label}: expected {bx:.3f} m, seen {seen:.3f} m ({len(near)} points)')
    assert abs(seen-bx)<.03,label

procs=[]
signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))   # still stop the children
def run(args,log):
    procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory() as tmp,open(root/'results/sensors.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        run(['gz','sim','-r','-s',tmp+'/drive.sdf'],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false'],log)
        rclpy.init();node=rclpy.create_node('sensor_check')
        tf=Buffer();TransformListener(tf,node)
        for name,typ,topic in [('front',LaserScan,'/front_lidar/scan'),('rear',LaserScan,'/rear_lidar/scan'),
                               ('rgb',Image,'/camera/image'),('depth',Image,'/camera/depth_image'),
                               ('info',CameraInfo,'/camera/camera_info'),('odom',Odometry,'/odom')]:
            # Best effort drops whole images when one fragment is lost, so images use reliable (depth 5)
            node.create_subscription(typ,topic,store(name),5 if typ is Image else qos_profile_sensor_data)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose)
        pub=gz.advertise('/amr/cmd_vel',Twist)
        ready=lambda:len(msgs)==6 and truth[0] and all(tf.can_transform('odom',f,Time()) for f in ('front_lidar_link','rear_lidar_link','camera_optical_frame'))
        assert spin(45,ready),('missing data, see results/sensors.log',sorted(msgs))

        # Rates in simulated time
        count.clear();stamp=lambda:msgs['odom'].header.stamp.sec+1e-9*msgs['odom'].header.stamp.nanosec
        t0,w0=stamp(),time.monotonic();spin(5);dt=stamp()-t0
        print('rates per simulated second:',{k:round(v/dt,1) for k,v in count.items()},'real time factor',round(dt/(time.monotonic()-w0),2))
        assert all(count.get(k,0)/dt>7 for k in ('front','rear','rgb','depth'))

        for side in (-1,1):
            tire('front',-29.7,-42.05,1,side,f'front LiDAR, F1-A02 tire {side:+d}')
            tire('rear',-27.0,-29.95,-1,side,f'rear LiDAR, F1-B03 tire {side:+d}')

        # Optical axis hits the front grille of F1-A02 (2.313 m ahead of the car centre)
        m=msgs['depth'];assert m.encoding=='32FC1' and m.header.frame_id=='camera_optical_frame'
        d=np.frombuffer(bytes(m.data),np.float32).reshape(m.height,m.width)
        seen=float(np.median(d[m.height//2-3:m.height//2+4,m.width//2-3:m.width//2+4]))
        expected=(START[1]-1.075-(-42.05+2.313))/math.cos(.15)
        print(f'camera depth to grille: expected {expected:.3f} m, seen {seen:.3f} m')
        assert abs(seen-expected)<.05
        rgb=msgs['rgb'];img=np.frombuffer(bytes(rgb.data),np.uint8)
        assert (rgb.width,rgb.height)==(m.width,m.height)==(640,360) and img.std()>10
        k=msgs['info'].k;assert abs(k[0]-320/math.tan(.75))<1 and abs(k[2]-320)<1.5
        q=tf.lookup_transform('base_link','camera_optical_frame',Time()).transform.rotation
        axis=2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x**2+q.y**2)
        assert np.allclose(axis,(math.cos(.15),0,math.sin(.15)),atol=1e-3),axis
        if len(sys.argv)>1:np.savez(sys.argv[1],rgb=img.reshape(360,640,3),depth=d,front=points('front'),rear=points('rear'))

        # Wheel odometry against the true pose for a short curve
        cmd=Twist();cmd.linear.x=.3;cmd.angular.z=.2;end=stamp()+3
        while stamp()<end:pub.publish(cmd);spin(.05)
        for _ in range(8):pub.publish(Twist());spin(.05)
        spin(1.)
        o=msgs['odom'];assert (o.header.frame_id,o.child_frame_id)==('odom','base_link')
        ox,oy,oa=o.pose.pose.position.x,o.pose.pose.position.y,yaw_of(o.pose.pose.orientation)
        gx,gy=truth[0][0]-START[0],truth[0][1]-START[1]
        tx,ty,ta=-gy,gx,math.remainder(truth[0][2]-START[2],2*math.pi)
        print(f'odometry: true ({tx:.3f}, {ty:.3f}, {ta:.3f}), wheels ({ox:.3f}, {oy:.3f}, {oa:.3f})')
        assert math.hypot(tx,ty)>.5 and math.hypot(ox-tx,oy-ty)<.08 and abs(oa-ta)<.08
        print('PASS')
    finally:
        for p in reversed(procs):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for p in procs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
