import math,subprocess,sys,time,os
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
D=Path(__file__).resolve().parent.parent/'models'/'low_amr'
cmd=sys.argv[1]
def service(name,typ,req):
    r=subprocess.check_output(['gz','service','-s',name,'--reqtype','gz.msgs.'+typ,'--reptype','gz.msgs.Boolean','--timeout','5000','--req',req],text=True)
    if 'true' not in r:raise RuntimeError(r)
def view(n):
    x,y,z,yaw,pitch={'wide':(-25.1,-34.1,5.4,-2.32,.70),'view':(-28.42,-34.36,1.21,-2.07,.42),'side':(-28.41,-39.18,.17,-2.0,.025),'front':(-29.7,-38.05,.117,-math.pi/2,0),'under':(-29.7,-39.98,.093,-math.pi/2,0)}[n if n!='focus' else 'view']
    if n=='focus':
        rx,ry,rz,q,w=poses['low_amr']
        yaw=2*math.atan2(q,w)
        x,y,z,pitch=rx-2.9*math.cos(yaw),ry-2.9*math.sin(yaw),rz+3.1,.8
    a,b=math.cos(yaw/2),math.sin(yaw/2)
    c,d=math.cos(pitch/2),math.sin(pitch/2)
    service('/gui/move_to/pose','GUICamera',f'pose: {{position: {{x:{x},y:{y},z:{z}}},orientation: {{x:{-b*d},y:{a*d},z:{b*c},w:{a*c}}}}}')
if cmd in ('wide','view','front','side','under'):
    view(cmd);sys.exit()
node=Node()
poses={}
def update(msg):
    for p in msg.pose:
        if p.name=='amr_front':
            poses['low_amr']=(p.position.x,p.position.y,p.position.z,p.orientation.z,p.orientation.w)
        if p.name in ['low_amr','car_F1-A02','lift']:
            poses[p.name]=(p.position.x,p.position.y,p.position.z,p.orientation.z,p.orientation.w)
node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',update)
def wait(name,t=6):
    until=time.monotonic()+t
    while name not in poses and time.monotonic()<until:time.sleep(.04)
    return name in poses
if not wait('car_F1-A02'):sys.exit('Open the parking world and press Play.')
if cmd=='spawn':
    if not wait('low_amr',.3):
        service('/world/parking/create','EntityFactory',f'sdf_filename: "{D}/model.sdf",pose: {{position: {{x:-29.7,y:-36.65,z:.002}},orientation: {{z:-0.70710678118,w:0.70710678118}}}}')
        if not wait('low_amr'):sys.exit('Spawn failed')
    if not wait('lift',2):sys.exit('Old AMR detected. Close the parking simulation and run bash start.sh again.')
    try:
        view('focus')
    except (RuntimeError,subprocess.CalledProcessError) as exc:
        print('Camera was not ready. Press C in the controller.',exc)
elif cmd=='focus':
    if not wait('low_amr'):sys.exit('Spawn AMR first')
    view('focus')
elif cmd=='remove':
    service('/world/parking/remove','Entity','name:"low_amr", type:MODEL')
elif cmd in ('in','out','stop'):
    if not wait('low_amr'):sys.exit('Spawn AMR first')
    if cmd!='stop' and ('lift' not in poses or poses['lift'][2]>.002 or abs(poses['car_F1-A02'][0]+29.7)>.05 or abs(poses['car_F1-A02'][1]+42.05)>.05):
        sys.exit('Use manual mode after loading or relocating the car.')
    import fcntl
    lock=open(os.environ.get('AMR_LOCK','/tmp/low-amr-drive.lock'),'a')
    try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError: sys.exit('Close the active AMR controller first.')
    pub=node.advertise('/amr/cmd_vel',Twist)
    time.sleep(.6)
    target=-42.05 if cmd=='in' else -36.65
    start=time.monotonic()
    msg=Twist()
    try:
        while cmd!='stop':
            x,y,z,q,w=poses['low_amr']
            delta=y-target
            if abs(delta)<.012:break
            if time.monotonic()-start>300 or abs(x+29.7)>.09 or abs(2*math.atan2(q,w)+math.pi/2)>.055:
                raise RuntimeError(str(poses))
            msg.linear.x=math.copysign(min(.52,abs(delta)*2),delta)
            pub.publish(msg);time.sleep(.025)
    finally:
        msg.linear.x=0
        for i in range(12):pub.publish(msg);time.sleep(.05)
    time.sleep(.5)
print(poses)

