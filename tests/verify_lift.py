"""Isolated test of exactly the driver used by the Ubuntu controller."""
from pathlib import Path
import os,time,sys,subprocess,signal,math,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent
root=D.parent
os.chdir(root/'results')
os.environ['AMR_LOCK']='/tmp/low-amr-verify.lock'
os.environ["GZ_PARTITION"]="lift_test_"+str(os.getpid())
os.environ["GZ_SIM_RESOURCE_PATH"]=str(root/'models/low_amr')+':'+str(root/'worlds')
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
node=Node();t=0;pos={}
def receive(m):
    global t,pos
    pos={a.name:a for a in m.pose}
    t=m.header.stamp.sec+1e-9*m.header.stamp.nsec
node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',receive)
def data():
    p=pos;r=p['low_amr'];c=p['car_F1-A02'];q=c.orientation
    gaps=[]
    for n in ('FL','FR','RL','RR'):
        u=p['wheel_'+n].position
        gaps.append(c.position.z+2*(q.x*q.z-q.y*q.w)*u.x+2*(q.y*q.z+q.x*q.w)*u.y+(1-2*(q.x*q.x+q.y*q.y))*u.z-.313)
    return [t,p['lift'].position.z,r.position.x,r.position.y,2*math.atan2(r.orientation.z,r.orientation.w),c.position.x,c.position.y,c.position.z,2*math.atan2(q.z,q.w),*gaps]
def log(name):
    v=data();print(name,*(round(a,5) for a in v),flush=True);return v
def send(k,seconds):
    stop=t+seconds;limit=time.monotonic()+120
    while t<stop:
        assert time.monotonic()<limit
        print(k,file=ctrl.stdin,flush=True);time.sleep(.045)
def spawn():
    req='sdf_filename:"'+str(root/'models/low_amr/model.sdf')+'",pose:{position:{x:-29.7,y:-36.65,z:.002},orientation:{z:-0.70710678118,w:0.70710678118}}'
    subprocess.run(['gz','service','-s','/world/parking/create','--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean','--timeout','5000','--req',req],check=True)
server=subprocess.Popen(['gz','sim','-r','-s',str(root/'worlds/parking-drive.sdf')],stdout=open('server.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
ctrl=None
try:
    for _ in range(400):
        if t>.4:break
        time.sleep(.1)
    spawn()
    ctrl=subprocess.Popen(['python3','-u',str(root/'scripts/drive.py')],stdin=subprocess.PIPE,text=True,stdout=open('driver.log','w'))
    for _ in range(160):
        if 'lift' in pos:break
        time.sleep(.1)
    print('phase time lift amr_x amr_y yaw car_x car_y car_z yaw FL FR RL RR')
    send('',.5);log('start')
    send('I',.15);send('',.25);assert data()[1]<.002
    send('A',11);send('',.7);v=log('aligned')
    send('I',.14);send('',3.8);v=log('lifted');assert min(v[9:])>.03
    send('D',2.8);send('',1.2);u=log('transport')
    assert u[6]-v[6]>1 and min(u[9:])>.03
    send('L',.65);send('',.7);z=log('turn')
    assert abs(math.remainder(z[8]-v[8],2*math.pi))>.06
    send('K',.15);send('',4.6);b=log('released')
    assert b[1]<.002 and max(abs(g) for g in b[9:])<.002
    send('D',.6);send('',1.3);a=log('exit')
    assert abs(a[6]-b[6])<.01 and abs(a[3]-b[3])>.3
    print('PASS')
finally:
    if ctrl:ctrl.stdin.close();ctrl.wait(timeout=6)
    os.killpg(server.pid,signal.SIGINT);server.wait(timeout=12)
