"""Run physical axle pickup, drive, release and withdrawal in an isolated Gazebo world."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
os.environ['GZ_PARTITION']='twin_test_'+str(os.getpid())
os.environ['AMR_PICKUP']='twin'
from twin_drive import Pair
from twin import CARS,selected_car
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from functools import partial


def run(name):
    os.environ['AMR_CAR']=name
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp],check=True)
        # Omit unrelated fixed cars in this straight-line physics test.
        path=tmp+'/drive.sdf'
        tree=ET.parse(path)
        world=tree.find('world')
        for m in world.findall('model'):
            if m.get('name').startswith('car_') and m.findtext('static')=='true':
                world.remove(m)
        tree.write(path)
        proc=subprocess.Popen(['gz','sim','-r','-s',tmp+'/drive.sdf'],start_new_session=True)
        try:
            pair=Pair(selected_car())
            readings={}
            callbacks=[]
            def sensor(topic,msg):
                readings[topic]=len(msg.ranges) if isinstance(msg,LaserScan) else len(msg.data)
            for axle in ('front','rear'):
                for kind,suffix in ((LaserScan,'scan'),(Image,'camera/image')):
                    topic=f'/twin/{axle}/{suffix}'
                    callbacks.append(partial(sensor,topic))
                    pair.node.subscribe(kind,topic,callbacks[-1])
            deadline=time.monotonic()+240
            previous=None
            def drive(keys,seconds,goal=None):
                nonlocal previous
                start=None
                while time.monotonic()<deadline:
                    time.sleep(.02)
                    state=pair.step(keys)
                    if state=='WAIT':
                        continue
                    if start is None:start=pair.t
                    if state!=previous:
                        print(name,round(pair.t,2),state,
                              'error mm',[[round(v*1000) for v in e] for e in pair.errors],
                              'clearance mm',[round(v*1000) for v in pair.clearance],flush=True)
                        previous=state
                    if state==goal:return
                    if pair.t-start>seconds:
                        assert not goal,(goal,state,pair.errors,pair.clearance,pair.joints)
                        return
                raise TimeoutError((pair.pose,pair.joints))
            drive('',.6)
            drive('I',.3)
            assert pair.state=='IDLE'
            drive('A',22,'READY')
            assert sorted(readings.values())==[361,361,172800,172800],readings
            print('Twin sensor streams verified',flush=True)
            drive('I',9,'CARRY')
            start=pair.car
            drive('D',4.2)
            drive('',1.5)
            moved=math.dist(start[:2],pair.car[:2])
            print(name,'travel',round(moved,3),'height',round(pair.car[2],3),flush=True)
            assert pair.state=='CARRY' and moved>1.45 and min(pair.clearance)>.023
            if os.getenv('SIDE_TEST'):
                drive('D',9.)
                drive('',1.5)
                x,y,_=pair.car
                drive('R',6.)
                drive('',4.)
                print(name,'side travel',round(x-pair.car[0],3),'drift',round(y-pair.car[1],3),flush=True)
                assert pair.state=='CARRY' and x-pair.car[0]>.65 and abs(y-pair.car[1])<.10
            drive('K',10,'IDLE')
            drive('',.6)
            released=pair.car
            before=pair.centres
            drive('D',2.)
            drive('',1.)
            assert max(pair.clearance)<.012 and pair.at(0,0)
            assert min(math.dist(a,b) for a,b in zip(before,pair.centres))>.65
            drift=math.dist(released[:2],pair.car[:2])
            print(name,'released, drift',round(drift,4),flush=True)
            assert drift<.035
            print('PASS',name,flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()


for profile in sys.argv[1:] or CARS:
    run(profile)
