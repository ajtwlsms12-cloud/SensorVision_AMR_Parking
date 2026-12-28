"""Run the real 250-bay world, with all cameras and lasers subscribed."""
import os,sys,math,signal,subprocess,tempfile,time
import xml.etree.ElementTree as ET
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
os.environ.update(AMR_PICKUP='fleet',GZ_PARTITION='fleet_check_'+str(os.getpid()))
from fleet_drive import Fleet,NAMES

with tempfile.TemporaryDirectory() as tmp:
    subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp],check=True)
    obstacle='--obstacle' in sys.argv
    if obstacle:
        tree=ET.parse(tmp+'/drive.sdf')
        world=tree.find('world')
        # First carrier starts at (-32.55,-36), facing east.
        world.append(ET.fromstring("""<model name="barrier"><static>true</static>
          <pose>-29.2 -36 .35 0 0 0</pose><link name="base">
          <visual name="v"><geometry><box><size>.4 1 .7</size></box></geometry></visual>
          <collision name="c"><geometry><box><size>.4 1 .7</size></box></geometry></collision>
          </link></model>"""))
        tree.write(tmp+'/drive.sdf')
    log=root/'results/fleet_test.log'
    log.parent.mkdir(exist_ok=True)
    with log.open('w') as out:
        proc=subprocess.Popen(['gz','sim','-s','-r',tmp+'/drive.sdf'],stdout=out,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            fleet=Fleet()
            start=time.monotonic()
            report=0
            origin=None
            legs=fleet.leg.copy()
            while time.monotonic()-start<240:
                if proc.poll() is not None:raise RuntimeError(log)
                fleet.step()
                time.sleep(.04)
                if not fleet.frame:continue
                _,t,pos=fleet.frame
                if origin is None:origin=pos
                moved=[math.dist(origin[k][:2],pos[k][:2]) for k in NAMES]
                if time.monotonic()>report:
                    print(round(t,2),'s',len(pos),'robots',len(fleet.scan),'scans',len(fleet.image),'images',
                          'min travel',round(min(moved),3),'m',set(fleet.status.values()),flush=True)
                    report=time.monotonic()+8
                if obstacle:
                    ok=(fleet.status[NAMES[0]]=='BLOCKED' and .2<moved[0]<2.25
                        and min(moved[1:])>3 and any(fleet.leg[n]!=legs[n] and fleet.status[n]=='DRIVE' for n in NAMES))
                else:
                    ok=min(moved)>1.5
                if ok and len(fleet.image)==len(fleet.scan)==15:
                    assert all(len(s[2].ranges)==121 for s in fleet.scan.values())
                    assert all((im.width,im.height)==(160,90) and max(im.data)>0 for im in fleet.image.values())
                    if '--display' in sys.argv:
                        import tkinter as tk
                        from fleet_view import Dashboard
                        window=tk.Tk()
                        window.withdraw()
                        view=Dashboard(window,fleet)
                        for n in NAMES:
                            view.select(n)
                            view.refresh()
                            window.update_idletasks()
                            assert view.photo.width()==320
                        view.toggle()
                        fleet.step()
                        assert set(fleet.status.values())=={'PAUSE'}
                        window.destroy()
                    print('PASS',flush=True)
                    break
            else:raise AssertionError((fleet.status,log))
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
