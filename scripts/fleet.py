"""One-way inspection loop for the 250-bay drive world, distances in metres."""
import math
import xml.etree.ElementTree as ET

from gripper import add, part, AMBER, RUBBER
from twin import carrier, OPEN, PIVOT, HEIGHT

NAMES = tuple(f'amr_{i:02}' for i in range(1,16))
# The return lane runs outside both western U-turns. Split the north
# aisle into two lanes so this loop never crosses itself.
PATH = ((-39.55,-36), (37.9,-36), (37.9,-18), (-36.25,-18),
        (-36.25,0), (37.9,0), (37.9,18), (-36.25,18),
        (-36.25,34.4), (37.9,34.4), (37.9,37.6), (-39.55,37.6))
LEGS = tuple(zip(PATH,PATH[1:]+PATH[:1]))
LENGTH = sum(math.dist(a,b) for a,b in LEGS)


def spawn(index):
    distance = (index*LENGTH/len(NAMES)+7) % LENGTH
    for i,(a,b) in enumerate(LEGS):
        length = math.dist(a,b)
        if distance < length:
            yaw = math.atan2(b[1]-a[1],b[0]-a[0])
            return i,a[0]+distance*math.cos(yaw),a[1]+distance*math.sin(yaw),yaw
        distance -= length


def sensor_systems(world):
    from sensors import WORLD_SYSTEMS
    for filename, name in WORLD_SYSTEMS:
        if name.endswith('ForceTorque'):
            continue
        p=add(world,'plugin',filename=filename,name=name)
        if name.endswith('Sensors'):
            add(p,'render_engine','ogre2')


def equip(robot, prefix, patrol):
    from sensors import LIDAR_SDF
    chassis=robot.find("link[@name='chassis']")
    frame=robot.get('name')
    scan=ET.fromstring(LIDAR_SDF.format(name='front_lidar',pose='.528 0 .098 0 0 0',
                                        frame=frame+'_lidar'))
    scan.find('topic').text=prefix+'/scan'
    scan.find('update_rate').text='3' if patrol else '8'
    scan.find('lidar/scan/horizontal/samples').text='121' if patrol else '361'
    chassis.append(scan)
    part(chassis,'laser',(.510,0,.098),(.034,.066,.034),'.04 .20 .30')
    part(chassis,'window',(.527,0,.098),(.001,.057,.015),'.04 .96 .92')
    part(chassis,'camera',(.505,.104,.112),(.026,.061,.043),'.06 .09 .11')
    part(chassis,'lens',(.519,.104,.112),(.004,.032,.027),'.17 .43 .78')
    camera=add(chassis,'sensor',name='camera',type='camera')
    add(camera,'pose','.524 .104 .112 0 -.16 0')
    add(camera,'topic',prefix+'/camera/image')
    add(camera,'gz_frame_id',frame+'_camera')
    add(camera,'always_on','true')
    add(camera,'update_rate',1 if patrol else 5)
    optics=add(camera,'camera')
    add(optics,'horizontal_fov',1.55)
    image=add(optics,'image')
    add(image,'width',160 if patrol else 320)
    add(image,'height',90 if patrol else 180)
    add(image,'format','R8G8B8')
    clip=add(optics,'clip')
    add(clip,'near',.035)
    add(clip,'far',32)


def patrol_model(template, index):
    # Lock unloaded carriers in the travelling configuration. Keep the two
    # physical drive wheels and remove idle arm motors from the solver.
    robot=carrier(template,'front',0)
    name=NAMES[index]
    robot.set('name',name)
    _,x,y,yaw=spawn(index)
    robot.find('pose').text=f'{x} {y} .001 0 0 {yaw}'
    for item in list(robot):
        if item.tag=='pose':
            continue
        if item.tag=='plugin' and item.get('name').endswith('DiffDrive'):
            item.find('topic').text=f'/fleet/{name}/cmd_vel'
            item.find('odom_topic').text=f'/fleet/{name}/odom'
            add(item,'tf_topic',f'/fleet/{name}/tf')
            continue
        if item.get('name') not in ('chassis','left','right','left_joint','right_joint'):
            robot.remove(item)
    chassis=robot.find("link[@name='chassis']")
    chassis.find('inertial/mass').text='150'
    for side in ('left','right'):
        robot.find(f"joint[@name='{side}_joint']/parent").text='chassis'
    for s in (-1,1):
        part(chassis,f'beam{s}',(s*OPEN,0,HEIGHT),(.052,2*PIVOT,.046),AMBER,True)
        for ysign in (-1,1):
            label=f'{s}_{ysign}'
            part(chassis,'hinge'+label,(s*.407,ysign*PIVOT,HEIGHT),(.14,.048,.046),AMBER,True)
            part(chassis,'roller'+label,(s*.61,ysign*PIVOT,HEIGHT),(.031,.38),RUBBER,True)
            for t in chassis.findall("./*[@name='roller"+label+"_visual']")+chassis.findall("./*[@name='roller"+label+"_collision']"):
                t.find('pose').text=f'{s*.61} {ysign*PIVOT} {HEIGHT} 0 {math.pi/2} 0'
    equip(robot,'/fleet/'+name,True)
    return robot


def install(world,template):
    sensor_systems(world)
    for i in range(len(NAMES)):
        world.append(patrol_model(template,i))
