"""Two independent axle carriers and a parametric F1-A02 test car (SI units)."""
from copy import deepcopy
from math import pi, sqrt
import os
from typing import NamedTuple

from gripper import add, mount_rollers, part, slide, STEEL, AMBER

class Car(NamedTuple):
    base: float
    track: float
    radius: float
    width: float
    mass: float

# Car(a,b,c,d,e) where a=wheelbase, b=track, c=wheel radius, d=wheel width, e=mass
CARS = {
    'compact': Car(2.45, 1.48, .278, .185, 1150),
    'sedan': Car(2.82, 1.65, .313, .220, 1550),
    'suv': Car(3.10, 1.72, .364, .255, 2150),
}
AXLES = ('front', 'rear')
OPEN = .35
HEIGHT = .040
PIVOT = .48
TARGET = 'car_F1-A02'


def selected_car():
    name=os.getenv('AMR_CAR','sedan')
    if name in CARS:
        return CARS[name]
    values=name.split(',')
    if len(values)!=5:
        raise ValueError('Select compact, sedan, suv, or wheelbase,track,radius,width,mass (m,kg)')
    spec=Car(*map(float,values))
    stroke(spec)
    return spec


def stroke(car):
    # Tangency of tire and roller circles at a nominal 48 mm tire clearance.
    if not (2.35 <= car.base <= 3.25 and .26 <= car.radius <= .39
            and .16 <= car.width <= .28 and 950 <= car.mass <= 2400
            and (car.track-car.width)/2 > .60 and (car.track+car.width)/2 < 1.01
            and .70 <= car.track/2 <= .89):
        raise ValueError('Unsupported vehicle dimensions or mass')
    return OPEN - sqrt((car.radius+.031)**2 - (car.radius+.048-HEIGHT)**2)


def numbers(values):
    return ' '.join(str(v) for v in values)


def resize(car, spec):
    """Scale mesh, collision boxes, suspension preload and tire geometry together."""
    stroke(spec)
    sx, sy, sz = spec.base/2.82, spec.track/1.65, spec.radius/.313
    scale = (sx, sy, sz)
    body = car.find("link[@name='base']")
    add(body.find('visual/geometry/mesh'), 'scale', numbers(scale))
    for path in ('visual/pose', 'collision/pose', 'inertial/pose',
                 'visual/geometry/box/size', 'collision/geometry/box/size'):
        for e in body.findall(path):
            e.text = numbers(float(v)*scale[i] if i<3 else v for i,v in enumerate(e.text.split()))
    sprung = spec.mass - 176
    body.find('inertial/mass').text = str(sprung)
    for i, axis in enumerate(('ixx','iyy','izz')):
        moment = body.find('inertial/inertia/'+axis)
        moment.text = str(float(moment.text)*sprung/1374*sum(v*v for j,v in enumerate(scale) if j!=i)/2)
    for axle in ('F','R'):
        force = sprung*9.80665*(1+(1 if axle=='F' else -1)*.17/1.41)/4
        for side in ('L','R'):
            key = axle+side
            if axle=='R':
                # The parked vehicle keeps its rear parking brake applied.
                axis=car.find(f"joint[@name='spin_{key}']/axis")
                limit=add(axis,'limit')
                add(limit,'lower',0)
                add(limit,'upper',0)
            for prefix in ('contact_', 'hub_', 'wheel_'):
                link = car.find(f"link[@name='{prefix}{key}']")
                pos = link.find('pose')
                pos.text = numbers(float(v)*scale[i] if i<3 else v for i,v in enumerate(pos.text.split()))
                if prefix=='wheel_':
                    for cyl in link.iter('cylinder'):
                        cyl.find('radius').text = str(spec.radius)
                        cyl.find('length').text = str(spec.width)
            for prefix, load in [('susp_',force), ('tire_',force+22*9.80665)]:
                axis = car.find(f"joint[@name='{prefix}{key}']/axis")
                ref = -load/float(axis.findtext('dynamics/spring_stiffness'))
                axis.find('dynamics/spring_reference').text = str(ref)
                if prefix=='tire_':
                    axis.find('limit/lower').text = str(ref)


def carrier(template, name, y):
    robot = deepcopy(template)
    robot.set('name', 'amr_'+name)
    for item in list(robot):
        if item.tag=='plugin' and item.get('name').endswith('DiffDrive'):
            for field, value in dict(wheel_separation=.62, max_linear_acceleration=.65,
                                     min_linear_acceleration=-.65).items():
                item.find(field).text=str(value)
        elif item.get('name') not in ('chassis','left','right','left_joint','right_joint'):
            robot.remove(item)
    add(robot, 'pose', f'-29.7 {y} .001 0 0 {-pi/2}')
    chassis = robot.find("link[@name='chassis']")
    for item in list(chassis):
        if item.tag!='inertial':
            chassis.remove(item)
    for k, value in zip(('ixx','iyy','izz'), (5,9,13)):
        chassis.find('inertial/inertia/'+k).text = str(value)
    paint = '.03 .65 .75' if name=='front' else '.97 .38 .04'
    part(chassis, 'deck', (0,0,.098), (.96,.50,.062), STEEL, True)
    part(chassis, 'panel', (0,0,.131), (.86,.47,.008), '.07 .105 .14')
    for side, sign in [('left',1), ('right',-1)]:
        robot.find(f"link[@name='{side}']/pose").text = f'0 {.31*sign} .06 0 0 0'
        # Crown contact at the steering axis avoids scrubbing the entire
        # cylinder edge on the ground when the loaded wheel swivels.
        geo=robot.find(f"link[@name='{side}']/collision/geometry")
        geo.clear()
        add(add(geo,'sphere'),'radius',.06)
        # Equal and opposite front/rear steering keeps the net reaction small.
        turn=1 if name=='front' else -1
        steer=slide(robot,'chassis','steer_'+side,f'0 0 {turn}',pi/2,'steer',
                    (0,.31*sign,.06),2,turn)
        steer.find('pose').text=f'0 {.31*sign} .06 0 0 0'
        robot.find(f"joint[@name='{side}_joint']/parent").text='steer_'+side
        part(steer,'fork',(0,0,.069),(.14,.117,.015),STEEL)
        part(chassis, side+'_rail', (0,.37*sign,.116), (.95,.047,.036), paint)
        part(chassis, side+'_bumper', (.468*sign,0,.083), (.043,.54,.086), paint)
        part(chassis, side+'_light', (.493*sign,0,.10), (.008,.30,.017), '.81 .96 1')
        for j in range(3):
            part(chassis, side+str(j), (sign*(.28+j*.045),0,.137), (.018,.32,.004), paint)
        for x in (-.41, .41):
            foot=add(chassis,'collision',name=side+str(x))
            add(foot,'pose',f'{x} {sign*.21} .026 0 0 0')
            add(add(add(foot,'geometry'),'sphere'),'radius',.0255)
            ode=add(add(add(foot,'surface'),'friction'),'ode')
            for k in ('mu','mu2'):
                add(ode,k,.001)
    monitor=add(robot,'plugin',filename='gz-sim-joint-state-publisher-system',
                name='gz::sim::systems::JointStatePublisher')
    add(monitor,'topic','/amr/state')
    for side in ('left','right'):
        add(monitor,'joint_name','steer_'+side+'_axis')
    for x,label in ((1,'nose'),(-1,'tail')):
        bar=slide(robot,'chassis',label,f'{-x} 0 0',.265,'close',(x*OPEN,0,HEIGHT),4)
        add(monitor,'joint_name',label+'_axis')
        part(bar,'crossbar',(0,0,0),(.052,2*PIVOT,.046),AMBER,True)
        mount_rollers(robot,monitor,label,x*OPEN,1,PIVOT,HEIGHT)
    for tag in ('topic','odom_topic'):
        for t in robot.iter(tag):
            t.text=t.text.replace('/amr/',f'/twin/{name}/')
    for p in robot.findall('plugin'):
        if p.find('cmd_max') is None:
            continue
        if p.findtext('joint_name','').startswith('steer_'):
            p.find('cmd_max').text='.75'
            p.find('cmd_min').text='-.75'
        if p.findtext('joint_name') in ('nose_axis','tail_axis'):
            p.find('cmd_max').text='.09'
            p.find('cmd_min').text='-.09'
    for joint in robot.findall('joint'):
        if joint.get('name').endswith('_bearing'):
            joint.find('axis/dynamics/damping').text='.18'
    return robot


def install(world, template, spec):
    resize(world.find(f"model[@name='{TARGET}']"),spec)
    # The rear axle is farther into A02. Its carrier goes in first.
    world.append(carrier(template,'rear',-38.4))
    world.append(carrier(template,'front',-36.35))
