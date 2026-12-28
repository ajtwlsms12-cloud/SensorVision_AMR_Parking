"""Optional tire pickup for the Gazebo car. Distances are in metres."""
import xml.etree.ElementTree as ET
from math import pi


def add(parent, tag, value=None, **attrs):
    e = ET.SubElement(parent, tag, attrs)
    if value is not None:
        e.text = str(value)
    return e


def part(link, name, xyz, shape, color, contact=False):
    for kind in ('visual', 'collision') if contact else ('visual',):
        obj = add(link, kind, name=name + '_' + kind)
        cylinder = len(shape) == 2
        add(obj, 'pose', ' '.join(map(str, (*xyz, pi/2 if cylinder else 0, 0, 0))))
        geo = add(obj, 'geometry')
        if len(shape) == 1:
            add(add(geo, 'sphere'), 'radius', shape[0])
        elif cylinder:
            c = add(geo, 'cylinder')
            add(c, 'radius', shape[0])
            add(c, 'length', shape[1])
        else:
            add(add(geo, 'box'), 'size', ' '.join(map(str, shape)))
        if kind == 'visual':
            mat = add(obj, 'material')
            for k in ('ambient', 'diffuse'):
                add(mat, k, color + ' 1')
        else:
            ode = add(add(add(obj, 'surface'), 'friction'), 'ode')
            for k in ('mu', 'mu2'):
                add(ode, k, 1.05)


def slide(robot, parent, label, axis, stroke, topic, xyz, mass, turn=0):
    link = add(robot, 'link', name=label)
    add(link, 'pose', ' '.join(map(str, xyz)) + f' 0 0 {-turn*pi/2}')
    inert = add(link, 'inertial')
    add(inert, 'mass', mass)
    tensor = add(inert, 'inertia')
    for k, v in zip(('ixx', 'iyy', 'izz'), (.30, .01, .30) if mass == 4 else (.025, .003, .025)):
        add(tensor, k, v)
    j = add(robot, 'joint', name=label+'_axis', type='revolute' if turn else 'prismatic')
    add(j, 'parent', parent)
    add(j, 'child', label)
    a = add(j, 'axis')
    add(a, 'xyz', axis)
    lim = add(a, 'limit')
    for k, v in dict(lower=0, upper=stroke, effort=22000).items():
        add(lim, k, v)
    ctrl = add(robot, 'plugin', filename='gz-sim-joint-position-controller-system',
               name='gz::sim::systems::JointPositionController')
    speed = 1.25 if turn else .22
    for k, v in dict(joint_name=label+'_axis', use_velocity_commands='true',
                     cmd_min=-speed, cmd_max=speed, topic='/amr/grip/'+topic, initial_position=0).items():
        add(ctrl, k, v)
    return link


HOME = (.62, .72)
TOP = .115
STEEL, AMBER, RUBBER = '.18 .24 .30', '1 .48 .035', '.055 .065 .08'
GROUPS = ('inner', 'outer', 'reach')


def install(robot):
    lift = robot.find("link[@name='lift']")
    for item in list(lift):
        if item.tag in ('visual', 'collision') and not item.get('name').startswith('ram_'):
            lift.remove(item)
    monitor = add(robot, 'plugin', filename='gz-sim-joint-state-publisher-system',
                  name='gz::sim::systems::JointStatePublisher')
    add(monitor, 'topic', '/amr/grip/state')
    for x, end in ((1, 'front'), (-1, 'rear')):
        part(lift, end, (.53*x, 0, .042), (1.03, .15, .044), STEEL)
        for index, group in enumerate(GROUPS[:2]):
            label = group+'_'+end
            origin = x*HOME[index]
            beam = slide(robot, 'lift', label, f'{x} 0 0', 1.25, group, (origin, 0, .038), 4)
            add(monitor, 'joint_name', label+'_axis')
            part(beam, 'crossbar', (0, 0, 0), (.065, 1.04, .05), AMBER, True)
            part(beam, 'guide', (-x*.37, (index-.5)*.18, 0), (.78, .065, .045), STEEL)
            mount_rollers(robot, monitor, label, origin, 2*index-1)


def mount_rollers(robot, monitor, label, origin, direction, pivot=.52, height=.038):
    for y, side in ((1, 'left'), (-1, 'right')):
        name = 'reach_'+label+'_'+side
        turn = (1 if origin>0 else -1)*y*direction
        arm = slide(robot, label, name, f'0 0 {turn}', pi/2, 'reach', (origin, y*pivot, height), 2, turn)
        add(monitor, 'joint_name', name+'_axis')
        part(arm, 'shaft', (0, y*.06, 0), (.048, .135, .046), AMBER, True)
        roller = add(robot, 'link', name=name+'_drum')
        add(roller, 'pose', f'0 {y*.26} 0 0 0 0', relative_to=name)
        inert = add(roller, 'inertial')
        add(inert, 'mass', 2)
        tensor = add(inert, 'inertia')
        for k, v in zip(('ixx','iyy','izz'), (.025,.001,.025)):
            add(tensor, k, v)
        bearing = add(robot, 'joint', name=name+'_bearing', type='revolute')
        add(bearing, 'parent', name)
        add(bearing, 'child', name+'_drum')
        axis = add(bearing, 'axis')
        add(axis, 'xyz', '0 1 0')
        add(add(axis, 'dynamics'), 'damping', .015)
        part(roller, 'roller', (0, 0, 0), (.031, .38), RUBBER)
        # Rounded contact samples avoid unstable parallel cylinder contacts.
        for n in (-1, 0, 1):
            part(roller, 'tread'+str(n), (0, y*.025+n*.093, 0), (.031,), RUBBER, True)
        for s in (-1, 1):
            part(roller, 'cap'+str(s), (0, .18*s, 0), (.032, .012), AMBER)


def targets(dimensions):
    if not dimensions:
        return None
    track, base, length, width, front, rear = dimensions
    if not (2.40 <= base <= 3.18 and .62 <= (track-width)/2 and (track+width)/2 <= .99
            and .34 <= length <= .49 and max(abs(front), abs(rear)) <= .20):
        return None
    # Tire chord measured at the 75 mm LiDAR plane. Leave room to swing clear.
    gap = length/2 + .113
    pinch = length*.38
    def setpoint(d, angle):
        return (base/2-d-HOME[0], base/2+d-HOME[1], angle)
    return [(0., 0., 0.), setpoint(gap, 0.), setpoint(gap, pi/2), setpoint(pinch, pi/2)]


class Grip:
    names = ('STOW', 'EXTEND', 'UNFOLD', 'GRIP')

    def __init__(self):
        self.path = None
        self.index = 0
        self.locked = False
        self.feedback = {}

    def update(self, want, down, dimensions, fresh):
        if not self.path and want and down and fresh:
            self.path = targets(dimensions)
        if not self.path:
            return (0., 0., 0.)
        dest = self.path[self.index]
        reached = fresh and all(len(self.feedback.get(k, ())) == n and
            all(abs(v-d) < tol for v in self.feedback[k])
            for k, n, d, tol in zip(GROUPS, (2, 2, 8), dest, (.003, .003, .008)))
        if not want and down:
            self.locked = False
            if reached and self.index == 0:
                self.path = None
                return dest
            if reached or self.index == 3:
                self.index = max(0, self.index-1)
        elif want and reached:
            if self.index == 3:
                self.locked = True
            else:
                self.index += 1
        return self.path[self.index]
