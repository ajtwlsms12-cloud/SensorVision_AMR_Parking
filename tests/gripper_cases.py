"""Check folding geometry, valid strokes, and release interlocks without Gazebo."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
from math import pi

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'scripts'))
from gripper import GROUPS, Grip, install, targets

robot = ET.parse(root/'models/low_amr/model.sdf').find('model')
install(robot)
assert not any('pad_' in c.get('name') for c in robot.iter('collision'))
assert len(robot.findall(".//collision[@name='tread0_collision']")) == 8
assert len(robot.findall("joint[@type='revolute']")) == 18
for size in ([1.56, 2.45, .37, .20, 0, 0], [1.65, 2.82, .407, .22, 0, 0],
             [1.7, 3.18, .48, .25, 0, 0]):
    path = targets(size)
    assert path[1][:2] == path[2][:2] and path[2][2] == pi/2
    assert path[3][0] > path[2][0] and path[3][1] < path[2][1]
    assert all(0 <= v <= 1.25 for row in path for v in row[:2])
    device = Grip()
    def feedback(i):
        device.feedback = {k: [v]*n for k,v,n in zip(GROUPS,path[i],(2,2,8))}
    for i in range(3):
        feedback(i)
        assert device.update(True, True, size, True) == path[i+1]
    feedback(3)
    device.feedback['reach'][3] = 0
    device.update(True, True, size, True)
    assert not device.locked
    feedback(3)
    device.update(True, True, size, False)
    assert not device.locked
    device.update(True, True, size, True)
    assert device.locked
    assert device.update(False, False, None, True) == path[3]
    for i in (3, 2, 1, 0):
        feedback(i)
        assert device.update(False, True, None, True) == path[max(0, i-1)]
    assert device.path is None
for invalid in (None, [1.65, 3.5, .40, .22, 0, 0], [1.65, 2.82, .40, .22, .5, 0]):
    assert targets(invalid) is None
print('PASS: eight arms, three layouts, incomplete deployment, release and rejection')
