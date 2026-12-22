"""Keep following one car, also while the robot drives under it. Pure geometry, no ROS.

From about 2.5 m to 0.3 m before the car centre only the two far tires are visible. Two tires do
not tell where an unknown car is, but they do once its size is known. The size is therefore
measured while all four tires are visible and kept during the entry. The car position is stored
in the odom frame; every new scan corrects it, so wheel odometry only bridges between scans.

In front of the car nothing is taken from memory: the car is searched anew in every scan and only
compared with the known one. Otherwise a slip could make the tracker mix in a neighbour's tires.
"""
from math import cos, pi, remainder, sin

import numpy as np

from tire_fit import MAX_ANGLE, MAX_RMS, MAX_SIDE_OFFSET, find_car, fit, measure

FREEZE = 3.45                          # closer than this the measured size is kept and followed
SIZE_RANGE = 4.8                       # sizes measured further away are too rough to remember
KEEP = np.array([.004, .004, .004, .004, .02, .02])   # how much a remembered size may still move
HOLD = (.03, .03, .01)                 # how much the car may move from one scan to the next
MAX_JUMP = .10                         # a larger jump means another object was matched
MAX_TURN = .04
FORGET = 5.0                           # seconds without a sighting before the car is dropped
SWITCH = 1.0                           # after this long unseen, another car may take its place


def to_frame(pose, x, y, a):
    """Express (x, y, a), given in the frame of `pose`, in the parent frame."""
    c, s = cos(pose[2]), sin(pose[2])
    return pose[0] + x * c - y * s, pose[1] + x * s + y * c, remainder(pose[2] + a, 2 * pi)


def from_frame(pose, x, y, a):
    """Express parent frame (x, y, a) in the frame of `pose`."""
    c, s = cos(pose[2]), sin(pose[2])
    dx, dy = x - pose[0], y - pose[1]
    return dx * c + dy * s, -dx * s + dy * c, remainder(a - pose[2], 2 * pi)


class CarTracker:
    def __init__(self):
        self.target = 0                # changes whenever another car is picked
        self.reset()

    def reset(self):
        self.pose = None               # car centre in odom
        self.sizes = None
        self.samples = []              # sizes measured with four tires in view
        self.seen = None               # time of the last sighting

    def update(self, t, points, scans, robot):
        """points: merged scan in base_link, robot: its pose in odom. Returns (Car or None, reason)."""
        if self.pose is not None:
            car = self.follow(points, scans, robot)
            if car is not None:
                self.seen = t
                self.pose = to_frame(robot, car.x, car.y, car.angle)
                return car, 'tracking'
            unseen = t - self.seen
            if 0 <= unseen < SWITCH and self.ahead(robot):
                return None, 'car out of sight'
            car, reason = find_car(points, scans)
            if car is None and 0 <= unseen < FORGET and self.ahead(robot):
                return None, 'car out of sight'
            self.reset()
        else:
            car, reason = find_car(points, scans)
        if car is not None:
            self.target += 1
            self.seen, self.sizes = t, car.sizes
            self.pose = to_frame(robot, car.x, car.y, car.angle)
        return car, reason

    def ahead(self, robot):
        x, y, a = from_frame(robot, *self.pose)
        return x > -.8 and abs(a) < MAX_ANGLE and abs(-x * sin(a) + y * cos(a)) < MAX_SIDE_OFFSET

    def follow(self, points, scans, robot):
        if not self.ahead(robot):
            return None
        guess = np.array(from_frame(robot, *self.pose))
        if guess[0] > FREEZE:
            car, _ = find_car(points, scans)
            if car is None or np.hypot(car.x - guess[0], car.y - guess[1]) > MAX_JUMP or abs(car.angle - guess[2]) > MAX_TURN:
                return None
            if car.wheels == 4 and car.x < SIZE_RANGE:
                self.samples = (self.samples + [car.sizes])[-20:]
            self.sizes = np.median(self.samples, axis=0) if self.samples else car.sizes
            return car
        near = points[np.hypot(*(points - guess[:2]).T) < 2.4]
        if len(near) < 4 * scans:
            return None
        p = fit(np.concatenate([guess, self.sizes]), near, sizes=self.sizes, spread=KEEP, hold=HOLD)
        car, _, _ = measure(p, near, scans)
        if car.wheels < 2 or car.rms > MAX_RMS or np.hypot(*(p[:2] - guess[:2])) > MAX_JUMP:
            return None
        return car
