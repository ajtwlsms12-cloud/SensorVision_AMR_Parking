"""Find the car in front of the robot from LiDAR points that show only its tires.

Pure geometry with numpy, no ROS. All points and results are in base_link: robot centre on the
floor, +X forward, +Y left, metres and radians.

    points -> clusters -> tire candidates -> four-wheel layouts -> best fitting layout

The car size is not assumed to be known. Track, wheelbase, tire size and steering are estimated
together with the position, starting from typical passenger car values (TYPICAL).
"""
from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin

import numpy as np

# Parameters of the layout: position x, y, heading, then sizes. SPREAD is how far a real car may
# reasonably be from the typical value (one standard deviation).
# Order: track, wheelbase, tire length at scan height, tire width, wheel angle of the far axle and
# of the near axle. Either axle may be the steered one, because the car can be parked both ways.
TYPICAL = np.array([1.60, 2.75, .40, .22, 0, 0])
SPREAD = np.array([.08, .20, .04, .02, .30, .30])
LOWEST = np.array([1.35, 2.20, .28, .15, -.65, -.65])
HIGHEST = np.array([1.85, 3.30, .52, .31, .65, .65])

MAX_RANGE = 8.5        # points further from the robot centre are ignored
LINK = .25             # points closer than this belong to the same object
MAX_TIRE = .62         # a tire footprint is not larger than this (diagonal)
MAX_SIDE_OFFSET = 1.0  # robot must be this close to the centre line of the car
MAX_ANGLE = .40        # and point along it within this angle
LIDAR_X = 1.08         # the LiDARs look outward from +/- this position
MIN_WHEELS = 3         # two wheels cannot tell on which side of the axle the car is
MAX_RMS = .025         # worst accepted mean distance between points and tire outlines
WHEELS = np.array([(1, 1), (1, -1), (-1, 1), (-1, -1)]) / 2


@dataclass
class Car:
    x: float            # car centre in base_link
    y: float
    angle: float        # car centre line relative to the robot, front and rear not distinguished
    track: float
    wheelbase: float
    tire_length: float
    tire_width: float
    far_steer: float    # wheel angles relative to the car
    near_steer: float
    wheels: int         # number of tires actually seen
    rms: float          # mean distance between points and tire outlines

    @property
    def side_offset(self):
        """Distance from the robot centre to the car's centre line, + when the line is left."""
        return -self.x * sin(self.angle) + self.y * cos(self.angle)

    @property
    def distance(self):
        """Distance from the robot centre to the car centre along the centre line."""
        return self.x * cos(self.angle) + self.y * sin(self.angle)

    @property
    def sizes(self):
        return np.array([self.track, self.wheelbase, self.tire_length, self.tire_width,
                         self.far_steer, self.near_steer])

    def tires(self):
        c, s = cos(self.angle), sin(self.angle)
        local = WHEELS * (self.wheelbase, self.track)
        return local @ np.array([(c, s), (-s, c)]) + (self.x, self.y)


def cluster(points):
    """Group points connected through gaps below LINK. Works on 3 cm cells to stay fast."""
    cells, index = np.unique(np.round(points / .03).astype(int), axis=0, return_inverse=True)
    index = index.ravel()
    near = ((cells[:, None] - cells[None]) ** 2).sum(-1) <= (LINK / .03) ** 2
    label = np.full(len(cells), -1)
    count = 0
    for start in range(len(cells)):
        if label[start] >= 0:
            continue
        todo = [start]
        label[start] = count
        while todo:
            new = np.flatnonzero(near[todo.pop()] & (label < 0))
            label[new] = count
            todo.extend(new)
        count += 1
    return [points[label[index] == k] for k in range(count)]


def tire_candidates(points, scans):
    """Clusters small enough to be a tire and hit by at least two rays per scan."""
    found = []
    for c in cluster(points):
        if len(c) >= 2 * scans and hypot(*np.ptp(c, axis=0)) <= MAX_TIRE:
            found.append(c)
    return found


def _outline_distance(p, points):
    """Signed distance of every point to the nearest tire outline, and which tire that is."""
    x, y, angle, track, base, length, width, far, near = p
    c, s = cos(angle), sin(angle)
    local = (points - (x, y)) @ np.array([(c, -s), (s, c)])
    d = local[:, None] - WHEELS[None] * (base, track)
    turn = np.array([far, far, near, near])
    c, s = np.cos(turn), np.sin(turn)
    d = np.stack([d[..., 0] * c + d[..., 1] * s, d[..., 1] * c - d[..., 0] * s], -1)
    d = np.abs(d) - (length / 2, width / 2)
    signed = np.hypot(*np.maximum(d, 0).transpose(2, 0, 1)) + np.minimum(d.max(-1), 0)
    wheel = np.abs(signed).argmin(1)
    return signed[np.arange(len(points)), wheel], wheel, local


def fit(start, points, noise=.01, sizes=TYPICAL, spread=SPREAD, hold=None):
    """Least squares fit of the layout. Far points lose influence, `sizes` act as a hint.

    `hold` = (x, y, angle spreads) also pulls the position towards the start, for tracking."""
    p = np.array(start, float)
    first = p[:3].copy()
    hold = np.full(3, 1e6) if hold is None else np.array(hold)
    for step in range(25):
        gate = .30 if step < 6 and hold[0] > 1 else .12

        def residual(q):
            d = _outline_distance(q, points)[0]
            return np.concatenate([d / noise, (q[3:] - sizes) / spread, (q[:3] - first) / hold])

        r = residual(p)
        size = np.abs(r[:-9] * noise)
        w = np.where(size < gate, np.minimum(1, .02 / np.maximum(size, 1e-9)), 0)
        w = np.concatenate([w, np.ones(9)])
        J = np.empty((len(r), 9))
        for i in range(9):
            q = p.copy()
            q[i] += 1e-5
            J[:, i] = (residual(q) - r) / 1e-5
        A = J.T @ (J * w[:, None])
        change = -np.linalg.solve(A + 1e-3 * np.diag(np.diag(A)) + 1e-9 * np.eye(9), J.T @ (w * r))
        change = np.clip(change, -.15, .15)
        p += change
        p[3:] = np.clip(p[3:], LOWEST, HIGHEST)
        if step > 7 and np.abs(change).max() < 1e-5:
            break
    return p


def _centre(tire):
    """Approximate tire centre. Often only the face turned to the LiDAR is visible, so the centre
    is taken half a tire length behind that face and not in the middle of the visible points."""
    low, high = tire.min(0), tire.max(0)
    x, y = (low + high) / 2
    if low[0] > LIDAR_X:
        x = low[0] + TYPICAL[2] / 2
    elif high[0] < -LIDAR_X:
        x = high[0] - TYPICAL[2] / 2
    return x, y


def _starts(tires):
    """Layouts suggested by two tires on one axle plus a third one an axle distance away."""
    centres = np.array([_centre(c) for c in tires])
    for i in range(len(centres)):
        for j in range(len(centres)):
            axle = centres[i] - centres[j]
            track = hypot(*axle)
            if i == j or not 1.2 <= track <= 2.0:
                continue
            angle = atan2(axle[1], axle[0]) - pi / 2       # i is the left tire
            if abs(angle) > MAX_ANGLE:
                continue
            along = np.array((cos(angle), sin(angle)))
            middle = (centres[i] + centres[j]) / 2
            for k in range(len(centres)):
                rel = centres[k] - middle
                base, side = rel @ along, abs(rel @ (-along[1], along[0]))
                if 2.0 <= abs(base) <= 3.5 and abs(side - track / 2) < .3:
                    x, y = middle + along * base / 2
                    size = np.clip((track, abs(base), *TYPICAL[2:]), LOWEST, HIGHEST)
                    yield (x, y, angle, *size)


def measure(p, points, scans):
    """Turn fitted parameters into a Car: count the tires really seen and rate the fit."""
    d, wheel, local = _outline_distance(p, points)
    good = np.abs(d) < .06
    seen = sum(np.count_nonzero(good & (wheel == k)) >= 2 * scans for k in range(4))
    rms = float(np.sqrt(np.mean(d[good] ** 2))) if good.any() else 1.
    return Car(*map(float, p), seen, rms), d, local


def find_car(points, scans=1):
    """Return the nearest Car ahead, or None with a reason. `scans` is how many scans were merged."""
    points = points[np.hypot(*points.T) < MAX_RANGE]
    if len(points) < 6 * scans:
        return None, 'no objects near'
    tires = tire_candidates(points, scans)
    if len(tires) < MIN_WHEELS:
        return None, f'{len(tires)} tire candidates'
    tire_points = np.concatenate(tires)
    starts = []
    for s in sorted(_starts(tires), key=lambda s: hypot(s[0], s[1])):
        if all(hypot(s[0] - o[0], s[1] - o[1]) > .25 for o in starts):
            starts.append(s)
    reason = 'no four-wheel layout ahead'
    for s in starts[:8]:                                   # nearest first
        if s[0] < -.8:
            continue
        near = tire_points[np.hypot(*(tire_points - s[:2]).T) < 2.6]
        p = fit(s, near)
        car, d, local = measure(p, points, scans)
        seen, rms = car.wheels, car.rms
        # Below a real car there is nothing but its tires
        inside = (np.abs(local[:, 0]) < car.wheelbase / 2 + .3) & (np.abs(local[:, 1]) < car.track / 2 + .1)
        extra = np.count_nonzero(inside & (np.abs(d) > .10)) / max(np.count_nonzero(inside), 1)
        if car.x < -.6 or abs(car.side_offset) > MAX_SIDE_OFFSET or abs(car.angle) > MAX_ANGLE:
            continue
        if seen < MIN_WHEELS:
            reason = f'only {seen} tires fit'
        elif rms > MAX_RMS or extra > .2:
            reason = f'poor fit (rms {rms * 1000:.0f} mm, {extra:.0%} other points)'
        elif np.any(p[3:5] <= LOWEST[:2]) or np.any(p[3:5] >= HIGHEST[:2]):
            reason = 'size is not a passenger car'
        else:
            return car, 'found'
    return None, reason
