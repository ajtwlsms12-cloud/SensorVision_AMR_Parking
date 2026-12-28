"""Decide from sensors whether a car may be lifted and carried. Pure logic, no ROS.

IDLE    lift down; `ready` tells whether lifting may start
RAISE   on the way to CHECK_HEIGHT, then to TOP
WEIGH   standing still and measuring the load, once at CHECK_HEIGHT and once at TOP
CARRY   load is good, driving allowed
REJECT  load was wrong at CHECK_HEIGHT, with the tires barely off the floor: lowers by itself
BADLOAD / SLIP  wrong at full height or moved while driving: stands still, a person lowers with K

The load is judged as a whole (weight and centre), not per pad: with the car model of this
project only three pads touch in the correct position, and all four in a wrong one.
"""
from dataclasses import dataclass
import os
from math import sin

import numpy as np

TOP = .230
# The tires leave the floor at about .165. Below that they carry part of the car, and the load centre
# on the pads says nothing about its position (100 mm wrong when centred). Just above it does.
CHECK_HEIGHT = .180
if os.getenv('AMR_PICKUP') == 'wheels':
    TOP, CHECK_HEIGHT = .115, .060
READY_ALONG, READY_SIDE = .030, .020       # m, position from the LiDARs before lifting
READY_TIRES = 4
SEEN_WITHIN = .6
HALF_LENGTH = .78                          # turns an angle error into a side error at the pads
MIN_MASS, MAX_MASS = 1000., 2500.          # kg, whole car
MAX_SIDE, MAX_ALONG = .045, .300           # m, load centre from the robot centre
MAX_SHIFT = .030                           # m, movement of the load centre while carrying
# Speeding up at 1 m/s2 tilts the load and moves its centre about 50 mm for a moment. A car that
# really slipped stays displaced, so the strict limit is applied once the speed is steady again.
MAX_SHIFT_UNSTEADY = .120
STEADY_SPEED, STEADY_TURN, STEADY_SIDEWAYS = .05, .10, .20   # m/s, rad/s, m/s2 within the window
MAX_MASS_CHANGE = .30
EMPTY_MASS = 60.
WINDOW, CARRY_WINDOW = 1.0, .5             # seconds of load samples; single samples jump a lot
SETTLE = .3
RAISE_TIMEOUT = 18. if os.getenv('AMR_PICKUP') == 'wheels' else 9.
REACHED = .002
G = 9.80665


@dataclass
class Load:
    mass: float     # kg
    x: float        # load centre, + is forward
    y: float        # + is left


class LoadCell:
    """Force and torque below the pads -> weight and centre. The empty lift is subtracted."""
    def __init__(self):
        self.samples = []
        self.tare = None

    def add(self, t, fz, tx, ty):
        if self.samples and t < self.samples[-1][0]:
            self.__init__()                # simulation was restarted
        self.samples.append((t, fz, tx, ty))
        while self.samples[0][0] < t - 2.:
            self.samples.pop(0)

    def filtered(self, t, window):
        rows = [s[1:] for s in self.samples if t - window <= s[0] <= t]
        # Rolling contacts alternate between sides. Average their impulses over
        # the same interval instead of taking independent component medians.
        reducer = np.mean if os.getenv('AMR_PICKUP') == 'wheels' else np.median
        return reducer(rows, axis=0) if len(rows) >= 10 * window else None

    def zero(self, t):
        m = self.filtered(t, .5)
        if m is not None:
            self.tare = m

    def load(self, t, window):
        m = self.filtered(t, window)
        if m is None or self.tare is None:
            return None
        fz, tx, ty = map(float, m - self.tare)
        newton = -fz
        if newton < 200:
            return Load(newton / G, 0., 0.)
        return Load(newton / G, ty / newton, -tx / newton)


class Motion:
    """Remembers the measured speed to tell whether it was steady."""
    def __init__(self):
        self.samples = []

    def add(self, t, v, w):
        if self.samples and t < self.samples[-1][0]:
            self.samples = []
        self.samples = [s for s in self.samples if s[0] > t - 1.5] + [(t, v, w)]

    def steady(self, t, window=CARRY_WINDOW + .2):
        rows = np.array([s[1:] for s in self.samples if s[0] >= t - window])
        if len(rows) < 4:
            return False
        v, w = rows.T
        return bool(np.ptp(v) < STEADY_SPEED and np.ptp(w) < STEADY_TURN and np.abs(v * w).max() < STEADY_SIDEWAYS)


@dataclass
class Position:
    """Car centre seen from the robot, as measured by the LiDARs."""
    along: float
    side: float
    angle: float
    tires: int
    age: float


class LiftGuard:
    def __init__(self):
        self.phase, self.note = 'IDLE', ''
        self.target = 0.
        self.since = 0.
        self.reference = None              # load right after lifting
        self.checked = False

    def go(self, phase, t, note='', target=None):
        self.phase, self.note, self.since = phase, note, t
        if target is not None:
            self.target = target

    @staticmethod
    def not_ready(p):
        """Reason why lifting must not start, or an empty string."""
        if p is None or p.age > SEEN_WITHIN:
            return 'car not seen'
        if p.tires < READY_TIRES:
            return f'{p.tires} tires seen'
        side = abs(p.side) + HALF_LENGTH * abs(sin(p.angle))
        if abs(p.along) > READY_ALONG or side > READY_SIDE:
            return f'off centre ({p.along * 1000:+.0f} / {p.side * 1000:+.0f} mm)'
        return ''

    @staticmethod
    def bad_load(load):
        if load is None:
            return 'no load sensor'
        if not MIN_MASS <= load.mass <= MAX_MASS:
            return f'load {load.mass:.0f} kg'
        if abs(load.y) > MAX_SIDE or abs(load.x) > MAX_ALONG:
            return f'load off centre ({load.x * 1000:+.0f} / {load.y * 1000:+.0f} mm)'
        return ''

    def step(self, t, request, height, position, cell, steady=True):
        """request: the operator wants the car up. Sets phase, target height and note."""
        if not request:
            if self.phase != 'IDLE':
                self.go('IDLE', t, target=0.)
            self.note = self.not_ready(position)
            if height < REACHED and t - self.since > 1.:
                load = cell.load(t, .5)
                if load is None or abs(load.mass) < EMPTY_MASS:
                    cell.zero(t)
            return
        if self.phase == 'IDLE':
            why = self.not_ready(position) or ('' if cell.tare is not None else 'no load sensor')
            if why:
                self.go('REJECT', t, why, 0.)
            else:
                self.checked = False
                self.go('RAISE', t, target=CHECK_HEIGHT)
        elif self.phase == 'RAISE':
            load = cell.load(t, CARRY_WINDOW)
            if load and load.mass > MAX_MASS and not self.checked:
                self.go('REJECT', t, f'load {load.mass:.0f} kg', 0.)
            elif abs(height - self.target) <= REACHED:
                self.go('WEIGH', t)
            elif t - self.since > RAISE_TIMEOUT:
                if self.checked:
                    self.go('BADLOAD', t, 'lift is stuck', height)
                else:
                    self.go('REJECT', t, 'lift is stuck', 0.)
        elif self.phase == 'WEIGH' and t - self.since > SETTLE + WINDOW:
            load = cell.load(t, WINDOW)
            why = self.bad_load(load)
            if self.checked:
                self.reference = load
                self.go('BADLOAD' if why else 'CARRY', t, why)
            elif why:
                self.go('REJECT', t, why, 0.)
            else:
                self.checked = True
                self.go('RAISE', t, target=TOP)
        elif self.phase == 'CARRY':
            load = cell.load(t, CARRY_WINDOW)
            if load is None:
                self.go('SLIP', t, 'no load sensor')
            elif abs(load.mass / self.reference.mass - 1) > MAX_MASS_CHANGE:
                self.go('SLIP', t, f'load changed to {load.mass:.0f} kg')
            elif np.hypot(load.x - self.reference.x, load.y - self.reference.y) > (
                    MAX_SHIFT if steady else MAX_SHIFT_UNSTEADY):
                self.go('SLIP', t, f'car moved ({(load.x - self.reference.x) * 1000:+.0f} / '
                                   f'{(load.y - self.reference.y) * 1000:+.0f} mm)')

    def ready(self, position):
        return self.phase == 'IDLE' and not self.not_ready(position)
