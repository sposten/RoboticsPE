"""Trundle, a simulated differential-drive tote carrier. SI units throughout.

Everything here is the "real world": the controllers are not allowed to peek at it.
"""
import math
from dataclasses import dataclass
import numpy as np


def wrap(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Params:
    mass: float = 12.0          # kg, robot 7 kg + tote 5 kg
    yaw_inertia: float = 0.45   # kg m^2
    wheel_r: float = 0.050      # m
    track: float = 0.36         # m, distance between the drive wheels
    radius: float = 0.24        # m, footprint treated as a circle
    c_rr: float = 0.02          # rolling resistance coefficient
    # one gearmotor
    ratio: float = 30.0
    eff: float = 0.75           # gearbox efficiency
    kt: float = 0.015           # N m/A, and V s/rad
    ohms: float = 1.5
    rotor_j: float = 5e-6       # kg m^2
    v_batt: float = 12.0
    counts_per_rev: int = 1320  # 11 pulses x 4 edges x 30:1


NOMINAL = Params()


class World:
    """A rectangular room with rectangular racks and wall-mounted tags."""
    width, height = 12.0, 8.0
    racks = [(2.2, 1.6, 6.2, 2.4), (2.2, 4.0, 6.2, 4.8),      # x0, y0, x1, y1
             (7.6, 1.6, 8.4, 5.2), (2.2, 6.4, 8.4, 7.0)]
    tags = np.array([[0.0, 3.2], [2.2, 2.0], [2.2, 4.4], [4.2, 1.6], [6.2, 2.0], [6.2, 4.4],
                     [7.6, 3.2], [8.4, 3.4], [6.8, 6.4], [8.4, 6.7], [8.0, 0.0], [12.0, 1.0],
                     [12.0, 4.0], [12.0, 6.2], [10.0, 8.0]])

    def distance(self, x, y):
        """Distance from a point to the nearest wall or rack (negative inside one)."""
        d = min(x, y, self.width - x, self.height - y)
        for x0, y0, x1, y1 in self.racks:
            dx, dy = max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1)
            if dx == dy == 0.0:
                return -min(x - x0, x1 - x, y - y0, y1 - y)
            d = min(d, math.hypot(dx, dy))
        return d

    def clear_line(self, x0, y0, x1, y1, step=0.05):
        """True if nothing solid lies between two points (ends excluded)."""
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
        return all(self.distance(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) > 0
                   for i in range(1, n))

    def ray(self, x, y, heading, max_range=4.0):
        """Range to the first solid thing along a heading (sphere tracing)."""
        r = 0.0
        while r < max_range:
            d = self.distance(x + r * math.cos(heading), y + r * math.sin(heading))
            if d < 0.005:
                return r
            r += d
        return max_range


class Robot:
    """True dynamics plus imperfect sensors. Call step() with two motor voltages."""

    def __init__(self, pose, seed=0, params=NOMINAL, slick=None):
        self.p, self.rng = params, np.random.default_rng(seed)
        self.x, self.y, self.th = pose
        self.v = self.w = 0.0                       # chassis speed from the wheels
        self.angle = np.zeros(2)                    # left, right wheel angle (rad)
        self.r_true = params.wheel_r * np.array([1.003, 0.997])   # build tolerances
        self.track_true = params.track * 1.01
        self.gyro_bias = 0.010                      # rad/s
        self.slick = slick                          # (x0, y0, x1, y1, slip) or None
        self.amps = np.zeros(2)

    def slip(self):
        if self.slick:
            x0, y0, x1, y1, s = self.slick
            if x0 < self.x < x1 and y0 < self.y < y1:
                return s
        return 0.0

    def step(self, volts, dt):
        p = self.p
        volts = np.clip(volts, -p.v_batt, p.v_batt)
        half = self.track_true / 2
        wheel_w = np.array([self.v - self.w * half, self.v + self.w * half]) / self.r_true
        self.amps = (volts - p.kt * p.ratio * wheel_w) / p.ohms
        force = p.kt * self.amps * p.ratio * p.eff / self.r_true
        # rolling resistance opposes motion; tanh avoids a jump at zero speed
        force = force - p.c_rr * p.mass * 9.81 / 2 * np.tanh(wheel_w / 0.2)
        m_ref = p.rotor_j * p.ratio**2 * p.eff / p.wheel_r**2    # rotor inertia seen as mass
        self.v += (force[0] + force[1]) / (p.mass + 2 * m_ref) * dt
        self.w += (force[1] - force[0]) * half / (p.yaw_inertia + 2 * m_ref * half**2) * dt
        self.angle += wheel_w * dt
        ground_v = self.v * (1 - self.slip())       # spinning wheels cover less floor
        self.x += ground_v * math.cos(self.th + self.w * dt / 2) * dt
        self.y += ground_v * math.sin(self.th + self.w * dt / 2) * dt
        self.th = wrap(self.th + self.w * dt)
        self.gyro_bias += self.rng.normal(0, 1e-4) * math.sqrt(dt)

    def encoders(self):
        """Whole counts, left and right."""
        return np.floor(self.angle * self.p.counts_per_rev / (2 * math.pi)).astype(int)

    def gyro(self):
        return self.w + self.gyro_bias + self.rng.normal(0, 0.005)

    def see_tags(self, world, max_range=3.5, half_fov=math.radians(50)):
        """List of (tag id, range, bearing) from a forward camera."""
        seen = []
        for i, (tx, ty) in enumerate(world.tags):
            dx, dy = tx - self.x, ty - self.y
            r, b = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - self.th)
            if r < max_range and abs(b) < half_fov and world.clear_line(self.x, self.y, tx, ty):
                seen.append((i, r * (1 + self.rng.normal(0, 0.02)) + self.rng.normal(0, 0.01),
                             b + self.rng.normal(0, math.radians(0.8))))
        return seen
