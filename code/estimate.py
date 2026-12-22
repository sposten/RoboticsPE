"""Localization: plain odometry, and an EKF that adds a gyro and wall tags."""
import math
import numpy as np
from robot import NOMINAL, wrap


class Odometry:
    """Dead reckoning from encoder counts alone."""

    def __init__(self, pose, params=NOMINAL):
        self.pose, self.p, self.last = np.array(pose, float), params, None

    def update(self, counts):
        if self.last is None:
            self.last = counts
        dl, dr = (counts - self.last) * 2 * math.pi / self.p.counts_per_rev * self.p.wheel_r
        self.last = counts
        ds, dth = (dl + dr) / 2, (dr - dl) / self.p.track
        x, y, th = self.pose
        self.pose = np.array([x + ds * math.cos(th + dth / 2),
                              y + ds * math.sin(th + dth / 2), wrap(th + dth)])
        return ds


class EKF:
    """State: x, y, heading, gyro bias."""

    def __init__(self, pose, sigma=(0.05, 0.05, 0.05, 0.02), slip_noise=0.05, recover=False):
        self.x = np.array([*pose, 0.0])
        self.P = np.diag(np.square(sigma))
        self.slip_noise = slip_noise        # distance error, as a fraction of distance moved
        self.recover = recover
        self.rejected = 0                   # tag sightings thrown out in a row
        self.accepted = self.total_rejected = 0

    def predict(self, ds, gyro, dt):
        x, y, th, bias = self.x
        dth = (gyro - bias) * dt
        mid = th + dth / 2
        c, s = math.cos(mid), math.sin(mid)
        self.x = np.array([x + ds * c, y + ds * s, wrap(th + dth), bias])
        F = np.array([[1, 0, -ds * s,  ds * s * dt / 2],
                      [0, 1,  ds * c, -ds * c * dt / 2],
                      [0, 0, 1, -dt],
                      [0, 0, 0, 1]])
        # distance noise grows with distance (variance per meter), so it doesn't depend on dt
        var_s = self.slip_noise**2 * abs(ds)
        G = np.array([c, s, 0, 0])
        Q = var_s * np.outer(G, G)
        Q[2, 2] += (0.005**2) * dt * dt + 1e-6 * abs(ds)
        Q[3, 3] += 1e-8 * dt
        self.P = F @ self.P @ F.T + Q

    def update_tag(self, tag_xy, rng, bearing):
        dx, dy = tag_xy - self.x[:2]
        q = dx * dx + dy * dy
        r = math.sqrt(q)
        innovation = np.array([rng - r, wrap(bearing - (math.atan2(dy, dx) - self.x[2]))])
        H = np.array([[-dx / r, -dy / r, 0, 0],
                      [dy / q, -dx / q, -1, 0]])
        R = np.diag([(0.02 * rng)**2 + 0.01**2, math.radians(0.8)**2])
        S = H @ self.P @ H.T + R
        if innovation @ np.linalg.solve(S, innovation) > 13.8:      # 99.9% for 2 numbers
            self.rejected += 1
            self.total_rejected += 1
            if self.recover and self.rejected >= 5:
                # Five "impossible" sightings in a row: doubt ourselves, not the tags.
                self.P += np.diag([0.5**2, 0.5**2, 0.1**2, 0.0])
                self.rejected = 0
            return False
        self.rejected = 0
        self.accepted += 1
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ innovation
        self.x[2] = wrap(self.x[2])
        I_KH = np.eye(4) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T           # Joseph form stays symmetric
        return True

    @property
    def sigma_xy(self):
        return math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2])))
