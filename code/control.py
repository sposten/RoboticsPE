"""Controllers: PI with anti-windup, a trapezoidal profile, and pure pursuit."""
import math


class PID:
    """Discrete PID: derivative on measurement, filtered, with clamping anti-windup."""

    def __init__(self, kp, ki=0.0, kd=0.0, dt=0.01, limit=math.inf, tau_d=0.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.dt, self.limit = dt, limit
        self.alpha = dt / (tau_d + dt)      # 1.0 means "no filter"
        self.integral = self.d = 0.0
        self.last = None

    def update(self, target, measured, feedforward=0.0):
        error = target - measured
        if self.last is not None:
            rate = (measured - self.last) / self.dt
            self.d += self.alpha * (rate - self.d)
        self.last = measured
        base = feedforward + self.kp * error - self.kd * self.d
        trial = self.integral + self.ki * error * self.dt
        # keep the new integral unless we're saturated and it would push further out
        if abs(base + trial) <= self.limit or error * trial < 0:
            self.integral = trial
        return max(-self.limit, min(self.limit, base + self.integral))


def trapezoid(t, distance, v_max, a_max):
    """(position, velocity, acceleration) at time t along a start-stop move, distance >= 0."""
    v = min(v_max, math.sqrt(distance * a_max))     # short moves never reach v_max
    ta = v / a_max
    total = distance / v + ta
    if t <= 0:
        return 0.0, 0.0, 0.0
    if t < ta:
        return 0.5 * a_max * t * t, a_max * t, a_max
    if t < total - ta:
        return v * (t - ta / 2), v, 0.0
    if t < total:
        left = total - t
        return distance - 0.5 * a_max * left * left, a_max * left, -a_max
    return distance, 0.0, 0.0


class PurePursuit:
    """Follow a polyline, slowing for bends and for the goal."""

    def __init__(self, path, v_max=0.6, a_max=0.4, lookahead=0.45, lat_acc=0.25):
        self.path, self.v_max, self.a_max = path, v_max, a_max
        self.lookahead, self.lat_acc = lookahead, lat_acc
        self.s = [0.0]                      # arc length at each path point
        for (x0, y0), (x1, y1) in zip(path, path[1:]):
            self.s.append(self.s[-1] + math.hypot(x1 - x0, y1 - y0))
        self.progress = 0.0

    def point(self, s):
        s = min(max(s, 0.0), self.s[-1])
        i = next((k for k in range(1, len(self.s)) if self.s[k] >= s), len(self.s) - 1)
        f = (s - self.s[i - 1]) / (self.s[i] - self.s[i - 1])
        (x0, y0), (x1, y1) = self.path[i - 1], self.path[i]
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0)

    def update(self, x, y, th, v_now, dt):
        # closest path point, searched near the last one (the estimate can jump backward too)
        near = [max(0.0, self.progress + 0.02 * k) for k in range(-75, 40)]
        self.progress = min(near, key=lambda s: math.dist(self.point(s), (x, y)))
        self.progress = min(self.progress, self.s[-1])
        remaining = self.s[-1] - self.progress
        if remaining < 0.03:
            return 0.0, 0.0, True
        gx, gy = self.point(self.progress + self.lookahead)
        dx, dy = gx - x, gy - y
        d2 = max(dx * dx + dy * dy, 1e-6)
        left = -math.sin(th) * dx + math.cos(th) * dy       # goal's sideways offset, robot frame
        ahead = math.cos(th) * dx + math.sin(th) * dy
        if ahead < 0 or abs(math.atan2(left, ahead)) > math.radians(60):
            return 0.0, math.copysign(0.8, left), False     # way off: turn in place first
        curvature = 2 * left / d2
        v = min(self.v_max, v_now + self.a_max * dt,
                math.sqrt(self.lat_acc / max(abs(curvature), 1e-6)),
                max(0.05, math.sqrt(2 * 0.5 * self.a_max * remaining)))
        return v, v * curvature, False
