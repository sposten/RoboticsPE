"""Drive Trundle from the dock to packing and measure how it went.

Run:  uv run --no-project --with numpy python mission.py
"""
import math
from dataclasses import dataclass, field
import numpy as np
from controllers import PID, PurePursuit
from estimate import EKF, Odometry
from plan import plan_path
from robot import NOMINAL, Robot, World, wrap

DOCK, PACKING = (1.0, 0.8, 0.0), (9.6, 7.0)
SIM_DT, LOOP_DT, NAV_EVERY, CAMERA_EVERY = 0.001, 0.01, 5, 10       # 1 kHz, 100, 20 and 10 Hz
KP, KI = 1.0, 5.6                                                   # wheel loop, Section 27
VOLTS_PER_RAD_S = NOMINAL.kt * NOMINAL.ratio                        # feedforward: back-EMF
SPILL = (3.0, 2.4, 5.0, 4.0, 0.45)                                  # wet floor in the middle aisle


@dataclass
class Result:
    outcome: str = "timeout"
    time: float = 0.0
    log: dict = field(default_factory=lambda: {k: [] for k in
                      ("t", "true", "ekf", "odo", "sigma", "rejected", "clear", "cmd", "amps")})
    path: list = None
    ekf: EKF = None

    def errors(self, which="ekf"):
        t, e = np.array(self.log["true"]), np.array(self.log[which])
        return np.hypot(*(t[:, :2] - e[:, :2]).T)

    def cross_track(self):
        """Distance from the true position to the planned path."""
        segs = list(zip(self.path, self.path[1:]))
        out = []
        for x, y, _ in self.log["true"]:
            best = math.inf
            for (x0, y0), (x1, y1) in segs:
                dx, dy = x1 - x0, y1 - y0
                f = max(0, min(1, ((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy)))
                best = min(best, math.hypot(x - x0 - f * dx, y - y0 - f * dy))
            out.append(best)
        return np.array(out)


def drive(world=None, start=DOCK, goal=PACKING, seed=0, use="ekf", slick=None,
          recover=False, stop_field=False, slip_noise=0.05, v_max=0.6, t_max=90.0):
    """Run one mission. `use` picks which estimate steers: "ekf" or "odo"."""
    world, p = world or World(), NOMINAL
    robot = Robot(start, seed, slick=slick)
    ekf, odo = EKF(start, slip_noise=slip_noise, recover=recover), Odometry(start)
    wheels = [PID(KP, KI, dt=LOOP_DT, limit=p.v_batt) for _ in range(2)]
    res = Result(ekf=ekf)
    res.path, _ = plan_path(world, start[:2], goal)
    follower = PurePursuit(res.path, v_max=v_max)
    v_cmd = w_cmd = 0.0
    done, still, speeds, last = False, 0, np.zeros(2), robot.encoders()

    for k in range(int(t_max / LOOP_DT)):
        # --- sense ---
        counts = robot.encoders()
        raw = (counts - last) * 2 * math.pi / p.counts_per_rev / LOOP_DT
        last = counts
        speeds += 0.4 * (raw - speeds)                      # smooth the count quantization
        ds = odo.update(counts)
        ekf.predict(ds, robot.gyro(), LOOP_DT)
        if k % CAMERA_EVERY == 0:
            for tag, rng, bearing in robot.see_tags(world):
                ekf.update_tag(world.tags[tag], rng, bearing)
        # --- think ---
        if k % NAV_EVERY == 0:
            pose = ekf.x if use == "ekf" else odo.pose
            v_cmd, w_cmd, done = follower.update(*pose[:3], v_cmd, NAV_EVERY * LOOP_DT)
            if stop_field:
                gap = min(world.ray(robot.x, robot.y, robot.th + a) for a in (-0.35, 0.0, 0.35))
                if gap - p.radius < 0.12 + v_cmd**2 / (2 * 0.8) and v_cmd > 0:
                    res.outcome = "protective stop"
                    v_cmd = w_cmd = 0.0
                    done = True
        target = np.array([v_cmd - w_cmd * p.track / 2, v_cmd + w_cmd * p.track / 2]) / p.wheel_r
        # --- act ---
        volts = [c.update(t, m, VOLTS_PER_RAD_S * t) for c, t, m in zip(wheels, target, speeds)]
        for _ in range(round(LOOP_DT / SIM_DT)):
            robot.step(np.array(volts), SIM_DT)
        clear = world.distance(robot.x, robot.y) - p.radius
        if k % NAV_EVERY == 0:
            for key, val in (("t", k * LOOP_DT), ("true", (robot.x, robot.y, robot.th)),
                             ("ekf", tuple(ekf.x[:3])), ("odo", tuple(odo.pose)),
                             ("sigma", ekf.sigma_xy), ("rejected", ekf.total_rejected), ("clear", clear), ("cmd", (v_cmd, w_cmd)),
                             ("amps", tuple(robot.amps))):
                res.log[key].append(val)
        res.time = (k + 1) * LOOP_DT
        if clear < 0:
            res.outcome = "COLLISION"
            break
        if done:
            still += 1
            if still > 50:
                if res.outcome == "timeout":
                    res.outcome = "arrived"
                break
    return res


def goal_miss(r, goal=PACKING):
    return math.dist(r.log["true"][-1][:2], goal)


def report(name, r, which="ekf"):
    e = r.errors(which) * 100
    print(f"{name:20} {r.outcome:15} {r.time:5.1f} s | miss {goal_miss(r) * 100:5.1f} | "
          f"rms {np.sqrt(np.mean(e**2)):5.1f} max {e.max():5.1f} | gap {min(r.log['clear']) * 100:4.1f} cm")


RUNS = {
    "odometry only": dict(use="odo"),
    "EKF": dict(),
    "EKF, wet floor": dict(slick=SPILL),
    "+ stop field": dict(slick=SPILL, stop_field=True),
    "+ filter recovery": dict(slick=SPILL, stop_field=True, recover=True),
}

if __name__ == "__main__":
    for name, options in RUNS.items():
        report(name, drive(**options), options.get("use", "ekf"))
