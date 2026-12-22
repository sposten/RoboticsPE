"""Regenerate every figure in the guide.

uv run --no-project --with numpy --with matplotlib --with scipy python figures/make_figures.py
"""
import math
import pathlib
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse, Rectangle

HERE = pathlib.Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "code"))
from controllers import PID, trapezoid
from mission import PACKING, SPILL, drive
from plan import astar, make_grid, plan_path, rrt
from robot import World

BLUE, ORANGE, INK, GRAY, LIGHT = "#2563eb", "#ea580c", "#0f172a", "#64748b", "#cbd5e1"
plt.rcParams.update({"svg.fonttype": "none", "font.size": 10.5, "font.family": "sans-serif",
                     "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"], "axes.edgecolor": GRAY,
                     "axes.labelcolor": INK, "text.color": INK, "xtick.color": INK, "ytick.color": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2,
                     "hatch.linewidth": 0.6, "svg.hashsalt": "roboticspe"})


def save(fig, name):
    fig.savefig(HERE / f"{name}.svg", bbox_inches="tight", metadata={"Date": None})
    fig.savefig(pathlib.Path(sys.argv[1]) / f"{name}.png", dpi=80, bbox_inches="tight") if len(sys.argv) > 1 else None
    plt.close(fig)


def motor_curve():
    kt, ohms, n, eff, volts = 0.015, 1.5, 30, 0.75, 12.0
    w = np.linspace(0, volts / (kt * n), 200)
    torque = (volts - kt * n * w) / ohms * kt * n * eff
    fig, (a, b) = plt.subplots(2, 1, figsize=(6.5, 4.6), sharex=True, height_ratios=[1.5, 1])
    a.plot(w, torque, color=BLUE)
    a.fill_between(w, 0, np.minimum(torque, 2.7 / 4), color=BLUE, alpha=0.12, hatch="//", edgecolor=BLUE, lw=0)
    a.text(1, 0.12, "fine all day: under a quarter of stall", fontsize=9.5, bbox=dict(fc="white", ec="none", pad=1.5))
    a.plot(16, 0.465, "s", color=ORANGE, ms=8)
    a.annotate("What Trundle needs\n0.465 N·m at 16 rad/s", (16, 0.465), (8, 1.15), va="center", ha="center",
               arrowprops=dict(arrowstyle="->", color=INK))
    a.annotate("stall: 2.7 N·m, 8 A", (0, 2.7), (2.5, 2.62), va="center", arrowprops=dict(arrowstyle="->", color=INK))
    a.annotate("no-load:\n26.7 rad/s", (26.67, 0), (24.2, 1.15), ha="center", arrowprops=dict(arrowstyle="->", color=INK))
    a.set(ylabel="wheel torque (N·m)", ylim=(0, 3), xlim=(0, 28))
    b.plot(w, torque * w, color=BLUE)
    b.axvline(13.33, color=GRAY, ls=":", lw=1.5)
    b.text(13.6, 4, "peak: half of no-load speed")
    b.set(xlabel="wheel speed (rad/s)", ylabel="output power (W)", ylim=(0, 21))
    save(fig, "motor_curve")


def quadrature():
    t = np.linspace(0, 8, 4000)
    pos = np.where(t < 4, t, 8 - t) + 0.0
    A = (np.mod(pos + 0.0, 1) >= 0.1) & (np.mod(pos, 1) < 0.6)
    B = (np.mod(pos, 1) >= 0.35) & (np.mod(pos, 1) < 0.85)
    count = np.cumsum(np.r_[0, np.abs(np.diff(A.astype(int))) + np.abs(np.diff(B.astype(int)))] * np.where(t < 4, 1, -1))
    fig, ax = plt.subplots(3, 1, figsize=(6.5, 3.3), sharex=True, height_ratios=[1, 1, 1.5])
    for a, sig, name, c in ((ax[0], A, "A", BLUE), (ax[1], B, "B", ORANGE)):
        a.plot(t, sig, color=c, ls="-")
        a.set(yticks=[0, 1], yticklabels=["0", "1"], ylim=(-0.2, 1.3))
        a.set_ylabel(name, rotation=0, labelpad=12, fontsize=13, fontweight="bold")
    ax[2].plot(t, count, color=INK)
    ax[2].set(ylabel="count", xlabel="time", xticks=[], ylim=(-1, 20))
    ax[2].text(1.0, 12, "forward: A leads", ha="center")
    ax[2].text(7.0, 12, "reverse: B leads", ha="center")
    for a in ax:
        a.axvline(4, color=GRAY, ls=":", lw=1.5)
    save(fig, "quadrature")


def pid_terms():
    K, tau, dt = 2.22, 0.18, 0.001
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    for (kp, ki, kd), c, ls, name in (((6, 0, 0), ORANGE, "--", "P"), ((6, 0, .6), INK, ":", "PD"), ((6, 12, .6), BLUE, "-", "PID")):
        a = s = i = 0.0
        y = []
        for _ in range(3000):
            e = 1 - a
            i += e * dt
            u = np.clip(kp * e + ki * i - kd * s, -12, 12)
            s += (K * (u - 1) - s) / tau * dt
            a += s * dt
            y.append(a)
        ax.plot(np.arange(3000) * dt, y, color=c, ls=ls, label=name)
    ax.axhline(1, color=GRAY, lw=1)
    ax.text(2.98, 1.015, "target", ha="right", va="bottom", color=GRAY)
    ax.annotate("offset left by the load", (2.5, 0.833), (2.1, 0.55), arrowprops=dict(arrowstyle="->", color=INK), ha="center")
    ax.set(xlabel="time (s)", ylabel="arm angle (rad)", xlim=(0, 3), ylim=(0, 1.3))
    ax.legend(loc="lower center", frameon=False, ncol=3, bbox_to_anchor=(0.45, 0.02))
    save(fig, "pid_terms")


def windup():
    K, tau, dt = 2.22, 0.18, 0.01
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    t = np.arange(600) * dt
    target = np.where(t < 3, 30.0, 10.0)
    for naive, c, ls, name in ((True, ORANGE, "--", "naive integral"), (False, BLUE, "-", "anti-windup")):
        pid, w, y = PID(1.0, 5.6, dt=dt, limit=12), 0.0, []
        integral = 0.0
        for r in target:
            if naive:
                integral += 5.6 * (r - w) * dt
                u = np.clip((r - w) + integral, -12, 12)
            else:
                u = pid.update(r, w)
            w += (K * u - w) / tau * dt
            y.append(w)
        ax.plot(t, y, color=c, ls=ls, label=name)
    ax.step(t, target, color=GRAY, lw=1.3, label="setpoint")
    ax.text(0.9, 23.2, "saturated at 12 V")
    ax.set(xlabel="time (s)", ylabel="wheel speed (rad/s)", xlim=(0, 6), ylim=(0, 33))
    ax.legend(loc="upper right", frameon=False)
    save(fig, "windup")


def tuning():
    K, tau, delay, dt = 2.22, 0.18, 0.03, 0.001
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    for (kp, ki), c, ls, name in (((2.04, 21.7), ORANGE, "--", "Ziegler–Nichols"), ((1.01, 5.6), BLUE, "-", "SIMC")):
        w = i = 0.0
        pipe, y = [0.0] * 30, []
        for k in range(3000):
            e = 10 - w
            i += ki * e * dt
            pipe.append(kp * e + i)
            w += (K * (pipe.pop(0) - (2 if k >= 1500 else 0)) - w) / tau * dt
            y.append(w)
        ax.plot(np.arange(3000) * dt, y, color=c, ls=ls, label=name)
    ax.axhline(10, color=GRAY, lw=1)
    ax.annotate("2 V load added", (1.5, 10), (1.5, 13), ha="center", arrowprops=dict(arrowstyle="->", color=INK))
    ax.set(xlabel="time (s)", ylabel="wheel speed (rad/s)", xlim=(0, 2.5), ylim=(0, 16))
    ax.legend(loc="lower right", frameon=False)
    save(fig, "tuning")


def root_locus():
    K, tau, tf = 2.22, 0.18, 0.03
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    ax.add_patch(Rectangle((0, -25), 10, 50, fc="none", ec=LIGHT, hatch="///", lw=0))
    kps = np.concatenate([np.linspace(0, 1, 1500), np.linspace(1, 40, 1500)])
    r = np.array([np.sort_complex(np.roots([tau * tf, tau + tf, 1, k * K])) for k in kps])
    for j, c in ((0, GRAY), (1, BLUE), (2, BLUE)):
        ax.plot(r[:, j].real, r[:, j].imag, color=c)
    for p in (0, -1 / tau, -1 / tf):
        ax.plot(p, 0, "x", color=INK, ms=10, mew=2.5)
    for k, m, name in ((6, "s", "gain 6"), (17.5, "^", "gain 17.5: the edge")):
        q = np.roots([tau * tf, tau + tf, 1, k * K])
        ax.plot(q.real, q.imag, m, color=ORANGE, ms=9)
        top = q[np.argmax(q.imag)]
        ax.annotate(name, (top.real, top.imag), (-17, top.imag + 1.5), va="center", arrowprops=dict(arrowstyle="->", color=INK))
    ax.axhline(0, color=GRAY, lw=0.8)
    ax.axvline(0, color=INK, lw=1.2)
    ax.text(4, -17.5, "unstable", ha="center", fontweight="bold", bbox=dict(fc="white", ec="none", pad=2))
    ax.text(-31, 1.6, "poles start at each ×")
    ax.set(xlabel="real part (1/s)", ylabel="imaginary part (rad/s)", xlim=(-42, 8), ylim=(-20, 20))
    save(fig, "root_locus")


def bode():
    K, tau, d = 2.22, 0.18, 0.03
    w = np.logspace(0, 2.3, 3000)
    s = 1j * w
    L = (1 + 5.6 / s) * K / (tau * s + 1) * np.exp(-d * s)
    g, ph = 20 * np.log10(abs(L)), np.degrees(np.unwrap(np.angle(L)))
    c, p = np.argmax(g < 0), np.argmax(ph < -180)
    fig, (a, b) = plt.subplots(2, 1, figsize=(6.5, 5), sharex=True)
    a.semilogx(w, g, color=BLUE)
    a.axhline(0, color=GRAY, lw=1)
    a.annotate("", (w[p], 0), (w[p], g[p]), arrowprops=dict(arrowstyle="<->", color=ORANGE, lw=2))
    a.text(w[p] * 1.08, g[p] / 2 + 1, f"gain margin\n{-g[p]:.1f} dB", va="center")
    a.text(w[c] * 1.05, 5, f"crossover {w[c]:.1f} rad/s")
    a.set(ylabel="loop gain (dB)", ylim=(-26, 24))
    b.semilogx(w, ph, color=BLUE)
    b.axhline(-180, color=GRAY, lw=1)
    b.text(1.05, -176, "−180°", va="bottom", color=GRAY)
    b.annotate("", (w[c], -180), (w[c], ph[c]), arrowprops=dict(arrowstyle="<->", color=ORANGE, lw=2))
    b.text(w[c] * 0.93, -150, f"phase margin\n{180 + ph[c]:.0f}°", ha="right", va="center")
    for ax in (a, b):
        ax.axvline(w[c], color=INK, ls=":", lw=1.2)
        ax.axvline(w[p], color=INK, ls="--", lw=1)
    b.set(xlabel="frequency (rad/s)", ylabel="loop phase (degrees)", ylim=(-300, -70), xlim=(1, 200))
    save(fig, "bode")


def profile():
    t = np.linspace(-0.2, 5.2, 1500)
    data = np.array([trapezoid(x, 2, 0.6, 0.4) for x in t]).T
    fig, axes = plt.subplots(3, 1, figsize=(6.5, 4.6), sharex=True)
    for a, y, c, lab in zip(axes, data, (BLUE, ORANGE, INK), ("position (m)", "speed (m/s)", "accel. (m/s²)")):
        a.plot(t, y, color=c)
        a.set_ylabel(lab)
        a.axhline(0, color=LIGHT, lw=0.8, zorder=0)
        for x in (0, 1.5, 3.333, 4.833):
            a.axvline(x, color=GRAY, ls=":", lw=1)
    for x, s in ((0.75, "speed up"), (2.42, "cruise"), (4.08, "slow down")):
        axes[1].text(x, 0.08, s, ha="center")
    axes[2].set(xlabel="time (s)", xlim=(-0.2, 5.2))
    fig.align_ylabels()
    save(fig, "profile")


def kalman():
    rng = np.random.default_rng(3)
    dt, n, ss, sa = 0.05, 400, 0.05, 1.0
    t = np.arange(n) * dt
    tv = 0.6 * np.sin(0.6 * t)
    tx = np.cumsum(tv) * dt
    z = tx + rng.normal(0, ss, n)
    F, G = np.array([[1, dt], [0, 1]]), np.array([dt**2 / 2, dt])
    H, x, P, est = np.array([[1.0, 0]]), np.zeros(2), np.eye(2), []
    for k in range(n):
        x, P = F @ x, F @ P @ F.T + np.outer(G, G) * sa**2
        Kg = P @ H.T / (H @ P @ H.T + ss**2)
        x, P = x + Kg @ (z[k] - H @ x), (np.eye(2) - Kg @ H) @ P
        est.append(x)
    est = np.array(est)
    fig, (a, b) = plt.subplots(2, 1, figsize=(6.5, 4.8), sharex=True)
    a.plot(t, z, ".", color=GRAY, ms=3.5, label="measured position", alpha=0.8)
    a.plot(t, est[:, 0], color=BLUE, label="Kalman estimate", lw=1.8)
    a.plot(t, tx, color=INK, ls="--", lw=1.3, label="truth")
    a.set(ylabel="position (m)", ylim=(-0.2, 2.9))
    a.legend(frameon=False, ncol=3, loc="upper center", fontsize=9.5)
    b.plot(t, np.gradient(z, dt), color=LIGHT, lw=0.9, label="differencing")
    b.plot(t, est[:, 1], color=BLUE, lw=1.8, label="Kalman estimate")
    b.plot(t, tv, color=INK, ls="--", lw=1.3, label="truth")
    b.set(ylabel="speed (m/s)", xlabel="time (s)", ylim=(-2.4, 3.2), xlim=(0, 20))
    b.legend(frameon=False, ncol=3, loc="upper center", fontsize=9.5)
    save(fig, "kalman")


def odometry():
    fig, ax = plt.subplots(figsize=(5.2, 4.6))
    r, b, side = 0.05, 0.36, 4.0
    legs = [(side / r, side / r), (-(math.pi / 2) * b / 2 / r, (math.pi / 2) * b / 2 / r)] * 4
    x = y = th = 0.0
    path = [(0, 0)]
    for l, rr in legs:
        for _ in range(100):
            dl, dr = l / 100 * 0.05015, rr / 100 * 0.04985
            d, dth = (dl + dr) / 2, (dr - dl) / 0.3636
            x, y, th = x + d * math.cos(th + dth / 2), y + d * math.sin(th + dth / 2), th + dth
            path.append((x, y))
    p = np.array(path)
    ax.plot([0, 4, 4, 0, 0], [0, 0, 4, 4, 0], color=ORANGE, ls="--", label="where it thinks it went")
    ax.plot(p[:, 0], p[:, 1], color=BLUE, label="where it really went")
    ax.plot(0, 0, "o", color=INK, ms=8)
    ax.plot(*p[-1], "X", color=INK, ms=10)
    ax.annotate(f"misses by {math.hypot(*p[-1]):.2f} m", ((p[-1] / 2)[0], (p[-1] / 2)[1]), (0.75, 1.5),
                arrowprops=dict(arrowstyle="->", color=INK))
    ax.plot([0, p[-1, 0]], [0, p[-1, 1]], color=INK, lw=1.2, ls=":")
    ax.text(0.1, -0.35, "start", ha="center")
    ax.set(xlabel="x (m)", ylabel="y (m)", aspect="equal", xlim=(-1, 4.7), ylim=(-0.8, 5.2))
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, ncol=1)
    save(fig, "odometry")


def arm():
    L1, L2 = 0.4, 0.3
    fig, (a, b) = plt.subplots(1, 2, figsize=(7, 3.5), width_ratios=[1.35, 1])
    for x, c, ls in ((0.4, BLUE, "-"), (0.58, ORANGE, "--"), (0.695, INK, "-.")):
        q2 = math.acos((x * x - L1**2 - L2**2) / (2 * L1 * L2))
        q1 = -math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        q1, q2 = -q1, -q2
        e = (L1 * math.cos(q1), L1 * math.sin(q1))
        a.plot([0, e[0], x], [0, e[1], 0], color=c, ls=ls, marker="o", ms=5, lw=2.5)
        s12, c12 = math.sin(q1 + q2), math.cos(q1 + q2)
        J = np.array([[-L1 * math.sin(q1) - L2 * s12, -L2 * s12], [L1 * math.cos(q1) + L2 * c12, L2 * c12]])
        U, S, _ = np.linalg.svd(J)
        a.add_patch(Ellipse((x, 0), 0.4 * S[0], 0.4 * S[1], angle=math.degrees(math.atan2(U[1, 0], U[0, 0])), fc="none", ec=c, ls=ls, lw=1.5))
    a.text(0.0, -0.06, "shoulder", ha="center", va="top")
    a.text(0.4, -0.235, "ellipse = how fast the hand\ncan move in each direction", ha="center", fontsize=9.5)
    a.set(xlabel="x (m)", ylabel="y (m)", aspect="equal", xlim=(-0.1, 0.8), ylim=(-0.27, 0.42))
    xs = np.linspace(0.3, 0.69995, 1200)
    plain, damp = [], []
    for x in xs:
        q2 = math.acos((x * x - L1**2 - L2**2) / (2 * L1 * L2))
        q1 = -math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        s12, c12 = math.sin(q1 + q2), math.cos(q1 + q2)
        J = np.array([[-L1 * math.sin(q1) - L2 * s12, -L2 * s12], [L1 * math.cos(q1) + L2 * c12, L2 * c12]])
        plain.append(abs(np.linalg.solve(J, [0.1, 0])).max())
        damp.append(abs(J.T @ np.linalg.solve(J @ J.T + 0.0025 * np.eye(2), [0.1, 0])).max())
    b.plot(xs, plain, color=BLUE, label="exact inverse")
    b.plot(xs, damp, color=ORANGE, ls="--", label="damped")
    b.axvline(0.7, color=GRAY, ls=":", lw=1.3)
    b.set(xlabel="reach (m)", ylabel="fastest joint (rad/s)", ylim=(0, 5), xlim=(0.3, 0.72))
    b.legend(frameon=False, loc="upper left")
    fig.tight_layout()
    save(fig, "arm")


def draw_world(ax, world=None, tags=False):
    world = world or World()
    for x0, y0, x1, y1 in world.racks:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#e2e8f0", ec=INK, hatch="////", lw=1.2))
    ax.add_patch(Rectangle((0, 0), 12, 8, fc="none", ec=INK, lw=2))
    if tags:
        ax.plot(*world.tags.T, "s", color="white", mec=INK, ms=6, mew=1.5, clip_on=False, zorder=5, label="wall tag")
    ax.set(xlim=(-0.2, 12.2), ylim=(-0.2, 8.2), aspect="equal", xlabel="x (m)", ylabel="y (m)")
    for s in ax.spines.values():
        s.set_visible(False)


def occupancy():
    world, cell, lo, rng = World(), 0.1, np.zeros((120, 80)), np.random.default_rng(0)
    spots = ((1, .8), (1, 3.2), (3, 3.2), (5, 3.2), (7, 3.4), (7, 5.7), (10, 5.8), (10, 2), (7, .8), (4, .8), (4, 5.6))
    for x, y in spots:
        for k in range(180):
            a = 2 * math.pi * k / 180
            r = world.ray(x, y, a, 6.0)
            hit = r < 6
            r += rng.normal(0, 0.02)
            for d in np.arange(0, r - cell / 2, cell / 2):
                i, j = int((x + d * math.cos(a)) / cell), int((y + d * math.sin(a)) / cell)
                if 0 <= i < 120 and 0 <= j < 80:
                    lo[i, j] -= 0.2
            i, j = int((x + r * math.cos(a)) / cell), int((y + r * math.sin(a)) / cell)
            if hit and 0 <= i < 120 and 0 <= j < 80:
                lo[i, j] += 2.5
    p = 1 / (1 + np.exp(-np.clip(lo, -8, 8)))
    fig, ax = plt.subplots(figsize=(6.5, 4.4))
    im = ax.imshow(p.T, origin="lower", extent=(0, 12, 0, 8), cmap="gray_r", vmin=0, vmax=1, interpolation="nearest")
    ax.plot(*zip(*spots), "+", color=BLUE, ms=11, mew=2.5)
    ax.set(xlabel="x (m)", ylabel="y (m)")
    fig.colorbar(im, ax=ax, shrink=0.75, label="chance occupied", ticks=[0, 0.5, 1])
    save(fig, "occupancy")


def planning():
    world = World()
    fig, axes = plt.subplots(1, 2, figsize=(7.6, 3.1), sharey=True)
    _, blocked = make_grid(world, 0.38)
    path, _ = plan_path(world, (1.0, 0.8), PACKING)
    # which cells does A* expand? rerun it and record
    import heapq
    s, g = (10, 8), (96, 70)
    h = lambda c: max(abs(c[0]-g[0]), abs(c[1]-g[1])) + 0.41421 * min(abs(c[0]-g[0]), abs(c[1]-g[1]))
    best, done, heap = {s: 0}, set(), [(h(s), s)]
    while heap:
        _, c = heapq.heappop(heap)
        if c in done:
            continue
        done.add(c)
        if c == g:
            break
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                if (dx or dy) and 0 <= n[0] < 120 and 0 <= n[1] < 80 and not (blocked[n] or blocked[n[0], c[1]] or blocked[c[0], n[1]]):
                    cost = best[c] + math.hypot(dx, dy)
                    if cost < best.get(n, 1e9):
                        best[n] = cost
                        heapq.heappush(heap, (cost + h(n), n))
    d = np.array(list(done)) * 0.1 + 0.05
    axes[0].plot(d[:, 0], d[:, 1], "s", color="#bfdbfe", ms=1.6, zorder=0)
    axes[0].plot(*zip(*path), color=BLUE, lw=2.6)
    tree, nodes, parent = rrt(world, (1.0, 0.8), PACKING, 0.38, seed=2)
    for i, k in enumerate(parent):
        if k is not None:
            axes[1].plot(*zip(nodes[k], nodes[i]), color=GRAY, lw=0.7)
    axes[1].plot(*zip(*tree), color=ORANGE, lw=2.6)
    for ax, name in zip(axes, ("A* (cells searched are shaded)", "RRT (one random tree)")):
        draw_world(ax)
        ax.plot(1.0, 0.8, "o", color=INK, ms=7)
        ax.plot(*PACKING, "*", color=INK, ms=13)
        ax.set_title(name, fontsize=10.5)
    axes[1].set_ylabel("")
    fig.tight_layout()
    save(fig, "planning")


def pursuit():
    fig, ax = plt.subplots(figsize=(6, 3.5))
    xs = np.linspace(-0.5, 6, 200)
    path = lambda x: 0.9 + 0.09 * x**1.6 if x > 0 else 0.9
    ax.plot(xs, [path(x) for x in xs], color=GRAY, lw=2.5)
    ax.text(5.3, 1.75, "path", color=INK)
    gx = 3.9
    gy = path(gx)
    L = math.hypot(gx, gy)
    ax.plot([0, gx], [0, gy], color=INK, lw=1.3, ls=":")
    ax.text(1.75, 1.03, "L", fontsize=14, fontstyle="italic", ha="center")
    R = L * L / (2 * gy)
    a = np.linspace(0, math.asin(gx / R), 100)
    ax.plot(R * np.sin(a), R - R * np.cos(a), color=BLUE, ls="--", lw=2.4)
    ax.text(2.75, 0.45, "arc to drive", color=INK)
    ax.plot(gx, gy, "D", color=ORANGE, ms=9, zorder=5)
    ax.text(gx - 0.05, gy + 0.2, "the carrot", ha="center")
    ax.annotate("", (5.2, 0), (0, 0), arrowprops=dict(arrowstyle="->", color=INK, lw=1.5))
    ax.text(5.25, 0, "heading", va="center")
    ax.annotate("", (gx, gy - 0.12), (gx, 0), arrowprops=dict(arrowstyle="<->", color=ORANGE, lw=1.8))
    ax.text(gx + 0.12, 0.75, "y", fontsize=14, fontstyle="italic")
    ax.add_patch(Rectangle((-0.35, -0.22), 0.6, 0.44, fc="white", ec=INK, lw=2, zorder=4))
    ax.text(-0.05, -0.5, "robot", ha="center")
    ax.set(xlim=(-0.6, 6.2), ylim=(-0.65, 2.7), aspect="equal")
    ax.axis("off")
    save(fig, "pursuit")


def localization(run):
    t = np.array(run.log["t"])
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    ax.semilogy(t, np.maximum(run.errors("odo") * 100, 0.05), color=ORANGE, ls="--", label="wheel odometry error")
    ax.semilogy(t, np.maximum(run.errors() * 100, 0.05), color=BLUE, lw=1.5, label="EKF error")
    ax.semilogy(t, 245 * np.array(run.log["sigma"]), color=INK, ls=":", lw=1.6, label="EKF's own 95% bound")
    ax.axvspan(6.8, 9.6, ymax=0.83, fc="none", ec=LIGHT, hatch="///", lw=0)
    ax.text(8.2, 0.2, "no tags\nin view", ha="center", bbox=dict(fc="white", ec="none", pad=1.5))
    ax.set(xlabel="time (s)", ylabel="position error (cm, log scale)", ylim=(0.1, 900), xlim=(0, 25),
           yticks=[0.1, 1, 10, 100], yticklabels=["0.1", "1", "10", "100"])
    ax.legend(frameon=False, ncol=3, loc="upper center", fontsize=9, columnspacing=1.2, handlelength=1.8)
    save(fig, "localization")


def mission(run, odo):
    fig, ax = plt.subplots(figsize=(7, 5))
    draw_world(ax, tags=True)
    ax.plot(*zip(*run.path), color=GRAY, ls="--", lw=1.6, label="planned route")
    ax.plot(*np.array(run.log["true"])[:, :2].T, color=BLUE, lw=2.4, label="true track, EKF steering")
    o = np.array(odo.log["true"])[:, :2]
    ax.plot(*o.T, color=ORANGE, lw=2.4, ls="-.", label="true track, odometry steering")
    ax.plot(*o[-1], "X", color=ORANGE, mec=INK, ms=12, zorder=6)
    ax.annotate("collision", o[-1], (5.0, 5.45), arrowprops=dict(arrowstyle="->", color=INK), ha="center")
    ax.plot(1, 0.8, "o", color=INK, ms=8)
    ax.text(0.45, 0.28, "dock")
    ax.plot(*PACKING, "*", color=INK, ms=15)
    ax.text(9.75, 7.2, "packing")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 1.13), ncol=2, frameon=False, fontsize=9.5)
    save(fig, "mission")


def failure(run):
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(6.8, 5.9), height_ratios=[1.25, 1])
    draw_world(ax)
    x0, y0, x1, y1, _ = SPILL
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="none", ec=INK, ls=":", lw=1.6))
    ax.text(x0 + 0.08, y0 + 0.12, "wet floor")
    true, est, t = np.array(run.log["true"]), np.array(run.log["ekf"]), np.array(run.log["t"])
    ax.plot(*est[:, :2].T, color=ORANGE, ls="--", lw=2.2, label="where it believes it is")
    ax.plot(*true[:, :2].T, color=BLUE, lw=2.6, label="where it really is")
    ax.add_patch(Circle(true[-1, :2], 0.24, fc="white", ec=BLUE, lw=2, zorder=5))
    ax.plot(*true[-1, :2], "X", color=BLUE, mec=INK, ms=11, zorder=6)
    ax.add_patch(Circle(est[-1, :2], 0.24, fc="none", ec=ORANGE, ls="--", lw=2, zorder=5))
    ax.set(xlim=(0.8, 8.6), ylim=(1.9, 4.9))
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2, frameon=False)
    bx.plot(t, est[:, 0], color=ORANGE, ls="--")
    bx.plot(t, true[:, 0], color=BLUE)
    bx.annotate("", (13, np.interp(13, t, est[:, 0])), (13, np.interp(13, t, true[:, 0])),
                arrowprops=dict(arrowstyle="<->", color=INK, lw=1.5))
    bx.text(12.85, 5.6, "1.5 m apart", ha="right", va="center", bbox=dict(fc="white", ec="none", pad=1))
    bx.text(6.6, 1.55, "wheels start\nslipping", ha="left")
    first = np.argmax(np.diff(np.array(run.log["rejected"])) > 0)
    bx.axvline(t[first], color=GRAY, ls=":", lw=1.5)
    bx.text(t[first] - 0.12, 6.75, "first tag rejected", ha="right", color=INK)
    bx.annotate("", (np.interp(3.0, true[:, 0], t), 3.0), (7.3, 2.3), arrowprops=dict(arrowstyle="->", color=INK))
    bx.set(xlabel="time (s)", ylabel="x along the aisle (m)", xlim=(4, 15), ylim=(1.2, 7.4))
    fig.tight_layout()
    save(fig, "failure")


if __name__ == "__main__":
    for f in (motor_curve, quadrature, pid_terms, windup, tuning, root_locus, bode, profile, kalman,
              odometry, arm, occupancy, planning, pursuit):
        f()
    good = drive()
    localization(good)
    mission(good, drive(use="odo"))
    failure(drive(slick=SPILL))
