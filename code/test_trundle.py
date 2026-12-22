"""Run:  uv run --no-project --with numpy --with pytest python -m pytest -q test_trundle.py"""
import math
import pathlib
import shutil
import subprocess
import numpy as np
import pytest
from controllers import PID, trapezoid
from estimate import EKF
from mission import RUNS, SPILL, drive, goal_miss
from plan import astar, make_grid, plan_path, segment_clear
from robot import NOMINAL, Robot, World, wrap


def test_wrap():
    assert abs(math.degrees(wrap(math.radians(-358))) - 2) < 1e-9


def test_motor_matches_hand_model():
    bot = Robot((1, 1, 0))
    speeds = []
    for _ in range(2000):
        bot.step(np.array([6.0, 6.0]), 0.001)
        speeds.append(bot.v / NOMINAL.wheel_r)
    assert 12.3 < speeds[-1] < 13.33                        # K V = 13.33, minus rolling resistance
    t63 = np.argmax(np.array(speeds) > 0.632 * speeds[-1]) * 0.001
    assert abs(t63 - 0.18) < 0.02


def test_pid_never_exceeds_limit_and_does_not_wind_up():
    pid = PID(1.0, 5.6, dt=0.01, limit=12.0)
    for _ in range(1000):
        assert abs(pid.update(30.0, 26.0)) <= 12.0
    assert pid.integral <= 12.0


@pytest.mark.parametrize("d", [0.3, 0.9, 2.0])
def test_trapezoid_is_consistent(d):
    t = np.arange(0, 6, 0.001)
    p, v, a = np.array([trapezoid(x, d, 0.6, 0.4) for x in t]).T
    assert abs(p[-1] - d) < 1e-9 and v.max() <= 0.6 + 1e-9 and abs(a).max() <= 0.4 + 1e-9
    assert np.abs(np.gradient(p, t) - v).max() < 2e-3


def test_ekf_jacobians_numerically():
    ekf = EKF((2.0, 1.0, 0.4))
    ekf.x[3] = 0.02
    ds, gyro, dt, h = 0.05, 0.3, 0.1, 1e-6

    def f(state):
        e = EKF((0, 0, 0))
        e.x = state.copy()
        e.predict(ds, gyro, dt)
        return e.x
    numeric = np.column_stack([(f(ekf.x + h * np.eye(4)[i]) - f(ekf.x - h * np.eye(4)[i])) / (2 * h)
                               for i in range(4)])
    # recover F from how predict() moves the covariance (process noise is tiny here)
    before = ekf.P.copy()
    ekf.slip_noise = 0.0
    ekf.predict(ds, gyro, dt)
    assert np.allclose(ekf.P, numeric @ before @ numeric.T, atol=2e-6)


def test_astar_matches_dijkstra_and_expands_less():
    _, blocked = make_grid(World(), 0.38)
    a, n_a = astar(blocked, (10, 8), (96, 70))
    d, n_d = astar(blocked, (10, 8), (96, 70), heuristic=False)
    length = lambda c: sum(math.dist(p, q) for p, q in zip(c, c[1:]))
    assert abs(length(a) - length(d)) < 1e-9 and n_a < n_d


def test_planned_path_is_clear():
    path, _ = plan_path(World(), (1.0, 0.8), (9.6, 7.0))
    assert all(segment_clear(World(), p, q, 0.38) for p, q in zip(path, path[1:]))


def test_missions():
    assert drive(use="odo").outcome == "COLLISION"
    good = drive()
    assert good.outcome == "arrived" and goal_miss(good) < 0.05 and good.errors().max() < 0.10
    assert drive(slick=SPILL).outcome == "COLLISION"
    assert drive(**RUNS["+ stop field"]).outcome == "protective stop"
    assert drive(**RUNS["+ filter recovery"]).outcome == "arrived"


@pytest.mark.skipif(not shutil.which("clang++"), reason="needs clang++")
def test_cpp_pid_matches_python(tmp_path):
    here = pathlib.Path(__file__).parent / "firmware"
    exe = tmp_path / "t"
    subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    str(here / "test_wheel_pid.cpp"), "-o", str(exe)], check=True)
    cpp = [float(x) for x in subprocess.run([str(exe)], capture_output=True, text=True).stdout.split()]
    pid = PID(1.0, 5.6, 0.02, dt=0.01, limit=12.0, tau_d=0.02)
    py = [pid.update(30.0 if k < 200 else 10.0, 15 * (1 - math.exp(-k / 40)) + math.sin(k * 0.3),
                     0.1 * (30.0 if k < 200 else 10.0)) for k in range(400)]
    assert np.allclose(cpp, py, atol=2e-3)
