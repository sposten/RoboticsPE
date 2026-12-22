"""Repeat every mission with many noise seeds, because one good run proves nothing.

Run:  uv run --no-project --with numpy python experiments.py
"""
from collections import Counter
import numpy as np
from mission import RUNS, drive, goal_miss

SEEDS = range(30)
for name, options in RUNS.items():
    runs = [drive(seed=s, **options) for s in SEEDS]
    which = options.get("use", "ekf")
    ok = [r for r in runs if r.outcome == "arrived"]
    worst = max(r.errors(which).max() for r in runs) * 100
    miss = f"{np.median([goal_miss(r) for r in ok]) * 100:4.1f} cm" if ok else "   --  "
    counts = ", ".join(f"{k} {n}" for k, n in Counter(r.outcome for r in runs).items())
    print(f"{name:18} {counts:30} median miss {miss}  worst error {worst:5.1f} cm")
