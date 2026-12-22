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
    print(f"{name:20} {dict(Counter(r.outcome for r in runs))}  median goal miss {miss}  "
          f"worst estimate error {worst:5.1f} cm")
