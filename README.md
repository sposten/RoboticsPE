# RoboticsPE — The "Pro Enough" Guide to Robotics & Control Systems

A friendly, zero-gatekeeping guide to making things move on purpose: motors, sensors, PID, stability margins, Kalman filters, planning and path following, with one simulated warehouse robot that works, then crashes, and shows you why.

## Files in This Repository

- **[`pro-enough-robotics-control-guide.md`](pro-enough-robotics-control-guide.md)** — Full Markdown source (with Mermaid diagrams, tables, runnable code, and exercises).
- **[`pro-enough-robotics-control-guide.html`](pro-enough-robotics-control-guide.html)** — Standalone, offline, print-ready HTML handout.
- **[`pro-enough-robotics-control-guide.pdf`](pro-enough-robotics-control-guide.pdf)** — Ready-to-share PDF version.
- **[`code/`](code/)** — The complete Trundle simulator (robot, controllers, EKF, planner, mission), its tests, and a C++ wheel PID in `code/firmware/`.
- **[`figures/`](figures/)** — SVG figures and `make_figures.py`, the script that regenerates them.

## What's Inside

1. **Part 1: Robots, Safety and Your Lab** — What a robot is (and a 90-second history), safety, e-stops and stopping distance, the standards in general terms, Python setup, frames and the angle-wrap bug.
2. **Part 2: The Body: Gears, Motors, Power and Senses** — Mechanisms, sizing a motor from scratch, actuators, drivers, batteries and wiring, encoders, IMUs, rangefinders and cameras.
3. **Part 3: Control: Making It Do What You Said** — PID, system identification, windup and filters, tuning, root locus, Bode plots and margins, cascades and motion profiles, state space, LQR and observers.
4. **Part 4: Where Am I, and How Do I Get There?** — Kalman and extended Kalman filters, wheel odometry, arms, Jacobians and singularities, maps and SLAM, A* and RRT, pure pursuit.
5. **Part 5: Project Trundle** — A warehouse robot simulated from motor equations up: wheel loops, localization, planning, a measured mission, a run that fails and the fixes, and a parts and wiring plan (not a build report).
6. **Part 6: The Real World** — Behavior trees, ROS 2, simulators, vision and learning, drones and legs in outline, testing and logging, and the "shakes, drifts or drives into walls" playbook.
7. **Appendix A:** The "Pro Enough" Robotics & Control Cheat Sheet.
8. **Appendix B:** A–Z Glossary.
9. **Appendix C:** Where to Learn More.
10. **Appendix D:** Answers to the Exercises.

## Run the Code

```bash
cd code
uv run --no-project --with numpy python mission.py
uv run --no-project --with numpy --with pytest pytest test_trundle.py
```

## Build

```bash
~/Claude/pe-guides-kit/.venv/bin/python ~/Claude/pe-guides-kit/build_guide.py pro-enough-robotics-control-guide.md
```

Regenerate the figures with `uv run --no-project --with numpy --with matplotlib --with scipy python figures/make_figures.py`.

## Read It Online

The latest edition of every guide in the series is at **[proenough.com/guides](https://proenough.com/guides/)**.

## Suggest a Change

Corrections and improvements are welcome. [Open an issue](../../issues/new/choose) to flag a mistake, or send a pull request that edits `pro-enough-robotics-control-guide.md` (the HTML and PDF are rebuilt after merging). See [`CONTRIBUTING.md`](CONTRIBUTING.md) for the details.

## License

© 2026 Sam Posten, ProEnough LLC. Licensed under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) (see [`LICENSE`](LICENSE)). You're free to read, print, share, and adapt it, including for classes and workshops, as long as you credit "Sam Posten, ProEnough LLC (proenough.com)" and share adapted versions under the same license.
