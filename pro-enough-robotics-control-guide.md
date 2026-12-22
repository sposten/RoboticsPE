# The "Pro Enough" Guide to Robotics & Control Systems

**By Sam Posten, ProEnough LLC** · [proenough.com](https://proenough.com) · Edition 1.0 (December 2026) · Free under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

Welcome! If you're a student or a young engineer, robots probably look like magic from one side and like a pile of wires from the other. Both views are fair. A robot is where mechanics, electronics, software and math all have to work *at the same time*, and where a mistake doesn't print a stack trace; it drives into a wall.

The good news is that a small set of ideas does most of the work. Measure what happened, compare it with what you wanted, and push in the direction that shrinks the difference. Keep an honest guess of where you are, and an honest number for how wrong that guess might be. Plan a route, follow it, and stop safely when things look strange. Those few sentences cover a line-following toy, a warehouse robot and a good part of a self-driving car.

You don't need to be a control theorist to build things that move well. You need to be **Pro Enough**: able to size a motor on paper, tune a loop without superstition, read a Bode plot without flinching, fuse two bad sensors into one good estimate, and find the real cause when your robot shakes. Where this guide gives you the engineer's version of an idea instead of the full theory, it says so.

Here's the layout. **Part 1** covers what a robot is, how not to get hurt by one, and your lab. **Part 2** is the body: gears, motors, power and sensors. **Part 3** is control: PID done properly, tuning, stability margins, motion profiles and LQR. **Part 4** answers "where am I, and how do I get there?" with Kalman filters, kinematics, maps, planning and path following. **Part 5** is one running project, **Trundle**: a small warehouse robot that we simulate from scratch, measure honestly, and then watch crash, so we can learn why. **Part 6** covers the working world: behavior trees, ROS 2, simulators, learning, drones, testing, and the "my robot shakes, drifts or drives into walls, now what?" playbook. The appendices hold a cheat sheet, a glossary, a reading list and answers to the exercises.

**Prerequisites:** high-school algebra and trigonometry, a little Python, and the idea of a derivative. Matrices appear from Section 17 on; *The "Pro Enough" Guide to Linear Algebra* covers what you need.

**What was and wasn't tested:** every Python example was run for this edition, and the output shown is real output. Nothing here was built in hardware: Trundle exists only in simulation, and its parts list in Section 32 is a plan, not a build report. The ROS 2 and microcontroller snippets are marked with how far each was checked.

*Last updated: December 2026. The control math is decades old and stable. ROS 2 releases, simulator versions, safety standards and anything about robot learning move quickly, so double-check those against the current documentation.*

---

## Part 1: Robots, Safety and Your Lab

<style>p:has(> img:only-child) { break-after: avoid; } .mermaid-figure:has(+ p > em:first-child) { break-after: avoid; }</style>

### 1. What Is a Robot? (And the 90-Second History Lesson)

Ask ten engineers to define "robot" and you'll get eleven answers. Here's a working one: **a robot is a machine that senses its surroundings, decides something, and acts on the physical world, in a loop.** A dishwasher runs a fixed program, so it barely counts. A robot vacuum that notices a chair leg and steers around it does.

The loop is the important part. People often draw it once, as "sense, think, act." In practice a robot is a *stack* of loops, each one running faster than the one above and trusting the one below:

```mermaid
flowchart TD
    M["Mission: 'take this tote to packing' (about once a minute)"] --> P["Planner: choose a route (about once a second)"]
    P --> F["Path follower: steer toward the route (20 times a second)"]
    F --> W["Wheel speed loop (100 to 1,000 times a second)"]
    W --> C["Motor current loop (10,000+ times a second)"]
    C --> B["Motors, wheels, floor"]
    B -- "encoders, gyro, camera" --> E["Estimator: where am I?"]
    E --> P
    E --> F
    B -- "encoder counts" --> W
```

Think of a restaurant. The owner decides the menu for the season, the head chef runs tonight's service, and the line cook watches one pan. Nobody asks the owner whether to flip the egg. When a robot misbehaves, your first job is always to find *which loop* is unhappy, and this picture will come back in every part of the guide.

#### The 90-Second Origin Story

1. **1788: feedback spins up.** James Watt adapted the centrifugal governor to steam engines: spinning balls rise as the engine speeds up and close the steam valve. It's a feedback controller with no electronics at all. In 1868 James Clerk Maxwell published "On Governors," which analyzed why some of them oscillate. That's stability theory being born from an annoying machine.
2. **1920: the word.** Karel Čapek's play *R.U.R.* introduced "robot," from a Czech word for forced labor. His robots were artificial workers and the play ends badly, so the genre's anxieties are as old as its name.
3. **1922–1942: PID.** Nicolas Minorsky analyzed automatic ship steering with proportional, integral and derivative terms in 1922. In 1942 Ziegler and Nichols published simple tuning recipes, and process plants have used their descendants ever since.
4. **1961: the factory.** Unimate, from a patent George Devol filed in 1954 and a company Joseph Engelberger built around it, started work at a General Motors plant in New Jersey, unloading hot metal from a die-casting machine: exactly the job no human wants.
5. **1960–1972: estimation and thinking.** Rudolf Kálmán published his filter in 1960, and Apollo used the idea to navigate. At SRI, a wobbly wheeled robot called Shakey combined vision, maps and planning, and the A* search algorithm (1968) came out of that project.
6. **2000s: out of the cage.** Robot vacuums sold by the million, autonomous cars crossed the Mojave desert in the 2005 DARPA Grand Challenge, and the Robot Operating System (ROS) appeared in 2007, so labs could stop rewriting the same plumbing.
7. **Now:** cheap brushless motors, cheap lidar and capable small computers put warehouse robots, drones and legged machines within reach of small teams, and learned policies are taking on jobs that hand-written rules never handled well. The loops underneath are still the ones from item 3.

#### The Families You'll Meet

| Family | Examples | Hardest part |
| :--- | :--- | :--- |
| **Mobile robots** | Vacuums, warehouse carriers, rovers | Knowing where they are |
| **Manipulators (arms)** | Welding arms, pick-and-place, surgical arms | Reaching precisely without hitting anything |
| **Flying robots** | Quadcopters, fixed-wing drones | They fall down if the software pauses |
| **Legged robots** | Quadrupeds, humanoids | Balance and contact |
| **Hidden robots** | 3D printers, CNC machines, camera gimbals | Precise, repeatable motion |

If you've used a 3D printer you've already owned a robot with three axes and excellent manners.

> **Try It Yourself (5 mins):** Pick three machines near you (an elevator, a car's cruise control, a washing machine, an automatic door). For each one, name what it senses, what it decides and what it moves. Which one has *no* feedback on the thing it's trying to control?

### 2. Safety First: Things That Move Can Hurt You

This section comes before anything with a motor in it because robots are unusual among hobby and lab projects: the software can hurt someone. A typo in a web page looks bad. A typo in a motor command breaks a finger.

#### Where the Injuries Come From

- **Pinch, crush and entanglement.** Gears, belts, closing grippers and the gap between an arm and a table. Small gearmotors are worse than they look, because the gearbox multiplies torque. Tie back hair, take off lanyards and rings, and avoid loose gloves around rotating parts.
- **Impact.** Kinetic energy is $\tfrac12mv^2$. A 12 kg robot at 0.6 m/s carries about 2 J, a bump. A 500 kg one at 1.5 m/s carries about 560 J, a broken leg.
- **Unexpected motion.** The classic: you're reaching into the machine, the program restarts, and all the motors jump to "zero." Workplace studies summarized by the US safety agency OSHA found that many robot accidents happen during programming, testing, setup and maintenance rather than normal running. That is, during exactly the activities *you* are doing.
- **Stored energy.** Springs, raised arms, compressed air and charged capacitors all keep working after you pull the plug. A raised arm with its power cut falls.
- **Batteries.** A lithium pack can dump hundreds of amps into a dropped wrench, and a damaged one can burn violently.
- **Mains voltage.** Keep it out of your robot. Buy certified power supplies and chargers, and do your work on the low-voltage side. The Pro Enough guides to Electronics Fundamentals and to Embedded Electronics cover this in their early safety sections.

#### House Rules for Your Bench

1. **Wheels up.** First power-on of any new code happens with the robot on a block, wheels off the ground and nothing in the gripper.
2. **Limit it in software *and* in hardware.** Cap the voltage or current while testing. A current-limited bench supply is a wonderful safety device.
3. **Watchdog the motors.** If the motor controller hasn't heard a fresh command in, say, 200 ms, it stops. Crashed programs shouldn't drive.
4. **Hand on the stop.** Someone holds the stop button during every test, and that person isn't also typing.
5. **Power off before reaching in,** and wait for things to stop. For anything bigger than a toy, disconnect the battery too. In workplaces, the formal version of this is *lockout/tagout*.
6. **Eye protection** whenever something could snap, spin off or spark.

#### Lithium Batteries Without Drama

Lithium-polymer (LiPo) and lithium-ion cells are full at 4.2 V, and are damaged by going much below about 3 V under load. Charge them with a charger made for that chemistry and cell count, using the balance lead, at the rate the maker allows (often "1C": 5 A for a 5 Ah pack). Charge on a nonflammable surface, stay in the room, and never charge a puffy, dented or punctured pack; take it to a battery-recycling drop-off. Store them around half charged. If you fly with one in the US, spare lithium batteries go in carry-on baggage with their terminals protected, and packs above 100 Wh need the airline's approval.

For ground robots where weight matters less, **lithium iron phosphate (LiFePO4)** packs with a built-in protection board are a calmer choice. They're heavier for the same energy and more tolerant of abuse. Every pack needs a **fuse near its positive terminal**, whatever the chemistry.

#### The Emergency Stop, Done Right

An **e-stop** is the big red mushroom button. (Don't rely on the red: it's also the largest button, it sits on a contrasting plate and it latches down when pressed.) What makes it an e-stop isn't the button but the wiring:

- It cuts **motor power**, directly or through a relay or contactor. It doesn't politely ask your software to stop.
- It's wired **normally closed**, so a broken wire or loose connector also stops the robot. Failing safe is the whole point.
- Your computer and sensors stay powered, so you keep the logs that explain what happened.
- Releasing it doesn't restart motion. Somebody has to press a separate start control.

The international machine-electrical standard IEC 60204-1 describes stop categories you'll hear mentioned: **category 0** removes power at once, **category 1** brakes under control and *then* removes power, and **category 2** stops but keeps power on. An emergency stop has to be 0 or 1. A heavy robot at speed often needs category 1, because cutting power may just let it coast.

#### How Far Does It Take to Stop?

Stopping distance is what your robot covers while it's still thinking, plus what it covers while braking:

$$
d = v\,t_\text{react} + \frac{v^2}{2a}.
$$

At 0.6 m/s, with 0.15 s of total delay (sensing, computing, motor response) and braking at 0.8 m/s², that's $0.09 + 0.225 = 0.315$ m. Double the speed and the braking part quadruples. If your sensor sees obstacles only 30 cm ahead, you've just learned your speed limit.

#### The Standards, in General Terms

You don't need these for a hobby rover, but you should know the names before you work near industrial robots. This is orientation, not compliance advice; the standards themselves are what count, and a qualified safety person should sign off on anything used around people at work.

| Standard | Covers |
| :--- | :--- |
| **ISO 10218-1 and -2 (2025 editions)** | Industrial robots, and the applications and cells they're built into. Adopted in the US as **ANSI/A3 R15.06-2025** |
| **ISO/TS 15066 (2016)** | People and robots sharing a workspace, including contact limits. The 2025 updates pulled much of this content into the main standard |
| **ISO 3691-4 (2023)** | Driverless industrial trucks: automated guided vehicles and autonomous mobile robots in warehouses. A revision was in progress in 2026 |
| **ISO 13482 (2014)** | Service robots around the public. A second edition was in its final stages in late 2026 |
| **ISO 13849-1, ISO 13850** | How reliable a safety function has to be, and what an emergency stop has to do |
| **ISO 12100** | How to do a risk assessment for any machine |

Two points worth taking from them. First, newer documents talk about a *collaborative application* rather than a "collaborative robot," because a gentle arm holding a knife isn't gentle. Second, OSHA says it has no standard specific to robots; general rules such as lockout/tagout and machine guarding apply, and the consensus standards above guide the details.

**Risk assessment** is the habit underneath all of it. List what could go wrong, how bad it would be, how likely it is, and what you'll do about it, in this order: design the hazard out, then guard it, then warn about it. A sticker is the last resort.

> [!WARNING]
> The e-stops, "protective stop" code and speed limits in this guide are good engineering habits for small, low-energy projects. They are **not** certified safety functions. Ordinary microcontroller code must never be the only thing between a person and a machine that can injure them.

> **Try It Yourself (10 mins):** (a) A robot moves at 1.2 m/s, has 0.2 s of total delay, and brakes at 1.0 m/s². How far does it travel before stopping? (b) Its bumper sensor sees 0.8 m ahead. What is the highest safe speed with the same delay and braking? (c) Write a five-line risk assessment for a desktop robot arm with a gripper.

### 3. Your Lab: Python, Frames and Conventions

You can learn most of robotics on a laptop, and you should start there: simulated robots don't break, and they'll run the same failure a hundred times while you work out why.

#### Software

Everything in this guide uses Python 3 with NumPy, plus SciPy and matplotlib in a few places. The easiest way to run it is [`uv`](https://docs.astral.sh/uv/), which fetches libraries on demand:

```bash
uv run --no-project --with numpy --with scipy --with matplotlib python my_script.py
```

The complete Trundle simulator from Part 5 is in the guide's repository, in the `code/` folder. Examples that say `from robot import ...` or `from controllers import ...` run from inside that folder.

#### Hardware, When You're Ready

A sensible first robot is a two-wheeled kit with **gearmotors that have encoders**, a motor driver board, a microcontroller, a battery with protection, and a caster. Expect to pay very roughly \$60 to \$150; check current prices. The one feature worth insisting on is the encoders. Without them you can't measure wheel speed, and half of this guide becomes guesswork. *The "Pro Enough" Guide to Embedded Electronics: ESP32, Raspberry Pi & Arduino* covers the boards and buses, so we'll concentrate on what the code does with them.

#### Conventions That Prevent Lost Weekends

Most robot bugs that look like physics are really bookkeeping. Pick conventions once, write them on the wall, and use them everywhere:

- **SI units inside the code.** Meters, seconds, kilograms, radians. Convert to degrees and centimeters only when printing.
- **Robot frame: X forward, Y left, Z up.** This is the usual robotics convention (ROS uses it as well), and it means **positive rotation is counterclockwise** seen from above: a left turn is positive.
- **World frame:** fixed to the building. X and Y on the floor, heading $\theta = 0$ along X.
- **Timestamps on every measurement,** taken when it was *measured*, not when it arrived.

A robot's **pose** is its position plus orientation: $(x, y, \theta)$ on a floor. Moving a point from the robot's frame to the world's takes one rotation and one shift:

$$
\begin{pmatrix} x_w \\ y_w \end{pmatrix} =
\begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix}
\begin{pmatrix} x_r \\ y_r \end{pmatrix} +
\begin{pmatrix} x \\ y \end{pmatrix}.
$$

If the camera sees a box 2 m ahead and 0.5 m to the left, and the robot is at $(3, 1)$ facing $90°$ (along world Y), the box is at $(3 - 0.5,\ 1 + 2) = (2.5,\ 3)$. Sketch it once and the signs will stick. *The "Pro Enough" Guide to 3D Math & Transformations* does this properly in three dimensions, quaternions included.

#### The Angle-Wrap Bug

Everyone writes this bug once. The robot's heading is $179°$ and you want $-179°$. Those are two degrees apart, but subtraction says $-358°$, and your robot does a full pirouette. The fix is to wrap every angle *difference*:

```python
import math

def wrap(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))

target, heading = math.radians(-179), math.radians(179)
print(f"naive error:   {math.degrees(target - heading):7.1f} degrees")
print(f"wrapped error: {math.degrees(wrap(target - heading)):7.1f} degrees")
```

```text
@@
```

> [!TIP]
> **Name variables with their frame and unit.** `tag_x_world_m` is ugly, and it has saved more robots than any clever algorithm.

> **Try It Yourself (8 mins):** (a) A robot at $(2, 2)$ faces $180°$. Its lidar reports an obstacle 1 m ahead and 0.3 m to the *right*. Where is the obstacle in world coordinates? (b) Average the headings $350°$ and $10°$ by adding and halving. What do you get, what should you get, and how could sines and cosines fix it?
