# The "Pro Enough" Guide to Robotics & Control Systems

**By Sam Posten, ProEnough LLC** · [proenough.com](https://proenough.com) · Edition 1.0 (December 2026) · Free under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

Welcome! If you're a student or a young engineer, robots probably look like magic from one side and like a pile of wires from the other. Both views are fair. A robot is where mechanics, electronics, software and math all have to work *at the same time*, and where a mistake doesn't print a stack trace; it drives into a wall.

The good news is that a small set of ideas does most of the work. Measure what happened, compare it with what you wanted, and push in the direction that shrinks the difference. Keep an honest guess of where you are, and an honest number for how wrong that guess might be. Plan a route, follow it, and stop safely when things look strange. Those few sentences cover a line-following toy, a warehouse robot and a good part of a self-driving car.

You don't need to be a control theorist to build things that move well. You need to be **Pro Enough**: able to size a motor on paper, tune a loop without superstition, read a Bode plot without flinching, fuse two bad sensors into one good estimate, and find the real cause when your robot shakes. Where this guide gives you the engineer's version of an idea instead of the full theory, it says so.

Here's the layout. **Part 1** covers what a robot is, how not to get hurt by one, and your lab. **Part 2** is the body: gears, motors, power and sensors. **Part 3** is control: PID done properly, tuning, stability margins, motion profiles and LQR. **Part 4** answers "where am I, and how do I get there?" with Kalman filters, kinematics, maps, planning and path following. **Part 5** is one running project, **Trundle**: a small warehouse robot that we simulate from scratch, measure honestly, and then watch crash, so we can learn why. **Part 6** covers the working world: behavior trees, ROS 2, simulators, learning, drones, testing, and the "my robot shakes, drifts or drives into walls, now what?" playbook. The appendices hold a cheat sheet, a glossary, a reading list and answers to the exercises.

**Prerequisites:** high-school algebra and trigonometry, a little Python, and the idea of a derivative. Matrices appear from Section 17 on; *The "Pro Enough" Guide to Linear Algebra* covers what you need.

**What was and wasn't tested:** every Python example except the ROS 2 node in Section 34 was run for this edition, and the output shown is real output. Nothing here was built in hardware: Trundle exists only in simulation, and its parts list in Section 32 is a plan, not a build report. The ROS 2 and microcontroller snippets are marked with how far each was checked.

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

Lithium-polymer (LiPo) and lithium-ion cells are full at 4.2 V, and are damaged by going much below about 3 V under load. Charge them with a charger made for that chemistry and cell count, using the balance lead, at the rate the maker allows (often "1C": 5 A for a 5 Ah pack). Charge on a nonflammable surface, stay in the room, and never charge a puffy, dented or punctured pack; take it to a battery-recycling drop-off. Store them around half charged. If you fly with one in the US, spare lithium batteries go in carry-on baggage with their terminals protected, packs above 100 Wh need the airline's approval, and packs above 160 Wh can't go on a passenger flight at all.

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
naive error:    -358.0 degrees
wrapped error:     2.0 degrees
```

> [!TIP]
> **Name variables with their frame and unit.** `tag_x_world_m` is ugly, and it has saved more robots than any clever algorithm.

> **Try It Yourself (8 mins):** (a) A robot at $(2, 2)$ faces $180°$. Its lidar reports an obstacle 1 m ahead and 0.3 m to the *right*. Where is the obstacle in world coordinates? (b) Average the headings $350°$ and $10°$ by adding and halving. What do you get, what should you get, and how could sines and cosines fix it?

## Part 2: The Body: Gears, Motors, Power and Senses

### 4. Mechanisms and Gears: Trading Speed for Torque

Small electric motors spin fast and push weakly. Robots mostly want to move slowly and push hard. Nearly every robot mechanism exists to fix that mismatch, and the fix is always the same trade.

#### Torque, in One Minute

**Torque** is twisting strength: force times the distance from the axis, in newton-meters (N·m). Hold a 1 kg bag with your arm straight out, 0.6 m from your shoulder, and the bag alone puts $1 \times 9.81 \times 0.6 \approx 5.9$ N·m on your shoulder. **Power** is torque times angular speed, $P = \tau\omega$, with $\omega$ in radians per second. (Multiply rpm by $2\pi/60 \approx 0.105$ to get rad/s.)

A gearbox can't create power. With ratio $N$, it divides speed by $N$ and multiplies torque by $N$, minus friction:

$$
\omega_\text{out} = \frac{\omega_\text{motor}}{N}, \qquad
\tau_\text{out} = \eta\,N\,\tau_\text{motor},
$$

where $\eta$ is the efficiency. It's a bicycle's low gear: easy pedaling, strong push, not much speed.

#### The Common Mechanisms

| Mechanism | Typical use | Good | Watch out for |
| :--- | :--- | :--- | :--- |
| **Spur gears** | Cheap gearmotors | Simple, efficient | Noise and backlash |
| **Planetary gears** | Drills, better gearmotors | Compact, strong | Cost; still some backlash |
| **Worm gear** | Lifts, gates | High ratio; often won't drive backward | Low efficiency, gets warm |
| **Harmonic (strain wave)** | Robot arm joints | High ratio with almost no backlash | Expensive, slightly springy |
| **Cycloidal** | Arms, legged robots | Tough against shocks | Harder to make well |
| **Timing belt** | 3D printers, arm joints | Quiet, light, very little backlash | Stretches a little; needs tension |
| **Lead screw / ball screw** | Linear lifts, CNC axes | Rotation to strong linear motion | Lead screws are inefficient; ball screws can fall under load |

Two terms deserve a definition. **Backlash** is the slop between gear teeth: reverse the motor and for a moment nothing happens at the output. A control loop that measures the *motor* side never sees it, and one that measures the *output* side may hunt back and forth across it. **Backdrivable** means you can turn the output by hand and the motor turns. Backdrivable joints are gentler in a collision, and they fall when the power goes off.

#### Reflected Inertia: the Sneaky Squared Term

Through a gearbox, the motor's own rotor feels heavier from the outside by $N^2$, not $N$. A tiny rotor inertia of $5\times10^{-6}\ \text{kg·m}^2$ behind a 30:1 gearbox feels like $900 \times 5\times10^{-6} = 0.0045\ \text{kg·m}^2$ at the wheel. Go to 300:1 and it's a hundred times more. This is why highly geared arms hit hard and feel stiff when you push them, and why many modern legged robots use big flat motors with *low* ratios, often around 6:1 to 10:1. They're giving up torque so the leg can feel the ground.

#### Wheels, Quickly

- **Differential drive:** two driven wheels and a caster or two. Turns on the spot. Simple, cheap, and what Trundle uses.
- **Skid steer:** four fixed wheels or tracks. Tough outdoors, but turning *requires* the wheels to slip, which ruins wheel odometry.
- **Ackermann:** car steering. Good at speed, can't turn on the spot.
- **Mecanum or omni wheels:** rollers on the rim let the robot slide sideways. Lovely on smooth floors, poor on rough ones, and slippery for odometry.

> **Try It Yourself (8 mins):** (a) A motor gives 0.05 N·m at 6,000 rpm. What are the torque and speed after a 50:1 gearbox that is 70% efficient? (b) How much power goes in, and how much comes out? (c) An arm holds a 0.5 kg gripper at 0.4 m from the shoulder. The arm itself weighs 0.6 kg with its center at 0.2 m. What torque does the shoulder need just to hold still?

### 5. Sizing a Motor, Worked from Scratch

"Which motor do I need?" has a real answer, and it fits on half a page. We'll size Trundle's drive motors, because we use the numbers for the rest of the guide.

**The requirement:** 12 kg loaded, 0.10 m diameter wheels (radius $r = 0.05$ m), top speed 0.8 m/s, acceleration 0.5 m/s², able to climb a 5° ramp, two drive wheels.

#### Step 1: Force at the Floor

Three things push back: gravity on the ramp, rolling resistance, and inertia.

$$
F = \underbrace{mg\sin\alpha}_{\text{ramp}} + \underbrace{C_{rr}\,mg}_{\text{rolling}} + \underbrace{ma}_{\text{speeding up}}
$$

With $C_{rr} = 0.02$ (a reasonable guess for firm wheels on a hard floor):

$$
F = 10.3 + 2.4 + 6.0 \approx 18.6\ \text{N}.
$$

#### Step 2: Torque and Speed at Each Wheel

$$
\tau = \frac{F r}{2} = \frac{18.6 \times 0.05}{2} = 0.47\ \text{N·m}, \qquad
\omega = \frac{v}{r} = \frac{0.8}{0.05} = 16\ \text{rad/s} = 153\ \text{rpm}.
$$

Mechanical power for the whole robot is $Fv = 18.6 \times 0.8 = 15$ W in the worst case, about 7.5 W per wheel.

#### Step 3: Check a Candidate Against Its Torque–Speed Line

A brushed DC motor has two constants that tell you almost everything. Torque is proportional to current, $\tau = K_t I$. Spinning produces a voltage that opposes you, the **back-EMF**, $K_e\omega$. In SI units $K_t$ and $K_e$ are the *same number*. Add the winding resistance $R$:

$$
V = IR + K_e\omega.
$$

So at a fixed voltage, torque falls in a straight line from **stall torque** (not moving, maximum current) to zero at the **no-load speed**. Our example motor has $K_t = 0.015$ N·m/A, $R = 1.5\ \Omega$, and a 30:1 gearbox at 75% efficiency, on 12 V:

```python
import math
Kt, R, V = 0.015, 1.5, 12.0          # N m/A (also V s/rad), ohms, volts
N, eff = 30, 0.75                    # gearbox ratio, efficiency
torque, speed = 0.465, 16.0          # what each wheel needs (N m, rad/s)

no_load = V / (Kt * N)
stall_current = V / R
stall_torque = stall_current * Kt * N * eff
amps = torque / (Kt * N * eff)
speed_at_load = (V - amps * R) / (Kt * N)
rpm = 60 / (2 * math.pi)
print(f"no-load {no_load:.1f} rad/s ({no_load*rpm:.0f} rpm), stall {stall_torque:.2f} N m at {stall_current:.0f} A")
print(f"at the required torque: {amps:.2f} A, and it can still reach {speed_at_load:.1f} rad/s")
print(f"speed margin {speed_at_load/speed:.2f}x, using {torque/stall_torque:.0%} of stall torque")
```

```text
no-load 26.7 rad/s (255 rpm), stall 2.70 N m at 8 A
at the required torque: 1.38 A, and it can still reach 22.1 rad/s
speed margin 1.38x, using 17% of stall torque
```

![Two charts sharing a speed axis. Torque falls in a straight line from 2.7 newton-meters at stall to zero at 26.7 radians per second. The point Trundle needs, 0.465 newton-meters at 16 radians per second, sits well under the line, inside a hatched band below a quarter of stall torque. Output power rises to a peak at half the no-load speed and falls again.](figures/motor_curve.svg)

*Figure 1. The candidate motor on 12 V. Any point under the solid line is reachable. Points far to the left are reachable only briefly, because the current there cooks the motor.*

The motor passes. It has 38% speed to spare, so there's room for the battery to sag and for the controller to push. It uses 17% of stall torque in the worst case; a common rule of thumb is to keep continuous torque under roughly a quarter of stall for small brushed motors, because the heat goes as $I^2R$. If the datasheet gives a rated continuous current, use that instead of the rule.

#### Why Not Just Buy a Bigger Motor?

You can, and a factor of 1.5 to 2 on your estimate is wise. But bigger motors need bigger drivers, batteries and fuses, and those add weight, which needs a bigger motor. Size it, add margin, stop.

> [!TIP]
> **Peak power happens at half the no-load speed** (and half the stall torque), where half the electrical power is becoming heat. For good battery life, run nearer to the no-load end, as we do here.

> **Try It Yourself (12 mins):** (a) Redo the sizing for a 20 kg robot with 0.15 m diameter wheels, a flat floor ($\alpha = 0$), 1.0 m/s and 0.5 m/s². What torque and speed does each of two wheels need? (b) Can the same motor and gearbox do it? (c) If you changed only the gear ratio, would you go up or down, and why?

### 6. Actuators: DC, Stepper, Servo, Brushless

An **actuator** is anything that turns energy into motion. For small and medium robots that's nearly always an electric motor, in one of a few costumes.

| Type | How you command it | Strengths | Weaknesses | Typical home |
| :--- | :--- | :--- | :--- | :--- |
| **Brushed DC gearmotor** | Voltage (via PWM) | Cheap, simple, easy to model | Brushes wear; needs an encoder | Small mobile robots |
| **Stepper** | Count steps | Holds position with no feedback, cheap | Can skip steps silently; hot; weak when fast | 3D printers, slow stages |
| **Hobby servo** | Target angle (pulse width) | Motor, gears and controller in one box | Limited range, no feedback to you | Grippers, small arms |
| **Smart serial servo** | Digital bus | Reports position, load, temperature; daisy-chains | Costs more | Learning arms, small humanoids |
| **Brushless (BLDC / PMSM)** | Needs an electronic controller | Efficient, light, powerful, long-lived | More complex electronics | Drones, good arms, legged robots |

#### Steppers: Honest Until They Lie

A typical stepper moves 1.8° per full step, 200 steps per revolution, and drivers can **microstep** between those. As long as the load stays below the motor's torque at that speed, you know where it is without any sensor. Ask for too much and it skips, and nothing in your code notices. Torque also drops as speed rises. So ramp the speed up instead of jumping to it (Section 16), and give the machine a home switch so it can find zero again.

#### Hobby Servos

These expect a pulse roughly every 20 ms, where the width sets the angle: about 1.5 ms means center, and about 1 to 2 ms spans the normal range (check yours, many go wider). There's a complete position loop inside, and you aren't invited: you can't tune it or read where it really is. Never power servos from your microcontroller board's 5 V pin. One stalled servo can pull an amp or more and reboot everything.

#### Brushless Motors and FOC

A brushless motor puts the magnets on the rotor and the coils on the stationary part, so something electronic has to switch the coil currents as it turns. That's **commutation**. There are two popular ways:

- **Six-step (trapezoidal):** energize two of three coils at a time, switching six times per electrical turn. Simple, and fine for spinning propellers. Many basic drone speed controllers (ESCs) do this.
- **Field-oriented control (FOC):** measure the rotor angle and the coil currents, and continuously aim the magnetic pull at 90° to the rotor, where it makes the most torque per amp. The math rotates the measured currents into the rotor's own frame, where they turn into two steady numbers: $i_q$ makes torque and $i_d$ (usually held at zero) doesn't. Two small PI controllers hold those numbers.

FOC is smooth even at a crawl, and it turns a motor into something you can command in *torque*, which arms and legs love. You don't have to write it: open-source projects such as **SimpleFOC** run on common microcontrollers, and many driver boards have it built in.

#### Other Muscles

**Pneumatic** cylinders are fast, light and springy, and great for grippers with two states. **Hydraulics** are astonishingly strong and heavy, and leak. **Linear actuators** are usually a DC motor plus a lead screw, slow and strong. Vacuum cups are a favorite for picking up boxes.

> **Try It Yourself (5 mins):** Which actuator would you choose, and why, for (a) a camera turntable that must stop at 12 exact positions with a light load, (b) the drive wheels of a robot that must know its speed, (c) a quadcopter's propellers, (d) a gripper that is only ever open or closed in a workshop that already has compressed air?

### 7. Drivers, Batteries and Wiring That Doesn't Reset

A microcontroller pin can supply a few milliamps. A motor wants amps. Between them sits a **motor driver**, and around it sits the wiring, which causes more trouble than most algorithms do.

#### The H-Bridge and PWM

An **H-bridge** is four transistor switches arranged so that a motor can be connected forward, backward, or shorted to brake. Switching it on and off very quickly gives **pulse-width modulation (PWM)**: 60% on-time at 12 V behaves much like 7.2 V, because the motor's inductance smooths the current. Use a PWM frequency around 20 kHz if your driver allows it, so that people can't hear it whine.

Read four numbers on any driver's datasheet: voltage range, **continuous** current (not the peak number in the product title), logic voltage, and voltage drop. The famous old L298N module can waste around 2 V or more of your battery as heat. Newer MOSFET drivers lose far less, so choose one of those.

**Pick the driver for the stall current,** or limit the current. A blocked wheel stalls the motor, and it will happen on day one. Trundle's motors stall at 8 A each.

#### One Battery, Two Worlds

Motors are electrically filthy. They pull big surges and spray noise. Your computer wants a perfectly calm 5 V. Split the two early:

```mermaid
flowchart TD
    B["Battery with protection board"] --> F["Main fuse"] --> S["Power switch"]
    S --> E["E-stop contact or relay"] --> D["Motor driver"] --> M["Motors"]
    S --> R["5 V regulator"] --> C["Computer and microcontroller"]
    R --> N["Sensors"]
    C -. "PWM, direction, enable" .-> D
```

Notice that the e-stop breaks only the motor branch. The computer stays awake to log what happened.

#### Why Your Robot Reboots When It Starts Moving

Every battery and wire has resistance. Suppose the pack plus wiring is 0.15 Ω. Two of our motors starting from rest at full voltage briefly pull their stall current, 16 A in total, so the supply dips by about $16 \times 0.15 = 2.4$ V. A healthy 12 V becomes 9.6 V. If the 5 V regulator needs more than that, or if the logic ground shares the motors' return wire, the computer browns out and restarts. The robot stops, the voltage recovers, everything boots up and tries again. This failure looks exactly like a software bug.

The cures, in order of value:

1. **Ramp the speed command.** Motion profiles (Section 16) prevent the surge from happening at all.
2. **Short, thick wires,** and separate ground returns for motors and logic that meet at one point near the battery.
3. **A large capacitor** (hundreds of microfarads, rated well above the battery voltage) across the driver's supply.
4. **A regulator with room to spare,** one that still makes 5 V from the lowest voltage you'll ever see.
5. **Log the battery voltage.** You'll thank yourself.

There's a second surprise in the other direction. When a motor slows down it becomes a generator and pushes current *back* toward the supply. A battery absorbs that. A bench power supply may not, and the voltage climbs until something complains.

#### Fuses and Runtime

A fuse protects the **wire**, not the motor. Choose wire that can carry the current you expect, then a fuse below the wire's limit and above your normal peaks, and mount it close to the battery. For runtime, divide energy by average power. A 12.8 V, 6 Ah pack holds about 77 Wh. If the robot averages 5 W of driving plus 10 W of computer and sensors, plan on $77 \times 0.8 / 15 \approx 4$ hours, using only 80% of the pack. In a small robot the computer can easily use more energy than the wheels.

> **Try It Yourself (8 mins):** (a) Your 3-cell LiPo reads 11.4 V at rest and 10.2 V while the motors draw 10 A. What's the total resistance of pack and wiring? (b) What would the voltage be at 20 A? (c) Your buck regulator needs at least 7 V in to make 5 V. At what current does the computer crash?

### 8. Encoders: Counting What Really Happened

You can't control what you don't measure. For wheels and joints, the measurement comes from an **encoder**, a sensor that turns rotation into counts.

#### Quadrature: Two Signals, One Direction

An incremental encoder has two square-wave outputs, A and B, offset by a quarter of a cycle. When A leads B you're turning one way; when B leads A, the other. Count every edge of both signals and you get four counts per cycle.

![Two square waves, channel A above channel B, with the running count below. In the first half, channel A rises before channel B and the count goes up by one at every edge. After the motor reverses, B rises before A and the count goes back down.](figures/quadrature.svg)

*Figure 2. Quadrature signals. Direction comes from which channel changes first, so a reversal is counted correctly without a third wire.*

Trundle's motors have 11 magnetic pulses per motor turn. Times 4 edges, times the 30:1 gearbox, that's $11 \times 4 \times 30 = 1320$ counts per *wheel* turn. On a wheel 0.314 m around, one count is 0.24 mm of travel. Lovely resolution for position.

#### Speed From Counts Is Lumpier Than You'd Think

Speed is counts per interval, and one count more or less changes the answer by a surprising amount:

```python
import math
counts_per_rev, wheel_r = 1320, 0.05
one_count = 2 * math.pi / counts_per_rev                # radians of wheel
for rate in (1000, 100, 20):
    step = one_count * rate                             # rad/s per count
    print(f"{rate:5d} Hz loop: speed comes in steps of {step:.3f} rad/s = {step*wheel_r*1000:.0f} mm/s")
```

```text
 1000 Hz loop: speed comes in steps of 4.760 rad/s = 238 mm/s
  100 Hz loop: speed comes in steps of 0.476 rad/s = 24 mm/s
   20 Hz loop: speed comes in steps of 0.095 rad/s = 5 mm/s
```

At 1,000 Hz the robot appears to move in jumps of nearly a quarter of a meter per second. Running the loop faster made the measurement *worse*. There are three standard fixes: filter the speed (we'll do this), measure over a longer window, or time the gap between edges instead of counting edges per gap, which works best at low speed.

> [!IMPORTANT]
> **Filtering costs you time.** Every filter delays the signal, and Section 15 shows exactly how delay eats your stability margin. Filter only as much as you need.

#### Incremental or Absolute?

An incremental encoder knows only *changes*; at power-up it has no idea where the joint is, so arms and printers drive to a **home switch** first. An **absolute** encoder reports the actual angle from the moment it wakes. Inexpensive magnetic ones read a small magnet glued to the shaft: a 12-bit part splits a turn into 4,096 steps of about 0.09°.

#### Where You Put It Matters

On the motor side of the gearbox you get more counts and smooth control, but backlash is invisible. On the output side you see the truth, but in coarser steps. Some good arms have both. And an encoder on a *driven* wheel measures the wheel, not the robot. If the wheel slips, the encoder will tell you all about a journey that didn't happen. Remember that sentence when we get to Section 31.

> **Try It Yourself (6 mins):** (a) A motor has a 12-pulse encoder and a 50:1 gearbox. How many counts per output turn with 4x decoding? (b) With a 0.08 m diameter wheel, how far is one count? (c) At a 50 Hz loop, what's the speed step in mm/s?

### 9. IMUs, Rangefinders and Cameras

Encoders look inward. To know about the world, a robot needs senses that look outward, and each one lies in its own way. *The "Pro Enough" Guide to Building Lasers, Sonar & Sensing Devices* builds several of these from parts. Here we care about what to *believe*.

#### IMU: the Inner Ear

An **inertial measurement unit** combines a **gyroscope** (rotation rate) and an **accelerometer** (acceleration plus gravity), and sometimes a magnetometer (compass).

- **Gyros drift.** They have a small constant error, the **bias**. A bias of 0.01 rad/s sounds tiny, but heading is the *sum* of the gyro's readings, so after 60 s you're off by 0.6 rad, or 34°. Averaging the gyro while the robot sits still at startup removes most of it. The rest wanders with temperature.
- **Accelerometers can't give you position for long.** Integrate twice and a tiny error grows with the *square* of time: a bias of 0.05 m/s² becomes $\tfrac12(0.05)(10)^2 = 2.5$ m after ten seconds. Use them for tilt (which way is down?) and for detecting bumps.
- **Magnetometers hate robots.** Motors, steel floors and battery cables all bend the field. Indoors, it's often better to leave the compass out.

The gyro is excellent for the next ten seconds and useless over the next hour. That's fine, because other sensors have the opposite problem. Combining them is the subject of Sections 18 and 19.

#### Range: How Far Is That?

| Sensor | Typical range | Beam | Fooled by |
| :--- | :--- | :--- | :--- |
| **Ultrasonic** (HC-SR04 style) | 2 cm to about 4 m | Wide cone | Soft cloth, angled walls, other ultrasonics |
| **Time-of-flight chip** (VL53L1X style) | Up to about 4 m indoors | Narrow cone | Strong sunlight, glass, black surfaces |
| **2D lidar** | Several to tens of meters | A spinning point | Glass, mirrors, anything above or below its plane |
| **Depth camera** | Roughly 0.3 to several meters | Full image | Sunlight, blank walls, shiny floors |
| **Bumper switch** | 0 m | Touch | Very little. Always fit one |

The 2D lidar is the workhorse of indoor robots. Know its blind spot: it scans one flat slice at the height where it's mounted. A tabletop at chest height, or a forklift's forks at ankle height, don't exist as far as it's concerned.

#### Cameras and Tags

Cameras are cheap and rich in information, and turning pixels into meters is hard work. There's a wonderful shortcut: **fiducial tags**, printed black-and-white square codes such as **AprilTag** or **ArUco**. Software finds the tag's corners, and since you know its printed size, one image gives the tag's ID, distance and direction. Stick tags at known places on the walls and the camera becomes an indoor positioning system for the price of some paper. Trundle uses exactly this.

Two practical warnings. Calibrate the camera (a printed checkerboard and OpenCV's calibration routine do it) or every range will be biased. And motion blur kills detection, so use a short exposure and plenty of light.

#### How to Read a Sensor's Lies

For any sensor, ask five questions:

1. **Noise:** how much does it jitter when nothing moves?
2. **Bias:** is it off by a constant, and does the constant wander?
3. **Rate and delay:** how often, and how *old* is the reading when I get it?
4. **Outliers:** does it sometimes return complete nonsense?
5. **Blind spots:** what can it never see?

You can measure the first two in five minutes: park the robot, log a minute of data, then take the mean and standard deviation. Those numbers go straight into the Kalman filter later, and values you measured on your own robot beat datasheet values.

> **Try It Yourself (8 mins):** (a) A gyro has a bias of 0.5°/s. How far off is the heading after 2 minutes? (b) You average 400 stationary samples, each with an independent noise standard deviation of 0.3°/s. How well do you know the bias now? (c) A camera's image reaches your code 80 ms late while the robot turns at 1 rad/s. How large is the bearing error if you ignore the delay?

## Part 3: Control: Making It Do What You Said

### 10. Feedback, Feedforward and the Three Terms of PID

Tell a motor "6 volts" and it settles at some speed. Put the robot on a carpet and the same 6 volts gives a different one. This is **open-loop** control: act and hope. **Closed-loop** control measures the result and corrects it. That's the entire idea, and everything in this part is detail about correcting *well*.

The vocabulary is small. The **setpoint** (or reference) is what you want. The **process variable** is what you measured. Their difference is the **error**. The thing you're controlling is the **plant**, a word left over from chemical plants. What you send it is the **control effort**.

#### Two Ways to Be Right

- **Feedback** reacts to error. It handles surprises, and it can only act *after* something has gone wrong.
- **Feedforward** acts on what you already know. "At 16 rad/s this motor needs about 7.2 V just to overcome back-EMF, so start there." It's instant and it can't cause oscillation by itself, but it's only as good as your model.

Use both. When you drive, you look at the bend ahead and turn the wheel (feedforward), then make small corrections as the car drifts (feedback). A driver using feedback alone would wait to touch the curb first.

#### P, I and D

You may have met PID in *The "Pro Enough" Guide to Differential Equations* (its Section 37). Here it is again in one breath:

$$
u = K_p\,e + K_i\!\int\! e\,dt + K_d\,\dv{e}{t}.
$$

- **P, the present:** push in proportion to the error. More gain means faster response, then overshoot.
- **I, the past:** add up the error. Any stubborn leftover keeps growing until it's dealt with, so a steady load no longer causes a steady error.
- **D, the future:** look at where the error is heading, and brake before you get there.

To see each term earn its keep, take one geared motor turning a small arm to an angle, with a constant load pulling on it (worth 1 V of motor effort). Watch the final error and the overshoot:

```python
import numpy as np
K, tau = 2.22, 0.18           # motor + gearbox: rad/s per volt, and time constant (Section 11)
dt, load = 0.001, 1.0         # the load costs 1 V of effort

def move_arm(kp, ki, kd, target=1.0, T=4.0):
    angle = speed = integral = 0.0
    trace = []
    for _ in range(int(T / dt)):
        error = target - angle
        integral += error * dt
        volts = np.clip(kp * error + ki * integral - kd * speed, -12, 12)
        speed += (K * (volts - load) - speed) / tau * dt
        angle += speed * dt
        trace.append(angle)
    return np.array(trace)

for name, gains in [("P", (6, 0, 0)), ("PD", (6, 0, 0.6)), ("PID", (6, 12, 0.6))]:
    y = move_arm(*gains)
    away = np.nonzero(np.abs(y - y[-1]) > 0.02)[0]
    print(f"{name:4} peak {y.max():.2f}  final {y[-1]:.3f}  settles after {(away[-1] + 1) * dt:.2f} s")
```

```text
P    peak 1.12  final 0.833  settles after 1.28 s
PD   peak 0.86  final 0.833  settles after 0.61 s
PID  peak 1.19  final 1.000  settles after 1.15 s
```

![Step responses of the arm angle over three seconds. P alone, dashed, overshoots and rings before settling below the target. PD, dotted, settles smoothly but also below the target. PID, solid, overshoots and then settles exactly on the target.](figures/pid_terms.svg)

*Figure 3. The same arm with P, PD and PID. Only the integral term removes the offset caused by the load.*

P and PD both stop short by $1/K_p = 1/6 = 0.167$ rad: they need that much error just to make the 1 V that holds the load. D kills the ringing. I removes the offset, and it charges a fee: a slower approach to the final value and some overshoot. (Notice that the code uses $-K_d$ times the *speed*, not the derivative of the error. Section 12 explains why.)

#### Which Terms Do You Need?

| Loop | Usual choice | Why |
| :--- | :--- | :--- |
| Motor speed or current | **PI** | Already well damped; D would just amplify noise |
| Position of a heavy thing | **PD** or cascaded loops | Needs damping |
| Position with a steady load | **PID**, or PD + gravity feedforward | Something has to hold the load |
| Heading toward a waypoint | **P** | The robot's motion already integrates |
| Temperature, liquid level | **PI** | Slow and noisy |

Most real-world "PID" loops are PI. If someone tells you they never got D to work, they probably didn't need it.

> **Try It Yourself (10 mins):** (a) With P only and $K_p = 12$, predict the final error before you run it. (b) Run it. What happened to the overshoot? (c) Add feedforward: change `volts` to include `+ load`, and set $K_i = 0$. What's the final error with PD now, and what does that suggest about arms and gravity?

### 11. Knowing Your Plant: Models and System Identification

You can tune a loop by guessing. You can also spend ten minutes finding out what you're guessing about. A simple model tells you which gains are sensible, gives you feedforward for free, and lets you practice on a laptop.

#### The Motor, in One Line

Put together voltage ($V = IR + K_e\omega$), torque ($\tau = K_t I$) and Newton ($\tau = J\dot\omega$), and the motor plus its load becomes the friendliest system in engineering, the **first-order lag**:

$$
\tau_m\,\dot\omega + \omega = K V, \qquad
K = \frac{1}{K_e N}, \qquad
\tau_m = \frac{RJ}{K_t K_e}.
$$

Here $J$ is all the inertia as felt at the motor shaft. $K$ is the **gain**, the final speed per volt. $\tau_m$ is the **time constant**: after a step in voltage, the speed covers 63% of the way in $\tau_m$, 95% in $3\tau_m$ and 98% in $4\tau_m$. For Trundle, half the robot's mass on each wheel gives $J \approx 2.7\times10^{-5}\ \text{kg·m}^2$, so $K = 2.22$ rad/s per volt and $\tau_m = 0.18$ s.

In the Laplace language of the Differential Equations guide, the same thing is written as a **transfer function**:

$$
G(s) = \frac{\Omega(s)}{V(s)} = \frac{K}{\tau_m s + 1}.
$$

We only need two facts about $s$. A term of $s$ in the denominator means "integrates," and the values of $s$ that make the denominator zero, the **poles**, tell you how the system behaves when you leave it alone.

#### Real Plants Have Delay

Nothing happens instantly. The loop waits for its next tick, the filter smooths, the driver updates. Lump all of it into a **dead time** $\theta$. Gain, time constant and dead time together make the **first-order-plus-dead-time** model, and it describes a surprising share of motors, heaters and tanks. For our wheel loop, count half a sample of waiting (5 ms), a one-sample speed measurement that's centered half a sample ago (5 ms), and a smoothing filter of about 15 ms: roughly 25 ms. We'll design for a cautious $\theta = 0.03$ s.

#### Measuring It Instead: System ID

Datasheets lie a little and friction isn't in them. So do the experiment: apply known voltages, log the speed, and fit the model. We'll use the simulated Trundle as if it were real hardware, noisy encoder counts and all. The fit also includes a friction voltage, the part of the effort that is used up just to keep things rolling.

```python
import numpy as np
from scipy.optimize import least_squares
from robot import Robot

dt = 0.01
volts = np.repeat([4, 8, 3, -5, 0, 10, 6], 80).astype(float)      # 0.8 s each
bot, counts = Robot((2, 1, 0)), []
for v in volts:
    counts.append(bot.encoders()[0])
    for _ in range(10):
        bot.step(np.array([v, v]), dt / 10)
counts.append(bot.encoders()[0])
measured = np.diff(counts) * 2 * np.pi / 1320 / dt                 # left wheel, rad/s

def model(params):
    K, tau, v_fric = params
    w, out = 0.0, []
    for v in volts:
        start = w
        for _ in range(10):                                        # same fine steps as the robot
            w += (K * (v - v_fric * np.tanh(w / 0.2)) - w) / tau * dt / 10
        out.append((start + w) / 2)                                # average speed in the interval
    return np.array(out)

fit = least_squares(lambda p: model(p) - measured, x0=[1.0, 0.1, 0.0])
K, tau, v_fric = fit.x
print(f"K = {K:.3f} rad/s/V, tau = {tau:.3f} s, friction = {v_fric:.2f} V")
print(f"rms misfit {np.sqrt(np.mean(fit.fun**2)):.3f} rad/s (one count is {2*np.pi/1320/dt:.3f} rad/s)")
```

```text
K = 2.223 rad/s/V, tau = 0.183 s, friction = 0.26 V
rms misfit 0.196 rad/s (one count is 0.476 rad/s)
```

The fit lands on the values we worked out by hand, and the leftover misfit is smaller than one encoder count. That's what "the model explains the data" looks like. If the misfit were large, or had a shape to it, the model would be missing something, such as backlash, a slipping wheel or a voltage limit.

Some tips for doing this on hardware:

- **Shake it properly.** Use several voltages, up and down, both directions. A single step can't separate friction from gain.
- **Test at the weight you'll run at.** An empty robot is a different plant.
- **Fit the simulated output, as above.** The tempting shortcut (regress each speed on the previous one) gives biased answers when the measurement is noisy.
- **Check against data you didn't fit.** Log a second run and see whether the model predicts it.

> **Try It Yourself (12 mins):** (a) A motor goes from 0 to 20 rad/s final speed on an 8 V step, and passes 12.6 rad/s after 0.25 s. What are $K$ and $\tau_m$? (b) Write the feedforward voltage for a steady 15 rad/s if friction costs 0.4 V. (c) Rerun the ID with only a single 6 V step. How well does it separate $K$ from friction?

### 12. PID in Real Code: Kick, Windup and Filters

The textbook formula is three lines of code. The version that survives contact with hardware is about fifteen, and every extra line is there because a robot once misbehaved. Here's the controller Trundle uses, from `code/controllers.py`:

```python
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
```

#### Derivative Kick

If the setpoint jumps, the error jumps, and the derivative of a jump is enormous. With $K_d = 0.6$, a 1 rad step and a 10 ms loop, the D term alone asks for $0.6 \times 1/0.01 = 60$ V for one tick. Gears hate that. The cure is to differentiate the **measurement** instead of the error. When the setpoint is constant the two are identical (apart from the sign), and when it jumps, the measurement doesn't.

#### Derivative Noise

Differentiating amplifies fast noise. Section 8 showed that one encoder count at 100 Hz looks like 0.48 rad/s of speed. So the derivative gets a **low-pass filter**: each tick moves the filtered value a fraction $\alpha$ of the way toward the raw one. A filter time constant of about a tenth to a fifth of $K_d/K_p$ is a common place to start.

#### Integral Windup

This is the bug that sends robots sailing past their targets. Suppose the wheel is asked for a speed the battery can't deliver. The output saturates at 12 V, the error never closes, and the integral keeps growing, for as long as you wait. When the setpoint finally comes down, all that stored-up integral has to drain away before the motor even begins to slow.

```python
import numpy as np
K, tau, dt = 2.22, 0.18, 0.01

def speed_run(controller):
    w, trace = 0.0, []
    for k in range(600):
        target = 30.0 if k < 300 else 10.0         # 30 rad/s is impossible on 12 V
        u = controller.update(target, w)
        w += (K * u - w) / tau * dt
        trace.append(w)
    return np.array(trace)

class Naive(PID):
    def update(self, target, measured, feedforward=0.0):
        error = target - measured
        self.integral += self.ki * error * self.dt  # always integrates
        return max(-self.limit, min(self.limit, self.kp * error + self.integral))

for name, cls in (("naive", Naive), ("anti-windup", PID)):
    w = speed_run(cls(1.0, 5.6, dt=dt, limit=12.0))
    late = np.nonzero(np.abs(w[300:] - 10) > 0.5)[0][-1] * dt
    print(f"{name:12} still off target {late:.2f} s after the setpoint drops")
```

```text
naive        still off target 1.32 s after the setpoint drops
anti-windup  still off target 0.39 s after the setpoint drops
```

![Wheel speed over six seconds. The setpoint is 30 radians per second for three seconds, then 10. Both controllers saturate near 26.6. After the drop, the anti-windup controller, solid, reaches 10 quickly, while the naive one, dashed, stays near full speed for a while before falling.](figures/windup.svg)

*Figure 4. Integral windup. The dashed controller spends time paying off a debt it ran up while the motor was saturated.*

The fix used here is **conditional integration** (or clamping): when the output is saturated and the error would push it further, don't integrate. The other common fix, **back-calculation**, bleeds the integral down in proportion to how far you're over the limit. Either is fine. Having neither isn't.

#### The Rest of the Checklist

- **Fixed time step.** Run the loop from a timer, not "as fast as possible." If the interval varies, measure it and use the real `dt`.
- **Loop rate:** aim for at least 10 to 20 times the loop's bandwidth (Section 15). Beyond that, extra speed mostly buys you quantization noise.
- **Reset the integral** when the controller is switched on or the robot has been picked up. Better, start it at the value that makes the output continuous. That's called **bumpless transfer**.
- **Deadband:** most geared motors don't move at all below some voltage. Friction feedforward ($\pm V_\text{fric}$ in the direction you want to go) helps more than extra gain.
- **Units.** Write them next to the gain. $K_i$ "per second" and $K_i$ "per tick" differ by a factor of 100 in a 100 Hz loop, and this catches everyone who copies gains from a forum.

The same controller for a microcontroller is in `code/firmware/wheel_pid.hpp`, written in plain C++ with no Arduino dependencies. It was compiled with `clang++` on a desktop and tested against the Python class, giving the same outputs. It hasn't been run on a board.

> **Try It Yourself (10 mins):** (a) Your code runs at 200 Hz and uses `integral += error` without `dt`. A forum post gives $K_i = 5$ per second. What number do you type in? (b) In the windup example, let the impossible setpoint last 10 s instead of 3. How does the naive controller's recovery time change? (c) Why does a pure P controller never wind up?

### 13. Tuning Without Superstition

Tuning has a reputation as a dark art, mostly because people change three numbers at once and trust their memory. Here are three methods that work, from most casual to most deliberate. For all of them, **log the setpoint, the measurement and the output, and look at a plot.** You can't tune by listening. (You can detect oscillation by listening, though. A buzzing robot is telling you something.)

#### Method 1: By Hand, in Order

1. Set $K_i = K_d = 0$. Raise $K_p$ until the response is brisk and just starts to overshoot or buzz, then back off by a third to a half.
2. If it's a position loop and it rings, add $K_d$ until the ringing stops. If it buzzes, you've gone too far, or the derivative needs more filtering.
3. Add $K_i$ until the leftover error disappears in an acceptable time. If slow swaying appears, halve it.
4. Test at both extremes: full load and empty, full battery and tired.

#### Method 2: Ziegler–Nichols, for History and for Autotuners

Raise the proportional gain until the loop oscillates steadily. That gain is the **ultimate gain** $K_u$, and the period of the wobble is $P_u$. Then look up the rest:

| Controller | $K_p$ | $T_i$ | $T_d$ |
| :--- | :--- | :--- | :--- |
| P | $0.5K_u$ | | |
| PI | $0.45K_u$ | $P_u/1.2$ | |
| PID | $0.6K_u$ | $P_u/2$ | $P_u/8$ |

Here $T_i$ and $T_d$ are times: $K_i = K_p/T_i$ and $K_d = K_pT_d$. The rule was designed in 1942 to reject disturbances in process plants, and it's aggressive: expect large overshoot. Many people halve the gain afterward. Pushing a real robot to steady oscillation can also break it. Autotuners do something gentler, a **relay test**: bang the output between two safe levels, and read $K_u$ and $P_u$ from the small, bounded wobble that results.

#### Method 3: From a Model (Use This One)

If you have $K$, $\tau_m$ and $\theta$ from Section 11, a rule by Sigurd Skogestad known as **SIMC** gives a PI controller directly. You choose one number, $\tau_c$, how fast you want the closed loop to be:

$$
K_p = \frac{\tau_m}{K(\tau_c + \theta)}, \qquad
T_i = \min\big(\tau_m,\ 4(\tau_c + \theta)\big).
$$

The usual tight setting is $\tau_c = \theta$; anything larger is smoother and more robust. One knob, with an obvious meaning, is a great improvement on three mysterious ones. For our wheel with $\tau_c = 0.05$ s:

$$
K_p = \frac{0.18}{2.22 \times 0.08} = 1.0\ \text{V per rad/s}, \qquad T_i = 0.18\ \text{s}, \qquad K_i = \frac{1.0}{0.18} = 5.6.
$$

Let's race the methods on the wheel model with a 30 ms delay, then add a 2 V disturbance (a ramp, say) at 1.5 s:

```python
import math
import numpy as np
from scipy.optimize import brentq
K, tau, delay, dt = 2.22, 0.18, 0.03, 0.001

# where does the loop sit exactly on the edge? phase = -180 degrees
wu = brentq(lambda w: math.atan(w * tau) + w * delay - math.pi, 1, 100)
Ku, Pu = math.hypot(1, wu * tau) / K, 2 * math.pi / wu
print(f"ultimate gain Ku = {Ku:.2f}, period Pu = {Pu:.3f} s")

def response(kp, ki):
    w = integral = 0.0
    pipe = [0.0] * round(delay / dt)              # the dead time, as a queue
    out = []
    for k in range(3000):
        error = 10.0 - w
        integral += ki * error * dt
        pipe.append(kp * error + integral)
        load = 2.0 if k >= 1500 else 0.0
        w += (K * (pipe.pop(0) - load) - w) / tau * dt
        out.append(w)
    return np.array(out)

simc = (tau / (K * (0.05 + delay)), 1 / (K * (0.05 + delay)))
zn = (0.45 * Ku, 0.45 * Ku / (Pu / 1.2))
for name, (kp, ki) in (("Ziegler-Nichols", zn), ("SIMC", simc)):
    y = response(kp, ki)
    settle = (np.nonzero(np.abs(y[:1500] - 10) > 0.2)[0][-1] + 1) * dt
    print(f"{name:16} Kp {kp:.2f} Ki {ki:5.1f}  overshoot {max(y[:1500].max()/10 - 1, 0):4.0%}  "
          f"settles {settle:.2f} s  dip under load {10 - y[1500:].min():.2f} rad/s")
```

```text
ultimate gain Ku = 4.54, period Pu = 0.113 s
Ziegler-Nichols  Kp 2.04 Ki  21.7  overshoot  49%  settles 0.32 s  dip under load 0.99 rad/s
SIMC             Kp 1.01 Ki   5.6  overshoot   0%  settles 0.18 s  dip under load 1.27 rad/s
```

![Wheel speed after a step to 10 radians per second and a load added at 1.5 seconds. The Ziegler-Nichols response, dashed, overshoots strongly and rings. The SIMC response, solid, rises smoothly with almost no overshoot. Under load both dip and recover; Ziegler-Nichols dips less.](figures/tuning.svg)

*Figure 5. Two tunings of the same loop. Neither is "right": one shrugs off loads, the other arrives politely.*

Ziegler–Nichols fights the load harder and pays with a wild step response. SIMC gives calm behavior and a somewhat deeper dip. For a robot carrying a stack of boxes, calm wins. We'll use the SIMC numbers for Trundle.

> [!TIP]
> **Change one gain at a time and write down what you saw.** A text file with a date, the gains and one sentence per test is the most underrated tuning tool there is.

> **Try It Yourself (12 mins):** (a) A heater has $K = 0.8$ °C per percent, $\tau_m = 120$ s and $\theta = 10$ s. Find the SIMC PI settings with $\tau_c = 20$ s. (b) A relay test gives $K_u = 8$ and $P_u = 0.5$ s. Give the Ziegler–Nichols PID gains as $K_p$, $K_i$, $K_d$. (c) In the race above, try $\tau_c = 0.03$ and $0.15$ s. What do you trade?

### 14. Will It Shake? Poles and the Root Locus

Turn up the gain on almost any loop and it eventually shakes. This section explains why, and the next one tells you how close to the edge you are.

#### Poles in Plain English

A linear system left alone does a sum of terms like $e^{st}$, one per pole. The pole's position on the complex plane tells you what that term does:

- **Left half** (negative real part): dies away. The further left, the faster.
- **Right half** (positive real part): grows. Unstable.
- **Imaginary part:** wiggles at that many radians per second.
- **On the vertical axis:** wiggles forever, exactly on the edge.

Feedback *moves* the poles. That's its superpower, and its danger.

#### Watching Them Move

Take the arm from Section 10 with only a P controller, and add a 30 ms lag for the speed filter and driver. From motor voltage to angle the plant is

$$
G(s) = \frac{K}{s(\tau_m s + 1)(\tau_f s + 1)}, \qquad \tau_f = 0.03\ \text{s}.
$$

Closing the loop with gain $K_p$ makes the poles the roots of

$$
\tau_m\tau_f\,s^3 + (\tau_m + \tau_f)\,s^2 + s + K_pK = 0.
$$

Plot those roots as $K_p$ grows from zero and you've drawn a **root locus**:

```python
import numpy as np
K, tau, tf = 2.22, 0.18, 0.03
for kp in (0.3, 0.6, 2, 6, 12, 17.5, 25):
    poles = np.roots([tau * tf, tau + tf, 1, kp * K])
    lead = poles[np.argmax(poles.real)]                      # the slowest to die away
    zeta = -lead.real / abs(lead)
    kind = "no ringing" if abs(lead.imag) < 1e-6 else f"rings at {abs(lead.imag):4.1f} rad/s"
    state = "UNSTABLE" if lead.real > 1e-3 else f"damping {zeta:.2f}"
    print(f"Kp {kp:5.1f}: leading pole {lead.real:6.2f} {'+/-'} {abs(lead.imag):5.2f}j  {kind:21} {state}")
print(f"edge of stability at Kp = {(tau + tf) / (tau * tf * K):.1f}")
```

```text
Kp   0.3: leading pole  -0.80 +/-  0.00j  no ringing            damping 1.00
Kp   0.6: leading pole  -2.65 +/-  0.58j  rings at  0.6 rad/s   damping 0.98
Kp   2.0: leading pole  -2.36 +/-  4.30j  rings at  4.3 rad/s   damping 0.48
Kp   6.0: leading pole  -1.63 +/-  8.16j  rings at  8.2 rad/s   damping 0.20
Kp  12.0: leading pole  -0.71 +/- 11.45j  rings at 11.5 rad/s   damping 0.06
Kp  17.5: leading pole  -0.00 +/- 13.60j  rings at 13.6 rad/s   damping 0.00
Kp  25.0: leading pole   0.84 +/- 15.89j  rings at 15.9 rad/s   UNSTABLE
edge of stability at Kp = 17.5
```

![Root locus on the complex plane. Three branches start at crosses at 0, minus 5.6 and minus 33. The first two move toward each other, meet near minus 2.7, then split up and down and curve to the right, crossing the vertical axis at about plus and minus 13.6. The third runs off to the left. Squares mark a gain of 6 and triangles mark the edge gain of 17.5.](figures/root_locus.svg)

*Figure 6. Root locus of the P-controlled arm. Each branch traces one pole as the gain rises. The unstable half is hatched.*

Read it as a story. At low gain both slow poles are real: sluggish, with no overshoot. They meet, then split into a pair that rings. More gain means faster ringing with less damping, until the pair crosses into the hatched half and the wobble *grows*. At $K_p = 17.5$ the algebra gives the exact edge. (That comes from the Routh test: for a cubic $a s^3 + b s^2 + c s + d$ with positive coefficients, stability needs $bc > ad$.)

Two lessons carry over to every robot you'll build:

1. **Lags are what cause instability.** Without the 30 ms filter, this loop is a quadratic, and its poles never cross the axis at any gain. Every extra lag bends the branches to the right.
2. **The damping ratio $\zeta$ tells you the overshoot.** $\zeta = 1$ gives none, 0.7 about 5%, 0.5 about 16%, and 0.2 about 53%. Aim for 0.6 to 0.8 in most loops.

#### What D Does, Seen From Here

A D term adds a **zero**, a point that attracts branches. Put it in the left half and it bends the locus back to the left, away from trouble. That's the geometric meaning of "D adds damping," and it's also why too much D fails: the noise and the filter lag come back to bite you.

> **Try It Yourself (10 mins):** (a) A closed loop has poles at $-3 \pm 4j$. What are its natural frequency (the distance from the origin) and damping ratio? About how long until its wobble shrinks to 2% (use $4/|\text{real part}|$)? (b) Using the Routh test, find the largest stable $K_p$ if the filter lag is doubled to 0.06 s. (c) Doubling the lag didn't quite halve the limit. Why not?

### 15. How Close to the Edge? Bode Plots and Margins

The root locus needs a neat model. **Frequency response** works even when all you have is measurements, and it answers the most practical question in control: how wrong can my model be before this thing shakes?

#### The Swing

Push a child on a swing in time with the motion and small pushes build up. Push at the wrong moment and you slow the swing down. Feedback works the same way. It's meant to oppose the error, which is $180°$ of phase built in by the minus sign. If the loop adds *another* $180°$ of delay at some frequency, your corrections arrive exactly in time to make things worse. If, at that same frequency, the loop's gain is 1 or more, the wobble feeds itself.

So check two things about the **loop gain** $L(s)$, which is controller times plant:

- **Gain margin (GM):** at the frequency where the phase reaches $-180°$, how much could the gain grow before it reaches 1?
- **Phase margin (PM):** at the frequency where the gain *is* 1 (the **crossover**, $\omega_c$), how many more degrees of lag could you afford before $-180°$?

A **Bode plot** shows both: gain in decibels ($20\log_{10}$ of the ratio) and phase in degrees, over frequency on a log scale.

#### Margins of Our Wheel Loop, by Hand

This one comes out beautifully. SIMC chose $T_i = \tau_m$, so the controller's zero cancels the motor's pole:

$$
L(s) = K_p\frac{T_is + 1}{T_is}\cdot\frac{K}{\tau_ms + 1}\,e^{-\theta s}
= \frac{K_pK}{T_i}\cdot\frac{e^{-\theta s}}{s}.
$$

What's left is an integrator and a delay. With $K_p = 1.0$, $K = 2.22$ and $T_i = 0.18$, the front number is 12.3. Now:

1. **Crossover:** the size of $12.3/(j\omega)$ is 1 at $\omega_c = 12.3$ rad/s.
2. **Phase margin:** an integrator costs $90°$. A delay costs $\omega\theta$ radians: $12.3 \times 0.03 = 0.37$ rad $= 21°$. So $\text{PM} = 180 - 90 - 21 = 69°$.
3. **Gain margin:** the phase hits $-180°$ when the delay costs $90°$: $\omega = (\pi/2)/0.03 = 52.4$ rad/s. The loop gain there is $12.3/52.4 = 0.235$, so $\text{GM} = 1/0.235 = 4.3$, or 12.6 dB.

And by computer, straight from the full formula, without the cancellation:

```python
import numpy as np
K, tau, delay = 2.22, 0.18, 0.03
w = np.logspace(-1, 3, 200_000)
s = 1j * w

def margins(kp, ki):
    L = (kp + ki / s) * K / (tau * s + 1) * np.exp(-delay * s)
    gain, phase = np.abs(L), np.degrees(np.unwrap(np.angle(L)))
    c = np.argmax(gain < 1)                        # first frequency where gain drops below 1
    p = np.argmax(phase < -180)                    # first frequency where phase passes -180
    return w[c], 180 + phase[c], 1 / gain[p]

for name, kp, ki in (("SIMC", 1.0, 5.6), ("Ziegler-Nichols", 2.04, 21.7), ("SIMC x 4", 4.0, 22.4)):
    wc, pm, gm = margins(kp, ki)
    print(f"{name:16} crossover {wc:4.1f} rad/s  PM {pm:4.1f} deg  "
          f"GM {gm:4.2f}x ({20*np.log10(gm):4.1f} dB)  spare delay {np.radians(pm)/wc*1000:4.0f} ms")
```

```text
SIMC             crossover 12.4 rad/s  PM 68.6 deg  GM 4.24x (12.6 dB)  spare delay   97 ms
Ziegler-Nichols  crossover 26.5 rad/s  PM 34.4 deg  GM 1.92x ( 5.6 dB)  spare delay   23 ms
SIMC x 4         crossover 49.3 rad/s  PM  5.1 deg  GM 1.06x ( 0.5 dB)  spare delay    2 ms
```

![Bode plot of the wheel loop. Upper panel: gain falls steadily and crosses 0 decibels at 12.4 radians per second; at 52 radians per second it is 12.6 decibels below, marked as the gain margin. Lower panel: phase starts near minus 90 degrees and falls ever faster because of the delay; at crossover it is 69 degrees above minus 180, marked as the phase margin.](figures/bode.svg)

*Figure 7. Bode plot of Trundle's wheel loop with both margins marked.*

#### What's a Good Margin?

A phase margin of **45° to 70°** and a gain margin of **at least 2 (6 dB)**, better 3, are the usual targets. Roughly, PM divided by 100 is the damping ratio, so 60° behaves like $\zeta \approx 0.6$.

The last column deserves a frame on the wall. **Spare delay** is the phase margin converted to time: the extra latency that would push the loop to the edge. Our SIMC loop can absorb about another tenth of a second. Move the controller to a busy computer over Wi-Fi with a 100 ms hiccup, and a perfectly tuned loop starts to shake. Now you know why fast loops live on the microcontroller.

> [!NOTE]
> **Bandwidth and delay set a speed limit.** The crossover can't usefully go much above $1/\theta$. If you need a faster loop, no tuning trick will save you. Remove delay.

> **Try It Yourself (12 mins):** (a) A loop is $L(s) = 5e^{-0.05s}/s$. Find its crossover, phase margin and gain margin by hand. (b) How much more delay could it take? (c) Someone adds a filter that costs 20° at crossover. Is it still a comfortable loop?

### 16. Loops Inside Loops, Feedforward and Motion Profiles

Here's how professionals make things move smoothly, and it has less to do with clever tuning than you'd expect. Give each loop an easy job, tell it what's coming, and never ask for the impossible.

#### Cascaded Control

Don't make one controller turn a position error directly into volts. Stack them:

```mermaid
flowchart TD
    T["Target position"] --> P["Position loop (P)"]
    P -- "speed wanted" --> V["Speed loop (PI)"]
    V -- "current wanted" --> I["Current loop (PI)"]
    I -- "volts" --> M["Motor and load"]
    M -- "current" --> I
    M -- "speed" --> V
    M -- "position" --> P
```

Each inner loop hides the messy details from the one outside. The current loop deals with battery sag, the speed loop deals with friction and load, and the position loop sees something close to ideal: "I ask for a speed and I get it." You also get natural places to put limits, because clamping the speed command limits speed and clamping the current command limits torque.

Two rules: **tune from the inside out,** and make each loop **3 to 10 times slower** than the one it wraps. If an outer loop is as fast as its inner loop, they fight. (Many small robots, ours included, skip the current loop and let the speed loop output volts.)

#### Motion Profiles: Ask for Something Possible

Command a 2 m move by jumping the setpoint and you've asked for infinite speed. The controller saturates, the wheels slip, the boxes fall. Instead, ask for a path through time that respects the limits. The simplest is the **trapezoidal profile**: constant acceleration, cruise, constant deceleration. For distance $D$, top speed $v$ and acceleration $a$:

$$
t_\text{ramp} = \frac{v}{a}, \qquad
t_\text{total} = \frac{D}{v} + \frac{v}{a} \quad \text{if } D \ge \frac{v^2}{a}.
$$

If $D < v^2/a$ there's no room to reach top speed, and the profile becomes a triangle with peak speed $\sqrt{Da}$. A 2 m move at 0.6 m/s and 0.4 m/s² takes $3.33 + 1.5 = 4.83$ s. An **S-curve** also limits **jerk**, the rate of change of acceleration, which is what makes tall loads wobble and passengers spill coffee.

The profile gives you position, speed *and* acceleration at every instant, and those are exactly what feedforward needs. Compare a naive step with a profiled move, on the full simulated robot:

```python
import numpy as np
from controllers import PID, trapezoid
from robot import Robot, NOMINAL as p

def move(profiled, D=2.0, dt=0.01):
    bot, wheels = Robot((1, 0.8, 0)), [PID(1.0, 5.6, dt=dt, limit=12) for _ in range(2)]
    last, speed, start = bot.encoders(), np.zeros(2), bot.x
    peak_amps = worst = top = 0.0
    for k in range(700):
        t = k * dt
        want, v_ff = trapezoid(t, D, 0.6, 0.4)[:2] if profiled else (D, 0.0)
        counts = bot.encoders()
        speed += 0.4 * ((counts - last) * 2 * np.pi / p.counts_per_rev / dt - speed)
        last = counts
        travelled = counts.mean() * 2 * np.pi / p.counts_per_rev * p.wheel_r
        v_cmd = v_ff + 3.0 * (want - travelled)                       # position loop: P + feedforward
        w_cmd = v_cmd / p.wheel_r
        volts = [c.update(w_cmd, s, p.kt * p.ratio * w_cmd) for c, s in zip(wheels, speed)]
        for _ in range(10):
            bot.step(np.array(volts), dt / 10)
            peak_amps = max(peak_amps, np.abs(bot.amps).max())
        top = max(top, bot.x - start)
        worst = max(worst, abs(want - (bot.x - start)))
    return peak_amps, worst, top - D, bot.x - start - D

for name, profiled in (("step", False), ("profile", True)):
    amps, worst, over, final = move(profiled)
    print(f"{name:8} peak {amps:4.1f} A, worst tracking error {worst*100:5.1f} cm, "
          f"overshoot {abs(over)*100:3.1f} cm, final error {abs(final)*100:3.1f} cm")
```

```text
step     peak  8.0 A, worst tracking error 200.0 cm, overshoot 0.0 cm, final error 0.0 cm
profile  peak  0.8 A, worst tracking error   1.1 cm, overshoot 0.0 cm, final error 0.0 cm
```

![Three stacked charts of a two-meter move over five seconds: position rises along a smooth S shape, speed is a trapezoid that climbs for 1.5 seconds, cruises at 0.6 meters per second and falls again, and acceleration is plus 0.4, then zero, then minus 0.4.](figures/profile.svg)

*Figure 8. A trapezoidal profile for a 2 m move. Position, speed and acceleration all come from the same formula, so they always agree.*

The controller gains are identical in the two runs. The only change is that we stopped asking for the impossible, and the peak current fell to a tenth of its former value. That also cures the brownout from Section 7.

> [!TIP]
> **When a loop performs badly, look at the setpoint before the gains.** A smooth request and decent feedforward beat heroic tuning nearly every time.

> **Try It Yourself (10 mins):** (a) How long does a 0.5 m move take with $v = 0.6$ m/s and $a = 0.4$ m/s²? Check first whether it's a triangle. (b) An arm must turn 90° with a limit of 2 rad/s and 4 rad/s². How long? (c) In the code, remove the feedforward (`v_ff = 0` with the profile still on). What happens to the worst tracking error, and can you predict it from the position gain of 3 per second?

### 17. State Space, LQR and Observers

PID handles one input and one output. Balance a broom on a cart, though, and you have one motor and *two* things to look after: the broom's angle and the cart's position. That's where **state space** comes in. It's the same physics, written as matrices, and it scales.

#### State: Everything You Need to Know Right Now

The **state** $\mathbf{x}$ is the shortest list of numbers that, together with future inputs, determines the future. For a cart with a pole: cart position, cart speed, pole angle, pole rate. The model becomes

$$
\dot{\mathbf{x}} = A\mathbf{x} + B\mathbf{u}, \qquad \mathbf{y} = C\mathbf{x},
$$

where $A$ says how the state evolves on its own, $B$ how the inputs push it, and $C$ what your sensors see. The poles from Section 14 are simply the eigenvalues of $A$.

For a cart of mass $M = 1$ kg with a point mass $m = 0.2$ kg on a light rod of length $\ell = 0.5$ m, balanced near upright (angle $\varphi$ from vertical, small, positive leaning toward $+x$), Newton gives

$$
\ddot x = \frac{F - mg\varphi}{M}, \qquad
\ddot\varphi = \frac{(M + m)g\varphi - F}{M\ell}.
$$

The $+\varphi$ in the second equation is the falling: the more it leans, the faster it leans.

#### LQR: Say What You Care About

With **full-state feedback**, $\mathbf{u} = -K\mathbf{x}$, you could place the poles wherever you like. But where *should* they go? The **linear-quadratic regulator** turns that around. You state how much you dislike each error and each unit of effort, and it computes the best $K$. It minimizes

$$
J = \int_0^\infty \left(\mathbf{x}^\top Q\,\mathbf{x} + \mathbf{u}^\top R\,\mathbf{u}\right)dt.
$$

A handy starting point, **Bryson's rule**: set each diagonal entry of $Q$ to one over the square of the largest error you'd accept, and do the same for $R$ with the largest effort. SciPy solves the rest (the *algebraic Riccati equation*, which you may treat as a button).

#### Observers: Knowing What You Can't Measure

LQR wants all four states. Suppose you only have encoders for position and angle. An **observer** runs a copy of the model alongside the real thing, and nudges the copy with the difference between what the sensors say and what the copy predicted:

$$
\dot{\hat{\mathbf{x}}} = A\hat{\mathbf{x}} + B\mathbf{u} + L(\mathbf{y} - C\hat{\mathbf{x}}).
$$

It estimates speeds without ever differentiating a noisy signal. If you choose $L$ by weighing sensor noise against model error, you get the steady-state **Kalman filter**, and Section 18 builds that from scratch. LQR plus a Kalman filter is called **LQG**.

Now balance the real (nonlinear) equations of motion with a controller that has only noisy position and angle readings:

```python
import numpy as np
from scipy.linalg import solve_continuous_are
M, m, l, g = 1.0, 0.2, 0.5, 9.81
A = np.array([[0, 1, 0, 0], [0, 0, -m*g/M, 0], [0, 0, 0, 1], [0, 0, (M+m)*g/(M*l), 0]])
B = np.array([[0], [1/M], [0], [-1/(M*l)]])
C = np.array([[1.0, 0, 0, 0], [0, 0, 1, 0]])

Q = np.diag([1/0.5**2, 1/1.0**2, 1/0.2**2, 1/1.0**2])        # Bryson: 0.5 m, 1 m/s, 0.2 rad, 1 rad/s
R = np.array([[1/10.0**2]])                                    # 10 N
K = np.linalg.solve(R, B.T @ solve_continuous_are(A, B, Q, R))
W, V = np.diag([1e-6, 1e-2, 1e-6, 1e-2]), np.diag([0.002**2, 0.005**2])   # model, sensor noise
L = solve_continuous_are(A.T, C.T, W, V * 0.002) @ C.T @ np.linalg.inv(V * 0.002)
print("K =", np.round(K[0], 1))
print("open-loop poles  ", np.round(np.sort(np.linalg.eigvals(A).real), 2))
print("closed-loop poles", np.round(np.sort_complex(np.linalg.eigvals(A - B @ K)), 2))

def balance(lean_deg, seconds=8.0, dt=0.002, seed=1):
    rng = np.random.default_rng(seed)
    x, est, peak = np.array([0, 0, np.radians(lean_deg), 0.0]), np.zeros(4), 0.0
    for _ in range(int(seconds / dt)):
        y = C @ x + rng.normal(0, [0.002, 0.005])
        u = float(np.clip(-K[0] @ est, -20, 20))
        est = est + (A @ est + B[:, 0] * u + L @ (y - C @ est)) * dt
        s, c = np.sin(x[2]), np.cos(x[2])                      # the full nonlinear physics
        xdd = (u + m * l * x[3]**2 * s - m * g * s * c) / (M + m * s * s)
        x = x + np.array([x[1], xdd, x[3], (g * s - xdd * c) / l]) * dt
        peak = max(peak, abs(x[0]))
        if abs(x[2]) > np.pi / 2:
            return "fell over"
    return f"balanced: cart moved up to {peak:.2f} m, final lean {np.degrees(abs(x[2])):.2f} deg"

for lean in (5, 15, 45, 50):
    print(f"start leaning {lean:2d} deg -> {balance(lean)}")
```

```text
K = [ -20.   -23.7 -125.4  -27.4]
open-loop poles   [-4.85  0.    0.    4.85]
closed-loop poles [-22.77+0.j   -4.98+0.j   -1.63-0.9j  -1.63+0.9j]
start leaning  5 deg -> balanced: cart moved up to 0.09 m, final lean 0.04 deg
start leaning 15 deg -> balanced: cart moved up to 0.26 m, final lean 0.04 deg
start leaning 45 deg -> balanced: cart moved up to 1.90 m, final lean 0.04 deg
start leaning 50 deg -> fell over
```

The open-loop poles include a positive one: that's the falling. LQR moves every pole into the left half. It works from surprisingly large leans even though the model assumed small angles. Then, between 45° and 50°, it suddenly doesn't, because the linear model and the 20 N force limit have both run out. A linear controller is a promise made near one operating point.

(The factor of 0.002 in the code converts per-sample sensor noise to the continuous-time value the equation wants, by multiplying by the time step.)

#### Where You'll See This

Drones, balancing robots, rocket landings, and the trajectory-following layers of arms use LQR or its big sibling, **model predictive control (MPC)**. MPC re-solves a short-horizon optimization at every tick and can respect hard limits ("never exceed 20 N, never enter the rack"). It needs more computing power, and it's now common on legged robots and cars.

> **Try It Yourself (12 mins):** (a) Which of the four gains in $K$ would you expect to grow if you halved the acceptable angle error in Bryson's rule? Try it. (b) Make effort expensive: change 10 N to 1 N. What happens to the closed-loop poles? (c) Section 11's motor is a one-state system. Write its $A$ and $B$ as numbers.

## Part 4: Where Am I, and How Do I Get There?

### 18. The Kalman Filter, from Scratch

You wake at night in a dark hotel room and walk to the bathroom. You count steps (a prediction that gets less certain with every step), then your hand touches the door frame (a measurement), and suddenly you know where you are again. You trusted your steps a bit, the door frame a lot, and combined them. That's a Kalman filter.

#### Two Steps, Forever

The filter keeps two things: an **estimate** $\mathbf{x}$ and its **covariance** $P$, an honest statement of how wrong the estimate might be.

```mermaid
flowchart LR
    P["Predict: move the estimate with the model, and grow the uncertainty"] --> U["Update: compare with a sensor, and shrink the uncertainty"]
    U --> P
```

In one dimension it's just a weighted average. If your prediction has variance $P$ and the sensor has variance $R$, then

$$
K = \frac{P}{P + R}, \qquad
x \leftarrow x + K(z - x), \qquad
P \leftarrow (1 - K)P.
$$

$K$ is the **Kalman gain**. Unsure of yourself ($P$ large)? $K$ is near 1 and you believe the sensor. Noisy sensor ($R$ large)? $K$ is near 0 and you mostly ignore it. For example, you think you're at 10.0 m with a standard deviation of 0.4 m, and a sensor with standard deviation 0.2 m says 10.5 m. Then $K = 0.16/(0.16 + 0.04) = 0.8$, the new estimate is $10.4$ m and the new standard deviation is $\sqrt{0.2 \times 0.16} = 0.18$ m, better than either source alone.

#### The Matrix Version

With several states it's the same idea in matrices. $F$ is the model that moves the state forward, $Q$ is the uncertainty added per step, $H$ says what the sensor would read for a given state, and $R$ is the sensor noise:

$$
\begin{aligned}
\text{predict:}\quad & \mathbf{x} \leftarrow F\mathbf{x}, & P &\leftarrow FPF^\top + Q \\
\text{update:}\quad & \mathbf{y} = \mathbf{z} - H\mathbf{x}, & S &= HPH^\top + R \\
& K = PH^\top S^{-1}, & \mathbf{x} &\leftarrow \mathbf{x} + K\mathbf{y}, \quad P \leftarrow (I - KH)P
\end{aligned}
$$

$\mathbf{y}$ is the **innovation**, the surprise. $S$ is how much surprise you should expect. Remember those two; they decide the robot's fate in Section 31.

The matrices buy you something remarkable: the filter can estimate things you never measured. Here a cart speeds up and slows down, and a rangefinder measures only its *position*, with 5 cm of noise. The state is position and speed:

```python
import numpy as np
rng = np.random.default_rng(3)
dt, n, sensor_sigma, accel_sigma = 0.05, 400, 0.05, 1.0

t = np.arange(n) * dt
true_v = 0.6 * np.sin(0.6 * t)
true_x = np.cumsum(true_v) * dt
z = true_x + rng.normal(0, sensor_sigma, n)

F = np.array([[1, dt], [0, 1]])
G = np.array([dt**2 / 2, dt])                       # how a random acceleration enters
Q = np.outer(G, G) * accel_sigma**2
H = np.array([[1.0, 0.0]])
R = np.array([[sensor_sigma**2]])

x, P = np.zeros(2), np.diag([1.0, 1.0])
est, sig = [], []
for k in range(n):
    x, P = F @ x, F @ P @ F.T + Q                   # predict
    S = H @ P @ H.T + R                             # update
    K = P @ H.T @ np.linalg.inv(S)
    x = x + K @ (z[k] - H @ x)
    P = (np.eye(2) - K @ H) @ P
    est.append(x)
    sig.append(np.sqrt(np.diag(P)))
est, sig = np.array(est), np.array(sig)

rms = lambda e: np.sqrt(np.mean(e[40:]**2))
avg = np.convolve(z, np.ones(10) / 10)[:n]          # a 10-sample moving average, for comparison
print(f"position rms: raw {rms(z-true_x)*100:.1f} cm, moving average {rms(avg-true_x)*100:.1f} cm, "
      f"Kalman {rms(est[:,0]-true_x)*100:.1f} cm")
print(f"speed rms:    differencing {rms(np.gradient(z, dt)-true_v):.2f} m/s, Kalman {rms(est[:,1]-true_v):.2f} m/s")
inside = np.mean(np.abs(est[40:, 0] - true_x[40:]) < 2 * sig[40:, 0])
print(f"true position within 2 sigma: {inside:.0%} of the time")
```

```text
position rms: raw 5.0 cm, moving average 10.2 cm, Kalman 2.5 cm
speed rms:    differencing 0.70 m/s, Kalman 0.09 m/s
true position within 2 sigma: 97% of the time
```

![Upper panel: position over twenty seconds, with scattered gray measurement dots around a solid line for the Kalman estimate that hugs the dashed true path. Lower panel: speed, where simple differencing gives a wildly jagged gray trace and the Kalman estimate follows the dashed true speed smoothly.](figures/kalman.svg)

*Figure 9. The filter never measured speed. It worked it out from the positions and the model.*

The moving average is *worse* than the raw data, because it lags behind a moving target. The Kalman filter predicts first, so it doesn't.

#### Tuning Q and R

$R$ is easy: measure it, by logging a stationary sensor. $Q$ is where judgment lives. It means "how wrong can my model be per step?" If it's too small the filter becomes stubborn, ignores its sensors and drifts away with great confidence. If it's too large it chases noise. The cart's real acceleration never exceeds 0.36 m/s², yet the code uses 1.0. That's deliberate: the filter assumes a fresh random push at every step, while the real cart leans the same way for seconds at a time, and those errors add up instead of canceling. Most filters need a $Q$ somewhat larger than the physics suggests.

**The test that matters** is the last printed line. If the filter says "±2 cm," the truth should be inside its 2-sigma band about 95% of the time. Much less and the filter is **overconfident**, which is by far the more dangerous failure. With real sensors you usually don't have the truth, but you can check the innovations: they should look random, average to zero, and have about the size that $S$ predicts.

> **Try It Yourself (12 mins):** (a) By hand: a prediction of 5.0 m with $\sigma = 0.3$, and a sensor reading of 5.6 m with $\sigma = 0.3$. What are $K$, the new estimate and the new $\sigma$? (b) In the code, set `accel_sigma` to 0.4, then to 0.02. What happens to the position error and to the "within 2 sigma" line? (c) Then try 10. Which mistake would you rather make?

### 19. The Extended Kalman Filter, in Outline

The Kalman filter assumes straight-line math. Robots turn, and turning brings in sines and cosines. The **extended Kalman filter (EKF)** has a cheerful answer: keep the true nonlinear functions for the estimate, and use their *slopes* at the current estimate for the uncertainty.

- Predict the state with the real motion function, $\mathbf{x} \leftarrow f(\mathbf{x}, \mathbf{u})$, and the covariance with the Jacobian $F = \partial f/\partial\mathbf{x}$.
- Predict the sensor with the real measurement function $h(\mathbf{x})$, and use its Jacobian $H = \partial h/\partial\mathbf{x}$ for the gain.

A **Jacobian** is a table of slopes: how much does each output change if I nudge each input? For a robot at $(x, y, \theta)$ driving a short distance $d$ while turning $\Delta\theta$, moving "forward" means $(d\cos\theta, d\sin\theta)$. Nudge the heading and the landing point moves sideways by $d$ times the nudge, and that's the only interesting entry in $F$:

$$
F = \begin{pmatrix} 1 & 0 & -d\sin\theta \\ 0 & 1 & d\cos\theta \\ 0 & 0 & 1 \end{pmatrix}.
$$

It says something important in matrix language: **heading errors turn into position errors as you drive.** One degree of heading error costs 1.7 cm per meter, forever, until something corrects it.

#### Seeing a Tag

A camera sees a tag at a known place $(t_x, t_y)$ and reports a range and bearing. The prediction is

$$
h(\mathbf{x}) = \begin{pmatrix} \sqrt{(t_x - x)^2 + (t_y - y)^2} \\ \operatorname{atan2}(t_y - y,\ t_x - x) - \theta \end{pmatrix}.
$$

One sighting gives two numbers, and we have three unknowns, so a single tag can't fix everything at once. It doesn't have to. The filter takes whatever information there is and shrinks the uncertainty in *those* directions. Watch what one sighting does, with the `EKF` class from the project code:

```python
import math
import numpy as np
from estimate import EKF

ekf = EKF((4.0, 3.0, 0.0), sigma=(0.30, 0.30, 0.10, 0.01))      # fairly lost
tag = np.array([7.0, 3.5])
true = np.array([4.25, 2.85, 0.06])                              # where it really is
dx, dy = tag - true[:2]
show = lambda s: print(f"{s:14} x {ekf.x[0]:.2f}±{ekf.P[0,0]**.5:.2f}  y {ekf.x[1]:.2f}±{ekf.P[1,1]**.5:.2f}  "
                       f"heading {ekf.x[2]:+.3f}±{ekf.P[2,2]**.5:.3f}")
show("before")
ekf.update_tag(tag, math.hypot(dx, dy), math.atan2(dy, dx) - true[2])
show("after tag 1")
tag2 = np.array([5.0, 6.0])
dx, dy = tag2 - true[:2]
ekf.update_tag(tag2, math.hypot(dx, dy), math.atan2(dy, dx) - true[2])
show("after tag 2")
print("truth          x 4.25       y 2.85       heading +0.060")
```

```text
before         x 4.00±0.30  y 3.00±0.30  heading +0.000±0.100
after tag 1    x 4.21±0.07  y 3.02±0.21  heading -0.003±0.071
after tag 2    x 4.22±0.06  y 2.86±0.06  heading +0.050±0.023
truth          x 4.25       y 2.85       heading +0.060
```

The first tag is ahead of the robot, so it nails $x$ (the distance along the line of sight). It can't tell "I'm a bit to the right" from "I'm turned a bit left," so $y$ and heading improve only a little. A second tag in another direction settles that. **Tags in different directions are worth far more than several in a row.**

#### Practical Rules

- **Wrap the bearing innovation** (Section 3), or one sighting near ±180° will destroy the estimate.
- **Check your Jacobians numerically.** Nudge each state by a millionth, difference the outputs, compare. The project's tests do this for the motion step. Most broken EKFs have a sign error in a Jacobian.
- **Gate the outliers.** Before using a measurement, compute how surprising it is, $\mathbf{y}^\top S^{-1}\mathbf{y}$ (the squared **Mahalanobis distance**). For two numbers, a value over 13.8 should happen only once in a thousand times, so it's probably a misread tag. Throw it away. Then read Section 31 to learn how this sensible rule can kill you.
- **Estimate your biases.** Trundle's EKF has a fourth state, the gyro bias, and learns it while driving.

The EKF's cousins are the **unscented** Kalman filter (UKF), which pushes a handful of sample points through the real functions instead of using slopes, and the **particle filter**, which carries hundreds of guesses and lets the bad ones die. Particle filters can answer "I have no idea where I am," which an EKF can't, because it holds only one guess.

> **Try It Yourself (10 mins):** (a) How far sideways does a 2° heading error put you after 6 m? (b) A tag sighting has innovation (0.30 m, 0.02 rad) and $S$ is diagonal with standard deviations 0.10 m and 0.02 rad. Compute the squared Mahalanobis distance. Accept or reject at 13.8? (c) In the code, move the second tag to `[8.0, 3.6]`, nearly behind the first. How well is $y$ known now?

### 20. Driving on Two Wheels: Kinematics, Odometry and Drift

**Kinematics** is the geometry of motion without the forces. For a differential-drive robot it's delightfully short.

#### From Wheels to Robot, and Back

With wheel surface speeds $v_L$ and $v_R$ and a distance $b$ between the wheels (the **track**):

$$
v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{b},
\qquad\text{and back:}\qquad
v_L = v - \frac{\omega b}{2}, \quad v_R = v + \frac{\omega b}{2}.
$$

Equal speeds: straight ahead. Opposite speeds: spin on the spot. In between, the robot drives a circle of radius $v/\omega$. What it can't do is slide sideways. That restriction has a fancy name, **nonholonomic**, and it's why parallel parking is a puzzle.

#### Odometry: Adding Up Small Steps

Read the encoders, work out how far each wheel rolled ($\Delta_L$, $\Delta_R$), then step the pose forward:

$$
d = \frac{\Delta_R + \Delta_L}{2}, \quad \Delta\theta = \frac{\Delta_R - \Delta_L}{b}, \quad
\begin{aligned} x &\mathrel{+}= d\cos(\theta + \tfrac{\Delta\theta}{2}) \\ y &\mathrel{+}= d\sin(\theta + \tfrac{\Delta\theta}{2}) \\ \theta &\mathrel{+}= \Delta\theta. \end{aligned}
$$

Using the heading halfway through the step (the $\Delta\theta/2$) costs nothing and is noticeably better than using the old one.

This is **dead reckoning**, sailors' navigation by speed, heading and clock. It's smooth, fast, cheap, and its error grows without limit. There are two kinds of error:

- **Systematic:** one wheel slightly bigger, a track width measured slightly wrong. Same every run, so you can *calibrate it out*.
- **Random:** bumps, slips, dust. Different every run, so you can only bound it with other sensors.

The way to separate them is an old and good test, known as **UMBmark** (from Johann Borenstein and Liqiang Feng at the University of Michigan): drive a square clockwise, then counterclockwise, several times each. Systematic errors make two tight clusters of end points. Random errors spread the clusters. Here's the clean version, with a 0.6% difference between the wheels and a track that's 1% wider than the code believes:

```python
import math
import numpy as np

def square(direction, r_left, r_right, track, side=4.0, r=0.05, b=0.36):
    """The robot THINKS it drives a perfect square. Return where it really ends up."""
    x = y = th = 0.0
    legs = [(side / r, side / r)] + [(-direction * (math.pi/2) * b/2 / r, direction * (math.pi/2) * b/2 / r)]
    for left, right in legs * 4:                       # wheel turns, in radians
        for _ in range(200):
            dl, dr = left / 200 * r_left, right / 200 * r_right
            d, dth = (dl + dr) / 2, (dr - dl) / track
            x, y, th = x + d * math.cos(th + dth/2), y + d * math.sin(th + dth/2), th + dth
    return x, y, math.degrees(math.remainder(th, 2 * math.pi))

for name, args in (("perfect robot", (0.05, 0.05, 0.36)),
                   ("wheels differ 0.6%", (0.05015, 0.04985, 0.36)),
                   ("track 1% wider", (0.05, 0.05, 0.3636)),
                   ("both", (0.05015, 0.04985, 0.3636))):
    ccw, cw = square(+1, *args), square(-1, *args)
    print(f"{name:20} CCW ends ({ccw[0]:+.2f}, {ccw[1]:+.2f}) m, {ccw[2]:+5.1f} deg   "
          f"CW ends ({cw[0]:+.2f}, {cw[1]:+.2f}) m, {cw[2]:+5.1f} deg")
```

```text
perfect robot        CCW ends (+0.00, -0.00) m,  +0.0 deg   CW ends (+0.00, +0.00) m,  -0.0 deg
wheels differ 0.6%   CCW ends (-0.47, +0.62) m, -15.3 deg   CW ends (+0.58, +0.44) m, -15.3 deg
track 1% wider       CCW ends (-0.12, +0.13) m,  -3.6 deg   CW ends (-0.12, -0.13) m,  +3.6 deg
both                 CCW ends (-0.56, +0.77) m, -18.7 deg   CW ends (+0.43, +0.35) m, -11.6 deg
```

![Two square paths starting at the same corner. The dashed square is where the robot thinks it went, returning exactly to the start. The solid path is where it really went, each side bending slightly, ending well away from the start with the gap marked by an arrow.](figures/odometry.svg)

*Figure 10. A 4 m square (16 m of driving) by dead reckoning, with the "both" errors above. The gap comes from wheels that differ by 0.6%.*

A 0.6% wheel difference, about 0.3 mm of radius, is enough to miss by more than half a meter after 16 m. Notice how the two directions behave differently: for one of them the errors partly cancel. If you had tested only that direction, you'd have declared victory.

#### Calibrating in Ten Minutes

1. **Distance:** drive a measured 5 m straight, compare with what the odometry says, and scale the wheel radius.
2. **Wheel difference:** drive straight for 5 m and measure the sideways drift. Adjust the ratio of the two radii until it goes away.
3. **Track:** spin ten full turns on the spot and compare. The effective track isn't what your ruler says, because the tire touches the floor over a width.

Then let a gyro handle heading, since it doesn't care about wheel size.

> **Try It Yourself (10 mins):** (a) Trundle ($b = 0.36$ m) wants $v = 0.5$ m/s and $\omega = 1.0$ rad/s. What are the two wheel speeds in m/s and rad/s, and what circle does it drive? (b) Your robot commands ten turns and really makes 9.8. The code uses $b = 0.36$ m. What track should it use? (c) A straight 5 m drive drifts 10 cm to the left. Which wheel is bigger?

### 21. Arms: Reach, Jacobians and Singularities

Arms have joints instead of wheels, and a different set of headaches. *The "Pro Enough" Guide to 3D Math & Transformations* covers building poses out of matrices, and solving for joint angles in its Section 29. We'll recap that for two joints, then go where robots need to go: speed, force, and the places where arms misbehave.

#### Forward and Inverse Kinematics

For a flat arm with link lengths $L_1, L_2$ and joint angles $q_1, q_2$ (the second measured from the first link), the hand is at

$$
x = L_1\cos q_1 + L_2\cos(q_1 + q_2), \qquad y = L_1\sin q_1 + L_2\sin(q_1 + q_2).
$$

That's **forward kinematics** (FK): always one answer. **Inverse kinematics** (IK) goes the other way: with $D^2 = x^2 + y^2$,

$$
\cos q_2 = \frac{D^2 - L_1^2 - L_2^2}{2L_1L_2}, \qquad
q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(L_2\sin q_2,\ L_1 + L_2\cos q_2).
$$

The two signs of $q_2$ give elbow-up and elbow-down. No solution means "out of reach."

#### The Jacobian: From Joint Speeds to Hand Speeds

How fast does the hand move when the joints turn? Differentiate the FK and you get a matrix that depends on the pose:

$$
\begin{pmatrix} \dot x \\ \dot y \end{pmatrix} = J(q)\begin{pmatrix} \dot q_1 \\ \dot q_2 \end{pmatrix},
\qquad
J = \begin{pmatrix} -L_1s_1 - L_2s_{12} & -L_2s_{12} \\ L_1c_1 + L_2c_{12} & L_2c_{12} \end{pmatrix},
$$

where $s_{12} = \sin(q_1 + q_2)$ and so on. It does two jobs. Turned upside down, $\dot q = J^{-1}\dot x$ tells you how to turn the joints so the hand moves in a straight line. Transposed, $\tau = J^\top F$ tells you the joint torques needed to push on the world with a force $F$.

#### Singularities: Where Arms Lock Up

The determinant of this Jacobian is $L_1L_2\sin q_2$. When the arm is straight ($q_2 = 0$) it's zero and $J$ can't be inverted. Straighten your own arm toward a wall and try to move your hand *farther*: you can't, at any joint speed. That's a **singularity**. The trouble starts well before the exact pose, because the joint speeds required grow without limit as you approach it:

```python
import numpy as np
L1, L2 = 0.4, 0.3

def fk(q):
    return np.array([L1*np.cos(q[0]) + L2*np.cos(q[0]+q[1]), L1*np.sin(q[0]) + L2*np.sin(q[0]+q[1])])

def ik(x, y, elbow=1):
    c = (x*x + y*y - L1**2 - L2**2) / (2*L1*L2)
    if abs(c) > 1:
        return None                                    # out of reach
    q2 = elbow * np.arccos(c)
    return np.array([np.arctan2(y, x) - np.arctan2(L2*np.sin(q2), L1 + L2*np.cos(q2)), q2])

def jacobian(q):
    s1, c1, s12, c12 = np.sin(q[0]), np.cos(q[0]), np.sin(q.sum()), np.cos(q.sum())
    return np.array([[-L1*s1 - L2*s12, -L2*s12], [L1*c1 + L2*c12, L2*c12]])

for x in (0.45, 0.60, 0.68, 0.695, 0.6999):
    q = ik(x, 0.0)
    J = jacobian(q)
    plain = np.linalg.solve(J, [0.1, 0.0])                       # hand outward at 0.1 m/s
    damped = J.T @ np.linalg.solve(J @ J.T + 0.05**2 * np.eye(2), [0.1, 0.0])
    print(f"reach {x:.4f} m: elbow {np.degrees(q[1]):5.1f} deg, joint speeds {np.abs(plain).max():6.2f} rad/s, "
          f"damped {np.abs(damped).max():.2f} rad/s")
q = ik(0.45, 0.0)
print("IK check:", np.round(fk(q), 6), " torques for 10 N downward:", np.round(jacobian(q).T @ [0, -10], 2), "N m")
```

```text
reach 0.4500 m: elbow 101.4 deg, joint speeds   0.38 rad/s, damped 0.37 rad/s
reach 0.6000 m: elbow  62.7 deg, joint speeds   0.56 rad/s, damped 0.52 rad/s
reach 0.6800 m: elbow  27.7 deg, joint speeds   1.22 rad/s, damped 0.85 rad/s
reach 0.6950 m: elbow  13.8 deg, joint speeds   2.42 rad/s, damped 0.89 rad/s
reach 0.6999 m: elbow   2.0 deg, joint speeds  17.08 rad/s, damped 0.20 rad/s
IK check: [ 0.45 -0.  ]  torques for 10 N downward: [-4.5  -1.47] N m
```

![Left: a two-link arm in three poses reaching along a horizontal line, from well bent to almost straight, each with an ellipse at the hand showing how fast it can move in each direction. The ellipse is fat when bent and collapses to a thin vertical sliver when straight. Right: the joint speed needed to move the hand outward at 0.1 meters per second shoots up as the reach nears 0.7 meters; the damped version, dashed, levels off and returns to zero.](figures/arm.svg)

*Figure 11. The arm losing a direction. Near full reach the hand can barely move outward, however fast the joints turn.*

The **damped least-squares** version, $J^\top(JJ^\top + \lambda^2I)^{-1}$, gives up some accuracy near a singularity and keeps the joint speeds sane. It's the standard trick, and you'll find it in most IK libraries.

The rest of the advice is geometric. Place the arm so the work happens in the middle of its reach, elbow bent. Watch the wrist too: six-joint arms also have a singularity when two wrist axes line up, and it shows up in the middle of the workspace, where nobody expects it.

> **Try It Yourself (12 mins):** (a) For this arm, find $q_1$ and $q_2$ (elbow = +1) for the hand at (0.3, 0.4), and check them with FK. (b) What are the largest and smallest reach? (c) The last line prints the torques needed to push down with 10 N at a reach of 0.45 m. Why is the shoulder torque exactly 4.5 N·m in size?

### 22. Maps and SLAM

To plan a route you need a map. To make a map you need to know where you were when you saw things. To know where you are, you need a map. Welcome to **SLAM: simultaneous localization and mapping**, the field's favorite chicken-and-egg problem.

#### Occupancy Grids

The simplest useful map is graph paper. Each cell holds how likely it is to be occupied. When a range reading comes in, every cell the beam passed through becomes a bit more likely to be *free*, and the cell where it ended becomes more likely to be *occupied*. Doing this in **log-odds**, $\ell = \ln\frac{p}{1-p}$, turns the probability update into plain addition:

```python
import math
import numpy as np
from robot import World

world, cell = World(), 0.1
logodds = np.zeros((120, 80))
rng = np.random.default_rng(0)
HIT, MISS = 2.5, -0.4                                    # evidence per beam (a hit says more)

def scan(x, y, heading, beams=180, max_range=6.0):
    for k in range(beams):
        a = heading + 2 * math.pi * k / beams
        r = world.ray(x, y, a, max_range)
        hit = r < max_range
        r += rng.normal(0, 0.02)
        for d in np.arange(0, r - cell / 2, cell / 2):   # cells the beam crossed
            i, j = int((x + d*math.cos(a)) / cell), int((y + d*math.sin(a)) / cell)
            if 0 <= i < 120 and 0 <= j < 80:
                logodds[i, j] += MISS / 2              # half steps, so about MISS per cell
        i, j = int((x + r*math.cos(a)) / cell), int((y + r*math.sin(a)) / cell)
        if hit and 0 <= i < 120 and 0 <= j < 80:
            logodds[i, j] += HIT

for x, y in ((1, 0.8), (1, 3.2), (3, 3.2), (5, 3.2), (7, 3.4), (7, 5.7), (10, 5.8), (10, 2), (7, 0.8), (4, 0.8), (4, 5.6)):
    scan(x, y, 0.0)

logodds = np.clip(logodds, -8, 8)
p = 1 - 1 / (1 + np.exp(logodds))
truth = np.array([[world.distance((i+.5)*cell, (j+.5)*cell) for j in range(80)] for i in range(120)])
seen = np.abs(logodds) > 1
open_floor = seen & (truth > 0.1)
print(f"open floor observed: {seen[truth > 0.1].mean():.0%}, deep inside racks: {seen[truth < -0.15].mean():.0%}")
print(f"open-floor cells correctly marked free: {np.mean(p[open_floor] < 0.5):.1%}")
```

```text
open floor observed: 79%, deep inside racks: 0%
open-floor cells correctly marked free: 100.0%
```

![Occupancy grid of the warehouse seen from above. Open floor is light, the outlines of four racks and the outer walls are dark, and the insides of the racks, plus the strip behind the top one, stay mid-gray because no beam ever reached them. Small crosses mark the eleven places where the robot scanned.](figures/occupancy.svg)

*Figure 12. A map built from eleven simulated lidar scans at known poses. Mid-gray means "never seen," which isn't the same as "empty."*

That last distinction matters. A careless planner treats unknown as free and drives into the inside of a wall.

We cheated, of course: the poses were known exactly. In real life they come from odometry, which drifts, and the map smears.

#### Closing the Loop

Modern SLAM is mostly **graph optimization**. Every pose is a node. Every measurement ("odometry says I moved 1.1 m," "this scan matches that one, so I'm back at the start") is a spring between two nodes. Then you let the springs settle, which is a least-squares problem. Here's the entire idea in one dimension: a robot walks around a 4 m corridor loop in four steps, its odometry reads 10% long, and then it *recognizes its starting place*:

```python
import numpy as np
odometry = [1.1, 1.1, 1.1, 1.1]                   # each step was really 1.0 m
rows, rhs, weight = [], [], []
def spring(a, b, measured, sigma):                # "pose b minus pose a should equal measured"
    row = np.zeros(5); row[b] += 1; row[a] -= 1
    rows.append(row); rhs.append(measured); weight.append(1 / sigma)
for i, d in enumerate(odometry):
    spring(i, i + 1, d, sigma=0.10)
spring(0, 4, 4.0, sigma=0.01)                     # loop closure: once around is 4.0 m
rows.append(np.eye(5)[0]); rhs.append(0.0); weight.append(1e3)     # pin the first pose at 0
W = np.array(weight)
x = np.linalg.lstsq(np.array(rows) * W[:, None], np.array(rhs) * W, rcond=None)[0]
print("dead reckoning:", np.round(np.cumsum([0] + odometry), 2))
print("after closure: ", np.round(x, 3))
```

```text
dead reckoning: [0.  1.1 2.2 3.3 4.4]
after closure:  [-0.     1.     2.     3.001  4.001]
```

One recognition at the end repaired *every* pose along the way, by sharing out the blame. That's the magic of **loop closure**. It's also the danger: a *false* recognition (two aisles that look identical) bends the whole map into nonsense, so good systems check closures carefully.

#### What People Actually Use

For a 2D indoor robot with a lidar, **slam_toolbox** is the usual choice with ROS 2: drive around once, save the map, and from then on *localize* against it (a particle filter called **AMCL** is the classic). Camera-based systems (**visual SLAM**, visual-inertial odometry) run in phones, headsets and drones. If you control the building, a few printed tags beat all of it for reliability per hour of effort.

> **Try It Yourself (8 mins):** (a) A cell starts at $p = 0.5$ and gets three hits, worth +0.85 each in some other map. What's its probability? (b) Then a person walks away and it gets six misses of −0.4. Now what? (c) In the pose-graph code, set the loop closure's sigma to 0.5 (a vague recognition). Predict whether the last pose ends up nearer 4.0 or 4.4, then check.

### 23. Planning a Route: A* and RRT

You have a map and a goal. Now find a way through. Planning comes in two flavors: search a grid, or throw darts.

#### First, Fatten the Obstacles

A robot isn't a point, but a planner is much simpler if you pretend that it is. So grow every obstacle by the robot's radius plus a safety margin, then plan for a point. This is called working in **configuration space**, and the grown map is often called a **costmap**. Trundle has a radius of 0.24 m, and we inflate by 0.38 m, which leaves 14 cm for errors in tracking and localization. Remember where that number comes from: **your planning margin has to be bigger than the error of everything below it.**

#### A*: Dijkstra with a Sense of Direction

**Dijkstra's algorithm** spreads out from the start like water, always expanding the cheapest cell so far, until it touches the goal. It's guaranteed to find the best path, and it wastes effort looking in every direction. **A\*** adds a guess of the remaining distance, the **heuristic**, and expands the cell with the lowest total:

$$
f(n) = \underbrace{g(n)}_{\text{cost so far}} + \underbrace{h(n)}_{\text{optimistic guess to go}}.
$$

As long as $h$ never overestimates, the answer is still optimal. The straight-line distance is always safe.

#### RRT: Throwing Darts

A grid is fine in 2D. A six-joint arm would need a six-dimensional grid, and with 100 cells per joint that's $10^{12}$ cells. No thanks. **RRT**, the rapidly exploring random tree, skips the grid: pick a random point, find the nearest node in the tree, grow a short step toward the point, keep it if it doesn't hit anything, repeat. It finds *a* path quickly, though not a pretty one. **RRT\*** keeps rewiring the tree to improve it.

```python
import math
from plan import astar, make_grid, plan_path, rrt, shortcut
from robot import World

world, start, goal = World(), (1.0, 0.8), (9.6, 7.0)
length = lambda pts: sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
_, blocked = make_grid(world, inflate=0.38)
s, g = (10, 8), (96, 70)

for name, heuristic in (("Dijkstra", False), ("A*", True)):
    cells, expanded = astar(blocked, s, g, heuristic=heuristic)
    print(f"{name:9} length {length(cells)*0.1:5.2f} m, expanded {expanded} cells")
path, _ = plan_path(world, start, goal)
print(f"A* with a preference for aisle centers, then smoothed: {length(path):.2f} m in {len(path)-1} straight pieces")
for seed in range(3):
    tree_path, nodes, _ = rrt(world, start, goal, 0.38, seed=seed)
    print(f"RRT seed {seed}: {length(tree_path):5.2f} m, {len(nodes):4d} nodes, "
          f"after shortcuts {length(shortcut(world, tree_path, 0.38)):.2f} m")
```

```text
Dijkstra  length 12.57 m, expanded 4451 cells
A*        length 12.57 m, expanded 1284 cells
A* with a preference for aisle centers, then smoothed: 12.39 m in 5 straight pieces
RRT seed 0: 15.35 m,   96 nodes, after shortcuts 13.76 m
RRT seed 1: 14.41 m,  138 nodes, after shortcuts 12.03 m
RRT seed 2: 15.46 m,  152 nodes, after shortcuts 12.67 m
```

![Two maps of the warehouse side by side, with racks hatched. Left: the A-star path as a thick line running through the middle aisle and up to the goal, with the expanded cells shaded lightly. Right: a sprawling tree of thin branches filling much of the open floor, with one jagged path to the goal drawn thick.](figures/planning.svg)

*Figure 13. A\* on a grid (left) and one RRT (right) on the same problem.*

Both of the grid searches return the same length, as promised, and A* looked at fewer cells. The random trees give a different answer for every seed, and **shortcut smoothing** (try to skip intermediate points whenever a straight line is clear) helps all of them. One smoothed tree even beats our A* route, which deliberately pays a little extra distance to stay in the middle of the aisles.

#### Global and Local

A route planned once on a saved map doesn't know about the pallet somebody left there this morning. So real systems plan in two layers: a **global planner** for the route, every second or so, and a **local planner** or controller that reacts to live sensors many times a second. For car-like robots, or trailers, planners such as **Hybrid A\*** only generate paths the vehicle can actually steer.

> **Try It Yourself (10 mins):** (a) On an empty grid with 8-way moves, what's the cheapest cost from (0,0) to (5,3), with 1 per straight move and $\sqrt2$ per diagonal? (b) What happens to A* if you multiply the heuristic by 3? Think first, then try it in a copy of `plan.py`. (c) A doorway is 0.70 m wide and Trundle's radius is 0.24 m. With 0.38 m of inflation, will the planner go through it? What's the largest inflation that still fits?

### 24. Following the Path

A path is a line on a map. Something has to turn it into wheel speeds, 20 times a second, while the robot is never exactly on the line.

#### Pure Pursuit: Chase the Carrot

The most popular beginner-friendly method is **pure pursuit**. Find the point on the path a fixed **lookahead distance** $L$ ahead of you, then drive the circular arc that passes through it. If that point is $y_\ell$ to the side in the robot's own frame, the arc's curvature is

$$
\kappa = \frac{2y_\ell}{L^2}, \qquad \omega = v\kappa.
$$

![A robot at the lower left with its heading arrow, a curved path above it, and a point on the path at the lookahead distance L. A circular arc leaves the robot along its heading and passes through the point. The sideways offset of the point from the robot's heading line is labeled y.](figures/pursuit.svg)

*Figure 14. Pure pursuit geometry. The robot steers along the dashed arc, then recomputes everything a moment later.*

The lookahead is the only real knob, and it works like your eyes on a bicycle. Stare at the front wheel and you wobble. Look too far ahead and you cut the corners. How short you can go depends mostly on **delay**. Here's Trundle's follower on a 90° corner, with a perfect robot and different amounts of latency:

```python
import math
from controllers import PurePursuit

corner = [(0, 0), (3, 0), (3, 3)]

def off_path(x, y):
    return min(math.hypot(max(x - 3, 0, -x), y), math.hypot(x - 3, max(y - 3, 0, -y)))

def follow(lookahead, latency, dt=0.05):
    pp = PurePursuit(corner, v_max=0.6, lookahead=lookahead, lat_acc=0.6)
    x, y, th, v = 0.0, 0.15, 0.0, 0.0                     # start 15 cm off the line
    queue, worst, wiggle, last_w = [(0.0, 0.0)] * round(latency / dt), 0.0, 0.0, 0.0
    for k in range(400):
        v, w, done = pp.update(x, y, th, v, dt)
        if done:
            break
        queue.append((v, w))
        va, wa = queue.pop(0)                              # the command from `latency` ago
        x, y, th = x + va*math.cos(th + wa*dt/2)*dt, y + va*math.sin(th + wa*dt/2)*dt, th + wa*dt
        wiggle += abs(wa - last_w)
        last_w = wa
        if k > 60:
            worst = max(worst, off_path(x, y))
    return worst * 100, wiggle

print("latency  lookahead   worst error   steering activity")
for latency in (0.0, 0.3):
    for L in (0.15, 0.30, 0.45, 0.80):
        worst, wiggle = follow(L, latency)
        print(f"{latency:5.1f} s {L:8.2f} m {worst:10.1f} cm {wiggle:14.1f}")
```

```text
latency  lookahead   worst error   steering activity
  0.0 s     0.15 m        2.5 cm           10.8
  0.0 s     0.30 m        5.9 cm            5.6
  0.0 s     0.45 m        9.2 cm            3.9
  0.0 s     0.80 m       16.3 cm            2.5
  0.3 s     0.15 m        7.6 cm          102.7
  0.3 s     0.30 m        7.4 cm           40.1
  0.3 s     0.45 m        9.0 cm           11.8
  0.3 s     0.80 m       11.3 cm            3.1
```

With no latency, shorter is simply better. With 0.3 s of it, the shortest lookahead has the robot thrashing at its steering. A good starting rule is a lookahead of about 0.5 to 1 second of travel, with a minimum of roughly the robot's own length, scaled with speed. We'll use 0.45 m for Trundle: more cautious than the perfect simulation needs, because real robots always have more delay than you measured.

#### Slowing Down Is Half of It

Curvature isn't the only thing to regulate. The speed should fall for sharp bends (sideways acceleration is $v^2\kappa$, so cap that), near obstacles, and on approach to the goal ($v \le \sqrt{2a\,d_\text{remaining}}$). Adding these gives **regulated pure pursuit**, a standard controller in ROS 2's navigation stack.

Other names you'll meet: the **Stanley** controller (steers on heading error plus sideways error, from the car that won the 2005 DARPA Grand Challenge), the **dynamic window approach** (try many speed and turn pairs, score each one), and **MPPI** (simulate thousands of random futures and blend the good ones). They cost more computing power and handle obstacles better.

> **Try It Yourself (8 mins):** (a) The carrot is 0.6 m away and 0.1 m to the left. What are the curvature and the turning radius? At 0.5 m/s, what's $\omega$? (b) With a sideways acceleration limit of 0.25 m/s², how fast may you take a curve of radius 0.5 m? (c) Which way should a *forklift with a tall load* change the lookahead and the sideways limit?

## Part 5: Project Trundle: A Warehouse Robot, Start to Crash

### 25. The Plan: What Trundle Has to Do

Time to put it all together. **Trundle** is a small robot that carries one plastic tote from a dock to a packing table in a small warehouse. We'll build it entirely in simulation, from motor equations up, with no robotics library: just NumPy and the ideas from the last 24 sections. The whole thing is about 500 lines in the guide's `code/` folder.

Why bother with a simulation we wrote ourselves? Because we know the truth. On a real robot you can't easily tell whether the estimate is wrong by 2 cm or 20. Here we can measure every error exactly, and break things on purpose.

#### Requirements First

Write down what "works" means *before* you write code, with numbers, or you'll declare success at whatever you happen to get.

| Requirement | Target |
| :--- | :--- |
| Payload | One 5 kg tote; 12 kg total |
| Trip | Dock to packing table, about 12 m, through a 1.6 m aisle |
| Cruise speed | 0.6 m/s |
| Stops within | 5 cm of the goal point |
| Never closer than | 5 cm to any rack or wall |
| Knows its position | Within 10 cm at all times |
| When confused | Stops, rather than guessing |

The last row is the one people forget. It's also the one that matters most in Section 31.

#### Budgeting the Errors

The planner keeps the robot's center 38 cm from everything, and the robot's radius is 24 cm. That leaves 14 cm to spend. If localization may be off by up to 10 cm, path tracking has only a few centimeters left in the narrow places. An **error budget** like this tells you where to spend effort *before* you've built anything.

#### The Architecture

```mermaid
flowchart TD
    MAP["Saved map and tag positions"] --> PL["Planner (A*, once per trip)"]
    PL -- "path" --> PP["Pure pursuit, 20 Hz"]
    PP -- "v and turn rate" --> MIX["Split into two wheel speeds"]
    MIX --> PID["Two PI wheel loops, 100 Hz"]
    PID -- "volts" --> BOT["Robot: motors, wheels, floor"]
    BOT -- "encoder counts" --> PID
    BOT -- "counts and gyro, 100 Hz" --> EKF["EKF: x, y, heading, gyro bias"]
    BOT -- "tag range and bearing, 10 Hz" --> EKF
    EKF -- "pose" --> PP
    BOT -- "range ahead" --> STOP["Stop field"]
    STOP -- "stop" --> PP
```

Each box is one short piece of code that you can test alone. We'll go through them from the bottom up, since a layer can't be better than the one it stands on.

> **Try It Yourself (8 mins):** (a) Using $d = vt + v^2/2a$ with $t = 0.2$ s and $a = 0.8$ m/s², how far ahead must the stop field look at 0.6 m/s? (b) If you doubled the cruise speed, which rows in the requirements table would be hardest to keep? (c) Write a one-page requirements table for a robot you'd like to build. Put a number in every row.

### 26. The Simulated Robot (and Its Lies)

A simulator is only useful if it's *unkind* in the same ways as reality. The one in `code/robot.py` steps the physics 1,000 times a second and includes:

- **Motors** with back-EMF, winding resistance, gearbox losses and rotor inertia, using the numbers from Section 5.
- **A body** with mass and rotational inertia, plus rolling resistance.
- **Build errors** the software isn't told about: the wheels' radii differ by 0.6%, and the track is 1% wider than the drawing.
- **Encoders** that only report whole counts.
- **A gyro** with noise and a slowly wandering bias of about 0.01 rad/s.
- **A camera** that sees wall tags within 3.5 m and ±50°, if nothing's in the way, with 2% range noise and 0.8° bearing noise.
- **A wet floor**, optional, where the wheels turn but the robot covers less ground.

The heart of it is only a few lines, and you've met every one of them:

```python
# from Robot.step() in code/robot.py (not run on its own)
wheel_w = np.array([self.v - self.w * half, self.v + self.w * half]) / self.r_true
self.amps = (volts - p.kt * p.ratio * wheel_w) / p.ohms                    # Section 5
force = p.kt * self.amps * p.ratio * p.eff / self.r_true
self.v += (force[0] + force[1]) / (p.mass + 2 * m_ref) * dt                # Newton
self.w += (force[1] - force[0]) * half / (p.yaw_inertia + 2 * m_ref * half**2) * dt
```

#### Check the Simulator Against Paper

Before trusting a simulator, make it predict something you can compute by hand. At 6 V the formula says $K V = 2.22 \times 6 = 13.3$ rad/s, less a bit for rolling resistance, with a 0.18 s time constant:

```python
import numpy as np
from robot import Robot, NOMINAL as p

bot, w = Robot((1, 1, 0)), []
for _ in range(2000):
    bot.step(np.array([6.0, 6.0]), 0.001)
    w.append(bot.v / p.wheel_r)
w = np.array(w)
drag_volts = p.c_rr * p.mass * 9.81 / 2 * p.wheel_r / (p.ratio * p.eff * p.kt) * p.ohms
print(f"simulated: {w[-1]:.2f} rad/s, reaching 63% after {np.argmax(w > 0.632 * w[-1])} ms")
print(f"by hand:   {(6 - drag_volts) / (p.kt * p.ratio):.2f} rad/s, time constant 180 ms "
      f"(rolling resistance costs {drag_volts:.2f} V)")
```

```text
simulated: 12.75 rad/s, reaching 63% after 180 ms
by hand:   12.75 rad/s, time constant 180 ms (rolling resistance costs 0.26 V)
```

They agree, and so did the system-ID fit in Section 11, which found the same friction voltage without being told.

#### What It Leaves Out

Be honest about the gaps, because they're where the real robot will surprise you: no tire flex, no backlash, no battery sag, no camera delay, no missed or misread tags, no people, no sideways slip, and motor friction that's far too polite. The stop-field sensor is noise-free. If something fails in this simulator it will certainly fail in reality. If it works here, you've earned the right to *try* it.

> **Try It Yourself (8 mins):** (a) Predict the current per motor at a steady 6 V from the simulated speed, then print `bot.amps` to check. (b) Push the robot from rest with +6 V on the right wheel and −6 V on the left. What should $v$ and $\omega$ settle to, ignoring friction? (c) Name one missing effect that would matter most for *your* robot.

### 27. Making the Wheels Obey

First layer: make each wheel turn at the speed it's told. The gains come from the SIMC rule in Section 13 ($K_p = 1.0$, $K_i = 5.6$), and the feedforward is just the back-EMF, $K_eN\,\omega = 0.45\,\omega$ volts. No guessing, no tuning session.

```python
import numpy as np
from controllers import PID
from robot import Robot, NOMINAL as p

def test(kp, ki, feedforward, late=0, target=12.0, dt=0.01):
    bot, wheels = Robot((1, 1, 0)), [PID(kp, ki, dt=dt, limit=12) for _ in range(2)]
    last, speed, true = bot.encoders(), np.zeros(2), []
    pipe = [[0.0, 0.0]] * late                       # extra delay, in 10 ms ticks
    for k in range(200):
        counts = bot.encoders()
        speed += 0.4 * ((counts - last) * 2 * np.pi / p.counts_per_rev / dt - speed)
        last = counts
        ff = p.kt * p.ratio * target if feedforward else 0.0
        pipe.append([c.update(target, s, ff) for c, s in zip(wheels, speed)])
        volts = pipe.pop(0)
        for _ in range(10):
            bot.step(np.array(volts), dt / 10)
        true.append(bot.v / p.wheel_r)
    true = np.array(true)
    rise = np.argmax(true > 0.9 * target) * dt if true.max() > 0.9 * target else float("nan")
    return rise, max(true.max() / target - 1, 0), true[100:].std(), true[-50:].mean() - target

print("controller                 90% rise   overshoot   ripple       steady error")
for name, args in (("feedforward only", (0, 0, True)), ("PI", (1.0, 5.6, False)),
                   ("PI + feedforward", (1.0, 5.6, True)), ("PI at 4x gain", (4.0, 22.4, False)),
                   ("PI, 20 ms later", (1.0, 5.6, False, 2)), ("PI at 4x, 20 ms later", (4.0, 22.4, False, 2))):
    rise, over, ripple, err = test(*args)
    print(f"{name:26} {rise:5.2f} s {over:9.1%} {ripple:9.3f} rad/s {err:+9.2f} rad/s")
```

```text
controller                 90% rise   overshoot   ripple       steady error
feedforward only            0.52 s      0.0%     0.011 rad/s     -0.58 rad/s
PI                          0.16 s      0.1%     0.007 rad/s     +0.00 rad/s
PI + feedforward            0.10 s      6.0%     0.006 rad/s     -0.00 rad/s
PI at 4x gain               0.09 s      2.0%     0.024 rad/s     +0.00 rad/s
PI, 20 ms later             0.14 s      0.1%     0.008 rad/s     -0.00 rad/s
PI at 4x, 20 ms later       0.11 s     16.1%     1.641 rad/s     -0.39 rad/s
```

Read across the rows:

- **Feedforward alone** gets most of the way there, and stays short by exactly the friction it doesn't know about.
- **PI** fixes the leftover, quickly and without overshoot.
- **PI plus feedforward** is a bit faster on a sudden step, at the price of some overshoot. In the real mission the setpoint is ramped rather than stepped, so the feedforward does nearly all the work and the overshoot goes away.
- **Four times the gain** isn't four times better. It gets there sooner, with over three times the ripple. Then look at the last two rows. Add 20 ms of delay, one slow message on a bus, and the calm loop barely notices, while the hot one shakes the robot violently.

> [!NOTE]
> **Theory predicted this before we ran it.** Section 15 gave the SIMC loop roughly 100 ms of spare delay, and the 4x version only 2 ms by our deliberately cautious model. (The real lag here is a little gentler than that model, which is why the hot loop survives at all without the extra delay.) The margin calculation takes a pencil and two minutes. Finding out by trial on hardware takes an afternoon and a gearbox.

#### The Same Thing on a Microcontroller

On a real robot this loop runs on the microcontroller, from a timer interrupt or a fixed-rate task, not on the Linux computer. The shape is always the same: read counts, compute speed, filter, PID, write PWM, check the watchdog. The sketch below shows the structure with the tested controller class; the hardware functions are placeholders you'd supply, and it hasn't been run on a board.

```cpp
#include "wheel_pid.hpp"

WheelPid left(1.0f, 5.6f, 0.0f, 0.01f, 12.0f), right(1.0f, 5.6f, 0.0f, 0.01f, 12.0f);

void control_tick() {                       // called every 10 ms by a hardware timer
  update_filtered_speeds();                 // counts since last tick -> rad/s, smoothed
  if (millis_since_last_command() > 200) {  // watchdog: stale command means stop
    left.reset();
    right.reset();
    set_motor_volts(0.0f, 0.0f);
    return;
  }
  set_motor_volts(left.update(target_left, speed_left, 0.45f * target_left),
                  right.update(target_right, speed_right, 0.45f * target_right));
}
```

> **Try It Yourself (10 mins):** (a) Change the smoothing factor from 0.4 to 0.1, which is about 90 ms of lag, in the PI row. What happens, and what does Section 15 say about it? (b) What feedforward voltage would also cancel the friction from Section 26? (c) Why does the watchdog reset the PID instead of only zeroing the motors?

### 28. Knowing Where You Are

Second layer: the pose estimate. Trundle's EKF (`code/estimate.py`) is Section 19 with four states: $x$, $y$, heading and gyro bias. Each sensor gets the job it's good at:

- **Encoders** say how *far* it went. The filter assumes an error that grows with distance, about 5 cm of standard deviation per square root of a meter.
- **The gyro** says how much it *turned*, so mismatched wheels don't matter for heading.
- **Tags** say where it *is*, now and then, and that also reveals the gyro's bias.

Drive the full mission and compare the filter with plain wheel odometry *on the same run*. The EKF is steering; the odometry just rides along:

```python
import numpy as np
from mission import drive

run = drive()
rms = lambda e: np.sqrt(np.mean(e**2)) * 100
ekf, odo, sigma = run.errors("ekf"), run.errors("odo"), np.array(run.log["sigma"])
print(f"{run.outcome} in {run.time:.1f} s, using {run.ekf.accepted} tag sightings")
print(f"wheel odometry: rms {rms(odo):5.1f} cm, worst {odo.max()*100:5.1f} cm")
print(f"EKF:            rms {rms(ekf):5.1f} cm, worst {ekf.max()*100:5.1f} cm")
print(f"gyro bias: estimated {run.ekf.x[3]:.4f} rad/s, true value about 0.010")
print(f"error inside the filter's 95% bound: {np.mean(ekf < 2.45 * sigma):.0%} of the time")
```

```text
arrived in 24.9 s, using 242 tag sightings
wheel odometry: rms  56.6 cm, worst 114.4 cm
EKF:            rms   1.7 cm, worst   6.1 cm
gyro bias: estimated 0.0107 rad/s, true value about 0.010
error inside the filter's 95% bound: 100% of the time
```

![Position error over the 25-second mission on a shared time axis. Wheel odometry, dashed, climbs steadily past one meter. The EKF error, solid, stays in the low centimeters. A thin line shows the filter's own 95 percent bound, which rises when no tags are visible and drops sharply at each new sighting.](figures/localization.svg)

*Figure 15. Error of plain odometry and of the EKF on the same run. The dotted line is the filter's own claim about how wrong it might be.*

The odometry ends more than a meter off. The EKF stays within about 6 cm, never needed the wheel mismatch corrected, and measured its own gyro bias along the way. Look at the shape of the bound in Figure 15: it swells in the middle aisle, where no tags are in view, then collapses at the next sighting. The filter knows when it doesn't know.

Two details are worth stealing:

1. **The 100% on the last line.** An ideal filter would say 95%. Ours is a little too modest, because dry-floor encoders are better than the 5% we allowed. Slightly pessimistic is the right side to be wrong on.
2. **The Joseph form.** The code updates $P$ with $(I - KH)P(I - KH)^\top + KRK^\top$, longer than the textbook's $(I - KH)P$ but immune to the rounding errors that can turn a covariance negative after a few hours of running.

> **Try It Yourself (10 mins):** (a) Take all the tags away: `w = World(); w.tags = w.tags[:0]`, then `drive(world=w)`. What happens? (b) Now keep only the first three (`[:3]`), all near the start. Surprised? What did the filter learn from them that lasts the whole trip? (c) Why does the filter use the gyro for turning rather than the encoders *and* the gyro?

### 29. The Map and the Planner

Third layer: the route. We already have the pieces from Section 23, so here's the policy on top:

1. Build the clearance grid from the map (10 cm cells).
2. Block every cell closer than 38 cm to something solid.
3. Run A*, with a surcharge for cells closer than 70 cm to a rack, so the route prefers the middle of an aisle when that's cheap.
4. Smooth with shortcuts, but only where the straight line keeps the full 38 cm.

Then test it on more than the sunny day. What if a pallet has been left in the middle aisle? What if the goal is walled in?

```python
import math
from plan import plan_path
from robot import World

length = lambda pts: sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
start, goal = (1.0, 0.8), (9.6, 7.0)

class PalletInAisle(World):
    racks = World.racks + [(4.0, 2.4, 4.8, 3.6)]

class WalledIn(World):
    racks = World.racks + [(8.4, 5.2, 8.8, 8.0), (8.8, 5.2, 12.0, 5.6)]

for name, world in (("normal", World()), ("pallet in the aisle", PalletInAisle()), ("goal walled in", WalledIn())):
    path, expanded = plan_path(world, start, goal)
    if path is None:
        print(f"{name:20} no route (searched {expanded} cells)")
    else:
        print(f"{name:20} {length(path):5.2f} m via " + " ".join(f"({x:.1f},{y:.1f})" for x, y in path[1:-1]))
```

```text
normal               12.39 m via (2.1,3.2) (6.9,3.7) (7.2,5.8) (9.1,6.2)
pallet in the aisle  13.84 m via (9.1,1.2)
goal walled in       no route (searched 4077 cells)
```

The pallet leaves a gap of only 0.4 m, so the planner goes around by another aisle for a small extra distance. When there's no route, it says so. **"No route" is a real answer, and your robot needs a plan for it:** wait, try again, then ask a human. A planner that always returns *something* is a menace.

> [!CAUTION]
> **Don't "fix" a failed plan by shrinking the inflation.** It's the most tempting parameter on the robot. That margin is your error budget, and the planner refusing to enter a tight gap is the planner doing its job.

> **Try It Yourself (8 mins):** (a) Shrink the pallet so that the gap above it is 0.8 m. Will the planner use it? Work it out first. (b) Why check smoothed segments against the full 38 cm and not merely "doesn't hit anything"? (c) How would you make the robot avoid a zone at certain hours without forbidding it?

### 30. The Full Mission, Measured

Everything together. `code/mission.py` runs the loop: 100 Hz sensing and wheel control, 20 Hz path following, 10 Hz tags, over 1 kHz physics.

```bash
cd code
uv run --no-project --with numpy python mission.py
```

```python
from mission import RUNS, drive, report
for name in ("odometry only", "EKF"):
    report(name, drive(**RUNS[name]), RUNS[name].get("use", "ekf"))
```

```text
odometry only        COLLISION        16.3 s | miss 347.7 | rms  26.0 max  54.7 | gap  0.4 cm
EKF                  arrived          24.9 s | miss   2.0 | rms   1.7 max   6.1 | gap 14.5 cm
```

`miss` is how far from the goal it stopped, `rms` and `max` describe the position estimate's error, and `gap` is the closest it came to anything, all in centimeters.

![Map of the warehouse from above with hatched racks and small open squares for wall tags. The planned route is a thin dashed line from the dock at the lower left, through the middle aisle, up past a rack and right to the packing table. The EKF-steered robot's true track, a solid line, follows it closely to the goal. The odometry-steered track, dash-dotted, drifts off in the middle aisle and ends at a cross on the side of a rack.](figures/mission.svg)

*Figure 16. Two runs of the same mission. Only the source of the pose estimate differs.*

With wheel odometry alone, Trundle drives with complete confidence into the side of a rack after 16 s. The path follower did its job perfectly the entire time. It followed the path precisely *in its own imagination*.

With the EKF, it arrives in 24.9 s and stops 2 cm from the goal, never closer than 14.5 cm to anything. Every row of the requirements table is met. The largest distance from the planned path is about 15 cm, at the corners, where pure pursuit cuts inside. The planner leaves room on the inside of those corners, so nothing is scraped.

#### One Good Run Proves Nothing

Random noise has good days. So run each configuration with 30 different noise seeds and count (`code/experiments.py`, about half a minute):

```text
odometry only      COLLISION 30                   median miss    --    worst error  54.7 cm
EKF                arrived 30                     median miss  1.9 cm  worst error  10.4 cm
```

Thirty out of thirty for the EKF, and zero out of thirty for odometry. Look at that last number, though: 10.4 cm, on one of the seeds. Our requirement said "within 10 cm at all times." **So strictly speaking, we failed a requirement,** by 4 mm, in a run that still arrived safely. A single demonstration would never have shown it. Now there's an honest engineering decision to make: add a tag in the middle aisle, or argue that 12 cm is safe and change the requirement *on the record*. What you don't do is quietly drop the seed.

(Zero failures in 30 runs doesn't mean the failure rate is zero, either. A handy rule of thumb: with no failures in $n$ independent tries, the true rate could still be as high as about $3/n$, or 10% here.)

> **Try It Yourself (10 mins):** (a) Run `drive(v_max=1.4)`. Does anything get worse? Compute the stopping distance at that speed (0.2 s, 0.8 m/s²), then say what you'd worry about that the simulator doesn't show. (b) How many clean runs would you need to claim, by the rule of three, a failure rate below 1%? (c) Raise the follower's lookahead to 0.8 m in `controllers.py`. How close does the robot come to a rack?

### 31. The Run That Fails (and Why)

Somebody mopped the middle aisle. For two meters the wheels slip, and Trundle covers only 55% of the distance its wheels report. This is a harsh and simplified slip model, chosen to make the failure clear. Everything else is the same robot that just went 30 for 30.

```python
import numpy as np
from mission import SPILL, drive

run = drive(slick=SPILL)
true, est, sig, t = (np.array(run.log[k]) for k in ("true", "ekf", "sigma", "t"))
print("  time    true x   believed x    error   filter says (1 sigma)")
for when in (7, 8, 9, 10, 11, 12, 13, 14):
    i = np.searchsorted(t, when)
    print(f"{t[i]:5.1f} s  {true[i,0]:6.2f} m  {est[i,0]:7.2f} m  {run.errors()[i]*100:6.0f} cm  {sig[i]*100:8.0f} cm")
print(f"{run.outcome} at {run.time:.1f} s; {run.ekf.total_rejected} tag sightings were thrown away as impossible")
```

```text
  time    true x   believed x    error   filter says (1 sigma)
  7.0 s    2.75 m     2.75 m       1 cm         4 cm
  8.0 s    3.19 m     3.35 m      15 cm         6 cm
  9.0 s    3.52 m     3.94 m      42 cm         7 cm
 10.0 s    3.85 m     4.54 m      69 cm         8 cm
 11.0 s    4.18 m     5.14 m      96 cm         9 cm
 12.0 s    4.51 m     5.74 m     123 cm        10 cm
 13.0 s    4.84 m     6.33 m     150 cm        10 cm
 14.0 s    5.10 m     6.74 m     164 cm        11 cm
COLLISION at 14.8 s; 34 tag sightings were thrown away as impossible
```

![Upper panel: map of the middle aisle with the wet zone shown as a dotted box. The solid true track enters the wet zone and falls behind; the dashed believed track runs ahead to the end of the aisle and turns the corner. The true robot, still in the aisle, makes the same turn and ends at a cross against the rack above it. Lower panel: distance along the aisle against time. The two lines split when the wheels start slipping and are 1.5 meters apart at 13 seconds; a dotted line marks the first rejected tag, at about 11 seconds.](figures/failure.svg)

*Figure 17. Truth (solid) and belief (dashed) during the failed run: on the map, and along the aisle over time.*

#### The Autopsy

This isn't one bug. It's a chain, which is how real accidents usually go:

1. **The wheels lied.** The encoders reported travel that never happened. The gyro couldn't notice, since the robot didn't turn.
2. **The filter's promise didn't cover it.** It allows for about 5% distance error. It was fed 45%. After two seconds the error was already well outside anything the filter considered possible.
3. **Then help arrived and was refused.** A tag on the rack at the end of the aisle came into view, with the correct range. It disagreed with the estimate by most of a meter while the filter was sure to within about 8 cm. The outlier gate from Section 19 did what it was told and rejected it. And the next one. 34 correct measurements in a row were thrown away, *because the robot was too sure of itself.*
4. **The planner's corner came in the wrong place.** Believing it had left the aisle, Trundle turned left, into a rack.
5. **Nothing independent was watching.** No sensor asked the simple question: "is there something right in front of me?"

If you remember one thing from this guide, make it number 3. **An overconfident estimator is worse than an inaccurate one,** because it argues with the evidence.

#### The Fixes, Each Tested

**Fix 1: a stop field.** An independent range check ahead of the robot that stops the wheels when something's closer than the stopping distance, whatever the map says. It doesn't care about poses, filters or plans.

**Fix 2: humility.** If the gate rejects five sightings in a row, the likely explanation is that *we're* wrong, not that five tags in a row are. So the filter inflates its own uncertainty and listens again. (Consecutive rejections of *different* tags are even stronger evidence.)

**Fix 3: a more honest model.** Tell the filter that wheels slip more than 5%.

```python
from mission import RUNS, SPILL, drive, report
for name in ("EKF, wet floor", "+ stop field", "+ filter recovery"):
    report(name, drive(**RUNS[name]))
report("honest slip noise", drive(slick=SPILL, stop_field=True, slip_noise=0.15))
report("same, on a dry floor", drive(slip_noise=0.15))
```

```text
EKF, wet floor       COLLISION        14.8 s | miss 540.5 | rms  77.4 max 164.3 | gap  1.1 cm
+ stop field         protective stop  15.8 s | miss 550.8 | rms  85.9 max 164.5 | gap 10.8 cm
+ filter recovery    arrived          28.6 s | miss   1.6 | rms  24.7 max 103.1 | gap  7.6 cm
honest slip noise    arrived          27.7 s | miss   1.6 | rms  18.5 max  90.2 | gap 14.3 cm
same, on a dry floor arrived          24.9 s | miss   2.3 | rms   2.5 max   9.6 | gap 15.2 cm
```

And over 30 seeds each:

```text
EKF, wet floor     COLLISION 30                   median miss    --    worst error 166.1 cm
+ stop field       protective stop 30             median miss    --    worst error 166.3 cm
+ filter recovery  arrived 29, protective stop 1  median miss  2.0 cm  worst error 105.7 cm
```

The stop field turns every crash into a safe stop. The robot is still lost, but nobody's hurt and the tote is intact. Filter recovery then turns 29 of the 30 stops into completed deliveries, and the last one into a stop. Changing the slip noise alone also works here, and it costs a little accuracy on a dry floor: the worst error there goes from 6.1 to 9.6 cm. A real robot should have all three.

But read the fine print. Even in the successful runs the estimate was wrong by about a meter for a while, which breaks the 10 cm requirement badly. The robot got away with it because the aisle is straight. The proper cure is to *detect* the slip: compare the wheels with an independent source of motion, such as lidar scan matching or an optical-flow sensor that looks at the floor. Then slow down when they disagree.

> [!IMPORTANT]
> **The general recipe:** something independent that stops you, an estimator that can admit it's lost, and a log that lets you find out why. Fancy algorithms come after those three.

> **Try It Yourself (12 mins):** (a) The slip is the last number in `SPILL`. Try 0.1, 0.2 and 0.3 with and without `recover=True`. At what slip does the basic filter start rejecting good tags for good? (b) Propose a rule, using only signals that Trundle already has, that would notice that it's slipping. (c) Why is "just turn off the outlier gate" a tempting and bad fix?

### 32. Building a Real One: Parts and Wiring Plan

> [!WARNING]
> **This is a plan, not a build report.** Trundle was not built in hardware for this guide. The parts below are chosen on paper to match the simulated numbers. Check every current, voltage and connector against the datasheets of the exact parts you buy, and expect to change something.

#### Parts List

| Part | What to look for | Notes |
| :--- | :--- | :--- |
| 2 gearmotors with encoders | 12 V, about 250 rpm no-load, 2.5 N·m or more stall | Around 30:1, magnetic quadrature encoder |
| 2 wheels, 100 mm | Rubber tread, hub that fits the motor shaft | Buy the hubs together with the motors |
| 1–2 ball or swivel casters | Rated for the load | Swivel casters tug the heading when they flip |
| Motor driver, 2 channels | At least 10 A continuous per channel, or current limiting | Must survive an 8 A stall |
| Microcontroller board | Hardware encoder counters, 3.3 V logic | ESP32 or RP2350 class |
| Computer | Raspberry Pi 5 class | Runs the planner, EKF and camera |
| Camera | Global shutter if you can | Rolling shutter smears tags while turning |
| 6-axis IMU | Gyro bias stability is what counts | Mount it rigidly, away from the motors |
| 2D lidar or several time-of-flight sensors | For the stop field, and later for mapping | Mount it low enough to see pallets |
| Bumper with switches | Wired so a broken wire reads as "pressed" | The last line of defense |
| Battery | 12.8 V LiFePO4, about 6 Ah, with protection board | Check the board's peak current |
| 5 V regulator | 5 A or more, input range well below 10 V | For the computer |
| E-stop, relay or contactor, fuse, switch | DC-rated for the battery's voltage and current | AC ratings don't carry over to DC |
| Chassis | Plywood or aluminum plate | Put the battery low and between the wheels |

As a very rough guide, expect a few hundred dollars, with the computer, lidar and motors making up most of it. Check current prices, since boards and lidars move around a lot.

#### Wiring Plan

```mermaid
flowchart TD
    BAT["12.8 V LiFePO4 pack"] --> FUSE["Main fuse at the battery"] --> SW["Main switch"]
    SW --> REL["Relay, held closed by the e-stop loop"] --> DRV["Motor driver"]
    DRV --> ML["Left motor"]
    DRV --> MR["Right motor"]
    SW --> REG["5 V regulator"] --> PI["Raspberry Pi"]
    PI -- "USB: power and serial" --> MCU["Microcontroller"]
    MCU -- "PWM, direction, enable" --> DRV
    ML -- "encoder" --> MCU
    MR -- "encoder" --> MCU
    IMU["IMU"] -- "SPI or I2C" --> MCU
    PI --- SENS["Camera and lidar"]
```

The **e-stop loop** is a separate low-current circuit: battery, small fuse, the e-stop button's normally closed contact, the bumper's contact, then the relay coil. Break it anywhere and the relay opens, and the motors lose power with no software involved. Add a latching start button so that releasing the e-stop doesn't restart anything. Put a flyback diode across the coil. (For the electronics behind that, see *The "Pro Enough" Guide to Electronics Fundamentals*.)

On fuses: worst case, both motors stall at 8 A each, plus about 3 A for the computer, about 19 A. In normal driving the robot uses only a few amps. A 15 A slow-blow main fuse, with wire rated comfortably above that, tolerates a brief stall and blows on a lasting one. A driver with a current limit is better still.

#### Bring-Up, in This Order

1. **Power only.** No computer, no motors. Measure every voltage, and test the e-stop with a multimeter.
2. **Encoders, by hand.** Wheels up. Turn each wheel forward: does the count go *up*? Ten turns should give 13,200 counts.
3. **Motors, open loop.** 2 V each way. Positive has to mean forward on both sides. If a motor and its encoder disagree about direction, feedback becomes a runaway.
4. **Watchdog.** Unplug the USB cable while the wheels turn. They must stop.
5. **Wheel loops,** wheels up, then on the floor, at a tenth of full speed.
6. **System ID** (Section 11) at full weight, then recompute the gains.
7. **Odometry calibration** (Section 20).
8. **Tags,** with the robot standing still at surveyed points. Compare and measure the noise.
9. **EKF,** pushed by hand with the motors off.
10. **Autonomy,** slowly, in an empty room, with a hand on the e-stop.

It's tempting to jump to step 10. Every skipped step comes back later, disguised as an algorithm problem.

> **Try It Yourself (10 mins):** (a) Your left wheel's count goes *down* when it rolls forward, and you turn on the speed loop anyway. Describe the next second. (b) Estimate the runtime with a 77 Wh pack, 12 W of electronics and 6 W of driving, using 80% of the pack. (c) Draw the e-stop loop for your own robot, and mark what happens if each wire breaks.

## Part 6: The Real World

### 33. Deciding What to Do: State Machines and Behavior Trees

Everything so far makes a robot *move well*. Something still has to decide: go to the dock, wait for a tote, deliver it, and if the battery gets low, go and charge. That's the **behavior** layer.

#### Start With a State Machine

A **finite state machine** is a set of named states and the rules for moving between them: *Idle → Driving → Docking → Unloading → Idle*. For up to about ten states it's the right tool: easy to draw, easy to test, easy to log. Give every state a **timeout** and an exit to a safe state, because "waiting forever for a tote that isn't coming" is the most common robot bug nobody writes about.

The trouble comes with interruptions. "Low battery" can happen in *any* state, so you add an arrow from every state. Then "person in the way." Then "e-stop released." Soon the drawing looks like spaghetti.

#### Behavior Trees

A **behavior tree** came from video games, where characters need to juggle priorities, and it handles interruptions gracefully. The tree is "ticked" from the root many times a second, and every node answers **success**, **failure** or **running**. Two kinds of node do the structuring:

- **Sequence** (often drawn as →): do the children in order, and stop at the first one that isn't successful. "Do this *and then* that."
- **Fallback**, also called selector (drawn as ?): try the children in order until one doesn't fail. "Do this, *or else* that."

```mermaid
flowchart TD
    R["Fallback: pick the first that works"] --> A["Sequence: stay alive"]
    R --> B["Sequence: do the job"]
    R --> C["Action: wait at the dock"]
    A --> A1["Is the battery low?"]
    A --> A2["Action: go and charge"]
    B --> B1["Is a tote ready?"]
    B --> B2["Action: drive to packing"]
    B --> B3["Action: unload"]
```

Priority is simply left to right. The battery check gets asked again on every tick, so it can interrupt a delivery without any extra arrows. A tiny version fits in a page:

```python
SUCCESS, FAILURE, RUNNING = "success", "failure", "running"

def sequence(*children):
    def tick(bot):
        for child in children:
            result = child(bot)
            if result != SUCCESS:
                return result
        return SUCCESS
    return tick

def fallback(*children):
    def tick(bot):
        for child in children:
            result = child(bot)
            if result != FAILURE:
                return result
        return FAILURE
    return tick

def check(test):
    return lambda bot: SUCCESS if test(bot) else FAILURE

def act(name, step):
    def tick(bot):
        bot["doing"] = name
        return step(bot)
    return tick

def charge(bot):
    bot["battery"] = min(100, bot["battery"] + 20)
    bot["charging"] = bot["battery"] < 90
    return RUNNING if bot["charging"] else SUCCESS

def drive(bot):
    bot["distance"] = max(0, bot["distance"] - 4)
    bot["battery"] -= 8
    return SUCCESS if bot["distance"] == 0 else RUNNING

def unload(bot):
    bot["totes"] -= 1
    bot["distance"] = 12
    return SUCCESS

tree = fallback(
    sequence(check(lambda b: b["battery"] < 25 or b["charging"]), act("charge", charge)),
    sequence(check(lambda b: b["totes"] > 0), act("drive", drive), act("unload", unload)),
    act("wait", lambda b: RUNNING))

bot = dict(battery=45, charging=False, totes=2, distance=12, doing="")
for tick in range(11):
    tree(bot)
    print(f"tick {tick:2d}: {bot['doing']:7} battery {bot['battery']:3d}%  totes {bot['totes']}  distance {bot['distance']:2d} m")
```

```text
tick  0: drive   battery  37%  totes 2  distance  8 m
tick  1: drive   battery  29%  totes 2  distance  4 m
tick  2: unload  battery  21%  totes 1  distance 12 m
tick  3: charge  battery  41%  totes 1  distance 12 m
tick  4: charge  battery  61%  totes 1  distance 12 m
tick  5: charge  battery  81%  totes 1  distance 12 m
tick  6: charge  battery 100%  totes 1  distance 12 m
tick  7: drive   battery  92%  totes 1  distance  8 m
tick  8: drive   battery  84%  totes 1  distance  4 m
tick  9: unload  battery  76%  totes 0  distance 12 m
tick 10: wait    battery  76%  totes 0  distance 12 m
```

Look at the moment when the battery drops below 25%: the robot goes to charge, *keeps* charging until it's nearly full (that's what the `charging` flag is for, so it doesn't bounce in and out at 25%), and then goes back to work. Nobody wrote a "resume" rule. This toy skips one thing real libraries do: *halting* an interrupted action, so that "drive" gets a chance to stop the wheels.

For real projects, use a library: **BehaviorTree.CPP** (C++, with trees stored in XML; ROS 2's navigation stack uses it) or **py_trees** (Python).

> **Try It Yourself (10 mins):** (a) Move the "stay alive" branch to second place. What could happen to the robot? (b) Add a highest-priority branch: if `bot["person_near"]` is true, stop. Where does it go, and what should it return? (c) Which would you use for an automatic door with four states, and why?

### 34. ROS 2: The Plumbing Everyone Shares

By now you've seen how many pieces one small robot has. **ROS 2** (the Robot Operating System) isn't an operating system. It's a set of libraries, tools and conventions that let those pieces run as separate programs, talk to each other, and be swapped for somebody else's better ones.

#### Which Version?

ROS 2 releases have alphabetical names and come out every May. The long-term support (LTS) releases arrive every two years:

| Release | Ubuntu version | Supported until |
| :--- | :--- | :--- |
| **Lyrical Luth** (LTS, May 2026) | 26.04 | May 2031 |
| **Jazzy Jalisco** (LTS, May 2024) | 24.04 | May 2029 |
| **Humble Hawksbill** (LTS, May 2022) | 22.04 | May 2027 |

**Start with Lyrical on Ubuntu 26.04** unless a package or a robot you depend on needs an older one. Windows 11 is also a top-tier platform for Lyrical. macOS is tier 3, which means building from source and fending for yourself, so Mac users mostly run it in a Linux virtual machine or a container. Old tutorials that say `roscore` or `catkin_make` are for ROS 1, whose last release reached end of life in May 2025.

#### The Ideas

```mermaid
flowchart TD
    CAM["camera node"] -- "/image" --> TAG["tag detector node"]
    TAG -- "/tags" --> EKF["localization node"]
    DRV["base driver node"] -- "/odom, /imu" --> EKF
    EKF -- "/tf" --> NAV["navigation nodes"]
    LID["lidar node"] -- "/scan" --> NAV
    NAV -- "/cmd_vel" --> DRV
```

- **Node:** one program with one job.
- **Topic:** a named stream of messages. Publishers and subscribers don't know about each other, which is why you can replace a real lidar with a simulated one and nothing else notices.
- **Service:** ask a question, get an answer ("save the map").
- **Action:** a long job with progress and cancel ("drive to packing").
- **Parameters:** settings you can change without recompiling.
- **tf2:** keeps track of every coordinate frame over time (map → odom → base_link → camera), so you never multiply those matrices by hand.
- **QoS** (quality of service): whether messages must arrive (*reliable*) or may be dropped (*best effort*), among other settings. **If a subscriber receives nothing at all, suspect mismatched QoS first.** Sensor drivers often publish as best effort, and a reliable subscriber won't connect to that.

#### Hello, Robot

After following the official installation page (`docs.ros.org`, "Lyrical," Ubuntu deb packages; it sets up the package repository, then `sudo apt install ros-lyrical-desktop`), two terminals prove that it works:

```bash
source /opt/ros/lyrical/setup.bash
ros2 run demo_nodes_cpp talker        # terminal 1
ros2 run demo_nodes_py listener       # terminal 2 (source the setup file there too)
```

And here's the wheel-odometry idea from Section 20 as a node. It turns joint speeds into a pose estimate:

```python
# odom_node.py (needs ROS 2, so it's not run on its own here)
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        self.r = self.declare_parameter("wheel_radius", 0.05).value
        self.b = self.declare_parameter("track", 0.36).value
        self.x = self.y = self.th = 0.0
        self.last = None
        self.pub = self.create_publisher(Odometry, "odom", 10)
        self.create_subscription(JointState, "joint_states", self.on_joints, 10)

    def on_joints(self, msg):
        left, right = (msg.position[msg.name.index(n)] for n in ("left_wheel", "right_wheel"))
        if self.last is not None:
            dl, dr = (left - self.last[0]) * self.r, (right - self.last[1]) * self.r
            d, dth = (dl + dr) / 2, (dr - dl) / self.b
            self.x += d * math.cos(self.th + dth / 2)
            self.y += d * math.sin(self.th + dth / 2)
            self.th += dth
        self.last = (left, right)
        out = Odometry()
        out.header.stamp = msg.header.stamp          # time of measurement, not of arrival
        out.header.frame_id, out.child_frame_id = "odom", "base_link"
        out.pose.pose.position.x, out.pose.pose.position.y = self.x, self.y
        out.pose.pose.orientation.z = math.sin(self.th / 2)
        out.pose.pose.orientation.w = math.cos(self.th / 2)
        self.pub.publish(out)

def main():
    rclpy.init()
    rclpy.spin(WheelOdometry())

if __name__ == "__main__":
    main()
```

*This node and the commands above were written from the official documentation and only checked for Python syntax. They weren't run, because this guide was prepared on a Mac without ROS installed.*

#### The Parts You Won't Have to Write

| Package | Does | Replaces from this guide |
| :--- | :--- | :--- |
| **ros2_control** | Real-time motor control interfaces | Section 27's plumbing |
| **robot_localization** | EKF/UKF fusion with configuration files | Section 28 |
| **slam_toolbox** | 2D lidar mapping | Section 22 |
| **Nav2** | Planners, controllers, costmaps, recovery behaviors | Sections 23, 24, 29 and 33 |
| **MoveIt 2** | Arm planning, IK, collision checking | Section 21 |
| **rviz2, Foxglove** | See what the robot thinks | Your print statements |

So why did we write our own? Because when Nav2 drives your robot into a rack, its settings have names like *lookahead distance*, *inflation radius* and *transform tolerance*, and now you know what every one of them does.

#### Should You Use ROS at All?

Use it when you have several sensors, want existing navigation or arm planning, or work in a team. Skip it for a line follower, a single-purpose gadget, or anything that fits comfortably on one microcontroller. For fast motor loops, keep the microcontroller either way and bridge to ROS over serial or with **micro-ROS**.

> **Try It Yourself (10 mins):** (a) For Trundle, sort these into topic, service or action: gyro readings, "go to packing," "clear the map," battery voltage. (b) A lidar topic shows up in `ros2 topic list`, but your node never gets a message. What are your first two guesses? (c) With ROS installed, run the talker and look at it with `ros2 topic echo /chatter` and `ros2 topic hz /chatter`.

### 35. Simulators: Crash for Free

We wrote our own simulator to see inside it. For real projects, use one that already has contact physics, sensors and 3D models.

| Simulator | Best for | Runs on | Notes (December 2026) |
| :--- | :--- | :--- | :--- |
| **Gazebo** | ROS 2 robots with sensors | Linux first | Jetty is the LTS release paired with Lyrical. "Gazebo Classic" is retired, so avoid old tutorials |
| **MuJoCo** | Arms, legs, contact, learning | Linux, macOS, Windows | Version 4.2, Apache 2.0, installs from PyPI in seconds |
| **Webots** | Teaching, complete robots out of the box | Linux, macOS, Windows | R2027a, Apache 2.0, very beginner-friendly |
| **Isaac Sim** | Photorealistic sensors, big parallel training | Linux or Windows with an NVIDIA RTX GPU | Powerful and hungry |

The easiest first step is MuJoCo, because it's one `pip` package. Here's the cart-pole from Section 17 in a simulator we *didn't* write, using the gains computed there without any changes:

```python
import mujoco
import numpy as np
XML = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body name="cart">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom type="box" size="0.1 0.05 0.03" mass="1.0"/>
      <body name="pole">
        <joint name="hinge" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.5" size="0.005" mass="0.001"/>
        <geom type="sphere" pos="0 0 0.5" size="0.02" mass="0.2"/>
      </body>
    </body>
  </worldbody>
  <actuator><motor joint="slide" ctrlrange="-20 20" ctrllimited="true"/></actuator>
</mujoco>"""
K = np.array([-20.0, -23.7, -125.4, -27.4])            # straight from Section 17

model = mujoco.MjModel.from_xml_string(XML)
model.geom_contype[:] = 0                               # nothing here needs to collide
for lean in (5, 15, 45, 60):
    data = mujoco.MjData(model)
    data.qpos[1] = np.radians(lean)
    peak = 0.0
    while data.time < 8 and abs(data.qpos[1]) < np.pi / 2:
        x, phi = data.qpos
        xd, phid = data.qvel
        data.ctrl[0] = -K @ [x, xd, phi, phid]
        mujoco.mj_step(model, data)
        peak = max(peak, abs(data.qpos[0]))
    result = "fell over" if abs(data.qpos[1]) >= np.pi / 2 else f"balanced, cart moved up to {peak:.2f} m"
    print(f"start leaning {lean:2d} deg -> {result}")
```

```text
start leaning  5 deg -> balanced, cart moved up to 0.09 m
start leaning 15 deg -> balanced, cart moved up to 0.29 m
start leaning 45 deg -> balanced, cart moved up to 1.80 m
start leaning 60 deg -> fell over
```

Run it with `uv run --no-project --with numpy --with mujoco python cartpole.py`. The travel distances land close to Section 17's (this version reads the true state, with no sensor noise and no observer). Two independent implementations agreeing is good evidence that both are right, and it's a habit worth keeping.

#### The Sim-to-Real Gap

A controller that's perfect in simulation often stumbles on the real robot. The usual suspects are delay, friction, backlash, flexibility, and sensors that are too clean. The remedies:

1. **Add delay and noise to the simulator,** and more than you think.
2. **Identify the real system** and put *those* numbers in.
3. **Domain randomization:** vary mass, friction and delay from run to run, so your controller (or learned policy) can't rely on any exact value.
4. **Keep margins.** Sections 15 and 25 are your protection.

> **Try It Yourself (12 mins):** (a) In the MuJoCo example, raise the ball's mass from 0.2 to 0.5 kg without changing $K$. Does 15° still work? (b) Delay the control by queueing 20 commands and applying the oldest (40 ms). What happens? Then try 40 commands (80 ms). (c) Which of the four simulators would you pick for a lidar robot with ROS 2, and which for a two-finger gripper?

### 36. Vision and Learning, Honestly

You've seen the videos: robots folding laundry, robots doing parkour. What's real, and what should *you* use?

#### Perception: a Solved-Enough Problem

Finding and outlining objects in images is the most mature part of robot learning. A pretrained detector, fine-tuned on a few hundred of your own labeled pictures, often works well. Two habits keep it honest. Test it on images from *your* robot's camera, in *your* lighting, with motion blur. And treat its output like any other sensor: it has noise, delay, outliers and blind spots, so it feeds an estimator instead of driving the motors directly. If the thing can carry a printed tag, skip the neural network and use the tag.

#### Three Ways to Learn a Behavior

- **Imitation learning:** a person teleoperates the robot dozens to hundreds of times, and a network learns to map camera images to motions. It's practical today for tabletop tasks that are hard to describe in code. The open-source **LeRobot** project bundles datasets, models and support for inexpensive arms.
- **Reinforcement learning (RL):** the robot tries things in simulation, millions of times, and gets a score. It shines where physics is well simulated and the goal is easy to score. Walking is the star example, and many of today's quadrupeds walk with learned policies.
- **Vision-language-action models (VLAs):** large networks pretrained on many robots' data, which take images and a sentence ("put the cup on the shelf") and output motions. Open ones include OpenVLA (about 7 billion parameters) and the much smaller SmolVLA (about 450 million, meant to be trained on a single consumer GPU).

#### The Honest Part

- **Demos are the best take.** Ask for the success rate, over how many tries, in how many *new* places, at what speed, and whether the video was sped up.
- **Benchmarks saturate.** Several models score in the high 90s on popular simulated benchmarks. That tells you little about your kitchen.
- **95% isn't very good.** A robot that fails one time in twenty needs a person nearby all day. Classical industrial cells run for weeks between faults.
- **There's no margin to compute.** Section 15's phase margin tells you how far a loop is from trouble. A learned policy gives you no such number, so you have to test far more.
- **Data is the real cost,** in time and in people.

#### A Sensible Division of Labor

Let learning handle what's hard to describe: recognizing things, choosing a grasp, walking on rubble. Let classical control handle what's easy to describe and must never fail: motor loops, joint limits, speed limits, stopping. In practice the learned policy proposes a target a few times a second, and an ordinary controller with hard limits carries it out. The stop field from Section 31 doesn't care how clever the thing above it is, and that's its best feature.

*The "Pro Enough" Guide to Machine Learning Fundamentals* covers training, testing and data leakage, which matter just as much when the output is a motor command.

> **Try It Yourself (5 mins):** (a) A video shows a robot making coffee. Write four questions you'd ask before believing that it could do so in your kitchen. (b) A policy succeeded in 19 of 20 tries. What does the rule of thumb from Section 30 suggest about claiming "95% reliable"? (c) Trundle needs to know whether a tote is on board. Neural network, or something simpler?

### 37. Drones and Legged Robots, in Outline

Two families deserve a short tour, because they stretch the same ideas in interesting directions.

#### Drones: Cascades in the Sky

A quadcopter has four propellers and six ways to move, so it can't command them all. To go sideways it has to *tilt*. Two propellers spin one way and two the other, so their twisting effects cancel, and speeding up one pair turns the craft. The control is Section 16's cascade, four layers deep:

**position → velocity → tilt angle → rotation rate → motor speeds**

The innermost rate loop runs at hundreds to thousands of times a second, because a quadcopter is unstable: stop controlling it for a fraction of a second and it tumbles. That's why you use a proven flight controller (**PX4** and **ArduPilot** are the big open-source autopilots, and both have simulators) and put your own code *above* it, sending velocities or waypoints.

The rules matter as much as the physics. In the US, as of late 2026, recreational flyers have to pass the free TRUST safety test, keep the drone in sight, stay at or below 400 feet in uncontrolled airspace, and get permission in controlled airspace. Drones over 0.55 lb (250 g) must be registered, and a drone that has to be registered must also broadcast Remote ID, unless you fly at a recognized site. Flying for work needs a Part 107 certificate. Other countries have their own systems. Check the FAA's website or your national authority before every new kind of flight.

> [!CAUTION]
> **Take the propellers off** whenever a drone is powered on the bench. Every time. Carbon-fiber propellers cut to the bone, and "it was disarmed" is what people say afterward.

#### Legs: Controlled Falling

A wheeled robot stands still by doing nothing. A legged one has to keep choosing where to push. The key concept is the **support polygon**, the area enclosed by the feet on the ground. If the robot moves slowly and keeps its center of mass above that area, it's **statically stable**. Four-legged robots can creep that way, lifting one foot at a time. Running, trotting and most two-legged walking are **dynamically stable**: always falling and always catching it, by placing the next foot in the right spot.

A traditional walking controller has a planner that picks footholds, a **model predictive controller** that decides how hard each foot should push over the next half second or so, and a **whole-body controller** that turns those forces into joint torques through $\tau = J^\top F$, the very same formula as in Section 21. Learned policies now replace some or all of this on many robots, especially on rough ground.

Humanoids add a safety problem that wheels don't have. Cutting the power, our favorite safe state, makes them fall over, possibly on somebody. That's one reason the safety standards for balancing robots are still being worked out.

> **Try It Yourself (5 mins):** (a) A 1.2 kg drone hovers on four propellers. How much thrust does each one make, in newtons? (b) It tilts by 20° while holding its height. What's its sideways acceleration? (Hint: $g\tan\theta$.) (c) Is a three-legged stool statically stable? What about you, standing on one foot?

### 38. Testing and Logging: How Robots Get Good

The difference between a demo and a product is mostly this section.

#### Log Everything, From Day One

When something goes wrong you get *one* look at it. Record, with timestamps on a single clock:

- raw sensor data (before filtering),
- estimates **and their uncertainties**,
- every setpoint, and what came out of every controller,
- mode changes, faults and rejected measurements,
- battery voltage and currents,
- the software version and every parameter value.

In ROS 2, `ros2 bag record` does most of this, and by default stores it in **MCAP** files, an open format you can also use without ROS. On a small robot, a CSV line at 20 Hz is infinitely better than nothing. Section 31's autopsy took one log and five minutes. Without the rejected-tag counter in it, we'd still be blaming the path follower.

#### The Testing Ladder

| Rung | What you run | Finds |
| :--- | :--- | :--- |
| 1. **Unit tests** | Math functions: angle wrap, IK → FK, Jacobians against numeric slopes | Sign errors, units |
| 2. **Replay** | New estimator code on *old recorded data* | Regressions, with real noise |
| 3. **Simulation, many seeds** | Whole missions, random noise and faults | Logic errors, rare events |
| 4. **Hardware in the loop** | The real microcontroller, a simulated robot | Timing, drivers |
| 5. **Wheels up** | The real robot on a block | Wiring, directions |
| 6. **Fenced area, slow** | The real robot, real floor | Everything you didn't model |
| 7. **Real place, watched** | Real people and clutter | Everything else |

Don't skip rungs, and when you find a bug on a high one, write a test for it on the lowest rung that could have caught it. The code for this guide has 11 tests that run in a few seconds. One of them checks that the wet-floor run *still crashes* without the fixes, because a failure you understand is worth keeping.

#### Test the Bad Days

Write a list of faults and cause each one on purpose: unplug the lidar, cover the camera, swap two tags, kill the planner process, pull the Wi-Fi, run the battery low, put a sock on a wheel. For each, decide *beforehand* what the robot should do. The answer is usually "stop, and say why."

#### Measure What You Care About

"It works" isn't a number. Good ones include success rate over $n$ tries, **interventions per hour**, error at the 95th percentile (not the average), and the closest approach to any obstacle. Track them for every software version and you'll notice when an "improvement" isn't one.

> [!TIP]
> **Film your tests.** A phone on a tripod, with a clock or the log's start time in view, settles more arguments than any plot.

> **Try It Yourself (10 mins):** (a) Write a unit test for `ik` in Section 21: for 100 random reachable points, FK of the answer should give the point back. (b) List five faults for a robot you know, and the correct response to each. (c) Your robot completed 48 of 50 deliveries last week and 49 of 50 this week. Is the new version better?

### 39. My Robot Shakes, Drifts or Drives into Walls, Now What?

Take a breath, press stop, and don't touch the gains yet. Almost every robot problem yields to one strategy: **find the lowest layer that's misbehaving.** If the wheels don't follow their commanded speeds, there's no point in debugging the planner.

```mermaid
flowchart TD
    A["Something's wrong"] --> B["Power steady, no resets?"]
    B -- "no" --> B1["Wiring, battery, regulator: §7"]
    B -- "yes" --> C["Sensors sane with the robot parked?"]
    C -- "no" --> C1["Mounting, units, signs, noise (Sections 8 and 9)"]
    C -- "yes" --> D["Wheels or joints follow their setpoints?"]
    D -- "no" --> D1["Inner loop: gains, delay, saturation (Sections 12 to 16)"]
    D -- "yes" --> E["Does the estimated pose match a tape measure?"]
    E -- "no" --> E1["Calibration, slip, filter tuning (Sections 18 to 20, 31)"]
    E -- "yes" --> F["Map, planner or follower (Sections 22 to 24)"]
```

#### It Shakes

| What you see | Likely cause | Test and fix |
| :--- | :--- | :--- |
| Fast buzz, even standing still | Gain too high, or D amplifying noise | Halve $K_p$. If the buzz stops, retune with margins (Section 15) |
| Slow sway around the target | Too much I, or an outer loop as fast as its inner one | Halve $K_i$; slow the outer loop by 3x |
| Small hunting around the setpoint | Backlash or stiction with an integral term | Add a small deadband; freeze the integral inside it |
| Started shaking after a software change | More delay: a new filter, a busier CPU, Wi-Fi | Log loop times; measure the delay |
| Shakes only when loaded, or only when empty | The plant changed and the gains didn't | Tune for the worst case, or schedule gains by load |
| Weaves along a straight path | Lookahead too short for the latency | Raise the lookahead (Section 24) |

#### It Drifts

| What you see | Likely cause | Test and fix |
| :--- | :--- | :--- |
| Curves gently when told "straight" | Wheel size mismatch, or no wheel speed loop | Calibrate (Section 20) |
| Heading turns while it's parked | Gyro bias | Average the gyro for a few seconds at startup |
| Position right, then suddenly jumps | A misread tag, or a false loop closure | Log the innovations; add gating |
| Turns too far or too little | Wrong track width | The ten-spins test |
| Fine at first, awful after minutes | Pure dead reckoning | Add something absolute: tags, lidar, a map |
| Confident and wrong | $Q$ too small; good measurements being gated out | Count the rejections (Section 31) |

#### It Drives into Walls

| What you see | Likely cause | Test and fix |
| :--- | :--- | :--- |
| Runs away at full speed at once | Motor or encoder direction reversed: positive feedback | Wheels up; check signs by hand |
| Overshoots every stop | Windup, or no deceleration limit | Anti-windup; use a motion profile |
| Clips the inside of corners | Lookahead too long, inflation too small | Shorten one, enlarge the other |
| Hits only glass, table edges or black objects | The sensor can't see them | Add a second kind of sensor, and a bumper |
| Turns the wrong way near ±180° | Angle wrap | Wrap every difference (Section 3) |
| Refuses to move | Start or goal inside an inflated obstacle | Look at the costmap; check the footprint |
| Fine in simulation, crashes in reality | Delay, slip, friction | Add them to the simulator until it fails the same way |

#### It Reboots, or Acts Haunted

Resets when the motors start: brownout (Section 7). Random I2C errors when moving: motor noise, long wires, missing pull-ups. Works on the bench but not on the floor: a loose connector. Wiggle every wire while it's running, wheels up. It's embarrassing how often that's the answer.

#### The Five-Minute Triage

1. **Stop, and save the log** before restarting anything.
2. **What changed** since it last worked? Undo that.
3. **Plot setpoint against measurement** for the lowest loop. Then the next one up.
4. **Check units and signs** by moving the robot by hand and watching the numbers.
5. **Change one thing,** and predict the result before you test it. If the prediction's wrong, your idea of the problem is too.

> **Try It Yourself (8 mins):** Diagnose these, naming the layer and your first test. (a) A robot tracks its speed setpoints perfectly but always ends up 10% short. (b) An arm holds position with a faint buzz that disappears when you hold it lightly with your hand. (c) A robot that worked for months starts to weave on the day the team adds video streaming.

### 40. Where to Go Next

You can now size a motor, close a loop with margin to spare, fuse sensors, plan a path, and explain a crash. That's a lot. That's *pro enough*.

#### Three Good Next Projects

1. **Break Trundle.** Add a second robot, camera latency, or slip detection from the exercise in Section 31. It costs nothing, and you'll learn the most from it.
2. **Build a balancing robot or a two-wheeler.** One IMU, two encoder motors, one evening of wiring and many evenings of Section 13. Reuse the bring-up list from Section 32.
3. **Run Nav2 in Gazebo,** then put its settings next to this guide's section numbers. By the second day you'll be tuning on purpose.

#### Where the Field Goes Deeper

- **Control:** robust and optimal control, model predictive control, nonlinear and adaptive control. The next real step is a proper course with proofs.
- **Estimation:** factor graphs, visual-inertial odometry, particle filters.
- **Manipulation:** grasping, force control, contact-rich tasks.
- **Fleets:** traffic rules and scheduling for a hundred robots. Surprisingly, it becomes a software and operations problem.
- **Safety engineering:** functional safety is a career, robots need more people in it, and it pays.

#### Sibling Guides

*Embedded Electronics* and *Electronics Fundamentals* for the hardware underneath; *Building Lasers, Sonar & Sensing Devices* for sensors; *Differential Equations* and *Linear Algebra* for the math; *3D Math & Transformations* for arms and cameras; *Signal Processing* for filters; *3D Printing & CAD* for brackets; and *Python* for everything in between.

Robots are humbling. They'll find the one case you didn't think of and demonstrate it in front of your boss. But the first time something you built looks around, decides, and trundles off to do the right thing by itself, you'll understand why people put up with all that. Go and build something that moves.

> **Try It Yourself (as long as you like):** Write down the robot you want to build, in one sentence. Then write its requirements table (Section 25), size its motors (Section 5), and list the three ways it's most likely to fail (Section 31). You now have a better plan than most robots ever get.

## Appendix A: The "Pro Enough" Robotics & Control Cheat Sheet

### Safety and Bring-Up

| Job | Rule or formula |
| :--- | :--- |
| Stopping distance | $d = v\,t_\text{react} + v^2/(2a)$ |
| Kinetic energy | $\tfrac12 mv^2$ |
| First power-on | Wheels up, low voltage limit, a hand on the stop |
| E-stop | Cuts motor power, wired normally closed, release doesn't restart |
| Watchdog | No fresh command for about 200 ms: stop the motors and reset the PID |
| Battery | Fuse near the positive terminal; LiPo 4.2 V full, don't go much below 3 V per cell |
| Bring-up order | Power, encoders by hand, motors open loop, watchdog, wheel loops, system ID, odometry, tags, EKF, autonomy |

### Conventions and Units

| Thing | Convention |
| :--- | :--- |
| Robot frame | X forward, Y left, Z up; counterclockwise is positive |
| Angles | Radians in code; wrap every difference with `atan2(sin(d), cos(d))` |
| Speed | 1 rad/s = 9.55 rpm |
| Wheel | $v = \omega r$ |
| Encoder distance per count | $2\pi r\,/\,(\text{pulses} \times 4 \times \text{gear ratio})$ |

### Motors and Gears

| Quantity | Formula |
| :--- | :--- |
| Torque and speed after gears | $\tau_\text{out} = \eta N\tau$, $\ \omega_\text{out} = \omega/N$ |
| Force to move a robot | $F = mg\sin\alpha + C_{rr}\,mg + ma$ |
| Wheel torque, 2 driven wheels | $\tau = Fr/2$ |
| Motor voltage | $V = IR + K_e\omega$ |
| Motor torque | $\tau = K_tI$ (in SI units $K_t = K_e$) |
| Stall current | $V/R$ |
| Peak power | At half of no-load speed |
| Continuous load | Stay under about a quarter of stall torque |
| Supply sag | $V = V_\text{rest} - I\,R_\text{pack}$ |

### Control

| Job | Formula or rule |
| :--- | :--- |
| PID | $u = K_pe + K_i\int e\,dt + K_d\,\dv{e}{t}$ |
| Convert forms | $K_i = K_p/T_i$, $\ K_d = K_pT_d$ |
| First-order plant | $G(s) = K/(\tau_ms + 1)$; 63% of the way after $\tau_m$, 98% after $4\tau_m$ |
| SIMC PI | $K_p = \tau_m/\big(K(\tau_c + \theta)\big)$, $\ T_i = \min(\tau_m,\ 4(\tau_c + \theta))$ |
| Tight but safe | $\tau_c = \theta$; larger is calmer |
| Damping and frequency from a pole $-\sigma \pm j\omega_d$ | $\omega_n = \sqrt{\sigma^2 + \omega_d^2}$, $\ \zeta = \sigma/\omega_n$, settles in about $4/\sigma$ |
| Phase lost to delay | $57.3\,\omega\,\theta$ degrees |
| Delay you can still afford | Phase margin in radians, divided by $\omega_c$ |
| Healthy margins | Gain at least 2 (6 dB), phase 45° to 70° |
| Cascade | Inner loop 3 to 10 times faster; tune from the inside out |
| Trapezoidal move | $t = D/v + v/a$ if $D \ge v^2/a$, otherwise a triangle with peak $\sqrt{Da}$ |
| Bryson's rule | $Q_{ii} = 1/(\text{largest OK error})^2$, $\ R_{ii} = 1/(\text{largest OK effort})^2$ |

| PID checklist in code | Why |
| :--- | :--- |
| Fixed time step, `dt` in the math | Gains keep their meaning |
| Derivative on the measurement, filtered | No kick, less noise |
| Clamp the output, with anti-windup | Fast recovery from saturation |
| Reset on enable and after a timeout | No stale integral |
| Feedforward first, PID for the rest | Fast *and* gentle |

### Estimation

| Job | Formula |
| :--- | :--- |
| One-number Kalman update | $K = P/(P + R)$, $\ x \leftarrow x + K(z - x)$, $\ P \leftarrow (1 - K)P$ |
| Predict | $\mathbf{x} \leftarrow F\mathbf{x}$, $\ P \leftarrow FPF^\top + Q$ |
| Update | $S = HPH^\top + R$, $\ K = PH^\top S^{-1}$, $\ \mathbf{x} \leftarrow \mathbf{x} + K(\mathbf{z} - H\mathbf{x})$ |
| Outlier gate | Reject if $\mathbf{y}^\top S^{-1}\mathbf{y} > 13.8$ (two measurements, 99.9%) |
| Averaging $n$ samples | Random noise shrinks by $\sqrt n$; bias doesn't |
| Heading error | 1° costs 1.7 cm sideways per meter |
| Log-odds | $\ell = \ln\big(p/(1 - p)\big)$, $\ p = 1/(1 + e^{-\ell})$ |

### Moving Around

| Job | Formula |
| :--- | :--- |
| Differential drive | $v = (v_R + v_L)/2$, $\ \omega = (v_R - v_L)/b$ |
| Back to wheel speeds | $v_{R,L} = v \pm \omega b/2$ |
| Turning radius | $R = v/\omega$ |
| Track calibration | $b_\text{new} = b_\text{old} \times \text{turns commanded}/\text{turns made}$ |
| Joint speeds and forces | $\dot{\mathbf{x}} = J\dot{\mathbf{q}}$, $\ \boldsymbol\tau = J^\top\mathbf{F}$ |
| Pure pursuit | $\kappa = 2y/L^2$, $\ \omega = v\kappa$ |
| Speed in a curve | $v \le \sqrt{a_\text{lat}R}$ |
| A* | Expand the smallest $f = g + h$, where $h$ never overestimates |
| Inflation | Robot radius plus your error budget |
| Rule of three | $n$ runs with no failure: the true rate is probably below $3/n$ |

### Everyday ROS 2 Commands

*From the official documentation; not run for this edition (Section 34).*

| Job | Command |
| :--- | :--- |
| Load ROS in this terminal | `source /opt/ros/lyrical/setup.bash` |
| List nodes, topics | `ros2 node list`, `ros2 topic list` |
| Watch a topic, measure its rate | `ros2 topic echo /odom`, `ros2 topic hz /odom` |
| Check QoS settings | `ros2 topic info /scan --verbose` |
| Read or set a parameter | `ros2 param get NODE NAME`, `ros2 param set NODE NAME VALUE` |
| Record, replay | `ros2 bag record -a`, `ros2 bag play DIRECTORY` |
| Build a workspace | `colcon build --symlink-install` |
| Start several nodes | `ros2 launch PACKAGE FILE` |

### Five-Minute Triage

1. Stop, and save the log.
2. What changed?
3. Plot setpoint against measurement for the lowest loop, then go up.
4. Check units and signs by moving the robot by hand.
5. Change one thing, and predict the result first.

## Appendix B: The "Pro Enough" Glossary

### A

- **A\*:** a shortest-path search on a graph or grid that uses a heuristic to look toward the goal first.
- **Absolute encoder:** an encoder that knows its angle at power-up, without a homing move.
- **Accelerometer:** a sensor that measures acceleration, including the constant pull of gravity.
- **Ackermann steering:** car-style steering, with the front wheels turning at slightly different angles.
- **Action (ROS):** a long-running request that reports progress and can be canceled.
- **Actuator:** anything that turns energy into motion: a motor, a pneumatic cylinder, a hobby servo.
- **Admissible heuristic:** a cost-to-go guess that never overestimates; A* needs one to guarantee the shortest path.
- **AMCL (Adaptive Monte Carlo Localization):** a particle filter that locates a robot on a known map.
- **AMR (Autonomous Mobile Robot):** a mobile robot that plans its own route instead of following a fixed track.
- **Anti-windup:** any method that keeps the integral term from growing while the actuator is saturated.
- **AprilTag:** a family of printed square markers that a camera can identify and locate.
- **ArduPilot:** open-source autopilot software for drones, planes, rovers and boats.
- **ArUco:** another family of printed square markers, supported directly by OpenCV.

### B

- **Back-calculation:** an anti-windup method that feeds the clipped part of the output back into the integral.
- **Back-EMF:** the voltage a spinning motor generates against its supply, proportional to speed.
- **Backdrivable:** able to be moved by pushing on the output.
- **Backlash:** the small free play when a gear train changes direction.
- **Bandwidth:** roughly, the highest frequency a loop can follow.
- **Behavior tree:** a tree of tasks and checks, ticked many times a second, that decides what a robot does.
- **BehaviorTree.CPP:** an open-source C++ library for behavior trees.
- **Bias:** a constant or slowly changing sensor error that averaging can't remove.
- **BLDC (Brushless DC) motor:** a motor whose currents are switched by electronics instead of brushes.
- **Bode plot:** two graphs, gain and phase, against frequency.
- **Brownout:** a supply dip that resets electronics.
- **Bryson's rule:** a starting point for LQR weights: one over the square of the largest acceptable value.
- **Buck regulator:** an efficient circuit that steps a voltage down.
- **Bumpless transfer:** switching a controller on without a jump in its output.

### C

- **Cascade:** loops inside loops, where the outer one sets the target of the inner one.
- **Closed-loop:** control that measures its result and corrects.
- **colcon:** the command that builds ROS 2 workspaces.
- **Collaborative application:** the current standards' term for a task that people and a robot share safely.
- **Commutation:** switching current between motor windings as the rotor turns.
- **Conditional integration:** anti-windup by pausing the integral while the output is saturated.
- **Configuration space:** the space of everything a robot can choose: for an arm, its joint angles.
- **Costmap:** a grid where each cell holds how undesirable it is to be there.
- **Covariance:** a matrix describing the uncertainty of several estimates and how they're linked.
- **Crossover frequency:** where the loop gain equals 1; roughly the loop's speed.
- **Cycloidal gearbox:** a compact high-ratio reducer that tolerates shocks.

### D

- **Damped least squares:** an inverse for Jacobians that stays calm near singularities.
- **Damping ratio ($\zeta$):** how quickly a wobble dies; 1 means no overshoot.
- **Dead reckoning:** estimating position only by adding up your own motion.
- **Dead time:** delay before anything happens at the output.
- **Deadband:** a small zone around zero that a controller or motor ignores.
- **Decibel (dB):** a logarithmic gain unit; $20\log_{10}$ of a ratio.
- **Derivative kick:** the output spike when a setpoint step goes through the D term.
- **Differential drive:** steering with two independently driven wheels.
- **Dijkstra's algorithm:** shortest-path search without a heuristic.
- **Domain randomization:** varying a simulator's physics so that a controller can't rely on exact values.
- **DWA (Dynamic Window Approach):** a local planner that tries reachable velocities and scores them.

### E

- **EKF (Extended Kalman Filter):** a Kalman filter for curved models, linearized at the current estimate.
- **Encoder:** a sensor that measures rotation.
- **Error budget:** a list of how much each part of a system may contribute to the total error.
- **E-stop (Emergency Stop):** a control that removes motion power, independent of software.

### F

- **FAA (Federal Aviation Administration):** the US aviation regulator, which also sets the drone rules.
- **Fallback:** a behavior tree node that tries its children until one doesn't fail.
- **Fast DDS:** the default ROS 2 communication layer in Lyrical.
- **Feedback:** using the measured result to correct the output.
- **Feedforward:** acting on what you already know, before any error appears.
- **Fiducial tag:** a printed marker with a known size and ID, used for locating.
- **Finite state machine (FSM):** named states with rules for moving between them.
- **First-order lag:** a system that approaches its final value exponentially.
- **FK (Forward Kinematics):** from joint angles to hand position.
- **FOC (Field-Oriented Control):** smooth brushless motor control that keeps current at the most useful angle.
- **FOPDT (First-Order Plus Dead Time):** the three-number plant model: gain, time constant, delay.
- **Foxglove:** a tool for viewing robot data and logs.

### G

- **Gain margin:** how much the loop gain could grow before instability.
- **Gazebo:** an open-source robot simulator closely tied to ROS.
- **Gearmotor:** a motor with a gearbox attached.
- **Global shutter:** a camera sensor that exposes all pixels at once.
- **Graph optimization:** finding the poses that best agree with all relative measurements.
- **Gyroscope (gyro):** a sensor that measures rotation rate.

### H

- **H-bridge:** four switches that drive a motor both ways.
- **Hardware in the loop (HIL):** testing the real controller against a simulated robot.
- **Harmonic (strain wave) gearbox:** a high-ratio, nearly backlash-free reducer.
- **Heuristic:** in A*, the guess of the remaining cost.
- **Home switch:** a switch at a known position that gives an incremental encoder its zero.
- **Humble Hawksbill:** the ROS 2 LTS release of 2022.
- **Hybrid A\*:** A* over positions *and* headings, for vehicles that can't turn on the spot.

### I

- **I2C (Inter-Integrated Circuit):** a two-wire bus for short connections between chips.
- **IK (Inverse Kinematics):** from hand position to joint angles.
- **Imitation learning:** training a policy on human demonstrations.
- **IMU (Inertial Measurement Unit):** a gyro and accelerometer in one chip, sometimes with a magnetometer.
- **Inflation:** growing obstacles by the robot's radius plus a margin.
- **Innovation:** the difference between a measurement and its prediction.
- **Isaac Sim:** NVIDIA's robot simulator with ray-traced sensors.
- **ISO (International Organization for Standardization):** publisher of the main robot safety standards.

### J

- **Jacobian:** the matrix of slopes that links small input changes to small output changes.
- **Jazzy Jalisco:** the ROS 2 LTS release of 2024.
- **Jerk:** the rate of change of acceleration.
- **Joseph form:** a covariance update that stays valid in the face of rounding errors.

### K

- **Kalman filter:** the optimal blend of prediction and measurement for linear systems with Gaussian noise.
- **Kalman gain:** how far the filter moves toward a measurement.
- **Kinematics:** the geometry of motion, without forces.

### L

- **LeRobot:** an open-source library for robot learning.
- **Lidar:** a sensor that measures distance with laser light.
- **LiFePO4 (Lithium Iron Phosphate):** a heavier, more tolerant lithium battery chemistry.
- **LiPo (Lithium Polymer):** a light, powerful battery type that needs careful handling.
- **Localization:** estimating where a robot is on a map.
- **Lockout/tagout:** the workplace procedure for isolating a machine's energy during service.
- **Log-odds:** a way of writing probability so that evidence can simply be added.
- **Lookahead distance:** how far ahead on the path a follower aims.
- **Loop closure:** recognizing a place and using that to correct a map.
- **Loop gain:** everything a signal is multiplied by in one trip around the loop.
- **Low-pass filter:** a filter that removes fast changes and adds delay.
- **LQG (Linear-Quadratic-Gaussian):** LQR combined with a Kalman filter.
- **LQR (Linear-Quadratic Regulator):** state feedback that minimizes a weighted sum of error and effort.
- **LTS (Long-Term Support):** a release that gets fixes for years.
- **Lyrical Luth:** the ROS 2 LTS release of 2026.

### M

- **Magnetometer:** a sensor that measures magnetic fields; a compass, when nothing disturbs it.
- **Mahalanobis distance:** distance measured in units of expected uncertainty.
- **Manipulator:** a robot arm.
- **MCAP:** an open log file format, the default for ROS 2 recordings.
- **Mecanum wheel:** a wheel with angled rollers that lets a robot move sideways.
- **micro-ROS:** ROS 2 for microcontrollers.
- **Microstep:** driving a stepper between its full steps.
- **Motion profile:** a planned position, speed and acceleration for every instant of a move.
- **Motor driver:** the power electronics between a controller and a motor.
- **MoveIt 2:** the ROS 2 framework for planning arm motion.
- **MPC (Model Predictive Control):** repeatedly optimizing the next stretch of motion and applying the first bit.
- **MPPI (Model Predictive Path Integral):** MPC by simulating many random control sequences and blending the good ones.
- **MuJoCo:** a fast open-source physics simulator, good at contact.

### N

- **Nav2:** the ROS 2 navigation stack.
- **No-load speed:** how fast a motor spins with nothing attached.
- **Node:** a ROS program with one job.
- **Nonholonomic:** unable to move in some direction directly, like a car sideways.
- **Normally closed:** a contact that conducts until it's operated, so a broken wire looks like a press.

### O

- **Observer:** a model running beside the plant, corrected by measurements, that estimates hidden states.
- **Occupancy grid:** a map of cells, each with a probability of being occupied.
- **Odometry:** position estimated from wheel motion.
- **Omni wheel:** a wheel with rollers around its rim that can slide sideways.
- **Open-loop:** control without measuring the result.
- **OpenCV:** the widely used open-source computer vision library.
- **OpenVLA:** an open vision-language-action model.
- **OSHA (Occupational Safety and Health Administration):** the US workplace safety agency.
- **Outlier:** a measurement that's wildly wrong rather than merely noisy.
- **Overshoot:** going past the target before settling.

### P

- **Part 107:** the FAA rules for non-recreational small drones.
- **Particle filter:** an estimator that keeps many guesses and lets measurements choose among them.
- **Phase margin:** how many degrees of extra lag the loop can take at crossover.
- **PID (Proportional-Integral-Derivative):** feedback from present, accumulated and changing error.
- **Planetary gearbox:** a compact gearbox with several gears orbiting a central one.
- **Plant:** the thing being controlled.
- **PMSM (Permanent Magnet Synchronous Motor):** a brushless motor designed for smooth sinusoidal currents.
- **Pneumatic:** powered by compressed air.
- **Pole:** a value of $s$ that makes a transfer function's denominator zero; it sets how the system behaves on its own.
- **Pose:** position plus orientation.
- **Pose graph:** poses connected by relative measurements, used in SLAM.
- **Process variable:** the measured value that a controller tries to bring to the setpoint.
- **Protective stop:** an automatic stop triggered by a sensor.
- **Pure pursuit:** a path follower that steers along an arc toward a point ahead.
- **PWM (Pulse-Width Modulation):** fast on-off switching that acts like an adjustable voltage.
- **PX4:** an open-source drone autopilot.
- **py_trees:** an open-source Python library for behavior trees.
- **python-control:** a Python library for control analysis.

### Q

- **QoS (Quality of Service):** ROS 2 settings for how messages are delivered.
- **Quadrature:** two encoder signals a quarter cycle apart, which reveal direction.

### R

- **Regulated pure pursuit:** pure pursuit that slows for curves and obstacles.
- **Relay test:** finding a loop's ultimate gain by switching the output on and off.
- **Remote ID:** a broadcast by drones of their identity and location, like a license plate.
- **RL (Reinforcement Learning):** learning by trial and reward.
- **robot_localization:** a ROS package with ready-made EKF and UKF fusion.
- **Root locus:** a map of how the closed-loop poles move as a gain grows.
- **ROS 2 (Robot Operating System 2):** libraries, tools and conventions for building robot software.
- **ros2_control:** the ROS 2 framework for hardware and real-time controllers.
- **Routh test:** a pencil-and-paper stability check for polynomials.
- **RRT (Rapidly-exploring Random Tree):** a planner that grows a random tree through free space.
- **RRT\*:** an RRT that keeps rewiring itself toward shorter paths.
- **Rule of three:** no failures in $n$ tries means the rate is probably below $3/n$ (95% confidence).
- **RViz (rviz2):** the ROS viewer for robots, maps and sensor data.

### S

- **S-curve:** a motion profile with limited jerk.
- **Saturation:** when an actuator can't give more.
- **Sequence:** a behavior tree node that runs its children in order until one isn't successful.
- **Service (ROS):** a request with one reply.
- **Setpoint:** the value you want.
- **Shortcut smoothing:** replacing pieces of a planned path with straight lines where they fit.
- **SIMC (Skogestad's IMC, also read as "simple control"):** tuning rules with one knob, based on a first-order-plus-dead-time model.
- **SimpleFOC:** an open-source library for field-oriented control.
- **Singularity:** a pose where an arm loses a direction of motion.
- **SLAM (Simultaneous Localization and Mapping):** building a map while locating yourself on it.
- **slam_toolbox:** a ROS 2 package for 2D lidar SLAM.
- **SmolVLA:** a small open vision-language-action model.
- **SPI (Serial Peripheral Interface):** a fast short-distance bus between chips.
- **Stall torque:** a motor's torque when it's held still.
- **Stanley controller:** a path follower that steers by the front axle's heading and sideways error.
- **State space:** describing a system with first-order matrix equations.
- **Statically stable:** balanced even when frozen in place.
- **Stepper motor:** a motor that moves in fixed steps.
- **Stiction:** friction that must be broken before motion starts.
- **Stop field:** a zone ahead of a robot that triggers a stop when something's in it.
- **Support polygon:** the area enclosed by a robot's contact points with the ground.
- **System identification (system ID):** finding a model's numbers from recorded data.

### T

- **tf2:** the ROS 2 library that tracks coordinate frames over time.
- **Time constant ($\tau_m$):** the time to cover 63% of a step.
- **Time-of-flight sensor:** a sensor that measures distance by timing light.
- **Topic:** a named stream of messages in ROS.
- **Track:** the distance between the left and right wheels.
- **Transfer function:** the ratio of output to input, written in terms of $s$.
- **Trapezoidal profile:** speed up, cruise, slow down.
- **TRUST (The Recreational UAS Safety Test):** the free test US hobby drone pilots must pass.

### U

- **UKF (Unscented Kalman Filter):** a Kalman filter that handles curves by pushing sample points through them.
- **Ultimate gain ($K_u$):** the proportional gain at which a loop just keeps oscillating.
- **UMBmark:** a square-driving test for calibrating odometry, from the University of Michigan.

### V

- **VLA (Vision-Language-Action model):** a network that turns images and an instruction into robot motion.
- **Visual SLAM:** SLAM with cameras.

### W

- **Watchdog:** a timer that forces a safe state when it isn't refreshed.
- **Webots:** an open-source robot simulator popular in teaching.
- **Whole-body controller:** software that turns desired forces and motions into torques for every joint.
- **Windup:** the integral term growing uselessly while the actuator is saturated.
- **Worm gear:** a high-ratio gear that usually can't be backdriven.

### X, Y, Z

- **Yaw:** rotation about the vertical axis; for a floor robot, its heading.
- **Zenoh:** a communication protocol available as an alternative ROS 2 middleware.
- **Ziegler–Nichols:** classic, aggressive PID tuning rules from 1942.

## Appendix C: Where to Learn More

### Books

- **Modern Robotics** (Kevin Lynch and Frank Park): arms, kinematics and motion planning done with care. The authors offer a free PDF and video lectures.
- **Feedback Systems** (Karl Johan Åström and Richard Murray): the best next step after Part 3. Free online.
- **Probabilistic Robotics** (Sebastian Thrun, Wolfram Burgard and Dieter Fox): the classic on localization and mapping.
- **Introduction to Autonomous Mobile Robots** (Siegwart, Nourbakhsh and Scaramuzza): wheels, sensors and navigation in one place.
- **Planning Algorithms** (Steven LaValle): everything about Section 23 and far beyond. Free online.
- **Robotics, Vision and Control** (Peter Corke): lots of runnable examples; there's a Python edition.
- **Kalman and Bayesian Filters in Python** (Roger Labbe): a free, friendly book of interactive notebooks.
- **Behavior Trees in Robotics and AI** (Michele Colledanchise and Petter Ögren): short and clear, with a free preprint.
- **Underactuated Robotics** and **Robotic Manipulation** (Russ Tedrake): free course notes from MIT, for when you're ready for legs and hands.

### Documentation

- **docs.ros.org:** ROS 2 tutorials. Choose your release in the version menu first.
- **docs.nav2.org:** navigation, including a good first-time robot setup guide.
- **gazebosim.org**, **mujoco.readthedocs.io** and **cyberbotics.com** (Webots): simulator docs and examples.
- **python-control.readthedocs.io:** Bode plots, root loci and LQR in Python.
- **docs.simplefoc.com:** brushless motor control, explained for builders.
- **docs.px4.io** and **ardupilot.org:** drones, including simulators that need no drone.
- **faa.gov/uas:** the current US drone rules.
- **osha.gov**, under "Robotics": hazards and general guidance.

### Tutorials and Code

- **PythonRobotics** (Atsushi Sakai and contributors, on GitHub): short, readable implementations of localization, planning and path tracking.
- **Control Tutorials for MATLAB and Simulink** (University of Michigan): worked control problems, useful even without MATLAB.

### YouTube

- **Brian Douglas:** control theory with great drawings.
- **Steve Brunton:** state space, LQR and Kalman filters, in the *Control Bootcamp* series.
- **Articulated Robotics:** building a ROS 2 mobile robot step by step.
- **Cyrill Stachniss:** lectures on SLAM, filters and mobile robotics.
- **Northwestern Robotics:** short videos that go with *Modern Robotics*.

### Communities

- **Robotics Stack Exchange:** specific questions, good answers, and home of the ROS questions too.
- **Open Robotics Discourse:** ROS and Gazebo announcements and discussion.
- **r/robotics**, **r/ROS** and **r/ControlTheory:** project feedback and a sense of what people really use.
- **FIRST Robotics teams, university clubs and makerspaces:** the fastest way to learn is next to somebody who's already burned out a motor driver.

## Appendix D: Answers to the Exercises

Your wording will differ. For the open questions, these are sample answers.

### Part 1

- **§1.** For example, a cruise control senses speed, decides on throttle and moves the throttle: full feedback. A basic washing machine runs its cycle on a timer and has no idea whether your clothes are clean, so there's no feedback on the thing you care about.
- **§2.** (a) $1.2 \times 0.2 + 1.2^2/2 = 0.24 + 0.72 = 0.96$ m. (b) Solve $0.2v + v^2/2 = 0.8$: $v \approx 1.08$ m/s. (c) For example: pinch at the joints (low force limit, hands out while powered); arm drops when power is lost (rest position, support); arm swings into a face (speed limit, stay outside its reach, eye protection); gripper crushes a finger (current limit); cable snags (strain relief).
- **§3.** (a) Facing 180°, "ahead" is $-x$ and "right" is $+y$, so $(2 - 1,\ 2 + 0.3) = (1,\ 2.3)$. (b) You get 180°, exactly the wrong way; it should be 0°. Average the sines and the cosines separately, then use `atan2`.

### Part 2

- **§4.** (a) $0.7 \times 50 \times 0.05 = 1.75$ N·m at 120 rpm. (b) $0.05 \times 628 = 31.4$ W in, 22.0 W out; the rest is heat. (c) $9.8 \times (0.5 \times 0.4 + 0.6 \times 0.2) = 3.14$ N·m.
- **§5.** (a) $F = 3.9 + 10 = 13.9$ N, so 0.52 N·m per wheel at 13.3 rad/s (127 rpm). (b) Yes. It needs about 1.55 A, which is 19% of stall, and at that load it could reach 21.5 rad/s. (c) There's speed to spare, so go up a little: more reduction means less current and heat for the same wheel torque. If you care more about top speed, stay put.
- **§6.** (a) A stepper: exact positions, light load, no encoder needed. (b) A DC gearmotor with an encoder, or a brushless motor with one. (c) Brushless: power for its weight. (d) Pneumatic: simple, fast, and the air's already there.
- **§7.** (a) $(11.4 - 10.2)/10 = 0.12\ \Omega$. (b) $11.4 - 2.4 = 9.0$ V. (c) $(11.4 - 7)/0.12 \approx 37$ A, which sounds like a lot until two big motors stall together.
- **§8.** (a) $12 \times 4 \times 50 = 2{,}400$. (b) $\pi \times 80/2400 = 0.105$ mm. (c) One count per 20 ms: 5.2 mm/s.
- **§9.** (a) 60°. (b) $0.3/\sqrt{400} = 0.015$°/s, as long as the bias itself holds still. (c) 0.08 rad, or 4.6°.

### Part 3

- **§10.** (a) The load is worth 1 V, so the error is $1/12 = 0.083$ rad (final angle 0.917). (b) It got worse: the arm peaks at 1.355, 48% beyond where it settles, compared with 34% before. (c) Zero. If you know the gravity load, cancel it with feedforward and keep the integral for what you don't know.
- **§11.** (a) $K = 20/8 = 2.5$ rad/s per volt and $\tau_m = 0.25$ s. (b) $15/2.5 + 0.4 = 6.4$ V. (c) Badly. The fit lands on $K = 1.64$ with a friction of −1.79 V, which is nonsense, and it matches that one step just as closely. One steady level can't tell a small gain from a large friction.
- **§12.** (a) $5/200 = 0.025$. (b) It gets much worse: from 1.32 s to 2.73 s, while the anti-windup version stays at 0.39 s. (c) It has no memory. Its output depends only on the error right now.
- **§13.** (a) $K_p = 120/(0.8 \times 30) = 5.0$ % per °C and $T_i = \min(120, 120) = 120$ s. (b) $K_p = 0.6 \times 8 = 4.8$; $T_i = 0.25$ s gives $K_i = 19.2$; $T_d = 0.0625$ s gives $K_d = 0.3$. (c) At 0.03 s: about 5% overshoot, settled in 0.18 s, and a smaller dip under load (1.14 rad/s). At 0.15 s: no overshoot, 0.61 s to settle, and a dip of 1.80 rad/s. You trade speed and stiffness for calm and margin.
- **§14.** (a) $\omega_n = 5$ rad/s, $\zeta = 0.6$, about $4/3 = 1.3$ s. (b) $K_pK < (\tau_m + \tau_f)/(\tau_m\tau_f) = 0.24/0.0108 = 22.2$, so $K_p < 10.0$. (c) The numerator $\tau_m + \tau_f$ also grew.
- **§15.** (a) $\omega_c = 5$ rad/s. The delay costs $57.3 \times 5 \times 0.05 = 14.3°$, so the phase margin is $90 - 14.3 = 75.7°$. The phase reaches −180° at $\omega = (\pi/2)/0.05 = 31.4$ rad/s, where the gain is $5/31.4$, so the gain margin is 6.3 (16 dB). (b) $75.7° = 1.32$ rad, and $1.32/5 = 0.26$ s. (c) Yes: about 56°.
- **§16.** (a) $v^2/a = 0.9$ m is more than 0.5 m, so it's a triangle: the peak is $\sqrt{0.5 \times 0.4} = 0.447$ m/s, and it takes 2.24 s. (b) $v^2/a = 1 < 1.571$ rad, so $1.571/2 + 2/4 = 1.29$ s. (c) The worst error grows to 19.3 cm. A position gain of 3 per second needs $0.6/3 = 20$ cm of error to ask for 0.6 m/s, so the prediction is very close.
- **§17.** (a) The angle gain, from −125 to −162, and the angle-rate gain a little too (−27 to −30). (b) $K$ shrinks to about $[-2, -3.3, -36, -7.7]$. The fastest pole slows from −22.8 to about −5: gentler, slower, and less able to catch a big lean. (c) $A = -1/0.18 = -5.56$ and $B = 2.22/0.18 = 12.3$.

### Part 4

- **§18.** (a) $K = 0.5$, estimate 5.3 m, $\sigma = 0.3/\sqrt2 = 0.21$ m. (b) At 0.4: 3.4 cm rms, but only 77% within 2 sigma. At 0.02: 43.6 cm and 3%. The filter is certain and lost. (c) At 10: 3.6 cm and 97%, though the speed estimate gets noisy (0.34 m/s). Too large is the mistake to prefer: a jumpy filter still listens.
- **§19.** (a) $6 \times \sin 2° = 0.21$ m. (b) $3^2 + 1^2 = 10$: accept, just about. (c) About ±0.18 m instead of ±0.06 m, and the heading suffers too. Two tags in nearly the same direction tell you nearly the same thing.
- **§20.** (a) $v_L = 0.32$ and $v_R = 0.68$ m/s, which is 6.4 and 13.6 rad/s, on a circle of radius 0.5 m. (b) $0.36 \times 10/9.8 = 0.367$ m. (c) The right one: it covers more ground per turn and pushes the robot to the left.
- **§21.** (a) $q_1 = 0.284$ rad (16.3°) and $q_2 = 90°$. The hand is exactly 0.5 m away, and 0.3–0.4–0.5 is a right triangle. (b) 0.7 m stretched, 0.1 m folded. (c) Torque is force times horizontal distance: $10 \times 0.45$, whatever the elbow does.
- **§22.** (a) $\ell = 2.55$, so $p = 0.93$. (b) $\ell = 0.15$, so $p = 0.54$: back to "don't know." (c) Nearer 4.4 (it comes out at about 4.35). A vague recognition barely pulls.
- **§23.** (a) Three diagonal moves and two straight: $2 + 3\sqrt2 = 6.24$. (b) It becomes greedy: here it expands 111 cells instead of 1,284 and happens to find a path of the same length, but the guarantee is gone. (c) No: half the doorway is 0.35 m, less than 0.38 m. The largest inflation is 0.35 m, and in practice a bit less because of the grid.
- **§24.** (a) $\kappa = 2 \times 0.1/0.36 = 0.556$ per meter, a radius of 1.8 m, and $\omega = 0.28$ rad/s. (b) $\sqrt{0.25 \times 0.5} = 0.35$ m/s. (c) A longer lookahead and a lower sideways limit, since a tall load tips and sways.

### Part 5

- **§25.** (a) $0.12 + 0.225 = 0.345$ m, plus a margin. (b) The stopping distance (braking takes four times the room) and the path-tracking margin. (c) Open. If a row has no number, you can't test it.
- **§26.** (a) About 0.175 A; `bot.amps` should agree. (b) $v = 0$ and $\omega \approx 3.7$ rad/s, spinning counterclockwise. (c) Open. Common picks: tipping, caster drag, a floor with thresholds, camera delay.
- **§27.** (a) The PI row's overshoot goes from 0 to about 25%. Those 90 ms of lag eat the phase margin. (b) $0.45\omega + 0.26$, for example 5.66 V at 12 rad/s. (c) Otherwise the integral from before the dropout is still stored, and the wheel kicks when commands return.
- **§28.** (a) It drifts and hits something after about 16 s, just as with pure odometry. (b) It arrives, missing by 3.7 cm, with a largest error of 3.5 cm. The early tags taught it the gyro's *bias* and its starting heading, and those stay useful for the whole trip. (c) Wheel-based heading has *systematic* errors (track width, slip), and the filter assumes random ones. Fed both, it would trust a wrong number.
- **§29.** (a) On paper it fits, with only 2 cm to spare on each side. But cell centers are 10 cm apart, so there may be no free cell in the window: here the planner goes around. (b) The extra 14 cm is the budget for tracking and localization errors. Touching nothing *on the map* isn't enough. (c) Add a time-dependent surcharge to those cells, so that the zone is expensive and still possible.
- **§30.** (a) It arrives in 19.7 s with similar errors. The stopping distance is $0.28 + 1.225 = 1.5$ m, though, so it needs to see much farther, and the simulator doesn't model tipping, camera delay or motion blur. (b) 300. (c) It still arrives, but cuts corners more: the closest approach drops to 5.9 cm.
- **§31.** (a) At 0.1 and 0.2 it arrives either way. At 0.3 the version without recovery ends in a protective stop (largest error 0.86 m), and with recovery it arrives. (b) For example: several tag rejections in a row, or motor current well below normal while the wheels report full speed. (c) It works in this one case, and then a single misread tag throws the pose across the room. The gate isn't the problem; the false confidence is.
- **§32.** (a) The loop sees "too slow," adds voltage, the count falls faster, and it adds more. The wheel is at full speed within a fraction of a second. (b) $77 \times 0.8/18 = 3.4$ hours. (c) Every broken wire should open the relay. If one doesn't, redesign that part.

### Part 6

- **§33.** (a) It keeps delivering until the battery's empty, because the job branch never fails while there are totes. (b) As the leftmost child of the root: a sequence of "is a person near?" and a "stop the wheels" action that returns *running*, so nothing to its right gets a turn. (c) A state machine: four states and few interruptions, so it's easier to draw and to check.
- **§34.** (a) Gyro: topic. "Go to packing": action. "Clear the map": service. Battery voltage: topic. (b) Mismatched QoS (a reliable subscriber on a best-effort sensor), then a wrong topic name or namespace, or a different message type. (c) You should see the greeting text about once per second.
- **§35.** (a) Yes, 15° still works (0.30 m of travel). The 45° start doesn't anymore. (b) With 40 ms, 5° and 15° survive with slightly more travel, and 45° falls. With 80 ms even 5° falls. Delay is a budget. (c) Gazebo for the lidar robot with ROS 2; MuJoCo for the gripper, because it's strong on contact.
- **§36.** (a) How many tries, and how many failures? Was it this kitchen or a new one? Was the video sped up or cut? Did anyone help or teleoperate? (b) Far too few tries. The statistics are compatible with a true success rate of around 75%, and even 20 perfect tries would only support "fails less than 15% of the time." (c) Something simpler: a switch, a weight sensor or a light beam.
- **§37.** (a) $1.2 \times 9.8/4 = 2.9$ N. (b) $9.8 \times \tan 20° = 3.6$ m/s². (c) The stool is, as long as its center of mass is above the triangle of its feet. On one foot you're statically stable only in theory; your ankle is running a feedback loop the whole time.
- **§38.** (a) Draw random joint angles, compute the hand with FK, run `ik`, run FK again, and assert that the two points agree to within, say, $10^{-9}$ m. Drawing *angles* guarantees that the points are reachable. (b) Open. "Stop and report" is right surprisingly often. (c) You can't tell. One failure's difference in 50 tries is well within luck.
- **§39.** (a) Estimation or calibration, not control: check wheel radius, counts per turn and gear ratio against a tape measure. (b) Joint loop: a limit cycle or noise from high gain, backlash or stiction. Your hand adds damping. Halve the gain, then look at the D filter. (c) Delay: video is taking the CPU or the network. Log the loop period and the command age before touching a gain.
- **§40.** There's no answer to give here, except this one: start small, and put a number in every row.
