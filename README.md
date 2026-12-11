# Maze Solver: an autonomous micromouse robot (ESP32)

**Sole programmer in a team of two. 3rd of 60+ teams, IEEE HTU RAS National Competition (Oct 2026).**

<p align="center"><img src="assets/robot.jpg" width="360" alt="The micromouse robot seen from the front, with its purple distance-sensor boards facing forward."></p>

A small autonomous robot that is put down in a maze it has never seen, finds its own way to the centre, remembers the walls it saw along the way, and then uses that memory to drive the shortest route on its next run. It works with no remote control and no human help.

The firmware is written from scratch in C++ on an ESP32 and covers everything from reading the motor encoders to planning the path.

---

## In plain English

Picture someone dropped into a dark hedge maze with a torch, told to reach the middle.

1. **Look:** at every square the robot checks for walls in front, left and right with three small laser distance sensors.
2. **Remember:** it marks those walls on a map in its memory.
3. **Plan:** it works out the shortest way to the centre using everything it knows so far. Any part of the maze it hasn't seen yet is treated as open.
4. **Move:** it drives exactly one square (18 cm) in that direction and repeats.

When it reaches the centre it drives back to the start, still learning walls on the way. Its second run uses the map from the first, so it goes straight down the shortest path without exploring.

The hard part is less the route-finding than making a small robot **drive precisely**: exactly 18 cm, perfectly straight, exact 90° turns, over and over, at speed. A few millimetres or a degree of error at each square adds up, and after 30 squares the robot is driving into walls. Most of this project is the control and correction work that keeps those errors from building up.

---

## Highlights for engineers

| Area | What's implemented |
|---|---|
| **Platform** | ESP32 (Arduino framework, PlatformIO), single cooperative main loop with no extra RTOS tasks |
| **Control** | Layered PID control at 200 Hz: trapezoidal speed profile → heading PID → per-wheel speed PIDs → PWM |
| **Odometry** | Interrupt-driven 4× quadrature decoding (840 counts per wheel turn). Heading is computed from the difference between the two wheels; there is **no IMU/gyro** |
| **Sensing** | VL53L0X time-of-flight sensors (front, left and right in use) on one I²C bus with re-assigned addresses, a median filter, and hysteresis plus multi-sample confirmation for wall detection |
| **Drift correction** | Side-wall distances fix heading and position inside each square; a live front-wall reading stops the robot precisely in front of a wall |
| **Path planning** | Flood fill (BFS) from the four centre squares, recomputed every square, with unknown walls treated as open |
| **Safety** | Stall and runaway detection, sensor watchdog, latched emergency stop, start-square check before every run, error state that keeps the learned map |
| **Tooling** | Serial command console for driving, testing and calibrating without reflashing |
| **Testing** | The maze solving was tested in simulation before it ran on the robot: first in the [mms](https://github.com/mackorone/mms) micromouse simulator, then on a PC, where the map, flood fill and navigator were run through randomly generated mazes with the hardware stubbed out. Those tests are not in this repository. Driving and sensing were tuned on the real robot |

---

## Hardware

| Part | Detail |
|---|---|
| Microcontroller | ESP32 (ESP32-WROOM-32 dev board) |
| Motor driver | DRV8833 dual H-bridge, 1 kHz LEDC PWM with 10-bit resolution |
| Motors | 2× DC gear motors, 30:1 gearbox, magnetic quadrature encoders (7 pulses per motor turn) |
| Wheels | ~32 mm diameter (calibrated), ~72 mm track width |
| Distance sensors | 5× VL53L0X laser time-of-flight fitted. Front, left and right map the walls. The two diagonals are only for squaring up to a front wall, which is switched off in this version (`NAV_SQUARE_TO_FRONT_WALL_ENABLED = false`), so they stay powered down |
| User interface | Start button, status LED, USB serial console |
| Maze | 10 × 10 squares, 180 mm each, goal = the 2 × 2 centre |

The full pin map lives in [`include/Config.h`](include/Config.h).

---

## How the software is organised

Each part of the robot is its own module with one job. The modules are stacked so the higher-level logic never talks to hardware directly.

```mermaid
flowchart TD
    Main["main.cpp<br/>state machine: wait → run → return → error"]
    Nav["Navigator<br/>look → remember → plan → move"]
    Map["MazeMap<br/>wall memory"]
    Flood["FloodFill<br/>shortest path"]
    Motion["MotionController<br/>drive one square / turn"]
    PID["PIDController"]
    ToF["ToFSensors<br/>5× VL53L0X"]
    Enc["EncoderManager<br/>quadrature counts"]
    Head["HeadingEstimator<br/>heading from encoders"]
    Mot["MotorController<br/>DRV8833 PWM"]
    Cal["Calibration<br/>serial console"]

    Main --> Nav
    Main --> Cal
    Nav --> Map
    Nav --> Flood
    Nav --> Motion
    Nav --> ToF
    Flood --> Map
    Motion --> PID
    Motion --> Enc
    Motion --> Head
    Motion --> Mot
    Motion --> ToF
    Head --> Enc
```

| File | Responsibility |
|---|---|
| [`Config.h`](include/Config.h) | Every tunable value in one place: pins, geometry, speeds, PID gains, thresholds. Compile-time `static_assert`s reject invalid combinations |
| [`main.cpp`](src/main.cpp) | Top-level state machine (startup, waiting, start delay, to goal, to start, error), button handling, status LED |
| [`MotorController`](src/MotorController.cpp) | DRV8833 control through ESP32 LEDC PWM channels: drive, coast, brake |
| [`EncoderManager`](src/EncoderManager.cpp) | Interrupt-driven quadrature decoding, distance and speed for each wheel |
| [`HeadingEstimator`](src/HeadingEstimator.cpp) | Heading from the wheels: `(left − right) / track width` |
| [`ToFSensors`](src/ToFSensors.cpp) | Sensor start-up and addressing, filtering, wall/no-wall decisions |
| [`PIDController`](include/PIDController.h) | PID with integral clamping and a low-pass-filtered derivative |
| [`MotionController`](src/MotionController.cpp) | One-square moves and in-place turns, front-wall stop, fault detection |
| [`MazeMap`](src/MazeMap.cpp) | Wall memory (unknown / open / closed) with shared walls kept consistent between neighbouring squares |
| [`FloodFill`](src/FloodFill.cpp) | BFS distance map to the target squares |
| [`Navigator`](src/Navigator.cpp) | Per-square loop: sense, apply wall corrections, re-plan, choose a direction, move |
| [`Calibration`](src/Calibration.cpp) | USB serial console for testing and calibration |

---

## How it works, in more depth

### 1. Driving one square: layered control

Each straight move is a 200 Hz loop with three layers of control:

1. **Speed profile:** a trapezoidal profile accelerates at up to 1300 mm/s², cruises at up to 480 mm/s, and brakes along `v = √(2·a·d)` so it arrives at the target distance at zero speed.
2. **Heading PID:** compares the current heading with the target heading and splits the correction between the wheels (one wheel speeds up, the other slows down) so the robot drives straight.
3. **Wheel speed PIDs:** one per wheel, turning the target speed of each wheel into a PWM duty cycle, measured against encoder speed.

A minimum PWM floor overcomes motor stiction at low speed and is released just before the target, so the robot can settle accurately.

Turns use a separate PID on heading that drives the wheels in opposite directions until the robot holds within 1.5° of the target.

### 2. Knowing where it is without a gyro

There is no IMU on the robot. Heading comes from the difference in distance travelled by the two wheels, divided by the distance between them. That only works if the wheel size and track width are known very precisely, so the robot has calibration commands (`wheelcal`, `trackcal`, see below) that compare encoder readings against hand-measured moves and turns. The final values were then tuned on the competition maze to account for wheel slip at speed.

### 3. Correcting drift with the walls

Encoder odometry slowly drifts, so the walls are used as a reference:

- **Heading correction:** comparing the distance to a side wall at the start and end of a one-square move shows how far the robot is angled. Both sides must agree, and each correction is limited in size.
- **Centring:** side-wall distances show how far off-centre the robot is in the square, and that offset is folded into the next move as a small steering and distance adjustment. Each side sensor has its own calibrated "centred" reading, because the sensors don't read exactly alike.
- **Front-wall stop:** when a square ends at a wall, the front sensor is polled *while driving*. Once two consecutive readings agree, the stop point is moved so the robot ends exactly the right distance from the wall. In the last 30 mm the stop point is locked, so sensor noise can't cause sudden hard braking and wheel skid.

Corrections are only applied from walls already confirmed in the map, and readings that are implausible are rejected rather than trusted.

### 4. Seeing walls reliably

The VL53L0X sensors share one I²C bus. At start-up each sensor in use is brought up one at a time using its XSHUT pin and given its own address; the two diagonals stay in reset while front-wall squaring is off. Raw readings go through a 5-sample median filter. A wall is "present" under 120 mm and "absent" over 150 mm; readings in between keep the previous decision (hysteresis), and a change needs 3 agreeing readings. This keeps one noisy reading from adding a wall that isn't there.

### 5. Finding the path: flood fill

The map stores every wall as unknown, open or closed. After each square the robot recomputes a **flood fill**: a breadth-first search outward from the four centre squares that gives every square its distance to the goal. Unknown walls are treated as open, so the plan is optimistic and the robot explores the most promising unexplored route. It then simply moves to the neighbouring square with the lowest number, preferring straight ahead to avoid turns that cost time.

As walls are discovered, the numbers change and the route updates on its own. The same algorithm, aimed at the start square, brings the robot home.

### 6. Runs and safety

- **Run 1** explores to the centre and back. If the robot recognises the start square when it returns, **run 2 starts on its own** using the learned map. Later runs start with the button.
- Before a run, the robot checks that the walls around it match the start square in its map, so it can't start from the wrong place.
- **Stall detection:** a driven wheel that stops moving stops the run. **Runaway detection:** the motor at full power while the wheel spins the wrong way (a wiring or sign error) does the same.
- Every move is double-checked against the live sensors before the robot commits to it.
- On an error the motors stop and the LED blinks fast. Holding the button for 2 s recovers **without losing the map**.
- Typing `x` on the serial console is a latched emergency stop at any time.

---

## Building and flashing

The project uses [PlatformIO](https://platformio.org/).

```bash
# build
pio run

# build and flash over USB
pio run -t upload

# serial console (115200 baud)
pio device monitor
```

PlatformIO installs its only external library, [pololu/VL53L0X](https://github.com/pololu/vl53l0x-arduino), automatically.

## Using it

1. Put the robot in the start corner, with the outer walls on its left and behind it.
2. Press the start button. After a short delay (time to take your hand away) it explores to the centre and returns.
3. Run 2 starts by itself using the learned map. For later runs, press the button again.
4. **LED:** solid = ready, off = running, fast blink = error (hold the button 2 s to recover).

### Serial console

Open the serial monitor at 115200 baud. Commands work while the robot is waiting.

| Command | What it does |
|---|---|
| `help` | List all commands |
| `run` | Start a maze run |
| `x` / `estop` / `stop` | Emergency stop (stays stopped until `resume`) |
| `rehome` | Robot is back at the start: reset its position, keep the maze |
| `tof` | Show the five sensor readings and wall decisions |
| `maze` | Print the learned maze map |
| `encoder` / `odom` | Encoder counts and speed / heading and position |
| `forward`, `turnleft`, `turnright`, `turn180` | Single moves for testing |
| `turntest <90/-90/180> [n]` | Repeat a turn n times to measure turn accuracy |
| `motor <l> <r>` | Raw motor power for 1 s (wiring and direction checks) |
| `odomzero`, `wheelcal <mm>`, `trackcal <deg>` | Calibrate wheel size and track width against hand-measured moves |

---

## Tuning notes

Every value in [`Config.h`](include/Config.h) was found by testing on the real robot. A few of the lessons learned:

- **PWM frequency:** 1 kHz instead of 20 kHz, because at 20 kHz these motors had too narrow a range of usable duty cycles.
- **Speed vs. accuracy:** cruise speed was raised step by step (300 → 390 → 480 mm/s) along with acceleration (800 → 1300 mm/s²). Higher cruise speeds gain nothing, because a single 180 mm square is too short to reach them.
- **Heading gains:** the heading PID that was stable at lower speed weaved left and right at 480 mm/s and had to be retuned (more damping, less proportional gain).
- **Effective wheel size:** the hand-measured wheel diameter overshot under power because of wheel slip. It was corrected in small steps on full maze runs.
- **Sensor timing:** the VL53L0X measurement budget was reduced to its 20 ms minimum for faster reactions, accepting slightly noisier readings that the filtering absorbs.
