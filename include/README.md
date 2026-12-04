# Maze Solver: ESP32 Micromouse

A robot that explores a 10×10 maze, learns it, and drives the shortest path to the centre.

## How it works

At every cell: **look** at the walls (distance sensors) → **remember** them (map) →
**plan** the shortest way (flood fill) → **move** one cell.

## How to use it

1. Put it in the start corner, outer walls on its left and behind.
2. Press the button. Run 1 explores to the centre and drives back.
3. Run 2 starts by itself, using the learned map. Later runs: press the button.
4. On an error (LED blinking fast): hold the button 2 s. The maze is kept.

## The files

| File | What it does |
|------|--------------|
| `Config.h` | All settings: pins, wheel size, speeds, maze size |
| `main.cpp` | The brain: modes (waiting, running, returning, error), button, LED |
| `MotorController` | Spins the motors |
| `EncoderManager` | Counts wheel turns → distance and speed |
| `HeadingEstimator` | Which way the robot faces, worked out from the wheels (no gyro) |
| `ToFSensors` | Laser distance sensors → wall / no wall |
| `PIDController` | Feedback control (speed, driving straight, turning) |
| `MotionController` | Drives one cell or turns; stops at walls |
| `MazeMap` | Memory of the walls, kept between runs |
| `FloodFill` | Finds the shortest path to the centre |
| `Navigator` | Runs the look → remember → plan → move loop |
| `Calibration` | USB commands for testing and setup |

## Serial commands

Open the serial monitor at 115200 baud. Commands work while the robot is waiting
(LED solid). Typing `x` stops the robot at any time.

| Command | What it does |
|---------|--------------|
| `help` | List all commands |
| `run` | Start a maze run |
| `x` / `estop` / `stop` | Emergency stop (motors off, stays stopped) |
| `resume` | Clear the emergency stop |
| `rehome` | Robot is back at the start: reset its position (keeps the maze) |
| `tof` | Show the 5 distance sensor readings and walls |
| `maze` | Print the learned maze map |
| `encoder` | Show wheel encoder counts and speed |
| `odom` | Show heading, distances and position |
| `forward` | Drive one cell |
| `turnleft` / `turnright` / `turn180` | Turn in place |
| `turntest <90/-90/180> [n]` | Do n turns, to check turn accuracy |
| `motor <l> <r>` | Spin the motors at raw power for 1 s |
| `motor left` / `motor right` | Spin one motor (direction test) |
| `align` | Line up against the walls |
| `odomzero` | Start a hand-measured test (before `wheelcal` / `trackcal`) |
| `wheelcal <mm>` | After pushing the robot `<mm>` straight: suggests the wheel size |
| `trackcal <deg>` | After turning the robot `<deg>` by hand: suggests the track width |

Moving it by hand or with test commands makes its position untrusted: put it back at
the start and type `rehome` before `run`.
