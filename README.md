# Mobile robot cinematography

[![Build and test](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml/badge.svg)](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml)
[![ROS Noetic](https://img.shields.io/badge/ROS-Noetic-4a6785)](https://wiki.ros.org/noetic)

A ROS package that lets a mobile robot film a person by itself.

The robot follows a person and films them for 30 s when they cross their arms. It checks how much room there is, picks
an orbit or a tracking shot, and moves its Mecanum base and six-axis arm together. A small simulator is included, so
you can try it without the robot.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/shot-dark.svg">
    <img src="docs/shot-light.svg" width="846" alt="Animation of an orbit. Left: seen from above, the robot drives half a circle of 2 m around the person and faces them all the time. Right: distance, bearing, sideways speed and camera tilt over the 30 s of the shot.">
  </picture>
  <br>
  <em>An orbit in the simulator, four times as fast. The robot keeps facing the person while the camera tilts up.</em>
</p>

[Installation](#installation) | [Quick start](#quick-start) | [Running on the robot](#running-on-the-robot) |
[How it works](#how-it-works) | [Topics](#topics) | [Parameters](#parameters) | [Accuracy](#accuracy)

## Features

- Follows a person at a set distance and keeps them in the middle of the picture.
- Picks the shot by itself: an orbit if there is more than 2 m of free space on every side, otherwise a tracking shot.
- Moves the base and the arm together, so the camera rises and tilts up while the robot drives.
- Is controlled with gestures and records every shot to a video file.
- Runs without the robot in a simulated room.
- Keeps the control code free of ROS, in [one header](include/bodyreader/shot_math.h) with its own tests.

## Installation

You need Ubuntu 20.04 with [ROS Noetic](https://wiki.ros.org/noetic/Installation/Ubuntu). In a catkin workspace:

```bash
git clone https://github.com/XiaO0o/mobile-robot-cinematography.git src/bodyreader
rosdep install --from-paths src --ignore-src -y
catkin_make
source devel/setup.bash
```

If `rosdep` finds no rules for Noetic, run `rosdep update --include-eol-distros` once.

## Quick start

Start the simulator. The robot drives up to the person and stops about 2 m away:

```bash
roslaunch bodyreader simulation.launch
```

Film a shot from a second terminal:

```bash
rostopic pub -1 /mode std_msgs/Int8 3
```

The first terminal shows what the robot decided:

```text
Mode 2 -> 3
Free space: 6.6 m in front, 4.5 m left, 2.4 m behind, 4.5 m right. Filming an orbit.
The shot is over.
```

In a narrow room it films a tracking shot instead:

```bash
roslaunch bodyreader simulation.launch room:="[9.0, 3.0]"
```

## Running on the robot

The package is written for a Wheeltec robot with a Mecanum base, a 2D lidar, a six-axis arm with a USB camera, an
Orbbec Astra Pro and a Jetson Orin Nano. It needs a map of the room and the vendor's packages
`turn_on_wheeltec_robot`, `wheeltec_arm_pick` and `mini_mec_six_arm`, which are not included. The vendor's package for
body tracking is also called `bodyreader`, because both sides use its message.

> [!WARNING]
> Clear the area first and keep the emergency stop within reach. The robot checks the free space before a shot, but
> not while it drives.

```bash
roslaunch bodyreader advanced_cinematography.launch map_file:=/path/to/map.yaml
```

1. Stand in front of the robot with your hands on your hips until it locks on to you. It starts to follow you.
2. Cross your arms to start a shot. Cross them again to end it early.
3. After a shot that ran its full 30 s, cross them twice to start the next one, because the vendor's gesture node keeps
   its own count.

To record the shots as `.avi` files in `~/videos`, also run:

```bash
rosrun bodyreader arm_camera_recorder
```

## How it works

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/system-dark.svg">
    <img src="docs/system-light.svg" width="846" alt="Block diagram. A 2D lidar feeds AMCL, an RGB-D camera feeds a gesture node and a body tracker. Their topics go into the shot selection and the base controller of this repository, which command the six-axis arm at 30 Hz and the Mecanum base at 20 Hz. A recorder saves the pictures of the arm camera.">
  </picture>
</p>

- **Following.** A PD controller keeps the person at the set distance and in the middle of the picture. It ignores
  errors below 8 cm, so the robot can stand still.
- **Choosing the shot.** The robot measures the free distance in front, to the left, behind and to the right on the
  map. If the smallest is above 2 m, it films an orbit, otherwise a tracking shot.
- **Orbit.** The base slides sideways at a constant speed, holds the radius and keeps turning towards the person.
- **Tracking shot.** The base keeps following the person while the arm moves the camera.
- **Arm.** The shoulder and the elbow move for 10 s with a smooth start and stop. The camera rises by 6 cm and tilts up
  from 4° to 27°.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/geometry-dark.svg">
    <img src="docs/geometry-light.svg" width="846" alt="Three drawings: the robot on a circle around a person with its range, bearing and speeds; an occupancy grid with four rays from a robot in a room and four from a robot in a corridor; and the arm in its start and end pose.">
  </picture>
  <br>
  <em>The orbit, the free-space test on an example map, and the arm. At A there is room for an orbit, at B there is not.</em>
</p>

The formulas are in [docs/how-it-works.md](docs/how-it-works.md).

## Topics

| Subscribed | Type | Description |
|---|---|---|
| `/mode` | `std_msgs/Int8` | 2 follows the person, 3 films a shot, any other number stops the robot |
| `/body_posture` | `bodyreader/bodyposture` | Position of the person from the body tracker |
| `/map` | `nav_msgs/OccupancyGrid` | Map of the room |

| Published | Type | Description |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Speed of the base, 20 Hz |
| `/arm_teleop` | `sensor_msgs/JointState` | Joints of the arm, 30 Hz during a shot |
| `/mode` | `std_msgs/Int8` | 2 after a finished shot |

The node also needs the transforms from `map` to `base_footprint` and from there to `camera_link`.

## Parameters

They are set in [config/cinematography.yaml](config/cinematography.yaml).

| Parameter | Default | Description |
|---|---:|---|
| `target_distance` | 2.0 m | Distance to the person while following |
| `kp_linear`, `kd_linear` | 0.8, 0.5 | Gains for the distance |
| `kp_angular`, `kd_angular` | 2.5, 1.0 | Gains for the turn |
| `circle_radius` | 2.0 m | Radius of the orbit |
| `arc_speed` | 0.2 m/s | Sideways speed on the orbit |
| `motion_duration` | 30 s | Length of a shot |
| `joint4_ground_angle` | 0.2 rad | Offset of the wrist |

## Accuracy

All numbers here come from simulation, where the base moves exactly as commanded. They have not been measured on the
robot.

| One orbit in the ROS simulator | Predicted | Simulated |
|---|---:|---:|
| Angle driven in 30 s | 171.2° | 171.0° |
| Distance error | 8.0 mm | 8.0 mm |
| Bearing of the person | −2.28° | −2.28° |

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/accuracy-dark.svg">
    <img src="docs/accuracy-light.svg" width="846" alt="Three plots: the distance error decays to almost zero within 5 s after starts from 1.4 m to 2.6 m; the steady distance error grows with the square of the speed of the orbit; the lag grows in proportion to the walking speed.">
  </picture>
  <br>
  <em>The controllers with a simulated base: after a wrong start, on the orbit, and behind a person who walks away.</em>
</p>

- With 3 cm of noise on the tracked position, the distance error of a shot is 8.9 ± 1.1 mm (RMS, 200 shots).
- When the robot follows a person who walks at 0.3 m/s, the distance grows by 0.38 m.

## Tests

```bash
catkin_make run_tests
```

This runs 12 tests of the control functions and 6 tests with simulated shots. GitHub runs them on every push.

## Project structure

```
include/bodyreader/shot_math.h    controllers, free-space test and arm poses, without ROS
src/advanced_cinematography.cpp   the main node
src/arm_camera_recorder.cpp       records the arm camera during a shot
scripts/simulated_room.py         stands in for the robot, the room and the person
scripts/manual_control.py         moves the base and the arm from the keyboard
config/, launch/, test/           parameters, launch files and tests
docs/                             formulas, figures and their data
```

## Limitations

- The robot looks for free space in four directions only. It can miss an obstacle close to the arc, and it does not
  react to one that appears during the shot.
- It needs a map of the room that was made beforehand.
- The camera is 0.34 m to 0.40 m above the floor, so every shot looks up at the person.
- On the real robot, slip, delays and tracker noise add to the errors above.
