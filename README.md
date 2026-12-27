# Mobile robot cinematography

[![Build and test](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml/badge.svg)](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml)

A mobile robot that films you. It follows a person, looks at the free space in the room, picks a shot that fits, and drives it while its arm tilts the camera. Written in C++ for ROS Noetic.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/steps-dark.svg">
  <img src="docs/steps-light.svg" width="846" alt="The four steps of a shot: a depth camera finds the person, four rays on the map measure the free space, the robot picks an orbit or a tracking shot, and the base and the arm move together.">
</picture>

The node is made for a Mecanum robot with a six-axis arm. A small simulator is included, so it also runs without one.

## Shots

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/orbit-dark.svg">
  <img src="docs/orbit-light.svg" width="846" alt="A simulated orbit. The robot drives half a circle around the person in 30 seconds, stays 2.0 metres away, slides sideways at 0.2 metres per second, and tilts the camera from 4 to 27 degrees in the first 10 seconds.">
</picture>

- **Orbit.** The robot slides sideways around the person and keeps facing them. With a radius of 2 m and a speed of 0.2 m/s, a 30-second shot covers 172°, about half a circle. It needs more than 2 m of free space in front, behind, left and right.
- **Tracking shot.** With less space, the robot follows the person at 2 m while the arm moves the camera in the same way.

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/system-dark.svg">
  <img src="docs/system-light.svg" width="846" alt="The parts and their ROS topics. Map, position, person and gestures go into the cinematography node. It sends speeds to the base at 20 Hz and joint angles to the arm at 30 Hz. A second node records the arm camera.">
</picture>

- **Following.** A PD controller holds the distance and keeps the robot facing the person.
- **Free space.** From its position on the map, the robot casts four rays of up to 10 m.
- **Orbit.** The base slides sideways at a steady speed. One correction holds the radius, another turns the robot towards the person.
- **Arm.** Shoulder, elbow and wrist follow a curve with a smooth start and a smooth stop.

The formulas are in [`shot_math.h`](include/bodyreader/shot_math.h). There is no ROS in that file, so they can be tested on any computer.

## Installation

In a catkin workspace on ROS Noetic:

```bash
git clone https://github.com/XiaO0o/mobile-robot-cinematography.git src/bodyreader
rosdep install --from-paths src --ignore-src -y
catkin_make
source devel/setup.bash
```

If `rosdep` finds no rules for Noetic, run `rosdep update --include-eol-distros` once. This ROS version has reached its end of life.

The package is called `bodyreader`, like the robot vendor's package for body tracking, because both sides have to use the same message. The definition in `msg/` comes from there.

## Usage

### In the simulator

The simulator stands in for the robot, the room and the person:

```bash
roslaunch bodyreader simulation.launch
```

Start a shot from a second terminal:

```bash
rostopic pub -1 /mode std_msgs/Int8 3
```

### On the robot

| Part | Model |
|---|---|
| Base | Wheeltec Mecanum base with a 2D laser scanner |
| Arm | Six axes, with a USB camera at the end |
| Body tracking | Orbbec Astra Pro depth camera |
| Computer | NVIDIA Jetson Orin Nano |

The launch file also needs the vendor's packages (`turn_on_wheeltec_robot`, `wheeltec_arm_pick`, `mini_mec_six_arm` and the nodes for body tracking and gestures) and a map of the room. They are not in this repository.

```bash
roslaunch bodyreader advanced_cinematography.launch map_file:=/path/to/map.yaml
```

Stand in front of the robot with your hands on your hips until it locks on to you. Cross your arms to start a shot, and cross them again to end it early. After a shot that ran its full 30 seconds, cross them twice to start the next one, because the vendor's gesture node keeps its own count.

To save the arm camera's pictures of each shot to `~/videos`, also run `rosrun bodyreader arm_camera_recorder`.

The automated tests only cover the simulator. Clear the area before a shot, and keep the emergency stop within reach.

## Settings

| Setting | Default | Meaning |
|---|---:|---|
| `target_distance` | 2.0 m | Distance to the person while following |
| `circle_radius` | 2.0 m | Radius of an orbit |
| `arc_speed` | 0.2 m/s | Sideways speed of an orbit |
| `motion_duration` | 30 s | Length of a shot |

These and the gains of the controller are in [`cinematography.yaml`](config/cinematography.yaml).

## Tests

`catkin_make run_tests` runs 12 tests of the formulas and 6 tests that film shots in a wide and in a narrow room. GitHub runs all of them on every push.

## Project structure

| Path | Contents |
|---|---|
| [`src/advanced_cinematography.cpp`](src/advanced_cinematography.cpp) | The node that follows the person and films the shots |
| [`src/arm_camera_recorder.cpp`](src/arm_camera_recorder.cpp) | Saves the arm camera's pictures of each shot |
| [`include/bodyreader/shot_math.h`](include/bodyreader/shot_math.h) | The formulas, without ROS |
| [`scripts/simulated_room.py`](scripts/simulated_room.py) | The simulator |
| [`scripts/manual_control.py`](scripts/manual_control.py) | Moves the base and the arm from the keyboard |
| [`docs/`](docs) | The figures on this page and the script that draws them |

## Limitations

- The robot checks the free space before a shot and not during it, and only in four directions. It can miss something close to the arc.
- It needs a map of the room that was made beforehand.
- The camera sits about 0.4 m above the floor, so it looks up at people.
