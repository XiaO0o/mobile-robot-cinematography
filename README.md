# Mobile robot cinematography

[![Build and test](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml/badge.svg)](https://github.com/XiaO0o/mobile-robot-cinematography/actions/workflows/build.yml)

A ROS Noetic node that films a person with the arm camera of a mobile robot. The robot keeps a set distance to the person, tests the free space around it on an occupancy grid, picks an orbit or a tracking shot, and moves its Mecanum base and six-axis arm together for 30 s. A kinematic simulator is included, so the node also runs without the robot.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/geometry-dark.svg">
  <img src="docs/geometry-light.svg" width="846" alt="Three drawings: the robot on a circle around a person with its range, bearing and speeds; an occupancy grid with four rays from a robot in a room and four from a robot in a corridor; and the arm in its start and end pose.">
</picture>

**Figure 1. Notation.** (a) During an orbit, the base slides sideways at $v_s$ while it regulates the range $\rho$ to the radius $r$ and turns towards the person, who appears at the bearing $\theta$. (b) Four rays on the occupancy grid measure the free distances $d_1$ to $d_4$. At A the smallest is 3.35 m, which leaves room for an orbit. At B it is 0.85 m, so the robot films a tracking shot. The map is an example. (c) The arm moves the joints $q_2$ to $q_4$ from the start pose (grey) to the end pose (black) and raises the camera pitch $\alpha$ from 4° to 27°. Drawn to scale.

## Method

**Following.** A body tracker gives the position of the person in the camera frame, $p_x$ ahead and $p_y$ to the left. With the errors $e_d = p_x - d^*$ and $e_\theta = p_y / p_x$, a PD controller sets the speeds of the base at 20 Hz:

```math
v_x = \mathrm{sat}_{0.7}\left(k_p\, e_d + k_d\, \Delta e_d\right), \qquad \omega = \mathrm{sat}_{1.5}\left(k_p'\, e_\theta + k_d'\, \Delta e_\theta\right) \qquad\quad (1)
```

Here $\Delta$ is the change since the last step. Errors below 0.08 m and 0.02 count as zero, so that the base can stand still.

**Shot selection.** When the person crosses their arms, the node casts four rays of up to 10 m from the robot's position on the map. If the smallest free distance is above 2 m, it films an orbit. Otherwise it films a tracking shot: the base keeps following with Eq. (1) while the arm moves.

**Orbit.** The base slides sideways at a constant speed, holds the radius and turns towards the person:

```math
v_x = \mathrm{sat}_{0.5}\left(k_\rho\,(\rho - r)\right), \qquad v_y = v_s, \qquad \omega = \mathrm{sat}_{1.5}\left(k_\theta\,\theta\right) \qquad\quad (2)
```

with $k_\rho = 1\ \mathrm{s^{-1}}$ and $k_\theta = 2.5\ \mathrm{s^{-1}}$. The sideways motion leaves small steady errors. For a small bearing they are

```math
\theta_\infty \approx -\frac{v_s}{k_\theta\, r}, \qquad \rho_\infty - r \approx \frac{v_s^2}{k_\rho\, k_\theta\, r} \qquad\quad (3)
```

In the same way, a person who walks away at the speed $v_p$ stays ahead of the set distance by

```math
e_d = \frac{v_p}{k_p} \qquad\quad (4)
```

**Arm.** Shoulder and elbow move from the start pose to the end pose in 10 s along $3u^2 - 2u^3$, which starts and stops at zero speed. The wrist follows with $q_4 = 0.2 - q_2 - q_3$ rad.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/system-dark.svg">
  <img src="docs/system-light.svg" width="846" alt="Block diagram. A 2D lidar feeds AMCL, an RGB-D camera feeds a gesture node and a body tracker. Their topics go into the shot selection and the base controller of this repository, which command the six-axis arm at 30 Hz and the Mecanum base at 20 Hz. A recorder saves the pictures of the arm camera.">
</picture>

**Figure 2. System.** Boxes outside the grey area are ROS packages, vendor packages and hardware. The control functions are in [`shot_math.h`](include/bodyreader/shot_math.h) and do not depend on ROS.

## Results

All results are simulated. The base moves exactly as commanded.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/shot-dark.svg">
  <img src="docs/shot-light.svg" width="846" alt="Left: the path of the base, half a circle of 2 m around the person, with its heading every 3 s. Right: range, bearing, sideways speed and camera pitch over the 30 s of the shot.">
</picture>

**Figure 3. An orbit in the ROS simulator.** The complete node runs against a simulated room, body tracker and base ($r$ = 2 m, $v_s$ = 0.2 m/s). Dashed vertical lines mark the start and the end of the base motion.

**Table 1.** The orbit of Figure 3 against the prediction: Eq. (3) for the errors, $v_s T / \rho_\infty$ for the arc. The simulated errors are means from 5 s to 30 s.

| | Predicted | Simulated |
|---|---:|---:|
| Arc in 30 s | 171.2° | 171.0° |
| Range error $\rho - r$ | 8.0 mm | 8.0 mm |
| Bearing $\theta$ | −2.28° | −2.28° |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/accuracy-dark.svg">
  <img src="docs/accuracy-light.svg" width="846" alt="Three plots: the range error decays to almost zero within 5 s after starts from 1.4 m to 2.6 m; the steady range error grows with the square of the arc speed; the lag grows in proportion to the walking speed.">
</picture>

**Figure 4. Accuracy of the controllers.** The control functions of the node in closed loop with a kinematic base at 20 Hz. (a) Range error after starts at 1.4 m to 2.6 m, $v_s$ = 0.2 m/s. (b) Range error at the end of a 30 s orbit against the arc speed. (c) Lag behind a person who walks straight away. Within the dead band the base does not react.

The range converges with a time constant of 1 s. The steady error grows with the square of the arc speed, from 8 mm at the default 0.2 m/s to 49 mm at 0.5 m/s. With Gaussian noise of 3 cm on the tracked position, the RMS range error of a shot is 8.9 ± 1.1 mm (200 shots). While following, the lag is larger: 0.38 m behind a person who walks at 0.3 m/s.

## Usage

In a catkin workspace on ROS Noetic:

```bash
git clone https://github.com/XiaO0o/mobile-robot-cinematography.git src/bodyreader
rosdep install --from-paths src --ignore-src -y
catkin_make
source devel/setup.bash
```

If `rosdep` finds no rules for Noetic, run `rosdep update --include-eol-distros` once, because this ROS version has reached its end of life. The package has the same name as the vendor's package for body tracking, `bodyreader`, because both sides use its message.

**Simulator.** Start it, then film a shot from a second terminal:

```bash
roslaunch bodyreader simulation.launch
```

```bash
rostopic pub -1 /mode std_msgs/Int8 3
```

**Robot.** The node is written for a Wheeltec Mecanum base with a 2D lidar, a six-axis arm with a USB camera, an Orbbec Astra Pro and a Jetson Orin Nano. It needs a map of the room and the vendor's packages `turn_on_wheeltec_robot`, `wheeltec_arm_pick` and `mini_mec_six_arm`, which are not included.

```bash
roslaunch bodyreader advanced_cinematography.launch map_file:=/path/to/map.yaml
```

Stand in front of the robot with your hands on your hips until it locks on to you. Cross your arms to start a shot, and cross them again to end it early. After a shot that ran its full 30 s, cross them twice, because the vendor's gesture node keeps its own count. `rosrun bodyreader arm_camera_recorder` saves the pictures of each shot to `~/videos`. Clear the area first, and keep the emergency stop within reach.

**Table 2.** Parameters, set in [`cinematography.yaml`](config/cinematography.yaml).

| Parameter | Symbol | Default |
|---|:-:|---:|
| `target_distance` | $d^*$ | 2.0 m |
| `kp_linear`, `kd_linear` | $k_p, k_d$ | 0.8 s⁻¹, 0.5 s⁻¹ |
| `kp_angular`, `kd_angular` | $k_p', k_d'$ | 2.5 s⁻¹, 1.0 s⁻¹ |
| `circle_radius` | $r$ | 2.0 m |
| `arc_speed` | $v_s$ | 0.2 m/s |
| `motion_duration` | | 30 s |

**Tests and figures.** `catkin_make run_tests` runs 12 tests of the control functions and 6 tests with simulated shots; GitHub runs them on every push. [`experiments.cpp`](docs/experiments.cpp) produces the data of Figure 4, and [`figures.py`](docs/figures.py) draws all figures.

## Limitations

- The errors above have not been measured on the robot, where slip, delays and tracker noise add to them.
- The robot tests the free space before a shot and only in four directions. It can miss an obstacle close to the arc, and it does not react to one that appears during the shot.
- It needs a map of the room that was made beforehand.
- The camera is 0.34 m to 0.40 m above the floor, so every shot looks up at the person.
