# How it works

These are the formulas behind the [README](../README.md#how-it-works). All of them are in
[shot_math.h](../include/bodyreader/shot_math.h), which has no ROS in it.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="geometry-dark.svg">
    <img src="geometry-light.svg" width="846" alt="Three drawings: the robot on a circle around a person with its range, bearing and speeds; an occupancy grid with four rays from a robot in a room and four from a robot in a corridor; and the arm in its start and end pose.">
  </picture>
</p>

## Following

The body tracker gives the position of the person in the camera frame, $p_x$ ahead and $p_y$ to the left. With the
errors $e_d = p_x - d^*$ and $e_\theta = p_y / p_x$, a PD controller sets the speeds of the base at 20 Hz:

```math
v_x = \mathrm{sat}_{0.7}\left(k_p\, e_d + k_d\, \Delta e_d\right), \qquad \omega = \mathrm{sat}_{1.5}\left(k_p'\, e_\theta + k_d'\, \Delta e_\theta\right)
```

$d^*$ is the set distance, $\Delta$ the change since the last step and $\mathrm{sat}$ a limit in m/s or rad/s. Errors
below 0.08 m and 0.02 count as zero, so that the base can stand still.

A person who walks away at the speed $v_p$ stays ahead of the set distance by

```math
e_d = \frac{v_p}{k_p}
```

## Choosing the shot

Four rays of up to 10 m start at the robot's position on the map: ahead, to the left, behind and to the right. They
measure the free distances $d_1$ to $d_4$ and stop at walls and unknown cells. If the smallest is above 2 m, the robot
films an orbit. In the figure it is 3.35 m at A and 0.85 m at B. The map is an example.

## Orbit

The base slides sideways at the constant speed $v_s$. It regulates the distance $\rho$ to the radius $r$ and turns
towards the person, who appears at the bearing $\theta$:

```math
v_x = \mathrm{sat}_{0.5}\left(k_\rho\,(\rho - r)\right), \qquad v_y = v_s, \qquad \omega = \mathrm{sat}_{1.5}\left(k_\theta\,\theta\right)
```

with $k_\rho = 1\ \mathrm{s^{-1}}$ and $k_\theta = 2.5\ \mathrm{s^{-1}}$. The distance converges with a time constant of
1 s. The sideways motion leaves small steady errors. For a small bearing they are

```math
\theta_\infty \approx -\frac{v_s}{k_\theta\, r}, \qquad \rho_\infty - r \approx \frac{v_s^2}{k_\rho\, k_\theta\, r}
```

The distance error grows with the square of the speed, from 8 mm at the default 0.2 m/s to 49 mm at 0.5 m/s.

## Arm

The shoulder $q_2$ and the elbow $q_3$ move from the start pose to the end pose in 10 s along $3u^2 - 2u^3$, which
starts and stops at zero speed. The wrist follows with $q_4 = 0.2 - q_2 - q_3$ rad. This raises the camera from 0.34 m
to 0.40 m and its pitch $\alpha$ from 4° to 27°.

## Where the numbers come from

[experiments.cpp](experiments.cpp) runs the control functions with a simulated base and writes the data of the accuracy
figure. `orbit.csv` was recorded from the complete node in the ROS simulator. [figures.py](figures.py) draws all
figures from the files in [data](data).
