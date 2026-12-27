# Mobile robot cinematography

A ROS Noetic node that lets a mobile robot film a person. The robot follows the person at 2 m. When they cross their arms, it checks the free space around it on the map, picks an orbit or a tracking shot, and drives it for 30 seconds while the arm moves the camera. Then it goes back to following.

| File | What it does |
|---|---|
| `src/advanced_cinematography.cpp` | Following, free-space check, shot choice, base and arm motion |
| `src/arm_camera_recorder.cpp` | Records the arm camera while a shot runs |
| `launch/advanced_cinematography.launch` | Starts everything on the robot |

Not included: the Orbbec body-tracking SDK, the robot vendor's own nodes and drivers, and a map of the room. The launch file needs them.
