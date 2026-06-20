# Bug0 Robot Navigation (ROS2 Humble)

A simple implementation of the Bug0 obstacle avoidance algorithm using ROS2, Gazebo, TF2, and LaserScan data.

## Overview

This project implements a differential-drive mobile robot that navigates toward a goal while avoiding obstacles using the Bug0 algorithm.

The robot:

- Moves directly toward the goal
- Detects obstacles using a 2D LiDAR
- Rotates to avoid obstacles
- Follows obstacle boundaries
- Continues toward the goal when the path becomes clear
- Stops when the goal is reached

---

## Features

- ROS2 Humble
- Gazebo Simulation
- Custom Robot URDF/Xacro
- Differential Drive Controller
- TF2 Goal Tracking
- LaserScan-based Obstacle Detection
- Bug0 State Machine

---

## Robot Model

The robot consists of:

- Base Link
- Left Wheel
- Right Wheel
- Caster Wheel
- 2D LiDAR Sensor

### TF Tree

```text
odom
 |
 +-- base_footprint
      |
      +-- base_link
            |
            +-- right_wheel_link
            +-- left_wheel_link
            +-- caster_wheel_link
            +-- laser_sensor_link

odom
 |
 +-- goal_link
```

---

## Package Structure

```text
bug0_navigation/
│
├── include/
│
├── launch/
│   └── bug0.launch
│
├── rviz/
│   └── bug0_config.rviz
|
├── src/
│   ├── movement.hpp
│   ├── laserscan.hpp
│   ├── movement.cpp
│   ├── laserscan.cpp
│   ├── robot_move.cpp
│   └── goal_tf_broadcaster.cpp
│
├── urdf/
│   ├── bug0_properties.urdf.xacro
│   ├── bug0_link_joint.urdf.xacro
│   ├── bug0_gazebo.urdf.xacro
│   └── bug0.urdf.xacro
│
├── world/
│   └── bug0_world.world
│
├── bug_demo.mp4
├── CMAKELists.txt
├── package.xml
└── README.md
```

---

## Parameters

| Parameter | Description | Default |
|------------|-------------|----------|
| obs_dis | Obstacle detection distance | 0.7 |
| linear_gain | Forward velocity | 0.5 |
| angular_gain | Angular velocity gain | 1.0 |
| laser_range | Laser scan index range | 45 |

---

## Build

```bash
cd ~/ros2_ws

colcon build --symlink-install

source install/setup.bash
```

---

## Run Simulation

### Launch

```bash
ros2 launch bug0 bug0.launch
```

---

## Topics

### Subscribed Topics

```text
/scan
```

Type:

```text
sensor_msgs/msg/LaserScan
```

### Published Topics

```text
/ cmd_vel
```

Type:

```text
geometry_msgs/msg/Twist
```

---

## Goal Position

Current goal:

```text
x = -8.0
y = 2.0
```

Published as:

```text
goal_link
```

using TF2.

---

## Algorithm

1. Obtain the relative position of the goal using TF2.
2. Move toward the goal.
3. Detect obstacles using LiDAR.
4. Rotate until the front becomes clear.
5. Follow the obstacle boundary.
6. Return to goal tracking when possible.
7. Stop when the robot reaches the goal.

---

## Dependencies

- ROS2 Humble
- Gazebo
- tf2_ros
- geometry_msgs
- sensor_msgs
- gazebo_ros
- xacro
