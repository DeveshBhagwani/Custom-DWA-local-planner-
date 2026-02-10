# Custom DWA Local Planner (ROS2 Humble)

This repository contains a **custom implementation of the Dynamic Window Approach (DWA) local planner** for a TurtleBot3 in Gazebo using **ROS2 Humble**.

The planner is implemented **from scratch** without using `nav2_dwb_controller`.

---

## Features
- Dynamic Window velocity sampling
- Forward trajectory simulation (unicycle model)
- Cost-based trajectory evaluation:
  - Distance to goal
  - Obstacle avoidance (LaserScan)
  - Smoothness
- Real-time `cmd_vel` generation
- RViz visualization of candidate and selected trajectories
- Tested in Gazebo with TurtleBot3

---

## Requirements
- Ubuntu 22.04
- ROS2 Humble
- Gazebo
- turtlebot3 packages

---

## Build Instructions

```bash
cd ~/ros2_ws
colcon build --packages-select custom_dwa_planner
source install/setup.bash

Run Instructions
Terminal 1 (Gazebo)
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

Terminal 2 (Planner)
source ~/ros2_ws/install/setup.bash
ros2 run custom_dwa_planner dwa_planner_node

Visualization (RViz)
Fixed Frame: odom
Add MarkerArray
Topic: /dwa_trajectories
