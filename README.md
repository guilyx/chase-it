# Go Chase It!

A two-wheeled robot in Gazebo that finds a white ball with its camera and drives after it. ROS 1 (Noetic), C++.

[![CI](https://github.com/guilyx/chase-it/actions/workflows/ci.yml/badge.svg)](https://github.com/guilyx/chase-it/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-8b95f0?style=flat)](LICENSE)
[![ROS Noetic](https://img.shields.io/badge/ROS-noetic-8b95f0?style=flat)](http://wiki.ros.org/noetic)

Project 1 of the Udacity Robotics Software Engineer Nanodegree (2020).

## Learn from this project

ROS nodes, topics and services end to end: camera pixels in, wheel commands out. Flashcards and exercises: **[docs/LEARNING.md](docs/LEARNING.md)**.

## Packages

| Package | What's in it |
| :--- | :--- |
| `my_robot` | URDF/xacro robot (diff drive, camera, Hokuyo lidar), Gazebo world, launch files, RViz config |
| `ball_chaser` | `drive_bot` (service → `/cmd_vel`), `process_image` (camera → service), `DriveToTarget.srv` |

```
/camera/rgb/image_raw ──▶ process_image ──(command_robot srv)──▶ drive_bot ──▶ /cmd_vel ──▶ wheels
```

## Build

Ubuntu 20.04 with ROS Noetic.

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/guilyx/chase-it.git
cd .. && rosdep install --from-paths src --ignore-src -y
catkin_make && source devel/setup.bash
```

## Run

```bash
roslaunch my_robot world.launch          # Gazebo + robot + RViz
roslaunch ball_chaser ball_chaser.launch # the two nodes
```

Put a white ball in front of the camera. Ball in the left third: turn left. Middle: drive. Right: turn right. No ball: stop.

`process_image` takes `~linear_speed` (default 0.5 m/s) and `~angular_speed` (0.2 rad/s).

> The committed world has no white ball model. Add one in Gazebo (Insert → a sphere, white material) or see exercise 1 in the learning notes.

## Test

```bash
catkin_make run_tests && catkin_test_results build/test_results
```

Unit tests cover the detection (stride, padding, channels), the thirds and the commands. CI also builds in `ros:noetic-ros-base` and checks the URDF with `check_urdf`.

## License

[MIT](LICENSE)
