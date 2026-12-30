# SPARKE (Servo Powered Autonomous Robot with Kinematic Enhancements)

## Project Overview

SPARKE is a DIY quadruped robot heavily inspired by the Boston Dynamics Spot. This repository started as a fork of [mike4192's Spot Micro](https://github.com/mike4192/spotMicro), but I've since detached it as development diverged significantly to focus on my own version of Spot Micro.

I started working on SPARKE V1 while I was still in high school, and this repository contains my work on V2. I'd like to give the project a full rewrite in the future for V3.

![V1 and V2](./resources/images/v1_&_v2.JPG)

![V1 Standing](./resources/images/v1_standing.JPG)

## Software

### Kinematics

I developed my own forward and inverse kinematics library for SPARKE in both Python and C++. The library supports full-body kinematics, taking into account the position and orientation of the robot's body and each of its four legs.

The C++ implementation is integrated into SPARKE's motion controller through a Git submodule.

Repository: [sparkeKinematics](https://github.com/Infinite-Echo/sparkeKinematics)

### Gait Generation

SPARKE currently uses a ROS2 port of mike4192's original Spot Micro gait controller. I ported the controller to ROS2 and replaced its original kinematics backend with my own implementation, accounting for differences in coordinate systems, joint-angle conventions, and robot geometry.

### Hardware Control

SPARKE's 12 servos are controlled using a PCA9685 PWM controller over I2C. I ported and subsequently reworked the original [I2C PWM board driver](https://gitlab.com/bradanlane/ros-i2cpwmboard) for ROS2, along with modifications to the servo control and calibration utilities.

### Simulation

I developed a Gazebo simulation for SPARKE using ROS2, URDF/Xacro, and ros2_control. The simulation supports joint trajectory control and integration with the robot's motion controller, although the physical parameters and controller gains still require tuning.

## 3D Models

The 3D models used for SPARKE come from [KDY0523's SpotMicro on Thingiverse](https://www.thingiverse.com/thing:3445283). I also use the reinforcement modifications from [mike4192's Spot Micro](https://github.com/mike4192/spotMicro).
