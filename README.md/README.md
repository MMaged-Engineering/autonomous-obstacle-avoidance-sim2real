\# Autonomous Obstacle Avoidance System: A Sim-to-Real Architecture



\*\*Author:\*\* Mahmoud Maged  

\*\*Institution:\*\* German International University (GIU)  

\*\*Degree:\*\* B.Sc. Mechatronics Engineering (Bachelor's Thesis Project)  



\## 📌 Project Overview

This repository contains the software and hardware configuration for an autonomous obstacle avoidance system utilizing a robust "Sim-to-Real" pipeline. The project bridges high-level Model-Based Design (MBD) and simulation in MATLAB with a physical, real-time ROS 2 hardware deployment. 



The system relies on a Finite State Machine (FSM) to process 2D LiDAR data, evaluate dynamic lane safety via a weighted cost function, and execute smooth, zero-jerk lateral maneuvers using a mathematically continuous Sigmoid trajectory planner and a hardware-optimized Stanley Controller.



\---



\## 🏗️ System Architecture



The architecture is divided into two distinct environments to ensure logic validation prior to hardware execution.



\### 1. Simulation Environment (MATLAB Automated Driving Toolbox)

\* \*\*Perception Modeling:\*\* Simulates radar/LiDAR point clouds and bounding boxes using `drivingRadarDataGenerator`.

\* \*\*Scenario Design:\*\* Multi-actor, multi-lane highway scenarios built via the Driving Scenario Designer.

\* \*\*Kinematic Integration:\*\* Validates the FSM and lateral controller against a continuous-time bicycle kinematic model.



\### 2. Hardware Deployment (ROS 2 Humble / Ubuntu Server 22.04 LTS)

\* \*\*Perception:\*\* Sector-based filtering of an LDS-01 360-degree LiDAR, utilizing a 0.65m dynamic safety threshold and a 20-degree center cone.

\* \*\*Mapping:\*\* Real-time 2D Occupancy Grid mapping via Gmapping (SLAM) algorithms.

\* \*\*Control Node:\*\* A custom ROS 2 node translates high-level FSM decisions into `geometry\_msgs/Twist` commands published to the `/cmd\_vel` topic at 10Hz.



\---



\## 🧮 Core Algorithms \& Mathematics



\### 1. Continuous Sigmoid Path Planning

Standard lane-change algorithms often suffer from discontinuous acceleration profiles (jerk), causing physical wheel slip or servo delay on real hardware. This system solves this by generating a local path using a mathematically smooth Sigmoid function.



Given the starting lateral position $y\_{start}$, the target lane $y\_{end}$, and the longitudinal maneuver distance $S\_{long}$, the local lateral coordinate $y(x)$ is calculated as:



$$y(x) = y\_{start} + \\frac{y\_{end} - y\_{start}}{1 + e^{-k \\cdot z}}$$



Where the normalized distance $z$ and stiffness $k$ are defined as:



$$z = \\frac{x\_{local} - S\_{long}/2}{S\_{long}} \\quad \\text{and} \\quad k = c\_{smooth} \\cdot 10$$



This ensures the boundary conditions for lateral velocity and acceleration approach zero at both the beginning and end of the lane change.



\### 2. Modified Stanley Lateral Control

To track the Sigmoid trajectory, the system utilizes a Stanley Controller optimized for a differential drive kinematic model. The control law minimizes both the heading error $\\theta\_e$ and the cross-track error $e(t)$.



The steering angle $\\delta(t)$ is computed continuously:



$$\\delta(t) = \\theta\_e(t) + \\arctan\\left(\\frac{k\_{pos} \\cdot e(t)}{v(t)}\\right)$$



Because the physical platform (TurtleBot3) utilizes differential steering rather than Ackerman steering, the required angular velocity $\\omega$ for the `/cmd\_vel` topic is derived using the wheelbase $L$:



$$\\omega = \\frac{v \\cdot \\tan(\\delta)}{L}$$



A saturation block restricts the maximum angular velocity to $0.6 \\text{ rad/s}$ to accommodate the dynamic limits of the Dynamixel actuators.



\---



\## 🛠️ Hardware Stack \& Specifications

\* \*\*Compute:\*\* Raspberry Pi 4 Model B (4GB RAM)

\* \*\*Microcontroller:\*\* ROBOTIS OpenCR 1.0 (ARM Cortex-M7)

\* \*\*Actuators:\*\* 2x Dynamixel XL430-W250-T Smart Servos

\* \*\*Sensors:\*\* \* LDS-01 2D LiDAR (360-degree, 3.5m functional mapping range limit)

&#x20;   \* 9-axis IMU (Gyroscope zeroed on node initialization)

\* \*\*Power:\*\* Upgraded 11.1V 5200mAh 40C LiPo Battery (T-Plug) for extended high-current R\&D testing.



\---



\## 🚀 Installation \& Build Instructions



\### Prerequisites

\* Ubuntu 22.04 LTS (PC) / Ubuntu Server 22.04 LTS (Raspberry Pi)

\* ROS 2 Humble Hawksbill

\* MATLAB R2023b+ with ROS Toolbox, Automated Driving Toolbox, and Navigation Toolbox.



\### 1. Hardware Bringup (Raspberry Pi)

SSH into the robot and launch the core hardware drivers:

```bash

export ROS\_DOMAIN\_ID=30

ros2 launch turtlebot3\_bringup robot.launch.py

