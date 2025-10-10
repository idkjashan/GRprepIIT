# GRprepIIT

**Status:** Partial — submission for the given problem statement.

This repository contains my implementation for the ground robotics tasks described in the provided PS.  
It includes drive control, odometry (wheel + LiDAR + IMU fusion), SLAM, and basic computer vision for cube detection.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [How to Run](#how-to-run)
- [Packages and Launch Files](#packages-and-launch-files)
- [Approach](#approach)
  - [Part 1 — Drive, Odometry, SLAM, Navigation](#part-1--drive-odometry-slam-navigation)
  - [Part 2 — Vision and Arm Setup](#part-2--vision-and-arm-setup)
- [Known Issues](#known-issues)
- [Repository Structure](#repository-structure)
- [Next Steps](#next-steps)
- [Reference](#reference)

---

## Prerequisites

- **Ubuntu 22.04**
- **ROS 2 Humble**
- **Gazebo Classic**
- **colcon**, **rviz2**, **rqt**
- The **world file** provided with the PS (includes BAMBot and the office environment)

---

## How to Run

> Run these commands in separate terminals. Each launch command is from its respective package.

### 1. Launch Gazebo World
```bash
ros2 launch gazebo_spawn_pkg spawn_robot_launch.py
```
This starts the **office world** environment containing BAMBot.

---

### 2. Launch Drive Controller
```bash
ros2 launch bambot drive_controller.launch.py
```
Implements inverse kinematics for a 3-wheel holonomic (Kiwi) base with velocity ramping.

---

### 3. (Optional) Wheel Odometry
Run manually — it’s not added to a launch file:
```bash
python3 wheel_odometry.py
```
Wheel odometry works but drifts significantly, so it’s not the main odom source.

---

### 4. Launch RF2O Lidar Odometry
```bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```
Publishes **LiDAR-based odometry** on `/odom`.

---

### 5. Sensor Fusion (RF2O + IMU with EKF)
An **Extended Kalman Filter (EKF)** fuses the LiDAR odometry and IMU data to produce a stable, drift-corrected odometry estimate.  
This fused odom is used by Cartographer and Navigation.

---

### 6. Mapping (SLAM)
```bash
ros2 launch cartographer1 cartographer.launch.py
```
Runs **Cartographer** for 2D SLAM and publishes map data to `/map`.

---

### 7. Navigation (Nav2)
```bash
ros2 launch bambot nav.launch.py
```
Starts **Nav2** stack (planner, controller, costmaps).  
Currently encounters a **segmentation fault** — see Known Issues.

---

### 8. Computer Vision (Cube Localization)
```bash
ros2 launch bambot_cv bambotcv.launch.py
```
Launches the cube detection node that publishes detected cube coordinates.

---

## Packages and Launch Files

| Package | Launch File | Description |
|----------|--------------|-------------|
| `gazebo_spawn_pkg` | `spawn_robot_launch.py` | Spawns BAMBot and office world in Gazebo |
| `bambot` | `drive_controller.launch.py` | Drive controller using inverse kinematics |
| *(manual)* | `wheel_odometry.py` | Encoder-based odometry (not used by default) |
| `rf2o_laser_odometry` | `rf2o_laser_odometry.launch.py` | Lidar odometry node |
| `cartographer1` | `cartographer.launch.py` | 2D SLAM |
| `bambot` | `nav.launch.py` | Navigation stack (Nav2) |
| `bambot_cv` | `bambotcv.launch.py` | Cube detection and coordinate publishing |
| `moveit2_config` | — | MoveIt2 setup for the robotic arm (generated using Setup Assistant) |

---

## Approach

### Part 1 — Drive, Odometry, SLAM, Navigation

#### 🔹 Drive Controller
- Implemented inverse kinematics for a **3-wheel holonomic (Kiwi)** configuration.
- Accepts `/cmd_vel` (geometry_msgs/Twist) and computes individual wheel velocities.
- Added **velocity ramping** for smooth motion.
- Tested with the provided Gazebo world.

#### 🔹 Wheel Odometry
- Basic wheel odometry node computes pose from encoder feedback.
- High drift observed due to wheel slip → not used as primary odometry.

#### 🔹 RF2O Lidar Odometry
- Used **RF2O** (Range Flow-based Odometry) package for LiDAR odometry.
- Provides accurate short-term motion estimates independent of wheel slip.

#### 🔹 Sensor Fusion with IMU (EKF)
- Implemented **Extended Kalman Filter** combining:
  - RF2O LiDAR odometry  
  - IMU orientation/acceleration data  
- Output: final odometry published on `/odom_fused`.
- Fused odom is used by Cartographer and Navigation.

#### 🔹 Mapping (Cartographer)
- Used **Cartographer** for 2D SLAM with LiDAR + odometry input.
- Publishes occupancy grid to `/map`.
- Verified map generation visually in RViz.

#### 🔹 Navigation (Nav2)
- Implemented **Nav2** configuration (`nav.launch.py`) using generated map and odometry.
- Encountered segmentation fault (see below).
- Planning and control configuration files are present for reference.

---

### Part 2 — Vision and Arm Setup

#### 🔹 Computer Vision (bambot_cv)
- Detects colored cubes using RGB-D camera data.
- Steps:
  - Convert image to HSV and segment by color (Red/Green/Blue).
  - Use depth map to estimate cube coordinates (3D centroid).
  - Publishes cube positions on a ROS2 topic (see launch for topic name).
- The detection logic is simple but effective for uniform cubes in simulation.

#### 🔹 Arm (MoveIt2 Setup)
- Used **MoveIt 2 Setup Assistant** to generate MoveIt configuration for the robotic arm.
- Config package is included, but **motion planning and execution were not implemented yet**.
- Intended next step: use MoveIt’s PlanningScene and IK solver for cube manipulation.

---

## Known Issues

- **Navigation Segmentation Fault:**  
  - Nav2 crashes when launching `nav.launch.py`.  
  - Likely cause: plugin or costmap layer incompatibility.  
  - Try running with `ROS_LOG_LEVEL=debug` for more info.

- **Wheel Odometry Drift:**  
  - Drift caused by omni wheel slippage; therefore, RF2O is used as main odometry.

- **IMU PID Control Disabled:**  
  - Attempted IMU-based PID correction for motion orientation but was unstable.  
  - PID constants set to zero; code remains for tuning later.

---

## Repository Structure

```
GRprepIIT/
│
├── gazebo_spawn_pkg/
│   └── spawn_robot_launch.py
│
├── bambot/
│   ├── drive_controller.launch.py
│   ├── nav.launch.py
│   ├── drive_controller/   # controller scripts
│
├── rf2o_laser_odometry/
│   └── rf2o_laser_odometry.launch.py
│
├── cartographer1/
│   └── cartographer.launch.py
│
├── bambot_cv/
│   └── bambotcv.launch.py
│   └── detection_scripts/
│
├── moveit2_config/
│   └── (generated MoveIt2 setup assistant config files)
│
└── README.md
```

> **Note:**  
> Scripts are located inside their respective package folders (not inside a `src/` directory).

---

## Next Steps

- Fix segmentation fault in `nav.launch.py` and validate Nav2 navigation.  
- Tune IMU PID parameters for better heading control.  
- Complete MoveIt2 arm integration for cube pick-and-place.  
- Add RViz launch file for full visualization pipeline.  
- Record demonstration video (world + mapping + cube detection).

---

## Reference

Problem statement and world details are provided with the PS in the repository.
