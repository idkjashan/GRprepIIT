# GRprepIIT

Partial ROS 2 Humble robotics workspace for the BAMBot ground-robotics problem statement. Contains four packages covering 3-wheel holonomic (Kiwi) drive control, wheel odometry, EKF/Nav2 config, Cartographer 2D SLAM config, RGB-D HSV cube detection, and a MoveIt 2 Setup Assistant configuration.

> **Note:** External dependencies provided outside this repo (such as the Gazebo office world / robot spawner and `rf2o_laser_odometry`) are not included here.

---

## Package & Dataflow Overview

```mermaid
flowchart LR
    subgraph Sim["External Gazebo Simulation (not in repo)"]
        CMD["/cmd_vel"]
        IMU["/imu_plugin/out"]
        LIDAR["/gazebo_ros_lidar/out"]
        JS["/joint_states"]
        RGBD["/rgbd_camera/*"]
        RF2O["/odom_rf2o (rf2o_laser_odometry)"]
    end

    subgraph bambot["bambot"]
        DRIVE["holonomic_drive<br/>(KiwiDriveController)"]
        ODOM["kiwi_odometry<br/>(KiwiWheelOdometryNode)"]
        EKF["ekf_filter_node<br/>(robot_localization)"]
        NAV["nav.launch.py<br/>(Nav2 bringup)"]
        MAP["map/my_map_name.yaml + .pgm"]
    end

    subgraph cartographer1["cartographer1"]
        FIXIMU["imu_fix_node<br/>(ImuCorrectorNode)"]
        CARTO["cartographer_node<br/>(2D SLAM)"]
    end

    subgraph bambot_cv["bambot_cv"]
        CUBE["cube_detector<br/>(HSV + depth)"]
        CAM["cameramove<br/>(HeadTeleopGUI)"]
        ARM["armcontroller<br/>(ArmControllerNode)"]
    end

    subgraph bambotarm["bambotarm"]
        SRDF["MoveIt 2 Setup Assistant<br/>SRDF / kinematics / limits"]
    end

    CMD --> DRIVE -->|"right/left/back wheel commands"| Sim
    IMU --> DRIVE
    JS --> ODOM -->|"/wheel_odom"| ODOM
    RF2O --> EKF
    IMU --> EKF
    EKF -->|"/odometry/filtered"| NAV
    MAP --> NAV
    IMU --> FIXIMU -->|"/imu/data"| CARTO
    LIDAR --> CARTO
    RGBD --> CUBE -->|"/detected_cubes/poses, corners, debug_image"| bambot_cv
    ARM -.->|"references bambot_moveit_config"| SRDF
```

---

## Current Status & Known Limitations

| Component | Package / Path | Status | Notes |
| :--- | :--- | :--- | :--- |
| 3-wheel Kiwi URDF | `bambot/urdf/omni_bot.urdf` | Present | Robot description for BAMBot base. |
| Holonomic drive controller | `bambot/bambot/holonomic_drive_controller.py` | Partial | IK + velocity ramping work; IMU PID gains default to `0.0` (heading stabilization was unstable during testing). |
| Wheel odometry | `bambot/bambot/odometry.py` | Present | Euler / RK2 integration publishing `/wheel_odom`; drifts under omni-wheel slip so EKF uses external `/odom_rf2o` + IMU instead. |
| Drive launch file | `bambot/launch/drive_controller.launch.py` | Incomplete | References `config/omni_drive_controller_py_params.yaml`, which is not committed in this repo. |
| EKF config | `bambot/config/ekf.yaml` | Present | Fuses `/odom_rf2o` (differential) + `/imu_plugin/out` at 50 Hz. |
| Cartographer 2D SLAM | `cartographer1/` | Present | Lua configs (`robo.lua`, `map_builder.lua`, `trajectory_builder_2d.lua`) + generated map `bambot/map/my_map_name.{yaml,pgm}`. Note: `imu_corrector_node` is defined in `cartographer.launch.py` but not added to its `LaunchDescription`. |
| Nav2 navigation | `bambot/launch/nav.launch.py`, `bambot/config/nav2_params.yaml` | Broken | Encounters a segmentation fault on launch during testing (suspected plugin or costmap layer incompatibility). |
| HSV cube detector | `bambot_cv/bambot_cv/cube_detector.py` | Present | Subscribes to `/rgbd_camera/{camera_info,image_raw,depth/image_raw}`, segments red/green/blue in HSV, publishes `/detected_cubes/{poses,corners,debug_image}`. |
| Head teleop GUI | `bambot_cv/bambot_cv/cameramove.py` | Present | Publishes `/head_controller/joint_trajectory`. |
| MoveIt 2 arm config & node | `bambotarm/`, `bambot_cv/bambot_cv/armcontroller.py` | Unimplemented | `bambotarm/` holds generated Setup Assistant files only. `armcontroller.py` is a draft template referencing `bambot_moveit_config` and placeholder link `R_endeffector`; motion execution is not integrated. |

---

## Repository Structure

```text
GRprepIIT/
├── .github/workflows/ci.yml      # Python py_compile + XML/YAML syntax checks
├── .gitignore                    # ROS 2 colcon & Python cache ignores
├── LICENSE                       # MIT License
├── bambot/                       # Drive controller, wheel odometry, EKF, Nav2, URDF & map
│   ├── bambot/
│   │   ├── holonomic_drive_controller.py
│   │   └── odometry.py
│   ├── config/                   # ekf.yaml, nav2_params.yaml
│   ├── launch/                   # drive_controller.launch.py, nav.launch.py
│   ├── map/                      # my_map_name.pgm, my_map_name.yaml
│   └── urdf/                     # omni_bot.urdf
├── bambot_cv/                    # Vision cube detector, head teleop, draft arm node
│   ├── bambot_cv/
│   │   ├── armcontroller.py
│   │   ├── cameramove.py
│   │   └── cube_detector.py
│   └── launch/                   # bambotcv.launch.py
├── bambotarm/                    # MoveIt 2 Setup Assistant config (SRDF, kinematics, launch)
└── cartographer1/                # Cartographer 2D SLAM Lua configs & IMU corrector node
    ├── cartographer1/
    │   └── fiximu.py
    ├── config/                   # map_builder.lua, robo.lua, trajectory_builder*.lua
    └── launch/                   # cartographer.launch.py
```

---

## Prerequisites & Launch Commands

- Ubuntu 22.04, ROS 2 Humble, `colcon`, Gazebo Classic, and external packages (`robot_localization`, `cartographer_ros`, `nav2_bringup`, `rf2o_laser_odometry`, and the Gazebo world/robot spawner).

```bash
# Build in a ROS 2 workspace (with these packages placed under src/)
colcon build
source install/setup.bash

# Drive controller, IMU corrector, and EKF (supply omni_drive_controller_py_params.yaml first)
ros2 launch bambot drive_controller.launch.py

# Cartographer 2D SLAM
ros2 launch cartographer1 cartographer.launch.py

# Nav2 (currently hits a segfault — see Known Limitations)
ros2 launch bambot nav.launch.py

# Cube detector & head teleop
ros2 launch bambot_cv bambotcv.launch.py
```

---

## License

Released under the [MIT License](LICENSE) — © 2025 Jashanpreet Singh.
