# =====================================================================================
# This is the recommended top-level launch file for running Nav2 on your robot.
#
# How to use:
# 1. Save this file in the `launch/` directory of your 'bambot' package.
# 2. Make sure you have a `maps` directory with your map file.
# 3. EDIT the `map_path` default value below to point to your actual map file.
# 4. Launch with the simple command: `ros2 launch bambot start_nav2.launch.py`
# =====================================================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Get the path to your package's share directory
    pkg_dir = get_package_share_directory('bambot')

    # Get the path to the nav2_bringup package's share directory
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # --- Declare Launch Configurations ---
    # You can change the default values here if needed.
    # These can also be overridden from the command line.

    # use_sim_time: Set to true if you are using a simulation.
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # map: The full path to the map file.
    # EDIT THIS: Change 'your_map_file.yaml' to the actual name of your map.
    map_path = LaunchConfiguration('map', default="/home/jashan/ros2_ws/src/bambot/map/my_map_name.yaml")

    # params_file: The full path to your custom Nav2 parameters file.
    params_file = LaunchConfiguration('params_file', default=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'))

    # autostart: Whether to automatically start up the Nav2 stack.
    autostart = LaunchConfiguration('autostart', default='true')


    # --- Launch Description ---
    return LaunchDescription([
        # Declare the launch arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),

        DeclareLaunchArgument(
            'map',
            default_value=map_path,
            description='Full path to map file to load'),

        DeclareLaunchArgument(
            'params_file',
            default_value=params_file,
            description='Full path to the ROS2 parameters file to use'),

        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically startup the nav2 stack'),

        # Include the main Nav2 `bringup_launch.py` file.
        # This is the recommended way to launch Nav2 for a custom robot.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'map': map_path,
                'params_file': params_file,
                'autostart': autostart
            }.items(),
        ),
    ])
