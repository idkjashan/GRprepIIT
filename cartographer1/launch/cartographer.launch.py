import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the package share directory
    pkg_share = get_package_share_directory('cartographer1')

    # ========== 1. IMU Corrector Node ==========
    # Node from our own package to fix the IMU data
    imu_corrector_node = Node(
        package='cartographer1',
        executable='imu_fix_node',
        name='imu_corrector_node',
        output='screen',
        # Remap the input topic to your Gazebo IMU topic
        remappings=[
            ('/imu_raw', '/imu_plugin/out') # ⚠️ CHANGE THIS
        ],
        parameters=[{'use_sim_time': True}],
    )

    # ========== 2. Cartographer Nodes ==========
    # Cartographer SLAM node
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        arguments=[
            '-configuration_directory', os.path.join(pkg_share, 'config'),
            '-configuration_basename', 'robo.lua'
        ],
        remappings=[
            ('scan', '/gazebo_ros_lidar/out'),          # ⚠️ Your LiDAR topic
            ('imu', '/imu/data'),       # ✔️ The corrected IMU topic from our node
        ],
        parameters=[{'use_sim_time': True}],
    )

    # Cartographer Occupancy Grid node
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        parameters=[{'use_sim_time': True}],
    )

    # ========== 4. Launch Description ==========
    return LaunchDescription([
        cartographer_node,
        occupancy_grid_node,
    ])