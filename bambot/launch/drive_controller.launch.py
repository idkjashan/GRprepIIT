from launch import LaunchDescription
from launch_ros.actions import Node
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """
    Generates the launch description for the holonomic controller node.
    This launch file allows for easy configuration of the robot's parameters.
    """
    pkg_share = get_package_share_directory('bambot')
    params_file = os.path.join(pkg_share, 'config', 'omni_drive_controller_py_params.yaml')
    ekf_params_file = os.path.join(
        pkg_share,
        'config',
        'ekf.yaml'
    )

    return LaunchDescription([
        Node(
            package='bambot',
            executable='holonomic_drive',
            name='holonomic_drive_controller',
            output='screen',
            parameters=[params_file]
        ),
        Node(
        package='cartographer1',
        executable='imu_fix_node',
        name='imu_corrector_node',
        output='screen',
        # Remap the input topic to your Gazebo IMU topic
        remappings=[
            ('/imu_raw', '/imu_plugin/out') # ⚠️ CHANGE THIS
        ],
        parameters=[{'use_sim_time': True}],
    ),
        Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params_file,
                    {'use_sim_time': True}],
        # The EKF will publish the fused odometry here
        remappings=[('odometry/filtered', 'odometry/filtered')]
        ),
    
    ])
