from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Generates the launch description for the bambot_cv package.
    """
    return LaunchDescription([
        Node(
            package='bambot_cv',
            executable='cube_detector',
            name='cube_detector_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'use_sim_time':True
            }]
        ),
        Node(
            package='bambot_cv',
            executable='cameramove',
            name='cameramove',
            output='screen',
            emulate_tty=True,
            parameters=[
                # You can override the default joint name here if needed.
                # For example, if your joint is actually 'head_pan_joint':
                # {'joint_name': 'head_pan_joint'}
            ]
        )
    ])
