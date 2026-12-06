"""
Teleoperation launch file for joystick-based control.

This launch file composes:
1. joy_node: Reads joystick input
2. joystick_controller: Converts joy messages to user_command messages
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')

    amr_control_pkg = get_package_share_path('amr_control')

    ego_params_path = os.path.join(
        amr_control_pkg,
        'config',
        'ego_params.yaml'
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        namespace=namespace,
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    joystick_controller_node = Node(
        package='amr_control',
        executable='joystick_controller',
        namespace=namespace,
        parameters=[ego_params_path, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for the nodes'
        ),
        joy_node,
        joystick_controller_node,
    ])
