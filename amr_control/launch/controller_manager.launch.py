"""
Launch the ros2_control controller manager and spawn controllers.

This launch file is responsible for:
1. Loading controller configuration from amr_control/config
2. Starting the controller_manager (ros2_control_node)
3. Spawning configured controllers (joint_state_broadcaster, ackermann_steering_controller)
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros_control = LaunchConfiguration('use_ros_control')

    amr_control_pkg = get_package_share_path('amr_control')

    controllers_config_path = os.path.join(
        amr_control_pkg,
        'config',
        'ros2_controllers.yaml'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_config_path, {'use_sim_time': use_sim_time}],
        remappings=[
            ('/ackermann_steering_controller/tf_odometry', '/tf'),
            ('/ackermann_steering_controller/odometry', '/odom'),
            ('/ackermann_steering_controller/reference', '/cmd_vel'),
        ],
        output='screen',
    )

    controller_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                controller,
                '--controller-manager',
                '/controller_manager',
                '--controller-manager-timeout',
                '60',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(use_ros_control)
        )
        for controller in (
            'joint_state_broadcaster',
            'ackermann_steering_controller',
        )
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'use_ros_control',
            default_value='true',
            description='Activate ros_control if true'
        ),
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=controller_manager_node,
                on_start=[controller_spawners[1]],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=controller_spawners[1],
                on_exit=[controller_spawners[0]],
            )
        ),
        controller_manager_node,
        controller_spawners[0],
        controller_spawners[1],
    ])
