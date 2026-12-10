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
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time')  # .perform(context)
    use_ros_control = LaunchConfiguration('use_ros_control')  # .perform(context)
    namespace = LaunchConfiguration('namespace')  # .perform(context)
    use_ackermann_controller = LaunchConfiguration('use_ackermann_controller').perform(context)

    amr_control_pkg = get_package_share_path('amr_control')

    controllers_config_path = os.path.join(
        amr_control_pkg,
        'config',
        'ros2_controllers.yaml'
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=namespace,
        # parameters=[controllers_config_path, {'use_sim_time': use_sim_time}],
        parameters=[
            ParameterFile(controllers_config_path, allow_substs=True),
            {'use_sim_time': use_sim_time},
        ],
        # We use the tf_prefix as substitution in there, so that's why we keep it as an
        # argument for this launchfile
        remappings=[
            # ('robot_description', '/robot_description'),
            ('ackermann_steering_controller/tf_odometry', '/tf'),
            ('ackermann_steering_controller/odometry', 'odom'),
            ('ackermann_steering_controller/reference', 'cmd_vel'),
        ],
        output='screen',
    )

    # Spawn controllers
    def controller_spawner(controllers, active=True):
        inactive_flags = ["--inactive"] if not active else []
        return Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=[
                "--controller-manager",
                "controller_manager",
                "--controller-manager-timeout",
                "60",
            ]
            + inactive_flags
            + controllers,
            condition=IfCondition(use_ros_control),
        )

    ackermann_controllers = [
        "joint_state_broadcaster",
        "ackermann_steering_controller",
    ]
    bycicle_controllers = [
        "joint_state_broadcaster",
        "forward_velocity_controller",
        "forward_position_controller",
    ]
    controller_spawners = [controller_spawner(
        ackermann_controllers if use_ackermann_controller == 'true' else bycicle_controllers)]

    nodes_to_start = [
        controller_manager_node,
    ] + controller_spawners

    return nodes_to_start


def generate_launch_description():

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
        DeclareLaunchArgument(
            'use_ackermann_controller',
            default_value='true',
            description='Use ackermann controller if true, otherwise use bycicle controller'
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Namespace for the nodes'
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="tf_prefix of the joint names, useful for "
            "multi-robot setup. If changed, also joint names in the controllers' configuration "
            "have to be updated.",
        ),

    ] + [OpaqueFunction(function=launch_setup)])
