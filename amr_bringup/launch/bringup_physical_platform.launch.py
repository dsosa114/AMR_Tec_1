"""
Main bringup launch file for the AMR Tec 1 physical platform.

This launch file composes:
1. Robot state publisher (from amr_description)
2. Controller manager and spawners (from amr_control)
3. User command to cmd_vel converter node
4. Optional teleoperation (joystick_controller + joy_node)
5. RViz visualization
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros_control = LaunchConfiguration('use_ros_control')
    use_mock_system = LaunchConfiguration('use_mock_system')
    use_ackermann = LaunchConfiguration('use_ackermann_controller')
    enable_teleop = LaunchConfiguration('enable_teleop')
    namespace = LaunchConfiguration('namespace')
    tf_prefix = LaunchConfiguration('tf_prefix')

    robot_description_pkg = get_package_share_path('amr_description')
    amr_control_pkg = get_package_share_path('amr_control')

    urdf_path = os.path.join(robot_description_pkg, 'urdf', 'amr.urdf.xacro')
    rviz_config_path = os.path.join(robot_description_pkg, 'rviz', 'display_config.rviz')

    controller_manager_launch_path = os.path.join(
        amr_control_pkg,
        'launch',
        'controller_manager.launch.py'
    )

    joystick_teleop_launch_path = os.path.join(
        amr_control_pkg,
        'launch',
        'joystick_teleop.launch.py'
    )

    ego_params_path = os.path.join(
        amr_control_pkg,
        'config',
        'ego_params.yaml'
    )

    robot_description = ParameterValue(Command([
        'xacro ', urdf_path,
        ' use_ros_control:=', use_ros_control,
        ' use_mock_system:=', use_mock_system,
        ' gz_sim:=false',
        ' prefix:=', tf_prefix,
        ' namespace:=', namespace,
    ]), value_type=str)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}]
    )

    usercommand_to_cmdvel_node = Node(
        package='amr_control',
        executable='user_command_to_cmdvel',
        namespace=namespace,
        parameters=[ego_params_path, {'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(use_ackermann)
    )

    ackermann_to_bicycle_node = Node(
        package='amr_control',
        executable='ackermann_to_bicycle_controller',
        namespace=namespace,
        # parameters=[ego_params_path, {'use_sim_time': use_sim_time}],
        parameters=[
            ParameterFile(ego_params_path, allow_substs=True),
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
        condition=UnlessCondition(use_ackermann)
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        # namespace=namespace,
        arguments=['-d', rviz_config_path]
    )

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(controller_manager_launch_path),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_ros_control': use_ros_control,
            'use_ackermann_controller': use_ackermann,
        }.items()
    )

    joystick_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joystick_teleop_launch_path),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(enable_teleop)
    )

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
            'use_mock_system',
            default_value='true',
            description='Activate mock system if true'
        ),
        DeclareLaunchArgument(
            'enable_teleop',
            default_value='false',
            description='Enable joystick teleoperation (joy_node + joystick_controller) if true'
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
            'tf_prefix',
            default_value='',
            description="tf_prefix of the joint names, useful for "
            "multi-robot setup. If changed, also joint names in the controllers' configuration "
            "have to be updated.",
        ),
        robot_state_publisher_node,
        controller_manager_launch,
        usercommand_to_cmdvel_node,
        ackermann_to_bicycle_node,
        joystick_teleop_launch,
        rviz2_node
    ])
