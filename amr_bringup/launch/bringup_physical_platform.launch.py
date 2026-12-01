from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import (OnProcessExit, OnExecutionComplete, OnProcessStart)
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
import os
from ament_index_python.packages import get_package_share_path

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_ros_control = LaunchConfiguration('use_ros_control')
    use_mock_system = LaunchConfiguration('use_mock_system')

    robot_description_pkg = get_package_share_path('amr_description')

    urdf_path = os.path.join(robot_description_pkg,
                             'urdf', 'amr.urdf.xacro')
    
    rviz_config_path = os.path.join(robot_description_pkg,
                                    'rviz', 'display_config.rviz')


    controllers_params_file_path = os.path.join(robot_description_pkg, 
                                       'config', 'ros2_controllers.yaml')


    robot_description = ParameterValue(Command(['xacro ', urdf_path,
                                                ' ',
                                                'use_ros_control:=',
                                                use_ros_control,
                                                ' ',
                                                'use_mock_system:=',
                                                use_mock_system,
                                                ' ',
                                                'gz_sim:=',
                                                'false',
                                                ]), value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{'robot_description':robot_description, 'use_sim_time': use_sim_time}]
    )

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=['-d', rviz_config_path]
    )

    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_params_file_path, {'use_sim_time': use_sim_time}],
        remappings=[
            ('/ackermann_steering_controller/tf_odometry', '/tf'),
            ('/ackermann_steering_controller/odometry', '/odom'),
            ('/ackermann_steering_controller/reference', '/cmd_vel'),],
        output={'screen'},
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
        RegisterEventHandler(
            event_handler=OnProcessStart(
                target_action=controller_manager_node,
                on_start=[controller_spawners[1]],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action= controller_spawners[1],
                on_exit=[controller_spawners[0],],
            )
        ),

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
        robot_state_publisher_node,
        controller_manager_node,
        rviz2_node
    ])