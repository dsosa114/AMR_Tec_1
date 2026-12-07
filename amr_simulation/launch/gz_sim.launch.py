from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler, DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.substitutions import Command, LaunchConfiguration
from launch.event_handlers import OnProcessExit
import os
from ament_index_python.packages import get_package_share_path, get_package_share_directory


def nodes_to_execute(context, *args, **kwargs):

    tf_prefix = LaunchConfiguration('tf_prefix')
    namespace = LaunchConfiguration('namespace')
    use_ros_control = LaunchConfiguration('use_ros_control')
    use_ackermann_controller = LaunchConfiguration('use_ackermann_controller').perform(context)

    gazebo_launch_path = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch')

    # gazebo_worlds_folder_path = os.path.join(get_package_share_path('amr_simulation'),
    #                                  'worlds')

    urdf_path = os.path.join(get_package_share_path('amr_description'),
                             'urdf', 'amr.urdf.xacro')

    rviz_config_path = os.path.join(get_package_share_path('amr_simulation'),
                             'rviz', 'config.rviz')

    bridge_config_path = os.path.join(get_package_share_path('amr_simulation'),
                                     'config', 'gz_bridge.yaml')
    
    # ekf_param_path = os.path.join(get_package_share_path('amr_simulation'),
    #                              'config', 'ekf.yaml')

    use_sim_time_cfg = LaunchConfiguration('use_sim_time')

    # world = str(LaunchConfiguration('world').perform(context))

    # gazebo_world_path = os.path.join(gazebo_worlds_folder_path, world)

    robot_description = ParameterValue(Command(
        ["xacro",
         " ",
         urdf_path,
         " ",
         "gz_sim:=true",
         " ",
         "use_abs_path:=true",
         " ",
         "use_ros_control:=",
         use_ros_control,
         " ",
         "prefix:=",
         tf_prefix,
         " ",
         "namespace:=",
         namespace,
        ]), value_type=str)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time_cfg},
            {'use_tf_static': True}
        ]
    )

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        parameters=[{'use_sim_time': use_sim_time_cfg}],
        arguments=['-d', rviz_config_path]
    )

    display_robot_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            gazebo_launch_path,
            '/gz_sim.launch.py'
        ]), launch_arguments={'gz_args':f'empty.sdf -r -v 4'}.items()
        # Default --physics-engine is: gz-physics-dartsim-plugin'
        # --physics-engine gz-physics-bullet-featherstone-plugin
    )

    spawn_entity_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=['-topic', '/robot_description',
                   '-entity', namespace.perform(context) if namespace.perform(context) != '' else 'amr',           
                #    '-x', '1.5',#'-x', '-0.1375',#'-x', '-1.2711',
                #    '-y', '2.5',#'-y', '0.32',#'-y', '-1.667',#'-y', '-2.5010',
                #    '-z', '0.0025',#'-z', '0.0025',#'-z', '0.0025',
                #    '-Y', '-3.141593']#'-Y', '-1.57079633']#'-Y', '-0.7405']
    ])

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{'config_file': bridge_config_path}]
    )

    # robot_localization_node = Node(
    #     package='robot_localization',
    #     executable='ekf_node',
    #     name='ekf_filter_node',
    #     output='screen',
    #     parameters=[ekf_param_path, {'use_sim_time': use_sim_time_cfg}]
    # )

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
            parameters=[{'use_sim_time': use_sim_time_cfg}],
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

    # tf_monitor_process = ExecuteProcess(
    #     condition=IfCondition(LaunchConfiguration('tf_debug')),
    #     cmd=['ros2', 'run', 'tf2_ros', 'tf2_monitor', 'camera_depth_optical_link', 'camera_rgb_optical_link'],
    #     output='screen'
    # )

    # tf_echo_process = ExecuteProcess(
    #     condition=IfCondition(LaunchConfiguration('tf_debug')),
    #     cmd=['ros2', 'run', 'tf2_ros', 'tf2_echo', 'camera_rgb_optical_link', 'camera_depth_optical_link'],
    #     output='screen'
    # )

    # container = ComposableNodeContainer(
    #     name='depth_image_proc_container',
    #     namespace='',
    #     package='rclcpp_components',
    #     executable='component_container',
    #     composable_node_descriptions=[
    #         # 1. Register Node: Aligns Depth image to RGB frame
    #         ComposableNode(
    #             package='depth_image_proc',
    #             plugin='depth_image_proc::RegisterNode',
    #             name='register_node',
    #             parameters=[
    #                 {'use_sim_time': use_sim_time_cfg},
    #                 {'queue_size': 60}
    #             ],
    #             remappings=[
    #                 ('depth/image_rect', '/realsense/rgbd/depth'),
    #                 ('depth/camera_info', '/realsense/rgbd/camera_info'),
    #                 ('rgb/camera_info', '/realsense/rgbd/color/camera_info'),
    #                 ('depth_registered/image_rect', '/realsense/depth_registered/image'),
    #                 ('depth_registered/camera_info', '/realsense/depth_registered/camera_info'),
    #             ],
    #         ),
    #         # 2. XYZRGB Node: Converts aligned Depth + RGB into PointCloud
    #         ComposableNode(
    #             package='depth_image_proc',
    #             plugin='depth_image_proc::PointCloudXyzrgbNode',
    #             name='points_xyzrgb_node',
    #             parameters=[
    #                 {'use_sim_time': use_sim_time_cfg},
    #                 {'queue_size': 60}
    #             ],
    #             remappings=[
    #                 ('rgb/image_rect_color', '/realsense/rgbd/color'),
    #                 ('rgb/camera_info', '/realsense/rgbd/color/camera_info'),
    #                 ('depth_registered/image_rect', '/realsense/depth_registered/image'),
    #                 ('points', '/realsense/points_colored'),
    #             ],
    #         ),
    #     ],
    #     output='screen',
    # )
    
    return [
        display_robot_gazebo,
        spawn_entity_node,
        robot_state_publisher_node,
        rviz2_node,
        bridge_node,
        # robot_localization_node,
        # container,
        # tf_monitor_process,
        # tf_echo_process
        ] + controller_spawners

def generate_launch_description():
    # Declare launch arguments for Xacro parameters
    # world_arg = DeclareLaunchArgument(
    #     'world', 
    #     default_value= 'simple_world.sdf',
    #     description='World file to be loaded in Gazebo. It should be located in the "worlds" directory of the qcar_gazebo package.'
    # )

    use_ros_control_arg = DeclareLaunchArgument(
        'use_ros_control', 
        default_value='true',
        description='Flag to enable ros_control'
    )

    tf_prefix_arg = DeclareLaunchArgument(
        'tf_prefix', 
        default_value='',
        description='Prefix for tf frames'
    )

    namespace_arg = DeclareLaunchArgument(
        'namespace', 
        default_value='',
        description='Namespace for the robot'
    )

    use_ackermann_controller_arg = DeclareLaunchArgument(
        'use_ackermann_controller', 
        default_value='false',
        description='Flag to enable ros2 control Ackermann controller'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', 
        default_value='true',
        description='Flag to enable use_sim_time'
    )

    tf_debug_arg = DeclareLaunchArgument(
        'tf_debug',
        default_value='false',
        description='Enable tf2_monitor and tf2_echo processes for camera depth<->rgb transform diagnostics.'
    )

    models_path = os.path.join(get_package_share_path('amr_simulation'), 'models')

    return LaunchDescription([
        # Set the Gazebo resource path to include your custom models
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=[models_path, ':', os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
        ),
        use_ros_control_arg,
        tf_prefix_arg,
        namespace_arg,
        use_ackermann_controller_arg,
        use_sim_time_arg,
        tf_debug_arg
        ] + [OpaqueFunction(function=nodes_to_execute)])