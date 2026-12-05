# ZED 2i + VLP-16 + AMR model + RViz in one command (AMR Tec 1, Task 3).
# Package amr_perception (same copy on both Jetsons). The ZED uses Stereolabs zed_wrapper;
# our ZED settings live in amr_perception/config/zed2i_override.yaml (ros_params_override_path).
#
# Hardware layout (two Jetsons on the same Gigabit switch, same ROS_DOMAIN_ID):
#   Jetson A  traxxas@192.168.1.100   ZED 2i (USB 3), runs this launch file + RViz  -> MASTER
#   Jetson B  devel-ds@192.168.1.101  VLP-16 (Ethernet, 192.168.1.201) + URDF (amr_description)
#
# Default use, run on Jetson A (B is reached over SSH with key login, no password):
#   ros2 launch amr_perception sensors_view.launch.py
#     -> Jetson A (local):  ZED 2i wrapper, RViz
#     -> Jetson B (SSH):    robot_state_publisher (URDF from B's config/robot_geometry_1.yaml),
#                           VLP-16 driver + pointcloud
#
# Everything on a single machine (no SSH):
#   ros2 launch amr_perception sensors_view.launch.py lidar_host:="" description_host:=""
#
# B as master instead (ZED on A over SSH; not recommended, the ZED is unstable over SSH):
#   ros2 launch amr_perception sensors_view.launch.py lidar_host:="" description_host:="" \
#     zed_host:=traxxas@192.168.1.100 remote_ws:=~/Workspaces/ros2_ws
#
# Other options: use_zed | use_lidar | use_description | rviz := true/false
#   zed_override:=/path/file.yaml (default: amr_perception/config/zed2i_override.yaml if it exists)
#   rviz_config:=/path/file.rviz   (default: amr_perception/rviz/sensors_view.rviz)
#
# Without the URDF (use_description:=false) the LiDAR TF is published here relative to the ZED
# (zed2i_camera_link -> velodyne) with lidar_x/y/z/roll/pitch/yaw.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def remote(host, ws, command, name):
    """Run a ros2 command on another machine over SSH (Ctrl+C here also stops it there)."""
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    cmd = (f"export ROS_DOMAIN_ID={domain}; export ROS_LOCALHOST_ONLY=0; "
           f"source /opt/ros/humble/setup.bash && "
           f"source {ws}/install/setup.bash && {command}")
    return ExecuteProcess(
        cmd=['ssh', '-tt', host, f"bash -lc '{cmd}'"], name=name, output='screen')


def launch_setup(context):
    def v(n):
        return LaunchConfiguration(n).perform(context)

    actions = []
    ws = v('remote_ws')

    # ---------------- URDF (robot_state_publisher) ----------------
    if v('use_description') == 'true' and v('description_host'):
        actions.append(remote(
            v('description_host'), ws, 'ros2 launch amr_description display.launch.py rviz:=false',
            'description_remote'))
    elif v('use_description') == 'true':
        desc_share = get_package_share_directory('amr_description')
        actions.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc_share, 'launch', 'display.launch.py')),
            launch_arguments={'rviz': 'false'}.items())]))

    # ---------------- ZED 2i ----------------
    if v('use_zed') == 'true':
        override = v('zed_override')
        if not override:
            override = os.path.join(get_package_share_directory(
                'amr_perception'), 'config', 'zed2i_override.yaml')
        zed_args = (f"camera_model:=zed2i camera_name:=zed2i "
                    f"publish_tf:={v('publish_tf')} publish_map_tf:=false")
        zed_launch_args = {'camera_model': 'zed2i', 'camera_name': 'zed2i',
                           'publish_tf': v('publish_tf'), 'publish_map_tf': 'false'}
        if os.path.isfile(override):
            zed_args += f" ros_params_override_path:={override}"
            zed_launch_args['ros_params_override_path'] = override
        if v('zed_host'):
            actions.append(remote(
                v('zed_host'), ws, f'ros2 launch zed_wrapper zed_camera.launch.py {zed_args}',
                'zed_remote'))
        else:
            zed_share = get_package_share_directory('zed_wrapper')
            actions.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    zed_share, 'launch', 'zed_camera.launch.py')),
                launch_arguments=zed_launch_args.items())]))

    # ---------------- VLP-16 ----------------
    if v('use_lidar') == 'true':
        if v('lidar_host'):
            actions.append(remote(
                v('lidar_host'), ws,
                'ros2 launch amr_perception vlp16.launch.py publish_static_tf:=false',
                'velodyne_remote'))
        else:
            vlp_share = get_package_share_directory('amr_perception')
            actions.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    vlp_share, 'launch', 'vlp16.launch.py')),
                launch_arguments={'publish_static_tf': 'false'}.items())]))
        if v('use_description') != 'true' and v('publish_lidar_tf') == 'true':
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                name='zed_to_velodyne_tf',
                arguments=['--x', v('lidar_x'), '--y', v('lidar_y'), '--z', v('lidar_z'),
                           '--roll', v('lidar_roll'), '--pitch', v('lidar_pitch'),
                           '--yaw', v('lidar_yaw'),
                           '--frame-id', 'zed2i_camera_link', '--child-frame-id', 'velodyne']))

    # ---------------- RViz ----------------
    if v('rviz') == 'true':
        cfg = v('rviz_config')
        if not cfg:
            cfg = os.path.join(get_package_share_directory(
                'amr_perception'), 'rviz', 'sensors_view.rviz')
            if not os.path.isfile(cfg):
                cfg = ''
        actions.append(Node(package='rviz2', executable='rviz2', name='sensors_rviz2',
                            arguments=['-d', cfg] if cfg else [], output='screen'))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_zed', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_description', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='Empty = amr_perception/rviz/sensors_view.rviz'),
        DeclareLaunchArgument('publish_tf', default_value='false'),
        DeclareLaunchArgument('zed_override', default_value='',
                              description='Empty = amr_perception/config/zed2i_override.yaml'),
        DeclareLaunchArgument('zed_host', default_value='',
                              description='Jetson A (ZED 2i). '
                                          'Empty = run the ZED on this machine (normal case).'),
        DeclareLaunchArgument('description_host', default_value='devel-ds@192.168.1.101',
                              description='Jetson B: runs the URDF (robot_state_publisher) '
                                          'over SSH. '
                                          'Empty = run it on this machine.'),
        DeclareLaunchArgument('lidar_host', default_value='devel-ds@192.168.1.101',
                              description='Jetson B: wired to the VLP-16, runs its driver '
                                          'over SSH. '
                                          'Empty = run it on this machine.'),
        DeclareLaunchArgument('remote_ws', default_value='~/Workspaces/amr_tec_1_ws',
                              description='ROS 2 workspace path on the remote Jetson '
                                          '(B by default).'),
        DeclareLaunchArgument('publish_lidar_tf', default_value='true'),
        DeclareLaunchArgument('lidar_x', default_value='-0.09'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.0447'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
