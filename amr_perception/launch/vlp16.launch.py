# VLP-16:  ros2 launch amr_perception vlp16.launch.py
# Static TF zed2i_camera_link -> velodyne (set lidar_* to your measurements: x fwd, y left, z up, m/rad)
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_perception')
    calibration = os.path.join(
        get_package_share_directory('velodyne_pointcloud'), 'params', 'VLP16db.yaml')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('publish_static_tf', default_value='true'),
        DeclareLaunchArgument('parent_frame', default_value='zed2i_camera_link'),
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_pitch', default_value='0.0'),
        DeclareLaunchArgument('lidar_roll', default_value='0.0'),
    ]
    driver = Node(package='velodyne_driver', executable='velodyne_driver_node',
                  name='velodyne_driver_node', output='screen',
                  parameters=[os.path.join(share, 'config', 'velodyne_driver.yaml')])
    pointcloud = Node(package='velodyne_pointcloud', executable='velodyne_transform_node',
                      name='velodyne_transform_node', output='screen',
                      parameters=[os.path.join(share, 'config', 'velodyne_pointcloud.yaml'),
                                  {'calibration': calibration}])
    static_tf = Node(condition=IfCondition(lc('publish_static_tf')),
                     package='tf2_ros', executable='static_transform_publisher',
                     name='zed_to_velodyne_tf',
                     arguments=['--x', lc('lidar_x'), '--y', lc('lidar_y'), '--z', lc('lidar_z'),
                                '--yaw', lc('lidar_yaw'), '--pitch', lc('lidar_pitch'),
                                '--roll', lc('lidar_roll'),
                                '--frame-id', lc('parent_frame'), '--child-frame-id', 'velodyne'])
    return LaunchDescription(args + [driver, pointcloud, static_tf])