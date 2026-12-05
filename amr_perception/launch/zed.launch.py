# ZED 2i alone, with the AMR Tec 1 settings (runs on Jetson A, where the camera is plugged in).
#   ros2 launch amr_perception zed.launch.py
#   ros2 launch amr_perception zed.launch.py publish_tf:=true  # odometry TF (odom -> camera)
#   ros2 launch amr_perception zed.launch.py zed_override:=/path/other.yaml
#
# Uses the stock Stereolabs zed_wrapper (zed_camera.launch.py) and applies our values from
# amr_perception/config/zed2i_override.yaml on top of its defaults.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    def v(n):
        return LaunchConfiguration(n).perform(context)

    override = v('zed_override') or os.path.join(
        get_package_share_directory('amr_perception'), 'config', 'zed2i_override.yaml')
    args = {'camera_model': 'zed2i', 'camera_name': 'zed2i',
            'publish_tf': v('publish_tf'), 'publish_map_tf': 'false'}
    if os.path.isfile(override):
        args['ros_params_override_path'] = override
    zed_launch = os.path.join(get_package_share_directory(
        'zed_wrapper'), 'launch', 'zed_camera.launch.py')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(zed_launch),
                                     launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('publish_tf', default_value='false',
                              description='true = ZED publishes odom -> zed2i_camera_link '
                                          '(keep false with the URDF)'),
        DeclareLaunchArgument('zed_override', default_value='',
                              description='Empty = amr_perception/config/zed2i_override.yaml'),
        OpaqueFunction(function=launch_setup),
    ])
