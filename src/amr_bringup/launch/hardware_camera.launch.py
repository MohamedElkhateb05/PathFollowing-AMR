"""Launch only the hardware camera_node (publishes /camera/image_raw, /camera/camera_info, TF)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('amr_bringup'), 'config', 'hardware', 'camera_params.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument('source_type', default_value='device', description='device | video | image | synthetic'),
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('device_path', default_value=''),
        DeclareLaunchArgument('source_path', default_value=''),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='30.0'),
        DeclareLaunchArgument('flip_code', default_value='-99'),
        DeclareLaunchArgument('undistort', default_value='true'),
        DeclareLaunchArgument('publish_extrinsic_tf', default_value='true'),
        Node(
            package='amr_autonomy',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[cfg, {
                'source_type': LaunchConfiguration('source_type'),
                'device_index': ParameterValue(LaunchConfiguration('device_index'), value_type=int),
                'device_path': LaunchConfiguration('device_path'),
                'source_path': LaunchConfiguration('source_path'),
                'width': ParameterValue(LaunchConfiguration('width'), value_type=int),
                'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
                'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
                'flip_code': ParameterValue(LaunchConfiguration('flip_code'), value_type=int),
                'undistort': ParameterValue(LaunchConfiguration('undistort'), value_type=bool),
                'publish_extrinsic_tf': ParameterValue(LaunchConfiguration('publish_extrinsic_tf'), value_type=bool),
            }],
        ),
    ])
