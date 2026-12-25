"""Run calibrated camera_node + lane_centering_node to capture the two dark lanes and guide robot centering."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('amr_bringup')
    cam_cfg = os.path.join(bringup_share, 'config', 'hardware', 'camera_params.yaml')
    lane_cfg = os.path.join(bringup_share, 'config', 'hardware', 'lane_centering_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('source_type', default_value='device', description='device | video | image | synthetic'),
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('device_path', default_value=''),
        DeclareLaunchArgument('source_path', default_value=''),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='20.0'),
        DeclareLaunchArgument('flip_code', default_value='-99'),
        DeclareLaunchArgument('lane_width', default_value='0.40'),
        DeclareLaunchArgument('show_gui', default_value='true'),
        DeclareLaunchArgument('synthetic_animate', default_value='true'),
        DeclareLaunchArgument('synthetic_lateral_offset_m', default_value='0.05'),
        DeclareLaunchArgument('synthetic_heading_deg', default_value='4.0'),
        DeclareLaunchArgument('synthetic_two_lane', default_value='false'),
        Node(
            package='amr_autonomy',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[cam_cfg, {
                'source_type': LaunchConfiguration('source_type'),
                'device_index': ParameterValue(LaunchConfiguration('device_index'), value_type=int),
                'device_path': LaunchConfiguration('device_path'),
                'source_path': LaunchConfiguration('source_path'),
                'width': ParameterValue(LaunchConfiguration('width'), value_type=int),
                'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
                'fps': ParameterValue(LaunchConfiguration('fps'), value_type=float),
                'flip_code': ParameterValue(LaunchConfiguration('flip_code'), value_type=int),
                'undistort': True,
                'publish_extrinsic_tf': True,
                'synthetic_lane_width_m': ParameterValue(LaunchConfiguration('lane_width'), value_type=float),
                'synthetic_animate': ParameterValue(LaunchConfiguration('synthetic_animate'), value_type=bool),
                'synthetic_lateral_offset_m': ParameterValue(LaunchConfiguration('synthetic_lateral_offset_m'), value_type=float),
                'synthetic_heading_deg': ParameterValue(LaunchConfiguration('synthetic_heading_deg'), value_type=float),
                'synthetic_two_lane': ParameterValue(LaunchConfiguration('synthetic_two_lane'), value_type=bool),
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='lane_centering_node',
            name='lane_centering_node',
            output='screen',
            parameters=[lane_cfg, {
                'lane_width': ParameterValue(LaunchConfiguration('lane_width'), value_type=float),
                'show_gui': ParameterValue(LaunchConfiguration('show_gui'), value_type=bool),
            }],
        ),
    ])
