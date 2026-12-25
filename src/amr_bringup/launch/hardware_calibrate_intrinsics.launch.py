"""Stage 1 Calibration: raw camera_node (undistort:=false) + checkerboard intrinsic_calibrator_node."""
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
        DeclareLaunchArgument('source_type', default_value='device'),
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('device_path', default_value=''),
        DeclareLaunchArgument('source_path', default_value=''),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='20.0'),
        DeclareLaunchArgument('flip_code', default_value='-99'),
        DeclareLaunchArgument('board_cols', default_value='9', description='Checkerboard inner corner columns'),
        DeclareLaunchArgument('board_rows', default_value='6', description='Checkerboard inner corner rows'),
        DeclareLaunchArgument('square_size_m', default_value='0.025', description='Printed square edge length [m]'),
        DeclareLaunchArgument('min_samples', default_value='15'),
        DeclareLaunchArgument('auto_capture', default_value='false'),
        DeclareLaunchArgument('show_gui', default_value='true'),
        DeclareLaunchArgument('output_file', default_value=''),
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
                'undistort': False,
                'publish_extrinsic_tf': False,
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='intrinsic_calibrator_node',
            name='intrinsic_calibrator_node',
            output='screen',
            parameters=[{
                'board_cols': ParameterValue(LaunchConfiguration('board_cols'), value_type=int),
                'board_rows': ParameterValue(LaunchConfiguration('board_rows'), value_type=int),
                'square_size_m': ParameterValue(LaunchConfiguration('square_size_m'), value_type=float),
                'min_samples': ParameterValue(LaunchConfiguration('min_samples'), value_type=int),
                'auto_capture': ParameterValue(LaunchConfiguration('auto_capture'), value_type=bool),
                'show_gui': ParameterValue(LaunchConfiguration('show_gui'), value_type=bool),
                'output_file': LaunchConfiguration('output_file'),
            }],
        ),
    ])
