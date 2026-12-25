"""Stage 2 Calibration: undistorted camera_node + interactive ground-plane & dark-lane calibrator."""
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
        DeclareLaunchArgument('lane_width', default_value='0.40', description='Lane width in metres (0.40 or 0.60)'),
        DeclareLaunchArgument('tape_width', default_value='0.019', description='Black electrical tape width [m]'),
        DeclareLaunchArgument('cal_x_near', default_value='0.35', description='Near calibration marks ahead of axle [m]'),
        DeclareLaunchArgument('cal_x_far', default_value='0.95', description='Far calibration marks ahead of axle [m]'),
        DeclareLaunchArgument('roi_x_near', default_value='0.30', description='IPM near ground bound [m]'),
        DeclareLaunchArgument('roi_x_far', default_value='1.20', description='IPM far ground bound [m]'),
        DeclareLaunchArgument('load_existing', default_value='false',
                              description='Load saved camera_extrinsics.yaml immediately to tune dark-lane thresholds manually'),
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
                'undistort': True,
                'publish_extrinsic_tf': False,
                'synthetic_lane_width_m': ParameterValue(LaunchConfiguration('lane_width'), value_type=float),
                'synthetic_lateral_offset_m': 0.0,
                'synthetic_heading_deg': 0.0,
                'synthetic_animate': False,
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='lane_calibrator_node',
            name='lane_calibrator_node',
            output='screen',
            parameters=[{
                'lane_width': ParameterValue(LaunchConfiguration('lane_width'), value_type=float),
                'tape_width': ParameterValue(LaunchConfiguration('tape_width'), value_type=float),
                'cal_x_near': ParameterValue(LaunchConfiguration('cal_x_near'), value_type=float),
                'cal_x_far': ParameterValue(LaunchConfiguration('cal_x_far'), value_type=float),
                'roi_x_near': ParameterValue(LaunchConfiguration('roi_x_near'), value_type=float),
                'roi_x_far': ParameterValue(LaunchConfiguration('roi_x_far'), value_type=float),
                'load_existing': ParameterValue(LaunchConfiguration('load_existing'), value_type=bool),
                'show_gui': ParameterValue(LaunchConfiguration('show_gui'), value_type=bool),
                'output_file': LaunchConfiguration('output_file'),
            }],
        ),
    ])
