"""Complete Raspberry Pi high-level ROS 2 bring-up for the real MCT443s AMR.

Starts the entire high-level autonomy pipeline:
  1. robot_state_publisher  (TF tree from geometry_hardware.yaml)
  2. camera_node            (calibrated undistorted camera stream -> /camera/image_raw, /camera/camera_info)
  3. lane_centering_node    (calibrated IPM dark-tape detector -> /lane/estimate + /lane/centering_status)
  4. esp32_bridge_node      (ONLY when esp_mode:=serial or esp_mode:=mock; for esp_mode:=microros,
                             the ESP32 connects directly via micro-ros-agent!)
  5. base_driver            (/cmd_vel -> /wheel_cmd/{left,right}, /joint_states + /imu/data -> /odom)
  6. obstacle_detector      (/ultrasonic/{left,right} -> /obstacle/evidence)
  7. behavior               (Road-frame EKF + Pure Pursuit path tracker + Task 1 / Task 2 state machine)

SAFETY: Motor output starts DISABLED (`output_enabled:=false`, `auto_start:=false`).
Once sensors are healthy, run `scripts_pi/start_robot.sh` (or call `/base_driver/enable_output`
and `/behavior/start`).
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import geometry, robot_description  # noqa: E402


def setup(context):
    task = int(LaunchConfiguration('task').perform(context))
    variant = LaunchConfiguration('variant').perform(context)
    esp_mode = LaunchConfiguration('esp_mode').perform(context).lower()
    controller_type = LaunchConfiguration('controller_type').perform(context).lower()
    lane_width = float(LaunchConfiguration('lane_width').perform(context))
    finish_arg = LaunchConfiguration('finish_distance').perform(context).lower()
    finish_distance = 10.0 if finish_arg == 'auto' else float(finish_arg)
    start_lane_arg = LaunchConfiguration('start_lane').perform(context).lower()
    cruise_speed = float(LaunchConfiguration('cruise_speed').perform(context))
    source_type = LaunchConfiguration('source_type').perform(context)
    device_index = int(LaunchConfiguration('device_index').perform(context))
    source_path = LaunchConfiguration('source_path').perform(context)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    show_gui = LaunchConfiguration('show_gui').perform(context).lower() == 'true'
    launch_camera = LaunchConfiguration('launch_camera').perform(context).lower() == 'true'
    output_enabled = LaunchConfiguration('output_enabled').perform(context).lower() == 'true'
    auto_start = LaunchConfiguration('auto_start').perform(context).lower() == 'true'
    use_us_arg = LaunchConfiguration('use_ultrasonic').perform(context).lower()
    use_ultrasonic = (task != 1) if use_us_arg == 'auto' else (use_us_arg == 'true')

    _, g = geometry(variant)
    bringup = get_package_share_directory('amr_bringup')
    hw_dir = os.path.join(bringup, 'config', 'hardware')
    cam_cfg = os.path.join(hw_dir, 'camera_params.yaml')
    lane_cfg = os.path.join(hw_dir, 'lane_centering_params.yaml')
    esp_cfg = os.path.join(hw_dir, 'esp32_params.yaml')
    aut_cfg = os.path.join(hw_dir, 'autonomy_hardware.yaml')

    num_lanes = 1 if task == 1 else 2
    # Task 1: single lane (0); Task 2: right lane (0) -> left lane (1) -> right lane (0)
    start_lane = 0 if start_lane_arg == 'auto' else int(start_lane_arg)

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description(variant, False), 'use_sim_time': False}],
        ),
        Node(
            package='amr_autonomy',
            executable='lane_centering_node',
            name='lane_centering_node',
            output='screen',
            parameters=[lane_cfg, {
                'lane_width': lane_width,
                'sensor_x': g['ultrasonic']['left']['x'],
                'prefer_tf': False,
                'show_gui': show_gui,
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='base_driver',
            name='base_driver',
            output='screen',
            parameters=[aut_cfg, {
                'use_sim_time': False,
                'wheel_radius': g['wheel_radius'],
                'wheel_separation': g['wheel_separation'],
                'output_enabled': output_enabled,
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='obstacle_detector',
            name='obstacle_detector',
            output='screen',
            parameters=[aut_cfg, {
                'use_sim_time': False,
                'min_range': g['ultrasonic']['min_range'],
            }],
        ),
        Node(
            package='amr_autonomy',
            executable='behavior',
            name='behavior',
            output='screen',
            parameters=[aut_cfg, {
                'use_sim_time': False,
                'num_lanes': num_lanes,
                'start_lane': start_lane,
                'lane_width': lane_width,
                'finish_distance': finish_distance,
                'cruise_speed': cruise_speed,
                'controller_type': controller_type,
                'use_ultrasonic': use_ultrasonic,
                'nose_x': g['footprint']['x_max'],
                'sensor_x': g['ultrasonic']['left']['x'],
                'auto_start': auto_start,
            }],
        ),
    ]

    if launch_camera:
        nodes.insert(
            1,
            Node(
                package='amr_autonomy',
                executable='camera_node',
                name='camera_node',
                output='screen',
                parameters=[cam_cfg, {
                    'source_type': source_type,
                    'device_index': device_index,
                    'source_path': source_path,
                    'undistort': True,
                    # robot_state_publisher owns URDF TF; lane_centering_node loads camera_extrinsics.yaml directly
                    'publish_extrinsic_tf': False,
                    'synthetic_lane_width_m': lane_width,
                    'synthetic_two_lane': (task == 2),
                    'synthetic_lateral_offset_m': 0.0,
                    'synthetic_heading_deg': 0.0,
                    'synthetic_animate': False,
                }],
            ),
        )

    if esp_mode in ('serial', 'mock'):
        nodes.append(
            Node(
                package='amr_autonomy',
                executable='esp32_bridge_node',
                name='esp32_bridge_node',
                output='screen',
                parameters=[esp_cfg, {
                    'serial_port': serial_port,
                    'mock_esp32': (esp_mode == 'mock'),
                    'mock_wheel_radius': g['wheel_radius'],
                    'mock_wheel_separation': g['wheel_separation'],
                }],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', description='1 = lane following, 2 = obstacle avoidance'),
        DeclareLaunchArgument('variant', default_value='hardware', description='hardware | proxy | cad'),
        DeclareLaunchArgument('esp_mode', default_value='microros',
                              description='microros (use micro-ros-agent) | serial (esp32_bridge_node) | mock'),
        DeclareLaunchArgument('controller_type', default_value='pure_pursuit',
                              description='pure_pursuit | stanley'),
        DeclareLaunchArgument('lane_width', default_value='0.40', description='Lane width in metres (0.40 brief)'),
        DeclareLaunchArgument('start_lane', default_value='auto',
                              description='auto (0=right for task 1 & task 2) | 0 (right) | 1 (left)'),
        DeclareLaunchArgument('finish_distance', default_value='10.0',
                              description='Track length [m] (default 10.0)'),
        DeclareLaunchArgument('cruise_speed', default_value='0.35', description='Forward cruise speed [m/s]'),
        DeclareLaunchArgument('source_type', default_value='device', description='device | video | synthetic'),
        DeclareLaunchArgument('device_index', default_value='0'),
        DeclareLaunchArgument('source_path', default_value=''),
        DeclareLaunchArgument('serial_port', default_value='auto', description='Serial port for esp_mode:=serial'),
        DeclareLaunchArgument('launch_camera', default_value='true',
                              description='Set false on laptop when camera_node runs remotely on Raspberry Pi'),
        DeclareLaunchArgument('show_gui', default_value='false', description='Open OpenCV debug window (false on headless Pi)'),
        DeclareLaunchArgument('output_enabled', default_value='false', description='Keep false until ready to drive'),
        DeclareLaunchArgument('auto_start', default_value='false', description='Keep false until ready to drive'),
        DeclareLaunchArgument('use_ultrasonic', default_value='auto',
                              description='auto (false in task 1, true in task 2) | true | false'),
        OpaqueFunction(function=setup),
    ])
