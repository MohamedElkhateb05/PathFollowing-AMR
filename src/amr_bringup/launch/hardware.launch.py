"""Real-robot bring-up (no simulator). Motor output is DISABLED until deliberately enabled:
  ros2 service call /base_driver/enable_output std_srvs/srv/SetBool "{data: true}"
  ros2 service call /behavior/start std_srvs/srv/Trigger
Expected hardware topics (see config/hardware.yaml): /camera/image_raw + /camera/camera_info,
/imu/data, /joint_states (wheel encoders), /ultrasonic/left, /ultrasonic/right;
the driver publishes /wheel_cmd/left|right [rad/s] for the motor controller bridge.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import autonomy_nodes, robot_description  # noqa: E402


def setup(context):
    task = int(LaunchConfiguration('task').perform(context))
    variant = LaunchConfiguration('variant').perform(context)
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  parameters=[{'robot_description': robot_description(variant, False)}])]
    nodes += autonomy_nodes(variant, False, 1 if task == 1 else 2, 0, output_enabled=False, auto_start=False)
    if LaunchConfiguration('camera').perform(context) == 'v4l2':
        nodes.append(Node(package='v4l2_camera', executable='v4l2_camera_node', name='camera',
                          parameters=[{'image_size': [320, 240], 'camera_frame_id': 'camera_optical_frame'}],
                          remappings=[('image_raw', '/camera/image_raw'), ('camera_info', '/camera/camera_info')]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('variant', default_value='cad',
                              description='geometry file to use; replace with measured robot geometry'),
        DeclareLaunchArgument('camera', default_value='none', description='none | v4l2 (needs ros-jazzy-v4l2-camera)'),
        OpaqueFunction(function=setup)])
