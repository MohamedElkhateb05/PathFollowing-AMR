"""Grading demo: one command opens the simulation and every inspection tool.

ros2 launch amr_bringup demo.launch.py task:=2
ros2 launch amr_bringup demo.launch.py task:=1 vision_demo:=true

Opens Gazebo GUI + RViz (robot, TF frames, sonar cones, odometry trail, planned lane-change path,
obstacle memory, lane debug image), rqt_graph, the raw camera image and the processed lane image.
Watch decisions live in another terminal:  ros2 topic echo /behavior/events
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARGS = {'task': '2', 'lane_width': '0.60', 'vision_demo': 'false', 'seed': '1',
        'obstacle_1_x': 'default', 'obstacle_2_x': 'default', 'extra_obstacles': '',
        'fault_stale_channel': '', 'fault_stale_after_x': '1e9'}


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('amr_bringup'), 'launch',
                                                   'sim.launch.py')),
        launch_arguments={**{k: LaunchConfiguration(k) for k in ARGS}, 'gui': 'true', 'rviz': 'true'}.items())
    tools = [
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_graph', 'rqt_graph', '--ros-args', '-p', 'use_sim_time:=true'],
                       output='log'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/camera/image_raw'], output='log'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/lane/debug_image'], output='log'),
    ]
    # The robot holds in WAIT_READY until it has 10 consecutive camera fixes, so the viewers'
    # start-up load cannot make it move early.
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [sim] + tools)
