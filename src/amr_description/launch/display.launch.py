"""View the robot model in RViz (no simulation). variant:=proxy|cad"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('amr_description')
    desc = ParameterValue(Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'amr.urdf.xacro']),
                                   ' variant:=', LaunchConfiguration('variant'), ' sim:=false']), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('variant', default_value='cad', description='proxy | cad'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'amr.rviz'])]),
    ])
