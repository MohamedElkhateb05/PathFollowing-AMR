"""Shared launch helpers: robot description, geometry-derived parameters, autonomy nodes."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def geometry(variant):
    path = os.path.join(get_package_share_directory('amr_description'), 'config', f'geometry_{variant}.yaml')
    return path, yaml.safe_load(open(path))


def robot_description(variant, sim):
    import xacro
    f = os.path.join(get_package_share_directory('amr_description'), 'urdf', 'amr.urdf.xacro')
    return xacro.process_file(f, mappings={'variant': variant, 'sim': 'true' if sim else 'false'}).toxml()


def autonomy_nodes(variant, sim, num_lanes, start_lane, extra_behavior=None, output_enabled=True,
                   auto_start=True, encoder_sigma=0.0, seed=0):
    _, g = geometry(variant)
    cfg = os.path.join(get_package_share_directory('amr_bringup'), 'config', 'autonomy.yaml')
    common = {'use_sim_time': sim}
    beh = {'num_lanes': num_lanes, 'start_lane': start_lane, 'nose_x': g['footprint']['x_max'],
           'sensor_x': g['ultrasonic']['left']['x'], 'auto_start': auto_start}
    beh.update(extra_behavior or {})
    return [
        Node(package='amr_autonomy', executable='base_driver', name='base_driver', output='screen',
             parameters=[cfg, common, {'wheel_radius': g['wheel_radius'], 'wheel_separation': g['wheel_separation'],
                                       'encoder_sigma': encoder_sigma, 'noise_seed': seed, 'output_enabled': output_enabled}]),
        Node(package='amr_autonomy', executable='lane_detector', name='lane_detector', output='screen',
             parameters=[cfg, common, {'lane_width': beh.get('lane_width', 0.40), 'principal_point_shift': -0.5 if sim else 0.0, 'roi_x_near': g['camera']['roi_x_near'], 'roi_x_far': g['camera']['roi_x_far']}]),
        Node(package='amr_autonomy', executable='obstacle_detector', name='obstacle_detector', output='screen',
             parameters=[cfg, common, {'min_range': g['ultrasonic']['min_range']}]),
        Node(package='amr_autonomy', executable='behavior', name='behavior', output='screen',
             parameters=[cfg, common, beh]),
    ]
