"""Simulated task run.

ros2 launch amr_bringup sim.launch.py task:=2 gui:=true rviz:=true
ros2 launch amr_bringup sim.launch.py task:=1 gui:=false evaluate:=true run_dir:=/path
Obstacles: obstacle_1_x:=5.0 | obstacle_2_x:=none | extra_obstacles:="left@3.6,right@6.0"
Faults:    fault_stale_channel:=left fault_stale_after_x:=2.0
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import autonomy_nodes, geometry, robot_description  # noqa: E402

ARGS = {
    'task': ('2', '1 = lane following, 2 = obstacle avoidance'),
    'lane_width': ('0.40', 'lane centre spacing in metres, use 0.56 for wide CAD demo'),
    'record_video': ('false', 'capture debug camera with evaluation'),
    'encoder_sigma': ('0.02', 'relative wheel increment standard deviation'),
    'vision_demo': ('false', 'Task 1 start facing left and seek both lines'),
    'variant': ('cad', 'cad (team SolidWorks robot, default; 0.40 m wide) | proxy (width-compliant stand-in)'),
    'gui': ('false', 'Gazebo GUI'),
    'rviz': ('false', 'RViz'),
    'evaluate': ('false', 'run the truth-based evaluator; shuts down when the run ends'),
    'run_dir': ('', 'output dir for world/scene/evaluation (default /tmp/amr_sim/task<N>)'),
    'label': ('', 'free-text run label stored in result.json'),
    'obstacle_1_x': ('default', 'x [m] of obstacle 1 centre, or none'),
    'obstacle_2_x': ('default', 'x [m] of obstacle 2 centre, or none'),
    'obstacle_size': ('0.30', 'cube edge [m] (or sx,sy,sz)'),
    'extra_obstacles': ('', 'comma list lane@x, e.g. left@3.6'),
    'tape_width': ('0.019', 'black tape width [m]'),
    'cruise_speed': ('0.45', 'm/s'),
    'fault_stale_channel': ('', 'left|right|both: ultrasonic channel goes silent'),
    'fault_stale_after_x': ('1e9', 'world x [m] at which the fault starts'),
    'seed': ('0', 'ultrasonic noise seed'),
    'autonomy': ('true', 'false = driver/perception only (manual /cmd_vel), no behaviour node'),
    'timeout': ('90.0', 'evaluator timeout [s sim time]'),
}


def setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    task = int(a['task'])
    gpath, g = geometry(a['variant'])
    run_dir = a['run_dir'] or f'/tmp/amr_sim/task{task}'
    sys.path.insert(0, os.path.join(get_package_share_directory('amr_sim'), '..', '..', 'lib'))
    from amr_sim.world_gen import generate
    ov = {}
    for n in ('obstacle_1', 'obstacle_2'):
        v = a[f'{n}_x']
        if v != 'default':
            ov[n] = None if v.lower() == 'none' else float(v)
    size = [float(s) for s in a['obstacle_size'].split(',')]
    size = size * 3 if len(size) == 1 else size
    extra = []
    for i, item in enumerate(filter(None, a['extra_obstacles'].split(','))):
        lane, x = item.split('@')
        extra.append((f'extra_{i}', {'right': 0, 'left': 1}[lane] if task == 2 else 0, float(x)))
    width = float(a['lane_width'])
    if not 0.3 <= width <= 0.8:
        raise ValueError('lane_width must be between 0.30 and 0.80 m')
    scene = generate(task, run_dir, gpath, overrides=ov, extra=extra, obstacle_size=tuple(size),
                     tape_width=float(a['tape_width']), lane_width=width)
    world = os.path.join(run_dir, 'world.sdf')
    st = scene['start']
    demo = a['vision_demo'] == 'true'
    if demo:
        if task != 1:
            raise ValueError('vision_demo requires Task 1')
        st['yaw'] = 1.57079632679
    import json
    scene.update(seed=int(a['seed']), encoder_sigma=float(a['encoder_sigma']), vision_demo=demo)
    with open(os.path.join(run_dir, 'scene.json'), 'w') as stream:
        json.dump(scene, stream, indent=2)
    gui = a['gui'] == 'true'
    gz_cmd = ['gz', 'sim', '-r', world] if gui else ['gz', 'sim', '-r', '-s', '--headless-rendering', world]
    sim = {'use_sim_time': True}
    desc = robot_description(a['variant'], True)
    nodes = [
        ExecuteProcess(cmd=gz_cmd, output='screen', name='gz_sim'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             parameters=[{'config_file': os.path.join(get_package_share_directory('amr_sim'), 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': desc}, sim]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'amr', '-x', str(st['x']), '-y', str(st['y']),
                        '-z', '0.002', '-Y', str(st['yaw'])]),
        Node(package='amr_sim', executable='ultrasonic_sim', name='ultrasonic_sim', output='screen',
             parameters=[sim, {'scene_file': os.path.join(run_dir, 'scene.json'), 'geometry_file': gpath,
                               'fault_stale_channel': a['fault_stale_channel'],
                               'fault_stale_after_x': float(a['fault_stale_after_x']), 'seed': int(a['seed'])}]),
    ]
    auto = autonomy_nodes(a['variant'], True, len(scene['lanes']), scene['start_lane'],
                          {'search': demo, 'cruise_speed': float(a['cruise_speed']), 'lane_width': width},
                          encoder_sigma=scene['encoder_sigma'], seed=scene['seed'])
    nodes += auto if a['autonomy'] == 'true' else auto[:3]
    if a['rviz'] == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[sim], arguments=[
            '-d', os.path.join(get_package_share_directory('amr_description'), 'rviz', 'amr.rviz')]))
    if a['evaluate'] == 'true':
        ev = Node(package='amr_sim', executable='evaluator', name='evaluator', output='screen',
                  parameters=[sim, {'scene_file': os.path.join(run_dir, 'scene.json'), 'run_dir': run_dir,
                                    'label': a['label'] or f"task{task} {a['variant']}",
                                    'record_video': a['record_video'] == 'true', 'timeout': float(a['timeout'])}])
        nodes += [ev, RegisterEventHandler(OnProcessExit(target_action=ev, on_exit=[EmitEvent(event=Shutdown())]))]
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v[0], description=v[1])
                              for k, v in ARGS.items()] + [OpaqueFunction(function=setup)])
