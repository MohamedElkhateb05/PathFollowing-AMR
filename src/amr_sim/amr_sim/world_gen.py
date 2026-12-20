"""Generate the Task 1 / Task 2 Gazebo worlds and a matching scene.json.

scene.json is SIM TRUTH: it is read only by the ultrasonic simulator and the evaluator.
Lane i (0 = rightmost) has centre y_i = (i - (n-1)/2) * lane_width; tape line j sits at
y = (j - n/2) * lane_width (j = 0 and j = n are outer edges, the rest are dividers).
"""
import argparse
import json
import os

import yaml

TASKS = {
    # task: lanes, start lane index, default obstacles (lane index, x of centre)
    1: dict(lanes=1, start_lane=0, obstacles=[]),
    2: dict(lanes=2, start_lane=0, obstacles=[('obstacle_1', 0, 4.0), ('obstacle_2', 1, 8.0)]),
}


def lane_center(i, n, w):
    return (i - (n - 1) / 2.0) * w


def build_scene(task, geometry, lane_width=0.40, tape_width=0.019, length=10.0,
                obstacle_size=(0.30, 0.30, 0.30), overrides=None, extra=None):
    """overrides: {'obstacle_1': x | None}; extra: list of (name, lane, x)."""
    t = TASKS[task]
    n = t['lanes']
    obstacles = []
    for name, lane, x in t['obstacles']:
        if overrides and name in overrides:
            x = overrides[name]
        if x is None:
            continue
        obstacles.append((name, lane, x))
    obstacles += list(extra or [])
    sx, sy, sz = obstacle_size
    nose = geometry['footprint']['x_max']
    return {
        'task': task, 'length': length, 'lane_width': lane_width, 'tape_width': tape_width,
        'lanes': [{'index': i, 'name': ('right' if i == 0 else 'left') if n == 2 else 'single',
                   'center_y': lane_center(i, n, lane_width)} for i in range(n)],
        'tapes': [{'y': (j - n / 2.0) * lane_width, 'kind': 'outer' if j in (0, n) else 'divider',
                   'name': ('outer_right' if j == 0 else 'outer_left' if j == n else f'divider_{j}')}
                  for j in range(n + 1)],
        'obstacles': [{'name': nm, 'lane': ln, 'x': float(x), 'y': lane_center(ln, n, lane_width),
                       'size': [sx, sy, sz], 'yaw': 0.0} for nm, ln, x in obstacles],
        # base_footprint start pose: nose on the start line, centred in the start lane
        'start': {'x': -nose, 'y': lane_center(t['start_lane'], n, lane_width), 'yaw': 0.0},
        'start_lane': t['start_lane'],
        'geometry': geometry,
    }


def _box(name, x, y, z, sx, sy, sz, rgb, collide):
    col = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
           if collide else '')
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="l">'
            f'<visual name="v"><cast_shadows>false</cast_shadows><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse><specular>0 0 0 1</specular></material>'
            f'</visual>{col}</link></model>\n')


def world_sdf(scene, world_name='amr_world'):
    L, tw = scene['length'], scene['tape_width']
    models = []
    for tp in scene['tapes']:
        models.append(_box(f"tape_{tp['name']}", L / 2, tp['y'], 0.0003, L, tw, 0.0006, '0.02 0.02 0.02', False))
    span = [t['y'] for t in scene['tapes']]
    w = max(span) - min(span) + 0.3
    yc = (max(span) + min(span)) / 2
    # start (green) / finish (red) markers: thin, bright -> rejected by the black-tape threshold
    models.append(_box('start_line', 0.0, yc, 0.0002, 0.01, w, 0.0004, '0.1 0.7 0.2', False))
    models.append(_box('finish_line', L, yc, 0.0002, 0.01, w, 0.0004, '0.85 0.1 0.1', False))
    for ob in scene['obstacles']:
        sx, sy, sz = ob['size']
        models.append(_box(ob['name'], ob['x'], ob['y'], sz / 2, sx, sy, sz, '0.62 0.46 0.30', True))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
<world name="{world_name}">
  <physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background><shadows>false</shadows><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -0.9</direction></light>
  <model name="floor"><static>true</static><link name="l">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 10</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
    <visual name="v"><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>40 10</size></plane></geometry>
      <material><ambient>0.72 0.72 0.70 1</ambient><diffuse>0.72 0.72 0.70 1</diffuse><specular>0 0 0 1</specular></material></visual>
  </link><pose>{L / 2} 0 0 0 0 0</pose></model>
{''.join(models)}</world>
</sdf>
"""


def generate(task, out_dir, geometry_file, **kw):
    geometry = yaml.safe_load(open(geometry_file))
    scene = build_scene(task, geometry, **kw)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'world.sdf'), 'w') as f:
        f.write(world_sdf(scene))
    with open(os.path.join(out_dir, 'scene.json'), 'w') as f:
        json.dump(scene, f, indent=1)
    return scene


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', type=int, default=2)
    ap.add_argument('--out', required=True)
    ap.add_argument('--geometry', required=True)
    a = ap.parse_args()
    generate(a.task, a.out, a.geometry)


if __name__ == '__main__':
    main()
