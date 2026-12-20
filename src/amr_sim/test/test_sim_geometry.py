import math

from amr_sim.evaluator import score
from amr_sim.geom import box, cone_range, distance, intersects, rect
from amr_sim.world_gen import build_scene

GEO = {'wheel_radius': 0.0321, 'wheel_width': 0.026, 'wheel_separation': 0.2,
       'footprint': {'x_min': -0.09, 'x_max': 0.21, 'half_width': 0.113}}


def test_cone_hits_box_ahead_and_misses_adjacent_lane():
    ob = box({'x': 1.0, 'y': 0.0, 'size': [0.3, 0.3, 0.3]})
    r = cone_range(0.0, 0.06, 0.0, 0.42, [ob])
    assert abs(r - 0.85) < 1e-6
    adj = box({'x': 1.0, 'y': 0.4, 'size': [0.3, 0.3, 0.3]})   # adjacent lane, 1 m ahead
    assert math.isinf(cone_range(0.0, -0.06, 0.0, 0.42, [adj]))   # far-side channel cannot see it


def test_polygon_helpers():
    a, b = rect(0, 0, 0, -1, 1, 1), rect(3, 0, 0, -1, 1, 1)
    assert not intersects(a, b) and abs(distance(a, b) - 1.0) < 1e-9
    assert intersects(a, rect(1.5, 0, 0.3, -1, 1, 1))


def test_scene_layout_and_overrides():
    s = build_scene(2, GEO, overrides={'obstacle_2': None, 'obstacle_1': 5.0})
    assert [t['y'] for t in s['tapes']] == [-0.4, 0.0, 0.4]
    assert [o['x'] for o in s['obstacles']] == [5.0] and s['start']['y'] == -0.2


def test_score_counts_outer_contact():
    s = build_scene(1, GEO)
    rows = [dict(t=i * 0.02, x=-0.21 + i * 0.01, y=0.0 if i < 500 else 0.10, yaw=0.0, state='LANE_FOLLOW',
                 r_left=math.inf, r_right=math.inf) for i in range(1100)]
    rows[-1]['state'] = 'FINISHED'
    res = score(s, rows, [], 'finished', 1.2)
    assert res['wheel_tape_contacts']['outer'] == 1 and res['footprint_outer_tape_contact_events'] == 1
