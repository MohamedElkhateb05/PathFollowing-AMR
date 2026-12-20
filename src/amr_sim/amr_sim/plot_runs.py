"""Top-down plots of evaluated runs.

plot_runs --task1 RUN [RUN..] --task2 RUN [RUN..] --out evidence/topdown.png
Writes <out> (equal x/y scale, one panel per task) and <out>_lateral.png (same data,
lateral axis exaggerated and labelled as such). Traces:
  simulator truth (solid)  - Gazebo pose of base_footprint, scoring only
  odometric (dotted)       - on-board wheel+IMU odometry composed with the start pose
  planned (dashed)         - behaviour reference y_ref(x) in the road frame
Markers: ▲ LANE_CHANGE_START (truth nose x), × first ultrasonic range < detect range.
"""
import argparse
import csv
import json
import math
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

from amr_sim.geom import rect  # noqa: E402

C_TRUTH, C_ODOM, C_PLAN = '#257de0', '#f47230', '#00b894'
INK, INK2 = '#191919', '#666666'


def load(run):
    rows = list(csv.DictReader(open(os.path.join(run, 'trace.csv'))))
    res = json.load(open(os.path.join(run, 'result.json')))
    res['_run'] = run
    f = lambda k: [float(r[k]) for r in rows]  # noqa: E731
    return (json.load(open(os.path.join(run, 'scene.json'))), res,
            {k: f(k) for k in ('t', 'x', 'y', 'yaw', 'ox', 'oy', 'oyaw', 'ref_x', 'ref_y')})


def draw_scene(ax, scene):
    L, tw = scene['length'], scene['tape_width']
    for tp in scene['tapes']:
        ax.add_patch(Rectangle((0, tp['y'] - tw / 2), L, tw, color='black', lw=0, zorder=1))
    for ln in scene['lanes']:
        ax.plot([0, L], [ln['center_y']] * 2, color=INK2, lw=0.6, ls=(0, (2, 4)), zorder=1)
        ax.text(0.1, ln['center_y'] + 0.03, f"{ln['name']} lane", ha='left', va='bottom', fontsize=7, color=INK2)
    ys = [t['y'] for t in scene['tapes']]
    for x, name in ((0, 'start'), (L, 'finish')):
        ax.plot([x, x], [min(ys) - 0.08, max(ys) + 0.08], color=INK, lw=1.0, zorder=1)
        ax.text(x, max(ys) + 0.1, name, ha='center', va='bottom', fontsize=7, color=INK)
    for ob in scene['obstacles']:
        sx, sy = ob['size'][:2]
        ax.add_patch(Rectangle((ob['x'] - sx / 2, ob['y'] - sy / 2), sx, sy, fc='#e8d9c8', ec='#8a5a2b', lw=1, zorder=2))
        ax.text(ob['x'], ob['y'], ob['name'].replace('obstacle_', '#'), ha='center', va='center', fontsize=7, color=INK)


def draw_runs(ax, runs):
    for i, (scene, res, d) in enumerate(runs):
        sx, sy, syaw = scene['start']['x'], scene['start']['y'], scene['start']['yaw']
        c, s = math.cos(syaw), math.sin(syaw)
        ox = [sx + c * a - s * b for a, b in zip(d['ox'], d['oy']) if not math.isnan(a)]
        oy = [sy + s * a + c * b for a, b in zip(d['ox'], d['oy']) if not math.isnan(a)]
        y0 = scene['lanes'][scene['start_lane']]['center_y']
        px = [a for a, b in zip(d['ref_x'], d['ref_y']) if not math.isnan(b)]
        py = [b + y0 for b in d['ref_y'] if not math.isnan(b)]
        lab = i == 0
        ax.plot(px, py, color=C_PLAN, lw=1.2, ls='--', zorder=3, label='planned reference (behaviour)' if lab else None)
        ax.plot(ox, oy, color=C_ODOM, lw=1.2, ls=':', zorder=4, label='odometric (wheel+IMU)' if lab else None)
        ax.plot(d['x'], d['y'], color=C_TRUTH, lw=1.4, zorder=5, label='simulator truth (scoring only)' if lab else None)
        nose = scene['geometry']['footprint']['x_max']
        if lab:   # robot footprint outline every ~1 m (first run) so the body width is visible
            fpg = scene['geometry']['footprint']
            nxt = 0.0
            for t_, x_, y_, yw in zip(d['t'], d['x'], d['y'], d.get('yaw', [0.0] * len(d['x']))):
                if x_ >= nxt:
                    P = rect(x_, y_, yw, fpg['x_min'], fpg['x_max'], fpg['half_width'])
                    ax.add_patch(Polygon(P, closed=True, fill=False, ec=INK2, lw=0.6, zorder=4,
                                         label='robot footprint (run 1, every 1 m)' if nxt == 0.0 else None))
                    nxt += 1.0
        tl = lab
        for e in res['events']:
            if e['event'] == 'LANE_CHANGE_START' and e.get('truth_nose_x') is not None:
                ax.plot(e['truth_nose_x'], e['truth_y'], marker='^', ms=8, color=INK, mec='white', mew=1, zorder=6,
                        ls='none', label='lane-change trigger (robot nose)' if tl else None)
                tl = False
        # every onset of a range reading below the detect range (robot nose position)
        rows = list(csv.DictReader(open(os.path.join(res['_run'], 'trace.csv'))))
        prev, dl = False, lab
        for r in rows:
            hit = min(float(r['r_left']), float(r['r_right'])) < res.get('_detect', 1.2)
            if hit and not prev:
                ax.plot(float(r['x']) + nose, float(r['y']), marker='x', ms=7, mew=1.5, color='#6a4ce2', zorder=6,
                        ls='none', label='ultrasonic range < detect range (onset)' if dl else None)
                dl = False
            prev = hit
    return runs


def panel(ax, runs, title, aspect):
    scene = runs[0][0]
    draw_scene(ax, scene)
    draw_runs(ax, runs)
    ok = sum(r[1]['success'] for r in runs)
    fin = sum(r[1]['end'] == 'finished' for r in runs)
    why = ''
    if ok < fin:
        outer = max(r[1]['footprint_max_intrusion_into_outer_tape_m'] for r in runs)
        why = f' ({fin}/{len(runs)} finished; body reaches the outer tape, max {100 * outer:.1f} cm into it)'
    times = [r[1]['finish_time'] for r in runs if r[1]['clean'] and r[1]['finish_time']]
    best = f", best clean time {min(times):.2f} s" if times else ''
    ax.set_title(f"{title} — {ok}/{len(runs)} successful runs{why}{best}", loc='left', fontsize=9, color=INK)
    ax.set_aspect(aspect)
    ys = [t['y'] for t in scene['tapes']]
    ax.set_xlim(-0.6, scene['length'] + 0.4)
    ax.set_ylim(min(ys) - 0.15, max(ys) + 0.25)
    ax.set_xlabel('x [m]', fontsize=8, color=INK2)
    ax.set_ylabel('y [m]', fontsize=8, color=INK2)
    ax.tick_params(labelsize=7, colors=INK2)
    for sp in ax.spines.values():
        sp.set_color('#cccccc')
    ax.legend(fontsize=7, loc='upper right', ncol=4, frameon=False, bbox_to_anchor=(1.0, -0.25))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task1', nargs='*', default=[])
    ap.add_argument('--task2', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    ap.add_argument('--label', default='PROXY robot (width-compliant stand-in for the 0.40 m CAD model)')
    a = ap.parse_args()
    groups = [(n, [load(r) for r in rs]) for n, rs in (('Task 1: lane following', a.task1),
                                                       ('Task 2: obstacle avoidance', a.task2)) if rs]
    for aspect, suffix, note in ((1.0, '', 'equal x/y scale'),
                                 (5.0, '_lateral', 'LATERAL AXIS EXAGGERATED 5x for readability')):
        fig, axes = plt.subplots(len(groups), 1, figsize=(16, 2.4 * len(groups) * (1 if aspect == 1 else 2.2)),
                                 squeeze=False)
        for ax, (title, runs) in zip(axes[:, 0], groups):
            panel(ax, runs, title, aspect)
        fig.suptitle(f'Top-down driven paths, {a.label}; {note}', fontsize=10, color=INK, x=0.01, ha='left')
        fig.tight_layout()
        out = a.out if not suffix else a.out.replace('.png', f'{suffix}.png')
        fig.savefig(out, dpi=150)
        print('wrote', out)


if __name__ == '__main__':
    main()
