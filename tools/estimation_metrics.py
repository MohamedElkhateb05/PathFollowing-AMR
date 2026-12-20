#!/usr/bin/env python3
"""Estimation accuracy and consistency from evaluator runs (simulator truth used for scoring only).

Usage: tools/estimation_metrics.py RUN_DIR [RUN_DIR ...] [--json OUT]

For each run, the road-frame estimate (prior and corrected) and the transformed wheel/IMU odometry
are compared with Gazebo truth interpolated to the estimate's own header time (est_stamp, odom_stamp).
Runs recorded before these columns existed fall back to receive-time pairing and are marked so.
Reported separately:
  * estimation RMSE (lateral, heading, final longitudinal error) for prior, corrected and odometry,
  * consistency: share of samples with |lateral error| <= 2 SD, and mean NEES over (y, psi)
    (expected value 2 for a consistent filter),
  * lane-tracking RMS from result.json (truth vs lane centre, a control metric).
Samples: LANE_FOLLOW, LANE_CHANGE, LANE_ACQUIRE and FINISHING states.
"""
import csv
import json
import math
import sys

import numpy as np

ACTIVE = ('LANE_FOLLOW', 'LANE_CHANGE', 'LANE_ACQUIRE', 'FINISHING')


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def column(rows, key):
    out = []
    for r in rows:
        v = r.get(key, '')
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            out.append(math.nan)
    return np.array(out)


def run_metrics(run_dir):
    scene = json.load(open(f'{run_dir}/scene.json'))
    result = json.load(open(f'{run_dir}/result.json'))
    rows = list(csv.DictReader(open(f'{run_dir}/trace.csv')))
    c = lambda k: column(rows, k)  # noqa: E731
    state = np.array([r['state'] for r in rows])
    stamped = 'est_stamp' in rows[0] and np.isfinite(c('est_stamp')).any()
    tt = c('truth_stamp') if stamped else c('t')
    X, Y, YAW = c('x'), c('y'), c('yaw')
    order = np.argsort(tt)
    yaw_u = np.unwrap(YAW[order])

    def truth_at(ts):
        return (np.interp(ts, tt[order], X[order], left=np.nan, right=np.nan),
                np.interp(ts, tt[order], Y[order], left=np.nan, right=np.nan),
                wrap(np.interp(ts, tt[order], yaw_u, left=np.nan, right=np.nan)))

    te = c('est_stamp') if stamped else c('t')
    to = c('odom_stamp') if stamped else c('t')
    xe, ye, he = truth_at(te)
    xo, yo, ho = truth_at(to)
    y0 = scene['lanes'][scene['start_lane']]['center_y']
    s = scene['start']
    ox, oy, oyaw = c('ox'), c('oy'), c('oyaw')
    OX = s['x'] + math.cos(s['yaw']) * ox - math.sin(s['yaw']) * oy
    OY = s['y'] + math.sin(s['yaw']) * ox + math.cos(s['yaw']) * oy
    OH = wrap(s['yaw'] + oyaw)
    # duplicate estimates (same stamp sampled twice by the 50 Hz trace) are counted once
    act = np.isin(state, ACTIVE) & np.isfinite(c('ey')) & np.isfinite(ye)
    if stamped:
        first = np.r_[True, np.diff(te) != 0]
        act &= first
    lat_post, lat_prior = c('ey') + y0 - ye, c('py') + y0 - ye
    hdg_post, hdg_prior = wrap(c('eh') - he), wrap(c('ph') - he)
    rms = lambda e, m=act: float(np.sqrt(np.nanmean(e[m] ** 2)))  # noqa: E731
    pyy, phh = c('pyy'), c('phh')
    pyh = c('pyh') if 'pyh' in rows[0] else np.zeros_like(pyy)
    nees = []
    for i in np.flatnonzero(act):
        P = np.array([[pyy[i], pyh[i]], [pyh[i], phh[i]]])
        e = np.array([lat_post[i], hdg_post[i]])
        if np.all(np.isfinite(P)) and np.linalg.det(P) > 0:
            nees.append(float(e @ np.linalg.solve(P, e)))
    last = np.flatnonzero(act)[-1]
    return {
        'run': run_dir.rstrip('/').split('/')[-1], 'alignment': 'header stamps' if stamped else 'receive time (legacy)',
        'end': result['end'], 'samples': int(act.sum()),
        'lateral_rmse_mm': {'corrected': 1000 * rms(lat_post), 'prior': 1000 * rms(lat_prior),
                            'odometry': 1000 * rms(OY - yo)},
        'lateral_mean_error_mm': 1000 * float(np.nanmean(lat_post[act])),
        'heading_rmse_deg': {'corrected': math.degrees(rms(hdg_post)), 'prior': math.degrees(rms(hdg_prior)),
                             'odometry': math.degrees(rms(wrap(OH - ho)))},
        'final_longitudinal_error_mm': {'corrected': 1000 * float(c('ex')[last] - xe[last]),
                                        'odometry': 1000 * float(OX[last] - xo[last]),
                                        'model_sd': 1000 * math.sqrt(c('pxx')[last])},
        'within_2sd_lateral_pct': 100 * float(np.mean(np.abs(lat_post[act]) <= 2 * np.sqrt(pyy[act]))),
        'mean_nees_y_psi': float(np.mean(nees)) if nees else math.nan,
        'lane_tracking_rms_mm': 1000 * result['lane_error_rms'],
    }


def main(argv):
    out_path = None
    if '--json' in argv:
        k = argv.index('--json')
        out_path = argv[k + 1]
        argv = argv[:k] + argv[k + 2:]
    allm = [run_metrics(d) for d in argv]
    for m in allm:
        print(f"{m['run']:<22} {m['alignment']:<24} lateral RMSE corr/prior/odom "
              f"{m['lateral_rmse_mm']['corrected']:5.2f}/{m['lateral_rmse_mm']['prior']:5.2f}/"
              f"{m['lateral_rmse_mm']['odometry']:6.2f} mm (mean {m['lateral_mean_error_mm']:+5.2f})  heading "
              f"{m['heading_rmse_deg']['corrected']:.2f}/{m['heading_rmse_deg']['odometry']:.2f} deg  "
              f"within 2SD {m['within_2sd_lateral_pct']:5.1f}%  NEES {m['mean_nees_y_psi']:6.2f}  "
              f"tracking {m['lane_tracking_rms_mm']:.2f} mm")
    if out_path:
        json.dump(allm, open(out_path, 'w'), indent=1)


if __name__ == '__main__':
    main(sys.argv[1:])
