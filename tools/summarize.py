#!/usr/bin/env python3
"""Markdown table of all evaluated runs (result.json) under a directory."""
import json
import pathlib
import sys

root = pathlib.Path(sys.argv[1])
print('| run | end | success | clean | finish [s] | lanes | lane err RMS/max [mm] | wheel-tape outer/divider(cmd) | '
      'footprint outer | collisions | min clearance [m] | lane-change triggers (truth nose x) | stop reason |')
print('|' + '---|' * 13)
for f in sorted(root.glob('*/result.json')):
    r = json.load(open(f))
    trig = [f"{e['truth_nose_x']:.2f}" for e in r['events'] if e['event'] == 'LANE_CHANGE_START']
    stop = [e.get('reason') for e in r['events'] if e['event'] == 'SAFE_STOP']
    w = r['wheel_tape_contacts']
    ft = f"{r['finish_time']:.2f}" if r['finish_time'] else '-'
    print(f"| {f.parent.name} | {r['end']} | {r['success']} | {r['clean']} | {ft} | {'>'.join(r['lane_sequence'])} | "
          f"{1000 * r['lane_error_rms']:.1f}/{1000 * r['lane_error_max']:.1f} | {w['outer']}/{w['divider']}"
          f"({w['divider'] - w['divider_outside_commanded_change']}) | {r['footprint_outer_tape_contact_events']} | "
          f"{r['collisions']} | {', '.join(f'{v:.3f}' for v in r['min_obstacle_clearance_m'].values()) or '-'} | "
          f"{', '.join(trig) or '-'} | {', '.join(stop) or '-'} |")
