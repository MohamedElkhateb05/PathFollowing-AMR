#!/usr/bin/env python3
"""Split the exported chassis STL into colour groups (same CAD frame, coordinates untouched).

Each connected body is classified by its bounding box in the wheel-aligned base_link frame
(see cad_frames.py) and written to meshes/parts/<group>.STL. Also prints the CAD camera and
ultrasonic poses used in geometry_cad.yaml.
Usage: tools/cad_split.py <chassis.STL> <out_dir>
"""
import os, struct, sys
import numpy as np

B = np.array([[-0.437811, 0.899067, 0.], [-0.898975, -0.437766, -0.014345], [-0.012897, -0.00628, 0.999897]])
MID = np.array([0.549395, -0.011911, -0.249435])

def classify(lo, hi):
    c, s = (lo + hi) / 2, hi - lo
    if s.max() > 0.3: return 'body'
    if c[0] > 0.2 and c[2] > 0.15: return 'camera'
    if c[0] > 0.25 and 0.11 < c[2] < 0.145 and s.max() < 0.02: return 'ultrasonic_transducer'
    if c[0] > 0.25 and 0.09 < c[2] < 0.145 and s[0] < 0.012: return 'ultrasonic_pcb'
    if abs(c[0]) < 0.035 and abs(c[2]) < 0.03: return 'drivetrain'
    if c[2] < -0.015 and 0.15 < c[0] < 0.2: return 'caster_ball' if s.max() < 0.016 else 'caster_housing'
    return 'misc'

def main(src, out):
    d = open(src, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    dt = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    a = np.frombuffer(d[84:84 + n * 50], dtype=dt)
    V = a['v'].reshape(-1, 3).astype(np.float64)
    uniq, inv = np.unique(np.round(V * 1e5).astype(np.int64), axis=0, return_inverse=True)
    tri = inv.reshape(-1, 3)
    parent = np.arange(len(uniq))
    def find(x):
        r = x
        while parent[r] != r: r = parent[r]
        while parent[x] != r: parent[x], x = r, parent[x]
        return r
    for t in tri:
        r0 = find(t[0])
        for v in t[1:]:
            r = find(v)
            if r != r0: parent[r] = r0
    comp = np.array([find(v) for v in tri[:, 0]])
    groups = {}
    for lab in np.unique(comp):
        m = comp == lab
        P = (a['v'][m].reshape(-1, 3) - MID) @ B.T
        g = classify(P.min(0), P.max(0))
        groups.setdefault(g, []).append(m)
    os.makedirs(out, exist_ok=True)
    for g, masks in sorted(groups.items()):
        m = np.any(masks, axis=0)
        with open(os.path.join(out, f'{g}.STL'), 'wb') as f:
            f.write(f'cad_split {g} from chassis.STL'.encode().ljust(80, b' '))
            f.write(struct.pack('<I', int(m.sum())))
            f.write(a[m].tobytes())
        P = (a['v'][m].reshape(-1, 3) - MID) @ B.T
        print(f'{g:22s} bodies={len(masks):2d} tris={int(m.sum()):6d} min={P.min(0).round(3)} max={P.max(0).round(3)}')

if __name__ == '__main__':
    main(*sys.argv[1:3])
