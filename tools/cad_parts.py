#!/usr/bin/env python3
"""Split the chassis STL into connected bodies; report each in the wheel-aligned base_link frame."""
import sys, struct, numpy as np
p = sys.argv[1]
d = open(p, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
V = a['v'].reshape(-1, 3).astype(np.float64)
key = np.round(V * 1e5).astype(np.int64)
uniq, inv = np.unique(key, axis=0, return_inverse=True)
inv = inv.reshape(-1); tri = inv.reshape(-1, 3)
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
roots = np.array([find(i) for i in range(len(uniq))])
comp = roots[tri[:, 0]]
B = np.array([[-0.437811, 0.899067, 0.], [-0.898975, -0.437766, -0.014345], [-0.012897, -0.00628, 0.999897]])
mid = np.array([0.549395, -0.011911, -0.249435])
labels, counts = np.unique(comp, return_counts=True)
order = np.argsort(-counts)
print('components', len(labels))
np.save(sys.argv[2], comp)
for i in order[:80]:
    m = comp == labels[i]
    P = (a['v'][m].reshape(-1, 3) - mid) @ B.T
    lo, hi = P.min(0), P.max(0)
    print(f'{i:4d} tris={counts[i]:6d} x[{lo[0]:+.3f},{hi[0]:+.3f}] y[{lo[1]:+.3f},{hi[1]:+.3f}] z[{lo[2]:+.3f},{hi[2]:+.3f}] size={np.round(hi-lo,3)}')
