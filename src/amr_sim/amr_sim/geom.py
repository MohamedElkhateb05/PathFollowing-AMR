"""Small 2-D geometry helpers (numpy only) shared by the ultrasonic simulator and evaluator."""
import math

import numpy as np


def rect(cx, cy, yaw, x_min, x_max, half_w):
    """Corners of a body-frame rectangle [x_min,x_max]x[-half_w,half_w] posed at (cx,cy,yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.array([[x_min, -half_w], [x_max, -half_w], [x_max, half_w], [x_min, half_w]])
    return pts @ np.array([[c, s], [-s, c]]) + [cx, cy]


def box(ob):
    sx, sy = ob['size'][0] / 2, ob['size'][1] / 2
    return rect(ob['x'], ob['y'], ob.get('yaw', 0.0), -sx, sx, sy)


def _axes(p):
    e = np.roll(p, -1, axis=0) - p
    return np.stack([-e[:, 1], e[:, 0]], axis=1)


def intersects(a, b):
    """Separating-axis test for two convex polygons."""
    for ax in np.vstack([_axes(a), _axes(b)]):
        pa, pb = a @ ax, b @ ax
        if pa.max() < pb.min() or pb.max() < pa.min():
            return False
    return True


def _seg_pt(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
    return np.linalg.norm(p - (a + t * ab))


def distance(a, b):
    """Min distance between convex polygons (0 if they overlap)."""
    if intersects(a, b):
        return 0.0
    d = math.inf
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(len(Q)):
                d = min(d, _seg_pt(p, Q[i], Q[(i + 1) % len(Q)]))
    return d


def ray_rect(ox, oy, ang, poly):
    """Distance along a ray to a convex polygon (inf if missed)."""
    o = np.array([ox, oy])
    dvec = np.array([math.cos(ang), math.sin(ang)])
    best = math.inf
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        e = b - a
        den = dvec[0] * (-e[1]) - dvec[1] * (-e[0])
        if abs(den) < 1e-12:
            continue
        rhs = a - o
        t = (rhs[0] * (-e[1]) - rhs[1] * (-e[0])) / den
        u = (dvec[0] * rhs[1] - dvec[1] * rhs[0]) / den
        if t >= 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


def cone_range(ox, oy, heading, fov, polys, rays=15):
    """Finite-cone sonar approximation: nearest hit over a fan of rays spanning the cone."""
    best = math.inf
    for ang in np.linspace(heading - fov / 2, heading + fov / 2, rays):
        for p in polys:
            best = min(best, ray_rect(ox, oy, ang, p))
    return best
