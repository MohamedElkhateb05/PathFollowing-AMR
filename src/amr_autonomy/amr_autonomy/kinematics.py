"""Differential-drive model (pure functions, unit tested).

Wheel speeds w_l, w_r [rad/s], radius r, track b (tyre centres):
    v = r (w_r + w_l) / 2          omega = r (w_r - w_l) / b
    w_l = (v - omega b/2) / r      w_r = (v + omega b/2) / r
Pose update (midpoint integration, x fwd / y left / yaw CCW, REP-103):
    x += ds cos(yaw + dyaw/2);  y += ds sin(yaw + dyaw/2);  yaw += dyaw
Heading fusion (complementary): dyaw = a * gyro_z dt + (1 - a) * dyaw_encoders.
"""
import math


def body_to_wheels(v, omega, r, b):
    return (v - omega * b / 2.0) / r, (v + omega * b / 2.0) / r


def wheels_to_body(wl, wr, r, b):
    return r * (wr + wl) / 2.0, r * (wr - wl) / b


def limit_wheels(wl, wr, wmax):
    """Scale both wheels equally so neither exceeds wmax (preserves curvature)."""
    k = max(abs(wl), abs(wr), 1e-9)
    return (wl, wr) if k <= wmax else (wl * wmax / k, wr * wmax / k)


def integrate(x, y, yaw, ds, dyaw):
    m = yaw + dyaw / 2.0
    return x + ds * math.cos(m), y + ds * math.sin(m), wrap(yaw + dyaw)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def smoothstep5(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * t * (10 - 15 * t + 6 * t * t)


def dsmoothstep5(t):
    if t <= 0.0 or t >= 1.0:
        return 0.0
    return 30 * t * t * (1 - t) * (1 - t)
