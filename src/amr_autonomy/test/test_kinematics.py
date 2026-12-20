import math

from amr_autonomy.kinematics import body_to_wheels, integrate, limit_wheels, smoothstep5, wheels_to_body


def test_roundtrip_and_signs():
    wl, wr = body_to_wheels(0.5, 1.0, 0.0321, 0.2)
    assert wr > wl > 0                      # CCW turn: right wheel faster
    v, w = wheels_to_body(wl, wr, 0.0321, 0.2)
    assert abs(v - 0.5) < 1e-12 and abs(w - 1.0) < 1e-12


def test_limit_preserves_curvature():
    wl, wr = limit_wheels(10.0, 40.0, 30.0)
    assert max(abs(wl), abs(wr)) == 30.0 and abs(wr / wl - 4.0) < 1e-12


def test_integrate_quarter_circle():
    x = y = yaw = 0.0
    n = 1000
    for _ in range(n):
        x, y, yaw = integrate(x, y, yaw, (math.pi / 2) / n, (math.pi / 2) / n)   # R = 1
    assert abs(x - 1) < 1e-4 and abs(y - 1) < 1e-4 and abs(yaw - math.pi / 2) < 1e-9


def test_smoothstep_ends():
    assert smoothstep5(0) == 0 and smoothstep5(1) == 1 and abs(smoothstep5(0.5) - 0.5) < 1e-12
