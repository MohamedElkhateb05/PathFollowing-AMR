"""Tests for ESP32 serial protocol, hardware geometry compliance, and Pure Pursuit Task 1 & Task 2."""
from __future__ import annotations

import math
import os

import pytest
import yaml

from amr_autonomy.behavior_core import AHEAD, Behavior, Inputs, NONE, Params
from amr_autonomy.hardware.serial_protocol import (
    FLAG_IMU_OK,
    FLAG_MOTORS_ENABLED,
    encode_reset_cmd,
    encode_stop_cmd,
    encode_wheel_cmd,
    frame_message,
    parse_telemetry_line,
)


class _Lane:
    def __init__(self, offset, psi, conf=1.0, valid=True, width=0.40, nb=2):
        self.lateral_offset = offset
        self.heading_error = psi
        self.confidence = conf
        self.valid = valid
        self.lane_width = width
        self.num_boundaries = nb


class _Ev:
    def __init__(self, cls=NONE, rl=math.inf, rr=math.inf):
        self.classification = cls
        self.range_left = rl
        self.range_right = rr
        self.left_fresh = self.right_fresh = True
        self.left_hit = rl < 1.0
        self.right_hit = rr < 1.0
        self.nearest = min(rl, rr)


def _simulate_pure_pursuit(num_lanes, obstacles, start_y=0.05, start_psi=0.08,
                           start_lane=0, finish_distance=10.0):
    """Closed-loop kinematic simulation of Pure Pursuit + Road-Frame EKF for Task 1 / Task 2."""
    p = Params(
        lane_width=0.40,
        num_lanes=num_lanes,
        start_lane=start_lane,
        finish_distance=finish_distance,
        cruise_speed=0.40,
        lane_change_speed=0.35,
        lane_change_length=1.00,
        controller_type='pure_pursuit',
        lookahead_min=0.24,
        lookahead_gain=0.45,
        lookahead_max=0.60,
        k_yaw_rate=0.20,
        nose_x=0.21,
        sensor_x=0.21,
    )
    b = Behavior(p)
    b.started = True

    dt = 0.02
    rx, ry, rpsi = -p.nose_x, start_y, start_psi
    rv, rw = 0.0, 0.0
    max_abs_err_follow = 0.0
    t = 0.0

    for k in range(3000):  # up to 60 s
        t = k * dt
        # Camera at 20 Hz (every 2-3 ticks)
        lane_msg = None
        if k % 2 == 0:
            nearest_lane = min(max(round(ry / p.lane_width + start_lane), 0), num_lanes - 1)
            lane_c = (nearest_lane - start_lane) * p.lane_width
            lane_msg = _Lane(offset=ry - lane_c, psi=rpsi, width=p.lane_width)

        # Dual ultrasonic model for obstacles [(lane_idx, obs_x)]
        rl = rr = math.inf
        cls = NONE
        for olane, ox in obstacles:
            oy = (olane - start_lane) * p.lane_width
            dx = ox - (rx + p.sensor_x)
            dy = oy - ry
            if 0.05 < dx < 1.00 and abs(dy) < 0.18:
                dist = math.hypot(dx, dy)
                rl = min(rl, dist)
                rr = min(rr, dist)
                cls = AHEAD

        ds = rv * dt
        dyaw = rw * dt
        u = Inputs(
            t=t, ds=ds, dyaw=dyaw, v=rv, yaw_rate=rw,
            lane=lane_msg, ev=_Ev(cls, rl, rr),
            t_camera=t, t_odom=t, t_imu=t, t_ev=t,
        )
        v_cmd, w_cmd = b.step(u, dt)
        rv, rw = v_cmd, w_cmd

        mid = rpsi + 0.5 * rw * dt
        rx += rv * dt * math.cos(mid)
        ry += rv * dt * math.sin(mid)
        rpsi += rw * dt

        if b.state == 'LANE_FOLLOW' and rx > 1.0:
            max_abs_err_follow = max(max_abs_err_follow, abs(ry - (b.target - start_lane) * p.lane_width))
        if b.state == 'FINISHED':
            break

    return b, rx, ry, max_abs_err_follow


def test_serial_protocol_roundtrip_and_checksum():
    cmd = encode_wheel_cmd(10.5, -8.25, True)
    assert cmd.startswith('CMD,10.5000,-8.2500,1*') and cmd.endswith('\n')
    assert encode_stop_cmd().startswith('STOP*')
    assert encode_reset_cmd().startswith('RST*')

    line = frame_message(
        'TEL,12345,1.25000,1.26000,6.5000,6.6000,0.01200,0.04500,0.01,0.02,9.81,-1.0000,0.7250,3'
    )
    tel = parse_telemetry_line(line)
    assert tel is not None
    assert tel.t_ms == 12345
    assert abs(tel.left_pos_rad - 1.25) < 1e-6
    assert abs(tel.right_vel_rad_s - 6.60) < 1e-6
    assert abs(tel.yaw_kf_rad - 0.045) < 1e-6
    assert math.isinf(tel.us_left_m)
    assert abs(tel.us_right_m - 0.725) < 1e-4
    assert tel.imu_ok and tel.motors_enabled and not tel.watchdog_tripped

    # Sensor error sentinel (-2.0 -> NaN)
    err_line = frame_message('TEL,100,0,0,0,0,0,0,0,0,9.8,-2.0,-1.0,1')
    tel_err = parse_telemetry_line(err_line)
    assert tel_err is not None and math.isnan(tel_err.us_left_m) and math.isinf(tel_err.us_right_m)

    # Corrupted checksum must be rejected
    bad = line[:-3] + 'FF\n'
    assert parse_telemetry_line(bad) is None


def test_pure_pursuit_task1_40cm_lane_following():
    b, rx, ry, max_err = _simulate_pure_pursuit(num_lanes=1, obstacles=[], start_y=0.06, start_psi=0.10)
    assert b.state == 'FINISHED', f'Expected FINISHED, got {b.state} (events={b.events})'
    assert rx + b.p.nose_x >= 10.0
    assert max_err < 0.015, f'Pure Pursuit steady error too large: {max_err:.4f} m'


def test_pure_pursuit_task2_two_lane_obstacle_avoidance():
    # MCT443s Task 2: 2 lanes x 40 cm, Obstacle 1 in right lane (0) at 4 m, Obstacle 2 in left lane (1) at 8 m
    b, rx, ry, max_err = _simulate_pure_pursuit(
        num_lanes=2, obstacles=[(0, 4.0), (1, 8.0)], start_y=0.0, start_psi=0.0
    )
    assert b.state == 'FINISHED', f'Expected FINISHED, got {b.state} (events={b.events})'
    names = [e['event'] for e in b.events]
    assert names.count('LANE_CHANGE_START') == 2
    assert names.count('LANE_ACQUIRED') == 2
    assert b.lane == 0  # Returned to right lane before finish
    assert abs(ry) < 0.015
    assert max_err < 0.045  # Always well inside 40 cm lane boundaries (even right after LANE_ACQUIRE)


def test_pure_pursuit_task2_reversed_left_right_left_7m():
    # Reversed Task 2: 7 m, 2 lanes x 40 cm, start in LEFT lane (1), Obstacle 1 left (1), Obstacle 2 right (0)
    b, rx, ry, max_err = _simulate_pure_pursuit(
        num_lanes=2, obstacles=[(1, 2.5), (0, 5.0)], start_y=0.0, start_psi=0.0,
        start_lane=1, finish_distance=7.0,
    )
    assert b.state == 'FINISHED', f'Expected FINISHED, got {b.state} (events={b.events})'
    lc_starts = [e for e in b.events if e['event'] == 'LANE_CHANGE_START']
    assert len(lc_starts) == 2
    assert (lc_starts[0]['from_lane'], lc_starts[0]['to_lane']) == (1, 0)  # Left -> Right
    assert (lc_starts[1]['from_lane'], lc_starts[1]['to_lane']) == (0, 1)  # Right -> Left
    assert [e['event'] for e in b.events].count('LANE_ACQUIRED') == 2
    assert b.lane == 1  # Returned to left lane before finish
    assert 7.0 <= rx + b.p.nose_x < 7.3
    assert abs(ry) < 0.015
    assert max_err < 0.045


def test_lane_change_safe_stop_respects_5cm_maneuver_range():
    p = Params(num_lanes=2, start_lane=1, emergency_range=0.20, maneuver_block_range=0.05,
               maneuver_block_heading=0.12)
    b = Behavior(p)
    b.state = 'LANE_CHANGE'
    b.initialised = True
    b.started = True
    b.target = 0
    b.psi = -0.25  # Turned during lane change (> maneuver_block_heading)
    b.lc = dict(x0=0.0, y0=0.0, y1=-0.40, len=0.95)

    # 0.39 m and 0.10 m must NOT stop during LANE_CHANGE when maneuver_block_range=0.05
    for idx, r in enumerate((0.39, 0.10)):
        t = 1.0 + idx * 0.02
        b.step(Inputs(t=t, ds=0.005, dyaw=0.0, v=0.25, ev=_Ev(AHEAD, r, r),
                      t_camera=t, t_odom=t, t_imu=t, t_ev=t), 0.02)
        assert b.state == 'LANE_CHANGE', f'Unexpected stop at range={r}: {b.state}'

    # < 0.05 m MUST stop during LANE_CHANGE
    t = 1.04
    b.step(Inputs(t=t, ds=0.005, dyaw=0.0, v=0.25, ev=_Ev(AHEAD, 0.04, 0.04),
                  t_camera=t, t_odom=t, t_imu=t, t_ev=t), 0.02)
    assert b.state.startswith('SAFE_STOP')


def test_hardware_geometry_fits_40cm_lane():
    repo_src = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    geom_path = os.path.join(repo_src, 'amr_description', 'config', 'geometry_hardware.yaml')
    g = yaml.safe_load(open(geom_path, encoding='utf-8'))
    overall_w = max(2.0 * g['footprint']['half_width'], g['wheel_separation'] + g['wheel_width'])
    assert abs(overall_w - 0.35) < 0.005, f'Expected 0.35 m physical robot width, got {overall_w:.3f} m'
    assert overall_w < 0.40 - 0.019, 'Robot must fit strictly between the 1.9 cm tapes of a 40 cm lane'
