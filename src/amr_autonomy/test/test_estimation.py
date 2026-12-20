"""Estimator and startup acquisition regression checks."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from amr_autonomy.behavior_core import Behavior, Inputs, Params


def observation(count):
    return SimpleNamespace(valid=count > 0, confidence=1.0, num_boundaries=count,
                           lane_width=0.4, lateral_offset=0.0, heading_error=0.0)


@pytest.mark.parametrize("count", [0, 1, 2])
def test_search_needs_pair(count):
    robot = Behavior(Params(search=True))
    robot.started = True
    echo = SimpleNamespace(left_fresh=True, right_fresh=True, nearest=math.inf)
    w = 0.0
    for i in range(5 if count == 2 else 810):
        t = i * 0.02
        speed, w = robot.step(Inputs(t=t, t_camera=t, t_imu=t, t_odom=t, t_ev=t, dyaw=w * 0.02,
                                     ev=echo, lane=observation(count)), 0.02)
        assert speed == 0
        if i < 4:
            assert robot.state == "SEARCH"
    assert robot.state == ("LANE_FOLLOW" if count == 2 else "SAFE_STOP:search_aborted")
    if count != 2:   # the abort is spatial: one measured turn, not a clock limit
        assert abs(robot.events[-1]['turned'] - 2 * math.pi) < 0.05


def test_search_watchdog_only_if_not_turning():
    robot = Behavior(Params(search=True))
    robot.started = True
    echo = SimpleNamespace(left_fresh=True, right_fresh=True, nearest=math.inf)
    for i in range(1600):   # wheels slipping: commanded rotation never measured
        t = i * 0.02
        robot.step(Inputs(t=t, t_camera=t, t_imu=t, t_odom=t, t_ev=t, ev=echo, lane=observation(0)), 0.02)
    assert robot.state == "SAFE_STOP:search_watchdog"


def test_covariance_and_longitudinal_observability():
    robot = Behavior(Params())
    robot.initialised = True
    for _ in range(500):
        robot.predict(0.009, 0.0001)
        trace = robot.covariance.trace()
        x = robot.x
        robot.correct(observation(2))
        assert robot.x == x
        assert robot.covariance.trace() < trace
        assert np.linalg.eigvalsh(robot.covariance).min() > 0
