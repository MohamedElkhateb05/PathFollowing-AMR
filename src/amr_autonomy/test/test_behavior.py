"""State machine checks: detection-triggered switching, freshness, stale/blocked safe stops."""
import math
from types import SimpleNamespace as NS

from amr_autonomy.behavior_core import AHEAD, LEFT_ONLY, NONE, Behavior, Inputs, Params


def ev(cls=NONE, rl=math.inf, rr=math.inf, lf=True, rf=True):
    return NS(classification=cls, range_left=rl, range_right=rr, left_fresh=lf, right_fresh=rf,
              left_hit=rl < 1.2, right_hit=rr < 1.2, nearest=min(rl, rr))


def lane(off=0.0):
    return NS(valid=True, confidence=1.0, lateral_offset=off, heading_error=0.0)


class Sim:
    """Kinematic loop around Behavior with a fake world: obstacles = [(lane_y, x_face)]."""

    def __init__(self, lanes=2, obstacles=(), stale_at=None, side=()):
        self.b = Behavior(Params(num_lanes=lanes))
        self.b.started = True
        self.obs, self.side = obstacles, side
        self.t, self.x, self.y, self.psi, self.v = 0.0, -0.21, 0.0, 0.0, 0.0
        self.stale_at = stale_at

    def run(self, T, dt=0.02):
        for _ in range(int(T / dt)):
            r = math.inf
            for oy, ox in self.obs:   # sensors see an obstacle dead ahead in the robot's lane
                if abs(self.y - oy) < 0.12 and 0 < ox - (self.x + 0.21) < 2.0:
                    r = min(r, ox - (self.x + 0.21))
            cls = AHEAD if r < 1.2 else NONE
            rl = rr = r
            for sx in self.side:
                d = sx - (self.x + 0.21)
                if 0 < d < 1.2 and cls == NONE:
                    cls, rl, rr = LEFT_ONLY, d, math.inf
            fresh = self.stale_at is None or self.x < self.stale_at
            e = ev(cls, rl, rr, lf=fresh)
            ln = lane((self.y + 0.2) % 0.4 - 0.2)
            u = Inputs(t=self.t, ds=self.v * dt, dyaw=0.0, v=self.v, lane=ln, ev=e,
                       t_camera=self.t, t_odom=self.t, t_imu=self.t, t_ev=self.t)
            v, w = self.b.step(u, dt)
            self.v = v
            self.psi += w * dt
            self.x += v * dt * math.cos(self.psi)
            self.y += v * dt * math.sin(self.psi)
            self.b.psi = self.psi    # perfect heading from odometry in this harness
            self.t += dt
        return [e['event'] for e in self.b.events]


def test_two_switches_follow_detection():
    s = Sim(obstacles=[(0.0, 3.85), (0.4, 7.85)])
    names = s.run(40)
    assert names.count('LANE_CHANGE_START') == 2 and 'FINISHED' in names
    lc = [e for e in s.b.events if e['event'] == 'LANE_CHANGE_START']
    assert 2.5 < lc[0]['odom_x'] < 2.9 and 6.5 < lc[1]['odom_x'] < 6.9


def test_moved_obstacle_moves_switch():
    s = Sim(obstacles=[(0.0, 5.35), (0.4, 7.85)])
    s.run(40)
    lc = [e for e in s.b.events if e['event'] == 'LANE_CHANGE_START']
    assert 4.0 < lc[0]['odom_x'] < 4.4


def test_no_obstacle_no_switch():
    s = Sim(obstacles=[(0.0, 3.85)])
    names = s.run(40)
    assert names.count('LANE_CHANGE_START') == 1 and 'FINISHED' in names


def test_stale_ultrasonic_stops():
    s = Sim(stale_at=2.0)
    s.run(15)
    assert s.b.state == 'SAFE_STOP:ultrasonic_stale_left' and s.v == 0.0 and s.x < 3.0


def test_blocked_target_lane_stops():
    # an object seen on the left only (adjacent lane) just before the right-lane obstacle
    s = Sim(obstacles=[(0.0, 3.85)], side=[3.6])
    s.run(20)
    assert s.b.state.startswith('SAFE_STOP:target_lane_blocked') and s.v == 0.0


def test_single_lane_obstacle_stops():
    s = Sim(lanes=1, obstacles=[(0.0, 3.85)])
    s.run(20)
    assert s.b.state == 'SAFE_STOP:obstacle_in_single_lane' and s.x + 0.21 < 3.85


def run_ticks(b, n, t0, dt=0.02, odom_late=None, cam_late=None):
    """Hold the robot still; odom_late/cam_late = set of tick indices on which that input looks old."""
    for i in range(n):
        t = t0 + i * dt
        t_odom = t - 0.5 if odom_late and i in odom_late else t
        t_cam = t - 0.8 if cam_late and i in cam_late else t
        b.step(Inputs(t=t, ds=0.0, lane=lane(), ev=ev(), t_camera=t_cam, t_odom=t_odom, t_imu=t,
                      t_ev=t), dt)
    return t0 + n * dt


def started_robot():
    b = Behavior(Params(num_lanes=2))
    b.started = True
    t = run_ticks(b, 30, 0.0)
    assert b.state == 'LANE_FOLLOW'
    return b, t


def test_start_needs_consecutive_camera_fixes():
    b = Behavior(Params(num_lanes=2))
    b.started = True
    run_ticks(b, 9, 0.0)
    assert b.state == 'WAIT_READY'          # 9 fixes < ready_frames
    run_ticks(b, 1, 0.18)
    assert b.state == 'LANE_FOLLOW'
    assert b.events[-1]['frames'] == 10


def test_single_late_tick_does_not_stop():
    """Executor stall: one tick sees old odom before the queued messages are processed."""
    b, t = started_robot()
    t = run_ticks(b, 5, t, odom_late={2}, cam_late={3})
    assert b.state == 'LANE_FOLLOW'


def test_persistent_odom_loss_stops():
    b, t = started_robot()
    run_ticks(b, 5, t, odom_late={0, 1, 2, 3, 4})
    assert b.state == 'SAFE_STOP:odometry_or_imu_stale'
    assert b.events[-1]['odom_age'] == 0.5
