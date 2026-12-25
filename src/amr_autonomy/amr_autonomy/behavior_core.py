"""Pure (ROS-free) estimator, planner, controller and behaviour state machine.

Road frame (built only from on-board sensing): x along the lane direction, origin on the start
line; y lateral (+ left), y = 0 on the start-lane centre; lane i centre at y = (i - start) * w.
The robot's road pose (x, y, psi) is propagated with wheel/IMU odometry increments and
corrected by camera lane measurements (lane index chosen by nearest-consistent association,
so the estimate stays continuous while crossing the divider).

State machine (one active state):
  WAIT_READY -> LANE_FOLLOW -[fresh AHEAD ultrasonic detection, target lane not blocked]->
  LANE_CHANGE -[profile done]-> LANE_ACQUIRE -[camera confirms target lane]-> LANE_FOLLOW
  ... -[odometric nose >= finish_distance]-> FINISHING -> FINISHED
  any -> SAFE_STOP:<reason> (stale sensors, lane lost, blocked/uncertain clearance, acquire
  failure, obstacle too close). SAFE_STOP is latched.
No obstacle coordinates, timers or ground truth are used to trigger manoeuvres.

Time appears only in safety checks, never in a decision to move or to manoeuvre:
  * start-up readiness = `ready_frames` consecutive accepted camera fixes with all sensors healthy;
  * search start-up ends after `search_max_turn` rad of measured rotation; `search_watchdog` [s]
    is only a last-resort safety net;
  * freshness timeouts detect dead sensors; a stale verdict must persist for `stale_ticks`
    consecutive control ticks, so one late tick after a CPU/scheduling stall cannot stop the robot.
"""
import math
import numpy as np
from dataclasses import dataclass, field

from amr_autonomy.kinematics import dsmoothstep5, smoothstep5, wrap

NONE, AHEAD, LEFT_ONLY, RIGHT_ONLY = 0, 1, 2, 3


@dataclass
class Params:
    lane_width: float = 0.40
    num_lanes: int = 1
    start_lane: int = 0
    finish_distance: float = 10.0
    nose_x: float = 0.21            # base_footprint -> front of robot
    sensor_x: float = 0.21          # base_footprint -> ultrasonic face
    cruise_speed: float = 0.45
    lane_change_speed: float = 0.40
    accel: float = 0.8
    decel: float = 1.2
    max_omega: float = 2.5
    k_heading: float = 4.0
    k_lateral: float = 2.0
    v_soft: float = 0.2
    k_yaw_rate: float = 0.3
    k_speed_i: float = 0.5
    controller_type: str = 'stanley'  # 'stanley' or 'pure_pursuit'
    lookahead_min: float = 0.28       # [m] minimum Pure Pursuit lookahead distance
    lookahead_gain: float = 0.55      # [s] speed-proportional lookahead (Ld = min + gain * v)
    lookahead_max: float = 0.70       # [m] maximum Pure Pursuit lookahead distance
    lane_change_length: float = 1.1
    pass_margin: float = 0.6
    meas_gate: float = 0.12
    search: bool = False
    min_conf: float = 0.5
    lost_distance: float = 0.6
    acquire_tol: float = 0.06
    acquire_distance: float = 1.0
    rearm_distance: float = 0.25
    use_ultrasonic: bool = True     # False disables ultrasonic stops/triggers (e.g. Task 1 pure lane-follow)
    max_obstacles: int = 0          # 0 = unlimited; >0 ignores further obstacles after N lane changes
    block_on_side_memory: bool = True  # False stops single-sensor floor/wall bounces from blocking lane changes
    emergency_range: float = 0.22
    side_stop_range: float = 0.35
    side_asymmetry: float = 0.30
    maneuver_block_range: float = 0.45
    maneuver_block_heading: float = 0.12
    stale_grace: float = 0.30
    camera_timeout: float = 0.5
    odom_timeout: float = 0.3
    stale_ticks: int = 3            # consecutive stale ticks before a camera/odom/IMU safe stop
    ready_frames: int = 10          # consecutive accepted camera fixes before START
    search_max_turn: float = 6.2832 # rad of measured rotation allowed while searching (one turn)
    search_watchdog: float = 30.0   # s, safety net only


@dataclass
class Inputs:
    t: float
    ds: float = 0.0                 # odometry increment since last step [m]
    dyaw: float = 0.0               # fused heading increment [rad]
    v: float = 0.0                  # measured speed [m/s]
    yaw_rate: float = 0.0           # IMU gyro z [rad/s]
    lane: object = None             # new LaneEstimate-like (offset, psi, conf, valid) or None
    ev: object = None               # latest ObstacleEvidence-like
    t_camera: float = -1e9
    t_odom: float = -1e9
    t_imu: float = -1e9
    t_ev: float = -1e9


@dataclass
class Memory:
    lane: int
    x: float
    source: str


@dataclass
class Behavior:
    p: Params
    state: str = 'WAIT_READY'
    x: float = 0.0
    y: float = 0.0
    psi: float = 0.0
    lane: int = 0
    target: int = 0
    v_cmd: float = 0.0
    v_int: float = 0.0
    initialised: bool = False
    ready_count: int = 0
    stale_count: dict = field(default_factory=dict)
    last_fix_x: float = 0.0
    armed: bool = True
    arm_after_x: float = -1e9
    lane_changes: int = 0
    lc: dict = None
    memory: list = field(default_factory=list)
    events: list = field(default_factory=list)
    stale_since: dict = field(default_factory=dict)
    started: bool = False

    def __post_init__(self):
        self.x = -self.p.nose_x
        self.lane = self.target = self.p.start_lane

    # -------------------------------------------------------------- helpers
    def centre(self, i):
        return (i - self.p.start_lane) * self.p.lane_width

    def nose(self):
        return self.x + self.p.nose_x

    def obstacles_done(self):
        return self.p.max_obstacles > 0 and self.lane_changes >= self.p.max_obstacles

    def emit(self, t, name, **kw):
        ev = dict(event=name, t=t, odom_x=round(self.nose(), 4), lane=self.lane, **kw)
        self.events.append(ev)
        return ev

    def safe_stop(self, t, reason, **kw):
        if not self.state.startswith('SAFE_STOP'):
            self.state = f'SAFE_STOP:{reason}'
            self.emit(t, 'SAFE_STOP', reason=reason, **kw)

    def reference_y_at(self, x_path: float) -> float:
        """Lateral reference y_ref(x_path) along the active lane or quintic lane-change path."""
        if self.state == 'LANE_CHANGE' and self.lc:
            s = (x_path - self.lc['x0']) / self.lc['len']
            dy = self.lc['y1'] - self.lc['y0']
            return self.lc['y0'] + dy * smoothstep5(s)
        return self.centre(self.target)

    def pure_pursuit_target(self, ld: float):
        """Find lookahead point (x_g, y_g) on the active path at distance ~ld ahead of (self.x, self.y)."""
        y_now = self.reference_y_at(self.x)
        ey0 = abs(self.y - y_now)
        if ey0 >= ld * 0.98:
            # Far from path: aim slightly forward along the path to converge cleanly without stall
            x_g = self.x + 0.20 * ld
            return x_g, self.reference_y_at(x_g)
        if self.state != 'LANE_CHANGE' or not self.lc:
            dx = math.sqrt(max(ld * ld - ey0 * ey0, 1e-6))
            return self.x + dx, y_now
        # Bisection on [self.x, self.x + ld] for exact circle intersection with quintic curve
        lo, hi = self.x, self.x + ld
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            ym = self.reference_y_at(mid)
            d2 = (mid - self.x) ** 2 + (ym - self.y) ** 2
            if d2 < ld * ld:
                lo = mid
            else:
                hi = mid
        x_g = 0.5 * (lo + hi)
        return x_g, self.reference_y_at(x_g)

    def reference(self):
        """(y_ref, psi_ref, curvature) at the current road x."""
        if self.state == 'LANE_CHANGE' and self.lc:
            s = (self.x - self.lc['x0']) / self.lc['len']
            dy = self.lc['y1'] - self.lc['y0']
            y = self.lc['y0'] + dy * smoothstep5(s)
            slope = dy * dsmoothstep5(s) / self.lc['len']
            sc = min(max(s, 0.0), 1.0)
            d2 = dy * (60 * sc - 180 * sc ** 2 + 120 * sc ** 3) / self.lc['len'] ** 2 if 0 < s < 1 else 0.0
            return y, math.atan(slope), d2 / (1 + slope * slope) ** 1.5
        return self.centre(self.target), 0.0, 0.0

    # -------------------------------------------------------------- estimator
    covariance: np.ndarray = field(default_factory=lambda: np.diag([0.001, 0.01, 0.04]))
    search_start: float = None
    search_turn: float = 0.0
    lock_count: int = 0
    search_speed: float = -0.45

    def predict(self, ds, dyaw):
        m = self.psi + dyaw / 2
        c, sn = math.cos(m), math.sin(m)
        F = np.array([[1, 0, -ds*sn], [0, 1, ds*c], [0, 0, 1]])
        G = np.array([[c, -ds*sn/2], [sn, ds*c/2], [0, 1]])
        # Provisional variances per metre and radian, with a per-tick floor.
        Q = np.diag([0.0004*abs(ds)+1e-8, 0.002*abs(dyaw)+0.0005*abs(ds)+1e-7])
        self.covariance = F @ self.covariance @ F.T + G @ Q @ G.T
        self.x += ds * math.cos(m)
        self.y += ds * math.sin(m)
        self.psi = wrap(self.psi + dyaw)

    def correct(self, lane):
        """Fuse a camera lane measurement; returns (accepted, lane index, residual)."""
        if lane is None or not lane.valid or lane.confidence < self.p.min_conf:
            return False, None, None
        w = self.p.lane_width
        i = round((self.y - lane.lateral_offset) / w + self.p.start_lane)
        i = min(max(i, 0), self.p.num_lanes - 1)
        y_meas = self.centre(i) + lane.lateral_offset
        res = y_meas - self.y
        if not self.initialised:
            self.y, self.psi, self.initialised = y_meas, lane.heading_error, True
            return True, i, 0.0
        if abs(res) > self.p.meas_gate:
            return False, i, res
        H = np.eye(3)[1:]
        R = np.diag([0.008**2, 0.012**2]) / lane.confidence**2
        P = self.covariance
        innovation = np.array([res, wrap(lane.heading_error - self.psi)])
        S = H @ P @ H.T + R
        K = np.linalg.solve(S, H @ P).T
        # Straight parallel tape has no longitudinal landmarks.
        K[0, :] = 0
        dx, dy, dh = K @ innovation
        self.x += dx
        self.y += dy
        self.psi = wrap(self.psi + dh)
        A = np.eye(3) - K @ H
        self.covariance = A @ P @ A.T + K @ R @ K.T
        self.last_fix_x = self.x
        return True, i, res

    # -------------------------------------------------------------- main step
    def step(self, u: Inputs, dt: float):
        p = self.p
        self.predict(u.ds, u.dyaw)
        self.prior = (self.x, self.y, self.psi)
        ok, lane_idx, res = self.correct(u.lane)
        self.camera_used = ok
        ev = u.ev
        st = self.state
        if st.startswith('SAFE_STOP') or st == 'FINISHED':
            return self.command(0.0, dt, u, hold=True)

        # ---- sensor health
        cam_ok = u.t - u.t_camera <= p.camera_timeout
        odo_ok = u.t - u.t_odom <= p.odom_timeout and u.t - u.t_imu <= p.odom_timeout
        fresh = {'left': (not p.use_ultrasonic) or (ev is not None and ev.left_fresh and u.t - u.t_ev <= p.stale_grace),
                 'right': (not p.use_ultrasonic) or (ev is not None and ev.right_fresh and u.t - u.t_ev <= p.stale_grace)}
        if p.search and st in ('WAIT_READY', 'SEARCH'):
            healthy = cam_ok and odo_ok and all(fresh.values())
            if st == 'WAIT_READY':
                if not healthy or not self.started:
                    return 0.0, 0.0
                self.state = 'SEARCH'
                self.search_start = u.t
                self.search_turn = 0.0
                self.emit(u.t, 'SEARCH_BEGIN')
            self.search_turn += abs(u.dyaw)
            if not healthy or (p.use_ultrasonic and ev.nearest < p.emergency_range) or self.search_turn > p.search_max_turn:
                self.safe_stop(u.t, 'search_aborted', turned=round(self.search_turn, 3))
                return 0.0, 0.0
            if u.t - self.search_start > p.search_watchdog:
                self.safe_stop(u.t, 'search_watchdog', turned=round(self.search_turn, 3))
                return 0.0, 0.0
            if u.lane is not None:
                pair = ok and u.lane.num_boundaries == 2 and abs(u.lane.lane_width-p.lane_width)<0.05
                if pair:
                    angle = u.lane.heading_error
                    self.search_speed = max(-0.4, min(0.4, -3*angle))
                    aligned = abs(angle)<0.012 and abs(u.yaw_rate)<0.06
                    self.lock_count = self.lock_count+1 if aligned else 0
                    if self.lock_count >= 5:
                        self.state = 'LANE_FOLLOW'
                        self.last_fix_x = self.x
                        self.emit(u.t, 'START', boundaries=2, heading=float(angle), frames=self.lock_count)
                        return 0.0, 0.0
                else:
                    self.lock_count = 0
                    self.search_speed = -0.45
            return 0.0, self.search_speed
        if st == 'WAIT_READY':
            if cam_ok and odo_ok and all(fresh.values()) and self.initialised:
                if ok:
                    self.ready_count += 1
                if self.started and self.ready_count >= p.ready_frames:
                    self.state = 'LANE_FOLLOW'
                    self.last_fix_x = self.x
                    self.emit(u.t, 'START', y=round(self.y, 4), psi=round(self.psi, 4),
                              frames=self.ready_count)
            else:
                self.ready_count = 0
            return self.command(0.0, dt, u, hold=True)
        for side, f in fresh.items():
            if f:
                self.stale_since.pop(side, None)
            else:
                self.stale_since.setdefault(side, u.t)
                if u.t - self.stale_since[side] >= p.stale_grace:
                    self.safe_stop(u.t, f'ultrasonic_stale_{side}')
        ages = dict(camera_age=round(u.t - u.t_camera, 3), odom_age=round(u.t - u.t_odom, 3),
                    imu_age=round(u.t - u.t_imu, 3))
        if self.persist('camera', not cam_ok and self.state != 'FINISHING'):
            self.safe_stop(u.t, 'camera_stale', **ages)
        if self.persist('odom', not odo_ok):
            self.safe_stop(u.t, 'odometry_or_imu_stale', **ages)
        emerg_range = min(p.emergency_range, p.maneuver_block_range) if self.state == 'LANE_CHANGE' else p.emergency_range
        if p.use_ultrasonic and ev is not None and ev.nearest < emerg_range and self.state != 'FINISHING':
            self.safe_stop(u.t, 'obstacle_too_close', range=round(ev.nearest, 3))
        near_finish = self.nose() > p.finish_distance - 1.0
        if self.state in ('LANE_FOLLOW', 'LANE_ACQUIRE') and not near_finish and \
                self.x - self.last_fix_x > p.lost_distance:
            self.safe_stop(u.t, 'lane_lost')
        if self.state.startswith('SAFE_STOP'):
            return self.command(0.0, dt, u, hold=True)

        if self.nose() >= p.finish_distance and self.state != 'FINISHING':
            self.state = 'FINISHING'
            self.emit(u.t, 'FINISHED')
        if self.state == 'FINISHING':
            if abs(u.v) < 0.01 and self.v_cmd == 0.0:
                self.state = 'FINISHED'
                self.emit(u.t, 'STOPPED')
            return self.command(0.0, dt, u)

        if self.state == 'LANE_FOLLOW':
            self.follow_logic(u, ev)
        elif self.state == 'LANE_CHANGE':
            if p.use_ultrasonic and not self.obstacles_done() and ev is not None and \
                    abs(self.psi) > p.maneuver_block_heading and ev.nearest < p.maneuver_block_range:
                self.safe_stop(u.t, 'target_lane_blocked_during_change', range=round(ev.nearest, 3))
            elif self.x >= self.lc['x0'] + self.lc['len']:
                self.state = 'LANE_ACQUIRE'
                self.lane = self.target
                self.lc['x_end'] = self.x
                self.last_fix_x = max(self.last_fix_x, self.x)
                self.emit(u.t, 'LANE_CHANGE_DONE')
        elif self.state == 'LANE_ACQUIRE':
            if ok and lane_idx == self.target and abs(u.lane.lateral_offset) < p.acquire_tol:
                self.state = 'LANE_FOLLOW'
                self.armed, self.arm_after_x = False, self.x + p.rearm_distance
                self.emit(u.t, 'LANE_ACQUIRED', lane_name=self.target)
            elif self.x > self.lc['x_end'] + p.acquire_distance:
                self.safe_stop(u.t, 'lane_acquire_failed')
        if self.state.startswith('SAFE_STOP'):
            return self.command(0.0, dt, u, hold=True)
        v_ref = p.lane_change_speed if self.state in ('LANE_CHANGE', 'LANE_ACQUIRE') else p.cruise_speed
        if self.state == 'LANE_FOLLOW' and self.x - self.last_fix_x > 0.25:
            v_ref *= 0.6      # camera dropout: slow down while dead-reckoning
        return self.command(v_ref, dt, u)

    def persist(self, key, stale):
        """True once `stale` has held for `stale_ticks` consecutive control ticks."""
        self.stale_count[key] = self.stale_count.get(key, 0) + 1 if stale else 0
        return self.stale_count[key] >= self.p.stale_ticks

    def follow_logic(self, u, ev):
        p = self.p
        if not p.use_ultrasonic or self.obstacles_done() or ev is None:
            return
        if not self.armed and self.x >= self.arm_after_x and not ev.left_hit and not ev.right_hit:
            self.armed = True
            self.emit(u.t, 'ARMED')
        # 'fresh' detection: the trigger is only armed after both channels have been clear
        # following the previous manoeuvre, so a persisting echo can never re-trigger.
        if ev.classification == AHEAD and self.armed:
            x_obs = self.x + p.sensor_x + ev.nearest
            # merge single-channel memories of this same object
            self.memory = [m for m in self.memory if abs(m.x - x_obs) > 0.35]
            self.memory.append(Memory(self.lane, x_obs, 'ahead'))
            self.emit(u.t, 'OBSTACLE_DETECTED', range_left=round(ev.range_left, 3),
                      range_right=round(ev.range_right, 3), obstacle_x_est=round(x_obs, 3))
            if p.num_lanes < 2:
                self.safe_stop(u.t, 'obstacle_in_single_lane')
                return
            tgt = 1 - self.lane if p.num_lanes == 2 else self.lane + (1 if self.lane + 1 < p.num_lanes else -1)
            blocked = [m for m in self.memory if m.lane == tgt and
                       (p.block_on_side_memory or m.source != 'side') and
                       self.x - 0.3 <= m.x <= x_obs + p.pass_margin]
            if blocked:
                self.safe_stop(u.t, 'target_lane_blocked', at=round(blocked[0].x, 3))
                return
            self.target = tgt
            self.lc = dict(x0=self.x, y0=self.y, y1=self.centre(tgt), len=p.lane_change_length)
            self.state = 'LANE_CHANGE'
            self.armed = False
            self.lane_changes += 1
            self.emit(u.t, 'LANE_CHANGE_START', from_lane=self.lane, to_lane=tgt,
                      range_left=round(ev.range_left, 3), range_right=round(ev.range_right, 3))
        elif ev.classification in (LEFT_ONLY, RIGHT_ONLY):
            r_hit = ev.range_left if ev.classification == LEFT_ONLY else ev.range_right
            r_other = ev.range_right if ev.classification == LEFT_ONLY else ev.range_left
            side_lane = self.lane + (1 if ev.classification == LEFT_ONLY else -1)
            if self.armed and abs(self.psi) < 0.08 and r_other - r_hit > p.side_asymmetry and 0 <= side_lane < p.num_lanes:
                x_obj = self.x + p.sensor_x + r_hit
                if not any(m.lane == side_lane and abs(m.x - x_obj) < 0.3 for m in self.memory):
                    self.memory.append(Memory(side_lane, x_obj, 'side'))
                    self.emit(u.t, 'SIDE_OBJECT', lane_name=side_lane, obstacle_x_est=round(x_obj, 3),
                              range=round(r_hit, 3))
            if r_hit < p.side_stop_range:
                self.safe_stop(u.t, 'uncertain_obstacle_close', range=round(r_hit, 3))

    def command(self, v_ref, dt, u, hold=False):
        p = self.p
        if hold:
            v_ref = 0.0
        dv = v_ref - self.v_cmd
        lim = (p.accel if dv > 0 else p.decel) * dt
        self.v_cmd += max(-lim, min(lim, dv))
        if v_ref > 0:
            self.v_int = max(-0.05, min(0.05, self.v_int + p.k_speed_i * (self.v_cmd - u.v) * dt))
        else:
            self.v_int = 0.0
        v_out = max(0.0, self.v_cmd + self.v_int) if self.v_cmd > 0 else 0.0
        if self.v_cmd < 1e-3 and v_ref == 0.0:
            self.v_cmd = 0.0
            return 0.0, 0.0
        v_eff = max(abs(u.v), abs(self.v_cmd))
        if p.controller_type == 'pure_pursuit':
            ld = max(p.lookahead_min, min(p.lookahead_max, p.lookahead_min + p.lookahead_gain * v_eff))
            x_g, y_g = self.pure_pursuit_target(ld)
            dx = x_g - self.x
            dy = y_g - self.y
            c, s = math.cos(self.psi), math.sin(self.psi)
            x_local = c * dx + s * dy
            y_local = -s * dx + c * dy
            ld2 = max(x_local * x_local + y_local * y_local, 1e-4)
            kappa_pp = 2.0 * y_local / ld2
            w = v_eff * kappa_pp
        else:
            y_ref, psi_ref, kappa = self.reference()
            ey = self.y - y_ref
            psi_des = psi_ref - math.atan(p.k_lateral * ey / (v_eff + p.v_soft))
            w = p.k_heading * wrap(psi_des - self.psi) + v_eff * kappa
        w += p.k_yaw_rate * (w - u.yaw_rate)
        w = max(-p.max_omega, min(p.max_omega, w))
        return v_out, w
