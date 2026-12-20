"""Run evaluator (SIM TRUTH, scoring/diagnostics only).

Records truth, odometry, plan, ranges and behaviour events, then scores the run:
finish time (nose crosses x=0 -> x=L), lane error while LANE_FOLLOW, wheel/tape contact events
(outer vs divider, commanded lane change or not), full-footprint vs outer tape, collisions,
minimum obstacle clearance, lane sequence and lane-change trigger positions.
Writes <run_dir>/{trace.csv, events.json, result.json, debug_*.png} and exits.
"""
import csv
import json
import math
import os

import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Range
from std_msgs.msg import String

from amr_sim.geom import box, distance, intersects, rect


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluator')
        p = self.declare_parameter
        self.scene = json.load(open(p('scene_file', '').value))
        self.run_dir = p('run_dir', '/tmp/amr_run').value
        self.timeout = p('timeout', 120.0).value
        self.label = p('label', '').value
        self.trig_range = p('detect_range', 1.2).value
        os.makedirs(self.run_dir, exist_ok=True)
        self.rows, self.events = [], []
        self.odom = (math.nan,) * 3
        self.odom_stamp = math.nan
        self.state, self.ref = 'UNKNOWN', (math.nan, math.nan)
        self.rng = {'left': math.inf, 'right': math.inf}
        self.t0 = None
        self.still = 0.0
        self.snap = {}
        self.record = p('record_video', False).value
        self.writer = None
        self.estimate = {}
        self.create_subscription(String, '/behavior/estimate', self.on_estimate, 10)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_truth, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/behavior/state', self.on_state, 10)
        self.create_subscription(String, '/behavior/events', self.on_event, 50)
        self.create_subscription(PointStamped, '/behavior/reference', self.on_ref, 20)
        for s in ('left', 'right'):
            self.create_subscription(Range, f'/ultrasonic/{s}', lambda m, s=s: self.rng.__setitem__(s, m.range),
                                     qos_profile_sensor_data)
        self.create_subscription(Image, '/lane/debug_image', self.on_debug, qos_profile_sensor_data)
        self.done = False

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        self.odom_stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_state(self, m):
        self.state = m.data

    def on_ref(self, m):
        self.ref = (m.point.x, m.point.y)

    def on_event(self, m):
        ev = json.loads(m.data)
        if self.rows:
            r = self.rows[-1]
            ev['truth_x'], ev['truth_y'] = r['x'], r['y']
            ev['truth_nose_x'] = r['x'] + math.cos(r['yaw']) * self.scene['geometry']['footprint']['x_max']
        ev['sim_t'] = self.now()
        self.events.append(ev)

    def on_estimate(self, msg):
        data = json.loads(msg.data)
        self.estimate = dict(zip(('px','py','ph','ex','ey','eh'), data['prior'] + data['pose']))
        self.estimate.update(est_stamp=data.get('stamp'), cam_stamp=data.get('camera_stamp'),
                             camera_used=data['camera_used'], pxx=data['covariance'][0][0],
                             pxy=data['covariance'][0][1], pyy=data['covariance'][1][1],
                             phh=data['covariance'][2][2], pyh=data['covariance'][1][2])

    def on_debug(self, m):
        if not self.rows:
            return
        x, st = self.rows[-1]['x'], self.state
        key = None
        if 'follow' not in self.snap and st == 'LANE_FOLLOW' and x > 1.5:
            key = 'follow'
        elif 'change' not in self.snap and st == 'LANE_CHANGE' and self.lc_progress() > 0.5:
            key = 'change'
        if st == 'SEARCH' and 'search' not in self.snap:
            key = 'search'
        if self.done:
            return
        if key or self.record:
            import cv2
            from cv_bridge import CvBridge
            img = CvBridge().imgmsg_to_cv2(m, 'bgr8')
            if self.record:
                frame = cv2.copyMakeBorder(img, 0, 38, 0, 0, cv2.BORDER_CONSTANT)
                if self.writer is None:
                    self.writer = cv2.VideoWriter(os.path.join(self.run_dir, 'camera.mp4'),
                                                 cv2.VideoWriter_fourcc(*'mp4v'), 20, frame.shape[1::-1])
                    if not self.writer.isOpened():
                        raise RuntimeError('video writer unavailable')
                label = f"Task {self.scene['task']}   {self.now():.1f}s   {st}   {self.scene['lane_width']:.2f} m lane"
                cv2.putText(frame, label, (8, frame.shape[0]-12), 0, 0.52, (220,250,255), 1, cv2.LINE_AA)
                self.writer.write(frame)
            if not key:
                return
            path = os.path.join(self.run_dir, f'debug_{key}.png')
            cv2.imwrite(path, img)
            self.snap[key] = path

    def lc_progress(self):
        starts = [e for e in self.events if e['event'] == 'LANE_CHANGE_START']
        if not starts or not self.rows:
            return 0.0
        return self.rows[-1]['x'] - starts[-1]['truth_x']

    def on_truth(self, m):
        if self.done:
            return
        t = self.now()
        if self.t0 is None:
            self.t0 = t
        pp, tw = m.pose.pose, m.twist.twist
        # *_stamp columns are message header times (sim clock) for time-aligned comparisons;
        # t is the receive time used by the scoring below (unchanged).
        row = dict(t=t, truth_stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                   odom_stamp=self.odom_stamp, x=pp.position.x, y=pp.position.y, yaw=yaw_of(pp.orientation),
                   v=math.hypot(tw.linear.x, tw.linear.y), ox=self.odom[0], oy=self.odom[1],
                   oyaw=self.odom[2], state=self.state, ref_x=self.ref[0], ref_y=self.ref[1],
                   r_left=self.rng['left'], r_right=self.rng['right'])
        for name in 'est_stamp cam_stamp px py ph ex ey eh camera_used pxx pxy pyy phh pyh'.split():
            row[name] = self.estimate.get(name, math.nan)
        self.rows.append(row)
        self.still = self.still + 0.02 if row['v'] < 0.01 else 0.0
        end = None
        if self.state == 'FINISHED' and self.still > 0.5:
            end = 'finished'
        elif self.state.startswith('SAFE_STOP') and self.still > 1.0:
            end = 'safe_stop'
        elif t - self.t0 > self.timeout:
            end = 'timeout'
        if end:
            self.finish(end)

    # ------------------------------------------------------------------ scoring
    def finish(self, end):
        self.done = True
        if self.writer is not None:
            self.writer.release()
        res = score(self.scene, self.rows, self.events, end, self.trig_range)
        res['label'] = self.label
        res['debug_images'] = self.snap
        with open(os.path.join(self.run_dir, 'trace.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
            w.writeheader()
            w.writerows(self.rows)
        json.dump(self.events, open(os.path.join(self.run_dir, 'events.json'), 'w'), indent=1)
        json.dump(res, open(os.path.join(self.run_dir, 'result.json'), 'w'), indent=1)
        self.get_logger().info('RESULT ' + json.dumps({k: res[k] for k in (
            'success', 'clean', 'end', 'finish_time', 'wheel_tape_contacts', 'collisions')}))
        raise SystemExit(0)


def onsets(flags):
    return int(sum(1 for a, b in zip([False] + flags[:-1], flags) if b and not a))


def score(scene, rows, events, end, trig_range):
    g = scene['geometry']
    fp, L, tw = g['footprint'], scene['length'], scene['tape_width']
    r, half_track, ww = g['wheel_radius'], g['wheel_separation'] / 2, g['wheel_width']
    patch = 0.5 * math.sqrt(2 * r * 0.0015) + 0.005    # tyre contact half-length (~1.5 mm squash)
    tapes = {tp['name']: (tp, rect(L / 2, tp['y'], 0, -L / 2, L / 2, tw / 2)) for tp in scene['tapes']}
    obst = {o['name']: box(o) for o in scene['obstacles']}
    outer_y = sorted(tp['y'] for tp in scene['tapes'] if tp['kind'] == 'outer')
    centers = [ln['center_y'] for ln in scene['lanes']]
    divider_ys = [tp['y'] for tp in scene['tapes'] if tp['kind'] == 'divider']
    wheel_flags = {(w, n): [] for w in ('left', 'right') for n in tapes}
    fp_outer, fp_out_road, coll = [], [], []
    clear = {n: math.inf for n in obst}
    lat_err, lane_seq, t_start, t_finish = [], [], None, None
    commanded = []
    max_intrusion = 0.0
    for row in rows:
        x, y, yaw = row['x'], row['y'], row['yaw']
        c, s = math.cos(yaw), math.sin(yaw)
        nose = x + c * fp['x_max']
        if t_start is None and nose > 0.005:
            t_start = row['t']
        if t_finish is None and nose >= L:
            t_finish = row['t']
        commanded.append(row['state'] in ('LANE_CHANGE', 'LANE_ACQUIRE'))
        for w, sg in (('left', 1), ('right', -1)):
            wx, wy = x - s * sg * half_track, y + c * sg * half_track
            pw = rect(wx, wy, yaw, -patch, patch, ww / 2)
            for n, (_, poly) in tapes.items():
                wheel_flags[(w, n)].append(intersects(pw, poly))
        foot = rect(x, y, yaw, fp['x_min'], fp['x_max'], fp['half_width'])
        in_track = 0 <= nose and x + c * fp['x_min'] <= L
        touch = any(intersects(foot, tapes[n][1]) for n in tapes if tapes[n][0]['kind'] == 'outer')
        fp_outer.append(touch and in_track)
        lo, hi = foot[:, 1].min(), foot[:, 1].max()
        intr = max(outer_y[0] + tw / 2 - lo, hi - (outer_y[1] - tw / 2), 0.0) if in_track else 0.0
        max_intrusion = max(max_intrusion, intr)
        fp_out_road.append(in_track and (lo < outer_y[0] or hi > outer_y[1]))
        hit = False
        for n, ob in obst.items():
            d = distance(foot, ob)
            clear[n] = min(clear[n], d)
            hit |= d <= 0.0
        coll.append(hit)
        if row['state'] == 'LANE_FOLLOW' and in_track:
            lat_err.append(min((y - cy for cy in centers), key=abs))
        lane = min(range(len(centers)), key=lambda i: abs(y - centers[i]))
        if in_track and (not lane_seq or lane_seq[-1] != lane):
            # require the robot centre to be well inside the new lane (hysteresis)
            if not divider_ys or min(abs(y - d) for d in divider_ys) > 0.08:
                lane_seq.append(lane)
    contacts = {}
    for (w, n), fl in wheel_flags.items():
        kind = tapes[n][0]['kind']
        cmd = [a and b for a, b in zip(fl, commanded)]
        unc = [a and not b for a, b in zip(fl, commanded)]
        contacts.setdefault(n, {'kind': kind, 'events': 0, 'during_commanded_lane_change': 0,
                                'outside_lane_change': 0})
        contacts[n]['events'] += onsets(fl)
        contacts[n]['during_commanded_lane_change'] += onsets(cmd)
        contacts[n]['outside_lane_change'] += onsets(unc)
    outer_wheel = sum(v['events'] for v in contacts.values() if v['kind'] == 'outer')
    divider_wheel = sum(v['events'] for v in contacts.values() if v['kind'] == 'divider')
    div_uncommanded = sum(v['outside_lane_change'] for v in contacts.values() if v['kind'] == 'divider')
    names = [ln['name'] for ln in scene['lanes']]
    seq = [names[i] for i in lane_seq]
    trig = [{k: e.get(k) for k in ('event', 'sim_t', 'truth_x', 'truth_y', 'truth_nose_x', 'odom_x', 'range_left',
                                   'range_right', 'from_lane', 'to_lane', 'reason')}
            for e in events if e['event'] in ('OBSTACLE_DETECTED', 'LANE_CHANGE_START', 'LANE_ACQUIRED',
                                               'FINISHED') or e['event'].startswith('SAFE_STOP')]
    first_range = {}
    for row in rows:
        for ch in ('left', 'right'):
            if ch not in first_range and row[f'r_{ch}'] < trig_range:
                first_range[ch] = {'t': row['t'], 'truth_x': row['x']}
    lane_err = np.abs(np.array(lat_err)) if lat_err else np.array([math.nan])
    finished = t_finish is not None and end == 'finished'
    # lane sequence expectation adapts to obstacle removal (no obstacle -> no switch)
    exp_seq = [names[scene['start_lane']]]
    for ob in sorted(scene['obstacles'], key=lambda o: o['x']):
        cur = names.index(exp_seq[-1])
        if ob['lane'] == cur and len(names) > 1:
            exp_seq.append(names[1 - cur])
    success = bool(finished and not any(coll) and not any(fp_out_road) and seq == exp_seq)
    res = {
        'end': end, 'success': success,
        'clean': bool(success and outer_wheel == 0 and not any(fp_outer) and div_uncommanded == 0),
        'finish_time': (t_finish - t_start) if (finished and t_start is not None) else None,
        'lane_sequence': seq, 'expected_lane_sequence': exp_seq,
        'lane_error_rms': float(np.sqrt(np.nanmean(lane_err ** 2))),
        'lane_error_max': float(np.nanmax(lane_err)),
        'wheel_tape_contacts': {'outer': outer_wheel, 'divider': divider_wheel,
                                'divider_outside_commanded_change': div_uncommanded},
        'tape_contact_detail': contacts,
        'footprint_outer_tape_contact_events': onsets(fp_outer),
        'footprint_max_intrusion_into_outer_tape_m': round(max_intrusion, 4),
        'footprint_left_road': bool(any(fp_out_road)),
        'collisions': onsets(coll),
        'min_obstacle_clearance_m': {k: round(v, 4) for k, v in clear.items()},
        'first_range_below_detect_range': first_range,
        'events': trig,
        'final_x': rows[-1]['x'] if rows else None,
        'scoring_notes': [
            'Wheel/tape contact = tyre contact patch overlapping a tape strip; one event per onset.',
            'Divider contacts during a commanded lane change are logged separately; whether they '
            'count as brief 7.2 "touched the tape" points is a TA decision (crossing is unavoidable).',
            'Finish time = nose crossing x=0 to nose crossing x=L (truth).'],
    }
    return res


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
