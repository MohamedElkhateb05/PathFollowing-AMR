"""Camera black-tape lane detector.

1. Inverse perspective mapping (IPM): a metric ground grid in base_footprint
   (x in [x_near, x_far], y in [-y_half, y_half]) is projected through the pinhole model
   (K from /camera/camera_info, extrinsics from TF base_footprint->camera_optical_frame)
   and the image is remapped to a bird's-eye view.
2. Dark-pixel threshold (adaptive to floor brightness) -> per-row-band tape runs whose width
   is plausible for tape -> runs linked into lines -> least-squares y = a + b x per line.
3. Lane = nearest line on each side of the robot. Outputs lateral offset, heading error,
   confidence, plus every line offset (for lane identification in Task 2) and a debug overlay.
"""
import math

import cv2
import numpy as np
import rclpy
import rclpy.executors
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from amr_interfaces.msg import LaneEstimate


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class IPM:
    """Ground-plane remap tables for a pinhole camera posed in base_footprint."""

    def __init__(self, K, R, t, x_near, x_far, y_half, res, size):
        self.xs = np.arange(x_far, x_near, -res)          # rows: far -> near
        self.ys = np.arange(y_half, -y_half, -res)        # cols: left -> right
        X, Y = np.meshgrid(self.xs, self.ys, indexing='ij')
        P = np.stack([X, Y, np.zeros_like(X)], -1).reshape(-1, 3)
        C = (P - t) @ R                                     # = R^T (P - t)
        z = C[:, 2]
        u = K[0, 0] * C[:, 0] / z + K[0, 2]
        v = K[1, 1] * C[:, 1] / z + K[1, 2]
        ok = (z > 0.05) & (u >= 0) & (u < size[0] - 1) & (v >= 0) & (v < size[1] - 1)
        u[~ok], v[~ok] = -1, -1
        self.map_u = u.reshape(X.shape).astype(np.float32)
        self.map_v = v.reshape(X.shape).astype(np.float32)
        self.valid = ok.reshape(X.shape)
        self.K, self.R, self.t, self.res = K, R, t, res

    def warp(self, gray):
        return cv2.remap(gray, self.map_u, self.map_v, cv2.INTER_LINEAR, borderValue=255)

    def project(self, pts):
        C = (np.asarray(pts, float) - self.t) @ self.R
        C = C[C[:, 2] > 0.05]
        return np.stack([self.K[0, 0] * C[:, 0] / C[:, 2] + self.K[0, 2],
                         self.K[1, 1] * C[:, 1] / C[:, 2] + self.K[1, 2]], 1)


def open2x2(mask):
    """Morphological opening with a 2x2 square and no shift. cv2.morphologyEx anchors an even
    kernel at its centre for both passes, which moves the result by one cell (+5 mm at 5 mm/cell)."""
    k = np.ones((2, 2), np.uint8)
    return cv2.dilate(cv2.erode(mask, k, anchor=(0, 0)), k, anchor=(1, 1))


def extract_lines(mask, xs, ys, tape_w, bands=10, gate=0.09, min_pts=3):
    """Return list of (a, b, n_pts, points) for lines y = a + b x in metres."""
    res = abs(ys[1] - ys[0])
    edges = np.linspace(0, mask.shape[0], bands + 1).astype(int)
    pts_by_band = []
    for i in range(bands - 1, -1, -1):                     # near -> far
        r0, r1 = edges[i], edges[i + 1]
        prof = mask[r0:r1].mean(axis=0)
        on = prof > 0.3
        runs, j = [], 0
        while j < len(on):
            if on[j]:
                k = j
                while k < len(on) and on[k]:
                    k += 1
                w = (k - j) * res
                if 0.4 * tape_w <= w <= 4.0 * tape_w:
                    cols = np.arange(j, k)
                    runs.append(float(np.average(ys[cols], weights=prof[j:k])))
                j = k
            else:
                j += 1
        pts_by_band.append((float(xs[(r0 + r1) // 2]), runs))
    tracks = []
    for x, runs in pts_by_band:
        for y in runs:
            best, bd = None, gate
            for tr in tracks:
                (x0, y0) = tr[-1]
                pred = y0
                if len(tr) >= 2:
                    (xa, ya), (xb, yb) = tr[-2], tr[-1]
                    pred = yb + (yb - ya) / max(xb - xa, 1e-6) * (x - xb)
                if abs(pred - y) < bd and tr[-1][0] != x:
                    best, bd = tr, abs(pred - y)
            if best is None:
                tracks.append([(x, y)])
            else:
                best.append((x, y))
    lines = []
    for tr in tracks:
        if len(tr) < min_pts:
            continue
        P = np.array(tr)
        b, a = np.polyfit(P[:, 0], P[:, 1], 1)
        if np.max(np.abs(P[:, 1] - (a + b * P[:, 0]))) > 0.04 or abs(b) > 1.0:
            continue
        lines.append((float(a), float(b), len(tr), P))
    lines.sort(key=lambda L: L[0])
    return lines


def lane_from_lines(lines, lane_width, width_tol=0.08):
    """Pick the current lane's boundaries; return dict or None."""
    if not lines:
        return None
    left = [L for L in lines if L[0] > 0]
    right = [L for L in lines if L[0] <= 0]
    lb = min(left, key=lambda L: L[0]) if left else None
    rb = max(right, key=lambda L: L[0]) if right else None
    used = [L for L in (lb, rb) if L is not None]
    slope = float(np.average([L[1] for L in used], weights=[L[2] for L in used]))
    psi = -math.atan(slope)
    support = min(1.0, sum(L[2] for L in used) / 12.0)
    if lb and rb:
        width = (lb[0] - rb[0]) * math.cos(psi)
        if abs(width - lane_width) <= width_tol:
            centre, conf, nb = (lb[0] + rb[0]) / 2, support, 2
        else:     # implausible pair: trust the stronger line
            strong = max(used, key=lambda L: L[2])
            centre = strong[0] - lane_width / 2 / math.cos(psi) if strong is lb else strong[0] + lane_width / 2 / math.cos(psi)
            conf, nb, width = 0.3 * support, 1, lane_width
    else:
        one = lb or rb
        centre = one[0] - lane_width / 2 / math.cos(psi) if one is lb else one[0] + lane_width / 2 / math.cos(psi)
        conf, nb, width = 0.6 * support, 1, lane_width
    al = lb[0] if lb else centre + lane_width / 2
    ar = rb[0] if rb else centre - lane_width / 2
    return dict(offset=-centre * math.cos(psi), psi=psi, conf=conf, nb=nb, width=width, centre=centre,
                slope=slope, lines_left=sum(1 for L in lines if L[0] > al + 0.2),
                lines_right=sum(1 for L in lines if L[0] < ar - 0.2))


class LaneDetector(Node):
    def __init__(self):
        super().__init__('lane_detector')
        p = self.declare_parameter
        self.lane_width = p('lane_width', 0.40).value
        self.tape_width = p('tape_width', 0.019).value
        self.x_near, self.x_far = p('roi_x_near', 0.30).value, p('roi_x_far', 1.20).value
        self.y_half, self.res = p('roi_y_half', 0.70).value, p('ipm_resolution', 0.005).value
        self.dark_abs, self.dark_rel = p('dark_threshold', 90).value, p('dark_relative', 0.55).value
        # Added to cx, cy. Gazebo publishes cx = W/2, cy = H/2 (pixel-corner convention); the IPM
        # remap uses OpenCV pixel centres, so the simulation needs -0.5. A real calibration needs 0.
        self.pp_shift = p('principal_point_shift', 0.0).value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.bridge = CvBridge()
        self.ipm = None
        self.K = None
        self.tfb = Buffer()
        TransformListener(self.tfb, self)
        self.pub = self.create_publisher(LaneEstimate, '/lane/estimate', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug_image', qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)
        self.K[0, 2] += self.pp_shift
        self.K[1, 2] += self.pp_shift
        self.size = (m.width, m.height)

    def ensure_ipm(self, frame):
        if self.ipm is not None or self.K is None:
            return self.ipm is not None
        try:
            tf = self.tfb.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001 - wait for static TF
            self.get_logger().info(f'waiting for TF {self.base_frame}->{frame}: {e}', throttle_duration_sec=2.0)
            return False
        tr = tf.transform.translation
        self.ipm = IPM(self.K, quat_to_R(tf.transform.rotation), np.array([tr.x, tr.y, tr.z]),
                       self.x_near, self.x_far, self.y_half, self.res, self.size)
        self.get_logger().info(f'IPM ready: camera at {tr.x:.3f},{tr.y:.3f},{tr.z:.3f}')
        return True

    def on_image(self, m):
        if not self.ensure_ipm(m.header.frame_id or 'camera_optical_frame'):
            return
        img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        bird = self.ipm.warp(gray)
        valid = self.ipm.valid
        med = float(np.median(bird[valid])) if valid.any() else 128.0
        thr = min(self.dark_abs, self.dark_rel * med)
        mask = ((bird < thr) & valid).astype(np.uint8)
        mask = open2x2(mask)
        lines = extract_lines(mask, self.ipm.xs, self.ipm.ys, self.tape_width)
        lane = lane_from_lines(lines, self.lane_width)
        out = LaneEstimate()
        out.header = m.header
        out.header.frame_id = self.base_frame
        out.line_offsets = [float(L[0]) for L in lines]
        if lane:
            out.valid = lane['conf'] > 0.0
            out.confidence = float(lane['conf'])
            out.lateral_offset, out.heading_error = float(lane['offset']), float(lane['psi'])
            out.lane_width, out.num_boundaries = float(lane['width']), lane['nb']
            out.lines_left, out.lines_right = lane['lines_left'], lane['lines_right']
        self.pub.publish(out)
        if self.pub_dbg.get_subscription_count() > 0:
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(self.debug(img, mask, lines, lane), 'bgr8'))

    def debug(self, img, mask, lines, lane):
        vis = img.copy()
        for L in lines:
            xs = np.linspace(self.x_near, self.x_far, 10)
            uv = self.ipm.project(np.stack([xs, L[0] + L[1] * xs, 0 * xs], 1)).astype(np.int32)
            cv2.polylines(vis, [uv], False, (0, 255, 0), 2)
        if lane:
            xs = np.linspace(self.x_near, self.x_far, 10)
            uv = self.ipm.project(np.stack([xs, lane['centre'] + lane['slope'] * xs, 0 * xs], 1)).astype(np.int32)
            cv2.polylines(vis, [uv], False, (255, 255, 0), 1)
            txt = f"e={lane['offset']:+.3f}m psi={math.degrees(lane['psi']):+.1f} c={lane['conf']:.2f} n={len(lines)}"
        else:
            txt = 'NO LANE'
        cv2.putText(vis, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        inset = cv2.resize(mask * 255, (vis.shape[1] // 4, vis.shape[0] // 3), interpolation=cv2.INTER_NEAREST)
        vis[-inset.shape[0]:, -inset.shape[1]:] = cv2.cvtColor(inset, cv2.COLOR_GRAY2BGR)
        return vis


def main():
    rclpy.init()
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
