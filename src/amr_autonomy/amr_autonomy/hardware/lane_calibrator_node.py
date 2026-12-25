"""Interactive ground-plane extrinsic + dark-tape lane calibration node inside amr_autonomy.hardware."""
from __future__ import annotations

import math
import os
from typing import List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from amr_autonomy.hardware.calibration_io import (
    DEFAULT_EXTRINSIC_FILENAME,
    ExtrinsicCalibration,
    default_user_calibration_path,
    lane_ground_rectangle_points,
    load_extrinsic_yaml,
    pose_from_optical_Rt,
    resolve_calibration_path,
    save_extrinsic_yaml,
    solve_ground_plane_extrinsics,
)
from amr_autonomy.hardware.lane_vision_core import (
    IPM,
    extract_lines,
    render_bev_dashboard,
    render_camera_overlay,
    segment_dark_tape,
    snap_click_to_dark_tape,
    solve_lane_centering,
)

POINT_LABELS = [
    '1/4: NEAR-LEFT tape',
    '2/4: NEAR-RIGHT tape',
    '3/4: FAR-RIGHT tape',
    '4/4: FAR-LEFT tape',
]
THRESHOLD_MODES = ['hybrid', 'sim_median', 'fixed']


class LaneCalibratorNode(Node):
    def __init__(self):
        super().__init__('lane_calibrator_node')
        p = self.declare_parameter
        self.image_topic = str(p('image_topic', '/camera/image_raw').value)
        self.camera_info_topic = str(p('camera_info_topic', '/camera/camera_info').value)
        self.base_frame = str(p('base_frame', 'base_footprint').value)
        self.camera_frame = str(p('camera_frame', 'camera_optical_frame').value)

        self.lane_width = float(p('lane_width', 0.40).value)
        self.tape_width = float(p('tape_width', 0.019).value)
        self.cal_x_near = float(p('cal_x_near', 0.35).value)
        self.cal_x_far = float(p('cal_x_far', 0.95).value)

        self.roi_x_near = float(p('roi_x_near', 0.30).value)
        self.roi_x_far = float(p('roi_x_far', 1.20).value)
        self.roi_y_half = float(p('roi_y_half', 0.70).value)
        self.ipm_res = float(p('ipm_resolution', 0.005).value)

        self.threshold_mode = str(p('threshold_mode', 'hybrid').value).lower()
        self.dark_threshold = int(p('dark_threshold', 95).value)
        self.dark_relative = float(p('dark_relative', 0.58).value)
        self.local_contrast = int(p('local_contrast', 28).value)
        self.bg_blur_px = int(p('bg_blur_px', 31).value)
        self.snap_to_tape = bool(p('snap_to_tape', True).value)
        self.load_existing = bool(p('load_existing', False).value)
        self.show_gui = bool(p('show_gui', True).value)
        self.preset_points = list(p('preset_image_points', [0.0]).value)

        out_param = str(p('output_file', '').value)
        self.output_file = (
            os.path.expanduser(out_param)
            if out_param
            else str(default_user_calibration_path(DEFAULT_EXTRINSIC_FILENAME))
        )

        self.K: Optional[np.ndarray] = None
        self.D: np.ndarray = np.zeros(5, dtype=np.float64)
        self.image_size: Optional[Tuple[int, int]] = None
        self.latest_img: Optional[np.ndarray] = None
        self.clicked_pts: List[Tuple[float, float]] = []

        self.R_opt: Optional[np.ndarray] = None
        self.t_opt: Optional[np.ndarray] = None
        self.reproj_err: float = 0.0
        self.ipm: Optional[IPM] = None
        self.status_msg = 'Click the 4 black-tape calibration corners on the left panel.'

        self.win_name = 'AMR Lane & Extrinsic Camera Calibrator'
        self.gui_ready = False
        self.left_panel_width = 640

        if len(self.preset_points) == 8:
            self.clicked_pts = [
                (float(self.preset_points[i]), float(self.preset_points[i + 1]))
                for i in range(0, 8, 2)
            ]

        self.bridge = CvBridge()
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self._on_image, qos_profile_sensor_data)

        self.get_logger().info(
            f'Lane calibrator ready: lane_width={self.lane_width:.2f}m, '
            f'cal_x=[{self.cal_x_near:.2f}, {self.cal_x_far:.2f}]m -> {self.output_file}'
        )
        self.get_logger().info(
            'Controls: click 4 tape corners | [L]=load saved pose to tune thresholds | '
            '[S]=save YAML | [T]=toggle tape-snap | [U]=undo click | [R]=reset | [Q]=quit'
        )
        if self.load_existing:
            self._load_existing_calibration()

    def _load_existing_calibration(self) -> bool:
        path = resolve_calibration_path(self.output_file, DEFAULT_EXTRINSIC_FILENAME)
        if path is None:
            path = resolve_calibration_path('auto', DEFAULT_EXTRINSIC_FILENAME)
        if path is None:
            self.status_msg = 'No saved camera_extrinsics.yaml found to load.'
            self.get_logger().warn(self.status_msg)
            return False
        ext = load_extrinsic_yaml(path)
        self.R_opt = ext.optical_R
        self.t_opt = ext.optical_t
        self.reproj_err = ext.reprojection_error_px
        self.lane_width = ext.lane_width
        self.tape_width = ext.tape_width
        self.cal_x_near = ext.cal_x_near
        self.cal_x_far = ext.cal_x_far
        self.roi_x_near = ext.roi_x_near
        self.roi_x_far = ext.roi_x_far
        self.roi_y_half = ext.roi_y_half
        self.ipm_res = ext.ipm_resolution
        self.threshold_mode = ext.threshold_mode
        self.dark_threshold = ext.dark_threshold
        self.dark_relative = ext.dark_relative
        self.local_contrast = ext.local_contrast
        self.bg_blur_px = ext.bg_blur_px
        self.clicked_pts = [(float(pt[0]), float(pt[1])) for pt in ext.image_points_px[:4]]
        if self.K is not None and self.image_size is not None:
            self.ipm = IPM(
                self.K, self.R_opt, self.t_opt,
                self.roi_x_near, self.roi_x_far, self.roi_y_half, self.ipm_res, self.image_size,
            )
        if self.gui_ready:
            m_idx = THRESHOLD_MODES.index(self.threshold_mode) if self.threshold_mode in THRESHOLD_MODES else 0
            cv2.setTrackbarPos('Mode(0:H 1:M 2:F)', self.win_name, m_idx)
            cv2.setTrackbarPos('DarkMax', self.win_name, int(np.clip(self.dark_threshold, 10, 220)))
            cv2.setTrackbarPos('RelPct', self.win_name, int(np.clip(round(self.dark_relative * 100), 20, 95)))
            cv2.setTrackbarPos('Contrast', self.win_name, int(np.clip(self.local_contrast, 0, 120)))
            cv2.setTrackbarPos('BlurPx', self.win_name, int(np.clip(self.bg_blur_px, 7, 81)))
        self.status_msg = f'Loaded {path.name} — adjust sliders & press [S] to SAVE!'
        self.get_logger().info(self.status_msg)
        return True

    def _init_gui(self):
        if self.gui_ready or not self.show_gui:
            return
        cv2.namedWindow(self.win_name, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(self.win_name, self._on_mouse)
        mode_idx = THRESHOLD_MODES.index(self.threshold_mode) if self.threshold_mode in THRESHOLD_MODES else 0
        cv2.createTrackbar('Mode(0:H 1:M 2:F)', self.win_name, mode_idx, 2, lambda _v: None)
        cv2.createTrackbar('DarkMax', self.win_name, int(np.clip(self.dark_threshold, 10, 220)), 220, lambda _v: None)
        cv2.createTrackbar('RelPct', self.win_name, int(np.clip(round(self.dark_relative * 100), 20, 95)), 95, lambda _v: None)
        cv2.createTrackbar('Contrast', self.win_name, int(np.clip(self.local_contrast, 0, 120)), 120, lambda _v: None)
        cv2.createTrackbar('BlurPx', self.win_name, int(np.clip(self.bg_blur_px, 7, 81)), 81, lambda _v: None)
        self.gui_ready = True

    def _read_trackbars(self):
        if not self.gui_ready:
            return
        m_idx = cv2.getTrackbarPos('Mode(0:H 1:M 2:F)', self.win_name)
        self.threshold_mode = THRESHOLD_MODES[int(np.clip(m_idx, 0, 2))]
        self.dark_threshold = max(10, cv2.getTrackbarPos('DarkMax', self.win_name))
        self.dark_relative = max(20, cv2.getTrackbarPos('RelPct', self.win_name)) / 100.0
        self.local_contrast = max(0, cv2.getTrackbarPos('Contrast', self.win_name))
        blur = max(7, cv2.getTrackbarPos('BlurPx', self.win_name))
        self.bg_blur_px = blur if blur % 2 == 1 else blur + 1

    def _on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) >= 4 else np.zeros(5)
        self.image_size = (int(msg.width), int(msg.height))
        if self.R_opt is not None and self.t_opt is not None and self.ipm is None:
            self.ipm = IPM(
                self.K, self.R_opt, self.t_opt,
                self.roi_x_near, self.roi_x_far, self.roi_y_half, self.ipm_res, self.image_size,
            )
        elif len(self.clicked_pts) == 4 and self.ipm is None:
            self._solve_extrinsics()

    def _on_mouse(self, event, x, y, _flags, _param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if x >= self.left_panel_width or self.latest_img is None:
            return
        if len(self.clicked_pts) >= 4:
            self.status_msg = 'Already have 4 points. Press [R] to reset or [U] to undo last.'
            return

        u, v = float(x), float(y)
        snapped = False
        if self.snap_to_tape:
            u, v, snapped = snap_click_to_dark_tape(self.latest_img, u, v)
        self.clicked_pts.append((u, v))
        self.get_logger().info(
            f'Point {len(self.clicked_pts)}/4 set at ({u:.1f}, {v:.1f})'
            + (' [snapped to tape]' if snapped else ' [raw click]')
        )
        if len(self.clicked_pts) == 4:
            self._solve_extrinsics()

    def _solve_extrinsics(self) -> bool:
        if self.K is None or self.image_size is None or len(self.clicked_pts) != 4:
            self.status_msg = 'Waiting for /camera/camera_info and 4 clicked points.'
            return False
        ground_pts = lane_ground_rectangle_points(self.cal_x_near, self.cal_x_far, self.lane_width)
        try:
            R_opt, t_opt, reproj = solve_ground_plane_extrinsics(
                self.clicked_pts, ground_pts, self.K, self.D
            )
        except Exception as e:
            self.status_msg = f'PnP failed: {e}. Press [R] and re-click carefully.'
            self.get_logger().error(self.status_msg)
            return False

        self.R_opt = R_opt
        self.t_opt = t_opt
        self.reproj_err = reproj
        self.ipm = IPM(
            self.K, R_opt, t_opt,
            self.roi_x_near, self.roi_x_far, self.roi_y_half, self.ipm_res, self.image_size,
        )
        pose = pose_from_optical_Rt(R_opt, t_opt)
        self.status_msg = (
            f'Solved! cam=({pose["x"]:.3f},{pose["y"]:+.3f},{pose["z"]:.3f})m '
            f'pitch={math.degrees(pose["pitch"]):.1f}deg roll={math.degrees(pose["roll"]):+.1f}deg '
            f'err={reproj:.2f}px | Press [S] to SAVE'
        )
        self.get_logger().info(self.status_msg)
        return True

    def _save(self) -> bool:
        if self.R_opt is None or self.t_opt is None or self.image_size is None:
            self.status_msg = 'Cannot save yet: click all 4 lane calibration points first.'
            return False
        ground_pts = lane_ground_rectangle_points(self.cal_x_near, self.cal_x_far, self.lane_width)
        calib = ExtrinsicCalibration(
            image_width=self.image_size[0],
            image_height=self.image_size[1],
            optical_R=self.R_opt,
            optical_t=self.t_opt,
            lane_width=self.lane_width,
            tape_width=self.tape_width,
            cal_x_near=self.cal_x_near,
            cal_x_far=self.cal_x_far,
            roi_x_near=self.roi_x_near,
            roi_x_far=self.roi_x_far,
            roi_y_half=self.roi_y_half,
            ipm_resolution=self.ipm_res,
            threshold_mode=self.threshold_mode,
            dark_threshold=self.dark_threshold,
            dark_relative=self.dark_relative,
            local_contrast=self.local_contrast,
            bg_blur_px=self.bg_blur_px,
            base_frame=self.base_frame,
            camera_frame=self.camera_frame,
            reprojection_error_px=self.reproj_err,
            image_points_px=[[float(u), float(v)] for u, v in self.clicked_pts],
            ground_points_m=ground_pts.tolist(),
            calibrated=True,
        )
        saved = save_extrinsic_yaml(calib, self.output_file, write_geometry_snippet=True)
        self.status_msg = f'SAVED to {saved} (+ geometry_camera_snippet.yaml)!'
        self.get_logger().info(self.status_msg)
        return True

    def _on_image(self, msg: Image):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.latest_img = img
        h, w = img.shape[:2]
        self.left_panel_width = w
        if self.image_size is None:
            self.image_size = (w, h)

        if len(self.preset_points) == 8 and self.ipm is not None and not self.show_gui:
            self._save()
            rclpy.shutdown()
            return

        if not self.show_gui:
            return

        self._init_gui()
        self._read_trackbars()

        if self.ipm is not None:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            bird_gray = self.ipm.warp(gray)
            bird_bgr = self.ipm.warp(img)
            mask = segment_dark_tape(
                bird_gray, self.ipm.valid,
                mode=self.threshold_mode,
                dark_threshold=self.dark_threshold,
                dark_relative=self.dark_relative,
                local_contrast=self.local_contrast,
                bg_blur_px=self.bg_blur_px,
                bird_bgr=bird_bgr,
            )
            lines = extract_lines(
                mask, self.ipm.xs, self.ipm.ys,
                tape_width=self.tape_width,
                valid=self.ipm.valid,
            )
            result = solve_lane_centering(lines, lane_width=self.lane_width)
            left_vis = render_camera_overlay(img, self.ipm, mask, lines, result)
            bev_vis = render_bev_dashboard(bird_bgr, self.ipm, mask, lines, result)
            bev_scale = h / float(bev_vis.shape[0])
            bev_w = max(220, int(round(bev_vis.shape[1] * bev_scale)))
            right_vis = cv2.resize(bev_vis, (bev_w, h), interpolation=cv2.INTER_NEAREST)
        else:
            left_vis = img.copy()
            right_vis = np.full((h, 320, 3), (28, 28, 32), dtype=np.uint8)
            prompt_idx = min(len(self.clicked_pts), 3)
            cv2.putText(right_vis, 'BEV Preview', (16, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (220, 220, 220), 2)
            cv2.putText(right_vis, 'Click 4 tape corners on left:', (16, 82),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 220, 255), 1)
            for idx, lbl in enumerate(POINT_LABELS):
                col = (0, 255, 120) if idx < len(self.clicked_pts) else (
                    (0, 210, 255) if idx == prompt_idx else (150, 150, 150)
                )
                cv2.putText(right_vis, lbl, (18, 120 + idx * 32), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
            cv2.putText(right_vis, f'lane_width = {self.lane_width * 100:.0f} cm', (18, 275),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
            cv2.putText(right_vis, f'x_near = {self.cal_x_near * 100:.0f} cm', (18, 303),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
            cv2.putText(right_vis, f'x_far  = {self.cal_x_far * 100:.0f} cm', (18, 331),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
            cv2.putText(right_vis, f'Tape snap [T]: {"ON" if self.snap_to_tape else "OFF"}', (18, 375),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 230, 180), 1)

        for i, (u, v) in enumerate(self.clicked_pts):
            pt = (int(round(u)), int(round(v)))
            cv2.circle(left_vis, pt, 6, (0, 0, 255), -1)
            cv2.circle(left_vis, pt, 10, (255, 255, 255), 1)
            cv2.putText(left_vis, str(i + 1), (pt[0] + 9, pt[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)
        if len(self.clicked_pts) >= 2:
            poly = np.array(self.clicked_pts, dtype=np.int32)
            cv2.polylines(left_vis, [poly], len(self.clicked_pts) == 4, (255, 0, 255), 2, cv2.LINE_AA)

        combined = np.hstack([left_vis, right_vis])
        bar_h = 34
        bar = np.full((bar_h, combined.shape[1], 3), (20, 20, 24), dtype=np.uint8)
        footer = (
            self.status_msg
            if len(self.clicked_pts) == 4
            else f'Next -> {POINT_LABELS[len(self.clicked_pts)]} | Snap[T]={"ON" if self.snap_to_tape else "OFF"} | Undo[U] Reset[R] Quit[Q]'
        )
        cv2.putText(bar, footer, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 235, 235), 1, cv2.LINE_AA)
        canvas = np.vstack([combined, bar])

        cv2.imshow(self.win_name, canvas)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('s'), ord('S')):
            self._save()
        elif key in (ord('l'), ord('L')):
            self._load_existing_calibration()
        elif key in (ord('t'), ord('T')):
            self.snap_to_tape = not self.snap_to_tape
        elif key in (ord('u'), ord('U'), 8):
            if self.clicked_pts:
                self.clicked_pts.pop()
                self.ipm = None
                self.R_opt = None
                self.t_opt = None
                self.status_msg = 'Removed last point.'
        elif key in (ord('r'), ord('R')):
            self.clicked_pts.clear()
            self.ipm = None
            self.R_opt = None
            self.t_opt = None
            self.status_msg = 'Reset all points. Click 1/4: NEAR-LEFT black tape.'
        elif key in (ord('q'), ord('Q'), 27):
            rclpy.shutdown()

    def destroy_node(self):
        if self.show_gui:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    node = LaneCalibratorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
