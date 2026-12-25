"""Real-time hardware dark-lane detection & robot centering node inside amr_autonomy.hardware.

Publishes:
  * /lane/estimate          (amr_interfaces/LaneEstimate - direct input to behavior node!)
  * /lane/centering_command (geometry_msgs/Vector3Stamped, frame_id=base_footprint)
        vector.x = lookahead_move_m (+ steer LEFT, - steer RIGHT)
        vector.y = move_lateral_m   (+ move LEFT,  - move RIGHT to center at robot axle)
        vector.z = turn_yaw_rad     (+ turn LEFT,  - turn RIGHT to align parallel)
  * /lane/move_lateral_m    (std_msgs/Float64)
  * /lane/turn_yaw_rad      (std_msgs/Float64)
  * /lane/centering_status  (std_msgs/String, JSON + human-readable motion instruction)
  * /lane/debug_image       (sensor_msgs/Image, annotated camera view)
  * /lane/bev_image         (sensor_msgs/Image, top-down metric BEV dashboard)
"""
from __future__ import annotations

import json
import math
from typing import Optional

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3Stamped
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformListener

from amr_interfaces.msg import LaneEstimate, ObstacleEvidence
from amr_autonomy.hardware.calibration_io import (
    DEFAULT_EXTRINSIC_FILENAME,
    ExtrinsicCalibration,
    load_extrinsic_yaml,
    quat_to_R,
    resolve_calibration_path,
)
from amr_autonomy.hardware.lane_vision_core import (
    IPM,
    extract_lines,
    format_centering_instruction,
    render_bev_dashboard,
    render_camera_overlay,
    segment_dark_tape,
    solve_lane_centering,
)


class LaneCenteringNode(Node):
    def __init__(self):
        super().__init__('lane_centering_node')
        p = self.declare_parameter
        self.image_topic = str(p('image_topic', '/camera/image_raw').value)
        self.camera_info_topic = str(p('camera_info_topic', '/camera/camera_info').value)
        self.base_frame = str(p('base_frame', 'base_footprint').value)
        self.extrinsic_file = str(p('extrinsic_file', 'auto').value)
        self.prefer_tf = bool(p('prefer_tf', False).value)

        self.lane_width = float(p('lane_width', 0.40).value)
        self.lane_width_tol = float(p('lane_width_tol', 0.10).value)
        self.tape_width = float(p('tape_width', 0.019).value)

        self.roi_x_near = float(p('roi_x_near', 0.30).value)
        self.roi_x_far = float(p('roi_x_far', 1.20).value)
        self.roi_y_half = float(p('roi_y_half', 0.70).value)
        self.ipm_res = float(p('ipm_resolution', 0.005).value)

        self.threshold_mode = str(p('threshold_mode', 'hybrid').value).lower()
        self.dark_threshold = int(p('dark_threshold', 95).value)
        self.dark_relative = float(p('dark_relative', 0.58).value)
        self.local_contrast = int(p('local_contrast', 28).value)
        self.bg_blur_px = int(p('bg_blur_px', 31).value)
        self.max_saturation = int(p('max_saturation', 85).value)
        self.use_obstacle_mask = bool(p('use_obstacle_mask', True).value)
        self.sensor_x = float(p('sensor_x', 0.21).value)
        self.obs_mask_margin_m = float(p('obstacle_mask_margin_m', 0.12).value)

        self.bands = int(p('bands', 12).value)
        self.track_gate_m = float(p('track_gate_m', 0.09).value)
        self.min_band_points = int(p('min_band_points', 3).value)

        self.lookahead_x_m = float(p('lookahead_x_m', 0.50).value)
        self.smoothing_alpha = float(np.clip(p('smoothing_alpha', 0.50).value, 0.05, 1.0))
        self.centered_lat_tol = float(p('centered_lateral_tol_m', 0.010).value)
        self.centered_hdg_tol = float(p('centered_heading_tol_deg', 1.5).value)

        self.publish_debug = bool(p('publish_debug_images', True).value)
        self.show_gui = bool(p('show_gui', False).value)
        self.log_period_sec = float(p('log_period_sec', 0.5).value)

        self.extrinsics: Optional[ExtrinsicCalibration] = None
        self._load_extrinsics_file()

        self.K: Optional[np.ndarray] = None
        self.size = None
        self.ipm: Optional[IPM] = None
        self.ema_move: Optional[float] = None
        self.ema_turn: Optional[float] = None
        self.ema_lookahead: Optional[float] = None
        self.obs_nearest_m: float = math.inf
        self.obs_stamp_s: float = -1e9

        self.bridge = CvBridge()
        self.tfb = Buffer()
        TransformListener(self.tfb, self)

        self.pub_lane_est = self.create_publisher(LaneEstimate, '/lane/estimate', 10)
        self.pub_cmd = self.create_publisher(Vector3Stamped, '/lane/centering_command', 10)
        self.pub_move = self.create_publisher(Float64, '/lane/move_lateral_m', 10)
        self.pub_turn = self.create_publisher(Float64, '/lane/turn_yaw_rad', 10)
        self.pub_status = self.create_publisher(String, '/lane/centering_status', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug_image', qos_profile_sensor_data)
        self.pub_bev = self.create_publisher(Image, '/lane/bev_image', qos_profile_sensor_data)

        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(ObstacleEvidence, '/obstacle/evidence', self._on_obstacle, 10)

        self.get_logger().info(
            f'lane_centering_node started: lane_width={self.lane_width:.2f}m, mode={self.threshold_mode}'
        )

    def _load_extrinsics_file(self):
        path = resolve_calibration_path(self.extrinsic_file, DEFAULT_EXTRINSIC_FILENAME)
        if path is None:
            self.get_logger().warn('No camera_extrinsics.yaml found; will rely on TF base_footprint->camera_optical_frame.')
            return
        ext = load_extrinsic_yaml(path)
        self.extrinsics = ext
        if ext.calibrated:
            self.lane_width = ext.lane_width
            self.tape_width = ext.tape_width
            self.roi_x_near = ext.roi_x_near
            self.roi_x_far = ext.roi_x_far
            self.roi_y_half = ext.roi_y_half
            self.ipm_res = ext.ipm_resolution
            self.threshold_mode = ext.threshold_mode
            self.dark_threshold = ext.dark_threshold
            self.dark_relative = ext.dark_relative
            self.local_contrast = ext.local_contrast
            self.bg_blur_px = ext.bg_blur_px
            pose = ext.camera_pose
            self.get_logger().info(
                f'Loaded calibrated extrinsics from {path}: '
                f'cam=({pose["x"]:.3f},{pose["y"]:+.3f},{pose["z"]:.3f})m '
                f'pitch={math.degrees(pose["pitch"]):.1f}deg, mode={self.threshold_mode}, '
                f'dark_max={self.dark_threshold}, contrast={self.local_contrast}'
            )
        else:
            self.get_logger().warn(
                f'Loaded template (uncalibrated) extrinsics from {path}. '
                'Run hardware_calibrate_lanes.launch.py on your real robot for exact metric accuracy.'
            )

    def _on_info(self, msg: CameraInfo):
        K_new = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        size_new = (int(msg.width), int(msg.height))
        if self.K is None or not np.allclose(K_new, self.K) or size_new != self.size:
            self.K = K_new
            self.size = size_new
            self.ipm = None

    def _ensure_ipm(self, camera_frame: str) -> bool:
        if self.ipm is not None:
            return True
        if self.K is None or self.size is None:
            return False

        R_opt, t_opt = None, None
        source = None
        if self.prefer_tf or self.extrinsics is None or not self.extrinsics.calibrated:
            try:
                tf = self.tfb.lookup_transform(self.base_frame, camera_frame, rclpy.time.Time())
                tr = tf.transform.translation
                q = tf.transform.rotation
                R_opt = quat_to_R(q.x, q.y, q.z, q.w)
                t_opt = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
                source = f'TF {self.base_frame}->{camera_frame}'
            except Exception:
                pass

        if R_opt is None and self.extrinsics is not None:
            R_opt = self.extrinsics.optical_R
            t_opt = self.extrinsics.optical_t
            source = 'camera_extrinsics.yaml'

        if R_opt is None or t_opt is None:
            self.get_logger().info(
                f'Waiting for extrinsics (camera_extrinsics.yaml or TF {self.base_frame}->{camera_frame})...',
                throttle_duration_sec=2.0,
            )
            return False

        self.ipm = IPM(
            self.K, R_opt, t_opt,
            self.roi_x_near, self.roi_x_far, self.roi_y_half, self.ipm_res, self.size,
        )
        self.get_logger().info(
            f'IPM initialized from {source}: t=({t_opt[0]:.3f},{t_opt[1]:+.3f},{t_opt[2]:.3f})m, '
            f'roi_x=[{self.roi_x_near:.2f},{self.roi_x_far:.2f}]m'
        )
        return True

    def _on_obstacle(self, msg: ObstacleEvidence):
        if msg.left_fresh or msg.right_fresh:
            self.obs_nearest_m = float(msg.nearest)
            self.obs_stamp_s = self.get_clock().now().nanoseconds * 1e-9

    def _on_image(self, msg: Image):
        cam_frame = msg.header.frame_id or 'camera_optical_frame'
        if not self._ensure_ipm(cam_frame):
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        bird_bgr = self.ipm.warp(img)
        bird_gray = self.ipm.warp(gray)

        # Mask only the inner lane corridor (|y| < 0.13 m) behind an ultrasonic-detected 3D obstacle
        # so its printed front face cannot project fake lines while outer +-0.20 m tapes stay intact
        # (prevents side walls / adjacent-lane objects from wiping out tape bands and causing lane_lost).
        valid_mask = self.ipm.valid
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.use_obstacle_mask and (now_s - self.obs_stamp_s) <= 0.5 and math.isfinite(self.obs_nearest_m):
            obs_x_limit = self.sensor_x + self.obs_nearest_m - self.obs_mask_margin_m
            if obs_x_limit < self.roi_x_far:
                in_box_corridor = (self.ipm.xs[:, None] >= obs_x_limit) & (np.abs(self.ipm.ys[None, :]) < 0.13)
                valid_mask = valid_mask & (~in_box_corridor)

        mask = segment_dark_tape(
            bird_gray, valid_mask,
            mode=self.threshold_mode,
            dark_threshold=self.dark_threshold,
            dark_relative=self.dark_relative,
            local_contrast=self.local_contrast,
            bg_blur_px=self.bg_blur_px,
            bird_bgr=bird_bgr,
            max_saturation=self.max_saturation,
        )
        lines = extract_lines(
            mask, self.ipm.xs, self.ipm.ys,
            tape_width=self.tape_width,
            bands=self.bands,
            gate=self.track_gate_m,
            min_pts=self.min_band_points,
            valid=valid_mask,
        )
        res = solve_lane_centering(
            lines,
            lane_width=self.lane_width,
            width_tol=self.lane_width_tol,
            lookahead_x_m=self.lookahead_x_m,
            centered_lateral_tol_m=self.centered_lat_tol,
            centered_heading_tol_deg=self.centered_hdg_tol,
        )

        if res.valid:
            a = self.smoothing_alpha
            if self.ema_move is None:
                self.ema_move = res.move_lateral_m
                self.ema_turn = res.turn_yaw_rad
                self.ema_lookahead = res.lookahead_move_m
            else:
                self.ema_move = a * res.move_lateral_m + (1.0 - a) * self.ema_move
                self.ema_turn = a * res.turn_yaw_rad + (1.0 - a) * self.ema_turn
                self.ema_lookahead = a * res.lookahead_move_m + (1.0 - a) * self.ema_lookahead
            res.move_lateral_m = float(self.ema_move)
            res.turn_yaw_rad = float(self.ema_turn)
            res.lookahead_move_m = float(self.ema_lookahead)
            res.lateral_offset_m = -res.move_lateral_m
            res.heading_error_rad = -res.turn_yaw_rad
            res.instruction = format_centering_instruction(
                True, res.move_lateral_m, res.turn_yaw_rad,
                self.centered_lat_tol, self.centered_hdg_tol,
            )
        else:
            self.ema_move = None
            self.ema_turn = None
            self.ema_lookahead = None

        # 1. Publish PathFollowing-AMR LaneEstimate directly for behavior node
        est = LaneEstimate()
        est.header = msg.header
        est.header.frame_id = self.base_frame
        est.valid = bool(res.valid)
        est.confidence = float(res.confidence)
        est.lateral_offset = float(res.lateral_offset_m)
        est.heading_error = float(res.heading_error_rad)
        est.lane_width = float(res.lane_width_m)
        est.num_boundaries = int(res.num_boundaries)
        est.lines_left = int(res.lines_left)
        est.lines_right = int(res.lines_right)
        est.line_offsets = [float(v) for v in res.line_offsets]
        self.pub_lane_est.publish(est)

        # 2. Publish explicit robot centering commands
        cmd = Vector3Stamped()
        cmd.header = msg.header
        cmd.header.frame_id = self.base_frame
        cmd.vector.x = float(res.lookahead_move_m)
        cmd.vector.y = float(res.move_lateral_m)
        cmd.vector.z = float(res.turn_yaw_rad)
        self.pub_cmd.publish(cmd)

        self.pub_move.publish(Float64(data=float(res.move_lateral_m)))
        self.pub_turn.publish(Float64(data=float(res.turn_yaw_rad)))

        payload = {
            'valid': res.valid,
            'confidence': round(res.confidence, 3),
            'num_boundaries': res.num_boundaries,
            'move_lateral_m': round(res.move_lateral_m, 4),
            'move_lateral_cm': round(res.move_lateral_m * 100.0, 2),
            'turn_yaw_rad': round(res.turn_yaw_rad, 4),
            'turn_yaw_deg': round(math.degrees(res.turn_yaw_rad), 2),
            'lookahead_move_m': round(res.lookahead_move_m, 4),
            'lateral_offset_m': round(res.lateral_offset_m, 4),
            'heading_error_rad': round(res.heading_error_rad, 4),
            'lane_width_cm': round(res.lane_width_m * 100.0, 2),
            'lines_left': res.lines_left,
            'lines_right': res.lines_right,
            'instruction': res.instruction,
        }
        self.pub_status.publish(String(data=json.dumps(payload)))

        if res.valid:
            self.get_logger().info(
                f'[{res.num_boundaries} lane(s) | w={res.lane_width_m * 100:.1f}cm] {res.instruction}',
                throttle_duration_sec=self.log_period_sec,
            )
        else:
            self.get_logger().warn(
                'NO DARK LANES DETECTED — check camera view or re-tune dark thresholds in lane_calibrator_node.',
                throttle_duration_sec=max(1.0, self.log_period_sec),
            )

        need_dbg = (self.publish_debug and self.pub_dbg.get_subscription_count() > 0) or self.show_gui
        need_bev = (self.publish_debug and self.pub_bev.get_subscription_count() > 0) or self.show_gui

        dbg_img = None
        bev_img = None
        if need_dbg:
            dbg_img = render_camera_overlay(img, self.ipm, mask, lines, res, self.lookahead_x_m)
            if self.publish_debug and self.pub_dbg.get_subscription_count() > 0:
                dbg_msg = self.bridge.cv2_to_imgmsg(dbg_img, 'bgr8')
                dbg_msg.header = msg.header
                self.pub_dbg.publish(dbg_msg)
        if need_bev:
            bev_img = render_bev_dashboard(self.ipm.warp(img), self.ipm, mask, lines, res)
            if self.publish_debug and self.pub_bev.get_subscription_count() > 0:
                bev_msg = self.bridge.cv2_to_imgmsg(bev_img, 'bgr8')
                bev_msg.header = msg.header
                self.pub_bev.publish(bev_msg)

        if self.show_gui and dbg_img is not None:
            cv2.imshow('AMR Lane Centering', dbg_img)
            if bev_img is not None:
                cv2.imshow('AMR Lane BEV', bev_img)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), ord('Q'), 27):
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
    node = LaneCenteringNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
