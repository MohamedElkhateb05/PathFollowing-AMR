"""Hardware camera driver node inside amr_autonomy.hardware.

Publishes:
  * /camera/image_raw   (sensor_msgs/Image, bgr8, frame_id=camera_optical_frame)
  * /camera/camera_info (sensor_msgs/CameraInfo)
  * Static TF base_footprint -> camera_optical_frame (optional, from camera_extrinsics.yaml)
"""
from __future__ import annotations

import math
import os

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from amr_autonomy.hardware.calibration_io import (
    DEFAULT_EXTRINSIC_FILENAME,
    DEFAULT_INTRINSIC_FILENAME,
    IntrinsicCalibration,
    Undistorter,
    load_extrinsic_yaml,
    load_intrinsic_yaml,
    optical_Rt_from_pose,
    resolve_calibration_path,
    R_to_quat,
)
from amr_autonomy.hardware.synthetic_camera import (
    default_synthetic_intrinsics,
    render_synthetic_track_frame,
)


def make_camera_info_msg(calib: IntrinsicCalibration, stamp, frame_id: str) -> CameraInfo:
    msg = CameraInfo()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.width = int(calib.image_width)
    msg.height = int(calib.image_height)
    msg.distortion_model = calib.distortion_model
    msg.d = [float(v) for v in calib.dist_coeffs.reshape(-1)]
    msg.k = [float(v) for v in calib.camera_matrix.reshape(-1)]
    msg.r = [float(v) for v in calib.rectification_matrix.reshape(-1)]
    msg.p = [float(v) for v in calib.projection_matrix.reshape(-1)]
    return msg


class HardwareCameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        p = self.declare_parameter
        self.source_type = str(p('source_type', 'device').value).lower()
        self.device_index = int(p('device_index', 0).value)
        self.device_path = str(p('device_path', '').value)
        self.source_path = str(p('source_path', '').value)
        self.width = int(p('width', 640).value)
        self.height = int(p('height', 480).value)
        self.fps = max(1.0, float(p('fps', 30.0).value))
        self.fourcc = str(p('fourcc', 'MJPG').value).upper()
        self.camera_name = str(p('camera_name', 'amr_camera').value)
        self.frame_id = str(p('frame_id', 'camera_optical_frame').value)
        self.base_frame = str(p('base_frame', 'base_footprint').value)
        self.flip_code = int(p('flip_code', -99).value)
        self.intrinsic_file = str(p('intrinsic_file', 'auto').value)
        self.extrinsic_file = str(p('extrinsic_file', 'auto').value)
        self.undistort_enabled = bool(p('undistort', True).value)
        self.publish_extrinsic_tf = bool(p('publish_extrinsic_tf', True).value)

        self.syn_lane_w = float(p('synthetic_lane_width_m', 0.40).value)
        self.syn_tape_w = float(p('synthetic_tape_width_m', 0.019).value)
        self.syn_offset = float(p('synthetic_lateral_offset_m', 0.05).value)
        self.syn_heading_deg = float(p('synthetic_heading_deg', 4.0).value)
        self.syn_animate = bool(p('synthetic_animate', True).value)
        self.syn_distort = bool(p('synthetic_add_distortion', True).value)
        self.syn_two_lane = bool(p('synthetic_two_lane', False).value)
        self.syn_cam_x = float(p('synthetic_camera_x', 0.120).value)
        self.syn_cam_y = float(p('synthetic_camera_y', 0.0).value)
        self.syn_cam_z = float(p('synthetic_camera_z', 0.300).value)
        self.syn_cam_pitch_deg = float(p('synthetic_camera_pitch_deg', 35.5).value)

        self.bridge = CvBridge()
        self.pub_img = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', qos_profile_sensor_data)
        self.static_tf = StaticTransformBroadcaster(self)

        self.cap = None
        self.static_img = None
        self.syn_K, self.syn_D = default_synthetic_intrinsics(self.width, self.height)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9

        self.raw_calib = self._load_intrinsics()
        self.undistorter = None
        self.pub_calib = self.raw_calib
        self._init_source()
        self._setup_undistorter(self.width, self.height)

        if self.publish_extrinsic_tf:
            self._broadcast_extrinsic_tf()

        self.timer = self.create_timer(1.0 / self.fps, self._on_timer)
        self.get_logger().info(
            f'camera_node started: source={self.source_type}, {self.width}x{self.height}@{self.fps:.1f}Hz, '
            f'undistort={self.undistort_enabled}, calibrated={self.raw_calib.calibrated}'
        )

    def _load_intrinsics(self) -> IntrinsicCalibration:
        if self.source_type == 'synthetic':
            path = resolve_calibration_path(self.intrinsic_file, DEFAULT_INTRINSIC_FILENAME)
            if path is not None:
                c = load_intrinsic_yaml(path)
                if c.calibrated:
                    self.get_logger().info(f'Loaded intrinsic calibration from {path}')
                    return c
            D = self.syn_D if self.syn_distort else np.zeros(5)
            return IntrinsicCalibration(
                image_width=self.width,
                image_height=self.height,
                camera_matrix=self.syn_K.copy(),
                dist_coeffs=D.copy(),
                camera_name=self.camera_name,
                calibrated=True,
            )

        path = resolve_calibration_path(self.intrinsic_file, DEFAULT_INTRINSIC_FILENAME)
        if path is not None:
            calib = load_intrinsic_yaml(path)
            self.get_logger().info(
                f'Loaded intrinsic calibration from {path} (calibrated={calib.calibrated}, '
                f'reproj={calib.reprojection_error_px:.3f}px)'
            )
            return calib

        self.get_logger().warn(
            'No camera_calibration.yaml found; using approximate pinhole intrinsics. '
            'Run hardware_calibrate_intrinsics.launch.py first.'
        )
        K, _ = default_synthetic_intrinsics(self.width, self.height)
        return IntrinsicCalibration(
            image_width=self.width,
            image_height=self.height,
            camera_matrix=K,
            dist_coeffs=np.zeros(5),
            camera_name=self.camera_name,
            calibrated=False,
        )

    def _setup_undistorter(self, w: int, h: int):
        scaled = self.raw_calib.scaled_for(w, h)
        if self.undistort_enabled and np.any(np.abs(scaled.dist_coeffs) > 1e-9):
            self.undistorter = Undistorter(scaled, alpha=0.0)
            self.pub_calib = self.undistorter.rectified_calibration(scaled)
        else:
            self.undistorter = None
            self.pub_calib = scaled

    def _broadcast_extrinsic_tf(self):
        t_opt = None
        q_xyzw = None
        src_note = ''
        if self.source_type == 'synthetic':
            path = resolve_calibration_path(self.extrinsic_file, DEFAULT_EXTRINSIC_FILENAME)
            if path is not None:
                ext = load_extrinsic_yaml(path)
                if ext.calibrated:
                    t_opt, q_xyzw = ext.optical_t, ext.optical_quat_xyzw
                    src_note = str(path)
            if t_opt is None:
                R_opt, t_opt = optical_Rt_from_pose(
                    self.syn_cam_x, self.syn_cam_y, self.syn_cam_z,
                    0.0, math.radians(self.syn_cam_pitch_deg), 0.0,
                )
                q_xyzw = R_to_quat(R_opt)
                src_note = 'synthetic camera pose'
        else:
            path = resolve_calibration_path(self.extrinsic_file, DEFAULT_EXTRINSIC_FILENAME)
            if path is not None:
                ext = load_extrinsic_yaml(path)
                t_opt, q_xyzw = ext.optical_t, ext.optical_quat_xyzw
                src_note = f'{path} (calibrated={ext.calibrated})'

        if t_opt is None or q_xyzw is None:
            return
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.base_frame
        tf_msg.child_frame_id = self.frame_id
        tf_msg.transform.translation.x = float(t_opt[0])
        tf_msg.transform.translation.y = float(t_opt[1])
        tf_msg.transform.translation.z = float(t_opt[2])
        tf_msg.transform.rotation.x = float(q_xyzw[0])
        tf_msg.transform.rotation.y = float(q_xyzw[1])
        tf_msg.transform.rotation.z = float(q_xyzw[2])
        tf_msg.transform.rotation.w = float(q_xyzw[3])
        self.static_tf.sendTransform(tf_msg)
        self.get_logger().info(
            f'Broadcast static TF {self.base_frame} -> {self.frame_id} from {src_note}'
        )

    def _init_source(self):
        if self.source_type == 'device':
            target = self.device_path if self.device_path else self.device_index
            cap = cv2.VideoCapture(target, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(target)
            if not cap.isOpened():
                self.get_logger().error(
                    f'Failed to open camera device "{target}". Check /dev/video* permissions '
                    'or pass source_type:=synthetic for offline testing.'
                )
                return
            if len(self.fourcc) == 4:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.width
            actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.height
            actual_fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
            actual_fourcc = ''.join(chr((actual_fourcc_int >> (8 * i)) & 0xFF) for i in range(4))
            self.get_logger().info(
                f'Opened V4L2 device "{target}": {actual_w}x{actual_h} fourcc={actual_fourcc!r}'
            )
            self.width, self.height = actual_w, actual_h
            self.cap = cap
        elif self.source_type == 'video':
            path = self.source_path if self.source_path.startswith(('http://', 'https://', 'rtsp://')) else os.path.expanduser(self.source_path)
            cap = cv2.VideoCapture(path)
            if not cap.isOpened():
                self.get_logger().error(f'Failed to open video/stream source: {path}')
                return
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.width
            self.height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.height
            self.cap = cap
        elif self.source_type == 'image':
            path = os.path.expanduser(self.source_path)
            img = cv2.imread(path, cv2.IMREAD_COLOR)
            if img is None:
                self.get_logger().error(f'Failed to read image file: {path}')
                return
            self.static_img = img
            self.height, self.width = img.shape[:2]
        elif self.source_type == 'synthetic':
            pass
        else:
            self.get_logger().error(f'Unknown source_type "{self.source_type}"')

    def _read_frame(self):
        if self.source_type == 'synthetic':
            t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
            if self.syn_animate:
                lat = 0.08 * math.sin(0.55 * t)
                hdg = math.radians(6.0 * math.cos(0.40 * t))
            else:
                lat = self.syn_offset
                hdg = math.radians(self.syn_heading_deg)
            frame, _, _, _, _ = render_synthetic_track_frame(
                width=self.width,
                height=self.height,
                K=self.syn_K,
                D=self.syn_D,
                camera_xyz=(self.syn_cam_x, self.syn_cam_y, self.syn_cam_z),
                camera_rpy=(0.0, math.radians(self.syn_cam_pitch_deg), 0.0),
                lane_width=self.syn_lane_w,
                tape_width=self.syn_tape_w,
                lateral_offset_m=lat,
                heading_error_rad=hdg,
                two_lane=self.syn_two_lane,
                add_lighting_gradient=True,
                add_distortion=self.syn_distort,
                noise_std=2.0,
            )
            return frame

        if self.source_type == 'image':
            return None if self.static_img is None else self.static_img.copy()

        if self.cap is None:
            return None

        ok, frame = self.cap.read()
        if not ok and self.source_type == 'video' and not self.source_path.startswith(('http://', 'https://', 'rtsp://')):
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Camera frame capture failed', throttle_duration_sec=2.0)
            return None
        return frame

    def _on_timer(self):
        frame = self._read_frame()
        if frame is None:
            return
        if self.flip_code in (-1, 0, 1):
            frame = cv2.flip(frame, self.flip_code)

        h, w = frame.shape[:2]
        if w != self.pub_calib.image_width or h != self.pub_calib.image_height:
            self._setup_undistorter(w, h)

        if self.undistorter is not None:
            frame = self.undistorter.undistort(frame)

        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id

        info_msg = make_camera_info_msg(self.pub_calib, stamp, self.frame_id)
        self.pub_img.publish(img_msg)
        self.pub_info.publish(info_msg)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = HardwareCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
