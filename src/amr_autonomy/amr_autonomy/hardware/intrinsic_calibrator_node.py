"""Interactive ROS 2 intrinsic camera calibration node inside amr_autonomy.hardware."""
from __future__ import annotations

import os
import time
from typing import List, Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from amr_autonomy.hardware.calibration_io import (
    DEFAULT_INTRINSIC_FILENAME,
    IntrinsicCalibration,
    Undistorter,
    calibrate_intrinsics_from_samples,
    default_user_calibration_path,
    save_intrinsic_yaml,
)


class IntrinsicCalibratorNode(Node):
    def __init__(self):
        super().__init__('intrinsic_calibrator_node')
        p = self.declare_parameter
        self.image_topic = str(p('image_topic', '/camera/image_raw').value)
        self.camera_name = str(p('camera_name', 'amr_camera').value)
        self.board_cols = int(p('board_cols', 9).value)
        self.board_rows = int(p('board_rows', 6).value)
        self.square_size_m = float(p('square_size_m', 0.025).value)
        self.min_samples = int(p('min_samples', 15).value)
        self.auto_capture = bool(p('auto_capture', False).value)
        self.auto_interval_sec = float(p('auto_interval_sec', 1.5).value)
        self.min_motion_px = float(p('min_motion_px', 25.0).value)
        self.show_gui = bool(p('show_gui', True).value)
        out_param = str(p('output_file', '').value)
        self.output_file = (
            os.path.expanduser(out_param)
            if out_param
            else str(default_user_calibration_path(DEFAULT_INTRINSIC_FILENAME))
        )

        objp = np.zeros((self.board_rows * self.board_cols, 3), np.float32)
        objp[:, :2] = np.mgrid[0:self.board_cols, 0:self.board_rows].T.reshape(-1, 2)
        objp *= self.square_size_m
        self.board_objp = objp

        self.obj_points: List[np.ndarray] = []
        self.img_points: List[np.ndarray] = []
        self.last_corners: Optional[np.ndarray] = None
        self.last_capture_time = 0.0
        self.latest_corners: Optional[np.ndarray] = None
        self.image_size = None
        self.calibration: Optional[IntrinsicCalibration] = None
        self.undistorter: Optional[Undistorter] = None
        self.show_undistorted = False
        self.status_banner = 'Hold checkerboard in view and press SPACE (or A for auto)'
        self.win_name = 'AMR Intrinsic Camera Calibrator'

        self.bridge = CvBridge()
        self.create_subscription(Image, self.image_topic, self._on_image, qos_profile_sensor_data)
        self.create_service(Trigger, '~/capture', self._srv_capture)
        self.create_service(Trigger, '~/calibrate', self._srv_calibrate)

        self.get_logger().info(
            f'Intrinsic calibrator ready: board={self.board_cols}x{self.board_rows} inner corners, '
            f'square={self.square_size_m * 1000:.1f}mm -> {self.output_file}'
        )
        self.get_logger().info(
            'Controls: [SPACE]=capture  [A]=toggle auto  [C]=calibrate & save  [U]=preview undistort  '
            '[R]=reset  [Q]=quit'
        )

    def _capture_current(self) -> tuple[bool, str]:
        if self.latest_corners is None:
            return False, 'No checkerboard currently detected in frame.'
        self.obj_points.append(self.board_objp.copy())
        self.img_points.append(self.latest_corners.copy())
        self.last_corners = self.latest_corners.copy()
        self.last_capture_time = time.monotonic()
        msg = f'Captured sample {len(self.img_points)}/{self.min_samples}'
        self.status_banner = msg
        self.get_logger().info(msg)
        return True, msg

    def _run_calibration(self) -> tuple[bool, str]:
        if self.image_size is None or len(self.img_points) < 3:
            return False, f'Need at least 3 samples (recommended >= {self.min_samples}), have {len(self.img_points)}.'
        calib = calibrate_intrinsics_from_samples(
            self.obj_points, self.img_points, self.image_size, camera_name=self.camera_name
        )
        saved = save_intrinsic_yaml(calib, self.output_file)
        self.calibration = calib
        self.undistorter = Undistorter(calib, alpha=0.0)
        self.show_undistorted = True
        K = calib.camera_matrix
        msg = (
            f'Calibrated & saved to {saved} | reproj={calib.reprojection_error_px:.3f}px | '
            f'fx={K[0,0]:.1f} fy={K[1,1]:.1f} cx={K[0,2]:.1f} cy={K[1,2]:.1f}'
        )
        self.status_banner = f'SAVED! reproj={calib.reprojection_error_px:.3f}px (U toggles undistort)'
        self.get_logger().info(msg)
        return True, msg

    def _srv_capture(self, _req, res):
        ok, msg = self._capture_current()
        res.success, res.message = ok, msg
        return res

    def _srv_calibrate(self, _req, res):
        ok, msg = self._run_calibration()
        res.success, res.message = ok, msg
        return res

    def _board_moved_enough(self, corners: np.ndarray) -> bool:
        if self.last_corners is None:
            return True
        shift = float(np.mean(np.linalg.norm(corners.reshape(-1, 2) - self.last_corners.reshape(-1, 2), axis=1)))
        return shift >= self.min_motion_px

    def _on_image(self, msg: Image):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        self.image_size = (w, h)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        flags = (
            cv2.CALIB_CB_ADAPTIVE_THRESH
            | cv2.CALIB_CB_NORMALIZE_IMAGE
            | cv2.CALIB_CB_FAST_CHECK
        )
        found, corners = cv2.findChessboardCorners(gray, (self.board_cols, self.board_rows), flags)
        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            self.latest_corners = corners
            now = time.monotonic()
            if (
                self.auto_capture
                and (now - self.last_capture_time) >= self.auto_interval_sec
                and self._board_moved_enough(corners)
            ):
                self._capture_current()
        else:
            self.latest_corners = None

        if not self.show_gui:
            return

        if self.show_undistorted and self.undistorter is not None:
            vis = self.undistorter.undistort(img)
            cv2.putText(vis, 'UNDISTORTED PREVIEW (press U for raw)', (10, h - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 140), 2, cv2.LINE_AA)
        else:
            vis = img.copy()
            if found and corners is not None:
                cv2.drawChessboardCorners(vis, (self.board_cols, self.board_rows), corners, found)

        for pts in self.img_points:
            cxy = pts.reshape(-1, 2).mean(axis=0).astype(int)
            cv2.circle(vis, (int(cxy[0]), int(cxy[1])), 5, (255, 220, 0), -1)

        overlay = vis.copy()
        cv2.rectangle(overlay, (0, 0), (w, 56), (20, 20, 24), -1)
        cv2.addWeighted(overlay, 0.72, vis, 0.28, 0.0, vis)
        hdr = (
            f'Samples: {len(self.img_points)}/{self.min_samples}  '
            f'Board: {"FOUND" if found else "searching..."}  '
            f'Auto: {"ON" if self.auto_capture else "OFF"}'
        )
        cv2.putText(vis, hdr, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 255, 120) if found else (0, 190, 255), 1, cv2.LINE_AA)
        cv2.putText(vis, self.status_banner, (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                    (230, 230, 230), 1, cv2.LINE_AA)

        cv2.imshow(self.win_name, vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(' '):
            self._capture_current()
        elif key in (ord('a'), ord('A')):
            self.auto_capture = not self.auto_capture
            self.status_banner = f'Auto-capture {"ENABLED" if self.auto_capture else "DISABLED"}'
        elif key in (ord('c'), ord('C')):
            ok, msg = self._run_calibration()
            if not ok:
                self.status_banner = msg
                self.get_logger().warn(msg)
        elif key in (ord('u'), ord('U')):
            if self.undistorter is not None:
                self.show_undistorted = not self.show_undistorted
        elif key in (ord('r'), ord('R')):
            self.obj_points.clear()
            self.img_points.clear()
            self.last_corners = None
            self.show_undistorted = False
            self.status_banner = 'Reset all samples.'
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
    node = IntrinsicCalibratorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
