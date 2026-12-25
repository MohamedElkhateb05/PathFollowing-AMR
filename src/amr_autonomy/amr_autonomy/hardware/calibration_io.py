"""Intrinsic and ground-plane extrinsic camera calibration math and YAML I/O.

Conventions match amr_autonomy / PathFollowing-AMR (ROS REP-103):
  * base_footprint: +x forward, +y left, +z up (origin on floor under axle midpoint).
  * camera_link:    +x forward, +y left, +z up; mounted at (x, y, z, roll, pitch, yaw) in base_footprint
                    (positive pitch tilts the camera nose downward toward the floor).
  * camera_optical_frame: +x right, +y down, +z forward (optical axis).
  * Optical rotation R has columns [x_opt, y_opt, z_opt] expressed in base_footprint, so a point
    p_base maps into optical coordinates via: p_opt = R^T (p_base - t).
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
from typing import Iterable, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

USER_CALIB_DIR = Path.home() / '.ros' / 'amr_hardware'
DEFAULT_INTRINSIC_FILENAME = 'camera_calibration.yaml'
DEFAULT_EXTRINSIC_FILENAME = 'camera_extrinsics.yaml'

# Rotation from camera_link to camera_optical_frame:
# x_opt = -y_link, y_opt = -z_link, z_opt = +x_link  -> columns of R_link_to_opt
R_LINK_TO_OPT = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
], dtype=np.float64)


def default_user_calibration_path(filename: str) -> Path:
    USER_CALIB_DIR.mkdir(parents=True, exist_ok=True)
    return USER_CALIB_DIR / filename


def package_config_path(filename: str) -> Optional[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = Path(get_package_share_directory('amr_bringup')) / 'config' / 'hardware' / filename
        if candidate.is_file():
            return candidate
    except Exception:
        pass
    # Fallback relative to source tree: src/amr_autonomy/... -> src/amr_bringup/config/hardware/
    src_root = Path(__file__).resolve().parents[3]
    local_candidate = src_root / 'amr_bringup' / 'config' / 'hardware' / filename
    return local_candidate if local_candidate.is_file() else None


def resolve_calibration_path(configured: str, default_filename: str) -> Optional[Path]:
    """Resolve explicit path or 'auto' (user ~/.ros/amr_hardware/ first, then amr_bringup config/hardware/)."""
    if configured and configured.lower() != 'auto':
        p = Path(os.path.expanduser(configured))
        return p if p.is_file() else None
    user_p = USER_CALIB_DIR / default_filename
    if user_p.is_file():
        return user_p
    return package_config_path(default_filename)


def quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to 3x3 rotation matrix."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def R_to_quat(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Convert 3x3 rotation matrix to unit quaternion (x, y, z, w)."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    return (qx / n, qy / n, qz / n, qw / n)


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Intrinsic ZYX (ROS URDF RPY) rotation matrix."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def optical_Rt_from_pose(
    x: float, y: float, z: float, roll: float, pitch: float, yaw: float
) -> Tuple[np.ndarray, np.ndarray]:
    """Build base_footprint -> camera_optical_frame (R, t) from camera_link pose."""
    R_base_link = rpy_to_R(roll, pitch, yaw)
    R_base_opt = R_base_link @ R_LINK_TO_OPT
    t_base_opt = np.array([x, y, z], dtype=np.float64)
    return R_base_opt, t_base_opt


def pose_from_optical_Rt(R_base_opt: np.ndarray, t_base_opt: np.ndarray) -> dict:
    """Extract camera_link (x, y, z, roll, pitch, yaw) in base_footprint from optical (R, t)."""
    R_base_link = np.asarray(R_base_opt, dtype=np.float64) @ R_LINK_TO_OPT.T
    sp = float(np.clip(-R_base_link[2, 0], -1.0, 1.0))
    pitch = math.asin(sp)
    if abs(abs(sp) - 1.0) > 1e-6:
        roll = math.atan2(float(R_base_link[2, 1]), float(R_base_link[2, 2]))
        yaw = math.atan2(float(R_base_link[1, 0]), float(R_base_link[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(float(-R_base_link[0, 1]), float(R_base_link[1, 1]))
    t = np.asarray(t_base_opt, dtype=np.float64).reshape(3)
    return {
        'x': float(t[0]),
        'y': float(t[1]),
        'z': float(t[2]),
        'roll': float(roll),
        'pitch': float(pitch),
        'yaw': float(yaw),
    }


@dataclass
class IntrinsicCalibration:
    image_width: int
    image_height: int
    camera_matrix: np.ndarray
    dist_coeffs: np.ndarray
    camera_name: str = 'amr_camera'
    distortion_model: str = 'plumb_bob'
    rectification_matrix: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    projection_matrix: Optional[np.ndarray] = None
    reprojection_error_px: float = 0.0
    calibrated: bool = True

    def __post_init__(self):
        self.camera_matrix = np.asarray(self.camera_matrix, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.asarray(self.dist_coeffs, dtype=np.float64).reshape(-1)
        self.rectification_matrix = np.asarray(self.rectification_matrix, dtype=np.float64).reshape(3, 3)
        if self.projection_matrix is None:
            P = np.zeros((3, 4), dtype=np.float64)
            P[:3, :3] = self.camera_matrix
            self.projection_matrix = P
        else:
            self.projection_matrix = np.asarray(self.projection_matrix, dtype=np.float64).reshape(3, 4)

    def scaled_for(self, width: int, height: int) -> 'IntrinsicCalibration':
        if width == self.image_width and height == self.image_height:
            return self
        sx = float(width) / float(self.image_width)
        sy = float(height) / float(self.image_height)
        K = self.camera_matrix.copy()
        K[0, 0] *= sx
        K[0, 2] *= sx
        K[1, 1] *= sy
        K[1, 2] *= sy
        P = np.zeros((3, 4), dtype=np.float64)
        P[:3, :3] = K
        return IntrinsicCalibration(
            image_width=width,
            image_height=height,
            camera_matrix=K,
            dist_coeffs=self.dist_coeffs.copy(),
            camera_name=self.camera_name,
            distortion_model=self.distortion_model,
            rectification_matrix=self.rectification_matrix.copy(),
            projection_matrix=P,
            reprojection_error_px=self.reprojection_error_px,
            calibrated=self.calibrated,
        )


def save_intrinsic_yaml(calib: IntrinsicCalibration, path: Path | str) -> Path:
    p = Path(os.path.expanduser(str(path)))
    p.parent.mkdir(parents=True, exist_ok=True)
    data = {
        'calibrated': bool(calib.calibrated),
        'image_width': int(calib.image_width),
        'image_height': int(calib.image_height),
        'camera_name': str(calib.camera_name),
        'camera_matrix': {
            'rows': 3,
            'cols': 3,
            'data': [float(v) for v in calib.camera_matrix.reshape(-1)],
        },
        'distortion_model': str(calib.distortion_model),
        'distortion_coefficients': {
            'rows': 1,
            'cols': int(calib.dist_coeffs.size),
            'data': [float(v) for v in calib.dist_coeffs.reshape(-1)],
        },
        'rectification_matrix': {
            'rows': 3,
            'cols': 3,
            'data': [float(v) for v in calib.rectification_matrix.reshape(-1)],
        },
        'projection_matrix': {
            'rows': 3,
            'cols': 4,
            'data': [float(v) for v in calib.projection_matrix.reshape(-1)],
        },
        'reprojection_error_px': float(calib.reprojection_error_px),
    }
    with open(p, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return p


def load_intrinsic_yaml(path: Path | str) -> IntrinsicCalibration:
    p = Path(os.path.expanduser(str(path)))
    with open(p, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    K = np.array(d['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
    D = np.array(d['distortion_coefficients']['data'], dtype=np.float64).reshape(-1)
    R = np.array(d.get('rectification_matrix', {}).get('data', np.eye(3).reshape(-1)),
                 dtype=np.float64).reshape(3, 3)
    P_data = d.get('projection_matrix', {}).get('data')
    P = np.array(P_data, dtype=np.float64).reshape(3, 4) if P_data else None
    return IntrinsicCalibration(
        image_width=int(d['image_width']),
        image_height=int(d['image_height']),
        camera_matrix=K,
        dist_coeffs=D,
        camera_name=str(d.get('camera_name', 'amr_camera')),
        distortion_model=str(d.get('distortion_model', 'plumb_bob')),
        rectification_matrix=R,
        projection_matrix=P,
        reprojection_error_px=float(d.get('reprojection_error_px', 0.0)),
        calibrated=bool(d.get('calibrated', True)),
    )


class Undistorter:
    """Fast precomputed LUT undistorter that outputs a clean pinhole camera matrix K_rect."""

    def __init__(self, calib: IntrinsicCalibration, alpha: float = 0.0):
        self.width = calib.image_width
        self.height = calib.image_height
        self.has_distortion = bool(np.any(np.abs(calib.dist_coeffs) > 1e-9))
        if self.has_distortion:
            self.K_rect, self.roi = cv2.getOptimalNewCameraMatrix(
                calib.camera_matrix, calib.dist_coeffs,
                (self.width, self.height), alpha=alpha, newImgSize=(self.width, self.height),
            )
            self.map1, self.map2 = cv2.initUndistortRectifyMap(
                calib.camera_matrix, calib.dist_coeffs, None,
                self.K_rect, (self.width, self.height), cv2.CV_16SC2,
            )
        else:
            self.K_rect = calib.camera_matrix.copy()
            self.roi = (0, 0, self.width, self.height)
            self.map1 = None
            self.map2 = None

    def undistort(self, image: np.ndarray) -> np.ndarray:
        if not self.has_distortion or self.map1 is None:
            return image
        return cv2.remap(image, self.map1, self.map2, cv2.INTER_LINEAR)

    def rectified_calibration(self, base: IntrinsicCalibration) -> IntrinsicCalibration:
        P = np.zeros((3, 4), dtype=np.float64)
        P[:3, :3] = self.K_rect
        return IntrinsicCalibration(
            image_width=self.width,
            image_height=self.height,
            camera_matrix=self.K_rect.copy(),
            dist_coeffs=np.zeros(5, dtype=np.float64),
            camera_name=base.camera_name,
            distortion_model=base.distortion_model,
            rectification_matrix=np.eye(3, dtype=np.float64),
            projection_matrix=P,
            reprojection_error_px=base.reprojection_error_px,
            calibrated=base.calibrated,
        )


def calibrate_intrinsics_from_samples(
    obj_points: Sequence[np.ndarray],
    img_points: Sequence[np.ndarray],
    image_size: Tuple[int, int],
    camera_name: str = 'amr_camera',
) -> IntrinsicCalibration:
    if len(obj_points) < 3:
        raise ValueError(f'Need at least 3 checkerboard captures, got {len(obj_points)}')
    w, h = int(image_size[0]), int(image_size[1])
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, (w, h), None, None)
    total_err = 0.0
    total_pts = 0
    for op, ip, rv, tv in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(op, rv, tv, K, D)
        err = cv2.norm(ip.reshape(-1, 2), proj.reshape(-1, 2), cv2.NORM_L2)
        total_err += err * err
        total_pts += len(op)
    mean_reproj = math.sqrt(total_err / max(total_pts, 1))
    P = np.zeros((3, 4), dtype=np.float64)
    P[:3, :3] = K
    return IntrinsicCalibration(
        image_width=w,
        image_height=h,
        camera_matrix=K,
        dist_coeffs=D.reshape(-1),
        camera_name=camera_name,
        reprojection_error_px=float(mean_reproj if mean_reproj > 0 else rms),
        projection_matrix=P,
        calibrated=True,
    )


@dataclass
class ExtrinsicCalibration:
    image_width: int
    image_height: int
    optical_R: np.ndarray
    optical_t: np.ndarray
    lane_width: float = 0.40
    tape_width: float = 0.019
    cal_x_near: float = 0.35
    cal_x_far: float = 0.95
    roi_x_near: float = 0.30
    roi_x_far: float = 1.20
    roi_y_half: float = 0.70
    ipm_resolution: float = 0.005
    threshold_mode: str = 'hybrid'
    dark_threshold: int = 95
    dark_relative: float = 0.58
    local_contrast: int = 28
    bg_blur_px: int = 31
    base_frame: str = 'base_footprint'
    camera_frame: str = 'camera_optical_frame'
    reprojection_error_px: float = 0.0
    image_points_px: list = field(default_factory=list)
    ground_points_m: list = field(default_factory=list)
    calibrated: bool = True

    def __post_init__(self):
        self.optical_R = np.asarray(self.optical_R, dtype=np.float64).reshape(3, 3)
        self.optical_t = np.asarray(self.optical_t, dtype=np.float64).reshape(3)

    @property
    def camera_pose(self) -> dict:
        return pose_from_optical_Rt(self.optical_R, self.optical_t)

    @property
    def optical_quat_xyzw(self) -> Tuple[float, float, float, float]:
        return R_to_quat(self.optical_R)


def lane_ground_rectangle_points(
    cal_x_near: float, cal_x_far: float, lane_width: float
) -> np.ndarray:
    """Return 4 coplanar ground points in base_footprint (z = 0):
    [near_left, near_right, far_right, far_left].
    """
    hw = float(lane_width) / 2.0
    return np.array([
        [float(cal_x_near), +hw, 0.0],
        [float(cal_x_near), -hw, 0.0],
        [float(cal_x_far), -hw, 0.0],
        [float(cal_x_far), +hw, 0.0],
    ], dtype=np.float64)


def solve_ground_plane_extrinsics(
    image_points_px: Sequence[Sequence[float]],
    ground_points_m: Sequence[Sequence[float]],
    K: np.ndarray,
    dist_coeffs: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray, float]:
    """Solve base_footprint -> camera_optical_frame (R_opt, t_opt, reproj_rmse_px) from floor points."""
    obj = np.asarray(ground_points_m, dtype=np.float64).reshape(-1, 3)
    img = np.asarray(image_points_px, dtype=np.float64).reshape(-1, 2)
    if len(obj) < 4 or len(obj) != len(img):
        raise ValueError('Need at least 4 matching ground and image points')
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D = np.zeros(5, dtype=np.float64) if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)

    candidates = []
    if len(obj) == 4:
        n_sol, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE)
        for i in range(n_sol):
            candidates.append((rvecs[i].copy(), tvecs[i].copy()))
    else:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_SQPNP)
        if ok:
            candidates.append((rvec, tvec))

    if not candidates:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            candidates.append((rvec, tvec))

    scored = []
    for rv0, tv0 in candidates:
        try:
            ok, rv, tv = cv2.solvePnP(
                obj, img, K, D, rvec=rv0, tvec=tv0,
                useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE,
            )
            if not ok:
                rv, tv = rv0, tv0
        except cv2.error:
            rv, tv = rv0, tv0

        R_pnp, _ = cv2.Rodrigues(rv)
        t_pnp = tv.reshape(3)
        pts_cam = (R_pnp @ obj.T).T + t_pnp
        if np.any(pts_cam[:, 2] <= 0.02):
            continue

        R_opt = R_pnp.T
        t_opt = -R_opt @ t_pnp
        pose = pose_from_optical_Rt(R_opt, t_opt)

        feasible = (
            t_opt[2] > 0.02
            and R_opt[0, 2] > 0.10
            and R_opt[2, 1] < -0.10
            and abs(pose['roll']) < math.radians(60.0)
            and abs(pose['yaw']) < math.radians(60.0)
        )
        proj, _ = cv2.projectPoints(obj, rv, tv, K, D)
        errs = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        rmse = float(np.sqrt(np.mean(errs ** 2)))
        scored.append((not feasible, abs(pose['roll']) > math.radians(25.0), rmse, R_opt, t_opt))

    if not scored:
        raise RuntimeError('PnP could not find a valid camera pose from the selected points.')

    scored.sort(key=lambda item: (item[0], item[1], item[2]))
    best = scored[0]
    return best[3], best[4], best[2]


def save_extrinsic_yaml(
    calib: ExtrinsicCalibration,
    path: Path | str,
    write_geometry_snippet: bool = True,
) -> Path:
    p = Path(os.path.expanduser(str(path)))
    p.parent.mkdir(parents=True, exist_ok=True)
    pose = calib.camera_pose
    qx, qy, qz, qw = calib.optical_quat_xyzw
    data = {
        'calibrated': bool(calib.calibrated),
        'base_frame': str(calib.base_frame),
        'camera_frame': str(calib.camera_frame),
        'image_width': int(calib.image_width),
        'image_height': int(calib.image_height),
        'lane_width': float(calib.lane_width),
        'tape_width': float(calib.tape_width),
        'cal_x_near': float(calib.cal_x_near),
        'cal_x_far': float(calib.cal_x_far),
        'camera_pose_base_footprint': {
            'x': round(pose['x'], 6),
            'y': round(pose['y'], 6),
            'z': round(pose['z'], 6),
            'roll': round(pose['roll'], 6),
            'pitch': round(pose['pitch'], 6),
            'yaw': round(pose['yaw'], 6),
        },
        'optical_rotation_matrix': [[float(v) for v in row] for row in calib.optical_R],
        'optical_translation': [float(v) for v in calib.optical_t],
        'optical_quaternion_xyzw': [float(qx), float(qy), float(qz), float(qw)],
        'reprojection_error_px': float(calib.reprojection_error_px),
        'image_points_px': [[float(c) for c in pt] for pt in calib.image_points_px],
        'ground_points_m': [[float(c) for c in pt] for pt in calib.ground_points_m],
        'roi_x_near': float(calib.roi_x_near),
        'roi_x_far': float(calib.roi_x_far),
        'roi_y_half': float(calib.roi_y_half),
        'ipm_resolution': float(calib.ipm_resolution),
        'threshold_mode': str(calib.threshold_mode),
        'dark_threshold': int(calib.dark_threshold),
        'dark_relative': float(calib.dark_relative),
        'local_contrast': int(calib.local_contrast),
        'bg_blur_px': int(calib.bg_blur_px),
    }
    with open(p, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)

    if write_geometry_snippet:
        snippet_path = p.with_name('geometry_camera_snippet.yaml')
        snippet = (
            '# Copy-paste into amr_description/config/geometry_<variant>.yaml\n'
            '# (z is height above ground in base_footprint; pitch > 0 tilts downward).\n'
            'camera:\n'
            f'  x: {pose["x"]:.4f}\n'
            f'  y: {pose["y"]:.4f}\n'
            f'  z: {pose["z"]:.4f}\n'
            f'  roll: {pose["roll"]:.4f}\n'
            f'  pitch: {pose["pitch"]:.4f}\n'
            f'  yaw: {pose["yaw"]:.4f}\n'
            f'  width: {int(calib.image_width)}\n'
            f'  height: {int(calib.image_height)}\n'
            f'  roi_x_near: {calib.roi_x_near:.3f}\n'
            f'  roi_x_far: {calib.roi_x_far:.3f}\n'
            '\n'
            '# Tuned lane_detector parameters for amr_bringup/config/autonomy.yaml:\n'
            'lane_detector:\n'
            '  ros__parameters:\n'
            f'    lane_width: {calib.lane_width:.3f}\n'
            f'    tape_width: {calib.tape_width:.4f}\n'
            f'    roi_x_near: {calib.roi_x_near:.3f}\n'
            f'    roi_x_far: {calib.roi_x_far:.3f}\n'
            f'    roi_y_half: {calib.roi_y_half:.3f}\n'
            f'    ipm_resolution: {calib.ipm_resolution:.4f}\n'
            f'    dark_threshold: {int(calib.dark_threshold)}\n'
            f'    dark_relative: {calib.dark_relative:.3f}\n'
            '    principal_point_shift: 0.0\n'
        )
        with open(snippet_path, 'w', encoding='utf-8') as sf:
            sf.write(snippet)
    return p


def load_extrinsic_yaml(path: Path | str) -> ExtrinsicCalibration:
    p = Path(os.path.expanduser(str(path)))
    with open(p, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    if d.get('optical_rotation_matrix') and d.get('optical_translation'):
        R = np.array(d['optical_rotation_matrix'], dtype=np.float64).reshape(3, 3)
        t = np.array(d['optical_translation'], dtype=np.float64).reshape(3)
    else:
        cp = d['camera_pose_base_footprint']
        R, t = optical_Rt_from_pose(
            float(cp['x']), float(cp['y']), float(cp['z']),
            float(cp.get('roll', 0.0)), float(cp.get('pitch', 0.0)), float(cp.get('yaw', 0.0)),
        )
    return ExtrinsicCalibration(
        image_width=int(d.get('image_width', 640)),
        image_height=int(d.get('image_height', 480)),
        optical_R=R,
        optical_t=t,
        lane_width=float(d.get('lane_width', 0.40)),
        tape_width=float(d.get('tape_width', 0.019)),
        cal_x_near=float(d.get('cal_x_near', 0.35)),
        cal_x_far=float(d.get('cal_x_far', 0.95)),
        roi_x_near=float(d.get('roi_x_near', 0.30)),
        roi_x_far=float(d.get('roi_x_far', 1.20)),
        roi_y_half=float(d.get('roi_y_half', 0.70)),
        ipm_resolution=float(d.get('ipm_resolution', 0.005)),
        threshold_mode=str(d.get('threshold_mode', 'hybrid')),
        dark_threshold=int(d.get('dark_threshold', 95)),
        dark_relative=float(d.get('dark_relative', 0.58)),
        local_contrast=int(d.get('local_contrast', 28)),
        bg_blur_px=int(d.get('bg_blur_px', 31)),
        base_frame=str(d.get('base_frame', 'base_footprint')),
        camera_frame=str(d.get('camera_frame', 'camera_optical_frame')),
        reprojection_error_px=float(d.get('reprojection_error_px', 0.0)),
        image_points_px=list(d.get('image_points_px', [])),
        ground_points_m=list(d.get('ground_points_m', [])),
        calibrated=bool(d.get('calibrated', True)),
    )


def generate_checkerboard_image(
    inner_cols: int = 9,
    inner_rows: int = 6,
    square_px: int = 120,
    margin_px: int = 100,
) -> np.ndarray:
    squares_x = inner_cols + 1
    squares_y = inner_rows + 1
    board_w = squares_x * square_px
    board_h = squares_y * square_px
    img = np.full((board_h + 2 * margin_px, board_w + 2 * margin_px), 255, dtype=np.uint8)
    for r in range(squares_y):
        for c in range(squares_x):
            if (r + c) % 2 == 0:
                y0 = margin_px + r * square_px
                x0 = margin_px + c * square_px
                img[y0:y0 + square_px, x0:x0 + square_px] = 0
    return img


def generate_checkerboard_cli(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description='Generate a printable checkerboard PNG for intrinsic camera calibration.'
    )
    parser.add_argument('--cols', type=int, default=9, help='Inner corner columns (default: 9)')
    parser.add_argument('--rows', type=int, default=6, help='Inner corner rows (default: 6)')
    parser.add_argument('--square-px', type=int, default=120, help='Pixels per square (default: 120)')
    parser.add_argument(
        '--output', type=str,
        default=str(default_user_calibration_path('checkerboard_9x6.png')),
        help='Output PNG path',
    )
    args = parser.parse_args(list(argv) if argv is not None else None)
    img = generate_checkerboard_image(args.cols, args.rows, args.square_px)
    out = Path(os.path.expanduser(args.output))
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), img)
    print(
        f'Saved {args.cols}x{args.rows} inner-corner checkerboard ({args.cols + 1}x{args.rows + 1} squares) '
        f'to {out}.\nPrint at 100% scale (no fit-to-page) and measure one printed square in metres '
        f'to pass as square_size_m.'
    )
    return 0
