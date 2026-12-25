"""Synthetic real-world-like camera generator for bench testing & automated verification."""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from amr_autonomy.hardware.calibration_io import optical_Rt_from_pose
from amr_autonomy.hardware.lane_vision_core import IPM


def default_synthetic_intrinsics(width: int = 640, height: int = 480, hfov_rad: float = 1.30):
    f = (width / 2.0) / math.tan(hfov_rad / 2.0)
    K = np.array([
        [f, 0.0, width / 2.0],
        [0.0, f, height / 2.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    D = np.array([-0.22, 0.07, 0.001, -0.001, 0.0], dtype=np.float64)
    return K, D


def apply_lens_distortion(
    img: np.ndarray, K: np.ndarray, D: np.ndarray
) -> np.ndarray:
    if not np.any(np.abs(D) > 1e-9):
        return img
    h, w = img.shape[:2]
    us, vs = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    pts = np.stack([us, vs], axis=-1).reshape(-1, 1, 2)
    undist = cv2.undistortPoints(pts, K, D, P=K).reshape(h, w, 2)
    return cv2.remap(
        img,
        undist[:, :, 0].astype(np.float32),
        undist[:, :, 1].astype(np.float32),
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )


def render_synthetic_track_frame(
    width: int = 640,
    height: int = 480,
    K: Optional[np.ndarray] = None,
    D: Optional[np.ndarray] = None,
    camera_xyz: Tuple[float, float, float] = (0.120, 0.0, 0.300),
    camera_rpy: Tuple[float, float, float] = (0.0, 0.62, 0.0),
    lane_width: float = 0.40,
    tape_width: float = 0.019,
    lateral_offset_m: float = 0.0,
    heading_error_rad: float = 0.0,
    two_lane: bool = False,
    add_lighting_gradient: bool = True,
    add_distortion: bool = False,
    noise_std: float = 2.0,
    seed: Optional[int] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    K_def, D_def = default_synthetic_intrinsics(width, height)
    K_use = K_def if K is None else np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_use = (D_def if D is None else np.asarray(D, dtype=np.float64)) if add_distortion else np.zeros(5)

    R_opt, t_opt = optical_Rt_from_pose(
        camera_xyz[0], camera_xyz[1], camera_xyz[2],
        camera_rpy[0], camera_rpy[1], camera_rpy[2],
    )
    ipm = IPM(K_use, R_opt, t_opt, 0.15, 3.0, 2.0, 0.005, (width, height))

    img = np.full((height, width, 3), (196, 198, 200), dtype=np.uint8)
    if add_lighting_gradient:
        gx = np.linspace(-30.0, 22.0, width, dtype=np.float32)[None, :, None]
        gy = np.linspace(15.0, -20.0, height, dtype=np.float32)[:, None, None]
        img = np.clip(img.astype(np.float32) + gx + gy, 90, 245).astype(np.uint8)

    hw = lane_width / 2.0
    lines_y = [-hw, +hw]
    if two_lane:
        lines_y.append(hw + lane_width)

    c, s = math.cos(heading_error_rad), math.sin(heading_error_rad)
    xs = np.linspace(0.08, 3.5, 220)
    for ly in lines_y:
        left_edge = []
        right_edge = []
        for d, target in ((-tape_width / 2.0, right_edge), (+tape_width / 2.0, left_edge)):
            Y_lane = np.full_like(xs, ly + d) - lateral_offset_m
            bx = c * xs + s * Y_lane
            by = -s * xs + c * Y_lane
            pts_3d = np.stack([bx, by, np.zeros_like(bx)], axis=1)
            uv = ipm.project(pts_3d)
            if len(uv) >= 2:
                target.append(uv)
        if left_edge and right_edge:
            poly = np.vstack([left_edge[0], right_edge[0][::-1]]).astype(np.int32)
            cv2.fillPoly(img, [poly], (24, 24, 26), lineType=cv2.LINE_AA)

    if add_distortion:
        img = apply_lens_distortion(img, K_use, D_use)

    if noise_std > 0.0:
        rng = np.random.default_rng(seed)
        noise = rng.normal(0.0, noise_std, size=img.shape)
        img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    return img, K_use, D_use, R_opt, t_opt


def project_ground_points(
    ground_points_m: Sequence[Sequence[float]],
    K: np.ndarray,
    D: np.ndarray,
    R_opt: np.ndarray,
    t_opt: np.ndarray,
) -> np.ndarray:
    R_pnp = np.asarray(R_opt, dtype=np.float64).T
    t_pnp = -R_pnp @ np.asarray(t_opt, dtype=np.float64).reshape(3)
    rvec, _ = cv2.Rodrigues(R_pnp)
    proj, _ = cv2.projectPoints(
        np.asarray(ground_points_m, dtype=np.float64).reshape(-1, 3),
        rvec, t_pnp,
        np.asarray(K, dtype=np.float64).reshape(3, 3),
        np.asarray(D, dtype=np.float64),
    )
    return proj.reshape(-1, 2)


def render_synthetic_checkerboard_views(
    inner_cols: int = 9,
    inner_rows: int = 6,
    square_size_m: float = 0.025,
    width: int = 640,
    height: int = 480,
    K: Optional[np.ndarray] = None,
    D: Optional[np.ndarray] = None,
    num_views: int = 12,
    seed: int = 42,
) -> Tuple[List[np.ndarray], np.ndarray, np.ndarray]:
    K_def, D_def = default_synthetic_intrinsics(width, height)
    K_use = K_def if K is None else np.asarray(K, dtype=np.float64)
    D_use = D_def if D is None else np.asarray(D, dtype=np.float64)

    sq_px = 60
    border = sq_px
    sq_x, sq_y = inner_cols + 1, inner_rows + 1
    tex_w = sq_x * sq_px + 2 * border
    tex_h = sq_y * sq_px + 2 * border
    tex = np.full((tex_h, tex_w), 235, dtype=np.uint8)
    for r in range(sq_y):
        for c in range(sq_x):
            if (r + c) % 2 == 0:
                y0 = border + r * sq_px
                x0 = border + c * sq_px
                tex[y0:y0 + sq_px, x0:x0 + sq_px] = 18

    w_m = tex_w / sq_px * square_size_m
    h_m = tex_h / sq_px * square_size_m
    board_corners_3d = np.array([
        [-w_m / 2, -h_m / 2, 0.0],
        [+w_m / 2, -h_m / 2, 0.0],
        [+w_m / 2, +h_m / 2, 0.0],
        [-w_m / 2, +h_m / 2, 0.0],
    ], dtype=np.float64)
    tex_corners_2d = np.array([
        [0.0, 0.0],
        [tex_w - 1.0, 0.0],
        [tex_w - 1.0, tex_h - 1.0],
        [0.0, tex_h - 1.0],
    ], dtype=np.float32)

    rng = np.random.default_rng(seed)
    views: List[np.ndarray] = []
    for _ in range(num_views):
        rx = rng.uniform(-0.42, 0.42)
        ry = rng.uniform(-0.42, 0.42)
        rz = rng.uniform(-0.35, 0.35)
        tx = rng.uniform(-0.07, 0.07)
        ty = rng.uniform(-0.05, 0.05)
        tz = rng.uniform(0.42, 0.65)
        rvec = np.array([[rx], [ry], [rz]], dtype=np.float64)
        tvec = np.array([[tx], [ty], [tz]], dtype=np.float64)
        proj, _ = cv2.projectPoints(board_corners_3d, rvec, tvec, K_use, np.zeros(5))
        dst = proj.reshape(4, 2).astype(np.float32)
        H_mat = cv2.getPerspectiveTransform(tex_corners_2d, dst)
        warped = cv2.warpPerspective(
            tex, H_mat, (width, height),
            flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=140,
        )
        distorted = apply_lens_distortion(warped, K_use, D_use)
        views.append(cv2.cvtColor(distorted, cv2.COLOR_GRAY2BGR))
    return views, K_use, D_use
