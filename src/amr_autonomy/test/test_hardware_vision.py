"""Automated unit + end-to-end calibration and lane-centering tests for amr_autonomy.hardware."""
from __future__ import annotations

import math

import cv2
import numpy as np

from amr_autonomy.hardware.calibration_io import (
    ExtrinsicCalibration,
    IntrinsicCalibration,
    Undistorter,
    calibrate_intrinsics_from_samples,
    lane_ground_rectangle_points,
    load_extrinsic_yaml,
    load_intrinsic_yaml,
    optical_Rt_from_pose,
    pose_from_optical_Rt,
    quat_to_R,
    R_to_quat,
    save_extrinsic_yaml,
    save_intrinsic_yaml,
    solve_ground_plane_extrinsics,
)
from amr_autonomy.hardware.lane_vision_core import (
    IPM,
    extract_lines,
    open2x2,
    segment_dark_tape,
    snap_click_to_dark_tape,
    solve_lane_centering,
)
from amr_autonomy.hardware.synthetic_camera import (
    default_synthetic_intrinsics,
    project_ground_points,
    render_synthetic_checkerboard_views,
    render_synthetic_track_frame,
)


def test_pose_and_quaternion_roundtrip():
    R_opt, t_opt = optical_Rt_from_pose(0.15, -0.02, 0.28, 0.04, 0.58, -0.03)
    pose = pose_from_optical_Rt(R_opt, t_opt)
    assert abs(pose['x'] - 0.15) < 1e-6
    assert abs(pose['y'] - (-0.02)) < 1e-6
    assert abs(pose['z'] - 0.28) < 1e-6
    assert abs(pose['roll'] - 0.04) < 1e-6
    assert abs(pose['pitch'] - 0.58) < 1e-6
    assert abs(pose['yaw'] - (-0.03)) < 1e-6

    q = R_to_quat(R_opt)
    R_back = quat_to_R(*q)
    assert np.allclose(R_opt, R_back, atol=1e-6)


def test_intrinsic_checkerboard_calibration_and_yaml_roundtrip(tmp_path):
    cols, rows, sq = 9, 6, 0.025
    views, K_true, D_true = render_synthetic_checkerboard_views(
        inner_cols=cols, inner_rows=rows, square_size_m=sq, num_views=12, seed=7
    )
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * sq
    obj_pts, img_pts = [], []
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    for img in views:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows))
        if ok:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            obj_pts.append(objp)
            img_pts.append(corners)

    assert len(img_pts) >= 8
    calib = calibrate_intrinsics_from_samples(obj_pts, img_pts, (640, 480))
    assert calib.reprojection_error_px < 0.8
    assert abs(calib.camera_matrix[0, 0] - K_true[0, 0]) / K_true[0, 0] < 0.04
    assert abs(calib.camera_matrix[1, 1] - K_true[1, 1]) / K_true[1, 1] < 0.04
    assert abs(calib.dist_coeffs[0] - D_true[0]) < 0.06

    out_yaml = save_intrinsic_yaml(calib, tmp_path / 'camera_calibration.yaml')
    loaded = load_intrinsic_yaml(out_yaml)
    assert loaded.calibrated
    assert np.allclose(loaded.camera_matrix, calib.camera_matrix, atol=1e-6)
    assert np.allclose(loaded.dist_coeffs, calib.dist_coeffs, atol=1e-6)


def test_extrinsic_ground_plane_pnp_recovery_and_yaml_roundtrip(tmp_path):
    K_true, _ = default_synthetic_intrinsics(640, 480)
    cam_xyz = (0.140, -0.012, 0.285)
    cam_rpy = (math.radians(1.8), math.radians(34.0), math.radians(-2.2))
    R_true, t_true = optical_Rt_from_pose(*cam_xyz, *cam_rpy)

    ground_pts = lane_ground_rectangle_points(cal_x_near=0.35, cal_x_far=0.95, lane_width=0.40)
    img_pts = project_ground_points(ground_pts, K_true, np.zeros(5), R_true, t_true)

    R_est, t_est, reproj = solve_ground_plane_extrinsics(img_pts, ground_pts, K_true)
    assert reproj < 0.25
    assert np.linalg.norm(t_est - t_true) < 0.005
    pose_est = pose_from_optical_Rt(R_est, t_est)
    assert abs(pose_est['pitch'] - cam_rpy[1]) < math.radians(0.4)
    assert abs(pose_est['roll'] - cam_rpy[0]) < math.radians(0.4)
    assert abs(pose_est['yaw'] - cam_rpy[2]) < math.radians(0.4)

    ext = ExtrinsicCalibration(
        image_width=640, image_height=480,
        optical_R=R_est, optical_t=t_est,
        lane_width=0.40, cal_x_near=0.35, cal_x_far=0.95,
        reprojection_error_px=reproj,
        image_points_px=img_pts.tolist(), ground_points_m=ground_pts.tolist(),
    )
    saved = save_extrinsic_yaml(ext, tmp_path / 'camera_extrinsics.yaml', write_geometry_snippet=True)
    assert saved.with_name('geometry_camera_snippet.yaml').is_file()
    loaded = load_extrinsic_yaml(saved)
    assert np.allclose(loaded.optical_R, R_est, atol=1e-6)
    assert np.allclose(loaded.optical_t, t_est, atol=1e-6)


def test_snap_click_to_dark_tape_refines_noisy_click():
    img, K, D, R, t = render_synthetic_track_frame(
        lateral_offset_m=0.0, heading_error_rad=0.0, add_distortion=False, noise_std=0.0
    )
    ground_pts = lane_ground_rectangle_points(0.35, 0.95, 0.40)
    true_px = project_ground_points(ground_pts, K, D, R, t)
    for u_true, v_true in true_px:
        u_snap, v_snap, snapped = snap_click_to_dark_tape(img, u_true + 7.0, v_true)
        assert snapped
        assert abs(u_snap - u_true) < 1.5
        assert abs(v_snap - v_true) < 1e-6


def test_end_to_end_calibrated_distorted_camera_lane_centering_accuracy():
    K_true, D_true = default_synthetic_intrinsics(640, 480)
    calib = IntrinsicCalibration(640, 480, K_true, D_true)
    undistorter = Undistorter(calib, alpha=0.0)
    K_rect = undistorter.K_rect

    cam_xyz = (0.125, -0.008, 0.295)
    cam_rpy = (math.radians(1.0), math.radians(35.0), math.radians(-1.2))

    cal_raw, _, _, R_true, t_true = render_synthetic_track_frame(
        K=K_true, D=D_true, camera_xyz=cam_xyz, camera_rpy=cam_rpy,
        lane_width=0.40, lateral_offset_m=0.0, heading_error_rad=0.0,
        add_lighting_gradient=True, add_distortion=True, noise_std=1.5, seed=1,
    )
    cal_rect = undistorter.undistort(cal_raw)

    ground_pts = lane_ground_rectangle_points(0.35, 0.95, 0.40)
    ideal_rect_px = project_ground_points(ground_pts, K_rect, np.zeros(5), R_true, t_true)
    clicked_snapped = []
    for idx, (u0, v0) in enumerate(ideal_rect_px):
        u_ref, v_ref, ok = snap_click_to_dark_tape(cal_rect, u0 + (5.0 if idx % 2 == 0 else -5.0), v0)
        assert ok
        clicked_snapped.append((u_ref, v_ref))

    R_cal, t_cal, reproj = solve_ground_plane_extrinsics(clicked_snapped, ground_pts, K_rect)
    assert reproj < 1.5
    ipm = IPM(K_rect, R_cal, t_cal, 0.30, 1.20, 0.70, 0.005, (640, 480))

    test_cases = [
        (0.00, 0.0, 'CENTERED'),
        (+0.06, 0.0, 'MOVE RIGHT'),
        (-0.07, 0.0, 'MOVE LEFT'),
        (+0.05, +6.0, 'MOVE RIGHT'),
        (-0.04, -5.0, 'MOVE LEFT'),
    ]
    for lat_off, hdg_deg, expected_token in test_cases:
        raw, _, _, _, _ = render_synthetic_track_frame(
            K=K_true, D=D_true, camera_xyz=cam_xyz, camera_rpy=cam_rpy,
            lane_width=0.40, lateral_offset_m=lat_off, heading_error_rad=math.radians(hdg_deg),
            add_lighting_gradient=True, add_distortion=True, noise_std=2.0, seed=10,
        )
        rect = undistorter.undistort(raw)
        bird = ipm.warp(cv2.cvtColor(rect, cv2.COLOR_BGR2GRAY))
        mask = segment_dark_tape(bird, ipm.valid, mode='hybrid')
        lines = extract_lines(mask, ipm.xs, ipm.ys, tape_width=0.019)
        res = solve_lane_centering(lines, lane_width=0.40)

        assert res.valid and res.num_boundaries == 2
        assert abs(res.lane_width_m - 0.40) < 0.015
        assert abs(res.move_lateral_m - (-lat_off)) < 0.008
        assert abs(math.degrees(res.turn_yaw_rad) - (-hdg_deg)) < 1.0
        assert expected_token in res.instruction


def test_two_lane_detection_counts_adjacent_lane():
    img, K, D, R, t = render_synthetic_track_frame(
        lane_width=0.40, lateral_offset_m=0.0, heading_error_rad=0.0,
        two_lane=True, add_distortion=False, noise_std=1.0, seed=3,
    )
    ipm = IPM(K, R, t, 0.30, 1.20, 0.85, 0.005, (640, 480))
    bird = ipm.warp(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    mask = segment_dark_tape(bird, ipm.valid, mode='hybrid')
    lines = extract_lines(mask, ipm.xs, ipm.ys, tape_width=0.019)
    res = solve_lane_centering(lines, lane_width=0.40)
    assert res.valid and res.num_boundaries == 2
    assert res.lines_left == 1 and res.lines_right == 0


def test_open2x2_does_not_shift_mask():
    mask = np.zeros((20, 40), np.uint8)
    mask[:, 10:14] = 1
    mask[5, 30] = 1
    out = open2x2(mask)
    assert list(np.flatnonzero(out[10])) == [10, 11, 12, 13]
    assert out[5, 30] == 0


def test_border_clipped_shadow_blob_is_rejected():
    xs = np.arange(1.15, 0.42, -0.005)
    ys = np.arange(0.55, -0.55, -0.005)
    valid = np.ones((len(xs), len(ys)), dtype=bool)
    # Simulate camera FOV wedge cutting off far-left columns
    valid[:, :25] = False
    mask = np.zeros_like(valid, dtype=np.uint8)
    # Fake thin dark sliver touching the invalid FOV border (like a wooden pallet shadow)
    mask[:80, 25:29] = 1
    # Real interior black tape at y = -0.20 m
    tape_col = int(np.argmin(np.abs(ys - (-0.20))))
    mask[:, tape_col - 2:tape_col + 2] = 1

    lines = extract_lines(mask, xs, ys, tape_width=0.019, bands=12, min_pts=5, valid=valid)
    assert len(lines) == 1
    assert abs(lines[0][0] - (-0.20)) < 0.02
