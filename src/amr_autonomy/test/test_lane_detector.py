"""Synthetic camera test: render tape lines through the same pinhole/extrinsics and recover pose."""
import math

import cv2
import numpy as np

from amr_autonomy.lane_detector import IPM, extract_lines, lane_from_lines

W, H, HFOV = 320, 240, 1.30
F = W / 2 / math.tan(HFOV / 2)
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])


def camera_pose(pitch=0.62, x=0.12, z=0.30):
    # optical frame in base_footprint: z_opt = forward-down, x_opt = right (-y), y_opt = down
    fwd = np.array([math.cos(pitch), 0, -math.sin(pitch)])
    right = np.array([0, -1.0, 0])
    down = np.cross(fwd, right)
    return np.stack([right, down, fwd], 1), np.array([x, 0, z])


def render(lines_y, offset, psi, tape=0.019):
    """Image of tapes at lateral lines_y (lane frame) seen by a robot at offset, heading psi."""
    R, t = camera_pose()
    ipm = IPM(K, R, t, 0.25, 3.0, 2.0, 0.004, (W, H))
    img = np.full((H, W), 185, np.uint8)
    c, s = math.cos(psi), math.sin(psi)
    for ly in lines_y:
        xs = np.linspace(0.05, 4.0, 400)
        # lane-frame points -> base frame
        pts = []
        for d in np.linspace(-tape / 2, tape / 2, 5):
            X, Y = xs, np.full_like(xs, ly + d) - offset
            bx, by = c * X + s * Y, -s * X + c * Y
            pts.append(ipm.project(np.stack([bx, by, 0 * bx], 1)))
        for P in pts:
            cv2.polylines(img, [P.astype(np.int32)], False, 15, 2)
    return img, R, t


def detect(img, R, t):
    ipm = IPM(K, R, t, 0.30, 1.20, 0.70, 0.005, (W, H))
    bird = ipm.warp(img)
    mask = ((bird < 90) & ipm.valid).astype(np.uint8)
    return lane_from_lines(extract_lines(mask, ipm.xs, ipm.ys, 0.019), 0.40)


def test_centered_single_lane():
    lane = detect(*render([-0.2, 0.2], 0.0, 0.0))
    assert lane and lane['nb'] == 2 and abs(lane['offset']) < 0.01 and abs(lane['psi']) < 0.02


def test_offset_and_heading():
    lane = detect(*render([-0.2, 0.2], 0.06, math.radians(5)))
    assert abs(lane['offset'] - 0.06) < 0.015
    assert abs(lane['psi'] - math.radians(5)) < 0.03


def test_two_lane_identification():
    # robot in right lane of a two-lane road: one extra line to the left
    lane = detect(*render([-0.2, 0.2, 0.6], 0.0, 0.0))
    assert lane['lines_left'] == 1 and lane['lines_right'] == 0


def test_opening_does_not_shift_tape():
    import cv2
    from amr_autonomy.lane_detector import open2x2
    mask = np.zeros((20, 40), np.uint8)
    mask[:, 10:14] = 1
    mask[5, 30] = 1                       # isolated speck is removed
    out = open2x2(mask)
    assert list(np.flatnonzero(out[10])) == [10, 11, 12, 13]
    assert out[5, 30] == 0
    assert cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))[10, 14] == 1  # the old shift
