"""Pure OpenCV/NumPy IPM dark-lane detector and metric robot-centering solver.

Matches amr_autonomy.lane_detector conventions while adding:
  * Hybrid local-contrast + adaptive-ceiling dark-tape segmentation for real-world lighting.
  * Sub-pixel snap-to-dark-tape helper for accurate 4-point ground calibration clicks.
  * Direct robot movement guidance:
      - lateral_offset_m : LaneEstimate convention (+ = robot left of lane center)
      - heading_error_rad: LaneEstimate convention (+ = robot rotated CCW/left)
      - move_lateral_m   : -lateral_offset_m (+ = MOVE LEFT, - = MOVE RIGHT to center)
      - turn_yaw_rad     : -heading_error_rad (+ = TURN LEFT, - = TURN RIGHT to align)
      - lookahead_move_m : lane center y at x = lookahead_x_m (+ = steer LEFT, - = steer RIGHT)
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Tuple

import cv2
import numpy as np


class IPM:
    """Ground-plane inverse perspective mapping for a pinhole camera in base_footprint."""

    def __init__(
        self,
        K: np.ndarray,
        R: np.ndarray,
        t: np.ndarray,
        x_near: float,
        x_far: float,
        y_half: float,
        res: float,
        size: Tuple[int, int],
    ):
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.R = np.asarray(R, dtype=np.float64).reshape(3, 3)
        self.t = np.asarray(t, dtype=np.float64).reshape(3)
        self.x_near = float(x_near)
        self.x_far = float(x_far)
        self.y_half = float(y_half)
        self.res = float(res)
        self.size = (int(size[0]), int(size[1]))

        self.xs = np.arange(self.x_far, self.x_near, -self.res, dtype=np.float64)
        self.ys = np.arange(self.y_half, -self.y_half, -self.res, dtype=np.float64)
        X, Y = np.meshgrid(self.xs, self.ys, indexing='ij')
        P = np.stack([X, Y, np.zeros_like(X)], axis=-1).reshape(-1, 3)
        C = (P - self.t) @ self.R
        z = C[:, 2]
        safe_z = np.where(z > 0.05, z, 1.0)
        u = self.K[0, 0] * C[:, 0] / safe_z + self.K[0, 2]
        v = self.K[1, 1] * C[:, 1] / safe_z + self.K[1, 2]
        ok = (z > 0.05) & (u >= 0) & (u < self.size[0] - 1) & (v >= 0) & (v < self.size[1] - 1)
        u[~ok], v[~ok] = -1.0, -1.0
        self.map_u = u.reshape(X.shape).astype(np.float32)
        self.map_v = v.reshape(X.shape).astype(np.float32)
        self.valid = ok.reshape(X.shape)

    def warp(self, image: np.ndarray) -> np.ndarray:
        border = 255 if image.ndim == 2 else (255, 255, 255)
        return cv2.remap(image, self.map_u, self.map_v, cv2.INTER_LINEAR, borderValue=border)

    def project(self, pts_base: np.ndarray) -> np.ndarray:
        C = (np.asarray(pts_base, dtype=np.float64).reshape(-1, 3) - self.t) @ self.R
        C = C[C[:, 2] > 0.05]
        if len(C) == 0:
            return np.empty((0, 2), dtype=np.float64)
        u = self.K[0, 0] * C[:, 0] / C[:, 2] + self.K[0, 2]
        v = self.K[1, 1] * C[:, 1] / C[:, 2] + self.K[1, 2]
        return np.stack([u, v], axis=1)

    def world_to_bev_px(self, x: float, y: float) -> Tuple[int, int]:
        col = int(round((self.y_half - y) / self.res))
        row = int(round((self.x_far - x) / self.res))
        return col, row


def open2x2(mask: np.ndarray) -> np.ndarray:
    """Zero-shift 2x2 morphological opening."""
    k = np.ones((2, 2), np.uint8)
    return cv2.dilate(cv2.erode(mask, k, anchor=(0, 0)), k, anchor=(1, 1))


def segment_dark_tape(
    bird_gray: np.ndarray,
    valid: np.ndarray,
    mode: str = 'hybrid',
    dark_threshold: int = 95,
    dark_relative: float = 0.58,
    local_contrast: int = 28,
    bg_blur_px: int = 31,
    bird_bgr: Optional[np.ndarray] = None,
    max_saturation: int = 85,
) -> np.ndarray:
    """Segment dark electrical tape in a BEV grayscale image while rejecting colored 3D objects."""
    if not np.any(valid):
        return np.zeros_like(bird_gray, dtype=np.uint8)
    med = float(np.median(bird_gray[valid]))
    mode_l = (mode or 'hybrid').lower()

    if mode_l == 'fixed':
        raw = (bird_gray < int(dark_threshold)) & valid
    elif mode_l == 'sim_median':
        thr = min(float(dark_threshold), float(dark_relative) * med)
        raw = (bird_gray < thr) & valid
    else:
        filled = bird_gray.copy()
        filled[~valid] = int(round(med))
        k = max(7, int(bg_blur_px))
        if k % 2 == 0:
            k += 1
        bg = cv2.GaussianBlur(filled, (k, k), 0)
        diff = cv2.subtract(bg, filled)
        upper = np.minimum(float(dark_threshold), float(dark_relative) * bg.astype(np.float32))
        raw = (filled < upper) & (diff >= int(local_contrast)) & valid

    # Reject strongly colored printed graphics/objects (real black electrical tape has low HSV saturation)
    if bird_bgr is not None and int(max_saturation) > 0:
        hsv_s = cv2.cvtColor(bird_bgr, cv2.COLOR_BGR2HSV)[:, :, 1]
        raw = raw & (hsv_s <= int(max_saturation))

    return open2x2(raw.astype(np.uint8))


def extract_lines(
    mask: np.ndarray,
    xs: np.ndarray,
    ys: np.ndarray,
    tape_width: float = 0.019,
    bands: int = 12,
    gate: float = 0.09,
    min_pts: int = 3,
    max_slope: float = 0.65,
    valid: Optional[np.ndarray] = None,
) -> List[Tuple[float, float, int, np.ndarray]]:
    """Extract tape lines y = a + b*x [m] from binary BEV mask, rejecting 3D-object clutter."""
    res = abs(float(ys[1] - ys[0]))
    edges = np.linspace(0, mask.shape[0], int(bands) + 1).astype(int)
    pts_by_band = []
    for i in range(int(bands) - 1, -1, -1):
        r0, r1 = int(edges[i]), int(edges[i + 1])
        if r1 <= r0:
            continue
        # Reject bands dominated by a large dark 3D obstacle face (>28% of visible pixels dark)
        v_cols = None
        if valid is not None:
            v_band = valid[r0:r1]
            v_cnt = int(np.count_nonzero(v_band))
            if v_cnt > 0 and (np.count_nonzero(mask[r0:r1] & v_band) / float(v_cnt)) > 0.28:
                continue
            v_cols = v_band.mean(axis=0) > 0.5
        prof = mask[r0:r1].mean(axis=0)
        on = prof > 0.3
        runs, j = [], 0
        while j < len(on):
            if on[j]:
                k = j
                while k < len(on) and on[k]:
                    k += 1
                # Reject dark blobs clipped by the FOV border (e.g. wall/pallet/shoe shadows entering from the side)
                border_clipped = (
                    v_cols is not None
                    and (j <= 1 or k >= len(on) - 1 or not v_cols[j - 1] or not v_cols[k])
                )
                w = (k - j) * res
                # Narrower upper width bound (3.0x tape_width ~= 5.7 cm) drops wide dark box faces
                if not border_clipped and 0.35 * tape_width <= w <= 3.0 * tape_width:
                    cols = np.arange(j, k)
                    runs.append(float(np.average(ys[cols], weights=prof[j:k])))
                j = k
            else:
                j += 1
        # Reject dense 3D-object graphic clusters (3+ runs packed inside 18 cm cannot be 40 cm lanes)
        if len(runs) >= 3:
            clean_runs = []
            for idx_r, y_r in enumerate(runs):
                neighbors = sum(1 for y_o in runs if abs(y_o - y_r) <= 0.18)
                if neighbors < 3:
                    clean_runs.append(y_r)
            runs = clean_runs
        pts_by_band.append((float(xs[(r0 + r1) // 2]), runs))

    tracks: List[List[Tuple[float, float]]] = []
    for x, runs in pts_by_band:
        for y in runs:
            best, bd = None, float(gate)
            for tr in tracks:
                (x0, y0) = tr[-1]
                if x0 == x:
                    continue
                pred = y0
                if len(tr) >= 2:
                    (xa, ya), (xb, yb) = tr[-2], tr[-1]
                    pred = yb + (yb - ya) / max(xb - xa, 1e-6) * (x - xb)
                d = abs(pred - y)
                if d < bd:
                    best, bd = tr, d
            if best is None:
                tracks.append([(x, y)])
            else:
                best.append((x, y))

    lines = []
    for tr in tracks:
        if len(tr) < int(min_pts):
            continue
        P = np.array(tr, dtype=np.float64)
        b, a = np.polyfit(P[:, 0], P[:, 1], 1)
        resid = np.abs(P[:, 1] - (a + b * P[:, 0]))
        if len(P) >= int(min_pts) + 2 and np.max(resid) > 0.025:
            keep = resid <= 0.025
            if int(np.sum(keep)) >= int(min_pts):
                P = P[keep]
                b, a = np.polyfit(P[:, 0], P[:, 1], 1)
                resid = np.abs(P[:, 1] - (a + b * P[:, 0]))
        if float(np.max(resid)) > 0.025 or abs(float(b)) > float(max_slope):
            continue
        lines.append((float(a), float(b), int(len(P)), P))
    lines.sort(key=lambda L: L[0])
    return lines


@dataclass
class LaneCenteringResult:
    valid: bool = False
    confidence: float = 0.0
    lateral_offset_m: float = 0.0
    heading_error_rad: float = 0.0
    move_lateral_m: float = 0.0
    turn_yaw_rad: float = 0.0
    lookahead_move_m: float = 0.0
    lane_width_m: float = 0.40
    num_boundaries: int = 0
    lines_left: int = 0
    lines_right: int = 0
    line_offsets: List[float] = field(default_factory=list)
    centre_y0: float = 0.0
    slope: float = 0.0
    instruction: str = 'NO LANES DETECTED'


def format_centering_instruction(
    valid: bool,
    move_lateral_m: float,
    turn_yaw_rad: float,
    lateral_tol_m: float = 0.010,
    heading_tol_deg: float = 1.5,
) -> str:
    if not valid:
        return 'NO LANES DETECTED'
    lat_cm = move_lateral_m * 100.0
    turn_deg = math.degrees(turn_yaw_rad)
    lat_ok = abs(move_lateral_m) <= lateral_tol_m
    hdg_ok = abs(turn_deg) <= heading_tol_deg
    if lat_ok and hdg_ok:
        return f'CENTERED (lat {lat_cm:+.1f} cm, yaw {turn_deg:+.1f} deg)'
    lat_str = (
        'LAT OK' if lat_ok
        else f'MOVE {"LEFT" if lat_cm > 0 else "RIGHT"} {abs(lat_cm):.1f} cm'
    )
    hdg_str = (
        'HEADING OK' if hdg_ok
        else f'TURN {"LEFT" if turn_deg > 0 else "RIGHT"} {abs(turn_deg):.1f} deg'
    )
    return f'{lat_str} | {hdg_str}'


def solve_lane_centering(
    lines: List[Tuple[float, float, int, np.ndarray]],
    lane_width: float = 0.40,
    width_tol: float = 0.10,
    lookahead_x_m: float = 0.50,
    centered_lateral_tol_m: float = 0.010,
    centered_heading_tol_deg: float = 1.5,
) -> LaneCenteringResult:
    if not lines:
        return LaneCenteringResult(lane_width_m=float(lane_width))

    # 1. ALWAYS search ALL line pairs first for a parallel pair matching lane_width!
    #    This prevents fake lines from an obstacle in the middle of the lane from stealing
    #    the lock away from the true outer +-20 cm lane tapes.
    best_pair = None
    best_score = 1e9
    for i in range(len(lines)):
        r_cand = lines[i]
        for j in range(i + 1, len(lines)):
            l_cand = lines[j]
            slope_diff = abs(l_cand[1] - r_cand[1])
            if slope_diff > 0.22:  # Reject non-parallel perspective rays from 3D boxes
                continue
            slope_avg = 0.5 * (r_cand[1] + l_cand[1])
            psi_cand = -math.atan(slope_avg)
            sep = (l_cand[0] - r_cand[0]) * math.cos(psi_cand)
            if abs(sep - lane_width) <= width_tol:
                mid = abs(0.5 * (l_cand[0] + r_cand[0]))
                straddle_pen = 0.0 if (r_cand[0] <= 0.05 and l_cand[0] >= -0.05) else 0.15
                support_bonus = -0.012 * (l_cand[2] + r_cand[2])
                score = (
                    mid
                    + 0.6 * abs(sep - lane_width)
                    + 0.4 * slope_diff
                    + straddle_pen
                    + support_bonus
                )
                if score < best_score:
                    best_score = score
                    best_pair = (l_cand, r_cand)

    if best_pair is not None:
        lb, rb = best_pair
    else:
        # 2. Single-line fallback: pick the strongest, straightest plausible boundary
        #    (rather than blindly grabbing a noisy short edge on an obstacle near y=0).
        plausible = [L for L in lines if abs(L[0]) <= 1.25 * lane_width and abs(L[1]) <= 0.40]
        pool = plausible if plausible else lines
        best_one = min(
            pool,
            key=lambda L: (
                abs(abs(L[0]) - 0.5 * lane_width)
                + 0.5 * abs(L[1])
                - 0.025 * L[2]
            ),
        )
        lb = best_one if best_one[0] > 0.0 else None
        rb = best_one if best_one[0] <= 0.0 else None

    used = [L for L in (lb, rb) if L is not None]
    slope = float(np.average([L[1] for L in used], weights=[L[2] for L in used]))
    psi = -math.atan(slope)
    cos_psi = max(math.cos(psi), 1e-3)
    support = min(1.0, sum(L[2] for L in used) / 12.0)

    if lb is not None and rb is not None:
        width = (lb[0] - rb[0]) * cos_psi
        centre = 0.5 * (lb[0] + rb[0])
        conf, nb = support, 2
    else:
        one = lb if lb is not None else rb
        if one is lb:
            centre = one[0] - (lane_width / 2.0) / cos_psi
        else:
            centre = one[0] + (lane_width / 2.0) / cos_psi
        conf, nb, width = 0.6 * support, 1, float(lane_width)

    lateral_offset = -centre * cos_psi
    move_lateral = -lateral_offset
    turn_yaw = -psi
    lookahead_move = centre + slope * float(lookahead_x_m)

    al = lb[0] if lb is not None else centre + lane_width / 2.0
    ar = rb[0] if rb is not None else centre - lane_width / 2.0
    lines_left = sum(1 for L in lines if L[0] > al + 0.20)
    lines_right = sum(1 for L in lines if L[0] < ar - 0.20)

    instruction = format_centering_instruction(
        valid=conf > 0.0,
        move_lateral_m=move_lateral,
        turn_yaw_rad=turn_yaw,
        lateral_tol_m=centered_lateral_tol_m,
        heading_tol_deg=centered_heading_tol_deg,
    )
    return LaneCenteringResult(
        valid=conf > 0.0,
        confidence=float(conf),
        lateral_offset_m=float(lateral_offset),
        heading_error_rad=float(psi),
        move_lateral_m=float(move_lateral),
        turn_yaw_rad=float(turn_yaw),
        lookahead_move_m=float(lookahead_move),
        lane_width_m=float(width),
        num_boundaries=int(nb),
        lines_left=int(lines_left),
        lines_right=int(lines_right),
        line_offsets=[float(L[0]) for L in lines],
        centre_y0=float(centre),
        slope=float(slope),
        instruction=instruction,
    )


def snap_click_to_dark_tape(
    image: np.ndarray,
    u: float,
    v: float,
    search_half_width_px: int = 20,
    band_half_height_px: int = 3,
) -> Tuple[float, float, bool]:
    """Refine a manual click (u, v) horizontally to the intensity-weighted centroid of a dark tape."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    h, w = gray.shape[:2]
    vi = int(np.clip(round(v), 0, h - 1))
    ui = int(np.clip(round(u), 0, w - 1))
    y0, y1 = max(0, vi - band_half_height_px), min(h, vi + band_half_height_px + 1)
    x0, x1 = max(0, ui - search_half_width_px), min(w, ui + search_half_width_px + 1)
    strip = gray[y0:y1, x0:x1].mean(axis=0).astype(np.float64)
    if strip.size < 5:
        return float(u), float(v), False

    floor_est = float(np.percentile(strip, 85))
    min_val = float(np.min(strip))
    contrast = floor_est - min_val
    if contrast < 20.0:
        return float(u), float(v), False

    thr = min_val + 0.45 * contrast
    dark = strip <= thr
    idx_min = int(np.argmin(strip))
    l_idx = idx_min
    while l_idx > 0 and dark[l_idx - 1]:
        l_idx -= 1
    r_idx = idx_min
    while r_idx + 1 < strip.size and dark[r_idx + 1]:
        r_idx += 1
    run_xs = np.arange(l_idx, r_idx + 1, dtype=np.float64)
    weights = np.maximum(floor_est - strip[l_idx:r_idx + 1], 1e-3)
    u_refined = float(x0 + np.average(run_xs, weights=weights))
    return u_refined, float(v), True


def render_camera_overlay(
    img_bgr: np.ndarray,
    ipm: IPM,
    mask: np.ndarray,
    lines: List[Tuple[float, float, int, np.ndarray]],
    result: LaneCenteringResult,
    lookahead_x_m: float = 0.50,
) -> np.ndarray:
    vis = img_bgr.copy()
    h, w = vis.shape[:2]
    xs = np.linspace(ipm.x_near, ipm.x_far, 20)

    uv_robot = ipm.project(np.stack([xs, np.zeros_like(xs), np.zeros_like(xs)], axis=1)).astype(np.int32)
    if len(uv_robot) >= 2:
        for i in range(0, len(uv_robot) - 1, 2):
            cv2.line(vis, tuple(uv_robot[i]), tuple(uv_robot[i + 1]), (220, 220, 220), 1, cv2.LINE_AA)

    for L in lines:
        uv = ipm.project(np.stack([xs, L[0] + L[1] * xs, np.zeros_like(xs)], axis=1)).astype(np.int32)
        if len(uv) >= 2:
            cv2.polylines(vis, [uv], False, (0, 240, 0), 2, cv2.LINE_AA)

    if result.valid:
        ys_c = result.centre_y0 + result.slope * xs
        uv_c = ipm.project(np.stack([xs, ys_c, np.zeros_like(xs)], axis=1)).astype(np.int32)
        if len(uv_c) >= 2:
            cv2.polylines(vis, [uv_c], False, (255, 255, 0), 2, cv2.LINE_AA)

        x_arrow = float(np.clip(lookahead_x_m, ipm.x_near + 0.05, ipm.x_far - 0.05))
        y_arrow = result.centre_y0 + result.slope * x_arrow
        pts_a = ipm.project(np.array([[x_arrow, 0.0, 0.0], [x_arrow, y_arrow, 0.0]])).astype(np.int32)
        if len(pts_a) == 2:
            cv2.arrowedLine(
                vis, tuple(pts_a[0]), tuple(pts_a[1]),
                (0, 180, 255), 3, cv2.LINE_AA, tipLength=0.25,
            )

    banner_h = 56
    overlay = vis.copy()
    cv2.rectangle(overlay, (0, 0), (w, banner_h), (20, 20, 24), -1)
    cv2.addWeighted(overlay, 0.72, vis, 0.28, 0.0, vis)

    color = (0, 255, 120) if result.valid and 'CENTERED' in result.instruction else (
        (0, 210, 255) if result.valid else (0, 70, 255)
    )
    cv2.putText(vis, result.instruction, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, color, 2, cv2.LINE_AA)
    metrics = (
        f'e={result.lateral_offset_m:+.3f}m  psi={math.degrees(result.heading_error_rad):+.1f}deg  '
        f'w={result.lane_width_m * 100.0:.1f}cm  n={result.num_boundaries}  c={result.confidence:.2f}'
    )
    cv2.putText(vis, metrics, (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (230, 230, 230), 1, cv2.LINE_AA)

    inset_w = max(80, w // 4)
    inset_h = max(80, h // 3)
    inset = cv2.resize(mask * 255, (inset_w, inset_h), interpolation=cv2.INTER_NEAREST)
    inset_bgr = cv2.cvtColor(inset, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(inset_bgr, (0, 0), (inset_w - 1, inset_h - 1), (120, 120, 120), 1)
    vis[h - inset_h:h, w - inset_w:w] = inset_bgr
    return vis


def render_bev_dashboard(
    bird_bgr: np.ndarray,
    ipm: IPM,
    mask: np.ndarray,
    lines: List[Tuple[float, float, int, np.ndarray]],
    result: LaneCenteringResult,
) -> np.ndarray:
    vis = bird_bgr.copy()
    vis[~ipm.valid] = (30, 30, 34)
    bh, bw = vis.shape[:2]

    tint = vis.copy()
    tint[mask > 0] = (0, 190, 255)
    cv2.addWeighted(tint, 0.55, vis, 0.45, 0.0, vis)

    y_min = math.ceil(-ipm.y_half * 10.0) / 10.0
    y_max = math.floor(ipm.y_half * 10.0) / 10.0
    for y_cm in range(int(round(y_min * 100)), int(round(y_max * 100)) + 1, 10):
        col, _ = ipm.world_to_bev_px(ipm.x_near, y_cm / 100.0)
        if 0 <= col < bw:
            is_zero = (y_cm == 0)
            cv2.line(vis, (col, 0), (col, bh - 1), (200, 200, 200) if is_zero else (70, 70, 75), 2 if is_zero else 1)
    x_min = math.ceil(ipm.x_near * 10.0) / 10.0
    x_max = math.floor(ipm.x_far * 10.0) / 10.0
    for x_cm in range(int(round(x_min * 100)), int(round(x_max * 100)) + 1, 10):
        _, row = ipm.world_to_bev_px(x_cm / 100.0, 0.0)
        if 0 <= row < bh:
            cv2.line(vis, (0, row), (bw - 1, row), (70, 70, 75), 1)
            cv2.putText(vis, f'{x_cm}cm', (4, max(12, row - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 180, 180), 1)

    for L in lines:
        p0 = ipm.world_to_bev_px(ipm.x_near, L[0] + L[1] * ipm.x_near)
        p1 = ipm.world_to_bev_px(ipm.x_far, L[0] + L[1] * ipm.x_far)
        cv2.line(vis, p0, p1, (0, 255, 0), 2, cv2.LINE_AA)

    if result.valid:
        p0 = ipm.world_to_bev_px(ipm.x_near, result.centre_y0 + result.slope * ipm.x_near)
        p1 = ipm.world_to_bev_px(ipm.x_far, result.centre_y0 + result.slope * ipm.x_far)
        cv2.line(vis, p0, p1, (255, 255, 0), 2, cv2.LINE_AA)

    return vis
