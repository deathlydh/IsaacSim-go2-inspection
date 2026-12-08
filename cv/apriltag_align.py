"""AprilTag 36h11 panel detection, homography rectification, and housing fallback.

Detects DICT_APRILTAG_36h11 (IDs 1..16 -> R01..V04), rectifies the station panel
to canonical 1680x960 (1000 px/m) coordinates, and provides inverse homography
for mapping ROIs and annotations back into the camera image.

When the AprilTag is occluded or missing, falls back to color + contour
detection of the 4 industrial instrument housings (yellow Gas housing, circular
white Temperature dial, teal Humidity housing, dark CO2 screen) to estimate
panel alignment or gracefully report panel_not_found.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

import cv2
import numpy as np

from .station_spec import (
    APRILTAG_DICT_ID,
    PANEL_CORNERS_CANONICAL,
    PANEL_HEIGHT_PX,
    PANEL_WIDTH_PX,
    STANDARD_U_M,
    STATION_TO_TAG_ID,
    TAG_CORNERS_CANONICAL,
    TAG_ID_TO_STATION,
    V03_U_M,
    project_points,
    um_vm_to_px,
)


@dataclass
class PanelAlignment:
    """Result of aligning an input camera image to the canonical 1680x960 panel."""

    station_id: str | None
    tag_id: int | None
    tag_detected: bool
    homography_ok: bool
    detection_method: str  # "apriltag_homography" | "housing_fallback" | "none"
    H_img_to_panel: np.ndarray | None = None
    H_panel_to_img: np.ndarray | None = None
    rectified_panel: np.ndarray | None = None
    tag_corners_img: np.ndarray | None = None  # (4, 2) float32 in input image coords
    panel_corners_img: np.ndarray | None = None  # (4, 2) float32 in input image coords
    backboard_rgb: np.ndarray | None = None  # estimated median RGB of panel backboard
    diagnostics: dict[str, Any] = field(default_factory=dict)


# Cached ArUco detectors so per-frame overhead stays ~3-4 ms
_APRILTAG_DICT = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT_ID)


def _make_detector(refine_method: int, min_perim: float = 0.015, fast: bool = False) -> cv2.aruco.ArucoDetector:
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = refine_method
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 25
    params.cornerRefinementMinAccuracy = 0.01
    params.minMarkerPerimeterRate = min_perim
    params.maxMarkerPerimeterRate = 2.0
    if fast:
        params.adaptiveThreshWinSizeMin = 9
        params.adaptiveThreshWinSizeMax = 21
        params.adaptiveThreshWinSizeStep = 12
    else:
        params.adaptiveThreshWinSizeMin = 5
        params.adaptiveThreshWinSizeMax = 35
        params.adaptiveThreshWinSizeStep = 10
    params.polygonalApproxAccuracyRate = 0.05
    params.minCornerDistanceRate = 0.03
    params.minDistanceToBorder = 2
    return cv2.aruco.ArucoDetector(_APRILTAG_DICT, params)


_DETECTOR_HALF = _make_detector(cv2.aruco.CORNER_REFINE_NONE, min_perim=0.02, fast=True)
_DETECTOR_FAST = _make_detector(cv2.aruco.CORNER_REFINE_SUBPIX, min_perim=0.015, fast=True)
_DETECTOR_CROP_APRILTAG = _make_detector(cv2.aruco.CORNER_REFINE_APRILTAG, min_perim=0.10, fast=True)
_DETECTOR_ROBUST = _make_detector(cv2.aruco.CORNER_REFINE_APRILTAG, min_perim=0.012, fast=False)
_CLAHE = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
_SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 25, 0.005)


def _validate_tag_quad(corners: np.ndarray, img_w: int, img_h: int) -> tuple[bool, float]:
    """Check convexity, minimum edge length, and aspect sanity of detected tag quad."""
    pts = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    if not np.all(np.isfinite(pts)):
        return False, 0.0
    edges = [
        float(np.linalg.norm(pts[(i + 1) % 4] - pts[i]))
        for i in range(4)
    ]
    min_edge = min(edges)
    max_edge = max(edges)
    if min_edge < 10.0 or max_edge / max(min_edge, 1e-6) > 2.6:
        return False, 0.0
    area = float(cv2.contourArea(pts.astype(np.float32)))
    if area < 120.0:
        return False, 0.0
    if not cv2.isContourConvex(pts.astype(np.float32)):
        return False, 0.0
    # Ensure corners lie within image bounds (tiny 2 px margin)
    if (
        np.min(pts[:, 0]) < -2.0
        or np.min(pts[:, 1]) < -2.0
        or np.max(pts[:, 0]) > img_w + 2.0
        or np.max(pts[:, 1]) > img_h + 2.0
    ):
        return False, 0.0
    return True, area


def _validate_homography(
    H_img_to_panel: np.ndarray,
    img_w: int,
    img_h: int,
) -> tuple[bool, np.ndarray | None, np.ndarray | None]:
    """Verify homography is invertible, non-degenerate, and has no horizon flip."""
    H = np.asarray(H_img_to_panel, dtype=np.float64)
    if H.shape != (3, 3) or not np.all(np.isfinite(H)):
        return False, None, None
    det = float(np.linalg.det(H))
    if abs(det) < 1e-10:
        return False, None, None
    try:
        H_inv = np.linalg.inv(H)
    except np.linalg.LinAlgError:
        return False, None, None
    if not np.all(np.isfinite(H_inv)):
        return False, None, None

    # Check projective w > 0 at all 4 canonical panel corners (no horizon flip)
    homog = np.hstack([PANEL_CORNERS_CANONICAL.astype(np.float64), np.ones((4, 1))])
    proj = (H_inv @ homog.T).T
    if np.any(proj[:, 2] <= 1e-3):
        return False, None, None
    panel_corners_img = proj[:, :2] / proj[:, 2:3]

    # Check projected panel size is physically plausible
    top_w = float(np.linalg.norm(panel_corners_img[1] - panel_corners_img[0]))
    bot_w = float(np.linalg.norm(panel_corners_img[2] - panel_corners_img[3]))
    left_h = float(np.linalg.norm(panel_corners_img[3] - panel_corners_img[0]))
    right_h = float(np.linalg.norm(panel_corners_img[2] - panel_corners_img[1]))
    if min(top_w, bot_w) < 120.0 or min(left_h, right_h) < 70.0:
        return False, None, None
    if max(top_w, bot_w) > img_w * 4.5 or max(left_h, right_h) > img_h * 4.5:
        return False, None, None

    return True, H_inv, panel_corners_img.astype(np.float32)


def _select_best_tag(
    corners_list: list[np.ndarray],
    ids: np.ndarray | None,
    img_w: int,
    img_h: int,
    station_hint: str | None = None,
) -> tuple[int, np.ndarray, float] | None:
    """Pick the best valid Factory station AprilTag (IDs 1..16)."""
    if ids is None or len(ids) == 0:
        return None

    hint_tag = STATION_TO_TAG_ID.get(station_hint) if station_hint else None
    cx_img = img_w * 0.5
    candidates: list[tuple[float, int, np.ndarray, float]] = []

    for c_arr, raw_id in zip(corners_list, ids.flatten()):
        tid = int(raw_id)
        if tid not in TAG_ID_TO_STATION:
            continue
        quad = np.asarray(c_arr, dtype=np.float32).reshape(4, 2)
        ok, area = _validate_tag_quad(quad, img_w, img_h)
        if not ok:
            continue
        center_x = float(np.mean(quad[:, 0]))
        center_dist = abs(center_x - cx_img) / max(img_w, 1)
        # Prefer larger, horizontally centered tag; gentle tie-break for hint if multiple tags visible
        score = math.sqrt(area) * (1.0 - 0.45 * center_dist)
        if hint_tag is not None and tid == hint_tag:
            score *= 1.15
        candidates.append((score, tid, quad, area))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0], reverse=True)
    _, best_id, best_quad, best_area = candidates[0]
    return best_id, best_quad, best_area


def _refine_tag_corners_apriltag(
    gray: np.ndarray,
    rough_quad: np.ndarray,
    expected_tid: int,
) -> np.ndarray:
    """Run exact CORNER_REFINE_APRILTAG edge-line fitting on a tiny crop around rough_quad (~1.5 ms)."""
    h, w = gray.shape[:2]
    pad = max(24, int(round(0.35 * max(
        float(np.max(rough_quad[:, 0]) - np.min(rough_quad[:, 0])),
        float(np.max(rough_quad[:, 1]) - np.min(rough_quad[:, 1])),
    ))))
    x0 = max(0, int(math.floor(float(np.min(rough_quad[:, 0])))) - pad)
    y0 = max(0, int(math.floor(float(np.min(rough_quad[:, 1])))) - pad)
    x1 = min(w, int(math.ceil(float(np.max(rough_quad[:, 0])))) + pad)
    y1 = min(h, int(math.ceil(float(np.max(rough_quad[:, 1])))) + pad)
    if x1 - x0 < 24 or y1 - y0 < 24:
        return rough_quad

    crop = gray[y0:y1, x0:x1]
    corners, ids, _ = _DETECTOR_CROP_APRILTAG.detectMarkers(crop)
    if ids is not None and len(ids) > 0:
        for c_arr, raw_id in zip(corners, ids.flatten()):
            if int(raw_id) == expected_tid:
                refined = np.asarray(c_arr, dtype=np.float32).reshape(4, 2) + np.array([float(x0), float(y0)], dtype=np.float32)
                if _validate_tag_quad(refined, w, h)[0]:
                    return refined
    # Fallback to subpixel refinement if crop detector missed
    pts = rough_quad.reshape(-1, 1, 2).astype(np.float32)
    cv2.cornerSubPix(gray, pts, (5, 5), (-1, -1), _SUBPIX_CRITERIA)
    cand = pts.reshape(4, 2)
    return cand if _validate_tag_quad(cand, w, h)[0] else rough_quad


def _detect_apriltag_multipass(
    gray: np.ndarray,
    station_hint: str | None = None,
    blur_laplacian: float | None = None,
) -> tuple[int, np.ndarray, str] | None:
    """Fast 0.5x detection + cropped full-res CORNER_REFINE_APRILTAG line-intersection refinement."""
    h, w = gray.shape[:2]

    # Pass 0 (ultra-fast ~2.5 ms): detect on 0.5x gray, exact APRILTAG line-fit on tight full-res crop
    if w >= 640 and h >= 360:
        half = cv2.resize(gray, (w // 2, h // 2), interpolation=cv2.INTER_AREA)
        corners, ids, _ = _DETECTOR_HALF.detectMarkers(half)
        if ids is not None and len(ids) > 0:
            scaled = [c * 2.0 for c in corners]
            best = _select_best_tag(scaled, ids, w, h, station_hint)
            if best is not None:
                tid, quad, _ = best
                refined = _refine_tag_corners_apriltag(gray, quad, tid)
                return tid, refined, "pass0_half_apriltag"

        # If full frame is heavily defocused/blurred, skip expensive multi-pass tag retries
        if blur_laplacian is not None and blur_laplacian < 35.0:
            return None

        # Pass 1 (fast CLAHE on 0.5x): catches dim/warm/low-contrast tags in ~2 ms
        half_enh = _CLAHE.apply(half)
        corners, ids, _ = _DETECTOR_HALF.detectMarkers(half_enh)
        if ids is not None and len(ids) > 0:
            scaled = [c * 2.0 for c in corners]
            best = _select_best_tag(scaled, ids, w, h, station_hint)
            if best is not None:
                tid, quad, _ = best
                refined = _refine_tag_corners_apriltag(gray, quad, tid)
                return tid, refined, "pass1_half_clahe"

    # Pass 2: full-res bottom 60% (where station tag resides) + cropped APRILTAG refinement
    y_crop = int(h * 0.38)
    roi = gray[y_crop:, :]
    corners, ids, _ = _DETECTOR_FAST.detectMarkers(roi)
    if ids is not None and len(ids) > 0:
        shifted = [c + np.array([[[0.0, float(y_crop)]]], dtype=np.float32) for c in corners]
        best = _select_best_tag(shifted, ids, w, h, station_hint)
        if best is not None:
            tid, quad, _ = best
            refined = _refine_tag_corners_apriltag(gray, quad, tid)
            return tid, refined, "pass2_bottom_raw"

    # Pass 3: CLAHE + unsharp on bottom 60%
    enh_roi = _CLAHE.apply(roi)
    corners, ids, _ = _DETECTOR_FAST.detectMarkers(enh_roi)
    if ids is not None and len(ids) > 0:
        shifted = [c + np.array([[[0.0, float(y_crop)]]], dtype=np.float32) for c in corners]
        best = _select_best_tag(shifted, ids, w, h, station_hint)
        if best is not None:
            tid, quad, _ = best
            refined = _refine_tag_corners_apriltag(gray, quad, tid)
            return tid, refined, "pass3_bottom_clahe"

    return None


def estimate_backboard_rgb(rectified_panel: np.ndarray) -> np.ndarray:
    """Estimate clean metallic panel backboard median RGB from subsampled border strips."""
    strips = [
        rectified_panel[18:95:4, 140:1540:6].reshape(-1, 3),
        rectified_panel[680:725:4, 160:680:6].reshape(-1, 3),
        rectified_panel[680:725:4, 1000:1520:6].reshape(-1, 3),
    ]
    samples = np.concatenate(strips, axis=0)
    valid = np.max(samples, axis=1) > 15
    if int(np.sum(valid)) >= 50:
        samples = samples[valid]
    return np.median(samples, axis=0).astype(np.float32)


def _detect_yellow_gas_housing(hsv: np.ndarray, img_w: int, img_h: int) -> dict[str, Any] | None:
    """Detect industrial yellow Gas (G) housing via HSV signature + contour geometry."""
    img_area = float(img_w * img_h)
    mask = cv2.inRange(hsv, np.array([13, 70, 60], np.uint8), np.array([42, 255, 255], np.uint8))
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best: dict[str, Any] | None = None
    best_score = 0.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < 0.0035 * img_area or area > 0.22 * img_area:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        aspect = w / max(h, 1.0)
        if not (0.55 <= aspect <= 1.35):
            continue
        hull = cv2.convexHull(cnt)
        hull_area = float(cv2.contourArea(hull))
        solidity = area / max(hull_area, 1.0)
        fill = area / max(w * h, 1.0)
        if solidity < 0.65 or fill < 0.40:
            continue
        # Expect yellow housing in middle-right region (but keep generous)
        score = area * solidity * (1.0 - abs(aspect - 0.87) * 0.5)
        if score > best_score:
            best_score = score
            best = {
                "kind": "G",
                "cx": x + w * 0.5,
                "cy": y + h * 0.5,
                "w": float(w),
                "h": float(h),
                "scale_px_m": 0.5 * (w / 0.340 + h / 0.390),
                "area": area,
            }
    return best


def _detect_white_temp_dial(
    rgb: np.ndarray,
    hsv: np.ndarray,
    img_w: int,
    img_h: int,
) -> dict[str, Any] | None:
    """Detect circular white Temperature (T) dial face + red needle signature."""
    img_area = float(img_w * img_h)
    v_ch = hsv[:, :, 2]
    s_ch = hsv[:, :, 1]
    mean_v = float(np.mean(v_ch))
    v_thr = max(105, min(185, int(mean_v + 25)))
    white_mask = ((v_ch >= v_thr) & (s_ch <= 65)).astype(np.uint8) * 255
    # Include vivid red needle so the dial disk forms a single filled circle
    red_excess = rgb[:, :, 0].astype(np.int16) - np.maximum(rgb[:, :, 1], rgb[:, :, 2]).astype(np.int16)
    red_mask = (red_excess >= 45).astype(np.uint8) * 255
    dial_mask = cv2.bitwise_or(white_mask, red_mask)
    dial_mask = cv2.morphologyEx(dial_mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))
    dial_mask = cv2.morphologyEx(dial_mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))

    contours, _ = cv2.findContours(dial_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best: dict[str, Any] | None = None
    best_score = 0.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < 0.0025 * img_area or area > 0.18 * img_area:
            continue
        perim = float(cv2.arcLength(cnt, True))
        if perim < 1.0:
            continue
        circ = 4.0 * math.pi * area / (perim * perim)
        if circ < 0.60:
            continue
        (cx, cy), radius = cv2.minEnclosingCircle(cnt)
        if radius < 0.032 * img_h or radius > 0.28 * img_h:
            continue
        fill_circle = area / max(math.pi * radius * radius, 1.0)
        if fill_circle < 0.65:
            continue
        # Bonus if vivid red needle pixels exist inside this disk
        x0 = max(0, int(cx - radius))
        y0 = max(0, int(cy - radius))
        x1 = min(img_w, int(cx + radius))
        y1 = min(img_h, int(cy + radius))
        red_inside = float(np.mean(red_mask[y0:y1, x0:x1] > 0))
        score = area * circ * fill_circle * (1.6 if red_inside > 0.004 else 0.85)
        if score > best_score:
            best_score = score
            best = {
                "kind": "T",
                "cx": float(cx),
                "cy": float(cy),
                "r": float(radius),
                "scale_px_m": float(radius) / 0.145,
                "area": area,
                "has_red": red_inside > 0.004,
            }
    return best


def _detect_teal_humidity_housing(hsv: np.ndarray, img_w: int, img_h: int) -> dict[str, Any] | None:
    """Detect grey-teal IP65 Humidity (H) housing via HSV signature."""
    img_area = float(img_w * img_h)
    mask = cv2.inRange(hsv, np.array([78, 35, 30], np.uint8), np.array([115, 255, 200], np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((19, 19), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best: dict[str, Any] | None = None
    best_score = 0.0
    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < 0.0035 * img_area or area > 0.22 * img_area:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        aspect = w / max(h, 1.0)
        if not (0.55 <= aspect <= 1.35):
            continue
        solidity = area / max(float(cv2.contourArea(cv2.convexHull(cnt))), 1.0)
        if solidity < 0.65:
            continue
        score = area * solidity
        if score > best_score:
            best_score = score
            best = {
                "kind": "H",
                "cx": x + w * 0.5,
                "cy": y + h * 0.5,
                "w": float(w),
                "h": float(h),
                "scale_px_m": 0.5 * (w / 0.330 + h / 0.370),
                "area": area,
            }
    return best


def _fallback_housing_alignment(
    image_rgb: np.ndarray,
    station_hint: str | None = None,
) -> PanelAlignment:
    """Estimate panel alignment from instrument housings when AprilTag is missing/occluded.

    Runs landmark detection at 0.5x scale (~8-12 ms on 720p) and maps coordinates back to full-res.
    """
    h, w = image_rgb.shape[:2]
    ds = 2 if (w >= 640 and h >= 360) else 1
    work_rgb = image_rgb[::ds, ::ds]
    wh, ww = work_rgb.shape[:2]
    hsv = cv2.cvtColor(work_rgb, cv2.COLOR_RGB2HSV)

    g_det = _detect_yellow_gas_housing(hsv, ww, wh)
    t_det = _detect_white_temp_dial(work_rgb, hsv, ww, wh)
    h_det = _detect_teal_humidity_housing(hsv, ww, wh)

    # Rescale detected landmarks back to full-res image pixels
    if ds > 1:
        for det in (g_det, t_det, h_det):
            if det is not None:
                det["cx"] *= ds
                det["cy"] *= ds
                det["scale_px_m"] *= ds
                if "w" in det:
                    det["w"] *= ds
                    det["h"] *= ds
                if "r" in det:
                    det["r"] *= ds
                det["area"] *= ds * ds

    u_map = V03_U_M if station_hint == "V03" else STANDARD_U_M
    canonical_centers = {k: um_vm_to_px(u_map[k], 0.0) for k in ("C", "H", "G", "T")}

    # Collect mutually consistent landmark pairs
    found: dict[str, dict[str, Any]] = {}
    if g_det is not None:
        found["G"] = g_det
    if t_det is not None:
        found["T"] = t_det
    if h_det is not None:
        found["H"] = h_det

    # Filter out geometrically inconsistent detections (ordering H.x < G.x < T.x, similar scale & y)
    consistent: list[tuple[str, dict[str, Any]]] = []
    ordered_keys = ["H", "G", "T"]
    # Try best mutually consistent pair/triple
    best_group: list[tuple[str, dict[str, Any]]] = []
    for i in range(len(ordered_keys)):
        ki = ordered_keys[i]
        if ki not in found:
            continue
        group = [(ki, found[ki])]
        for j in range(i + 1, len(ordered_keys)):
            kj = ordered_keys[j]
            if kj not in found:
                continue
            di, dj = found[ki], found[kj]
            dx_img = dj["cx"] - di["cx"]
            dy_img = dj["cy"] - di["cy"]
            if dx_img <= 20.0:
                continue
            tilt_deg = abs(math.degrees(math.atan2(dy_img, dx_img)))
            if tilt_deg > 24.0:
                continue
            du_m = u_map[kj] - u_map[ki]
            pair_scale = math.hypot(dx_img, dy_img) / du_m
            if not (200.0 <= pair_scale <= 1500.0):
                continue
            # Check consistency with individual housing scale estimates
            scale_ratio_i = pair_scale / max(di["scale_px_m"], 1.0)
            scale_ratio_j = pair_scale / max(dj["scale_px_m"], 1.0)
            if 0.60 <= scale_ratio_i <= 1.65 and 0.60 <= scale_ratio_j <= 1.65:
                group.append((kj, dj))
        if len(group) > len(best_group):
            best_group = group
    consistent = best_group

    H_img_to_panel: np.ndarray | None = None
    diag: dict[str, Any] = {"landmarks_detected": list(found.keys())}

    if len(consistent) >= 2:
        # Estimate 2D similarity transform (rotation + uniform scale + translation) via Procrustes
        src_pts = np.array([[d["cx"], d["cy"]] for _, d in consistent], dtype=np.float64)
        dst_pts = np.array([canonical_centers[k] for k, _ in consistent], dtype=np.float64)
        src_mean = src_pts.mean(axis=0)
        dst_mean = dst_pts.mean(axis=0)
        src_c = src_pts - src_mean
        dst_c = dst_pts - dst_mean
        denom = float(np.sum(src_c * src_c))
        if denom > 1e-6:
            # Complex-number least-squares similarity (2D)
            a = float(np.sum(src_c[:, 0] * dst_c[:, 0] + src_c[:, 1] * dst_c[:, 1])) / denom
            b = float(np.sum(src_c[:, 0] * dst_c[:, 1] - src_c[:, 1] * dst_c[:, 0])) / denom
            tx = dst_mean[0] - (a * src_mean[0] - b * src_mean[1])
            ty = dst_mean[1] - (b * src_mean[0] + a * src_mean[1])
            H_img_to_panel = np.array(
                [
                    [a, -b, tx],
                    [b, a, ty],
                    [0.0, 0.0, 1.0],
                ],
                dtype=np.float64,
            )
            diag["matched_landmarks"] = [k for k, _ in consistent]
    elif "G" in found and found["G"]["scale_px_m"] >= 240.0:
        # Single strong yellow Gas housing fallback (upright scale + translation)
        g = found["G"]
        s = 1000.0 / g["scale_px_m"]
        dst_x, dst_y = canonical_centers["G"]
        H_img_to_panel = np.array(
            [
                [s, 0.0, dst_x - s * g["cx"]],
                [0.0, s, dst_y - s * g["cy"]],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        diag["matched_landmarks"] = ["G_single"]
    elif "T" in found and found["T"].get("has_red") and found["T"]["scale_px_m"] >= 240.0:
        # Single strong white dial with red needle fallback
        t = found["T"]
        s = 1000.0 / t["scale_px_m"]
        dst_x, dst_y = canonical_centers["T"]
        H_img_to_panel = np.array(
            [
                [s, 0.0, dst_x - s * t["cx"]],
                [0.0, s, dst_y - s * t["cy"]],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        diag["matched_landmarks"] = ["T_single"]

    if H_img_to_panel is None:
        return PanelAlignment(
            station_id=station_hint,
            tag_id=None,
            tag_detected=False,
            homography_ok=False,
            detection_method="none",
            diagnostics=diag,
        )

    ok, H_inv, panel_corners_img = _validate_homography(H_img_to_panel, w, h)
    if not ok or H_inv is None:
        return PanelAlignment(
            station_id=station_hint,
            tag_id=None,
            tag_detected=False,
            homography_ok=False,
            detection_method="none",
            diagnostics={**diag, "fallback_homography_invalid": True},
        )

    rectified = cv2.warpPerspective(
        image_rgb,
        H_img_to_panel,
        (PANEL_WIDTH_PX, PANEL_HEIGHT_PX),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(0, 0, 0),
    )
    backboard = estimate_backboard_rgb(rectified)
    return PanelAlignment(
        station_id=station_hint if station_hint else "UNKNOWN",
        tag_id=None,
        tag_detected=False,
        homography_ok=True,
        detection_method="housing_fallback",
        H_img_to_panel=H_img_to_panel,
        H_panel_to_img=H_inv,
        rectified_panel=rectified,
        tag_corners_img=None,
        panel_corners_img=panel_corners_img,
        backboard_rgb=backboard,
        diagnostics=diag,
    )


def align_station_panel(
    image_rgb: np.ndarray,
    station_hint: str | None = None,
    gray: np.ndarray | None = None,
    blur_laplacian: float | None = None,
) -> PanelAlignment:
    """Detect AprilTag 36h11 and rectify station panel to canonical 1680x960 RGB.

    Falls back to housing contour + color alignment when AprilTag is missing/occluded.
    """
    h, w = image_rgb.shape[:2]
    if gray is None:
        gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)

    tag_result = _detect_apriltag_multipass(gray, station_hint=station_hint, blur_laplacian=blur_laplacian)
    if tag_result is not None:
        tag_id, tag_corners, pass_name = tag_result
        station_id = TAG_ID_TO_STATION[tag_id]
        H_img_to_panel = cv2.getPerspectiveTransform(
            tag_corners.astype(np.float32),
            TAG_CORNERS_CANONICAL,
        )
        ok, H_inv, panel_corners_img = _validate_homography(H_img_to_panel, w, h)
        if ok and H_inv is not None:
            rectified = cv2.warpPerspective(
                image_rgb,
                H_img_to_panel,
                (PANEL_WIDTH_PX, PANEL_HEIGHT_PX),
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=(0, 0, 0),
            )
            backboard = estimate_backboard_rgb(rectified)
            # Reprojection check on tag corners
            reproj = project_points(H_img_to_panel, tag_corners)
            reproj_err = float(np.mean(np.linalg.norm(reproj - TAG_CORNERS_CANONICAL, axis=1)))
            return PanelAlignment(
                station_id=station_id,
                tag_id=tag_id,
                tag_detected=True,
                homography_ok=True,
                detection_method="apriltag_homography",
                H_img_to_panel=H_img_to_panel,
                H_panel_to_img=H_inv,
                rectified_panel=rectified,
                tag_corners_img=tag_corners,
                panel_corners_img=panel_corners_img,
                backboard_rgb=backboard,
                diagnostics={
                    "apriltag_pass": pass_name,
                    "tag_reproj_err_px": round(reproj_err, 4),
                },
            )

    # Fallback when AprilTag is missing, occluded, or homography invalid
    return _fallback_housing_alignment(image_rgb, station_hint=station_hint)
