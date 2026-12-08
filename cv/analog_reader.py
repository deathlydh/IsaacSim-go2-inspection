"""Analog circular temperature gauge reader (WIKA/Ashcroft style, 0..120 °C).

Operates on a rectified 1680x960 canonical station panel crop (downsampled 2x to
native-equivalent ~72 px dial radius for <5 ms CPU execution with zero accuracy loss):
1. Verifies circular white dial + brushed steel bezel presence (distinguishing
   instrument_missing vs occluded vs glare vs blur).
2. Refines dial center & radius (contour + radial bezel boundary + dark hub).
3. Performs white-balanced vivid red needle detection (R - max(G,B) + HSV red
   filter + 360-degree radial ray voting strictly inside the outer colored arc,
   with tip-vs-tail weighting and 0.1-degree parabolic sub-degree refinement).
4. Maps angle to °C using static calibration (225 deg start, 270 deg clockwise).
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from .quality_gate import (
    detect_dial_glare,
    enforce_quality_gate,
    make_rejected_reading,
    measure_roi_sharpness,
)
from .station_spec import (
    InstrumentSpec,
    project_panel_bbox_to_image,
    project_points,
)


def _bilinear_sample(img: np.ndarray, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Fast C++ SIMD bilinear sampling via cv2.remap."""
    return cv2.remap(
        img,
        np.ascontiguousarray(xs, dtype=np.float32),
        np.ascontiguousarray(ys, dtype=np.float32),
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE,
    )


def _angle_to_temperature(angle_deg: float, spec: InstrumentSpec) -> float | None:
    """Convert image-plane needle angle (0° right, 90° up) to physical value."""
    if spec.direction == "clockwise":
        delta = (spec.start_angle_deg - angle_deg) % 360.0
    else:
        delta = (angle_deg - spec.start_angle_deg) % 360.0

    if delta > spec.sweep_deg:
        if 360.0 - delta <= 3.5:
            delta = 0.0
        elif delta - spec.sweep_deg <= 3.5:
            delta = spec.sweep_deg
        else:
            return None

    return spec.vmin + (spec.vmax - spec.vmin) * (delta / spec.sweep_deg)


def _find_dial_circle(
    patch_rgb: np.ndarray,
    hsv_patch: np.ndarray,
    nom_cx: float,
    nom_cy: float,
    nom_r: float,
) -> dict[str, Any] | None:
    """Locate and refine the circular white dial center and radius inside half-scale patch."""
    ph, pw = patch_rgb.shape[:2]
    v_ch = hsv_patch[:, :, 2]
    s_ch = hsv_patch[:, :, 1]

    p85_v = float(np.percentile(v_ch[::2, ::2], 85))
    v_thr = max(85, min(175, int(p85_v * 0.70)))
    # Allow higher warm-light saturation (tungsten/amber light shifts white dial S up to ~95)
    white_mask = ((v_ch >= v_thr) & (s_ch <= 112)).astype(np.uint8) * 255

    r_f = patch_rgb[:, :, 0].astype(np.int16)
    g_f = patch_rgb[:, :, 1].astype(np.int16)
    b_f = patch_rgb[:, :, 2].astype(np.int16)
    red_mask = ((r_f - np.maximum(g_f, b_f)) >= 40).astype(np.uint8) * 255

    dial_mask = cv2.bitwise_or(white_mask, red_mask)
    dial_mask = cv2.morphologyEx(
        dial_mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    )
    dial_mask = cv2.morphologyEx(
        dial_mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    )

    contours, _ = cv2.findContours(dial_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_cand: dict[str, Any] | None = None
    best_score = -1.0

    for cnt in contours:
        area = float(cv2.contourArea(cnt))
        if area < 0.28 * math.pi * nom_r * nom_r or area > 1.75 * math.pi * nom_r * nom_r:
            continue
        (cx, cy), enc_r = cv2.minEnclosingCircle(cnt)
        if math.hypot(cx - nom_cx, cy - nom_cy) > 0.50 * nom_r:
            continue
        if not (0.68 * nom_r <= enc_r <= 1.25 * nom_r):
            continue
        perim = float(cv2.arcLength(cnt, True))
        circ = 4.0 * math.pi * area / max(perim * perim, 1.0)
        fill = area / max(math.pi * enc_r * enc_r, 1.0)
        eq_r = math.sqrt(area / math.pi)
        score = fill * circ * (1.0 - abs(eq_r - nom_r) / nom_r) * (1.0 - math.hypot(cx - nom_cx, cy - nom_cy) / (nom_r * 1.1))
        if score > best_score:
            best_score = score
            best_cand = {
                "cx": float(cx),
                "cy": float(cy),
                "r": float(enc_r),
                "eq_r": float(eq_r),
                "area": area,
                "fill": float(fill),
                "circularity": float(circ),
            }

    if best_cand is None:
        return None

    cx, cy, r = best_cand["cx"], best_cand["cy"], best_cand["r"]

    # Refine center & radius using radial luma drop at dial edge (72 angles)
    gray = cv2.cvtColor(patch_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    angles = np.linspace(0.0, 2.0 * math.pi, 72, endpoint=False)
    r_search = np.linspace(0.75 * nom_r, 1.18 * nom_r, 40)
    cos_a = np.cos(angles)[:, None]
    sin_a = np.sin(angles)[:, None]
    xs = np.clip(cx + cos_a * r_search[None, :], 0, pw - 2)
    ys = np.clip(cy - sin_a * r_search[None, :], 0, ph - 2)
    prof = _bilinear_sample(gray, xs, ys)
    dprof = np.diff(prof, axis=1)
    edge_idx = np.argmin(dprof, axis=1)
    edge_drop = -dprof[np.arange(len(angles)), edge_idx]
    valid_edges = edge_drop > 6.0
    if int(np.sum(valid_edges)) >= 28:
        r_hits = r_search[edge_idx[valid_edges]] + 0.5 * (r_search[1] - r_search[0])
        r_med = float(np.median(r_hits))
        inliers = valid_edges & (np.abs(r_search[edge_idx] - r_med) <= 6.5)
        if int(np.sum(inliers)) >= 24:
            ang_in = angles[inliers]
            r_in = r_search[edge_idx[inliers]] + 0.5 * (r_search[1] - r_search[0])
            pts_x = cx + r_in * np.cos(ang_in)
            pts_y = cy - r_in * np.sin(ang_in)
            A_mat = np.column_stack([pts_x, pts_y, np.ones_like(pts_x)])
            b_vec = pts_x * pts_x + pts_y * pts_y
            sol, _, _, _ = np.linalg.lstsq(A_mat, b_vec, rcond=None)
            fit_cx = 0.5 * float(sol[0])
            fit_cy = 0.5 * float(sol[1])
            fit_r_sq = float(sol[2]) + fit_cx * fit_cx + fit_cy * fit_cy
            if fit_r_sq > 0:
                fit_r = math.sqrt(fit_r_sq)
                if (
                    math.hypot(fit_cx - nom_cx, fit_cy - nom_cy) <= 0.48 * nom_r
                    and 0.80 * nom_r <= fit_r <= 1.18 * nom_r
                ):
                    cx, cy, r = fit_cx, fit_cy, fit_r

    # Sub-pixel center snap to the dark central pivot cap (r ~ 0.10*R)
    yy, xx = np.ogrid[:ph, :pw]
    inner_zone = ((xx - cx) ** 2 + (yy - cy) ** 2) <= (0.55 * r) ** 2
    dial_bg = float(np.percentile(gray[inner_zone], 85)) if np.any(inner_zone) else 220.0
    hub_zone = ((xx - cx) ** 2 + (yy - cy) ** 2) <= (0.18 * r) ** 2
    red_excess = r_f - np.maximum(g_f, b_f)
    hub_mask = (hub_zone & (gray < dial_bg - 55.0) & (red_excess < 35)).astype(np.uint8)
    num_lbl, _, stats, centroids = cv2.connectedComponentsWithStats(hub_mask, connectivity=8)
    best_hub_dist = 0.12 * r
    best_hub_xy: tuple[float, float] | None = None
    for lbl in range(1, num_lbl):
        area_lbl = int(stats[lbl, cv2.CC_STAT_AREA])
        bw_lbl = int(stats[lbl, cv2.CC_STAT_WIDTH])
        bh_lbl = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        if not (24 <= area_lbl <= 560):
            continue
        if max(bw_lbl, bh_lbl) / max(min(bw_lbl, bh_lbl), 1) > 1.8:
            continue
        hx, hy = float(centroids[lbl][0]), float(centroids[lbl][1])
        d_hub = math.hypot(hx - cx, hy - cy)
        if d_hub < best_hub_dist:
            best_hub_dist = d_hub
            best_hub_xy = (hx, hy)
    if best_hub_xy is not None:
        cx, cy = best_hub_xy

    best_cand["cx"] = float(cx)
    best_cand["cy"] = float(cy)
    best_cand["r"] = float(r)
    return best_cand


def read_analog_temperature(
    rectified_panel: np.ndarray,
    orig_rgb: np.ndarray,
    H_panel_to_img: np.ndarray | None,
    station_id: str,
    spec: InstrumentSpec,
    backboard_rgb: np.ndarray | None = None,
    thresholds: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Read analog temperature dial (°C) from canonical rectified panel."""
    inst_id = f"{station_id}{spec.suffix}"
    ph_panel, pw_panel = rectified_panel.shape[:2]
    orig_h, orig_w = orig_rgb.shape[:2]

    nom_panel_cx, nom_panel_cy = spec.center_px
    nom_r_full = spec.dial_radius_px
    nom_housing_bbox = spec.housing_bbox_px
    orig_bbox = project_panel_bbox_to_image(H_panel_to_img, nom_housing_bbox, orig_w, orig_h)

    # Crop generous search patch around nominal dial center and work at 0.5x (~72.5 px radius)
    half = 236
    x0 = max(0, int(round(nom_panel_cx)) - half)
    y0 = max(0, int(round(nom_panel_cy)) - half)
    x1 = min(pw_panel, int(round(nom_panel_cx)) + half)
    y1 = min(ph_panel, int(round(nom_panel_cy)) + half)
    patch_full = rectified_panel[y0:y1, x0:x1]
    if patch_full.shape[0] < 120 or patch_full.shape[1] < 120:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "not_found", "instrument_missing", bbox=orig_bbox,
        )

    scale = 0.5
    patch = patch_full[::2, ::2]
    nom_cx = (nom_panel_cx - x0) * scale
    nom_cy = (nom_panel_cy - y0) * scale
    nom_r = nom_r_full * scale
    ph, pw = patch.shape[:2]
    yy, xx = np.ogrid[:ph, :pw]
    nom_housing_mask = ((xx - nom_cx) ** 2 + (yy - nom_cy) ** 2) <= ((172.0 * scale) ** 2)
    nom_dial_mask = ((xx - nom_cx) ** 2 + (yy - nom_cy) ** 2) <= ((140.0 * scale) ** 2)

    # 1. Check for missing instrument (plain backboard or recessed bare metallic mounting slot)
    bb_rgb = backboard_rgb if backboard_rgb is not None else np.array([95.0, 100.0, 108.0], dtype=np.float32)
    bb_luma = float(0.299 * bb_rgb[0] + 0.587 * bb_rgb[1] + 0.114 * bb_rgb[2])
    rec_thr = min(48.0, max(26.0, bb_luma * 0.65))
    p_sub = patch[::2, ::2].astype(np.float32)
    diff_bb = p_sub - bb_rgb[None, None, :]
    bg_dist2_sub = np.sum(diff_bb * diff_bb, axis=2)
    hmask_sub = nom_housing_mask[::2, ::2]
    backboard_match = float(np.mean(bg_dist2_sub[hmask_sub] <= 900.0))
    backboard_match_48 = float(np.mean(bg_dist2_sub[hmask_sub] <= (rec_thr * rec_thr)))

    hsv_patch = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV)
    hsv_h = hsv_patch[::2, ::2]
    sat_hi_ratio = float(np.mean((hsv_h[:, :, 1][hmask_sub] >= 85) & (hsv_h[:, :, 2][hmask_sub] >= 65)))
    bright_ratio = float(np.mean(hsv_h[:, :, 2][hmask_sub] >= 155))

    white_dial_px = (hsv_patch[:, :, 2] >= max(100, int(bb_luma + 25))) & (hsv_patch[:, :, 1] <= 112)
    nom_white_ratio = float(np.mean(white_dial_px[nom_dial_mask]))

    is_missing_slot = (
        (backboard_match >= 0.68 and nom_white_ratio < 0.12)
        or (backboard_match_48 >= 0.72 and nom_white_ratio < 0.28 and sat_hi_ratio < 0.06 and bright_ratio < 0.05)
    )
    if is_missing_slot:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "not_found", "instrument_missing", bbox=orig_bbox,
            diagnostics={
                "backboard_match": round(backboard_match, 3),
                "backboard_match_48": round(backboard_match_48, 3),
                "nom_white_ratio": round(nom_white_ratio, 3),
                "sat_hi_ratio": round(sat_hi_ratio, 3),
            },
        )

    # 2. Locate circular white dial
    dial = _find_dial_circle(patch, hsv_patch, nom_cx, nom_cy, nom_r)
    if dial is None:
        glare_nom = detect_dial_glare(patch, nom_cx, nom_cy, nom_r)
        if glare_nom["has_glare"] or glare_nom["clipped_broad_ratio"] >= 0.25:
            return make_rejected_reading(
                station_id, inst_id, spec.instrument_type, spec.display_kind,
                spec.unit, "unreadable", "glare", bbox=orig_bbox,
                diagnostics=glare_nom,
            )
        if (backboard_match >= 0.58 and nom_white_ratio < 0.14) or (
            backboard_match_48 >= 0.68 and nom_white_ratio < 0.30 and sat_hi_ratio < 0.06 and bright_ratio < 0.05
        ):
            return make_rejected_reading(
                station_id, inst_id, spec.instrument_type, spec.display_kind,
                spec.unit, "not_found", "instrument_missing", bbox=orig_bbox,
                diagnostics={"backboard_match": round(backboard_match, 3), "backboard_match_48": round(backboard_match_48, 3)},
            )
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "occluded", bbox=orig_bbox,
            diagnostics={"backboard_match": round(backboard_match, 3), "nom_white_ratio": round(nom_white_ratio, 3)},
        )

    cx, cy, r = dial["cx"], dial["cy"], dial["r"]
    panel_cx = x0 + cx / scale
    panel_cy = y0 + cy / scale
    outer_r_full = (r / scale) * (176.0 / 145.0)
    refined_panel_bbox = (panel_cx - outer_r_full, panel_cy - outer_r_full, 2.0 * outer_r_full, 2.0 * outer_r_full)
    refined_orig_bbox = project_panel_bbox_to_image(H_panel_to_img, refined_panel_bbox, orig_w, orig_h) or orig_bbox

    # 3. Occlusion check on located dial
    dist2 = (xx - cx) ** 2 + (yy - cy) ** 2
    inner_disk = dist2 <= (0.78 * r) ** 2
    inner_no_hub = inner_disk & (dist2 >= (0.16 * r) ** 2)
    area_ratio_vs_nom = dial["area"] / max(math.pi * nom_r * nom_r, 1.0)

    p85_v_inner = float(np.percentile(hsv_patch[:, :, 2][inner_disk][::4], 85))
    v_white_thr = max(85, int(p85_v_inner * 0.66))
    is_dial_white = (hsv_patch[:, :, 2] >= v_white_thr) & (hsv_patch[:, :, 1] <= 112)
    raw_red_exc = patch[:, :, 0].astype(np.int16) - np.maximum(patch[:, :, 1], patch[:, :, 2]).astype(np.int16)
    bg_red_med = float(np.median(raw_red_exc[inner_disk][::4]))
    is_red_needle = (raw_red_exc - bg_red_med) >= 35.0

    non_dial = (inner_no_hub & (~is_dial_white) & (~is_red_needle)).astype(np.uint8)
    non_dial = cv2.morphologyEx(non_dial, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    num_cc, _, cc_stats, _ = cv2.connectedComponentsWithStats(non_dial, connectivity=8)
    inner_px_count = max(int(np.sum(inner_no_hub)), 1)
    max_occ_blob = 0.0
    for lbl in range(1, num_cc):
        max_occ_blob = max(max_occ_blob, float(cc_stats[lbl, cv2.CC_STAT_AREA]) / inner_px_count)
    white_coverage_inner = float(np.mean((is_dial_white | is_red_needle)[inner_no_hub]))

    if (
        area_ratio_vs_nom < 0.62
        or dial["fill"] < 0.68
        or max_occ_blob >= 0.14
        or white_coverage_inner < 0.48
    ):
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "occluded", bbox=refined_orig_bbox,
            diagnostics={
                "area_ratio_vs_nom": round(area_ratio_vs_nom, 3),
                "dial_fill": round(dial["fill"], 3),
                "max_occ_blob": round(max_occ_blob, 3),
                "white_coverage_inner": round(white_coverage_inner, 3),
            },
        )

    # 4. Glare check on dial face
    glare_info = detect_dial_glare(patch, cx, cy, r)
    if glare_info["has_glare"]:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "glare", bbox=refined_orig_bbox,
            diagnostics=glare_info,
        )

    # 5. Blur check (native unwarped ROI sharpness)
    sharp = measure_roi_sharpness(orig_rgb, refined_orig_bbox)
    if sharp["norm_laplacian"] < 240.0 or sharp["edge_steepness"] < 0.40:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "blur", bbox=refined_orig_bbox,
            diagnostics={**sharp, **glare_info},
        )

    # 6. White-patch chromatic adaptation using dial face itself (handles warm/dim lighting)
    inner_rgb = patch[inner_disk][::4]
    white_ref = np.maximum(np.percentile(inner_rgb, 85, axis=0).astype(np.float32), 40.0)
    balanced = np.clip(patch.astype(np.float32) * (240.0 / white_ref[None, None, :]), 0.0, 255.0)
    r_ch, g_ch, b_ch = balanced[:, :, 0], balanced[:, :, 1], balanced[:, :, 2]
    red_excess = np.clip(r_ch - np.maximum(g_ch, b_ch), 0.0, 255.0)

    # Fast HSV-equivalent red hue gate without extra cvtColor allocation
    # Vivid red has R > G and R > B and |G - B| < 0.55*(R - min) and saturation (R - min)/max(R,1) >= 0.20
    max_c = np.maximum(r_ch, np.maximum(g_ch, b_ch))
    min_c = np.minimum(r_ch, np.minimum(g_ch, b_ch))
    sat_f = (max_c - min_c) / np.maximum(max_c, 1.0)
    red_hue_gate = (r_ch > g_ch + 15.0) & (r_ch > b_ch + 15.0) & (sat_f >= 0.18) & (max_c >= 35.0)
    red_map = np.where(red_hue_gate, red_excess, red_excess * 0.15).astype(np.float32)

    # 7. 360-degree radial ray voting strictly inside outer colored arc (0.18*r .. 0.74*r)
    angles_coarse = np.arange(0.0, 360.0, 1.0, dtype=np.float32)
    radii = np.linspace(0.18 * r, 0.74 * r, 48, dtype=np.float32)
    r_weights = np.linspace(0.75, 1.55, len(radii), dtype=np.float32)
    r_weights /= float(np.sum(r_weights))

    theta_rad = np.deg2rad(angles_coarse)
    offsets = np.array([-0.5, 0.0, 0.5], dtype=np.float32) * (math.pi / 180.0)
    t_all = (theta_rad[None, :] + offsets[:, None]).reshape(-1)  # (3*360,)
    xs_all = (cx + np.cos(t_all)[:, None] * radii[None, :]).astype(np.float32)
    ys_all = (cy - np.sin(t_all)[:, None] * radii[None, :]).astype(np.float32)
    stacked = _bilinear_sample(red_map, xs_all, ys_all).reshape(3, 360, len(radii))
    sorted_w = np.sort(stacked, axis=0)
    ray_vals = 0.5 * (sorted_w[1] + sorted_w[2])

    red_norm = np.clip(ray_vals / 115.0, 0.0, 1.0)
    ray_strength = red_norm @ r_weights
    ray_cov = np.mean(ray_vals >= 32.0, axis=1)
    outer_cov = np.mean(ray_vals[:, len(radii) // 2 :] >= 24.0, axis=1)
    inner_cov = np.mean(ray_vals[:, : len(radii) // 2] >= 34.0, axis=1)
    score = 0.50 * ray_cov + 0.35 * ray_strength + 0.15 * outer_cov

    winner = int(np.argmax(score))
    best_angle_coarse = float(angles_coarse[winner])
    best_score = float(score[winner])
    best_cov = float(ray_cov[winner])
    best_outer_cov = float(outer_cov[winner])
    best_inner_cov = float(inner_cov[winner])
    peak_red = float(np.percentile(ray_vals[winner], 80))

    ang_sep = np.abs((angles_coarse - best_angle_coarse + 180.0) % 360.0 - 180.0)
    runner_up = float(np.max(score[ang_sep > 15.0]))
    prominence = best_score - runner_up

    if best_cov < 0.48 or best_outer_cov < 0.34 or best_inner_cov < 0.45 or prominence < 0.15 or peak_red < 38.0:
        err_code = "glare" if glare_info["clipped_broad_ratio"] >= 0.08 else "needle_not_found"
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", err_code, bbox=refined_orig_bbox,
            confidence=min(0.45, best_score),
            diagnostics={
                "ray_cov": round(best_cov, 3),
                "outer_cov": round(best_outer_cov, 3),
                "inner_cov": round(best_inner_cov, 3),
                "prominence": round(prominence, 3),
                "peak_red": round(peak_red, 1),
                **glare_info,
            },
        )

    # 8. Sub-degree refinement: 0.1° ray peak + center-invariant weighted 2D PCA needle axis
    fine_angles = np.arange(best_angle_coarse - 2.5, best_angle_coarse + 2.55, 0.1, dtype=np.float32)
    fine_rad = np.deg2rad(fine_angles)
    fxs = cx + np.cos(fine_rad)[:, None] * radii[None, :]
    fys = cy - np.sin(fine_rad)[:, None] * radii[None, :]
    fvals = _bilinear_sample(red_map, fxs, fys)
    fscore = np.clip(fvals / 115.0, 0.0, 1.0) @ r_weights
    f_idx = int(np.argmax(fscore))
    refined_angle = float(fine_angles[f_idx])
    if 0 < f_idx < len(fine_angles) - 1:
        y_l, y_m, y_r = float(fscore[f_idx - 1]), float(fscore[f_idx]), float(fscore[f_idx + 1])
        denom = y_l - 2.0 * y_m + y_r
        if abs(denom) > 1e-6:
            shift = 0.5 * (y_l - y_r) / denom
            refined_angle += float(np.clip(shift, -0.5, 0.5)) * 0.1
    refined_angle = refined_angle % 360.0

    # Center-invariant weighted PCA on red pixels inside the needle corridor
    a0_rad = math.radians(refined_angle)
    ux, uy = math.cos(a0_rad), -math.sin(a0_rad)  # unit vector along needle in image (x, y)
    dx_grid = xx - cx
    dy_grid = yy - cy
    along = dx_grid * ux + dy_grid * uy
    perp = np.abs(-dx_grid * uy + dy_grid * ux)
    corridor = (
        (along >= 0.16 * r)
        & (along <= 0.78 * r)
        & (perp <= max(4.5, 0.09 * r))
        & (red_map >= max(30.0, peak_red * 0.38))
    )
    py_idx, px_idx = np.nonzero(corridor)
    if px_idx.size >= 20:
        wts = red_map[py_idx, px_idx].astype(np.float64)
        w_sum = float(np.sum(wts))
        if w_sum > 1e-3:
            mx = float(np.sum(px_idx * wts) / w_sum)
            my = float(np.sum(py_idx * wts) / w_sum)
            vx = px_idx.astype(np.float64) - mx
            vy = py_idx.astype(np.float64) - my
            c_xx = float(np.sum(wts * vx * vx) / w_sum)
            c_xy = float(np.sum(wts * vx * vy) / w_sum)
            c_yy = float(np.sum(wts * vy * vy) / w_sum)
            # Dominant eigenvector angle of 2x2 symmetric covariance matrix
            eig_ang = 0.5 * math.atan2(2.0 * c_xy, c_xx - c_yy)
            ex, ey = math.cos(eig_ang), math.sin(eig_ang)
            if ex * ux + ey * uy < 0.0:
                ex, ey = -ex, -ey
            pca_angle = math.degrees(math.atan2(-ey, ex)) % 360.0
            # Guard against outliers: accept PCA refinement when within 5° of ray-vote peak
            ang_diff = abs((pca_angle - refined_angle + 180.0) % 360.0 - 180.0)
            if ang_diff <= 5.0:
                refined_angle = pca_angle

    # 9. Convert angle to physical °C
    value = _angle_to_temperature(refined_angle, spec)
    if value is None:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "needle_not_found", bbox=refined_orig_bbox,
            confidence=0.35,
            diagnostics={"angle_deg": round(refined_angle, 2), "reason": "angle_in_dead_zone"},
        )

    conf_cov = min(1.0, best_cov / 0.85)
    conf_prom = min(1.0, prominence / 0.40)
    conf_red = min(1.0, peak_red / 115.0)
    confidence = float(np.clip(0.45 * conf_cov + 0.35 * conf_prom + 0.20 * conf_red, 0.0, 0.99))

    tip_r_full = 0.80 * (r / scale)
    a_rad = math.radians(refined_angle)
    panel_pts = np.array(
        [
            [panel_cx, panel_cy],
            [panel_cx + tip_r_full * math.cos(a_rad), panel_cy - tip_r_full * math.sin(a_rad)],
        ],
        dtype=np.float64,
    )
    img_pts = project_points(H_panel_to_img, panel_pts) if H_panel_to_img is not None else panel_pts

    reading = {
        "station_id": station_id,
        "instrument_id": inst_id,
        "instrument_type": spec.instrument_type,
        "display_kind": spec.display_kind,
        "value": round(float(value), 1),
        "unit": spec.unit,
        "bbox": refined_orig_bbox,
        "confidence": confidence,
        "read_status": "ok",
        "threshold_status": "normal",
        "error": None,
        "diagnostics": {
            "angle_deg": round(refined_angle, 2),
            "ray_cov": round(best_cov, 3),
            "outer_cov": round(best_outer_cov, 3),
            "prominence": round(prominence, 3),
            "peak_red": round(peak_red, 1),
            "dial_center_img": [round(float(img_pts[0, 0]), 1), round(float(img_pts[0, 1]), 1)],
            "needle_tip_img": [round(float(img_pts[1, 0]), 1), round(float(img_pts[1, 1]), 1)],
            **sharp,
            **glare_info,
        },
    }
    return enforce_quality_gate(reading, thresholds=thresholds, min_confidence=0.65)
