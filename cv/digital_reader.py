"""Digital 7-segment + template-matching OCR reader for Gas, Humidity, and CO2.

Handles Honeywell/Dräger Gas (% LEL, XX.X), Vaisala/Testo Humidity (% RH, XX.X),
and NDIR CO2 (ppm, 300..5000 integer) from canonical 1680x960 rectified panels:
1. Verifies instrument housing & dark OLED/LCD screen bezel presence.
2. Localizes active screen inside search ROI and resizes to canonical 260x130.
3. Runs quality gate checks (missing, occluded, glare, blur, dead/corrupted display).
4. Extracts illumination-invariant foreground (max RGB channel, polarity fallback).
5. Segments 7-segment digits + decimal point with narrow-'1' handling and global row height.
6. Classifies each digit via BOTH 7-segment bitmask activation (a..g + interior holes
   + half-segment continuity) AND normalized cross-correlation against canonical 0-9 templates.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from .quality_gate import (
    detect_screen_glare,
    enforce_quality_gate,
    make_rejected_reading,
    measure_roi_sharpness,
)
from .station_spec import InstrumentSpec, project_panel_bbox_to_image

# Canonical normalized screen & digit template sizes
CANON_SCREEN_W: int = 260
CANON_SCREEN_H: int = 130
TEMPLATE_W: int = 44
TEMPLATE_H: int = 80

# Standard 7-segment bitmasks: (a, b, c, d, e, f, g)
#   a: top, b: top-right, c: bot-right, d: bottom, e: bot-left, f: top-left, g: middle
DIGIT_TO_SEGMENTS: dict[int, tuple[int, ...]] = {
    0: (1, 1, 1, 1, 1, 1, 0),
    1: (0, 1, 1, 0, 0, 0, 0),
    2: (1, 1, 0, 1, 1, 0, 1),
    3: (1, 1, 1, 1, 0, 0, 1),
    4: (0, 1, 1, 0, 0, 1, 1),
    5: (1, 0, 1, 1, 0, 1, 1),
    6: (1, 0, 1, 1, 1, 1, 1),
    7: (1, 1, 1, 0, 0, 0, 0),
    8: (1, 1, 1, 1, 1, 1, 1),
    9: (1, 1, 1, 1, 0, 1, 1),
}
SEGMENTS_TO_DIGIT: dict[tuple[int, ...], int] = {
    segs: digit for digit, segs in DIGIT_TO_SEGMENTS.items()
}


def render_7seg_digit_mask(
    digit: int,
    w: int = TEMPLATE_W,
    h: int = TEMPLATE_H,
    thickness_ratio: float = 0.16,
) -> np.ndarray:
    """Render a canonical upright rectangular 7-segment digit mask in [0, 1]."""
    canvas = np.zeros((h, w), dtype=np.float32)
    segs = DIGIT_TO_SEGMENTS[digit]
    t = max(2, int(round(w * thickness_ratio)))
    g = max(1, int(round(t * 0.25)))  # small clean gap at corners
    mid_y = h // 2
    half_t = t // 2

    def fill_rect(x0: int, y0: int, x1: int, y1: int) -> None:
        xa, xb = max(0, x0), min(w, x1)
        ya, yb = max(0, y0), min(h, y1)
        if xb > xa and yb > ya:
            canvas[ya:yb, xa:xb] = 1.0

    # a: top horizontal
    if segs[0]:
        fill_rect(t + g, 0, w - t - g, t)
    # b: top-right vertical
    if segs[1]:
        fill_rect(w - t, t + g, w, mid_y - half_t - g)
    # c: bottom-right vertical
    if segs[2]:
        fill_rect(w - t, mid_y + half_t + g, w, h - t - g)
    # d: bottom horizontal
    if segs[3]:
        fill_rect(t + g, h - t, w - t - g, h)
    # e: bottom-left vertical
    if segs[4]:
        fill_rect(0, mid_y + half_t + g, t, h - t - g)
    # f: top-left vertical
    if segs[5]:
        fill_rect(0, t + g, t, mid_y - half_t - g)
    # g: middle horizontal
    if segs[6]:
        fill_rect(t + g, mid_y - half_t, w - t - g, mid_y + half_t + (t % 2))

    # Moderate smoothing gives robustness to rendering thickness, chamfer & slight perspective shear
    return cv2.GaussianBlur(canvas, (7, 7), 1.8)


# Precompute zero-mean unit-norm templates for fast vectorized NCC
_TEMPLATES: dict[int, np.ndarray] = {}
_TEMPLATES_ZM: np.ndarray = np.zeros((10, TEMPLATE_H * TEMPLATE_W), dtype=np.float32)
for _d in range(10):
    _tmpl = render_7seg_digit_mask(_d, TEMPLATE_W, TEMPLATE_H, 0.16)
    _TEMPLATES[_d] = _tmpl
    _flat = _tmpl.reshape(-1)
    _zm = _flat - float(np.mean(_flat))
    _norm = float(np.linalg.norm(_zm))
    _TEMPLATES_ZM[_d] = _zm / max(_norm, 1e-6)


# Probe boxes (x0_frac, y0_frac, x1_frac, y1_frac, orientation) strictly inside segment cores.
# Note: for aspect W/H=0.55 and stroke thickness t=0.145..0.185*W, vertical stroke width is
# 14.5-18.5% of W while horizontal stroke height is 0.55*t = 8.0-10.2% of H.
_SEG_PROBES: tuple[tuple[str, float, float, float, float, str], ...] = (
    ("a", 0.30, 0.01, 0.70, 0.085, "h"),
    ("b", 0.86, 0.20, 0.98, 0.40, "v"),
    ("c", 0.86, 0.60, 0.98, 0.80, "v"),
    ("d", 0.30, 0.915, 0.70, 0.99, "h"),
    ("e", 0.02, 0.60, 0.14, 0.80, "v"),
    ("f", 0.02, 0.20, 0.14, 0.40, "v"),
    ("g", 0.30, 0.46, 0.70, 0.54, "h"),
)
_HOLE_PROBES: tuple[tuple[float, float, float, float], ...] = (
    (0.32, 0.22, 0.68, 0.38),  # upper interior hole
    (0.32, 0.62, 0.68, 0.78),  # lower interior hole
)


def _classify_digit_cell(cell_norm: np.ndarray) -> dict[str, Any]:
    """Classify one normalized 44x80 7-segment digit cell via bitmask + template NCC."""
    h, w = cell_norm.shape
    activations: list[float] = []
    half_break = False

    for _, x0f, y0f, x1f, y1f, orient in _SEG_PROBES:
        x0, x1 = int(round(x0f * w)), int(round(x1f * w))
        y0, y1 = int(round(y0f * h)), int(round(y1f * h))
        roi = cell_norm[y0:y1, x0:x1]
        # Pure core mean is immune to corner bleed & fast (<0.01 ms)
        act = float(roi.mean())
        activations.append(act)

        # Check along-segment continuity (detect partially broken/cut segment)
        if act >= 0.40:
            if orient == "h":
                mid = max(1, roi.shape[1] // 2)
                h1 = float(roi[:, :mid].mean())
                h2 = float(roi[:, mid:].mean())
            else:
                mid = max(1, roi.shape[0] // 2)
                h1 = float(roi[:mid, :].mean())
                h2 = float(roi[mid:, :].mean())
            if min(h1, h2) < 0.18 and max(h1, h2) > 0.55:
                half_break = True

    hole_vals = []
    for x0f, y0f, x1f, y1f in _HOLE_PROBES:
        x0, x1 = int(round(x0f * w)), int(round(x1f * w))
        y0, y1 = int(round(y0f * h)), int(round(y1f * h))
        hole_vals.append(float(np.mean(cell_norm[y0:y1, x0:x1])))
    max_hole = max(hole_vals)

    bitmask = tuple(1 if a >= 0.42 else 0 for a in activations)
    on_acts = [a for a, b in zip(activations, bitmask) if b == 1]
    off_acts = [a for a, b in zip(activations, bitmask) if b == 0]
    min_on = min(on_acts) if on_acts else 0.0
    max_off = max(off_acts) if off_acts else 0.0
    seg_margin = min_on - max_off

    # Vectorized zero-mean NCC against all 10 templates
    flat = cell_norm.reshape(-1)
    zm = flat - float(np.mean(flat))
    znorm = float(np.linalg.norm(zm))
    if znorm < 1e-4:
        ncc_all = np.zeros(10, dtype=np.float32)
    else:
        ncc_all = _TEMPLATES_ZM @ (zm / znorm)
    order = np.argsort(ncc_all)[::-1]
    ncc_digit = int(order[0])
    ncc_best = float(ncc_all[order[0]])
    ncc_second = float(ncc_all[order[1]])
    ncc_margin = ncc_best - ncc_second

    bitmask_digit = SEGMENTS_TO_DIGIT.get(bitmask)

    # Strict defect & ambiguity checks
    if max_hole > 0.32:
        return {
            "ok": False,
            "error": "display_defect",
            "digit": None,
            "confidence": 0.15,
            "bitmask": bitmask,
            "max_hole": round(max_hole, 3),
            "ncc_best": round(ncc_best, 3),
        }
    if half_break:
        return {
            "ok": False,
            "error": "display_defect",
            "digit": None,
            "confidence": 0.20,
            "bitmask": bitmask,
            "reason": "partial_segment_break",
            "ncc_best": round(ncc_best, 3),
        }
    if bitmask_digit is None:
        return {
            "ok": False,
            "error": "display_defect",
            "digit": None,
            "confidence": 0.20,
            "bitmask": bitmask,
            "activations": [round(a, 2) for a in activations],
            "ncc_best": round(ncc_best, 3),
        }
    if seg_margin < 0.22 or min_on < 0.43 or max_off > 0.34:
        return {
            "ok": False,
            "error": "digit_ambiguous",
            "digit": None,
            "confidence": max(0.0, min(0.55, seg_margin)),
            "bitmask": bitmask,
            "seg_margin": round(seg_margin, 3),
            "ncc_best": round(ncc_best, 3),
        }
    if ncc_digit != bitmask_digit:
        # Allow tie-break ONLY when 7-segment bitmask probes are decisively clear AND template NCC agrees closely
        ncc_of_bm = float(ncc_all[bitmask_digit])
        if not (seg_margin >= 0.38 and min_on >= 0.43 and ncc_of_bm >= 0.50 and (ncc_best - ncc_of_bm) <= 0.06):
            return {
                "ok": False,
                "error": "digit_ambiguous",
                "digit": None,
                "confidence": 0.35,
                "bitmask_digit": bitmask_digit,
                "ncc_digit": ncc_digit,
                "ncc_best": round(ncc_best, 3),
                "ncc_bm": round(ncc_of_bm, 3),
            }
    if ncc_best < 0.50:
        return {
            "ok": False,
            "error": "digit_ambiguous",
            "digit": None,
            "confidence": max(0.0, ncc_best),
            "bitmask_digit": bitmask_digit,
            "ncc_best": round(ncc_best, 3),
        }

    # Calibrated confidence score combining segment clarity, NCC fit, and hole cleanliness
    c_seg = min(1.0, seg_margin / 0.54)
    c_ncc = min(1.0, max(0.0, (ncc_best - 0.25) / 0.55))
    c_hole = max(0.0, 1.0 - max_hole / 0.35)
    conf = float(np.clip(0.50 * c_seg + 0.35 * c_ncc + 0.15 * c_hole, 0.0, 0.995))

    return {
        "ok": True,
        "error": None,
        "digit": bitmask_digit,
        "confidence": round(conf, 4),
        "bitmask": bitmask,
        "seg_margin": round(seg_margin, 3),
        "ncc_best": round(ncc_best, 3),
        "ncc_margin": round(ncc_margin, 3),
    }


def _check_housing_and_screen_presence(
    rectified_panel: np.ndarray,
    spec: InstrumentSpec,
    backboard_rgb: np.ndarray,
) -> dict[str, Any]:
    """Verify instrument housing presence, check missing vs occluded, and localize active screen."""
    ph, pw = rectified_panel.shape[:2]
    hx, hy, hw, hh = spec.housing_bbox_px
    sx_nom, sy_nom, sw_nom, sh_nom = spec.screen_bbox_px

    hx0, hy0 = max(0, hx), max(0, hy)
    hx1, hy1 = min(pw, hx + hw), min(ph, hy + hh)
    sx0, sy0 = max(0, sx_nom), max(0, sy_nom)
    sx1, sy1 = min(pw, sx_nom + sw_nom), min(ph, sy_nom + sh_nom)

    housing_crop = rectified_panel[hy0:hy1:4, hx0:hx1:4]
    screen_nom_crop = rectified_panel[sy0:sy1:4, sx0:sx1:4]
    if housing_crop.size == 0 or screen_nom_crop.size == 0:
        return {"status": "missing", "reason": "out_of_panel"}

    bb = backboard_rgb.astype(np.float32)
    bb_luma = float(0.299 * bb[0] + 0.587 * bb[1] + 0.114 * bb[2])
    # Scale recessed-slot distance threshold with lighting so dark OLED screens under dim light
    # never collide with the dark backboard, while dim recessed mounting slots still match.
    rec_thr = min(48.0, max(32.0, bb_luma * 0.68))
    rec_thr2 = rec_thr * rec_thr

    diff_h = housing_crop.astype(np.float32) - bb[None, None, :]
    dist2_h = np.sum(diff_h * diff_h, axis=2)
    diff_s = screen_nom_crop.astype(np.float32) - bb[None, None, :]
    dist2_s = np.sum(diff_s * diff_s, axis=2)
    bb_match_housing = float(np.mean(dist2_h <= 900.0))
    bb_match_screen = float(np.mean(dist2_s <= 900.0))
    bb_match_housing_48 = float(np.mean(dist2_h <= rec_thr2))
    bb_match_screen_48 = float(np.mean(dist2_s <= rec_thr2))

    # Build housing ring mask at quarter-scale (housing minus screen)
    rh_h, rw_h = housing_crop.shape[:2]
    ring_mask = np.ones((rh_h, rw_h), dtype=bool)
    rsx0 = max(0, (sx0 - hx0 - 10) // 4)
    rsy0 = max(0, (sy0 - hy0 - 10) // 4)
    rsx1 = min(rw_h, (sx1 - hx0 + 10) // 4)
    rsy1 = min(rh_h, (sy1 - hy0 + 10) // 4)
    ring_mask[rsy0:rsy1, rsx0:rsx1] = False

    # Instrument-specific housing color signature (must ALSO differ from metallic backboard!)
    hsv_h = cv2.cvtColor(housing_crop, cv2.COLOR_RGB2HSV)
    sat_hi_housing = float(np.mean((hsv_h[:, :, 1] >= 85) & (hsv_h[:, :, 2] >= 65)))
    bright_housing = float(np.mean(hsv_h[:, :, 2] >= 150))
    screen_max_ch = np.max(screen_nom_crop, axis=2)
    screen_peak = float(np.percentile(screen_max_ch, 98))
    screen_med_luma = float(np.median(screen_max_ch))

    ring_hsv_h = hsv_h[:, :, 0][ring_mask]
    ring_hsv_s = hsv_h[:, :, 1][ring_mask]
    ring_hsv_v = hsv_h[:, :, 2][ring_mask]
    ring_not_bb = dist2_h[ring_mask] > 784.0  # RGB Euclidean distance > 28 from backboard
    if spec.suffix == "G":
        housing_sig = float(np.mean(ring_not_bb & (ring_hsv_h >= 12) & (ring_hsv_h <= 45) & (ring_hsv_s >= 55) & (ring_hsv_v >= 55)))
    elif spec.suffix == "H":
        # True Vaisala teal (#265C66) has strong green/cyan separation over red (even under warm dim light),
        # whereas slate-grey backboards & missing mounting slots have G-R <= 12.
        ring_rgb = housing_crop[ring_mask].astype(np.float32)
        r_r, g_r, b_r = ring_rgb[:, 0], ring_rgb[:, 1], ring_rgb[:, 2]
        is_teal = (g_r > r_r + 12.0) & (g_r > r_r * 1.28) & (b_r > r_r + 6.0) & (g_r >= 24.0)
        housing_sig = float(np.mean(ring_not_bb & is_teal))
    else:  # C dark anodized housing
        housing_sig = float(np.mean(ring_not_bb & (ring_hsv_v <= min(115, bb_luma - 12))))

    # Missing check: bare backboard OR recessed neutral steel mounting footprint (no housing, no dark OLED screen, no chromatic cover)
    has_dark_oled = screen_med_luma < bb_luma * 0.45
    is_bare_missing = bb_match_housing >= 0.66 and bb_match_screen >= 0.60 and housing_sig < 0.22 and not has_dark_oled
    is_recessed_missing = (
        bb_match_housing_48 >= 0.72
        and bb_match_screen_48 >= 0.68
        and sat_hi_housing < 0.06
        and bright_housing < 0.05
        and screen_peak < 130.0
        and not has_dark_oled
        and (spec.suffix == "C" or housing_sig < 0.20)
    )
    if is_bare_missing or is_recessed_missing:
        return {
            "status": "missing",
            "bb_match_housing": round(bb_match_housing, 3),
            "bb_match_screen": round(bb_match_screen, 3),
            "bb_match_housing_48": round(bb_match_housing_48, 3),
            "sat_hi_housing": round(sat_hi_housing, 3),
            "housing_sig": round(housing_sig, 3),
        }

    # Localize exact dark OLED/LCD screen at 0.5x scale inside generous search window (~1.2 ms)
    pad_x, pad_y = 66, 54
    rx0, ry0 = max(0, sx_nom - pad_x), max(0, sy_nom - pad_y)
    rx1, ry1 = min(pw, sx_nom + sw_nom + pad_x), min(ph, sy_nom + sh_nom + pad_y)
    search_rgb = rectified_panel[ry0:ry1:2, rx0:rx1:2]
    search_gray = cv2.cvtColor(search_rgb, cv2.COLOR_RGB2GRAY)

    nom_in_s = cv2.cvtColor(screen_nom_crop, cv2.COLOR_RGB2GRAY)
    s_dark = float(np.percentile(nom_in_s, 20)) if nom_in_s.size > 0 else 20.0
    ring_gray = cv2.cvtColor(housing_crop, cv2.COLOR_RGB2GRAY)[ring_mask]
    bezel_med = float(np.median(ring_gray)) if ring_gray.size > 0 else 80.0

    if bezel_med > s_dark + 12.0:
        cand_thrs = [
            min(98.0, max(s_dark + 10.0, s_dark + 0.44 * (bezel_med - s_dark))),
            min(82.0, max(s_dark + 7.0, s_dark + 0.28 * (bezel_med - s_dark))),
        ]
    else:
        cand_thrs = [min(72.0, s_dark + 18.0), min(56.0, s_dark + 10.0)]

    nom_cx_s = ((sx_nom + sw_nom * 0.5) - rx0) * 0.5
    nom_cy_s = ((sy_nom + sh_nom * 0.5) - ry0) * 0.5
    sw_half, sh_half = sw_nom * 0.5, sh_nom * 0.5
    best_screen: tuple[int, int, int, int] | None = None
    best_score = -1.0
    last_dark_closed: np.ndarray | None = None

    for dark_thr in cand_thrs:
        dark_bin = (search_gray <= dark_thr).astype(np.uint8) * 255
        dark_closed = cv2.morphologyEx(dark_bin, cv2.MORPH_CLOSE, np.ones((13, 13), np.uint8))
        dark_closed = cv2.morphologyEx(dark_closed, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        last_dark_closed = dark_closed
        contours, _ = cv2.findContours(dark_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            bx, by, bw, bh = cv2.boundingRect(cnt)
            if not (0.76 * sw_half <= bw <= 1.28 * sw_half and 0.74 * sh_half <= bh <= 1.30 * sh_half):
                continue
            cx = bx + bw * 0.5
            cy = by + bh * 0.5
            if abs(cx - nom_cx_s) > 34.0 or abs(cy - nom_cy_s) > 28.0:
                continue
            area = float(cv2.contourArea(cnt))
            fill = area / max(bw * bh, 1.0)
            if fill < 0.70:
                continue
            size_fit = 1.0 - 0.5 * (abs(bw - sw_half) / sw_half + abs(bh - sh_half) / sh_half)
            center_fit = 1.0 - math.hypot(cx - nom_cx_s, cy - nom_cy_s) / 60.0
            score = fill * size_fit * center_fit
            if score > best_score:
                best_score = score
                det_cx = rx0 + (bx + bw * 0.5) * 2.0
                det_cy = ry0 + (by + bh * 0.5) * 2.0
                det_w = min(int(bw * 2), sw_nom) if bw * 2 > sw_nom + 4 else int(bw * 2)
                det_h = min(int(bh * 2), sh_nom) if bh * 2 > sh_nom + 4 else int(bh * 2)
                best_screen = (
                    int(round(det_cx - det_w * 0.5)),
                    int(round(det_cy - det_h * 0.5)),
                    det_w,
                    det_h,
                )
        if best_screen is not None:
            break

    # Fallback screen centering when dark anodized housing merges with dark OLED under dim light:
    # locate ONLY tall active 7-segment vertical digit strokes (bh >= 9 in half-scale = >=18 px)
    # inside the dark housing body, completely ignoring thin header text, bargraphs & LED strips!
    if best_screen is None and last_dark_closed is not None:
        search_max = np.max(search_rgb, axis=2)
        eroded_dark = cv2.erode(last_dark_closed, np.ones((5, 5), np.uint8))
        bright_in_dark = ((eroded_dark > 0) & (search_max >= max(52, int(s_dark + 38)))).astype(np.uint8)
        n_b, _, b_stats, _ = cv2.connectedComponentsWithStats(bright_in_dark, connectivity=8)
        digit_boxes: list[tuple[int, int, int, int]] = []
        for bl in range(1, n_b):
            bx, by, bw, bh = (
                int(b_stats[bl, cv2.CC_STAT_LEFT]),
                int(b_stats[bl, cv2.CC_STAT_TOP]),
                int(b_stats[bl, cv2.CC_STAT_WIDTH]),
                int(b_stats[bl, cv2.CC_STAT_HEIGHT]),
            )
            ba = int(b_stats[bl, cv2.CC_STAT_AREA])
            if bh < 9 or bh > int(sh_half * 0.85) or bw > int(sw_half * 0.95) or ba < 12:
                continue
            if abs((bx + bw * 0.5) - nom_cx_s) <= 0.90 * sw_half and abs((by + bh * 0.5) - nom_cy_s) <= 0.85 * sh_half:
                digit_boxes.append((bx, by, bx + bw, by + bh))
        if digit_boxes:
            gx0 = min(b[0] for b in digit_boxes)
            gy0 = min(b[1] for b in digit_boxes)
            gx1 = max(b[2] for b in digit_boxes)
            gy1 = max(b[3] for b in digit_boxes)
            gw, gh = gx1 - gx0, gy1 - gy0
            if 0.14 * sw_half <= gw <= 1.05 * sw_half and 0.22 * sh_half <= gh <= 0.90 * sh_half:
                det_cx = rx0 + (gx0 + gx1)
                det_cy = ry0 + (gy0 + gy1) + 0.03 * sh_nom
                if abs(det_cx - (sx_nom + sw_nom * 0.5)) <= 66.0 and abs(det_cy - (sy_nom + sh_nom * 0.5)) <= 50.0:
                    best_screen = (
                        int(round(det_cx - sw_nom * 0.5)),
                        int(round(det_cy - sh_nom * 0.5)),
                        sw_nom,
                        sh_nom,
                    )

    screen_found = best_screen is not None
    screen_bbox = best_screen if best_screen is not None else (sx_nom, sy_nom, sw_nom, sh_nom)

    return {
        "status": "present",
        "screen_bbox": screen_bbox,
        "screen_localized": screen_found,
        "bb_match_housing": round(bb_match_housing, 3),
        "bb_match_screen": round(bb_match_screen, 3),
        "housing_sig": round(housing_sig, 3),
        "s_dark": round(s_dark, 1),
        "bezel_med": round(bezel_med, 1),
    }


_K_OCC_HALF = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))


def _check_screen_occlusion(
    rectified_panel: np.ndarray,
    screen_canon: np.ndarray,
    spec: InstrumentSpec,
    presence: dict[str, Any],
) -> tuple[bool, dict[str, Any]]:
    """Detect opaque foreign occluder covering screen/housing (non-glare, non-missing)."""
    sh, sw = screen_canon.shape[:2]
    band = screen_canon[int(sh * 0.12) : int(sh * 0.88) : 2, int(sw * 0.05) : int(sw * 0.95) : 2]
    max_ch = np.max(band, axis=2)
    min_ch = np.min(band, axis=2)
    hsv_b = cv2.cvtColor(band, cv2.COLOR_RGB2HSV)

    # 1. Broad non-dark opaque mass inside screen (morphological opening erases thin digits)
    non_dark = (max_ch >= 62).astype(np.uint8) * 255
    broad_non_dark = cv2.morphologyEx(non_dark, cv2.MORPH_OPEN, _K_OCC_HALF)
    broad_non_dark_ratio = float(np.mean(broad_non_dark > 0))

    # Exclude bright low-saturation specular glare (handled separately by glare detector)
    not_glare = ~((min_ch >= 175) & (hsv_b[:, :, 1] <= 75))
    broad_opaque_ratio = float(np.mean((broad_non_dark > 0) & not_glare))

    # 2. Check for dark/matte occluder wiping out the housing ring & screen bezel simultaneously
    housing_sig = float(presence.get("housing_sig", 1.0))
    screen_loc = bool(presence.get("screen_localized", False))
    ph, pw = rectified_panel.shape[:2]

    # Check if a large uniform opaque slab spans across housing AND screen seamlessly.
    # Never declare housing_obscured when the dark OLED screen itself is cleanly localized,
    # unobstructed (broad_opaque_ratio < 0.05), and displays bright active digits.
    s_p99 = float(np.percentile(max_ch, 99))
    clean_screen_visible = screen_loc and broad_opaque_ratio < 0.05 and s_p99 >= 100.0

    housing_obscured = False
    if not clean_screen_visible:
        if spec.suffix in ("G", "H"):
            if housing_sig < 0.28 and not screen_loc:
                housing_obscured = True
            elif housing_sig < 0.18:
                housing_obscured = True
        else:
            if not screen_loc:
                sx, sy, sw_n, sh_n = spec.screen_bbox_px
                bezel_top = rectified_panel[max(0, sy - 24) : max(1, sy - 6) : 2, max(0, sx) : min(pw, sx + sw_n) : 4]
                bezel_bot = rectified_panel[min(ph - 1, sy + sh_n + 6) : min(ph, sy + sh_n + 24) : 2, max(0, sx) : min(pw, sx + sw_n) : 4]
                if bezel_top.size > 0 and bezel_bot.size > 0:
                    b_med = float(np.median(np.concatenate([bezel_top.reshape(-1, 3), bezel_bot.reshape(-1, 3)], axis=0)))
                    s_med = float(np.median(band))
                    if abs(b_med - s_med) < 12.0 and s_p99 < 95.0:
                        housing_obscured = True

    is_occluded = bool(broad_opaque_ratio >= 0.16 or housing_obscured)
    return is_occluded, {
        "broad_non_dark_ratio": round(broad_non_dark_ratio, 4),
        "broad_opaque_ratio": round(broad_opaque_ratio, 4),
        "housing_obscured": housing_obscured,
        "housing_sig": housing_sig,
    }


def _segment_digits_and_dots(
    norm_band: np.ndarray,
) -> dict[str, Any]:
    """Segment 7-segment digit columns and decimal dots from normalized digit band."""
    bh, bw_w = norm_band.shape
    bw = (norm_band >= 0.40).astype(np.uint8)

    num_cc, labels, stats, centroids = cv2.connectedComponentsWithStats(bw, connectivity=8)
    if num_cc <= 1:
        return {"ok": False, "error": "display_defect", "reason": "no_lit_components"}

    raw_comps: list[tuple[int, int, int, int, int, int, float, float]] = []
    tall_comps: list[tuple[int, int, int, int]] = []
    for lbl in range(1, num_cc):
        x = int(stats[lbl, cv2.CC_STAT_LEFT])
        y = int(stats[lbl, cv2.CC_STAT_TOP])
        w = int(stats[lbl, cv2.CC_STAT_WIDTH])
        h = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        cx, cy = float(centroids[lbl][0]), float(centroids[lbl][1])
        if area < 4:
            continue
        raw_comps.append((lbl, x, y, w, h, area, cx, cy))
        # Every valid 7-segment digit has vertical segments (~24-35 px tall);
        # header text, unit labels, and bargraphs are <= 13 px tall
        if h >= 16:
            tall_comps.append((x, y, w, h))

    if not tall_comps:
        return {"ok": False, "error": "display_defect", "reason": "no_vertical_digit_strokes"}

    # Anchor vertical band from tall vertical strokes, allowing <=11 px for top 'a' / bottom 'd'
    v_top = min(c[1] for c in tall_comps)
    v_bot = max(c[1] + c[3] - 1 for c in tall_comps)
    allow_top = max(0, v_top - 11)
    allow_bot = min(bh - 1, v_bot + 11)

    # Keep only components lying inside the anchored digit vertical corridor
    # (completely eliminates any stray header text or bottom bargraph!)
    stroke_boxes: list[tuple[int, int, int, int, int]] = []
    all_comps: list[tuple[int, int, int, int, int, int, float, float]] = []
    for comp in raw_comps:
        lbl, x, y, w, h, area, cx, cy = comp
        if y + h - 1 < allow_top or y > allow_bot:
            continue
        # Reject wide thin horizontal header/bargraph strips touching extreme edges
        if h <= 11 and (cy < v_top - 8 or cy > v_bot + 8):
            continue
        all_comps.append(comp)
        if h >= 16 or (w >= 14 and area >= 36 and allow_top <= y and (y + h - 1) <= allow_bot):
            stroke_boxes.append((x, y, w, h, area))

    if not stroke_boxes:
        return {"ok": False, "error": "display_defect", "reason": "no_digit_strokes"}

    # Global digit row vertical extent (NEVER per-digit vertical stretch!)
    y_top = min(b[1] for b in stroke_boxes)
    y_bot = max(b[1] + b[3] - 1 for b in stroke_boxes)
    row_h = y_bot - y_top + 1
    if row_h < 36 or row_h > bh:
        return {
            "ok": False,
            "error": "display_defect",
            "reason": "invalid_digit_row_height",
            "row_h": row_h,
        }

    # Separate decimal points from digit strokes
    bw_digits = np.zeros_like(bw)
    dot_xs: list[float] = []
    for lbl, x, y, w, h, area, cx, cy in all_comps:
        is_small = w <= max(14, int(round(0.25 * row_h))) and h <= max(14, int(round(0.25 * row_h)))
        is_compact = max(w, h) / max(min(w, h), 1) <= 2.2
        is_bottom_level = (y_top + 0.68 * row_h) <= cy <= (y_bot + 0.14 * row_h)
        if is_small and is_compact and is_bottom_level and area >= 5:
            dot_xs.append(cx)
        else:
            # Keep stroke components that overlap the main digit vertical band
            if (y + h) >= y_top and y <= y_bot + 2:
                bw_digits[labels == lbl] = 1

    # Horizontal projection over global digit row
    row_mask = bw_digits[y_top : y_bot + 1, :]
    col_sum = np.sum(row_mask, axis=0)
    active_cols = col_sum >= 2

    # Find raw contiguous horizontal runs
    raw_runs: list[list[int]] = []
    in_run = False
    start = 0
    for x in range(bw_w):
        if active_cols[x] and not in_run:
            start = x
            in_run = True
        elif not active_cols[x] and in_run:
            raw_runs.append([start, x - 1])
            in_run = False
    if in_run:
        raw_runs.append([start, bw_w - 1])

    if not raw_runs:
        return {"ok": False, "error": "display_defect", "reason": "no_digit_runs"}

    # Merge intra-digit tiny gaps (between vertical segments and horizontal bars)
    max_intra_gap = max(3, int(round(0.095 * row_h)))
    max_merged_w = int(round(0.70 * row_h))
    merged: list[list[int]] = [raw_runs[0]]
    for x0, x1 in raw_runs[1:]:
        prev_x0, prev_x1 = merged[-1]
        gap = x0 - prev_x1 - 1
        comb_w = x1 - prev_x0 + 1
        if gap <= max_intra_gap and comb_w <= max_merged_w:
            merged[-1][1] = x1
        else:
            merged.append([x0, x1])

    # Split abnormally wide runs (touching/merged adjacent digits) at minimum valley
    final_runs: list[tuple[int, int]] = []
    queue = list(merged)
    while queue:
        x0, x1 = queue.pop(0)
        run_w = x1 - x0 + 1
        if run_w > int(round(0.84 * row_h)) and run_w < int(round(3.6 * row_h)):
            # Search middle [28%..72%] for lowest vertical projection valley
            s_lo = x0 + int(round(0.28 * run_w))
            s_hi = x0 + int(round(0.72 * run_w))
            if s_hi > s_lo + 2:
                valley_rel = int(np.argmin(col_sum[s_lo:s_hi]))
                split_x = s_lo + valley_rel
                if split_x > x0 + 4 and split_x < x1 - 4:
                    queue.insert(0, [split_x + 1, x1])
                    queue.insert(0, [x0, split_x - 1])
                    continue
        if run_w >= 4:
            final_runs.append((x0, x1))

    # Trim each run to its exact non-zero columns and drop tiny header/footer edge slivers
    clean_runs: list[tuple[int, int]] = []
    for x0, x1 in final_runs:
        nz = np.flatnonzero(col_sum[x0 : x1 + 1] >= 1)
        if nz.size == 0:
            continue
        cx0, cx1 = x0 + int(nz[0]), x0 + int(nz[-1])
        if cx1 - cx0 + 1 < 4:
            continue
        sub_r = np.flatnonzero(np.sum(bw_digits[y_top : y_bot + 1, cx0 : cx1 + 1], axis=1) >= 1)
        if sub_r.size == 0:
            continue
        span_h = int(sub_r[-1] - sub_r[0] + 1)
        # Ignore stray header/footer text or bargraph confined strictly to extreme top/bottom
        # (zero overlap with the central vertical digit band)
        if span_h <= 18 and (int(sub_r[-1]) <= 20 or int(sub_r[0]) >= row_h - 21):
            continue
        clean_runs.append((cx0, cx1))

    if not clean_runs:
        return {"ok": False, "error": "display_defect", "reason": "empty_clean_runs"}

    # Estimate nominal full digit width from wide digits (fallback 0.55 * row_h per Contract 1)
    wide_ws = [
        (x1 - x0 + 1)
        for x0, x1 in clean_runs
        if 0.42 * row_h <= (x1 - x0 + 1) <= 0.68 * row_h
    ]
    nom_digit_w = float(np.median(wide_ws)) if wide_ws else 0.55 * row_h

    # Per-digit vertical bounds (handles slight perspective roll across digits while
    # enforcing global height consistency so truncated half-digits are still rejected!)
    digit_vbounds: list[tuple[int, int]] = []
    for x0, x1 in clean_runs:
        sub_mask = bw_digits[y_top : y_bot + 1, x0 : x1 + 1]
        r_proj = np.sum(sub_mask, axis=1)
        nz_r = np.flatnonzero(r_proj >= 1)
        if nz_r.size == 0:
            return {"ok": False, "error": "display_defect", "reason": "empty_digit_column"}
        # Strip any isolated top/bottom stray header fragment separated by >= 3 dark rows
        # while preserving normal 1-2 px intra-digit gaps
        r_lo, r_hi = int(nz_r[0]), int(nz_r[-1])
        # Find contiguous vertical blocks with <= 3 px gap
        v_blocks: list[list[int]] = []
        for idx_r in nz_r:
            ir = int(idx_r)
            if v_blocks and ir - v_blocks[-1][1] <= 4:
                v_blocks[-1][1] = ir
            else:
                v_blocks.append([ir, ir])
        # Drop tiny isolated top/bottom fragments (<= 8 px tall) separated from main digit body
        main_blocks = [b for b in v_blocks if (b[1] - b[0] + 1) >= 9]
        if main_blocks:
            r_lo = main_blocks[0][0]
            r_hi = main_blocks[-1][1]
        digit_vbounds.append((y_top + r_lo, y_top + r_hi))

    digit_hs = [b - t + 1 for t, b in digit_vbounds]
    med_digit_h = float(np.median(digit_hs))
    if med_digit_h < 38.0:
        return {
            "ok": False,
            "error": "display_defect",
            "reason": "digits_too_short",
            "med_digit_h": round(med_digit_h, 1),
        }

    # Extract normalized (80, 44) cells with proper narrow-'1' right-alignment
    cells: list[np.ndarray] = []
    for (x0, x1), (dy_top, dy_bot) in zip(clean_runs, digit_vbounds):
        dh_i = dy_bot - dy_top + 1
        # Reject broken/truncated digits significantly shorter than sibling digits
        if dh_i < 0.72 * med_digit_h:
            return {
                "ok": False,
                "error": "display_defect",
                "reason": "truncated_digit_height",
                "dh_i": dh_i,
                "med_digit_h": round(med_digit_h, 1),
            }
        run_w = x1 - x0 + 1
        if run_w < 0.34 * med_digit_h:
            cell_w_src = max(run_w + 4, int(round(nom_digit_w)))
            canvas = np.zeros((dh_i, cell_w_src), dtype=np.float32)
            strip = norm_band[dy_top : dy_bot + 1, x0 : x1 + 1]
            canvas[:, cell_w_src - run_w :] = strip
            cell_resized = cv2.resize(canvas, (TEMPLATE_W, TEMPLATE_H), interpolation=cv2.INTER_AREA)
        else:
            patch = norm_band[dy_top : dy_bot + 1, x0 : x1 + 1]
            cell_resized = cv2.resize(patch, (TEMPLATE_W, TEMPLATE_H), interpolation=cv2.INTER_AREA)
        cells.append(cell_resized)

    return {
        "ok": True,
        "runs": clean_runs,
        "cells": cells,
        "dot_xs": sorted(dot_xs),
        "y_top": min(t for t, _ in digit_vbounds),
        "y_bot": max(b for _, b in digit_vbounds),
        "row_h": int(round(med_digit_h)),
        "nom_digit_w": round(nom_digit_w, 1),
    }


def read_digital_instrument(
    rectified_panel: np.ndarray,
    orig_rgb: np.ndarray,
    H_panel_to_img: np.ndarray | None,
    station_id: str,
    spec: InstrumentSpec,
    backboard_rgb: np.ndarray | None = None,
    thresholds: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Read digital 7-segment instrument (Gas % LEL, Humidity % RH, CO2 ppm)."""
    inst_id = f"{station_id}{spec.suffix}"
    orig_h, orig_w = orig_rgb.shape[:2]
    nom_housing_bbox = spec.housing_bbox_px
    orig_bbox = project_panel_bbox_to_image(H_panel_to_img, nom_housing_bbox, orig_w, orig_h)

    bb_rgb = backboard_rgb if backboard_rgb is not None else np.array([95.0, 100.0, 108.0], dtype=np.float32)

    # 1. Verify housing & localize screen
    presence = _check_housing_and_screen_presence(rectified_panel, spec, bb_rgb)
    if presence["status"] == "missing":
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "not_found", "instrument_missing", bbox=orig_bbox,
            diagnostics=presence,
        )

    sx, sy, sw, sh = presence["screen_bbox"]
    ph_p, pw_p = rectified_panel.shape[:2]
    sx0, sy0 = max(0, sx), max(0, sy)
    sx1, sy1 = min(pw_p, sx + sw), min(ph_p, sy + sh)
    screen_crop = rectified_panel[sy0:sy1, sx0:sx1]
    if screen_crop.shape[0] < 30 or screen_crop.shape[1] < 60:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "not_found", "instrument_missing", bbox=orig_bbox,
        )

    # Map refined screen bbox back to original frame for sharpness measurement
    orig_screen_bbox = project_panel_bbox_to_image(H_panel_to_img, (sx, sy, sw, sh), orig_w, orig_h) or orig_bbox

    # Canonical 260x130 screen crop
    screen_canon = cv2.resize(screen_crop, (CANON_SCREEN_W, CANON_SCREEN_H), interpolation=cv2.INTER_LINEAR)

    # 2. Glare check on screen
    glare = detect_screen_glare(screen_canon)
    if glare["has_glare"]:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "glare", bbox=orig_bbox,
            diagnostics={**glare, "screen_localized": presence["screen_localized"]},
        )

    # 3. Blur check BEFORE occlusion so heavily defocused/smeared digits report 'blur', not 'occluded'
    sharp = measure_roi_sharpness(orig_rgb, orig_screen_bbox)
    if sharp["edge_steepness"] < 0.32 or sharp["norm_laplacian"] < 200.0:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "blur", bbox=orig_bbox,
            diagnostics={**sharp, **glare},
        )

    # 4. Occlusion check on housing + screen
    occluded, occ_diag = _check_screen_occlusion(rectified_panel, screen_canon, spec, presence)
    if occluded:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "occluded", bbox=orig_bbox,
            diagnostics=occ_diag,
        )

    # 5. Extract generous vertical digit corridor [0.05, 0.87] so slight vertical screen shifts
    # never clip top 'a' or bottom 'd' segments; tall-stroke anchor cleanly excludes header/bargraph.
    y_b0, y_b1 = int(round(CANON_SCREEN_H * 0.05)), int(round(CANON_SCREEN_H * 0.87))
    x_b0, x_b1 = int(round(CANON_SCREEN_W * 0.03)), int(round(CANON_SCREEN_W * 0.97))
    band_rgb = screen_canon[y_b0:y_b1, x_b0:x_b1]

    # Illumination-invariant foreground extraction (handles emerald, amber, crimson, cyan, white!)
    max_ch = np.max(band_rgb, axis=2).astype(np.float32)
    max_sub = max_ch[::2, ::2]
    med_val = float(np.median(max_sub))

    polarity = "bright_on_dark"
    if med_val > 155.0:
        min_ch = np.min(band_rgb, axis=2).astype(np.float32)
        min_sub = min_ch[::2, ::2]
        p02_m, p50_m, p90_m = np.percentile(min_sub, [2, 50, 90])
        if float(p50_m - p02_m) > 55.0:
            # Fallback polarity: dark segments on bright LCD
            polarity = "dark_on_bright"
            val_band = float(p90_m) - min_ch
        else:
            val_band = max_ch
    else:
        val_band = max_ch

    bg_floor, peak_val = [float(v) for v in np.percentile(val_band[::2, ::2], [20, 99])]
    contrast = peak_val - bg_floor
    if contrast < 42.0:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "display_defect", bbox=orig_bbox,
            diagnostics={
                "reason": "dead_or_blank_screen",
                "contrast": round(contrast, 1),
                "bg_floor": round(bg_floor, 1),
                "peak_val": round(peak_val, 1),
                **sharp,
            },
        )

    norm_band = np.clip((val_band - bg_floor) / max(contrast, 1.0), 0.0, 1.0)
    lit_ratio = float(np.mean(norm_band >= 0.42))
    if lit_ratio < 0.015 or lit_ratio > 0.48:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "display_defect", bbox=orig_bbox,
            diagnostics={"reason": "abnormal_lit_ratio", "lit_ratio": round(lit_ratio, 4)},
        )

    # 6. Segment digits & decimal dots
    seg = _segment_digits_and_dots(norm_band)
    if not seg["ok"]:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", seg.get("error", "display_defect"), bbox=orig_bbox,
            diagnostics={k: v for k, v in seg.items() if k != "cells"},
        )

    runs: list[tuple[int, int]] = seg["runs"]
    cells: list[np.ndarray] = seg["cells"]
    dot_xs: list[float] = seg["dot_xs"]
    n_digits = len(cells)

    if n_digits < spec.min_digits or n_digits > spec.max_digits:
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "display_defect", bbox=orig_bbox,
            diagnostics={
                "reason": "unexpected_digit_count",
                "n_digits": n_digits,
                "expected": [spec.min_digits, spec.max_digits],
            },
        )

    # 7. Classify each digit via 7-segment bitmask + template NCC
    digit_results: list[dict[str, Any]] = []
    digits_out: list[int] = []
    confs_out: list[float] = []

    for cell in cells:
        res = _classify_digit_cell(cell)
        digit_results.append(res)
        if not res["ok"]:
            return make_rejected_reading(
                station_id, inst_id, spec.instrument_type, spec.display_kind,
                spec.unit, "unreadable", str(res["error"]), bbox=orig_bbox,
                confidence=float(res.get("confidence", 0.0)),
                diagnostics={
                    "failed_digit_index": len(digits_out),
                    "digit_detail": res,
                    "n_digits": n_digits,
                    **sharp,
                },
            )
        digits_out.append(int(res["digit"]))
        confs_out.append(float(res["confidence"]))

    # 8. Decimal point validation (strict, never guesses!)
    # Keep only dots lying inside the horizontal span of the digits
    span_x0 = runs[0][0] - 4.0
    span_x1 = runs[-1][1] + 4.0
    in_span_dots = [dx for dx in dot_xs if span_x0 <= dx <= span_x1]

    if spec.decimals == 1:
        # Expect exactly one decimal dot between runs[-2] and runs[-1]
        gap_lo = runs[-2][1] - 4.0
        gap_hi = runs[-1][0] + 4.0
        target_dots = [dx for dx in in_span_dots if gap_lo <= dx <= gap_hi]
        other_dots = [dx for dx in in_span_dots if not (gap_lo <= dx <= gap_hi)]

        # If tiny dot was slightly below 0.40 norm threshold, do a targeted local dot check in exact gap
        if not target_dots and not other_dots:
            gx0 = max(0, int(math.floor(runs[-2][1] + 1)))
            gx1 = min(norm_band.shape[1], int(math.ceil(runs[-1][0])))
            gy0 = min(norm_band.shape[0] - 1, int(round(seg["y_top"] + 0.72 * seg["row_h"])))
            gy1 = min(norm_band.shape[0], int(round(seg["y_bot"] + 0.12 * seg["row_h"])))
            if gx1 > gx0 + 2 and gy1 > gy0 + 2:
                gap_patch = norm_band[gy0:gy1, gx0:gx1]
                if float(np.max(gap_patch)) >= 0.34 and int(np.sum(gap_patch >= 0.30)) >= 4:
                    target_dots.append(0.5 * (gx0 + gx1))

        if len(target_dots) != 1 or len(other_dots) > 0:
            return make_rejected_reading(
                station_id, inst_id, spec.instrument_type, spec.display_kind,
                spec.unit, "unreadable", "digit_ambiguous", bbox=orig_bbox,
                confidence=0.35,
                diagnostics={
                    "reason": "decimal_point_invalid",
                    "target_dots": len(target_dots),
                    "other_dots": len(other_dots),
                    "raw_digits": "".join(str(d) for d in digits_out),
                },
            )
        value = int("".join(str(d) for d in digits_out)) / 10.0
    else:
        # Integer display (CO2 ppm): reject spurious decimal points
        if len(in_span_dots) > 0:
            return make_rejected_reading(
                station_id, inst_id, spec.instrument_type, spec.display_kind,
                spec.unit, "unreadable", "display_defect", bbox=orig_bbox,
                confidence=0.30,
                diagnostics={"reason": "unexpected_decimal_point", "n_dots": len(in_span_dots)},
            )
        value = float(int("".join(str(d) for d in digits_out)))

    # 9. Plausible physical display range check
    if not (spec.vmin <= value <= spec.vmax):
        return make_rejected_reading(
            station_id, inst_id, spec.instrument_type, spec.display_kind,
            spec.unit, "unreadable", "display_defect", bbox=orig_bbox,
            confidence=0.25,
            diagnostics={
                "reason": "value_out_of_physical_range",
                "parsed_value": value,
                "range": [spec.vmin, spec.vmax],
            },
        )

    # Weakest-digit confidence (never mask a bad digit with average!)
    overall_conf = float(min(confs_out))
    # Gentle sharpness penalty if moderately soft (still readable)
    if sharp["edge_steepness"] < 0.18:
        overall_conf *= 0.90

    reading = {
        "station_id": station_id,
        "instrument_id": inst_id,
        "instrument_type": spec.instrument_type,
        "display_kind": spec.display_kind,
        "value": round(value, 1) if spec.decimals == 1 else float(int(round(value))),
        "unit": spec.unit,
        "bbox": orig_bbox,
        "confidence": overall_conf,
        "read_status": "ok",
        "threshold_status": "normal",
        "error": None,
        "diagnostics": {
            "raw_digits": "".join(str(d) for d in digits_out),
            "per_digit_conf": [round(c, 3) for c in confs_out],
            "polarity": polarity,
            "contrast": round(contrast, 1),
            "screen_localized": presence["screen_localized"],
            **sharp,
            **glare,
        },
    }
    return enforce_quality_gate(reading, thresholds=thresholds, min_confidence=0.65)
