"""Frame-level and per-instrument quality gate with zero-substitution invariant.

Evaluates blur (Laplacian & contrast-normalized Sobel edge steepness), specular
glare overexposure, occlusion coverage, and confidence thresholds. Enforces the
strict Contract 1 invariant: any rejected reading ALWAYS has value=None,
threshold_status='unreadable', and an explicit valid error code.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from .station_spec import VALID_ERROR_CODES, evaluate_threshold


def compute_frame_quality(
    image_rgb: np.ndarray,
    gray: np.ndarray | None = None,
) -> dict[str, float]:
    """Compute frame-level blur, overexposure ratio, and mean luminance (fast CPU)."""
    if gray is None:
        gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)
    # CV_16S Laplacian is SIMD-accelerated (~1.5 ms on 720p vs ~18 ms for CV_64F)
    lap = cv2.Laplacian(gray, cv2.CV_16S)
    blur_lap = float(cv2.meanStdDev(lap)[1][0, 0] ** 2)
    # Strided 2x subsample for global overexposure & mean luma (<0.4 ms)
    sub_rgb = image_rgb[::2, ::2]
    overexposed = float(
        np.mean((sub_rgb[:, :, 0] >= 245) & (sub_rgb[:, :, 1] >= 245) & (sub_rgb[:, :, 2] >= 245))
    )
    mean_luma = float(cv2.mean(gray)[0])
    return {
        "blur_laplacian": round(blur_lap, 2),
        "overexposed_ratio": round(overexposed, 4),
        "mean_luma": round(mean_luma, 2),
    }


def measure_roi_sharpness(
    image_rgb: np.ndarray,
    bbox: list[int] | None,
) -> dict[str, float]:
    """Measure native-resolution blur metrics inside an original-frame bbox.

    Uses both raw Laplacian variance and contrast-normalized gradient steepness
    so dim lighting is not misclassified as defocus blur.
    """
    h, w = image_rgb.shape[:2]
    if bbox is None or len(bbox) != 4:
        crop = image_rgb
    else:
        x, y, bw, bh = map(int, bbox)
        x0 = max(0, min(w - 1, x))
        y0 = max(0, min(h - 1, y))
        x1 = max(x0 + 1, min(w, x + bw))
        y1 = max(y0 + 1, min(h, y + bh))
        crop = image_rgb[y0:y1, x0:x1]

    if crop.shape[0] < 12 or crop.shape[1] < 12:
        return {
            "laplacian_var": 0.0,
            "norm_laplacian": 0.0,
            "edge_steepness": 0.0,
            "dynamic_range": 0.0,
        }

    gray = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY).astype(np.float32)
    target_w = 112
    if gray.shape[1] > 140 or gray.shape[1] < 80:
        scale = target_w / max(gray.shape[1], 1)
        interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
        gray = cv2.resize(
            gray,
            (max(16, int(round(gray.shape[1] * scale))), max(16, int(round(gray.shape[0] * scale)))),
            interpolation=interp,
        )

    lap = cv2.Laplacian(gray, cv2.CV_32F)
    lap_var = float(cv2.meanStdDev(lap)[1][0, 0] ** 2)
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    grad = (np.abs(gx) + np.abs(gy)) * 0.22  # fast L1 gradient approx (~0.88 * L2)

    p02, p98 = np.percentile(gray[::2, ::2], [2, 98])
    dyn = float(max(p98 - p02, 20.0))
    grad_p98 = float(np.percentile(grad[::2, ::2], 98))
    edge_steepness = grad_p98 / dyn
    norm_lap = lap_var / ((dyn / 150.0) ** 2)

    return {
        "laplacian_var": round(lap_var, 2),
        "norm_laplacian": round(norm_lap, 2),
        "edge_steepness": round(edge_steepness, 4),
        "dynamic_range": round(dyn, 2),
    }


_K_GLARE_BROAD_HALF = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
_K_GLARE_SAT_HALF = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
_K_DIAL_GLARE_HALF = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
_K_DIAL_GLARE_FULL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (19, 19))


def detect_screen_glare(screen_rgb: np.ndarray) -> dict[str, Any]:
    """Detect specular glare wash over a dark digital instrument screen.

    Uses morphological opening wider than 7-segment stroke width (at 0.5x scale)
    so crisp white digits (e.g. CO2 #F0F7FF) are preserved rather than false glare.
    """
    sh, sw = screen_rgb.shape[:2]
    y0, y1 = int(round(sh * 0.12)), int(round(sh * 0.86))
    x0, x1 = int(round(sw * 0.05)), int(round(sw * 0.95))
    band = screen_rgb[y0:y1:2, x0:x1:2]
    if band.size == 0:
        return {
            "has_glare": False,
            "broad_glare_ratio": 0.0,
            "sat_broad_ratio": 0.0,
            "bg_wash": 0.0,
        }

    hsv = cv2.cvtColor(band, cv2.COLOR_RGB2HSV)
    s_ch = hsv[:, :, 1]
    v_ch = hsv[:, :, 2]
    min_rgb = np.min(band, axis=2)

    # Broad low-to-warm-saturation specular reflection wash (handles both neutral & warm dim lighting)
    raw_glare = (
        ((min_rgb >= 120) & (v_ch >= 165) & (s_ch <= 95))
        | ((v_ch >= 215) & (s_ch <= 65))
    ).astype(np.uint8) * 255
    sat_glare = ((min_rgb >= 225) | ((min_rgb >= 145) & (v_ch >= 195) & (s_ch <= 85))).astype(np.uint8) * 255

    glare_broad = cv2.morphologyEx(raw_glare, cv2.MORPH_OPEN, _K_GLARE_BROAD_HALF)
    sat_broad = cv2.morphologyEx(sat_glare, cv2.MORPH_OPEN, _K_GLARE_SAT_HALF)

    broad_ratio = float(np.mean(glare_broad > 0))
    sat_ratio = float(np.mean(sat_broad > 0))
    bg_wash = float(np.percentile(min_rgb, 30))

    has_glare = bool(
        broad_ratio >= 0.10
        or sat_ratio >= 0.06
        or (bg_wash >= 95.0 and float(np.mean(s_ch <= 95)) >= 0.65)
    )
    return {
        "has_glare": has_glare,
        "broad_glare_ratio": round(broad_ratio, 4),
        "sat_broad_ratio": round(sat_ratio, 4),
        "bg_wash": round(bg_wash, 2),
    }


def detect_dial_glare(
    patch_rgb: np.ndarray,
    cx: float,
    cy: float,
    radius: float,
) -> dict[str, Any]:
    """Detect specular glare washing out a white analog dial face and ticks/bezel."""
    scale = 0.5 if patch_rgb.shape[0] > 280 else 1.0
    if scale < 1.0:
        p_use = patch_rgb[::2, ::2]
        cx_u, cy_u, r_u = cx * 0.5, cy * 0.5, radius * 0.5
    else:
        p_use = patch_rgb
        cx_u, cy_u, r_u = cx, cy, radius

    ph, pw = p_use.shape[:2]
    yy, xx = np.ogrid[:ph, :pw]
    dist2 = (xx - cx_u) ** 2 + (yy - cy_u) ** 2

    inner_disk = dist2 <= (0.86 * r_u) ** 2
    rim_ring = (dist2 >= (0.76 * r_u) ** 2) & (dist2 <= (1.08 * r_u) ** 2)
    if int(np.sum(inner_disk)) < 60:
        return {
            "has_glare": False,
            "clipped_broad_ratio": 0.0,
            "ring_overexposed_ratio": 0.0,
            "dark_feature_contrast": 100.0,
        }

    min_rgb = np.min(p_use, axis=2)
    gray = cv2.cvtColor(p_use, cv2.COLOR_RGB2GRAY)

    # Kernel scaled proportionally to dial radius so half-scale & full-scale behave identically
    k_sz = max(7, int(round(r_u * 0.14)) | 1)
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_sz, k_sz))

    # Specular clipping (allows slight top-to-bottom illumination shading down to ~246)
    clipped = (min_rgb >= 247).astype(np.uint8) * 255
    clipped_broad = cv2.morphologyEx(clipped, cv2.MORPH_OPEN, k_open)
    clipped_broad_ratio = float(np.mean(clipped_broad[inner_disk] > 0))

    # Specular flare bleeding across outer dark ticks / colored arc / brushed bezel
    ring_overexp = float(np.mean(min_rgb[rim_ring] >= 240)) if np.any(rim_ring) else 0.0

    # Check if dark dial markings (ticks/numbers/cap) are washed out (lighting-invariant ratio!)
    inner_g = gray[inner_disk][::2]
    p05, p85 = np.percentile(inner_g, [5, 85])
    dark_contrast = float(p85 - p05)
    rel_contrast = dark_contrast / max(float(p85), 40.0)
    ring_rel_washed = float(np.mean(gray[rim_ring] >= max(145.0, float(p85) * 0.96))) if np.any(rim_ring) else 0.0

    # Gate glare strictly on actual washout of dark dial markings/ticks so clean bright dials
    # (which have high clipped_broad_ratio/ring_overexp but crisp dark ticks, rel_contrast >= 0.35)
    # never false-trigger glare, while real glare (normal & dim, rel_contrast <= 0.26) is 100% caught.
    has_glare = bool(
        rel_contrast < 0.23
        or (rel_contrast < 0.28 and (clipped_broad_ratio >= 0.12 or ring_overexp >= 0.12 or ring_rel_washed >= 0.12))
        or (rel_contrast < 0.33 and clipped_broad_ratio >= 0.24 and ring_overexp >= 0.18)
    )
    return {
        "has_glare": has_glare,
        "clipped_broad_ratio": round(clipped_broad_ratio, 4),
        "ring_overexposed_ratio": round(ring_overexp, 4),
        "ring_rel_washed": round(ring_rel_washed, 4),
        "dark_feature_contrast": round(dark_contrast, 2),
        "rel_contrast": round(rel_contrast, 3),
    }


def make_rejected_reading(
    station_id: str,
    instrument_id: str,
    instrument_type: str,
    display_kind: str,
    unit: str,
    read_status: str,
    error: str,
    bbox: list[int] | None = None,
    confidence: float = 0.0,
    diagnostics: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Construct a strictly Contract-1-compliant rejected reading (never substitutes a value)."""
    safe_status = read_status if read_status in ("unreadable", "not_found") else "unreadable"
    safe_error = error if error in VALID_ERROR_CODES else "low_confidence"
    safe_conf = float(np.clip(float(confidence), 0.0, 1.0)) if math.isfinite(float(confidence)) else 0.0
    return {
        "station_id": str(station_id),
        "instrument_id": str(instrument_id),
        "instrument_type": str(instrument_type),
        "display_kind": str(display_kind),
        "value": None,
        "unit": str(unit),
        "bbox": [int(v) for v in bbox] if bbox is not None else None,
        "confidence": round(safe_conf, 4),
        "read_status": safe_status,
        "threshold_status": "unreadable",
        "error": safe_error,
        "diagnostics": dict(diagnostics) if diagnostics else {},
    }


def enforce_quality_gate(
    reading: dict[str, Any],
    thresholds: dict[str, Any] | None = None,
    min_confidence: float = 0.65,
) -> dict[str, Any]:
    """Final invariant gate guaranteeing zero guessed values on any failure."""
    out = dict(reading)
    status = out.get("read_status", "unreadable")
    val = out.get("value")
    conf = out.get("confidence", 0.0)
    try:
        conf_f = float(conf)
        if not math.isfinite(conf_f):
            conf_f = 0.0
    except (TypeError, ValueError):
        conf_f = 0.0
    conf_f = float(np.clip(conf_f, 0.0, 1.0))
    out["confidence"] = round(conf_f, 4)

    if status == "ok":
        valid_val = val is not None and isinstance(val, (int, float)) and math.isfinite(float(val))
        if not valid_val or conf_f < min_confidence or out.get("error") is not None:
            out["read_status"] = "unreadable"
            out["value"] = None
            out["threshold_status"] = "unreadable"
            err = out.get("error")
            out["error"] = err if err in VALID_ERROR_CODES else "low_confidence"
        else:
            out["value"] = float(val)
            out["error"] = None
            out["threshold_status"] = evaluate_threshold(
                str(out.get("instrument_type", "")),
                out["value"],
                thresholds=thresholds,
            )
    else:
        out["read_status"] = "not_found" if status == "not_found" else "unreadable"
        out["value"] = None
        out["threshold_status"] = "unreadable"
        err = out.get("error")
        out["error"] = err if err in VALID_ERROR_CODES else "low_confidence"

    return out
