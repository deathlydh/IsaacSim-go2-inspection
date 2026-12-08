"""Mission Manager: 14-state FSM controller, 10-step autonomous loop, CV bridge, and all 10 TZ §12 faults."""
from __future__ import annotations

from datetime import datetime, timezone
import math
from pathlib import Path
import secrets
import threading
import time
from typing import Any, Callable
import uuid

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from adapters.base import RobotHAL, RobotTelemetry
from adapters.mock_go2 import (
    DOCK_XY,
    MockGo2Adapter,
    SEVEN_SEG_MAP,
    _canonical_instrument_u,
)
from backend.database import DatabaseWriteError, DataService, utc_now_iso
from backend.models import (
    DEFAULT_THRESHOLDS,
    STATION_TAG_MAP,
    TAG_STATION_MAP,
    evaluate_threshold_value,
)
from mission.demo_scenarios import get_demo_scenario
from mission.faults import FaultController
from mission.fsm import (
    InvalidTransitionError,
    MissionFSM,
    MissionState,
    TERMINAL_STATES,
    get_state_label_ru,
)
from mission.outbox import PersistentOutbox


VALID_SIM_MODES: tuple[str, ...] = ("normal", "warning", "alarm", "mixed", "drift", "realistic")


def generate_random_seed() -> int:
    """Generate a fresh, readable 6-digit random integer seed for each patrol run."""
    return int(secrets.randbelow(899_999) + 100_000)


_BITMASK_TO_DIGIT: dict[tuple[int, int, int, int, int, int, int], str] = {
    bits: ch for ch, bits in SEVEN_SEG_MAP.items() if ch != " "
}


def _load_pil_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\segoeuib.ttf"]
        if bold
        else [r"C:\Windows\Fonts\arial.ttf", r"C:\Windows\Fonts\segoeui.ttf"]
    )
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size)
            except Exception:
                pass
    return ImageFont.load_default()


# ---------------------------------------------------------------------------
# Lazy CV Pipeline Loader + Pure-Pixel Contract-1 Fallback Analyzer
# ---------------------------------------------------------------------------
_CV_STATS_LOCK = threading.Lock()
_CV_TIMES_MS: list[float] = []
_USING_REAL_CV: bool | None = None


def get_cv_runtime_stats() -> dict[str, Any]:
    with _CV_STATS_LOCK:
        avg = round(sum(_CV_TIMES_MS) / len(_CV_TIMES_MS), 1) if _CV_TIMES_MS else 22.0
        real = _USING_REAL_CV
    if real is None:
        try:
            import cv.pipeline  # type: ignore  # noqa: F401

            real = True
        except Exception:
            real = False
    return {
        "ok": True,
        "engine": "apriltag_opencv",
        "using_real_cv_pipeline": bool(real),
        "avg_ms": avg,
    }


def analyze_station_frame_safe(
    image_rgb: np.ndarray,
    station_hint: str | None = None,
    site_config: dict[str, Any] | None = None,
    thresholds: dict[str, Any] | None = None,
    save_annotated_path: str | None = None,
) -> dict[str, Any]:
    """Call real cv/pipeline.py when merged; otherwise use pure-pixel Contract-1 OpenCV fallback."""
    global _USING_REAL_CV
    t0 = time.perf_counter()
    try:
        from cv.pipeline import analyze_station_frame as real_analyze  # type: ignore

        _USING_REAL_CV = True
        res = real_analyze(
            image_rgb=image_rgb,
            station_hint=station_hint,
            site_config=site_config,
            thresholds=thresholds,
            save_annotated_path=save_annotated_path,
        )
    except Exception:
        _USING_REAL_CV = False
        res = _fallback_analyze_station_frame(
            image_rgb=image_rgb,
            station_hint=station_hint,
            thresholds=thresholds,
            save_annotated_path=save_annotated_path,
        )
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    cv_ms = float(res.get("processing_ms", elapsed_ms)) if isinstance(res, dict) else elapsed_ms
    with _CV_STATS_LOCK:
        _CV_TIMES_MS.append(cv_ms)
        if len(_CV_TIMES_MS) > 60:
            _CV_TIMES_MS.pop(0)
    return res


def _fallback_analyze_station_frame(
    image_rgb: np.ndarray,
    station_hint: str | None = None,
    thresholds: dict[str, Any] | None = None,
    save_annotated_path: str | None = None,
) -> dict[str, Any]:
    """Pure-pixel AprilTag + Homography + Analog Needle + 7-Seg OCR + Quality Gate fallback."""
    t0 = time.perf_counter()
    img_h, img_w = image_rgb.shape[:2]
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)

    blur_lap = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    overexposed = float(np.mean(gray > 246))
    mean_luma = float(np.mean(gray))
    frame_quality = {
        "blur_laplacian": round(blur_lap, 2),
        "overexposed_ratio": round(overexposed, 4),
        "mean_luma": round(mean_luma, 2),
    }

    # Detect AprilTag DICT_APRILTAG_36h11
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
    corners_list, ids, _ = detector.detectMarkers(gray)

    tag_detected = False
    tag_id: int | None = None
    tag_corners: np.ndarray | None = None
    station_id = station_hint or "R01"

    if ids is not None and len(ids) > 0:
        for idx, raw_id in enumerate(ids.flatten()):
            tid = int(raw_id)
            if tid in TAG_STATION_MAP:
                tag_detected = True
                tag_id = tid
                station_id = TAG_STATION_MAP[tid]
                tag_corners = corners_list[idx].reshape(4, 2).astype(np.float32)
                break

    homography_ok = False
    rectified: np.ndarray | None = None
    H_inv: np.ndarray | None = None

    if tag_detected and tag_corners is not None:
        dst_tag = np.array(
            [[765.0, 750.0], [915.0, 750.0], [915.0, 900.0], [765.0, 900.0]],
            dtype=np.float32,
        )
        H, _ = cv2.findHomography(tag_corners, dst_tag)
        if H is not None and abs(float(np.linalg.det(H))) > 1e-9:
            rectified = cv2.warpPerspective(image_rgb, H, (1680, 960))
            H_inv = np.linalg.inv(H)
            homography_ok = True

    specs = (
        ("T", "temperature", "analog", "°C"),
        ("G", "gas", "digital", "% LEL"),
        ("H", "humidity", "digital", "% RH"),
        ("C", "carbon_dioxide", "digital", "ppm"),
    )

    readings: list[dict[str, Any]] = []
    needle_overlay_info: dict[str, Any] | None = None

    if blur_lap < 30.0 or not homography_ok or rectified is None or H_inv is None:
        err_code = "blur" if blur_lap < 30.0 else "panel_not_found"
        for suffix, kind, disp, unit in specs:
            readings.append({
                "station_id": station_id,
                "instrument_id": f"{station_id}{suffix}",
                "instrument_type": kind,
                "display_kind": disp,
                "value": None,
                "unit": unit,
                "bbox": [0, 0, 0, 0],
                "confidence": 0.0,
                "read_status": "unreadable",
                "threshold_status": "unreadable",
                "error": err_code,
                "diagnostics": {"frame_blur": round(blur_lap, 2)},
            })
    else:
        for suffix, kind, disp, unit in specs:
            inst_id = f"{station_id}{suffix}"
            u_m = _canonical_instrument_u(station_id, suffix)
            cx = int(round(840.0 + u_m * 1000.0))
            cy = 480
            if suffix == "T":
                can_box = (cx - 176, cy - 176, cx + 176, cy + 176)
                val, conf, r_status, err, diag = _fallback_read_analog_temp(rectified, cx, cy)
                if r_status == "ok" and "angle_rad" in diag:
                    needle_overlay_info = {
                        "cx": cx,
                        "cy": cy,
                        "angle_rad": diag["angle_rad"],
                        "H_inv": H_inv,
                    }
            elif suffix == "G":
                can_box = (cx - 170, cy - 195, cx + 170, cy + 195)
                val, conf, r_status, err, diag = _fallback_read_digital(
                    rectified, cx - 130, 440 - 67, 260, 135, kind="gas"
                )
            elif suffix == "H":
                can_box = (cx - 165, cy - 185, cx + 165, cy + 185)
                val, conf, r_status, err, diag = _fallback_read_digital(
                    rectified, cx - 125, 445 - 65, 250, 130, kind="humidity"
                )
            else:  # C
                can_box = (cx - 170, cy - 170, cx + 170, cy + 170)
                val, conf, r_status, err, diag = _fallback_read_digital(
                    rectified, cx - 130, 450 - 65, 260, 130, kind="carbon_dioxide"
                )

            bbox = _project_box(can_box, H_inv, img_w, img_h)
            if r_status != "ok":
                val = None
                t_status = "unreadable"
                err = err or "low_confidence"
            else:
                t_status = evaluate_threshold_value(kind, val, thresholds)

            readings.append({
                "station_id": station_id,
                "instrument_id": inst_id,
                "instrument_type": kind,
                "display_kind": disp,
                "value": val,
                "unit": unit,
                "bbox": bbox,
                "confidence": round(conf, 3),
                "read_status": r_status,
                "threshold_status": t_status,
                "error": err,
                "diagnostics": diag,
            })

    processing_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    annotated_path_out: str | None = None
    if save_annotated_path:
        annotated = _render_fallback_annotation(
            image_rgb,
            station_id=station_id,
            tag_id=tag_id,
            tag_corners=tag_corners,
            readings=readings,
            needle_info=needle_overlay_info,
        )
        out_p = Path(save_annotated_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(annotated).save(str(out_p))
        annotated_path_out = str(out_p)

    return {
        "station_id": station_id,
        "tag_id": tag_id,
        "tag_detected": tag_detected,
        "homography_ok": homography_ok,
        "detection_method": "apriltag_homography" if homography_ok else "fallback_none",
        "processing_ms": processing_ms,
        "frame_quality": frame_quality,
        "readings": readings,
        "annotated_image_path": annotated_path_out,
    }


def _project_box(
    can_box: tuple[int, int, int, int],
    H_inv: np.ndarray,
    img_w: int,
    img_h: int,
) -> list[int]:
    x1, y1, x2, y2 = can_box
    pts = np.array([[[x1, y1]], [[x2, y1]], [[x2, y2]], [[x1, y2]]], dtype=np.float32)
    warped = cv2.perspectiveTransform(pts, H_inv).reshape(-1, 2)
    min_x = int(np.clip(np.floor(warped[:, 0].min()), 0, img_w - 1))
    min_y = int(np.clip(np.floor(warped[:, 1].min()), 0, img_h - 1))
    max_x = int(np.clip(np.ceil(warped[:, 0].max()), 0, img_w - 1))
    max_y = int(np.clip(np.ceil(warped[:, 1].max()), 0, img_h - 1))
    return [min_x, min_y, max(1, max_x - min_x), max(1, max_y - min_y)]


def _fallback_read_analog_temp(
    rectified: np.ndarray,
    cx: int,
    cy: int,
) -> tuple[float | None, float, str, str | None, dict[str, Any]]:
    roi = rectified[max(0, cy - 140) : cy + 140, max(0, cx - 140) : cx + 140]
    if roi.size == 0:
        return None, 0.0, "not_found", "instrument_missing", {}
    gray = cv2.cvtColor(roi, cv2.COLOR_RGB2GRAY)

    # Check missing instrument (flat dark metallic backboard)
    if float(np.mean(gray)) < 95.0 and float(np.std(gray)) < 26.0:
        return None, 0.0, "not_found", "instrument_missing", {"mean_gray": round(float(np.mean(gray)), 1)}

    # Check occlusion (brown/orange foreign cover)
    r_ch = roi[:, :, 0].astype(np.float32)
    g_ch = roi[:, :, 1].astype(np.float32)
    b_ch = roi[:, :, 2].astype(np.float32)
    white_dial_ratio = float(np.mean((gray > 145) & ((r_ch - b_ch) < 35)))
    glare_ratio = float(np.mean(gray > 248))
    if glare_ratio > 0.25:
        return None, 0.12, "unreadable", "glare", {"glare_ratio": round(glare_ratio, 3)}
    if white_dial_ratio < 0.22:
        return None, 0.1, "unreadable", "occluded", {"white_dial_ratio": round(white_dial_ratio, 3)}

    # Radial red-needle voting across 0..120 °C (225 deg down to -45 deg)
    redness = np.clip(r_ch - np.maximum(g_ch, b_ch), 0.0, 255.0)
    rcx, rcy = roi.shape[1] // 2, roi.shape[0] // 2
    angles_deg = np.linspace(225.0, -45.0, 541)  # 0.5 deg step
    radii = np.linspace(22.0, 112.0, 46)
    scores = np.zeros(len(angles_deg), dtype=np.float32)

    for i, deg in enumerate(angles_deg):
        rad = math.radians(deg)
        xs = np.round(rcx + radii * math.cos(rad)).astype(np.int32)
        ys = np.round(rcy - radii * math.sin(rad)).astype(np.int32)
        valid = (xs >= 0) & (xs < roi.shape[1]) & (ys >= 0) & (ys < roi.shape[0])
        if np.any(valid):
            scores[i] = float(np.mean(redness[ys[valid], xs[valid]]))

    best_idx = int(np.argmax(scores))
    best_score = float(scores[best_idx])
    median_score = float(np.median(scores))
    if best_score < 28.0 or (best_score - median_score) < 18.0:
        return None, 0.2, "unreadable", "needle_not_found", {"peak_red": round(best_score, 1)}

    best_deg = float(angles_deg[best_idx])
    val = round(float(np.clip((225.0 - best_deg) * 120.0 / 270.0, 0.0, 120.0)), 1)
    conf = float(np.clip(0.72 + (best_score - 28.0) / 160.0, 0.72, 0.98))
    return val, conf, "ok", None, {"peak_red": round(best_score, 1), "angle_rad": math.radians(best_deg)}


def _fallback_read_digital(
    rectified: np.ndarray,
    sx1: int,
    sy1: int,
    sw: int,
    sh: int,
    *,
    kind: str,
) -> tuple[float | None, float, str, str | None, dict[str, Any]]:
    screen = rectified[max(0, sy1) : sy1 + sh, max(0, sx1) : sx1 + sw]
    if screen.size == 0:
        return None, 0.0, "not_found", "instrument_missing", {}

    gray = cv2.cvtColor(screen, cv2.COLOR_RGB2GRAY)
    # Missing instrument: matches flat metallic backboard (~52..65, very low variance)
    dark_bg_ratio = float(np.mean(gray < 48))
    glare_ratio = float(np.mean(gray > 170))
    if glare_ratio > 0.18:
        return None, 0.1, "unreadable", "glare", {"glare_ratio": round(glare_ratio, 3)}

    # Check magenta/corrupted display defect
    r_ch = screen[:, :, 0].astype(np.float32)
    g_ch = screen[:, :, 1].astype(np.float32)
    b_ch = screen[:, :, 2].astype(np.float32)
    magenta_ratio = float(np.mean((r_ch > 150) & (b_ch > 120) & (g_ch < 85)))
    if magenta_ratio > 0.03:
        return None, 0.08, "unreadable", "display_defect", {"magenta_ratio": round(magenta_ratio, 3)}

    if dark_bg_ratio < 0.30:
        # Either missing (flat grey ~55) or occluded (brown/orange shutter)
        warm_ratio = float(np.mean((r_ch - b_ch) > 25))
        if warm_ratio > 0.25:
            return None, 0.08, "unreadable", "occluded", {"dark_bg_ratio": round(dark_bg_ratio, 3)}
        return None, 0.0, "not_found", "instrument_missing", {"dark_bg_ratio": round(dark_bg_ratio, 3)}

    # Bright segment channel (max RGB channel works for green, amber, red, cyan, white)
    bright = np.max(screen, axis=2).astype(np.float32)
    bg_level = float(np.percentile(bright, 25))
    fg_level = float(np.percentile(bright, 97))
    if fg_level - bg_level < 40.0:
        return None, 0.15, "unreadable", "display_defect", {"contrast": round(fg_level - bg_level, 1)}
    thresh = bg_level + (fg_level - bg_level) * 0.42

    band_x = int(sw * 0.08)
    band_w = int(sw * 0.80)
    band_y = int(sh * 0.18)
    band_h = int(sh * 0.58)

    if kind == "carbon_dioxide":
        num_slots = 4
        slot_w = band_w // 4
        digit_w = max(18, int(slot_w * 0.74))
        chars: list[str] = []
        margins: list[float] = []
        for i in range(num_slots):
            dx = band_x + i * slot_w + (slot_w - digit_w) // 2
            ch, margin = _decode_seven_seg_slot(bright, dx, band_y, digit_w, band_h, thresh, allow_blank=(i == 0))
            if ch is None:
                return None, 0.2, "unreadable", "digit_ambiguous", {"slot": i}
            chars.append(ch)
            margins.append(margin)
        text = "".join(chars).strip()
        if not text.isdigit():
            return None, 0.2, "unreadable", "display_defect", {"text": text}
        val = float(int(text))
        if not (250.0 <= val <= 5500.0):
            return None, 0.2, "unreadable", "digit_ambiguous", {"val": val}
        conf = float(np.clip(0.86 + min(margins) * 0.12, 0.85, 0.99))
        return val, conf, "ok", None, {"text": text}

    # Gas or Humidity: 3 slots formatted as XX.X
    slot_w = band_w // 3
    digit_w = max(20, int(slot_w * 0.66))
    chars = []
    margins = []
    for i in range(3):
        offset = 10 if i == 2 else 0
        dx = band_x + i * slot_w + (slot_w - digit_w) // 2 + offset
        ch, margin = _decode_seven_seg_slot(bright, dx, band_y, digit_w, band_h, thresh, allow_blank=False)
        if ch is None:
            return None, 0.2, "unreadable", "digit_ambiguous", {"slot": i}
        chars.append(ch)
        margins.append(margin)
    text = f"{chars[0]}{chars[1]}.{chars[2]}"
    val = round(float(text), 1)
    max_val = 55.0 if kind == "gas" else 100.0
    if not (0.0 <= val <= max_val):
        return None, 0.2, "unreadable", "digit_ambiguous", {"text": text}
    conf = float(np.clip(0.87 + min(margins) * 0.11, 0.85, 0.99))
    return val, conf, "ok", None, {"text": text}


def _decode_seven_seg_slot(
    bright: np.ndarray,
    x0: int,
    y0: int,
    w: int,
    h: int,
    thresh: float,
    *,
    allow_blank: bool = False,
) -> tuple[str | None, float]:
    t = max(5, int(round(w * 0.19)))
    pad = max(2, t // 3)
    mid_y = y0 + h // 2
    # Sample centered band of each of the 7 segments (a..g) with tolerance for mild warp shift
    probes = [
        (x0 + t + 2, y0, x0 + w - t - 2, y0 + t + 1),                         # a: top
        (x0 + w - t - 1, y0 + t + 2, x0 + w + 1, mid_y - pad - 2),            # b: upper-right
        (x0 + w - t - 1, mid_y + pad + 2, x0 + w + 1, y0 + h - t - 2),        # c: lower-right
        (x0 + t + 2, y0 + h - t - 1, x0 + w - t - 2, y0 + h + 1),             # d: bottom
        (x0 - 1, mid_y + pad + 2, x0 + t + 1, y0 + h - t - 2),                # e: lower-left
        (x0 - 1, y0 + t + 2, x0 + t + 1, mid_y - pad - 2),                    # f: upper-left
        (x0 + t + 2, mid_y - t // 2 - 1, x0 + w - t - 2, mid_y + t // 2 + 2), # g: middle
    ]
    ratios: list[float] = []
    bits: list[int] = []
    for px1, py1, px2, py2 in probes:
        px1c = max(0, min(bright.shape[1] - 1, px1))
        px2c = max(px1c + 1, min(bright.shape[1], px2))
        py1c = max(0, min(bright.shape[0] - 1, py1))
        py2c = max(py1c + 1, min(bright.shape[0], py2))
        patch = bright[py1c:py2c, px1c:px2c]
        r = float(np.mean(patch > thresh)) if patch.size else 0.0
        ratios.append(r)
        bits.append(1 if r >= 0.35 else 0)

    bit_tuple = tuple(bits)
    if bit_tuple == (0, 0, 0, 0, 0, 0, 0) and allow_blank:
        return " ", 1.0
    digit = _BITMASK_TO_DIGIT.get(bit_tuple)  # type: ignore[arg-type]
    if digit is None:
        return None, 0.0
    margin = min(abs(r - 0.35) for r in ratios)
    return digit, margin


def _render_fallback_annotation(
    image_rgb: np.ndarray,
    *,
    station_id: str,
    tag_id: int | None,
    tag_corners: np.ndarray | None,
    readings: list[dict[str, Any]],
    needle_info: dict[str, Any] | None,
) -> np.ndarray:
    """Render clean engineering CV overlay with status-colored boxes and Cyrillic/Latin badges."""
    out = image_rgb.copy()
    status_colors = {
        "normal": (16, 185, 129),      # emerald
        "warning": (245, 158, 11),     # amber
        "alarm": (239, 68, 68),        # crimson
        "unreadable": (148, 163, 184), # slate
    }

    if tag_corners is not None:
        pts = tag_corners.astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(out, [pts], True, (16, 185, 129), 3, cv2.LINE_AA)

    if needle_info is not None:
        cx, cy = needle_info["cx"], needle_info["cy"]
        ang = needle_info["angle_rad"]
        H_inv = needle_info["H_inv"]
        p_can = np.array(
            [[[cx, cy]], [[cx + 115 * math.cos(ang), cy - 115 * math.sin(ang)]]],
            dtype=np.float32,
        )
        p_img = cv2.perspectiveTransform(p_can, H_inv).reshape(-1, 2).astype(np.int32)
        cv2.line(out, tuple(p_img[0]), tuple(p_img[1]), (6, 182, 212), 3, cv2.LINE_AA)
        cv2.circle(out, tuple(p_img[0]), 6, (6, 182, 212), -1)

    for r in readings:
        x, y, w, h = r["bbox"]
        col = status_colors.get(r["threshold_status"], (148, 163, 184))
        if w > 5 and h > 5:
            cv2.rectangle(out, (x, y), (x + w, y + h), col, 3)

    pil = Image.fromarray(out)
    draw = ImageDraw.Draw(pil)
    font = _load_pil_font(18, bold=True)
    font_sm = _load_pil_font(15, bold=True)

    # Top station header pill
    tag_label = f"TAG #{tag_id} → {station_id}" if tag_id is not None else f"STATION {station_id}"
    draw.rectangle([16, 14, 290, 48], fill=(11, 18, 30), outline=(6, 182, 212), width=2)
    draw.text((28, 21), f"CV • {tag_label}", fill=(102, 240, 255), font=font)

    error_ru = {
        "glare": "блик",
        "occluded": "перекрыт",
        "blur": "смаз",
        "display_defect": "дефект",
        "instrument_missing": "снят",
        "low_confidence": "низк. увер.",
        "digit_ambiguous": "нечитаемо",
        "panel_not_found": "щит не найден",
        "needle_not_found": "нет стрелки",
    }

    for idx, r in enumerate(readings):
        x, y, w, h = r["bbox"]
        col = status_colors.get(r["threshold_status"], (148, 163, 184))
        if r["read_status"] == "ok" and r["value"] is not None:
            val_str = f"{int(round(r['value']))}" if r["instrument_type"] == "carbon_dioxide" else f"{r['value']:.1f}"
            label = f"{r['instrument_id']} • {val_str} {r['unit']} • {int(round(r['confidence'] * 100))}%"
        else:
            reason = error_ru.get(r.get("error") or "", r.get("error") or "ошибка")
            label = f"{r['instrument_id']} • НЕ ПРОЧИТАНО ({reason})"
        bx = x if w > 5 else 24 + idx * 305
        by = max(56, y - 30) if w > 5 else 660
        tw = max(175, len(label) * 9 + 16)
        bx = min(bx, out.shape[1] - tw - 8)
        draw.rectangle([bx, by, bx + tw, by + 26], fill=(11, 18, 30), outline=col, width=2)
        draw.text((bx + 8, by + 4), label, fill=col, font=font_sm)

    return np.array(pil)


# ---------------------------------------------------------------------------
# MissionManager
# ---------------------------------------------------------------------------
class MissionManager:
    """Orchestrates autonomous missions, 14-state FSM, Outbox resilience, and operator control."""

    def __init__(
        self,
        data_service: DataService,
        adapter: RobotHAL,
        outbox: PersistentOutbox | None = None,
        fault_controller: FaultController | None = None,
        on_frame_captured: Callable[[np.ndarray, np.ndarray | None], None] | None = None,
    ) -> None:
        self.db = data_service
        self.adapter = adapter
        self.outbox = outbox or PersistentOutbox(self.db.db_path.parent / "outbox.jsonl")
        self.faults = fault_controller or FaultController()
        self._on_frame_captured = on_frame_captured

        self._lock = threading.RLock()
        self._active_mission_id: int | None = None
        self._fsm: MissionFSM | None = None
        self._worker_thread: threading.Thread | None = None
        self._current_step: str = "idle"
        self._current_station_id: str | None = None
        self._total_waypoints: int = 16
        self._completed_count: int = 0
        self._last_station_analysis: dict[str, Any] | None = None
        self._mission_sim_modes: dict[int, str] = {}
        self._active_sim_mode: str | None = None
        self._active_seed: int | None = None
        self._on_mission_sync_isaac: Callable[..., Any] | None = None
        self._on_worker_patrol_isaac: Callable[..., Any] | None = None

        # Control signals
        self._pause_requested = False
        self._cancel_requested = False
        self._return_to_charge_requested = False
        self._intervention_action: str | None = None
        self._control_event = threading.Event()

        # Counters for Mission Execution Report
        self._stops_count = 0
        self._reroutes_count = 0
        self._interventions_count = 0
        self._has_warnings = False

        self._wire_adapter_callbacks()

    def _wire_adapter_callbacks(self) -> None:
        set_obs_cb = getattr(self.adapter, "set_obstacle_callback", None)
        if callable(set_obs_cb):
            set_obs_cb(self._handle_adapter_obstacle_event)

    def set_adapter(self, adapter: RobotHAL) -> None:
        with self._lock:
            self.adapter = adapter
            self._wire_adapter_callbacks()

    def set_frame_callback(self, cb: Callable[[np.ndarray, np.ndarray | None], None] | None) -> None:
        self._on_frame_captured = cb

    def set_isaac_sync_hooks(
        self,
        *,
        on_sync_instruments: Callable[..., Any] | None = None,
        on_worker_patrol: Callable[..., Any] | None = None,
    ) -> None:
        """Register optional SystemManager hooks for automatic 3D Isaac Sim synchronization."""
        self._on_mission_sync_isaac = on_sync_instruments
        self._on_worker_patrol_isaac = on_worker_patrol

    def resolve_mission_sim_mode(self, mission: dict[str, Any]) -> str:
        """Resolve effective simulation mode for a persisted mission dict."""
        mid = mission.get("id")
        if mid is not None:
            with self._lock:
                cached = self._mission_sim_modes.get(int(mid))
            if cached in VALID_SIM_MODES:
                return cached
        direct = mission.get("sim_mode")
        if isinstance(direct, str) and direct in VALID_SIM_MODES:
            return direct
        summary = mission.get("summary")
        if isinstance(summary, dict):
            s_mode = summary.get("sim_mode")
            if isinstance(s_mode, str) and s_mode in VALID_SIM_MODES:
                return s_mode
        scenario_name = str(mission.get("scenario_name") or "")
        sc_meta = get_demo_scenario(scenario_name)
        if sc_meta and isinstance(sc_meta.get("sim_mode"), str) and sc_meta["sim_mode"] in VALID_SIM_MODES:
            return str(sc_meta["sim_mode"])
        if scenario_name == "gas_leak_overheat":
            return "mixed"
        if scenario_name == "full_normal":
            return "normal"
        return "realistic"

    def enrich_mission(self, mission: dict[str, Any] | None) -> dict[str, Any] | None:
        """Attach top-level resolved `sim_mode` and `seed` to a mission dict."""
        if mission is None:
            return None
        out = dict(mission)
        out["sim_mode"] = self.resolve_mission_sim_mode(out)
        if out.get("seed") is not None:
            out["seed"] = int(out["seed"])
        return out

    def is_running(self) -> bool:
        with self._lock:
            return (
                self._worker_thread is not None
                and self._worker_thread.is_alive()
                and self._fsm is not None
                and not self._fsm.is_terminal
            )

    def get_active_state(self) -> tuple[int | None, str, str]:
        with self._lock:
            if self._fsm is None or self._active_mission_id is None:
                return None, "idle", "Ожидание"
            return self._active_mission_id, self._fsm.state, self._fsm.state_ru

    def wait_for_idle(self, timeout_s: float = 30.0) -> bool:
        t = self._worker_thread
        if t is None:
            return True
        t.join(timeout=timeout_s)
        return not t.is_alive()

    # --- Telemetry snapshot for WS /ws/telemetry ---
    def get_telemetry_payload(self) -> dict[str, Any]:
        telem: RobotTelemetry = self.adapter.get_telemetry()
        with self._lock:
            mid = self._active_mission_id
            m_state = self._fsm.state if self._fsm else "idle"
            m_state_ru = self._fsm.state_ru if self._fsm else "Ожидание"
            completed = self._completed_count
            total = self._total_waypoints
            cur_st = self._current_station_id
            cur_step = self._current_step
            active_seed = self._active_seed
            active_sim_mode = self._active_sim_mode
            last_analysis = dict(self._last_station_analysis) if self._last_station_analysis else None

        ui_link = self.faults.ui_link_up
        # Auto-flush outbox when link & DB are healthy
        if ui_link and self.outbox.pending_count() > 0 and self.db.get_injected_write_failures() == 0:
            res = self.outbox.flush(self.db, ui_link_up=True)
            if res["flushed"] > 0:
                self._record_event_safe(
                    mission_id=mid,
                    category="comms",
                    severity="info",
                    code="OUTBOX_FLUSHED",
                    message=f"Дослано из локального Outbox: {res['flushed']} записей (0 дубликатов)",
                    bypass_fault=True,
                )

        return {
            "ts": utc_now_iso(),
            "mission_id": mid,
            "mission_seed": active_seed,
            "mission_sim_mode": active_sim_mode,
            "mission_state": m_state,
            "mission_state_ru": m_state_ru,
            "progress": {
                "completed": completed,
                "total": total,
                "current_station_id": cur_st,
                "current_step": cur_step,
            },
            "robot": {
                "x": round(telem.pose.x, 3),
                "y": round(telem.pose.y, 3),
                "yaw_deg": round(telem.pose.yaw_deg, 2),
                "vx": telem.vx,
                "vy": telem.vy,
                "wz": telem.wz,
                "connected": telem.connected,
                "localization_ok": telem.localization_ok,
                "localization_cov": telem.localization_cov,
                "manual_mode": telem.manual_mode,
            },
            "battery": {
                "pct": telem.battery_pct,
                "charging": telem.charging,
                "docked": telem.docked,
                "voltage_v": telem.voltage_v,
                "remaining_min": telem.remaining_min,
                "dock_xy": list(telem.dock_xy),
            },
            "safety": {
                "estop_active": telem.estop_active,
                "obstacle_detected": telem.obstacle_detected,
                "obstacle_distance_m": telem.obstacle_distance_m,
                "obstacle_wait_elapsed_s": telem.obstacle_wait_elapsed_s,
                "obstacle_wait_limit_s": telem.obstacle_wait_limit_s,
                "obstacle_xy": list(telem.obstacle_xy) if telem.obstacle_xy else None,
                "rerouting": telem.rerouting,
            },
            "comms": {
                "ui_link_up": ui_link,
                "outbox_pending": self.outbox.pending_count(),
            },
            "lidar_points": telem.lidar_points,
            "active_path": telem.active_path,
            "last_station_analysis": last_analysis,
        }

    # --- Mission Lifecycle Commands ---
    def create_mission(
        self,
        *,
        route_id: int | None = None,
        name: str | None = None,
        scenario: str | None = None,
        sim_mode: str | None = None,
        seed: int | None = None,
        auto_start: bool = True,
        actor: str | None = None,
    ) -> dict[str, Any]:
        route = self.db.get_route(route_id) if route_id else self.db.get_default_route()
        if route is None:
            raise ValueError(f"Route {route_id} not found")
        if sim_mode is not None and sim_mode not in VALID_SIM_MODES:
            raise ValueError(f"Unsupported sim_mode {sim_mode!r}; expected one of {VALID_SIM_MODES}")

        user_actor = actor or self.db.get_active_user()["username"]
        scenario_name = str(scenario).strip() if scenario else (
            "full_normal" if sim_mode == "normal" else "realistic_patrol"
        )
        sc_meta = get_demo_scenario(scenario_name)
        if sim_mode is not None:
            resolved_sim_mode = str(sim_mode)
        elif sc_meta and isinstance(sc_meta.get("sim_mode"), str) and sc_meta["sim_mode"] in VALID_SIM_MODES:
            resolved_sim_mode = str(sc_meta["sim_mode"])
        else:
            resolved_sim_mode = "realistic"

        resolved_seed = generate_random_seed() if seed is None else int(seed)
        if name:
            mission_name = name
        elif sc_meta:
            mission_name = sc_meta["mission_name"]
        elif resolved_sim_mode == "realistic":
            mission_name = f"Обход цеха — живой цех (seed {resolved_seed})"
        else:
            mission_name = f"Обход цеха ({resolved_sim_mode}, seed {resolved_seed})"

        initial_status = MissionState.CREATED.value if auto_start else MissionState.AWAITING_MANUAL_START.value
        mission = self.db.create_mission(
            route_id=route["id"],
            name=mission_name,
            status=initial_status,
            adapter_mode=self.adapter.mode_name,
            scenario_name=scenario_name,
            seed=resolved_seed,
            started_by=user_actor,
        )
        mission = (
            self.db.update_mission(
                mission["id"],
                summary={"sim_mode": resolved_sim_mode, "seed": resolved_seed},
            )
            or mission
        )
        with self._lock:
            self._mission_sim_modes[mission["id"]] = resolved_sim_mode

        self._record_event_safe(
            mission_id=mission["id"],
            category="mission",
            severity="info",
            code="MISSION_CREATED",
            message=(
                f"Создана миссия #{mission['id']} «{mission_name}» "
                f"(режим: {resolved_sim_mode}, seed: {resolved_seed})"
            ),
            payload={"scenario": scenario_name, "sim_mode": resolved_sim_mode, "seed": resolved_seed},
            actor=user_actor,
            bypass_fault=True,
        )
        if auto_start:
            self.start_mission(mission["id"], actor=user_actor)
            mission = self.db.get_mission(mission["id"]) or mission
        return self.enrich_mission(mission) or mission

    def start_mission(self, mission_id: int, actor: str | None = None) -> dict[str, Any]:
        mission = self.db.get_mission(mission_id)
        if mission is None:
            raise KeyError(f"Mission {mission_id} not found")
        user_actor = actor or self.db.get_active_user()["username"]
        resolved_sim_mode = self.resolve_mission_sim_mode(mission)
        resolved_seed = int(mission["seed"])

        with self._lock:
            if self.is_running() and self._active_mission_id != mission_id:
                raise RuntimeError(f"Another mission (#{self._active_mission_id}) is already running")
            if mission["status"] in TERMINAL_STATES:
                raise InvalidTransitionError(mission["status"], MissionState.PREPARING.value, "mission already finished")
            fsm = MissionFSM(mission["status"])
            fsm.transition(MissionState.PREPARING, "start_mission")
            self._active_mission_id = mission_id
            self._active_sim_mode = resolved_sim_mode
            self._active_seed = resolved_seed
            self._mission_sim_modes[mission_id] = resolved_sim_mode
            self._fsm = fsm
            self._pause_requested = False
            self._cancel_requested = False
            self._return_to_charge_requested = False
            self._intervention_action = None
            self._control_event.clear()
            self._stops_count = 0
            self._reroutes_count = 0
            self._interventions_count = 0
            self._has_warnings = False
            self._current_step = "preparing"
            self._current_station_id = None
            self._completed_count = len(mission["completed_stations"])

            self.db.update_mission(
                mission_id,
                status=fsm.state,
                started_at=mission["started_at"] or utc_now_iso(),
            )

        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="info",
            code="OPERATOR_MISSION_START",
            message=f"Запущена миссия #{mission_id} (режим: {resolved_sim_mode}, seed: {resolved_seed})",
            payload={"sim_mode": resolved_sim_mode, "seed": resolved_seed},
            actor=user_actor,
            bypass_fault=True,
        )

        # Synchronously sync mission sim_mode + seed to live 3D Isaac Sim BEFORE navigating leg 1
        # (non-fatal fallback on failure so the patrol never hangs).
        if self._on_mission_sync_isaac is not None:
            try:
                defects_map = self.faults.get_instrument_defects()
                overrides_map = self.faults.get_value_overrides()
                self._on_mission_sync_isaac(
                    sim_mode=resolved_sim_mode,
                    seed=resolved_seed,
                    run_index=mission_id,
                    readings=overrides_map if overrides_map else None,
                    defects=defects_map if defects_map else None,
                )
            except Exception as exc:
                if getattr(self.adapter, "mode_name", "") == "isaac":
                    self._record_event_safe(
                        mission_id=mission_id,
                        category="system",
                        severity="warning",
                        code="ISAAC_INSTRUMENTS_SYNC_FALLBACK",
                        message=f"Не удалось синхронизировать показания с Isaac Sim перед стартом: {exc}",
                        payload={"sim_mode": resolved_sim_mode, "seed": resolved_seed, "error": str(exc)},
                        actor=user_actor,
                        bypass_fault=True,
                    )

        t = threading.Thread(
            target=self._run_mission_loop,
            args=(mission_id,),
            name=f"mission-{mission_id}",
            daemon=True,
        )
        with self._lock:
            self._worker_thread = t
        t.start()
        return self.enrich_mission(self.db.get_mission(mission_id) or mission) or mission

    def pause_mission(self, mission_id: int, actor: str | None = None) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            self._ensure_active_mission(mission_id)
            assert self._fsm is not None
            if self._fsm.state == MissionState.PAUSED.value:
                return self.db.get_mission(mission_id) or {}
            if not self._fsm.can_transition(MissionState.PAUSED):
                raise InvalidTransitionError(self._fsm.state, MissionState.PAUSED.value)
            self._pause_requested = True
            self._stops_count += 1
            self.adapter.stop()
            self._transition_unlocked(MissionState.PAUSED, "operator_pause")
            self._control_event.set()
        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="info",
            code="OPERATOR_PAUSE",
            message=f"Оператор {user_actor} приостановил миссию #{mission_id}",
            actor=user_actor,
            bypass_fault=True,
        )
        return self.db.get_mission(mission_id) or {}

    def resume_mission(self, mission_id: int, actor: str | None = None) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            self._ensure_active_mission(mission_id)
            assert self._fsm is not None
            telem = self.adapter.get_telemetry()
            if telem.estop_active:
                raise RuntimeError("Невозможно продолжить: активен E-STOP. Сначала выполните сброс E-STOP.")
            if self._fsm.state != MissionState.PAUSED.value:
                raise InvalidTransitionError(self._fsm.state, MissionState.RUNNING.value, "not paused")
            self._pause_requested = False
            self._transition_unlocked(MissionState.RUNNING, "operator_resume")
            self._control_event.set()
        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="info",
            code="OPERATOR_RESUME",
            message=f"Оператор {user_actor} возобновил миссию #{mission_id}",
            actor=user_actor,
            bypass_fault=True,
        )
        return self.db.get_mission(mission_id) or {}

    def cancel_mission(self, mission_id: int, actor: str | None = None) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        mission = self.db.get_mission(mission_id)
        if mission is None:
            raise KeyError(f"Mission {mission_id} not found")
        with self._lock:
            if self._active_mission_id == mission_id and self._fsm is not None:
                if self._fsm.is_terminal:
                    return mission
                self._cancel_requested = True
                self._pause_requested = False
                self.adapter.stop()
                self._transition_unlocked(MissionState.CANCELLED, "operator_cancel")
                self.db.update_mission(mission_id, status=MissionState.CANCELLED.value, finished_at=utc_now_iso())
                self._current_step = "cancelled"
                self._control_event.set()
            else:
                fsm = MissionFSM(mission["status"])
                fsm.transition(MissionState.CANCELLED, "operator_cancel")
                self.db.update_mission(mission_id, status=MissionState.CANCELLED.value, finished_at=utc_now_iso())
        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="warning",
            code="OPERATOR_CANCEL",
            message=f"Оператор {user_actor} выполнил штатную отмену миссии #{mission_id}",
            actor=user_actor,
            bypass_fault=True,
        )
        return self.db.get_mission(mission_id) or {}

    def safe_stop(self, mission_id: int | None = None, actor: str | None = None) -> dict[str, Any]:
        """Latched E-STOP: works ALWAYS (even without an active mission!)."""
        user_actor = actor or self.db.get_active_user()["username"]
        self.adapter.safe_stop()
        target_mid = mission_id
        with self._lock:
            if target_mid is None:
                target_mid = self._active_mission_id
            if (
                target_mid is not None
                and self._active_mission_id == target_mid
                and self._fsm is not None
                and not self._fsm.is_terminal
            ):
                self._stops_count += 1
                self._interventions_count += 1
                self._has_warnings = True
                if self._fsm.state != MissionState.INTERVENTION_REQUIRED.value and self._fsm.can_transition(
                    MissionState.INTERVENTION_REQUIRED
                ):
                    self._transition_unlocked(MissionState.INTERVENTION_REQUIRED, "operator_estop")
                self._current_step = "estop_latched"
                self._control_event.set()

        self._record_event_safe(
            mission_id=target_mid,
            category="safety",
            severity="critical",
            code="OPERATOR_ESTOP",
            message=f"АВАРИЙНАЯ ОСТАНОВКА (E-STOP) активирована оператором {user_actor}. Движение заблокировано.",
            actor=user_actor,
            payload={"estop_active": True},
            bypass_fault=True,
        )
        return {
            "ok": True,
            "estop_active": True,
            "mission_id": target_mid,
            "mission_state": self._fsm.state if self._fsm else "idle",
        }

    def clear_estop(self, actor: str | None = None) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        self.adapter.clear_safe_stop()
        with self._lock:
            mid = self._active_mission_id
        self._record_event_safe(
            mission_id=mid,
            category="safety",
            severity="info",
            code="OPERATOR_CLEAR_ESTOP",
            message=f"Оператор {user_actor} сбросил защёлку E-STOP",
            actor=user_actor,
            payload={"estop_active": False},
            bypass_fault=True,
        )
        return {"ok": True, "estop_active": False, "mission_id": mid}

    def return_to_charge(self, mission_id: int, actor: str | None = None) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            self._ensure_active_mission(mission_id)
            assert self._fsm is not None
            if self.adapter.get_telemetry().estop_active:
                raise RuntimeError("Активен E-STOP. Сначала сбросьте E-STOP.")
            if not self._fsm.can_transition(MissionState.RETURNING_TO_CHARGE):
                raise InvalidTransitionError(self._fsm.state, MissionState.RETURNING_TO_CHARGE.value)
            self._return_to_charge_requested = True
            self._pause_requested = False
            self.adapter.stop()
            self._transition_unlocked(MissionState.RETURNING_TO_CHARGE, "operator_return_to_charge")
            self._control_event.set()
        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="info",
            code="OPERATOR_RETURN_TO_CHARGE",
            message=f"Оператор {user_actor} направил робота на зарядную станцию",
            actor=user_actor,
            bypass_fault=True,
        )
        return self.db.get_mission(mission_id) or {}

    def resolve_intervention(
        self,
        mission_id: int,
        action: str = "resume",
        actor: str | None = None,
    ) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            self._ensure_active_mission(mission_id)
            assert self._fsm is not None
            if self._fsm.state != MissionState.INTERVENTION_REQUIRED.value:
                raise InvalidTransitionError(self._fsm.state, MissionState.RUNNING.value, "not in intervention_required")
            if self.adapter.get_telemetry().estop_active:
                raise RuntimeError("Активен E-STOP. Сначала выполните clear-estop.")
            # Restore localization fault if it was the cause
            self.faults.set_localization_lost(False)
            self.adapter.inject_fault("localization_restore")
            self._intervention_action = action
            self._pause_requested = False
            self._transition_unlocked(MissionState.RUNNING, f"resolve_intervention:{action}")
            self._control_event.set()
        self._record_event_safe(
            mission_id=mission_id,
            category="operator",
            severity="info",
            code="OPERATOR_RESOLVE_INTERVENTION",
            message=f"Оператор {user_actor} разрешил вмешательство (действие: {action})",
            actor=user_actor,
            payload={"action": action},
            bypass_fault=True,
        )
        return self.db.get_mission(mission_id) or {}

    def teleop(
        self,
        vx: float,
        vy: float,
        wz: float,
        duration_s: float = 0.35,
        actor: str | None = None,
    ) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            mid = self._active_mission_id
            state = self._fsm.state if self._fsm else "idle"
            allowed_states = {
                "idle",
                MissionState.PAUSED.value,
                MissionState.INTERVENTION_REQUIRED.value,
                *TERMINAL_STATES,
            }
            if state not in allowed_states:
                raise RuntimeError(
                    f"Ручное управление запрещено в состоянии '{state}'. Переведите миссию в паузу."
                )
        accepted = self.adapter.set_velocity(vx, vy, wz, duration_s=duration_s)
        telem = self.adapter.get_telemetry()
        self._record_event_safe(
            mission_id=mid,
            category="operator",
            severity="warning" if not accepted else "info",
            code="OPERATOR_TELEOP" if accepted else "OPERATOR_TELEOP_REJECTED",
            message=(
                f"Ручное управление ({user_actor}): vx={vx:+.2f}, vy={vy:+.2f}, wz={wz:+.2f}"
                if accepted
                else f"Команда teleop отклонена (активен E-STOP)"
            ),
            actor=user_actor,
            payload={"vx": vx, "vy": vy, "wz": wz, "duration_s": duration_s, "accepted": accepted},
            bypass_fault=True,
        )
        return {
            "ok": accepted,
            "estop_active": telem.estop_active,
            "pose": telem.pose.to_dict(),
        }

    # --- 1-Click Demo Trigger (Contract 2 §3.7) ---
    def trigger_demo_scenario(
        self,
        scenario_id: str,
        params: dict[str, Any] | None = None,
        actor: str | None = None,
    ) -> dict[str, Any]:
        meta = get_demo_scenario(scenario_id)
        if meta is None:
            raise ValueError(f"Unknown demo scenario: {scenario_id!r}")
        p = params or {}
        user_actor = actor or self.db.get_active_user()["username"]

        if scenario_id == "estop":
            res = self.safe_stop(actor=user_actor)
            return {"scenario": scenario_id, "mode": "injected", **res}

        # Live-injectable scenarios when a mission is already running
        if self.is_running() and scenario_id in (
            "comms_drop",
            "db_write_error",
            "localization_lost",
            "low_battery_charge",
            "human_obstacle",
        ):
            self._apply_scenario_faults(scenario_id, p, live=True)
            if scenario_id == "human_obstacle" and self._on_worker_patrol_isaac is not None:
                try:
                    self._on_worker_patrol_isaac(
                        action="start",
                        loop=bool(p.get("loop", True)),
                        hold_s=float(p.get("hold_s", 10.5)),
                    )
                except Exception:
                    pass
            return {
                "scenario": scenario_id,
                "mode": "injected_live",
                "mission_id": self._active_mission_id,
            }

        # Otherwise stop any previous run cleanly, reset faults, configure scenario, and start fresh mission
        if self.is_running() and self._active_mission_id is not None:
            try:
                self.cancel_mission(self._active_mission_id, actor=user_actor)
            except Exception:
                pass
            self.wait_for_idle(timeout_s=3.0)

        self.reset_demo_faults(actor=user_actor, silent=True)
        self._apply_scenario_faults(scenario_id, p, live=False)
        if scenario_id == "human_obstacle" and self._on_worker_patrol_isaac is not None:
            try:
                self._on_worker_patrol_isaac(
                    action="start",
                    loop=bool(p.get("loop", True)),
                    hold_s=float(p.get("hold_s", 10.5)),
                )
            except Exception:
                pass
        sc_sim_mode = p.get("sim_mode") or meta.get("sim_mode")
        sc_seed = p["seed"] if "seed" in p else 202
        mission = self.create_mission(
            route_id=p.get("route_id"),
            name=meta["mission_name"],
            scenario=scenario_id,
            sim_mode=sc_sim_mode,
            seed=sc_seed,
            auto_start=True,
            actor=user_actor,
        )
        return {"scenario": scenario_id, "mode": "started_mission", "mission": mission}

    def reset_demo_faults(self, actor: str | None = None, silent: bool = False) -> dict[str, Any]:
        user_actor = actor or self.db.get_active_user()["username"]
        self.faults.reset()
        self.adapter.clear_faults()
        self.db.inject_db_write_error(0)
        if isinstance(self.adapter, MockGo2Adapter):
            self.adapter.set_battery_pct(96.0)
        if self.outbox.pending_count() > 0:
            self.outbox.flush(self.db, ui_link_up=True)
        if self._on_worker_patrol_isaac is not None:
            try:
                self._on_worker_patrol_isaac(action="stop", park=True, only_if_running=True)
            except Exception:
                pass
        if not silent:
            self._record_event_safe(
                mission_id=self._active_mission_id,
                category="operator",
                severity="info",
                code="DEMO_FAULTS_RESET",
                message=f"Сброшены все активные инъекции неисправностей ({user_actor})",
                actor=user_actor,
                bypass_fault=True,
            )
        return {"ok": True, "faults": self.faults.snapshot()}

    def _apply_scenario_faults(self, scenario_id: str, params: dict[str, Any], *, live: bool) -> None:
        self.faults.set_active_scenario(scenario_id)
        if scenario_id == "gas_leak_overheat":
            self.faults.set_value_overrides({"P03G": 26.4, "P04T": 86.5, "E03C": 1280.0})
        elif scenario_id == "glare_challenging":
            self.faults.set_lighting("challenging")
            self.faults.set_instrument_defects({"V02H": "glare", "E02G": "glare"})
        elif scenario_id == "occluded_instrument":
            self.faults.set_instrument_defects({"R02G": "occluded", "P01T": "missing"})
        elif scenario_id == "unreachable_station":
            st = str(params.get("station_id", "P02"))
            self.faults.set_unreachable([st])
            self.adapter.inject_fault("unreachable_station", {"station_id": st})
        elif scenario_id == "human_obstacle":
            xy = tuple(params.get("xy", (5.0, 3.78)))
            clears = params.get("clears_after_s")
            self.faults.set_human_obstacle(True, xy=xy, clears_after_s=clears)
            self.adapter.inject_fault("human_obstacle", {"xy": xy, "clears_after_s": clears})
        elif scenario_id == "low_battery_charge":
            drop_pct = float(params.get("battery_pct", 18.0))
            if live:
                self.adapter.inject_fault("low_battery", {"battery_pct": drop_pct})
            else:
                after_n = int(params.get("after_stations", 2))
                self.faults.set_low_battery_trigger(after_stations=after_n, drop_to_pct=drop_pct)
        elif scenario_id == "comms_drop":
            dur = float(params.get("duration_s", 8.0))
            self.faults.set_comms_drop(True, duration_s=dur)
            self._record_event_safe(
                mission_id=self._active_mission_id,
                category="comms",
                severity="warning",
                code="COMMS_LOST",
                message=f"Потеряна связь с пультом оператора (автономная работа + Outbox на {dur:.0f} с)",
                bypass_fault=True,
            )
        elif scenario_id == "db_write_error":
            fails = int(params.get("fail_count", 6))
            self.db.inject_db_write_error(fails)
        elif scenario_id == "localization_lost":
            recover_on = params.get("recover_on_attempt")
            self.faults.set_localization_lost(True, recover_on_attempt=recover_on)
            self.adapter.inject_fault("localization_lost")

    # --- Autonomous 10-Step Execution Loop (TZ §6.2) ---
    def _run_mission_loop(self, mission_id: int) -> None:
        try:
            mission = self.db.get_mission(mission_id)
            if mission is None:
                return
            route = self.db.get_route(mission["route_id"])
            if route is None:
                self._fail_mission(mission_id, "ROUTE_NOT_FOUND", "Маршрут не найден")
                return

            settings = self.db.get_settings()
            thresholds = self.db.get_thresholds()
            waypoints = [wp for wp in route["waypoints"] if wp.get("enabled", True)]

            # If scenario is human_obstacle & not live-injected, order pump/air leg early so demo pops fast
            if mission["scenario_name"] == "human_obstacle" and isinstance(self.adapter, MockGo2Adapter):
                # Position at P04 if starting fresh and place P04 -> V01.. at front so worker at [5.0,3.78] is met immediately
                p04_idx = next((i for i, w in enumerate(waypoints) if w["station_id"] == "P04"), None)
                if p04_idx is not None:
                    waypoints = waypoints[p04_idx:] + waypoints[:p04_idx]
                    self.adapter.teleport(3.25, 3.78, 0.0)

            with self._lock:
                self._total_waypoints = len(waypoints)
                self._completed_count = 0

            # Configure simulator for this run & auto-sync to 3D Isaac Sim when active
            sim_mode = self.resolve_mission_sim_mode(mission)
            resolved_seed = int(mission["seed"])
            defects_map = self.faults.get_instrument_defects()
            overrides_map = self.faults.get_value_overrides()
            if isinstance(self.adapter, MockGo2Adapter):
                self.adapter.reconfigure_simulator(
                    seed=resolved_seed,
                    mode=sim_mode,
                    run_index=mission_id,
                    defects=defects_map,
                    value_overrides=overrides_map,
                    lighting=self.faults.get_lighting(),
                )
                # Ensure obstacle & unreachable faults propagate to adapter
                obs_active, obs_xy, obs_clears = self.faults.get_human_obstacle()
                if obs_active:
                    self.adapter.inject_fault(
                        "human_obstacle", {"xy": obs_xy, "clears_after_s": obs_clears}
                    )
                for sid in self.faults.snapshot()["unreachable_stations"]:
                    self.adapter.inject_fault("unreachable_station", {"station_id": sid})
                loc_lost, _ = self.faults.get_localization_fault()
                if loc_lost:
                    self.adapter.inject_fault("localization_lost")

                self.adapter.battery_return_pct = float(settings.get("battery_return_pct", 20.0))
                self.adapter.obstacle_stop_distance_m = float(settings.get("obstacle_stop_distance_m", 1.0))
                self.adapter.obstacle_wait_limit_s = float(settings.get("obstacle_wait_limit_s", 10.0))

            completed_stations: list[str] = list(mission["completed_stations"])
            skipped_stations: list[str] = list(mission["skipped_stations"])
            unreachable_stations: list[str] = list(mission["unreachable_stations"])

            # Transition preparing -> running
            with self._lock:
                if self._fsm is None or self._fsm.is_terminal:
                    return
                if self._fsm.state == MissionState.PREPARING.value:
                    self._transition_unlocked(MissionState.RUNNING, "subsystems_ready")
                self._current_step = "navigating"

            wp_idx = int(mission.get("current_waypoint_index", 0))
            while wp_idx < len(waypoints):
                if self._wait_if_paused_or_intervention(mission_id):
                    # Check if operator chose skip_station on intervention
                    action = self._consume_intervention_action()
                    if action == "skip_station":
                        sid_skip = waypoints[wp_idx]["station_id"]
                        if sid_skip not in skipped_stations:
                            skipped_stations.append(sid_skip)
                        self._has_warnings = True
                        wp_idx += 1
                        self.db.update_mission(
                            mission_id,
                            current_waypoint_index=wp_idx,
                            skipped_stations=skipped_stations,
                        )
                        continue
                if self._is_cancelled_or_terminal():
                    return

                # Manual return-to-charge request handling
                if self._return_to_charge_requested:
                    ok_charge = self._perform_charging_cycle(mission_id, settings, resume_after=True)
                    if not ok_charge:
                        return
                    continue

                wp = waypoints[wp_idx]
                station_id = wp["station_id"]
                with self._lock:
                    self._current_station_id = station_id
                    self._current_step = "navigating"

                # Step 2-3: Navigate to station with up to 2 attempts for unreachable waypoints
                nav_res = None
                for nav_attempt in range(1, 3):
                    nav_res = self.adapter.navigate_to(
                        wp["x"],
                        wp["y"],
                        wp["yaw_deg"],
                        station_id=station_id,
                        cancel_check=self._make_cancel_check(),
                    )
                    if nav_res.status != "unreachable":
                        break
                    self.db.record_attempt(
                        mission_id,
                        station_id,
                        waypoint_id=wp.get("id"),
                        attempt_no=nav_attempt,
                        status="unreachable",
                        robot_x=nav_res.final_pose.x,
                        robot_y=nav_res.final_pose.y,
                        robot_yaw_deg=nav_res.final_pose.yaw_deg,
                        error_code="WAYPOINT_UNREACHABLE",
                        error_message=nav_res.error_message or "Точка временно недоступна",
                    )

                assert nav_res is not None
                if nav_res.status == "cancelled" or self._is_cancelled_or_terminal():
                    return

                if nav_res.status == "paused":
                    continue

                if nav_res.status == "estop":
                    with self._lock:
                        if self._fsm and self._fsm.state != MissionState.INTERVENTION_REQUIRED.value:
                            if self._fsm.can_transition(MissionState.INTERVENTION_REQUIRED):
                                self._transition_unlocked(MissionState.INTERVENTION_REQUIRED, "estop")
                    continue

                if nav_res.status == "low_battery":
                    ok_charge = self._perform_charging_cycle(mission_id, settings, resume_after=True)
                    if not ok_charge:
                        return
                    # Do NOT advance wp_idx -> resume from the FIRST UNVISITED STATION!
                    continue

                if nav_res.status == "localization_lost":
                    recovered = self._handle_localization_lost(mission_id, station_id, settings)
                    if not recovered:
                        # Transitioned to intervention_required; loop top will wait for operator
                        continue
                    continue

                if nav_res.status == "unreachable":
                    self._has_warnings = True
                    if station_id not in unreachable_stations:
                        unreachable_stations.append(station_id)
                    self._persist_event(
                        mission_id=mission_id,
                        station_id=station_id,
                        category="navigation",
                        severity="warning",
                        code="WAYPOINT_UNREACHABLE",
                        message=f"Станция {station_id} недоступна после 2 попыток подхода — пропуск с замечанием",
                    )
                    wp_idx += 1
                    self.db.update_mission(
                        mission_id,
                        current_waypoint_index=wp_idx,
                        unreachable_stations=unreachable_stations,
                    )
                    continue

                if nav_res.status == "blocked_rerouted" or nav_res.rerouted:
                    self._reroutes_count += 1

                # Step 4: Settle camera
                with self._lock:
                    self._current_step = "settling"
                settle_s = float(wp.get("settle_time_s", settings.get("settle_time_s", 0.6)))
                t_scale = getattr(self.adapter, "time_scale", 1.0)
                if settle_s > 0 and t_scale > 0:
                    time.sleep(min(settle_s, 1.5) * t_scale)

                if self._is_cancelled_or_terminal():
                    return

                # Steps 5-8: Capture, CV analyze, retry on unreadable up to max_retries, persist
                with self._lock:
                    self._current_step = "capture_and_analyze"
                max_retries = int(wp.get("max_retries", settings.get("max_capture_retries", 2)))
                self._inspect_station(
                    mission_id=mission_id,
                    route_id=route["id"],
                    wp=wp,
                    thresholds=thresholds,
                    max_retries=max_retries,
                )

                if station_id not in completed_stations:
                    completed_stations.append(station_id)
                wp_idx += 1
                with self._lock:
                    self._completed_count = len(completed_stations)
                self.db.update_mission(
                    mission_id,
                    current_waypoint_index=wp_idx,
                    completed_stations=completed_stations,
                )

                # Check scripted low-battery scenario trigger after N completed stations
                drop_to = self.faults.check_and_consume_low_battery_trigger(len(completed_stations))
                if drop_to is not None and wp_idx < len(waypoints):
                    self.adapter.inject_fault("low_battery", {"battery_pct": drop_to})

                # Periodically flush outbox if comms/DB recovered
                self._try_flush_outbox(mission_id)

            # Step 10: Return to charging dock & finalize mission
            if self._is_cancelled_or_terminal():
                return
            self._try_flush_outbox(mission_id)
            with self._lock:
                self._current_station_id = None
                self._current_step = "returning_to_dock"
                if self._fsm and self._fsm.can_transition(MissionState.RETURNING_TO_CHARGE):
                    self._transition_unlocked(MissionState.RETURNING_TO_CHARGE, "tour_complete_return_dock")
            dock_nav = self.adapter.navigate_to(
                DOCK_XY[0], DOCK_XY[1], 90.0, cancel_check=self._make_cancel_check(), is_dock_return=True
            )
            if self._is_cancelled_or_terminal():
                return
            with self._lock:
                self._current_step = "docked_charging"
                if self._fsm and self._fsm.can_transition(MissionState.CHARGING):
                    self._transition_unlocked(MissionState.CHARGING, "docked_after_tour")
            # Brief dock settle
            t_scale = getattr(self.adapter, "time_scale", 1.0)
            if t_scale > 0:
                time.sleep(0.2 * t_scale)

            self._try_flush_outbox(mission_id)
            final_state = (
                MissionState.COMPLETED_WITH_WARNINGS
                if (self._has_warnings or skipped_stations or unreachable_stations or self.outbox.pending_count() > 0)
                else MissionState.COMPLETED_SUCCESS
            )
            summary = self._build_mission_summary(
                mission_id, completed_stations, skipped_stations, unreachable_stations
            )
            with self._lock:
                if self._fsm and not self._fsm.is_terminal:
                    self._transition_unlocked(final_state, "mission_finished")
                self._current_step = "completed"
            self.db.update_mission(
                mission_id,
                status=final_state.value,
                finished_at=utc_now_iso(),
                completed_stations=completed_stations,
                skipped_stations=skipped_stations,
                unreachable_stations=unreachable_stations,
                summary=summary,
            )
            self._record_event_safe(
                mission_id=mission_id,
                category="mission",
                severity="warning" if final_state == MissionState.COMPLETED_WITH_WARNINGS else "info",
                code="MISSION_COMPLETED",
                message=f"Миссия #{mission_id} завершена: {get_state_label_ru(final_state)} ({len(completed_stations)}/{len(waypoints)} станций)",
                payload=summary,
                bypass_fault=True,
            )
        except Exception as exc:
            self._fail_mission(mission_id, "MISSION_EXCEPTION", str(exc))

    def _inspect_station(
        self,
        *,
        mission_id: int,
        route_id: int,
        wp: dict[str, Any],
        thresholds: dict[str, Any],
        max_retries: int,
    ) -> None:
        station_id = wp["station_id"]
        lighting = self.faults.get_lighting()
        total_attempts = 1 + max(0, int(max_retries))
        last_analysis: dict[str, Any] | None = None
        last_raw_url: str | None = None
        last_ann_url: str | None = None
        last_img_id: int | None = None
        last_attempt_no = 1
        pose = self.adapter.get_telemetry().pose

        for attempt_no in range(1, total_attempts + 1):
            last_attempt_no = attempt_no
            att_start = utc_now_iso()
            frame = self.adapter.capture_frame(station_id=station_id, lighting=lighting)
            pose = frame.pose or self.adapter.get_telemetry().pose

            raw_name = f"m{mission_id}_{station_id}_a{attempt_no}.png"
            ann_name = f"m{mission_id}_{station_id}_a{attempt_no}.png"
            raw_path = self.db.raw_media_dir / raw_name
            ann_path = self.db.annotated_media_dir / ann_name
            Image.fromarray(frame.image_rgb).save(str(raw_path))

            analysis = analyze_station_frame_safe(
                image_rgb=frame.image_rgb,
                station_hint=station_id,
                thresholds=thresholds,
                save_annotated_path=str(ann_path),
            )
            last_analysis = analysis
            last_raw_url = f"/api/v1/media/raw/{raw_name}"
            last_ann_url = f"/api/v1/media/annotated/{ann_name}" if ann_path.is_file() else None

            if self._on_frame_captured is not None:
                ann_rgb = np.array(Image.open(ann_path).convert("RGB")) if ann_path.is_file() else None
                try:
                    self._on_frame_captured(frame.image_rgb, ann_rgb)
                except Exception:
                    pass

            img_row = self.db.record_image(
                mission_id,
                station_id,
                attempt_no=attempt_no,
                raw_path=f"raw/{raw_name}",
                annotated_path=f"annotated/{ann_name}" if ann_path.is_file() else None,
                width=frame.width,
                height=frame.height,
                source=frame.source,
                lighting=frame.lighting,
                captured_at=frame.timestamp_utc,
            )
            last_img_id = img_row["id"]

            readings = analysis.get("readings", [])
            bad_readings = [r for r in readings if r.get("read_status") != "ok"]
            if not bad_readings:
                self.db.record_attempt(
                    mission_id,
                    station_id,
                    waypoint_id=wp.get("id"),
                    attempt_no=attempt_no,
                    status="ok",
                    robot_x=pose.x,
                    robot_y=pose.y,
                    robot_yaw_deg=pose.yaw_deg,
                    started_at=att_start,
                    finished_at=utc_now_iso(),
                )
                break

            err_codes = sorted({str(r.get("error") or "unreadable") for r in bad_readings})
            att_status = "retry" if attempt_no < total_attempts else "unreadable"
            self.db.record_attempt(
                mission_id,
                station_id,
                waypoint_id=wp.get("id"),
                attempt_no=attempt_no,
                status=att_status,
                robot_x=pose.x,
                robot_y=pose.y,
                robot_yaw_deg=pose.yaw_deg,
                started_at=att_start,
                finished_at=utc_now_iso(),
                error_code=",".join(err_codes),
                error_message=f"Не прочитано приборов: {len(bad_readings)}",
            )

        assert last_analysis is not None
        # Fetch simulation truth ONLY for backend evaluation (never passed to cv/)
        truth_map: dict[str, dict[str, Any]] = {}
        if isinstance(self.adapter, MockGo2Adapter):
            truth_map = self.adapter.get_station_truth(station_id)

        measured_at = utc_now_iso()
        for r in last_analysis.get("readings", []):
            inst_id = r["instrument_id"]
            t_info = truth_map.get(inst_id, {})
            truth_val = t_info.get("value")
            rec_val = r.get("value")
            read_status = r.get("read_status", "unreadable")
            thresh_status = r.get("threshold_status", "unreadable")
            err = r.get("error")

            # Enforce Quality Gate invariant at persistence boundary too
            if read_status != "ok":
                rec_val = None
                thresh_status = "unreadable"
                self._has_warnings = True
                ev_code = (
                    "INSTRUMENT_NOT_FOUND"
                    if read_status == "not_found" or err == "instrument_missing"
                    else ("CV_GLARE" if err == "glare" else "INSTRUMENT_UNREADABLE")
                )
                self._persist_event(
                    mission_id=mission_id,
                    station_id=station_id,
                    category="cv",
                    severity="warning",
                    code=ev_code,
                    message=f"Прибор {inst_id}: не прочитано ({err or read_status}) после {last_attempt_no} попыток",
                    payload={"instrument_id": inst_id, "error": err, "attempt_no": last_attempt_no},
                )
            elif thresh_status in ("warning", "alarm"):
                self._has_warnings = True
                self._persist_event(
                    mission_id=mission_id,
                    station_id=station_id,
                    category="threshold",
                    severity="critical" if thresh_status == "alarm" else "warning",
                    code="THRESHOLD_ALARM" if thresh_status == "alarm" else "THRESHOLD_WARNING",
                    message=(
                        f"{'АВАРИЯ' if thresh_status == 'alarm' else 'ПРЕДУПРЕЖДЕНИЕ'} {inst_id}: "
                        f"{rec_val} {r['unit']} (выход за порог)"
                    ),
                    payload={
                        "instrument_id": inst_id,
                        "value": rec_val,
                        "unit": r["unit"],
                        "threshold_status": thresh_status,
                    },
                )

            client_event_id = f"m{mission_id}-{station_id}-{inst_id}-a{last_attempt_no}"
            meas_payload = {
                "client_event_id": client_event_id,
                "mission_id": mission_id,
                "route_id": route_id,
                "waypoint_id": wp.get("id"),
                "station_id": station_id,
                "instrument_id": inst_id,
                "instrument_type": r["instrument_type"],
                "recognized_value": rec_val,
                "truth_value": truth_val,
                "unit": r["unit"],
                "measured_at": measured_at,
                "robot_x": round(pose.x, 3),
                "robot_y": round(pose.y, 3),
                "robot_yaw_deg": round(pose.yaw_deg, 2),
                "confidence": float(r.get("confidence", 0.0)),
                "read_status": read_status,
                "threshold_status": thresh_status,
                "bbox": r.get("bbox"),
                "image_id": last_img_id,
                "raw_image_url": last_raw_url,
                "annotated_image_url": last_ann_url,
                "attempt_no": last_attempt_no,
                "error_text": err,
            }
            self._persist_measurement(mission_id, meas_payload)

        with self._lock:
            self._last_station_analysis = {
                "station_id": station_id,
                "captured_at": measured_at,
                "raw_image_url": last_raw_url,
                "annotated_image_url": last_ann_url,
                "readings": last_analysis.get("readings", []),
            }

    def _perform_charging_cycle(
        self,
        mission_id: int,
        settings: dict[str, Any],
        *,
        resume_after: bool = True,
    ) -> bool:
        resume_pct = float(settings.get("battery_resume_pct", 85.0))
        with self._lock:
            self._return_to_charge_requested = False
            self._current_step = "returning_to_charge"
            if self._fsm and self._fsm.state != MissionState.RETURNING_TO_CHARGE.value:
                if self._fsm.can_transition(MissionState.RETURNING_TO_CHARGE):
                    self._transition_unlocked(MissionState.RETURNING_TO_CHARGE, "low_battery_return")

        bat_now = self.adapter.get_telemetry().battery_pct
        self._persist_event(
            mission_id=mission_id,
            category="battery",
            severity="warning",
            code="BATTERY_LOW_RETURN",
            message=f"Низкий заряд ({bat_now:.1f}%): возврат на зарядную станцию [-12.0, -8.3]",
            payload={"battery_pct": bat_now},
        )

        nav = self.adapter.navigate_to(
            DOCK_XY[0], DOCK_XY[1], 90.0, cancel_check=self._make_cancel_check(), is_dock_return=True
        )
        if nav.status == "cancelled" or self._is_cancelled_or_terminal():
            return False
        if nav.status == "estop":
            with self._lock:
                if self._fsm and self._fsm.can_transition(MissionState.INTERVENTION_REQUIRED):
                    self._transition_unlocked(MissionState.INTERVENTION_REQUIRED, "estop_during_return")
            return True

        with self._lock:
            self._current_step = "charging"
            if self._fsm and self._fsm.can_transition(MissionState.CHARGING):
                self._transition_unlocked(MissionState.CHARGING, "docked_for_charge")

        charged = self.adapter.dock_and_charge(
            target_pct=resume_pct,
            cancel_check=lambda: self._cancel_requested or self.adapter.get_telemetry().estop_active,
        )
        if not charged or self._is_cancelled_or_terminal():
            return False

        if resume_after:
            with self._lock:
                self._current_step = "resuming_unfinished"
                if self._fsm and self._fsm.can_transition(MissionState.RESUMING_UNFINISHED):
                    self._transition_unlocked(MissionState.RESUMING_UNFINISHED, "battery_charged")
            self._persist_event(
                mission_id=mission_id,
                category="battery",
                severity="info",
                code="BATTERY_CHARGED_RESUMING",
                message=f"Заряд восстановлен до {self.adapter.get_telemetry().battery_pct:.0f}% — продолжение с первой непройденной точки",
                payload={"battery_pct": self.adapter.get_telemetry().battery_pct},
            )
            with self._lock:
                if self._fsm and self._fsm.can_transition(MissionState.RUNNING):
                    self._transition_unlocked(MissionState.RUNNING, "resumed_after_charge")
                self._current_step = "navigating"
        return True

    def _handle_localization_lost(
        self,
        mission_id: int,
        station_id: str,
        settings: dict[str, Any],
    ) -> bool:
        max_loc_retries = int(settings.get("max_localization_retries", 3))
        self.adapter.stop()
        self._stops_count += 1
        self._has_warnings = True
        self._persist_event(
            mission_id=mission_id,
            station_id=station_id,
            category="navigation",
            severity="critical",
            code="LOCALIZATION_LOST",
            message=f"Потеря локализации у станции {station_id}! Запуск {max_loc_retries} попыток восстановления.",
        )

        _, recover_on = self.faults.get_localization_fault()
        t_scale = getattr(self.adapter, "time_scale", 1.0)
        for attempt in range(1, max_loc_retries + 1):
            if self._is_cancelled_or_terminal():
                return False
            self._persist_event(
                mission_id=mission_id,
                station_id=station_id,
                category="navigation",
                severity="warning",
                code="LOCALIZATION_RECOVERY_ATTEMPT",
                message=f"Попытка восстановления локализации {attempt}/{max_loc_retries}",
                payload={"attempt": attempt, "max_attempts": max_loc_retries},
            )
            if t_scale > 0:
                time.sleep(0.25 * t_scale)
            if recover_on is not None and attempt >= recover_on:
                self.faults.set_localization_lost(False)
                self.adapter.inject_fault("localization_restore")
                self._persist_event(
                    mission_id=mission_id,
                    station_id=station_id,
                    category="navigation",
                    severity="info",
                    code="LOCALIZATION_RECOVERED",
                    message=f"Локализация восстановлена на попытке {attempt}/{max_loc_retries}",
                )
                return True

        # Escalate to intervention_required after max_localization_retries failures
        with self._lock:
            self._interventions_count += 1
            if self._fsm and self._fsm.can_transition(MissionState.INTERVENTION_REQUIRED):
                self._transition_unlocked(MissionState.INTERVENTION_REQUIRED, "localization_retries_exhausted")
            self._current_step = "intervention_required"
        self._persist_event(
            mission_id=mission_id,
            station_id=station_id,
            category="navigation",
            severity="critical",
            code="INTERVENTION_REQUIRED",
            message=f"Локализация не восстановлена после {max_loc_retries} попыток — требуется вмешательство оператора",
        )
        return False

    def _handle_adapter_obstacle_event(self, kind: str, info: dict[str, Any]) -> None:
        with self._lock:
            mid = self._active_mission_id
            cur_st = self._current_station_id
            if kind == "stopped":
                self._stops_count += 1
                if self._fsm and self._fsm.state == MissionState.RUNNING.value:
                    self._transition_unlocked(MissionState.WAITING_FOR_CLEAR_PATH, "dynamic_obstacle")
                self._current_step = "waiting_for_clear_path"
            elif kind in ("cleared", "rerouted"):
                if self._fsm and self._fsm.state == MissionState.WAITING_FOR_CLEAR_PATH.value:
                    self._transition_unlocked(MissionState.RUNNING, f"obstacle_{kind}")
                self._current_step = "navigating"

        if kind == "stopped":
            self._persist_event(
                mission_id=mid,
                station_id=cur_st,
                category="obstacle",
                severity="warning",
                code="DYNAMIC_OBSTACLE_STOP",
                message=(
                    f"Динамическое препятствие на дистанции {info.get('distance_m', 1.0):.2f} м (≥ 1.0 м). "
                    f"Полная остановка, ожидание до {info.get('wait_limit_s', 10.0):.0f} с."
                ),
                payload=info,
            )
        elif kind == "cleared":
            self._persist_event(
                mission_id=mid,
                station_id=cur_st,
                category="obstacle",
                severity="info",
                code="DYNAMIC_OBSTACLE_CLEARED",
                message=f"Путь освободился через {info.get('wait_elapsed_s', 0.0):.1f} с — продолжение движения",
                payload=info,
            )
        elif kind == "rerouted":
            self._persist_event(
                mission_id=mid,
                station_id=cur_st,
                category="obstacle",
                severity="warning",
                code="DYNAMIC_OBSTACLE_REROUTED",
                message=(
                    f"Ожидание {info.get('wait_elapsed_s', 10.0):.1f} с истекло — "
                    "перепланирование маршрута через южный обходной коридор (bypass)"
                ),
                payload=info,
            )

    # --- Persistence with Comms Drop & DB Write Failure Outbox Resilience ---
    def _persist_measurement(self, mission_id: int, payload: dict[str, Any]) -> None:
        if not self.faults.ui_link_up:
            self.outbox.enqueue_measurement(payload)
            return

        # Up to 3 exponential retries on DB write failure (TZ §12.7)
        t_scale = getattr(self.adapter, "time_scale", 1.0)
        for attempt in range(3):
            try:
                self.db.record_measurement(payload)
                return
            except DatabaseWriteError as exc:
                if attempt < 2 and t_scale > 0:
                    time.sleep(0.05 * (2 ** attempt) * t_scale)
                else:
                    self._has_warnings = True
                    self.outbox.enqueue_measurement(payload)
                    self._record_event_safe(
                        mission_id=mission_id,
                        station_id=payload.get("station_id"),
                        category="database",
                        severity="error",
                        code="DB_WRITE_FAILED",
                        message=f"Ошибка записи измерения {payload.get('instrument_id')} в БД — сохранено в локальный Outbox",
                        payload={"error": str(exc), "client_event_id": payload.get("client_event_id")},
                        bypass_fault=True,
                    )

    def _persist_event(
        self,
        *,
        category: str,
        severity: str,
        code: str,
        message: str,
        mission_id: int | None = None,
        station_id: str | None = None,
        payload: dict[str, Any] | None = None,
        actor: str = "system",
    ) -> None:
        cid = f"evt-{uuid.uuid4().hex}"
        ts = utc_now_iso()
        evt_payload = {
            "client_event_id": cid,
            "mission_id": mission_id,
            "station_id": station_id,
            "category": category,
            "severity": severity,
            "code": code,
            "message": message,
            "payload": payload or {},
            "actor": actor,
            "created_at": ts,
        }
        if not self.faults.ui_link_up:
            self.outbox.enqueue_event(evt_payload)
            return
        try:
            self.db.record_event(
                category=category,
                severity=severity,
                code=code,
                message=message,
                mission_id=mission_id,
                station_id=station_id,
                payload=payload,
                actor=actor,
                client_event_id=cid,
                created_at=ts,
            )
        except DatabaseWriteError:
            self._has_warnings = True
            self.outbox.enqueue_event(evt_payload)

    def _record_event_safe(
        self,
        *,
        category: str,
        severity: str,
        code: str,
        message: str,
        mission_id: int | None = None,
        station_id: str | None = None,
        payload: dict[str, Any] | None = None,
        actor: str = "system",
        bypass_fault: bool = True,
    ) -> None:
        try:
            self.db.record_event(
                category=category,
                severity=severity,
                code=code,
                message=message,
                mission_id=mission_id,
                station_id=station_id,
                payload=payload,
                actor=actor,
                bypass_fault=bypass_fault,
            )
        except Exception:
            pass

    def _try_flush_outbox(self, mission_id: int) -> None:
        if self.outbox.pending_count() == 0:
            return
        if not self.faults.ui_link_up:
            return
        res = self.outbox.flush(self.db, ui_link_up=True, max_retries_per_item=2)
        if res["flushed"] > 0:
            self._record_event_safe(
                mission_id=mission_id,
                category="comms",
                severity="info",
                code="COMMS_RESTORED",
                message=f"Связь/БД восстановлены: дослано {res['flushed']} записей из Outbox (осталось {res['remaining']})",
                payload=res,
                bypass_fault=True,
            )

    def flush_outbox_now(self) -> dict[str, int]:
        return self.outbox.flush(self.db, ui_link_up=self.faults.ui_link_up)

    # --- Internal Synchronization Helpers ---
    def _make_cancel_check(self) -> Callable[[], str | None]:
        def _check() -> str | None:
            if self._cancel_requested:
                return "cancelled"
            if self._pause_requested:
                return "paused"
            if self._return_to_charge_requested:
                return "low_battery"
            return None

        return _check

    def _wait_if_paused_or_intervention(self, mission_id: int) -> bool:
        waited = False
        while True:
            with self._lock:
                if self._fsm is None or self._fsm.is_terminal or self._cancel_requested:
                    return waited
                if self._fsm.state not in (
                    MissionState.PAUSED.value,
                    MissionState.INTERVENTION_REQUIRED.value,
                ):
                    return waited
                self._control_event.clear()
            waited = True
            self._control_event.wait(timeout=0.1)

    def _consume_intervention_action(self) -> str | None:
        with self._lock:
            act = self._intervention_action
            self._intervention_action = None
            return act

    def _is_cancelled_or_terminal(self) -> bool:
        with self._lock:
            return self._cancel_requested or self._fsm is None or self._fsm.is_terminal

    def _ensure_active_mission(self, mission_id: int) -> None:
        if self._active_mission_id != mission_id or self._fsm is None:
            mission = self.db.get_mission(mission_id)
            if mission is None:
                raise KeyError(f"Mission {mission_id} not found")
            raise RuntimeError(f"Mission #{mission_id} is not the active running mission")

    def _transition_unlocked(self, target: MissionState, reason: str) -> None:
        assert self._fsm is not None
        self._fsm.transition(target, reason)
        if self._active_mission_id is not None:
            self.db.update_mission(self._active_mission_id, status=self._fsm.state)

    def _fail_mission(self, mission_id: int, code: str, message: str) -> None:
        m_row = self.db.get_mission(mission_id)
        sim_mode = self.resolve_mission_sim_mode(m_row) if m_row else self._mission_sim_modes.get(mission_id, "realistic")
        m_seed = int(m_row["seed"]) if m_row and m_row.get("seed") is not None else self._active_seed
        with self._lock:
            if self._fsm and not self._fsm.is_terminal and self._fsm.can_transition(
                MissionState.COMPLETED_WITH_ERROR
            ):
                self._transition_unlocked(MissionState.COMPLETED_WITH_ERROR, code)
            self._current_step = "error"
        self.db.update_mission(
            mission_id,
            status=MissionState.COMPLETED_WITH_ERROR.value,
            finished_at=utc_now_iso(),
            summary={
                "error_code": code,
                "error_message": message,
                "sim_mode": sim_mode,
                "seed": m_seed,
            },
        )
        self._record_event_safe(
            mission_id=mission_id,
            category="mission",
            severity="critical",
            code=code,
            message=f"Миссия #{mission_id} завершена с ошибкой: {message}",
            bypass_fault=True,
        )

    def _build_mission_summary(
        self,
        mission_id: int,
        completed: list[str],
        skipped: list[str],
        unreachable: list[str],
    ) -> dict[str, Any]:
        meas = self.db.get_mission_measurements(mission_id)
        counts = {"normal": 0, "warning": 0, "alarm": 0, "unreadable": 0}
        for m in meas:
            st = m.get("threshold_status", "unreadable")
            counts[st] = counts.get(st, 0) + 1
        m_row = self.db.get_mission(mission_id)
        sim_mode = self.resolve_mission_sim_mode(m_row) if m_row else self._mission_sim_modes.get(mission_id, "realistic")
        m_seed = int(m_row["seed"]) if m_row and m_row.get("seed") is not None else self._active_seed
        return {
            "completed_count": len(completed),
            "skipped_count": len(skipped),
            "unreachable_count": len(unreachable),
            "stops_count": self._stops_count,
            "reroutes_count": self._reroutes_count,
            "interventions_count": self._interventions_count,
            "measurements_total": len(meas),
            "status_counts": counts,
            "outbox_pending": self.outbox.pending_count(),
            "sim_mode": sim_mode,
            "seed": m_seed,
        }
