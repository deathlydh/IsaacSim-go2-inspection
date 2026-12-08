"""Held-out >=300-frame realistic CV V3 benchmark & report generator.

Strictly test/evaluation-only: never imported by runtime cv/ modules.
Self-contained OpenCV/Pillow benchmark renderer with zero external simulator dependencies.

Usage:
    python -m cv.eval_v3 --output-dir reports/cv_v3_eval --seed 2026
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .annotator import _load_font, save_annotated_frame
from .digital_reader import DIGIT_TO_SEGMENTS
from .pipeline import analyze_station_frame
from .station_spec import (
    APRILTAG_DICT_ID,
    PANEL_HEIGHT_PX,
    PANEL_WIDTH_PX,
    STATION_ORDER,
    STATION_TO_TAG_ID,
    STATION_ZONES,
    TAG_CORNERS_CANONICAL,
    evaluate_threshold,
    get_station_instruments,
    um_vm_to_px,
)

_APRILTAG_DICT = cv2.aruco.getPredefinedDictionary(APRILTAG_DICT_ID)


def _draw_7seg_digit(
    img: np.ndarray,
    x: int,
    y: int,
    w: int,
    h: int,
    segs: tuple[int, ...],
    on_color: tuple[int, int, int],
    off_color: tuple[int, int, int],
    thickness_ratio: float = 0.16,
    chamfer: bool = True,
    gap_px: int = 2,
) -> None:
    """Draw a realistic 7-segment digit (off ghost segments + bright active polygons)."""
    t = max(3, int(round(w * thickness_ratio)))
    g = max(1, gap_px)
    mid_y = y + h // 2
    half_t = t // 2

    def h_poly(xa: int, xb: int, ya: int, yb: int) -> np.ndarray:
        if not chamfer or (xb - xa) < t * 2:
            return np.array([[xa, ya], [xb, ya], [xb, yb], [xa, yb]], dtype=np.int32)
        c = max(1, (yb - ya) // 2)
        ym = (ya + yb) // 2
        return np.array(
            [[xa + c, ya], [xb - c, ya], [xb, ym], [xb - c, yb], [xa + c, yb], [xa, ym]],
            dtype=np.int32,
        )

    def v_poly(xa: int, xb: int, ya: int, yb: int) -> np.ndarray:
        if not chamfer or (yb - ya) < t * 2:
            return np.array([[xa, ya], [xb, ya], [xb, yb], [xa, yb]], dtype=np.int32)
        c = max(1, (xb - xa) // 2)
        xm = (xa + xb) // 2
        return np.array(
            [[xm, ya], [xb, ya + c], [xb, yb - c], [xm, yb], [xa, yb - c], [xa, ya + c]],
            dtype=np.int32,
        )

    polys = [
        h_poly(x + t // 2 + g, x + w - t // 2 - g, y, y + t),                          # a
        v_poly(x + w - t, x + w, y + t // 2 + g, mid_y - g),                           # b
        v_poly(x + w - t, x + w, mid_y + g, y + h - t // 2 - g),                       # c
        h_poly(x + t // 2 + g, x + w - t // 2 - g, y + h - t, y + h),                  # d
        v_poly(x, x + t, mid_y + g, y + h - t // 2 - g),                               # e
        v_poly(x, x + t, y + t // 2 + g, mid_y - g),                                   # f
        h_poly(x + t // 2 + g, x + w - t // 2 - g, mid_y - half_t, mid_y + half_t + (t % 2)),  # g
    ]
    for is_on, poly in zip(segs, polys):
        cv2.fillConvexPoly(img, poly, on_color if is_on else off_color, lineType=cv2.LINE_AA)


def _draw_analog_temp(
    panel: np.ndarray,
    cx: int,
    cy: int,
    value_c: float,
    defect: str | None,
    rng: np.random.Generator,
) -> None:
    """Render realistic WIKA/Ashcroft analog temperature gauge at (cx, cy)."""
    if defect == "missing":
        # Mounting screw holes & center cable port on bare backboard
        for dx, dy in ((-110, -110), (110, -110), (110, 110), (-110, 110)):
            cv2.circle(panel, (cx + dx, cy + dy), 7, (28, 32, 38), -1, cv2.LINE_AA)
            cv2.circle(panel, (cx + dx, cy + dy), 9, (118, 124, 132), 1, cv2.LINE_AA)
        cv2.circle(panel, (cx, cy), 14, (24, 28, 34), -1, cv2.LINE_AA)
        return

    # Brass bottom stem
    cv2.rectangle(panel, (cx - 18, cy + 165), (cx + 18, cy + 204), (176, 146, 72), -1)
    cv2.rectangle(panel, (cx - 24, cy + 178), (cx + 24, cy + 194), (195, 165, 86), -1)

    # Brushed steel beveled circular bezel (R_outer = 176, R_dial = 145)
    cv2.circle(panel, (cx, cy), 176, (72, 78, 86), -1, cv2.LINE_AA)
    cv2.circle(panel, (cx, cy), 172, (152, 160, 168), -1, cv2.LINE_AA)
    cv2.circle(panel, (cx, cy), 160, (118, 126, 134), -1, cv2.LINE_AA)
    cv2.circle(panel, (cx, cy), 150, (48, 52, 58), -1, cv2.LINE_AA)

    # 4 bezel screws
    for ang_d in (45, 135, 225, 315):
        a = math.radians(ang_d)
        sx, sy = int(round(cx + 162 * math.cos(a))), int(round(cy - 162 * math.sin(a)))
        cv2.circle(panel, (sx, sy), 6, (68, 74, 82), -1, cv2.LINE_AA)
        cv2.line(panel, (sx - 4, sy - 2), (sx + 4, sy + 2), (35, 38, 42), 1, cv2.LINE_AA)

    # White matte dial face (#F2F4F0)
    cv2.circle(panel, (cx, cy), 145, (242, 244, 240), -1, cv2.LINE_AA)

    if defect == "display_defect":
        # Broken / missing needle or dark shattered dial defect
        if rng.random() < 0.5:
            # Shattered dark stain + no needle
            cv2.circle(panel, (cx, cy), 144, (45, 48, 52), -1, cv2.LINE_AA)
            cv2.line(panel, (cx - 100, cy - 80), (cx + 95, cy + 70), (200, 205, 210), 2, cv2.LINE_AA)
            cv2.line(panel, (cx - 60, cy + 95), (cx + 85, cy - 75), (180, 185, 190), 2, cv2.LINE_AA)
            return
        # Otherwise draw dial ticks normally but OMIT the red needle!

    # Colored outer arc: green 0..65, amber 65..80, red 80..120 (225 deg start, 270 deg CW)
    def val_to_math_deg(v: float) -> float:
        return 225.0 - 270.0 * (v / 120.0)

    def draw_arc(v0: float, v1: float, color: tuple[int, int, int], r_arc: int = 131, thick: int = 9) -> None:
        pts = []
        for v in np.linspace(v0, v1, 48):
            a = math.radians(val_to_math_deg(float(v)))
            pts.append([int(round(cx + r_arc * math.cos(a))), int(round(cy - r_arc * math.sin(a)))])
        cv2.polylines(panel, [np.array(pts, dtype=np.int32)], False, color, thick, cv2.LINE_AA)

    draw_arc(0.0, 65.0, (28, 168, 96))
    draw_arc(65.0, 80.0, (238, 160, 22))
    draw_arc(80.0, 120.0, (217, 42, 36))

    # Major & minor tick marks
    for v in range(0, 121, 5):
        a = math.radians(val_to_math_deg(float(v)))
        is_major = (v % 20 == 0)
        r_in = 109 if is_major else (116 if v % 10 == 0 else 120)
        r_out = 127
        p0 = (int(round(cx + r_in * math.cos(a))), int(round(cy - r_in * math.sin(a))))
        p1 = (int(round(cx + r_out * math.cos(a))), int(round(cy - r_out * math.sin(a))))
        cv2.line(panel, p0, p1, (32, 36, 42), 3 if is_major else 1, cv2.LINE_AA)

    # Dial numeric labels + TEMP °C via Pillow
    pil_patch = Image.fromarray(panel[cy - 145 : cy + 145, cx - 145 : cx + 145], mode="RGB")
    draw = ImageDraw.Draw(pil_patch)
    f_num = _load_font(19, bold=True)
    f_lbl = _load_font(17, bold=True)
    for v in range(0, 121, 20):
        a = math.radians(val_to_math_deg(float(v)))
        lx = 145 + 89 * math.cos(a)
        ly = 145 - 89 * math.sin(a)
        txt = str(v)
        tb = draw.textbbox((0, 0), txt, font=f_num)
        draw.text((lx - (tb[2] - tb[0]) / 2, ly - (tb[3] - tb[1]) / 2 - 2), txt, font=f_num, fill=(30, 34, 40))
    lbl_txt = "TEMP °C"
    tb = draw.textbbox((0, 0), lbl_txt, font=f_lbl)
    draw.text((145 - (tb[2] - tb[0]) / 2, 145 + 52), lbl_txt, font=f_lbl, fill=(55, 62, 72))
    panel[cy - 145 : cy + 145, cx - 145 : cx + 145] = np.asarray(pil_patch, dtype=np.uint8)

    # Vivid red tapered needle (#D91E18) + counterweight tail (unless display_defect removed it)
    if defect != "display_defect":
        ang = math.radians(val_to_math_deg(value_c))
        cos_a, sin_a = math.cos(ang), math.sin(ang)
        px_u, py_u = -sin_a, -cos_a  # perpendicular unit vector in image coords
        tip = (cx + 118.0 * cos_a, cy - 118.0 * sin_a)
        tail = (cx - 28.0 * cos_a, cy + 28.0 * sin_a)
        needle_poly = np.array(
            [
                [tip[0] + 1.5 * px_u, tip[1] + 1.5 * py_u],
                [tip[0] - 1.5 * px_u, tip[1] - 1.5 * py_u],
                [tail[0] - 5.5 * px_u, tail[1] - 5.5 * py_u],
                [tail[0] + 5.5 * px_u, tail[1] + 5.5 * py_u],
            ],
            dtype=np.int32,
        )
        cv2.fillConvexPoly(panel, needle_poly, (217, 30, 24), lineType=cv2.LINE_AA)

    # Dark central pivot cap (r = 14)
    cv2.circle(panel, (cx, cy), 14, (34, 38, 44), -1, cv2.LINE_AA)
    cv2.circle(panel, (cx, cy), 6, (78, 84, 92), -1, cv2.LINE_AA)

    # Subtle healthy glass reflection arc (must NOT trigger false glare!)
    sub_overlay = panel[cy - 145 : cy + 145, cx - 145 : cx + 145].copy()
    cv2.ellipse(sub_overlay, (105, 80), (65, 22), -28, 0, 360, (250, 252, 250), -1, cv2.LINE_AA)
    panel[cy - 145 : cy + 145, cx - 145 : cx + 145] = cv2.addWeighted(
        panel[cy - 145 : cy + 145, cx - 145 : cx + 145], 0.93, sub_overlay, 0.07, 0
    )


def _draw_digital_instrument(
    panel: np.ndarray,
    spec_suffix: str,
    hx: int,
    hy: int,
    hw: int,
    hh: int,
    sx: int,
    sy: int,
    sw: int,
    sh: int,
    value: float,
    defect: str | None,
    rng: np.random.Generator,
) -> None:
    """Render realistic Gas (G), Humidity (H), or CO2 (C) digital 7-segment instrument."""
    if defect == "missing":
        for dx, dy in ((35, 35), (hw - 35, 35), (hw - 35, hh - 35), (35, hh - 35)):
            cv2.circle(panel, (hx + dx, hy + dy), 7, (28, 32, 38), -1, cv2.LINE_AA)
        cv2.circle(panel, (hx + hw // 2, hy + hh // 2), 14, (24, 28, 34), -1, cv2.LINE_AA)
        return

    # Housing appearance per instrument type
    if spec_suffix == "G":
        body_col = (232, 168, 23)     # #E8A817 industrial yellow
        bevel_col = (196, 138, 16)
        screen_bg = (11, 19, 22)      # #0B1316
        ghost_col = (22, 36, 40)      # #162428
        header_txt, unit_txt = "CH4 GAS", "% LEL"
        if value <= 10.0:
            digit_col = (52, 245, 136)   # #34F588
        elif value <= 20.0:
            digit_col = (255, 190, 46)   # #FFBE2E
        else:
            digit_col = (255, 59, 48)    # #FF3B30
    elif spec_suffix == "H":
        body_col = (38, 92, 102)      # #265C66 grey-teal IP65
        bevel_col = (28, 68, 76)
        screen_bg = (12, 23, 26)      # #0C171A
        ghost_col = (22, 38, 42)
        digit_col = (102, 240, 255)   # #66F0FF
        header_txt, unit_txt = "HUMIDITY", "% RH"
    else:  # C
        body_col = (42, 51, 60)       # #2A333C dark anodized
        bevel_col = (28, 35, 42)
        screen_bg = (11, 16, 24)      # #0B1018
        ghost_col = (20, 28, 38)
        digit_col = (240, 247, 255)   # #F0F7FF
        header_txt, unit_txt = "CO2 NDIR", "ppm"

    # Outer housing + bevel
    cv2.rectangle(panel, (hx, hy), (hx + hw, hy + hh), bevel_col, -1)
    cv2.rectangle(panel, (hx + 6, hy + 6), (hx + hw - 6, hy + hh - 6), body_col, -1)
    cv2.rectangle(panel, (hx, hy), (hx + hw, hy + hh), (25, 30, 36), 2)

    # Corner screws & industrial accents
    for dx, dy in ((18, 18), (hw - 18, 18), (hw - 18, hh - 18), (18, hh - 18)):
        cv2.circle(panel, (hx + dx, hy + dy), 5, (72, 78, 86), -1, cv2.LINE_AA)
    if spec_suffix == "G":
        # Bottom sensor grille + 3 status LEDs
        cv2.rectangle(panel, (hx + hw // 2 - 42, hy + hh - 62), (hx + hw // 2 + 42, hy + hh - 12), (48, 52, 58), -1)
        for idx, led_c in enumerate(((40, 210, 100), (240, 185, 35), (230, 55, 45))):
            cv2.circle(panel, (hx + 52 + idx * 24, hy + hh - 36), 6, led_c, -1, cv2.LINE_AA)
    elif spec_suffix == "H":
        # Bottom external metal probe
        cv2.rectangle(panel, (hx + hw // 2 - 14, hy + hh - 4), (hx + hw // 2 + 14, hy + hh + 34), (145, 152, 160), -1)
    else:
        # Bottom 3-color LED status bar
        bar_y = hy + hh - 40
        cv2.rectangle(panel, (hx + 45, bar_y), (hx + 125, bar_y + 10), (35, 200, 110), -1)
        cv2.rectangle(panel, (hx + 130, bar_y), (hx + 210, bar_y + 10), (235, 175, 35), -1)
        cv2.rectangle(panel, (hx + 215, bar_y), (hx + 295, bar_y + 10), (225, 55, 45), -1)

    # Dark screen bezel & background
    cv2.rectangle(panel, (sx - 6, sy - 6), (sx + sw + 6, sy + sh + 6), (24, 28, 34), -1)
    cv2.rectangle(panel, (sx, sy), (sx + sw, sy + sh), screen_bg, -1)

    # Slight style variation across test renders (cross-renderer generalization!)
    thick_ratio = float(rng.uniform(0.145, 0.185))
    chamfer = bool(rng.random() < 0.7)
    gap_px = int(rng.choice([1, 2]))

    if defect == "display_defect":
        subtype = int(rng.integers(0, 4))
        if subtype == 0:
            # Dead / blank screen (only faint ghost segments, no active illumination)
            pass
        elif subtype == 1:
            # Corrupted invalid 7-segment bitmask on one digit (e.g. broken segments)
            invalid_masks = [
                (0, 1, 1, 1, 1, 1, 1),  # 8 missing top 'a'
                (1, 1, 1, 0, 1, 1, 1),  # 8 missing bottom 'd' -> looks like A
                (1, 0, 0, 1, 1, 1, 1),  # E
                (1, 0, 0, 0, 1, 1, 1),  # F
                (0, 0, 1, 0, 1, 0, 1),  # broken fragments
            ]
            bad_mask = invalid_masks[int(rng.integers(0, len(invalid_masks)))]
            n_slots = 3 if spec_suffix in ("G", "H") else 4
            dh = int(round(sh * 0.56))
            dw = int(round(dh * 0.55))
            pitch = dw + max(10, int(round(dw * 0.28)))
            total_w = n_slots * dw + (n_slots - 1) * (pitch - dw)
            x_start = sx + (sw - total_w) // 2
            y_d = sy + int(round(sh * 0.18))
            for i in range(n_slots):
                segs = bad_mask if i == 1 else DIGIT_TO_SEGMENTS[int(rng.integers(0, 10))]
                _draw_7seg_digit(panel, x_start + i * pitch, y_d, dw, dh, segs, digit_col, ghost_col, thick_ratio, chamfer, gap_px)
            if spec_suffix in ("G", "H"):
                dot_x = x_start + (n_slots - 2) * pitch + dw + (pitch - dw) // 2
                cv2.circle(panel, (dot_x, y_d + dh - 5), 4, digit_col, -1, cv2.LINE_AA)
        elif subtype == 2:
            # Horizontal corrupted scanline blocks / snow
            for row_i in range(sy + 18, sy + sh - 18, 12):
                cv2.rectangle(panel, (sx + 18, row_i), (sx + sw - 18, row_i + 5), digit_col, -1)
        else:
            # Solid stuck block artifact over digit interior
            dh = int(round(sh * 0.56))
            dw = int(round(dh * 0.55))
            y_d = sy + int(round(sh * 0.18))
            cv2.rectangle(panel, (sx + 38, y_d + 4), (sx + sw - 38, y_d + dh - 4), digit_col, -1)
        return

    # Format display string strictly per Contract 1 §3
    if spec_suffix == "G":
        text_digits = f"{value:04.1f}"  # e.g. "02.4", "28.5"
    elif spec_suffix == "H":
        text_digits = f"{value:04.1f}" if value < 100.0 else "100.0"
    else:
        text_digits = f"{int(round(value)):>4d}"  # e.g. " 510", "1480"

    # Compute digit layout strictly inside y in [0.16, 0.78], x in [0.08, 0.88]
    chars = [ch for ch in text_digits if ch != "."]
    has_dot = "." in text_digits
    n_slots = len(chars)
    dh = int(round(sh * 0.56))  # ~73-75 px on 130-135 px screen
    dw = int(round(dh * 0.55))  # ~40-41 px
    dot_extra = 12 if has_dot else 0
    gap = max(8, min(14, (int(round(sw * 0.82)) - n_slots * dw - dot_extra) // max(n_slots - 1, 1)))
    total_w = n_slots * dw + (n_slots - 1) * gap + dot_extra
    x_cur = sx + max(14, (sw - total_w) // 2)
    y_d = sy + int(round(sh * 0.18))

    for i, ch in enumerate(chars):
        if ch == " ":
            # Faint unlit ghost '8' slot on right-aligned CO2
            _draw_7seg_digit(panel, x_cur, y_d, dw, dh, (0, 0, 0, 0, 0, 0, 0), digit_col, ghost_col, thick_ratio, chamfer, gap_px)
        else:
            segs = DIGIT_TO_SEGMENTS[int(ch)]
            _draw_7seg_digit(panel, x_cur, y_d, dw, dh, segs, digit_col, ghost_col, thick_ratio, chamfer, gap_px)
        x_cur += dw
        if has_dot and i == n_slots - 2:
            dot_cx = x_cur + (gap + dot_extra) // 2
            dot_cy = y_d + dh - max(4, int(round(dw * 0.10)))
            cv2.circle(panel, (dot_cx, dot_cy), max(4, int(round(dw * 0.11))), digit_col, -1, cv2.LINE_AA)
            x_cur += gap + dot_extra
        else:
            x_cur += gap

    # Top header & bottom unit + compact bargraph
    pil_scr = Image.fromarray(panel[sy : sy + sh, sx : sx + sw], mode="RGB")
    draw = ImageDraw.Draw(pil_scr)
    f_hdr = _load_font(12, bold=True)
    draw.text((10, 3), header_txt, font=f_hdr, fill=(145, 168, 178))
    draw.text((sw - 58, sh - 18), unit_txt, font=f_hdr, fill=(170, 195, 205))
    # Compact bargraph bottom-left
    bar_w = int(round((sw - 84) * np.clip(value / (50.0 if spec_suffix == "G" else 100.0 if spec_suffix == "H" else 2500.0), 0.05, 1.0)))
    draw.rectangle([10, sh - 13, sw - 74, sh - 6], fill=(24, 34, 42))
    draw.rectangle([10, sh - 13, 10 + bar_w, sh - 6], fill=digit_col)
    panel[sy : sy + sh, sx : sx + sw] = np.asarray(pil_scr, dtype=np.uint8)


def _apply_instrument_defect_overlay(
    panel: np.ndarray,
    bbox: tuple[int, int, int, int],
    defect: str,
    is_analog: bool,
    rng: np.random.Generator,
) -> None:
    """Apply realistic glare, occlusion, or local blur defect to one instrument."""
    x, y, w, h = bbox
    ph, pw = panel.shape[:2]
    x0, y0 = max(0, x - 12), max(0, y - 12)
    x1, y1 = min(pw, x + w + 12), min(ph, y + h + 12)
    roi = panel[y0:y1, x0:x1]
    rh, rw = roi.shape[:2]
    if rh < 20 or rw < 20:
        return

    if defect == "glare":
        # Strong elliptical specular highlight pushing core to clipped pure white
        yy, xx = np.mgrid[:rh, :rw].astype(np.float32)
        gx = rw * float(rng.uniform(0.35, 0.65))
        gy = rh * float(rng.uniform(0.32, 0.62))
        ang = math.radians(float(rng.uniform(-40.0, 40.0)))
        dx = (xx - gx) * math.cos(ang) + (yy - gy) * math.sin(ang)
        dy = -(xx - gx) * math.sin(ang) + (yy - gy) * math.cos(ang)
        rx = rw * float(rng.uniform(0.32, 0.48))
        ry = rh * float(rng.uniform(0.24, 0.38))
        dist = np.sqrt((dx / rx) ** 2 + (dy / ry) ** 2)
        alpha = np.clip(1.38 - 0.85 * dist, 0.0, 1.0) ** 1.35
        # Ensure strong saturated specular flare covering significant core
        blended = roi.astype(np.float32) * (1.0 - alpha[:, :, None]) + 255.0 * alpha[:, :, None]
        panel[y0:y1, x0:x1] = np.clip(blended, 0, 255).astype(np.uint8)

    elif defect == "occluded":
        # Opaque foreign cover blocking >65% of the instrument
        style = int(rng.integers(0, 3))
        if style == 0:
            # Opaque dark industrial steel flap/plate covering 68-82%
            fx0 = int(rw * float(rng.uniform(0.05, 0.18)))
            fy0 = int(rh * float(rng.uniform(0.06, 0.18)))
            fx1 = int(rw * float(rng.uniform(0.84, 0.96)))
            fy1 = int(rh * float(rng.uniform(0.80, 0.94)))
            cv2.rectangle(roi, (fx0, fy0), (fx1, fy1), (62, 68, 74), -1)
            cv2.rectangle(roi, (fx0, fy0), (fx1, fy1), (36, 40, 46), 3)
        elif style == 1:
            # Hazard caution tape / orange-black maintenance tag across dial/screen
            fx0, fy0 = int(rw * 0.06), int(rh * 0.10)
            fx1, fy1 = int(rw * 0.94), int(rh * 0.88)
            cv2.rectangle(roi, (fx0, fy0), (fx1, fy1), (222, 128, 28), -1)
            for s in range(-rh, rw + rh, 36):
                pts = np.array([[fx0 + s, fy0], [fx0 + s + 18, fy0], [fx0 + s - 40, fy1], [fx0 + s - 58, fy1]], dtype=np.int32)
                cv2.fillConvexPoly(roi, pts, (34, 34, 38))
        else:
            # Matte slate clipboard/cardboard cover
            pts = np.array(
                [
                    [int(rw * 0.08), int(rh * 0.12)],
                    [int(rw * 0.92), int(rh * 0.06)],
                    [int(rw * 0.95), int(rh * 0.88)],
                    [int(rw * 0.10), int(rh * 0.92)],
                ],
                dtype=np.int32,
            )
            cv2.fillConvexPoly(roi, pts, (132, 118, 98), lineType=cv2.LINE_AA)
            cv2.polylines(roi, [pts], True, (86, 74, 60), 3, cv2.LINE_AA)

    elif defect == "blur":
        sigma = float(rng.uniform(8.5, 13.0))
        panel[y0:y1, x0:x1] = cv2.GaussianBlur(roi, (0, 0), sigmaX=sigma, sigmaY=sigma)


_BASE_PANEL_CACHE: dict[str, np.ndarray] = {}


def _get_base_station_panel(station_id: str) -> np.ndarray:
    """Return cached brushed metallic backboard + station/zone plates + AprilTag 36h11."""
    cached = _BASE_PANEL_CACHE.get(station_id)
    if cached is not None:
        return cached.copy()

    rng_base = np.random.default_rng(1000 + STATION_TO_TAG_ID[station_id])
    tag_id = STATION_TO_TAG_ID[station_id]

    panel = np.full((PANEL_HEIGHT_PX, PANEL_WIDTH_PX, 3), (96, 103, 112), dtype=np.uint8)
    row_var = rng_base.normal(0.0, 2.2, (PANEL_HEIGHT_PX, 1, 1))
    grad_y = np.linspace(8.0, -8.0, PANEL_HEIGHT_PX, dtype=np.float32)[:, None, None]
    panel = np.clip(panel.astype(np.float32) + row_var + grad_y, 0, 255).astype(np.uint8)
    cv2.rectangle(panel, (12, 12), (PANEL_WIDTH_PX - 12, PANEL_HEIGHT_PX - 12), (62, 68, 76), 6)
    cv2.rectangle(panel, (24, 96), (PANEL_WIDTH_PX - 24, 112), (76, 82, 90), -1)

    zone_code, _ = STATION_ZONES[station_id]
    zone_en = {"receiving": "RECEIVING", "electrical": "ELECTRICAL", "water": "WATER TREATMENT", "air": "AIR SYSTEMS"}[zone_code]
    lp_cx, lp_cy = um_vm_to_px(-0.45, -0.345)
    rp_cx, rp_cy = um_vm_to_px(+0.45, -0.345)
    cv2.rectangle(panel, (int(lp_cx - 260), int(lp_cy - 60)), (int(lp_cx + 260), int(lp_cy + 60)), (48, 54, 62), -1)
    cv2.rectangle(panel, (int(lp_cx - 254), int(lp_cy - 54)), (int(lp_cx + 254), int(lp_cy + 54)), (178, 184, 192), -1)
    cv2.rectangle(panel, (int(rp_cx - 260), int(rp_cy - 60)), (int(rp_cx + 260), int(rp_cy + 60)), (48, 54, 62), -1)
    cv2.rectangle(panel, (int(rp_cx - 254), int(rp_cy - 54)), (int(rp_cx + 254), int(rp_cy + 54)), (215, 170, 38), -1)

    pil_plates = Image.fromarray(panel[740:910, 100:1580], mode="RGB")
    dp = ImageDraw.Draw(pil_plates)
    f_plate = _load_font(44, bold=True)
    f_zone = _load_font(34, bold=True)
    dp.text((135, 58), f"STATION {station_id}", font=f_plate, fill=(24, 28, 34))
    dp.text((995, 64), zone_en, font=f_zone, fill=(24, 28, 34))
    panel[740:910, 100:1580] = np.asarray(pil_plates, dtype=np.uint8)

    # Centered AprilTag 36h11 (quiet zone 190x190, black square 150x150 at TL=765,750)
    cv2.rectangle(panel, (745, 730), (935, 920), (246, 246, 244), -1)
    tag_img = cv2.aruco.generateImageMarker(_APRILTAG_DICT, tag_id, 150)
    panel[750:900, 765:915] = cv2.cvtColor(tag_img, cv2.COLOR_GRAY2RGB)

    _BASE_PANEL_CACHE[station_id] = panel
    return panel.copy()


def render_benchmark_station_frame(
    station_id: str,
    values: dict[str, float],
    defects: dict[str, str] | None = None,
    lighting: str = "normal",
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    distance_m: float = 1.85,
    noise_std: float = 1.6,
    occlude_tag: bool = False,
    resolution: tuple[int, int] = (1280, 720),
    seed: int = 42,
) -> np.ndarray:
    """Render a realistic 1280x720 RGB station camera frame matching Contract 1."""
    rng = np.random.default_rng(seed)
    defects = defects or {}
    specs = get_station_instruments(station_id)

    # 1-3. Cached brushed metallic backboard + station/zone plates + AprilTag 36h11
    panel = _get_base_station_panel(station_id)
    if occlude_tag:
        # Tape / obstruction covering the AprilTag completely
        cv2.rectangle(panel, (735, 725), (945, 925), (78, 82, 88), -1)
        cv2.line(panel, (735, 725), (945, 925), (210, 140, 30), 18)

    # 4. Draw all 4 instruments (with small random Z-parallax shift under perspective!)
    parallax_px_x = int(round(math.tan(math.radians(yaw_deg)) * 22.0))
    parallax_px_y = int(round(math.tan(math.radians(pitch_deg)) * 18.0))
    for spec in specs:
        inst_id = f"{station_id}{spec.suffix}"
        defect = defects.get(inst_id) or defects.get(spec.suffix)
        val = float(values[spec.suffix])
        if spec.display_kind == "analog":
            cx_f, cy_f = spec.center_px
            cx = int(round(cx_f)) + parallax_px_x
            cy = int(round(cy_f)) + parallax_px_y
            _draw_analog_temp(panel, cx, cy, val, defect, rng)
            if defect in ("glare", "occluded", "blur"):
                _apply_instrument_defect_overlay(
                    panel, (cx - 176, cy - 176, 352, 352), defect, True, rng
                )
        else:
            hx, hy, hw, hh = spec.housing_bbox_px
            sx, sy, sw, sh = spec.screen_bbox_px
            hx += parallax_px_x
            sx += parallax_px_x
            hy += parallax_px_y
            sy += parallax_px_y
            _draw_digital_instrument(panel, spec.suffix, hx, hy, hw, hh, sx, sy, sw, sh, val, defect, rng)
            if defect in ("glare", "occluded", "blur"):
                target_box = (sx, sy, sw, sh) if defect == "glare" else (hx, hy, hw, hh)
                _apply_instrument_defect_overlay(panel, target_box, defect, False, rng)

    # 5. Project 3D panel into realistic 1280x720 factory camera view
    out_w, out_h = resolution
    fx = fy = 864.4 * (out_w / 1280.0)
    cx_cam, cy_cam = out_w * 0.5, out_h * 0.5
    K = np.array([[fx, 0.0, cx_cam], [0.0, fy, cy_cam], [0.0, 0.0, 1.0]], dtype=np.float64)

    # 3D rotation matrix R = Rz(roll) @ Rx(pitch) @ Ry(yaw)
    ay, ap, ar = map(math.radians, (yaw_deg, pitch_deg, roll_deg))
    Ry = np.array([[math.cos(ay), 0.0, math.sin(ay)], [0.0, 1.0, 0.0], [-math.sin(ay), 0.0, math.cos(ay)]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(ap), -math.sin(ap)], [0.0, math.sin(ap), math.cos(ap)]])
    Rz = np.array([[math.cos(ar), -math.sin(ar), 0.0], [math.sin(ar), math.cos(ar), 0.0], [0.0, 0.0, 1.0]])
    R = Rz @ Rx @ Ry

    # 4 panel corners in 3D (x right, y down, z forward from camera)
    pw_m, ph_m = PANEL_WIDTH_PX / 1000.0, PANEL_HEIGHT_PX / 1000.0
    corners_3d = np.array(
        [
            [-pw_m / 2, -ph_m / 2, 0.0],
            [+pw_m / 2, -ph_m / 2, 0.0],
            [+pw_m / 2, +ph_m / 2, 0.0],
            [-pw_m / 2, +ph_m / 2, 0.0],
        ],
        dtype=np.float64,
    )
    t_vec = np.array([float(rng.uniform(-0.04, 0.04)), float(rng.uniform(-0.03, 0.03)), float(distance_m)])
    cam_pts = (R @ corners_3d.T).T + t_vec[None, :]
    proj = (K @ cam_pts.T).T
    dst_corners = (proj[:, :2] / proj[:, 2:3]).astype(np.float32)

    src_corners = np.array(
        [[0, 0], [PANEL_WIDTH_PX, 0], [PANEL_WIDTH_PX, PANEL_HEIGHT_PX], [0, PANEL_HEIGHT_PX]],
        dtype=np.float32,
    )
    H_panel_to_cam = cv2.getPerspectiveTransform(src_corners, dst_corners)

    # Factory wall background
    bg = np.full((out_h, out_w, 3), (64, 70, 78), dtype=np.uint8)
    bg[int(out_h * 0.78) :, :] = (52, 56, 62)
    cv2.line(bg, (0, int(out_h * 0.78)), (out_w, int(out_h * 0.78)), (42, 46, 52), 3)
    for px_col in range(80, out_w, 220):
        cv2.line(bg, (px_col, 0), (px_col, out_h), (56, 62, 70), 4)

    warped_panel = cv2.warpPerspective(panel, H_panel_to_cam, (out_w, out_h), flags=cv2.INTER_AREA)
    mask_white = np.full((PANEL_HEIGHT_PX, PANEL_WIDTH_PX), 255, dtype=np.uint8)
    warped_mask = cv2.warpPerspective(mask_white, H_panel_to_cam, (out_w, out_h), flags=cv2.INTER_NEAREST)
    frame = np.where(warped_mask[:, :, None] > 0, warped_panel, bg)

    # 6. Realistic lighting, optical PSF, and sensor noise
    if lighting == "challenging":
        # Warm dim directional factory light + vignette
        yy, xx = np.mgrid[:out_h, :out_w].astype(np.float32)
        grad = 0.88 + 0.16 * (xx / out_w - 0.5) - 0.14 * (yy / out_h - 0.5)
        dist_c = np.hypot((xx - cx_cam) / (out_w * 0.6), (yy - cy_cam) / (out_h * 0.6))
        vig = np.clip(1.0 - 0.22 * (dist_c ** 2), 0.62, 1.0)
        gain = np.array([0.84, 0.73, 0.60], dtype=np.float32)[None, None, :] * (grad * vig)[:, :, None]
        frame = np.clip(frame.astype(np.float32) * gain, 0, 255).astype(np.uint8)
        frame = cv2.GaussianBlur(frame, (3, 3), 0.65)
        eff_noise = max(noise_std, 3.0)
    else:
        yy, xx = np.mgrid[:out_h, :out_w].astype(np.float32)
        grad = 1.02 - 0.06 * (yy / out_h)
        frame = np.clip(frame.astype(np.float32) * grad[:, :, None], 0, 255).astype(np.uint8)
        frame = cv2.GaussianBlur(frame, (3, 3), 0.45)
        eff_noise = noise_std

    # Full-frame blur option
    if defects.get("ALL") == "blur":
        frame = cv2.GaussianBlur(frame, (0, 0), sigmaX=6.2, sigmaY=6.2)

    if eff_noise > 0:
        noise = rng.normal(0.0, eff_noise, frame.shape).astype(np.float32)
        frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    return frame


def _sample_values(rng: np.random.Generator, regime: str) -> dict[str, float]:
    """Sample realistic physical values for normal, warning, or alarm regimes."""
    if regime == "normal":
        return {
            "T": round(float(rng.uniform(18.0, 63.0)), 1),
            "G": round(float(rng.uniform(0.2, 9.6)), 1),
            "H": round(float(rng.uniform(32.0, 63.5)), 1),
            "C": float(int(rng.integers(380, 990))),
        }
    if regime == "warning":
        t_val = float(rng.uniform(6.0, 14.2)) if rng.random() < 0.35 else float(rng.uniform(66.0, 79.2))
        h_val = float(rng.uniform(21.0, 29.2)) if rng.random() < 0.4 else float(rng.uniform(66.0, 74.2))
        return {
            "T": round(t_val, 1),
            "G": round(float(rng.uniform(10.5, 19.6)), 1),
            "H": round(h_val, 1),
            "C": float(int(rng.integers(1020, 1490))),
        }
    # alarm
    t_val = float(rng.uniform(1.5, 4.4)) if rng.random() < 0.25 else float(rng.uniform(82.0, 117.0))
    h_val = float(rng.uniform(5.0, 18.8)) if rng.random() < 0.35 else float(rng.uniform(76.5, 98.5))
    return {
        "T": round(t_val, 1),
        "G": round(float(rng.uniform(21.0, 48.5)), 1),
        "H": round(h_val, 1),
        "C": float(int(rng.integers(1550, 4850))),
    }


def run_v3_benchmark(
    output_dir: str | Path = "reports/cv_v3_eval",
    num_frames: int = 320,
    seed: int = 2026,
    save_samples: bool = True,
) -> dict[str, Any]:
    """Run held-out >=300-frame benchmark across all 16 stations, angles, lights, and defects."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    samples_dir = out_dir / "samples"
    if save_samples:
        samples_dir.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(seed)
    defect_types = ("glare", "occluded", "display_defect", "missing", "blur")
    regimes = ("normal", "normal", "warning", "alarm")

    # Counters
    readable_total = 0
    readable_accurate = 0
    readable_refusals = 0
    analog_readable = 0
    analog_ok = 0
    analog_errors: list[float] = []
    analog_accurate = 0
    digital_readable = 0
    digital_ok = 0
    digital_exact = 0
    per_type_stats: dict[str, dict[str, Any]] = defaultdict(
        lambda: {"readable": 0, "ok": 0, "accurate": 0, "defective": 0, "false_reads": 0, "false_confident": 0}
    )
    per_defect_stats: dict[str, dict[str, int]] = defaultdict(
        lambda: {"total": 0, "rejected": 0, "false_read": 0, "false_confident": 0, "exact_error_match": 0}
    )
    per_lighting_stats: dict[str, dict[str, int]] = defaultdict(
        lambda: {"readable": 0, "accurate": 0, "defective": 0, "false_confident": 0}
    )
    defective_total = 0
    defective_false_reads = 0
    defective_false_confident = 0
    tag_expected_frames = 0
    tag_exact_matches = 0
    fallback_frames = 0
    fallback_aligned = 0
    runtimes_ms: list[float] = []
    saved_sample_paths: list[str] = []
    saved_tags: set[str] = set()
    failure_examples: list[dict[str, Any]] = []

    for idx in range(num_frames):
        station_id = STATION_ORDER[idx % len(STATION_ORDER)]
        lighting = "challenging" if (idx % 3 == 2) else "normal"
        regime = regimes[idx % len(regimes)]
        values = _sample_values(rng, regime)

        # Ensure tricky digit '1' and edge cases appear regularly
        if idx % 11 == 0:
            values["G"] = 11.1
            values["H"] = 41.1
            values["C"] = 1115.0
        elif idx % 13 == 0:
            values["G"] = 0.8
            values["H"] = 99.4
            values["C"] = 480.0

        yaw_deg = float(rng.uniform(-20.0, 20.0))
        pitch_deg = float(rng.uniform(-10.0, 10.0))
        roll_deg = float(rng.uniform(-3.0, 3.0))
        distance_m = float(rng.uniform(1.68, 2.08))

        defects: dict[str, str] = {}
        occlude_tag = False

        # Frame allocation:
        # ~62% clean readable frames, ~33% defect-injected frames (1-2 instruments or full blur), ~5% AprilTag occluded fallback
        mod = idx % 20
        if mod in (3, 7, 11, 14, 17, 19):
            # Inject 1 or 2 instrument defects covering all 5 defect classes across all 4 instruments
            d_kind = defect_types[(idx // 3) % len(defect_types)]
            target_suffix = ("T", "G", "H", "C")[(idx // 2) % 4]
            defects[target_suffix] = d_kind
            if mod in (11, 19):
                d_kind2 = defect_types[(idx // 3 + 2) % len(defect_types)]
                target_suffix2 = ("T", "G", "H", "C")[((idx // 2) + 2) % 4]
                defects[target_suffix2] = d_kind2
        elif mod == 15:
            # Full-frame heavy blur defect
            defects["ALL"] = "blur"
            for suf in ("T", "G", "H", "C"):
                defects[suf] = "blur"
        elif mod == 18:
            # AprilTag occluded -> test housing fallback alignment!
            occlude_tag = True
            # Keep fallback tilt moderate
            yaw_deg = float(rng.uniform(-8.0, 8.0))
            pitch_deg = float(rng.uniform(-5.0, 5.0))

        frame = render_benchmark_station_frame(
            station_id=station_id,
            values=values,
            defects=defects,
            lighting=lighting,
            yaw_deg=yaw_deg,
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            distance_m=distance_m,
            noise_std=1.6 if lighting == "normal" else 3.0,
            occlude_tag=occlude_tag,
            seed=seed * 1000 + idx,
        )

        # ZERO-CHEATING CALL: pass ONLY RGB array (and station_hint ONLY when AprilTag is occluded)
        t0 = time.perf_counter()
        result = analyze_station_frame(
            frame,
            station_hint=station_id if occlude_tag else None,
        )
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        runtimes_ms.append(elapsed_ms)

        if occlude_tag:
            fallback_frames += 1
            if result["homography_ok"] and result["detection_method"] == "housing_fallback":
                fallback_aligned += 1
        elif defects.get("ALL") != "blur":
            tag_expected_frames += 1
            if result["tag_detected"] and result["station_id"] == station_id and result["tag_id"] == STATION_TO_TAG_ID[station_id]:
                tag_exact_matches += 1

        # Score all 4 instrument readings AFTER inference
        reading_by_suffix = {r["instrument_id"][-1]: r for r in result["readings"]}
        for suf in ("T", "G", "H", "C"):
            r = reading_by_suffix[suf]
            itype = r["instrument_type"]
            defect = defects.get(suf)
            true_val = values[suf]
            is_readable = defect is None

            # Strict Quality Gate invariant check on every reading
            if r["read_status"] != "ok":
                assert r["value"] is None, f"Quality Gate violation: value not None on {r}"
                assert r["threshold_status"] == "unreadable", f"Quality Gate violation: threshold_status on {r}"
                assert r["error"] is not None, f"Quality Gate violation: error None on {r}"

            if is_readable:
                readable_total += 1
                per_type_stats[itype]["readable"] += 1
                per_lighting_stats[lighting]["readable"] += 1

                if suf == "T":
                    analog_readable += 1
                    if r["read_status"] == "ok" and r["value"] is not None:
                        analog_ok += 1
                        per_type_stats[itype]["ok"] += 1
                        err = abs(float(r["value"]) - true_val)
                        analog_errors.append(err)
                        # Within 2.0% of 120 °C span (<= 2.4 °C) counts as accurate reading
                        if err <= 2.4:
                            analog_accurate += 1
                            readable_accurate += 1
                            per_type_stats[itype]["accurate"] += 1
                            per_lighting_stats[lighting]["accurate"] += 1
                        elif len(failure_examples) < 25:
                            failure_examples.append(
                                {"idx": idx, "station": station_id, "inst": suf, "kind": "analog_err",
                                 "truth": true_val, "pred": r["value"], "yaw": round(yaw_deg, 1),
                                 "pitch": round(pitch_deg, 1), "light": lighting}
                            )
                    else:
                        readable_refusals += 1
                        if len(failure_examples) < 25:
                            failure_examples.append(
                                {"idx": idx, "station": station_id, "inst": suf, "kind": "readable_refusal",
                                 "error": r["error"], "truth": true_val, "yaw": round(yaw_deg, 1),
                                 "pitch": round(pitch_deg, 1), "light": lighting, "occlude_tag": occlude_tag}
                            )
                else:
                    digital_readable += 1
                    if r["read_status"] == "ok" and r["value"] is not None:
                        digital_ok += 1
                        per_type_stats[itype]["ok"] += 1
                        tol = 0.05 if suf in ("G", "H") else 0.5
                        if abs(float(r["value"]) - true_val) <= tol:
                            digital_exact += 1
                            readable_accurate += 1
                            per_type_stats[itype]["accurate"] += 1
                            per_lighting_stats[lighting]["accurate"] += 1
                        elif len(failure_examples) < 25:
                            failure_examples.append(
                                {"idx": idx, "station": station_id, "inst": suf, "kind": "digital_mismatch",
                                 "truth": true_val, "pred": r["value"], "yaw": round(yaw_deg, 1),
                                 "pitch": round(pitch_deg, 1), "light": lighting, "occlude_tag": occlude_tag}
                            )
                    else:
                        readable_refusals += 1
                        if len(failure_examples) < 25:
                            failure_examples.append(
                                {"idx": idx, "station": station_id, "inst": suf, "kind": "readable_refusal",
                                 "error": r["error"], "truth": true_val, "yaw": round(yaw_deg, 1),
                                 "pitch": round(pitch_deg, 1), "light": lighting, "occlude_tag": occlude_tag}
                            )
            else:
                defective_total += 1
                per_type_stats[itype]["defective"] += 1
                per_defect_stats[defect]["total"] += 1
                per_lighting_stats[lighting]["defective"] += 1
                if r["read_status"] == "ok":
                    defective_false_reads += 1
                    per_type_stats[itype]["false_reads"] += 1
                    per_defect_stats[defect]["false_read"] += 1
                    if float(r["confidence"]) >= 0.65:
                        defective_false_confident += 1
                        per_type_stats[itype]["false_confident"] += 1
                        per_defect_stats[defect]["false_confident"] += 1
                        per_lighting_stats[lighting]["false_confident"] += 1
                    if len(failure_examples) < 25:
                        failure_examples.append(
                            {"idx": idx, "station": station_id, "inst": suf, "kind": "defect_false_read",
                             "defect": defect, "pred": r["value"], "conf": r["confidence"], "light": lighting}
                        )
                else:
                    per_defect_stats[defect]["rejected"] += 1
                    expected_err = "instrument_missing" if defect == "missing" else defect
                    if r["error"] == expected_err or (defect == "display_defect" and r["error"] in ("display_defect", "needle_not_found", "digit_ambiguous")):
                        per_defect_stats[defect]["exact_error_match"] += 1

        # Save curated sample annotated PNGs covering all key visual states
        if save_samples:
            sample_tag: str | None = None
            if not defects and not occlude_tag and regime == "normal" and lighting == "normal" and "clean_normal" not in saved_tags:
                sample_tag = "clean_normal"
            elif not defects and not occlude_tag and regime == "alarm" and "alarm_normal" not in saved_tags:
                sample_tag = "alarm_normal"
            elif not defects and not occlude_tag and lighting == "challenging" and abs(yaw_deg) >= 14.0 and "challenging_tilt" not in saved_tags:
                sample_tag = "challenging_tilt"
            elif station_id == "V03" and not defects and "station_V03" not in saved_tags:
                sample_tag = "station_V03"
            elif occlude_tag and "tag_occluded_fallback" not in saved_tags:
                sample_tag = "tag_occluded_fallback"
            elif defects:
                for dk in defect_types:
                    if dk in defects.values() and f"defect_{dk}" not in saved_tags:
                        sample_tag = f"defect_{dk}"
                        break

            if sample_tag is not None:
                saved_tags.add(sample_tag)
                out_png = samples_dir / f"{sample_tag}_{station_id}.png"
                # Re-run with save_annotated_path so annotator gets full PanelAlignment (tag quad + needle)
                analyze_station_frame(
                    frame,
                    station_hint=station_id if occlude_tag else None,
                    save_annotated_path=str(out_png),
                )
                saved_sample_paths.append(str(out_png.as_posix()))

    analog_mae_c = float(np.mean(analog_errors)) if analog_errors else 0.0
    analog_nmae_pct = (analog_mae_c / 120.0) * 100.0
    readable_acc_pct = (readable_accurate / max(readable_total, 1)) * 100.0
    digital_exact_pct = (digital_exact / max(digital_readable, 1)) * 100.0
    false_conf_pct = (defective_false_confident / max(defective_total, 1)) * 100.0
    avg_ms = float(np.mean(runtimes_ms)) if runtimes_ms else 0.0
    p95_ms = float(np.percentile(runtimes_ms, 95)) if runtimes_ms else 0.0
    tag_acc_pct = (tag_exact_matches / max(tag_expected_frames, 1)) * 100.0
    fallback_acc_pct = (fallback_aligned / max(fallback_frames, 1)) * 100.0

    targets = {
        "readable_accuracy_gte_97pct": readable_acc_pct >= 97.0,
        "analog_nmae_lte_1_2pct": analog_nmae_pct <= 1.2,
        "digital_exact_match_gte_98pct": digital_exact_pct >= 98.0,
        "defect_false_confident_lt_1pct": false_conf_pct < 1.0,
        "avg_runtime_lt_50ms": avg_ms < 50.0,
    }

    metrics: dict[str, Any] = {
        "schema_version": 3,
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "seed": seed,
        "num_frames": num_frames,
        "num_instruments_evaluated": readable_total + defective_total,
        "overall": {
            "readable_instruments": readable_total,
            "readable_accurate": readable_accurate,
            "readable_accuracy_pct": round(readable_acc_pct, 2),
            "readable_refusals": readable_refusals,
            "analog_readable": analog_readable,
            "analog_ok": analog_ok,
            "analog_accurate": analog_accurate,
            "analog_mae_c": round(analog_mae_c, 3),
            "analog_nmae_pct": round(analog_nmae_pct, 3),
            "digital_readable": digital_readable,
            "digital_ok": digital_ok,
            "digital_exact": digital_exact,
            "digital_exact_match_pct": round(digital_exact_pct, 2),
            "defective_instruments": defective_total,
            "defective_false_reads": defective_false_reads,
            "defective_false_confident": defective_false_confident,
            "defective_false_confident_pct": round(false_conf_pct, 3),
            "tag_expected_frames": tag_expected_frames,
            "tag_exact_matches": tag_exact_matches,
            "tag_accuracy_pct": round(tag_acc_pct, 2),
            "fallback_frames": fallback_frames,
            "fallback_aligned": fallback_aligned,
            "fallback_accuracy_pct": round(fallback_acc_pct, 2),
            "avg_runtime_ms": round(avg_ms, 2),
            "p95_runtime_ms": round(p95_ms, 2),
        },
        "targets_met": targets,
        "all_targets_passed": all(targets.values()),
        "per_instrument_type": dict(per_type_stats),
        "per_defect_class": dict(per_defect_stats),
        "per_lighting": dict(per_lighting_stats),
        "sample_annotated_pngs": saved_sample_paths,
        "failure_examples": failure_examples,
    }

    (out_dir / "metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    # Generate concise engineering SUMMARY.md
    lines = [
        "# CV Pipeline V3 — Held-Out Benchmark Summary",
        "",
        f"- **Generated (UTC):** `{metrics['generated_utc']}`",
        f"- **Benchmark size:** `{num_frames}` frames (`{readable_total + defective_total}` instrument evaluations across all 16 stations `R01..V04`, ±20° yaw, ±10° pitch, normal & challenging lighting, 5 defect classes + AprilTag-occluded fallback)",
        f"- **All KPI targets passed:** **{'YES' if metrics['all_targets_passed'] else 'NO'}**",
        "",
        "## Headline Metrics vs Targets",
        "",
        "| Metric | Result | Target | Status |",
        "|---|---|---|---|",
        f"| Readable instrument accuracy | **{readable_acc_pct:.2f}%** ({readable_accurate}/{readable_total}) | ≥ 97.0% | {'PASS' if targets['readable_accuracy_gte_97pct'] else 'FAIL'} |",
        f"| Analog temperature nMAE | **{analog_nmae_pct:.3f}%** (MAE {analog_mae_c:.3f} °C) | ≤ 1.2% | {'PASS' if targets['analog_nmae_lte_1_2pct'] else 'FAIL'} |",
        f"| Digital 7-segment exact match | **{digital_exact_pct:.2f}%** ({digital_exact}/{digital_readable}) | ≥ 98.0% | {'PASS' if targets['digital_exact_match_gte_98pct'] else 'FAIL'} |",
        f"| False confident reads on defects | **{false_conf_pct:.3f}%** ({defective_false_confident}/{defective_total}) | < 1.0% | {'PASS' if targets['defect_false_confident_lt_1pct'] else 'FAIL'} |",
        f"| Average CPU runtime | **{avg_ms:.2f} ms/frame** (P95 {p95_ms:.2f} ms) | < 50.0 ms | {'PASS' if targets['avg_runtime_lt_50ms'] else 'FAIL'} |",
        f"| AprilTag 36h11 station ID accuracy | **{tag_acc_pct:.2f}%** ({tag_exact_matches}/{tag_expected_frames}) | — | INFO |",
        f"| Housing fallback alignment (tag occluded) | **{fallback_acc_pct:.2f}%** ({fallback_aligned}/{fallback_frames}) | — | INFO |",
        "",
        "## Per-Instrument Type Breakdown",
        "",
        "| Type | Readable | Accurate | Accuracy | Defective | False Confident |",
        "|---|---|---|---|---|---|",
    ]
    for itype in ("temperature", "gas", "humidity", "carbon_dioxide"):
        s = per_type_stats[itype]
        acc = (s["accurate"] / max(s["readable"], 1)) * 100.0
        lines.append(
            f"| `{itype}` | {s['readable']} | {s['accurate']} | {acc:.2f}% | {s['defective']} | {s['false_confident']} |"
        )

    lines += [
        "",
        "## Per-Defect Class Rejection Breakdown",
        "",
        "| Defect | Total | Rejected | Rejection Rate | False Confident | Exact Error Code Match |",
        "|---|---|---|---|---|---|",
    ]
    for dk in defect_types:
        s = per_defect_stats[dk]
        rej_pct = (s["rejected"] / max(s["total"], 1)) * 100.0
        lines.append(
            f"| `{dk}` | {s['total']} | {s['rejected']} | {rej_pct:.2f}% | {s['false_confident']} | {s['exact_error_match']}/{s['total']} |"
        )

    lines += [
        "",
        "## Per-Lighting Breakdown",
        "",
        "| Lighting | Readable | Accurate | Accuracy | Defective False Confident |",
        "|---|---|---|---|---|",
    ]
    for lt in ("normal", "challenging"):
        s = per_lighting_stats[lt]
        acc = (s["accurate"] / max(s["readable"], 1)) * 100.0
        lines.append(f"| `{lt}` | {s['readable']} | {s['accurate']} | {acc:.2f}% | {s['false_confident']}/{s['defective']} |")

    if saved_sample_paths:
        lines += ["", "## Sample Annotated Overlays", ""]
        for p in saved_sample_paths:
            lines.append(f"- `{Path(p).name}`")

    (out_dir / "SUMMARY.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return metrics


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("reports/cv_v3_eval"))
    parser.add_argument("--frames", type=int, default=320)
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()
    metrics = run_v3_benchmark(output_dir=args.output_dir, num_frames=args.frames, seed=args.seed)
    print(json.dumps(metrics["overall"], ensure_ascii=False, indent=2))
    print("TARGETS:", json.dumps(metrics["targets_met"], indent=2))


if __name__ == "__main__":
    main()
