"""Dynamic industrial instrument simulator and strictly isolated TruthProvider.

Shared graphic renderers in this module (analog WIKA/Ashcroft dial, 7-segment OLED
screens, AprilTag 36h11 plates, metallic station plates, zone badges, industrial
signs, and floor pad decals) are used by BOTH:
  1. Offline OpenUSD scene generation (`tools/isaac/build_factory_v2.py`,
     `tools/isaac/instrument_models.py`, `tools/isaac/factory_v2_hall.py`), and
  2. Standalone photorealistic camera frame synthesis (`InstrumentSimulator.render_station_frame`).

Zero dependency on `pxr` or `omni.*`. Pure Python (Pillow, OpenCV, NumPy).
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
import hashlib
import math
import os
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont


# ---------------------------------------------------------------------------
# Contract 1 canonical constants
# ---------------------------------------------------------------------------
CANONICAL_PANEL_W_PX = 1680
CANONICAL_PANEL_H_PX = 960
PX_PER_M = 1000.0
CANONICAL_ORIGIN_X = 840.0
CANONICAL_ORIGIN_Y = 480.0

PANEL_WIDTH_M = 1.68
PANEL_HEIGHT_M = 0.95
PANEL_CENTER_V_M = 0.02

APRILTAG_CENTER_UV_M = (0.0, -0.345)
APRILTAG_INNER_SIZE_M = 0.150
APRILTAG_QUIET_SIZE_M = 0.190
APRILTAG_CORNERS_UV_M = (
    (-0.075, -0.270),  # TL
    (+0.075, -0.270),  # TR
    (+0.075, -0.420),  # BR
    (-0.075, -0.420),  # BL
)

PLATE_LEFT_UV_M = (-0.450, -0.345)
PLATE_RIGHT_UV_M = (+0.450, -0.345)
PLATE_SIZE_M = (0.520, 0.120)

VALID_MODES = ("normal", "warning", "alarm", "mixed", "drift", "realistic")
VALID_DEFECTS = ("glare", "occluded", "display_defect", "missing", "blur")

# Default threshold bands from Contract 1 §4
THRESHOLDS: dict[str, dict[str, Any]] = {
    "temperature": {
        "unit": "°C",
        "norm": (15.0, 65.0),
        "warn_low": (5.0, 15.0),
        "warn_high": (65.0, 80.0),
        "scale": (0.0, 120.0),
    },
    "gas": {
        "unit": "% LEL",
        "norm": (0.0, 10.0),
        "warn_high": (10.0, 20.0),
        "scale": (0.0, 50.0),
    },
    "humidity": {
        "unit": "% RH",
        "norm": (30.0, 65.0),
        "warn_low": (20.0, 30.0),
        "warn_high": (65.0, 75.0),
        "scale": (0.0, 99.9),
    },
    "carbon_dioxide": {
        "unit": "ppm",
        "norm": (350.0, 1000.0),
        "warn_high": (1000.0, 1500.0),
        "scale": (300.0, 5000.0),
    },
}

ZONE_META: dict[str, dict[str, Any]] = {
    "receiving": {
        "en": "RECEIVING",
        "ru": "ПРИЁМКА",
        "code": "ZONE A",
        "accent": (232, 168, 23),
        "badge_bg": (34, 43, 50),
    },
    "electrical": {
        "en": "ELECTRICAL",
        "ru": "ЭЛЕКТРОЩИТОВАЯ",
        "code": "ZONE B",
        "accent": (235, 118, 28),
        "badge_bg": (38, 42, 46),
    },
    "water": {
        "en": "WATER TREATMENT",
        "ru": "ВОДОПОДГОТОВКА",
        "code": "ZONE C",
        "accent": (38, 148, 178),
        "badge_bg": (26, 46, 54),
    },
    "air": {
        "en": "AIR SYSTEMS",
        "ru": "ВЕНТИЛЯЦИЯ",
        "code": "ZONE D",
        "accent": (64, 152, 212),
        "badge_bg": (28, 42, 56),
    },
}


@dataclass(frozen=True)
class StationSpec:
    station_id: str
    tag_id: int
    zone: str
    baseline: tuple[float, float, float, float]  # T, G, H, C

    def instrument_u_m(self, suffix: str) -> float:
        if self.station_id == "V03":
            return {"C": -0.575, "H": -0.210, "G": +0.150, "T": +0.510}[suffix]
        return {"C": -0.575, "H": -0.195, "G": +0.185, "T": +0.565}[suffix]


STATION_SPECS: tuple[StationSpec, ...] = (
    StationSpec("R01", 1, "receiving", (25.0, 1.2, 55.0, 510.0)),
    StationSpec("R02", 2, "receiving", (30.4, 2.8, 56.2, 530.0)),
    StationSpec("R03", 3, "receiving", (35.1, 1.9, 57.4, 550.0)),
    StationSpec("R04", 4, "receiving", (28.3, 2.1, 53.0, 520.0)),
    StationSpec("E01", 5, "electrical", (40.2, 1.4, 40.5, 590.0)),
    StationSpec("E02", 6, "electrical", (45.0, 2.2, 41.2, 610.0)),
    StationSpec("E03", 7, "electrical", (50.5, 2.4, 43.0, 625.0)),
    StationSpec("E04", 8, "electrical", (43.1, 3.0, 45.1, 640.0)),
    StationSpec("P01", 9, "water", (58.2, 3.8, 48.0, 685.0)),
    StationSpec("P02", 10, "water", (54.6, 4.9, 45.3, 710.0)),
    StationSpec("P03", 11, "water", (61.5, 5.6, 52.1, 720.0)),
    StationSpec("P04", 12, "water", (59.8, 4.7, 54.8, 745.0)),
    StationSpec("V01", 13, "air", (25.4, 2.0, 47.2, 685.0)),
    StationSpec("V02", 14, "air", (30.2, 3.1, 46.0, 660.0)),
    StationSpec("V03", 15, "air", (49.8, 7.2, 44.3, 580.0)),
    StationSpec("V04", 16, "air", (54.5, 5.8, 43.1, 560.0)),
)

STATION_BY_ID: dict[str, StationSpec] = {s.station_id: s for s in STATION_SPECS}
STATION_TAG_IDS: dict[str, int] = {s.station_id: s.tag_id for s in STATION_SPECS}

INSTRUMENT_META: dict[str, dict[str, Any]] = {
    "T": {"type": "temperature", "unit": "°C", "display_kind": "analog", "title": "TEMP"},
    "G": {"type": "gas", "unit": "% LEL", "display_kind": "digital", "title": "CH4 GAS"},
    "H": {"type": "humidity", "unit": "% RH", "display_kind": "digital", "title": "HUMIDITY"},
    "C": {"type": "carbon_dioxide", "unit": "ppm", "display_kind": "digital", "title": "CO2 NDIR"},
}

# Realistic live operating bands per industrial zone (strictly inside nominal thresholds
# with safety margin for CV analog tolerance before injected anomalies are applied).
REALISTIC_ZONE_RANGES: dict[str, dict[str, tuple[float, float]]] = {
    "receiving": {
        "T": (20.5, 38.0),
        "G": (0.6, 3.8),
        "H": (46.0, 61.5),
        "C": (430.0, 650.0),
    },
    "electrical": {
        "T": (34.0, 56.0),
        "G": (0.8, 4.2),
        "H": (34.0, 49.5),
        "C": (500.0, 760.0),
    },
    "water": {
        "T": (46.0, 62.0),
        "G": (2.2, 7.6),
        "H": (42.0, 61.0),
        "C": (580.0, 860.0),
    },
    "air": {
        "T": (22.0, 58.0),
        "G": (1.2, 8.4),
        "H": (36.5, 55.0),
        "C": (470.0, 820.0),
    },
}


def classify_threshold(instrument_type: str, value: float) -> str:
    """Classify a numeric reading into 'normal', 'warning', or 'alarm' per Contract 1 §4."""
    spec = THRESHOLDS[instrument_type]
    lo, hi = spec["norm"]
    if lo <= value <= hi:
        return "normal"
    if "warn_low" in spec:
        wlo, whi = spec["warn_low"]
        if wlo <= value < whi:
            return "warning"
    if "warn_high" in spec:
        wlo, whi = spec["warn_high"]
        if wlo < value <= whi:
            return "warning"
    return "alarm"


# ---------------------------------------------------------------------------
# Font loading helper (Windows TrueType with graceful cross-platform fallback)
# ---------------------------------------------------------------------------
@lru_cache(maxsize=128)
def load_font(px: int, bold: bool = True, mono: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    """Load a crisp TrueType font, preferring Windows industrial fonts with graceful fallback."""
    px = max(8, int(px))
    if mono:
        names = ["consolab.ttf", "consola.ttf", "DejaVuSansMono-Bold.ttf", "DejaVuSansMono.ttf"]
    elif bold:
        names = [
            "bahnschrift.ttf",
            "segoeuib.ttf",
            "arialbd.ttf",
            "calibrib.ttf",
            "DejaVuSans-Bold.ttf",
            "LiberationSans-Bold.ttf",
        ]
    else:
        names = [
            "segoeui.ttf",
            "arial.ttf",
            "bahnschrift.ttf",
            "DejaVuSans.ttf",
            "LiberationSans-Regular.ttf",
        ]
    win_fonts = os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts")
    search_dirs = [
        win_fonts,
        "/usr/share/fonts/truetype/dejavu",
        "/usr/share/fonts/truetype/liberation",
        "",
    ]
    for name in names:
        for directory in search_dirs:
            candidate = os.path.join(directory, name) if directory else name
            try:
                return ImageFont.truetype(candidate, px)
            except OSError:
                continue
    try:
        return ImageFont.load_default(size=px)
    except TypeError:
        return ImageFont.load_default()


# ---------------------------------------------------------------------------
# Shared 7-segment digit geometry (exact Contract 1 §3.1)
# ---------------------------------------------------------------------------
# Segments: a=top, b=top-right, c=bottom-right, d=bottom, e=bottom-left, f=top-left, g=middle
SEGMENTS_MAP: dict[str, str] = {
    "0": "abcdef",
    "1": "bc",
    "2": "abdeg",
    "3": "abcdg",
    "4": "bcfg",
    "5": "acdfg",
    "6": "acdefg",
    "7": "abc",
    "8": "abcdefg",
    "9": "abcdfg",
    "-": "g",
    " ": "",
}


def _segment_polygons(x: float, y: float, w: float, h: float) -> dict[str, list[tuple[float, float]]]:
    """Return 7 crisp non-italic chamfered polygons (a..g) inside box (x, y, w, h).

    Per Contract 1 §3.1:
      - straight upright outline (no italic/slant)
      - segment thickness = 16% of digit width
      - clean separation gaps so every segment is unambiguously detectable by OCR
    """
    t = 0.16 * w
    ht = t * 0.5
    gap = max(2.0, 0.24 * t)
    ch = 0.42 * t  # clean bevel at segment ends

    x0, x1 = x, x + w
    y0, y1 = y, y + h
    ym = y + h * 0.5

    def h_seg(yc: float, xl: float, xr: float) -> list[tuple[float, float]]:
        return [
            (xl + ch, yc - ht),
            (xr - ch, yc - ht),
            (xr, yc),
            (xr - ch, yc + ht),
            (xl + ch, yc + ht),
            (xl, yc),
        ]

    def v_seg(xc: float, yt: float, yb: float) -> list[tuple[float, float]]:
        return [
            (xc, yt),
            (xc + ht, yt + ch),
            (xc + ht, yb - ch),
            (xc, yb),
            (xc - ht, yb - ch),
            (xc - ht, yt + ch),
        ]

    return {
        "a": h_seg(y0 + ht, x0 + ht + gap, x1 - ht - gap),
        "d": h_seg(y1 - ht, x0 + ht + gap, x1 - ht - gap),
        "g": h_seg(ym, x0 + ht + gap, x1 - ht - gap),
        "f": v_seg(x0 + ht, y0 + ht + gap, ym - gap * 0.6),
        "b": v_seg(x1 - ht, y0 + ht + gap, ym - gap * 0.6),
        "e": v_seg(x0 + ht, ym + gap * 0.6, y1 - ht - gap),
        "c": v_seg(x1 - ht, ym + gap * 0.6, y1 - ht - gap),
    }


def _draw_seven_seg_digit(
    draw: ImageDraw.ImageDraw,
    x: float,
    y: float,
    w: float,
    h: float,
    char: str,
    on_color: tuple[int, int, int],
    off_color: tuple[int, int, int],
    active_override: str | None = None,
) -> None:
    """Draw one 7-segment digit with subtle ghost off-segments."""
    active = active_override if active_override is not None else SEGMENTS_MAP.get(char, "")
    polys = _segment_polygons(x, y, w, h)
    for seg_name, poly in polys.items():
        draw.polygon(poly, fill=on_color if seg_name in active else off_color)


def _draw_oled_display(
    *,
    width: int,
    height: int,
    bg_rgb: tuple[int, int, int],
    off_rgb: tuple[int, int, int],
    on_rgb: tuple[int, int, int],
    header_text: str,
    unit_text: str,
    digits: list[str],
    decimal_after_idx: int | None,
    bar_fraction: float,
    bar_rgb: tuple[int, int, int],
    status_badge: str = "",
    defect: str | None = None,
    defect_seed: int = 0,
) -> Image.Image:
    """Render a 1024x512 industrial OLED screen strictly matching Contract 1 §3 & §3.1.

    Layout fractions:
      - Top band:    y in [0.02, 0.14]  (type label + optional status tag)
      - Digit zone:  y in [0.16, 0.78], x in [0.08, 0.88]
      - Bottom band: y in [0.82, 0.96]  (unit + compact segmented bargraph)
    """
    img = Image.new("RGB", (width, height), bg_rgb)
    draw = ImageDraw.Draw(img)

    # Subtle inner OLED panel bezel line
    border_rgb = tuple(min(255, c + 16) for c in bg_rgb)
    draw.rectangle([2, 2, width - 3, height - 3], outline=border_rgb, width=max(2, width // 256))

    # Top band (y in [0.02, 0.14])
    header_font = load_font(int(height * 0.088), bold=True)
    header_color = (165, 185, 195)
    draw.text((int(width * 0.055), int(height * 0.08)), header_text, fill=header_color, font=header_font, anchor="lm")
    if status_badge:
        badge_font = load_font(int(height * 0.072), bold=True)
        draw.text((int(width * 0.945), int(height * 0.08)), status_badge, fill=bar_rgb, font=badge_font, anchor="rm")
    # Thin divider line at y = 0.145
    draw.line([(int(width * 0.04), int(height * 0.145)), (int(width * 0.96), int(height * 0.145))],
              fill=border_rgb, width=max(1, height // 256))

    # Digit zone: y in [0.16, 0.78], x in [0.08, 0.88]
    zone_x0 = width * 0.08
    zone_x1 = width * 0.88
    zone_y0 = height * 0.16
    zone_y1 = height * 0.78
    zone_w = zone_x1 - zone_x0
    zone_h = zone_y1 - zone_y0

    n_digits = len(digits)
    # Maintain exact 0.55 width/height ratio inside digit zone
    digit_h = zone_h * 0.90
    digit_w = digit_h * 0.55
    gap = digit_w * 0.34
    dot_extra = digit_w * 0.24 if decimal_after_idx is not None else 0.0
    total_w = n_digits * digit_w + max(0, n_digits - 1) * gap + dot_extra
    if total_w > zone_w * 0.96:
        scale = (zone_w * 0.96) / total_w
        digit_h *= scale
        digit_w *= scale
        gap *= scale
        dot_extra *= scale
        total_w = zone_w * 0.96

    cur_x = zone_x0 + (zone_w - total_w) * 0.5
    dig_y = zone_y0 + (zone_h - digit_h) * 0.5

    rng = np.random.default_rng(defect_seed)
    for idx, ch in enumerate(digits):
        active_override = None
        if defect == "display_defect":
            # Corrupt into invalid/dead segment patterns (unreadable by 7-seg OCR)
            invalid_patterns = ["ag", "ef", "ad", "bg", "cde", "f", ""]
            active_override = invalid_patterns[int(rng.integers(0, len(invalid_patterns)))]
        _draw_seven_seg_digit(draw, cur_x, dig_y, digit_w, digit_h, ch, on_rgb, off_rgb, active_override)
        cur_x += digit_w
        if decimal_after_idx is not None and idx == decimal_after_idx:
            # Decimal marker at bottom segment d level
            dot_r = max(4.0, digit_w * 0.105)
            dot_cx = cur_x + (gap + dot_extra) * 0.5
            dot_cy = dig_y + digit_h - 0.09 * digit_w
            dot_color = off_rgb if (defect == "display_defect" and rng.random() < 0.6) else on_rgb
            draw.ellipse([dot_cx - dot_r, dot_cy - dot_r, dot_cx + dot_r, dot_cy + dot_r], fill=dot_color)
            cur_x += gap + dot_extra
        else:
            cur_x += gap

    # Bottom band (y in [0.82, 0.96]): unit + compact bargraph
    draw.line([(int(width * 0.04), int(height * 0.805)), (int(width * 0.96), int(height * 0.805))],
              fill=border_rgb, width=max(1, height // 256))
    unit_font = load_font(int(height * 0.095), bold=True)
    draw.text((int(width * 0.055), int(height * 0.89)), unit_text, fill=(215, 228, 236), font=unit_font, anchor="lm")

    # Compact segmented bargraph on bottom right (x in [0.34, 0.94], y in [0.845, 0.935])
    n_bars = 18
    bx0, bx1 = int(width * 0.34), int(width * 0.94)
    by0, by1 = int(height * 0.85), int(height * 0.93)
    step = (bx1 - bx0) / n_bars
    filled = int(round(max(0.0, min(1.0, bar_fraction)) * n_bars))
    for i in range(n_bars):
        sx0 = int(bx0 + i * step + 2)
        sx1 = int(bx0 + (i + 1) * step - 3)
        if sx1 <= sx0:
            sx1 = sx0 + 1
        col = bar_rgb if i < filled else off_rgb
        draw.rectangle([sx0, by0, sx1, by1], fill=col)

    if defect == "display_defect":
        # Add realistic dead OLED half-panel blackout + bright glitch scanlines
        arr = np.array(img, dtype=np.uint8)
        # Black out ~45% vertical strip or diagonal crack band
        arr[:, int(width * 0.42):int(width * 0.78), :] = (
            arr[:, int(width * 0.42):int(width * 0.78), :] * 0.08
        ).astype(np.uint8)
        for _ in range(14):
            y_line = int(rng.integers(int(height * 0.14), int(height * 0.86)))
            thick = int(rng.integers(2, 7))
            x_a = int(rng.integers(0, int(width * 0.4)))
            x_b = int(rng.integers(int(width * 0.55), width))
            arr[y_line:y_line + thick, x_a:x_b, :] = on_rgb
        # Add dead pixel blocks across digit region
        for _ in range(8):
            rx = int(rng.integers(int(width * 0.10), int(width * 0.80)))
            ry = int(rng.integers(int(height * 0.18), int(height * 0.72)))
            rw = int(rng.integers(24, 90))
            rh = int(rng.integers(18, 60))
            arr[ry:ry + rh, rx:rx + rw, :] = bg_rgb
        img = Image.fromarray(arr, mode="RGB")

    return img


# ---------------------------------------------------------------------------
# Public high-res texture renderers (shared between USD and InstrumentSimulator)
# ---------------------------------------------------------------------------
def render_temperature_dial(
    size_px: int = 1024,
    *,
    with_needle: bool = False,
    value: float | None = None,
    defect: str | None = None,
    defect_seed: int = 0,
    station_tag: str = "",
) -> Image.Image:
    """Render the WIKA/Ashcroft analog temperature dial (0..120 °C, 225° start, 270° CW).

    When `with_needle=False`, generates the crisp 1024x1024 USD dial face texture
    (the 3D needle lives under `NeedlePivot` in USD).
    When `with_needle=True`, draws the exact vivid red needle (#D91E18) and dark hub
    cap matching Contract 1 §3.
    """
    ss = 2
    S = int(size_px) * ss
    c = S / 2.0
    R = S / 2.0

    # Matte light industrial dial face #F2F4F0
    img = Image.new("RGB", (S, S), (242, 244, 240))
    draw = ImageDraw.Draw(img)

    # Subtle outer dial border rings (inside R_dial)
    draw.ellipse([c - 0.985 * R, c - 0.985 * R, c + 0.985 * R, c + 0.985 * R],
                 outline=(192, 198, 194), width=max(2, int(0.008 * R)))
    draw.ellipse([c - 0.955 * R, c - 0.955 * R, c + 0.955 * R, c + 0.955 * R],
                 outline=(140, 148, 144), width=max(2, int(0.004 * R)))

    def math_angle_deg(val: float) -> float:
        # Contract 1: angle_deg = 225.0 - 270.0 * value / 120.0 (0°=+u right, 90°=+v up)
        return 225.0 - 270.0 * (float(val) / 120.0)

    def pt(angle_deg: float, radius: float) -> tuple[float, float]:
        rad = math.radians(angle_deg)
        return (c + radius * math.cos(rad), c - radius * math.sin(rad))

    # Color arc along outer rim (r in [0.895, 0.945] * R) -> cleanly outside needle r <= 0.814 * R!
    # PIL arc uses clockwise degrees from 3 o'clock (0° right, 90° down, 180° left, 270° up).
    # Conversion from math_angle_deg (CCW from 3 o'clock): pil_deg = -math_angle_deg
    r_arc = 0.945 * R
    arc_w = int(0.050 * R)
    arc_box = [c - r_arc, c - r_arc, c + r_arc, c + r_arc]

    def draw_band(v0: float, v1: float, rgb: tuple[int, int, int]) -> None:
        # As value increases clockwise, pil_deg increases!
        a0 = -math_angle_deg(v0)
        a1 = -math_angle_deg(v1)
        draw.arc(arc_box, start=a0, end=a1, fill=rgb, width=arc_w)

    # Distinct outer zone band with slightly muted crimson so vivid red #D91E18 needle dominates inside r<=0.82R
    draw_band(0.0, 65.0, (44, 156, 74))     # green norm
    draw_band(65.0, 80.0, (226, 158, 24))   # amber warn
    draw_band(80.0, 120.0, (176, 56, 52))   # red alarm arc

    # Crisp dark scale track along inner edge of color arc
    r_track = 0.892 * R
    track_box = [c - r_track, c - r_track, c + r_track, c + r_track]
    draw.arc(track_box, start=-math_angle_deg(0.0), end=-math_angle_deg(120.0),
             fill=(24, 28, 30), width=max(3, int(0.008 * R)))

    # Major (every 10°C), medium (every 5°C), and minor (every 2°C) ticks
    r_out = 0.892 * R
    for val in range(0, 121, 2):
        ang = math_angle_deg(val)
        rad = math.radians(ang)
        ux, uy = math.cos(rad), -math.sin(rad)  # radial unit vector in image coords
        px, py = -uy, ux
        if val % 10 == 0:
            t_len, t_w = 0.125 * R, 0.022 * R
            ink = (18, 22, 24)
        elif val % 5 == 0:
            t_len, t_w = 0.085 * R, 0.013 * R
            ink = (36, 42, 44)
        else:
            t_len, t_w = 0.052 * R, 0.008 * R
            ink = (70, 76, 80)
        r0 = r_out - t_len
        hw = t_w * 0.5
        poly = [
            (c + ux * r0 + px * hw, c + uy * r0 + py * hw),
            (c + ux * r_out + px * hw, c + uy * r_out + py * hw),
            (c + ux * r_out - px * hw, c + uy * r_out - py * hw),
            (c + ux * r0 - px * hw, c + uy * r0 - py * hw),
        ]
        draw.polygon(poly, fill=ink)

    # Crisp bold numerals every 20°C (plus 10°C smaller? No, all 0,10,20..120 clean & readable!)
    num_font = load_font(int(0.102 * R), bold=True)
    r_num = 0.635 * R
    for val in range(0, 121, 10):
        # Print every 10°C cleanly; slightly compact for 3-digit 100/110/120
        f = num_font if val < 100 else load_font(int(0.090 * R), bold=True)
        ang = math_angle_deg(val)
        draw.text(pt(ang, r_num), str(val), fill=(18, 22, 26), font=f, anchor="mm")

    # Manufacturer & engineering dial markings in upper/lower free zones
    brand_font = load_font(int(0.052 * R), bold=True)
    sub_font = load_font(int(0.036 * R), bold=False)
    draw.text((c, c - 0.27 * R), "WIKA", fill=(28, 62, 110), font=brand_font, anchor="mm")
    draw.text((c, c - 0.19 * R), "CL 1.0 • EN 13190", fill=(95, 102, 108), font=sub_font, anchor="mm")

    unit_font = load_font(int(0.105 * R), bold=True)
    draw.text((c, c + 0.34 * R), "TEMP °C", fill=(22, 26, 30), font=unit_font, anchor="mm")
    if station_tag:
        draw.text((c, c + 0.50 * R), station_tag, fill=(85, 92, 98), font=load_font(int(0.055 * R), bold=True), anchor="mm")
    else:
        draw.text((c, c + 0.50 * R), "BIMETAL • IP65", fill=(100, 106, 112), font=sub_font, anchor="mm")

    # Small end-stop pin near 0°C
    sx, sy = pt(232.0, 0.72 * R)
    pr = 0.015 * R
    draw.ellipse([sx - pr, sy - pr, sx + pr, sy + pr], fill=(70, 74, 78), outline=(30, 34, 38), width=2)

    if with_needle and value is not None:
        if defect == "display_defect":
            # Broken/shattered glass + snapped short needle stump
            rng = np.random.default_rng(defect_seed)
            # Short bent dark stub (no vivid red needle)
            draw.polygon([
                (c - 0.02 * R, c),
                (c + 0.02 * R, c),
                (c + 0.05 * R, c + 0.18 * R),
                (c - 0.01 * R, c + 0.19 * R),
            ], fill=(75, 78, 82))
            # Spider-web crack lines across frosted glass
            cx_cr = c + rng.uniform(-0.18, 0.18) * R
            cy_cr = c + rng.uniform(-0.18, 0.18) * R
            for k in range(14):
                ang = k * (math.tau / 14.0) + rng.uniform(-0.18, 0.18)
                x2 = cx_cr + math.cos(ang) * R * 1.1
                y2 = cy_cr + math.sin(ang) * R * 1.1
                draw.line([(cx_cr, cy_cr), (x2, y2)], fill=(215, 222, 228), width=max(4, int(0.012 * R)))
                draw.line([(cx_cr, cy_cr), (x2, y2)], fill=(55, 62, 68), width=max(2, int(0.005 * R)))
            for rad_f in (0.18, 0.36, 0.58):
                rr = rad_f * R
                draw.ellipse([cx_cr - rr, cy_cr - rr, cx_cr + rr, cy_cr + rr],
                             outline=(110, 118, 124), width=max(2, int(0.006 * R)))
        else:
            ang = math_angle_deg(max(0.0, min(120.0, float(value))))
            rad = math.radians(ang)
            ux, uy = math.cos(rad), -math.sin(rad)
            px, py = -uy, ux

            # Tip reaches r = 0.118 / 0.145 = 0.8138 * R (exact Contract 1)
            r_tip = (0.118 / 0.145) * R
            r_tail = 0.185 * R
            w_hub = 0.040 * R
            w_tip = 0.010 * R
            w_tail = 0.032 * R

            # Soft drop shadow under needle
            sh_dx, sh_dy = 0.012 * R, 0.018 * R
            needle_pts = [
                (c + ux * r_tip + px * w_tip, c + uy * r_tip + py * w_tip),
                (c + px * w_hub, c + py * w_hub),
                (c - ux * r_tail + px * w_tail, c - uy * r_tail + py * w_tail),
                (c - ux * r_tail - px * w_tail, c - uy * r_tail - py * w_tail),
                (c - px * w_hub, c - py * w_hub),
                (c + ux * r_tip - px * w_tip, c + uy * r_tip - py * w_tip),
            ]
            shadow_pts = [(x + sh_dx, y + sh_dy) for x, y in needle_pts]
            draw.polygon(shadow_pts, fill=(195, 198, 194))
            # Vivid red needle #D91E18 (217, 30, 24)
            draw.polygon(needle_pts, fill=(217, 30, 24))

        # Dark anodized center hub cap (r = 0.014 / 0.145 = 0.0966 * R)
        r_cap = (0.014 / 0.145) * R
        draw.ellipse([c - r_cap, c - r_cap, c + r_cap, c + r_cap],
                     fill=(28, 32, 36), outline=(72, 78, 84), width=max(2, int(0.008 * R)))
        r_inner_cap = r_cap * 0.45
        draw.ellipse([c - r_inner_cap, c - r_inner_cap, c + r_inner_cap, c + r_inner_cap],
                     fill=(54, 60, 66))

    return img.resize((int(size_px), int(size_px)), Image.Resampling.LANCZOS)


def render_gas_screen(
    value: float,
    *,
    width: int = 1024,
    height: int = 512,
    defect: str | None = None,
    defect_seed: int = 0,
) -> Image.Image:
    """Render Honeywell/Dräger CH4 % LEL 1024x512 OLED screen per Contract 1 §3."""
    val = max(0.0, min(50.0, float(value)))
    status = classify_threshold("gas", val)
    color_map = {
        "normal": ((52, 245, 136), "OK"),       # #34F588 emerald
        "warning": ((255, 190, 46), "WARN"),    # #FFBE2E amber
        "alarm": ((255, 59, 48), "ALARM"),      # #FF3B30 scarlet
    }
    on_rgb, badge = color_map[status]
    text = f"{val:04.1f}"  # XX.X e.g. "02.4", "15.0", "28.5"
    digits = [text[0], text[1], text[3]]
    return _draw_oled_display(
        width=width,
        height=height,
        bg_rgb=(11, 19, 22),        # #0B1316
        off_rgb=(20, 32, 36),       # subtle ghost <= 12% of active
        on_rgb=on_rgb,
        header_text="CH4 GAS",
        unit_text="% LEL",
        digits=digits,
        decimal_after_idx=1,
        bar_fraction=val / 50.0,
        bar_rgb=on_rgb,
        status_badge=badge,
        defect=defect,
        defect_seed=defect_seed,
    )


def render_humidity_screen(
    value: float,
    *,
    width: int = 1024,
    height: int = 512,
    defect: str | None = None,
    defect_seed: int = 0,
) -> Image.Image:
    """Render Vaisala/Testo Humidity % RH 1024x512 OLED screen per Contract 1 §3."""
    val = max(0.0, min(99.9, float(value)))
    status = classify_threshold("humidity", val)
    badge = {"normal": "NORM", "warning": "WARN", "alarm": "HIGH" if val > 75.0 else "LOW"}[status]
    bar_rgb = {"normal": (102, 240, 255), "warning": (255, 190, 46), "alarm": (255, 82, 72)}[status]
    text = f"{val:04.1f}"  # XX.X e.g. "48.2"
    digits = [text[0], text[1], text[3]]
    return _draw_oled_display(
        width=width,
        height=height,
        bg_rgb=(12, 23, 26),        # #0C171A
        off_rgb=(20, 35, 40),       # subtle ghost <= 12% of active
        on_rgb=(102, 240, 255),     # #66F0FF cyan-white
        header_text="HUMIDITY",
        unit_text="% RH",
        digits=digits,
        decimal_after_idx=1,
        bar_fraction=val / 100.0,
        bar_rgb=bar_rgb,
        status_badge=badge,
        defect=defect,
        defect_seed=defect_seed,
    )


def render_co2_screen(
    value: float,
    *,
    width: int = 1024,
    height: int = 512,
    defect: str | None = None,
    defect_seed: int = 0,
) -> Image.Image:
    """Render NDIR CO2 ppm 1024x512 OLED screen (4-digit right-aligned) per Contract 1 §3."""
    val = int(round(max(300.0, min(5000.0, float(value)))))
    status = classify_threshold("carbon_dioxide", float(val))
    badge = {"normal": "AIR OK", "warning": "VENT", "alarm": "ALARM"}[status]
    bar_rgb = {"normal": (78, 224, 152), "warning": (255, 190, 46), "alarm": (255, 68, 60)}[status]
    text = f"{val:4d}"  # right-aligned 4 slots, e.g. " 510", "1480"
    digits = list(text)
    return _draw_oled_display(
        width=width,
        height=height,
        bg_rgb=(11, 16, 24),        # #0B1018
        off_rgb=(20, 28, 38),       # subtle ghost <= 12% of active
        on_rgb=(240, 247, 255),     # #F0F7FF ice white
        header_text="CO2 NDIR",
        unit_text="ppm",
        digits=digits,
        decimal_after_idx=None,
        bar_fraction=(val - 300.0) / 4700.0,
        bar_rgb=bar_rgb,
        status_badge=badge,
        defect=defect,
        defect_seed=defect_seed,
    )


@lru_cache(maxsize=32)
def render_apriltag_plate(tag_id: int, total_px: int = 760) -> Image.Image:
    """Render exact OpenCV AprilTag (DICT_APRILTAG_36h11) inside Contract 1 quiet zone.

    Total plane is 0.190 x 0.190 m; inner black marker square is 0.150 x 0.150 m.
    Default total_px = 760 -> inner marker = 600 px, quiet zone border = 80 px per side.
    """
    if not (1 <= int(tag_id) <= 16):
        raise ValueError(f"AprilTag ID must be in 1..16, got {tag_id}")
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    inner_px = int(round(total_px * (APRILTAG_INNER_SIZE_M / APRILTAG_QUIET_SIZE_M)))
    # Ensure exact multiple of 10 (tag36h11 with borderBits=1 is 10x10 cells) when possible
    inner_px = max(100, (inner_px // 10) * 10)
    margin = (total_px - inner_px) // 2
    marker = cv2.aruco.generateImageMarker(aruco_dict, int(tag_id), inner_px, borderBits=1)
    # Matte bright white quiet zone (#F2F3F0) to avoid glare clipping while giving crisp contrast
    canvas = np.full((total_px, total_px), 242, dtype=np.uint8)
    canvas[margin:margin + inner_px, margin:margin + inner_px] = np.where(marker > 127, 242, 16).astype(np.uint8)
    rgb = np.stack([canvas, canvas, canvas], axis=-1)
    return Image.fromarray(rgb, mode="RGB")


def _brushed_metal_bg(width: int, height: int, base_rgb: tuple[int, int, int], seed: int) -> Image.Image:
    """Generate a subtle horizontal brushed-metal texture for nameplates."""
    rng = np.random.default_rng(seed)
    base = np.zeros((height, width, 3), dtype=np.float32)
    base[:, :, 0] = base_rgb[0]
    base[:, :, 1] = base_rgb[1]
    base[:, :, 2] = base_rgb[2]
    # Horizontal brushed streaks + gentle vertical gradient
    streaks = rng.normal(0.0, 4.5, size=(height, 1, 1))
    fine = rng.normal(0.0, 2.0, size=(height, width, 1))
    grad = np.linspace(10.0, -10.0, height, dtype=np.float32)[:, None, None]
    arr = np.clip(base + streaks + fine + grad, 0, 255).astype(np.uint8)
    return Image.fromarray(arr, mode="RGB")


@lru_cache(maxsize=32)
def render_station_plate(station_id: str, width: int = 1040, height: int = 240) -> Image.Image:
    """Render left brushed-steel station nameplate `STATION <ID>` (0.52 x 0.12 m)."""
    seed = int(hashlib.md5(f"plate:{station_id}".encode()).hexdigest()[:8], 16)
    img = _brushed_metal_bg(width, height, (46, 54, 62), seed)
    draw = ImageDraw.Draw(img)

    # Chamfered metallic frame
    draw.rectangle([4, 4, width - 5, height - 5], outline=(145, 158, 170), width=5)
    draw.rectangle([14, 14, width - 15, height - 15], outline=(78, 90, 102), width=2)

    # Left amber/steel accent bar
    draw.rectangle([22, 24, 44, height - 24], fill=(232, 168, 23))

    # 4 corner stainless rivets
    for rx, ry in ((34, 34), (width - 34, 34), (34, height - 34), (width - 34, height - 34)):
        if rx < 50:
            continue
        draw.ellipse([rx - 10, ry - 10, rx + 10, ry + 10], fill=(160, 170, 180), outline=(28, 32, 36), width=2)
        draw.line([(rx - 6, ry - 4), (rx + 6, ry + 4)], fill=(55, 62, 68), width=2)

    main_font = load_font(int(height * 0.44), bold=True)
    sub_font = load_font(int(height * 0.15), bold=True)
    draw.text((74, int(height * 0.42)), f"STATION {station_id}", fill=(240, 245, 250), font=main_font, anchor="lm")
    tag_id = STATION_TAG_IDS.get(station_id, 0)
    draw.text((74, int(height * 0.78)), f"INSPECTION PANEL  •  APRILTAG 36H11 #{tag_id:02d}",
              fill=(172, 186, 198), font=sub_font, anchor="lm")
    return img


@lru_cache(maxsize=32)
def render_zone_badge(zone_code: str, station_id: str, width: int = 1040, height: int = 240) -> Image.Image:
    """Render right zone & industrial safety badge (0.52 x 0.12 m)."""
    meta = ZONE_META.get(zone_code, ZONE_META["receiving"])
    seed = int(hashlib.md5(f"zone:{zone_code}:{station_id}".encode()).hexdigest()[:8], 16)
    img = _brushed_metal_bg(width, height, meta["badge_bg"], seed)
    draw = ImageDraw.Draw(img)
    accent = meta["accent"]

    # Outer border + hazard accent header stripe
    draw.rectangle([4, 4, width - 5, height - 5], outline=(135, 148, 160), width=5)
    draw.rectangle([16, 16, width - 16, 62], fill=accent)

    # Subtle hazard diagonal notches on far right of header
    for k in range(5):
        x0 = width - 160 + k * 28
        draw.polygon([(x0, 16), (x0 + 14, 16), (x0 + 2, 62), (x0 - 12, 62)], fill=(24, 28, 32))

    hdr_font = load_font(int(height * 0.15), bold=True)
    title_font = load_font(int(height * 0.30), bold=True)
    sub_font = load_font(int(height * 0.145), bold=True)

    draw.text((34, 39), f"{meta['code']}  •  SAFETY INSPECTION BAY", fill=(18, 22, 26), font=hdr_font, anchor="lm")
    draw.text((34, int(height * 0.52)), meta["en"], fill=(242, 246, 250), font=title_font, anchor="lm")
    draw.text((34, int(height * 0.80)), f"{meta['ru']}  •  PPE & AUTONOMOUS ROBOT ZONE",
              fill=(175, 192, 206), font=sub_font, anchor="lm")

    # Small circular safety icon on bottom right
    icx, icy, ir = width - 78, int(height * 0.64), 40
    draw.ellipse([icx - ir, icy - ir, icx + ir, icy + ir], fill=accent, outline=(240, 245, 250), width=4)
    # Exclamation / checkmark industrial emblem
    draw.rectangle([icx - 5, icy - 22, icx + 5, icy + 6], fill=(18, 22, 26))
    draw.ellipse([icx - 6, icy + 13, icx + 6, icy + 25], fill=(18, 22, 26))
    return img


@lru_cache(maxsize=128)
def render_instrument_id_plate(
    instrument_id: str,
    accent_rgb: tuple[int, int, int] = (200, 212, 222),
    width: int = 512,
    height: int = 144,
) -> Image.Image:
    """Render a compact anodized metallic instrument ID nameplate (e.g. `R01T`)."""
    img = _brushed_metal_bg(width, height, (30, 36, 42), abs(hash(instrument_id)) % (2**31))
    draw = ImageDraw.Draw(img)
    draw.rectangle([3, 3, width - 4, height - 4], outline=(118, 130, 142), width=4)
    draw.rectangle([12, 14, 28, height - 14], fill=accent_rgb)
    # Two micro rivets
    for rx in (width - 28,):
        for ry in (30, height - 30):
            draw.ellipse([rx - 7, ry - 7, rx + 7, ry + 7], fill=(140, 150, 160), outline=(22, 26, 30), width=2)
    font = load_font(int(height * 0.58), bold=True, mono=True)
    draw.text((width * 0.50, height * 0.52), instrument_id, fill=(242, 246, 250), font=font, anchor="mm")
    return img


@lru_cache(maxsize=64)
def render_industrial_sign(
    text: str,
    subtext: str = "",
    theme: str = "dark",
    width: int = 1024,
    height: int = 256,
) -> Image.Image:
    """Render a crisp enamel/metallic industrial wall or equipment sign (no pixel font!)."""
    themes = {
        "dark": ((26, 34, 42), (242, 246, 250), (232, 168, 23)),
        "safety": ((230, 168, 20), (18, 22, 26), (22, 26, 30)),
        "charge": ((18, 52, 60), (240, 250, 248), (52, 245, 136)),
        "electrical": ((36, 40, 44), (244, 246, 248), (236, 118, 26)),
        "water": ((20, 56, 72), (240, 248, 252), (62, 184, 226)),
        "air": ((26, 48, 70), (240, 248, 255), (96, 182, 240)),
    }
    bg, fg, accent = themes.get(theme, themes["dark"])
    seed = int(hashlib.md5(f"sign:{text}:{theme}".encode()).hexdigest()[:8], 16)
    img = _brushed_metal_bg(width, height, bg, seed)
    draw = ImageDraw.Draw(img)

    draw.rectangle([5, 5, width - 6, height - 6], outline=(165, 178, 190), width=6)
    draw.rectangle([16, 16, width - 16, 34], fill=accent)
    draw.rectangle([16, height - 34, width - 16, height - 16], fill=accent)

    # Fit main text cleanly
    font_px = int(height * (0.42 if not subtext else 0.34))
    font = load_font(font_px, bold=True)
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = bbox[2] - bbox[0]
    if tw > width * 0.86:
        font = load_font(max(24, int(font_px * (width * 0.86) / max(1, tw))), bold=True)

    cy = height * (0.50 if not subtext else 0.43)
    draw.text((width * 0.5, cy), text, fill=fg, font=font, anchor="mm")
    if subtext:
        sfont = load_font(int(height * 0.14), bold=True)
        draw.text((width * 0.5, height * 0.72), subtext, fill=accent, font=sfont, anchor="mm")
    return img


@lru_cache(maxsize=32)
def render_floor_pad_decal(
    text: str,
    subtitle: str = "",
    style: str = "station",
    size_px: int = 1024,
) -> Image.Image:
    """Render a crisp painted industrial floor pad marking (station bay or GO2 CHARGE dock)."""
    # Transparent-like dark concrete matched alpha (RGB on concrete-friendly matte with crisp white/cyan paint)
    # Using RGBA so USD alpha/opacity or clean blended concrete works seamlessly
    if style == "charge":
        bg = (46, 54, 58)
        border = (52, 232, 136)
        accent = (232, 172, 24)
    else:
        bg = (68, 76, 80)
        border = (224, 230, 228)
        accent = (232, 176, 28)

    img = Image.new("RGBA", (size_px, size_px), (bg[0], bg[1], bg[2], 0))
    draw = ImageDraw.Draw(img)
    m = int(size_px * 0.04)
    bw = max(8, int(size_px * 0.032))

    # Crisp outer painted border frame
    draw.rectangle([m, m, size_px - m, size_px - m], outline=(*border, 235), width=bw)

    if style == "charge":
        # Hazard corner chevrons + docking alignment arrow + GO2 CHARGE stencil
        inner = m + bw + int(size_px * 0.03)
        draw.rectangle([inner, inner, size_px - inner, size_px - inner],
                       outline=(*accent, 210), width=max(5, bw // 2))
        # Alignment chevrons pointing toward charger (-Y / bottom of decal)
        cx = size_px * 0.5
        for k, y_frac in enumerate((0.22, 0.36)):
            cy = size_px * y_frac
            span = size_px * 0.18
            thick = size_px * 0.038
            pts = [
                (cx - span, cy - span * 0.45),
                (cx, cy + span * 0.25),
                (cx + span, cy - span * 0.45),
                (cx + span, cy - span * 0.45 + thick),
                (cx, cy + span * 0.25 + thick),
                (cx - span, cy - span * 0.45 + thick),
            ]
            draw.polygon(pts, fill=(*border, 230))
        f_main = load_font(int(size_px * 0.13), bold=True)
        draw.text((cx, size_px * 0.65), text, fill=(242, 248, 246, 245), font=f_main, anchor="mm")
        if subtitle:
            f_sub = load_font(int(size_px * 0.068), bold=True)
            draw.text((cx, size_px * 0.80), subtitle, fill=(*accent, 240), font=f_sub, anchor="mm")
    else:
        # Clean industrial station stop pad: corner L-brackets + bold station ID stencil
        f_main = load_font(int(size_px * 0.30), bold=True)
        draw.text((size_px * 0.5, size_px * 0.47), text, fill=(238, 242, 240, 240), font=f_main, anchor="mm")
        f_sub = load_font(int(size_px * 0.075), bold=True)
        sub = subtitle or "INSPECTION STOP"
        draw.text((size_px * 0.5, size_px * 0.76), sub, fill=(*accent, 225), font=f_sub, anchor="mm")
        # Subtle center crosshair tick marks
        cx, cy = size_px // 2, size_px // 2
        for x0, y0, x1, y1 in (
            (cx, m + bw + 8, cx, m + bw + 44),
            (cx, size_px - m - bw - 44, cx, size_px - m - bw - 8),
            (m + bw + 8, cy, m + bw + 44, cy),
            (size_px - m - bw - 44, cy, size_px - m - bw - 8, cy),
        ):
            draw.line([(x0, y0), (x1, y1)], fill=(*border, 210), width=max(5, bw // 2))
    return img


# ---------------------------------------------------------------------------
# Extra instrument high-res texture renderers (used by factory_v2_extras.py)
# ---------------------------------------------------------------------------
def render_extra_analog_dial(
    limits: tuple[float, ...],
    unit: str,
    title: str,
    *,
    is_ammeter: bool = False,
    size_px: int = 1024,
) -> Image.Image:
    """Render a crisp high-res analog dial face for extra instruments (no pixel font!)."""
    ss = 2
    if is_ammeter:
        W, H = int(size_px) * ss, int(size_px * 0.66) * ss
        img = Image.new("RGB", (W, H), (242, 244, 240))
        draw = ImageDraw.Draw(img)
        cx, cy = W * 0.5, H * 0.80
        R = W * 0.40
        start_deg, sweep_deg = 160.0, 140.0
        draw.rectangle([10, 10, W - 11, H - 11], outline=(90, 98, 104), width=8)
    else:
        W = H = int(size_px) * ss
        img = Image.new("RGB", (W, H), (242, 244, 240))
        draw = ImageDraw.Draw(img)
        cx, cy = W * 0.5, H * 0.5
        R = W * 0.5
        start_deg, sweep_deg = 225.0, 270.0
        draw.ellipse([cx - 0.97 * R, cy - 0.97 * R, cx + 0.97 * R, cy + 0.97 * R],
                     outline=(155, 162, 166), width=max(3, int(0.008 * R)))

    low, high = float(limits[0]), float(limits[-1])

    def val_angle(v: float) -> float:
        return start_deg - sweep_deg * (v - low) / (high - low)

    r_out = 0.88 * R
    # Color highlight on upper 25% red zone
    warn_v = low + 0.78 * (high - low)
    arc_box = [cx - r_out, cy - r_out, cx + r_out, cy + r_out]
    draw.arc(arc_box, start=-val_angle(warn_v), end=-val_angle(high),
             fill=(198, 42, 38), width=max(8, int(0.045 * R)))
    draw.arc(arc_box, start=-val_angle(low), end=-val_angle(high),
             fill=(24, 28, 32), width=max(4, int(0.009 * R)))

    # Ticks (major at limits + 4 subdivisions between each)
    n_major = len(limits) - 1
    total_sub = n_major * 5
    for i in range(total_sub + 1):
        v = low + (high - low) * (i / total_sub)
        ang = val_angle(v)
        rad = math.radians(ang)
        ux, uy = math.cos(rad), -math.sin(rad)
        px, py = -uy, ux
        is_maj = (i % 5 == 0)
        t_len = (0.125 if is_maj else 0.065) * R
        t_w = (0.022 if is_maj else 0.009) * R
        r0 = r_out - t_len
        hw = t_w * 0.5
        draw.polygon([
            (cx + ux * r0 + px * hw, cy + uy * r0 + py * hw),
            (cx + ux * r_out + px * hw, cy + uy * r_out + py * hw),
            (cx + ux * r_out - px * hw, cy + uy * r_out - py * hw),
            (cx + ux * r0 - px * hw, cy + uy * r0 - py * hw),
        ], fill=(18, 22, 26))

    num_font = load_font(int(0.095 * R), bold=True)
    r_num = 0.64 * R
    for v in limits:
        ang = val_angle(float(v))
        rad = math.radians(ang)
        tx, ty = cx + r_num * math.cos(rad), cy - r_num * math.sin(rad)
        lbl = str(int(v)) if float(v).is_integer() else f"{v:g}"
        draw.text((tx, ty), lbl, fill=(18, 22, 26), font=num_font, anchor="mm")

    t_font = load_font(int(0.088 * R), bold=True)
    u_font = load_font(int(0.105 * R), bold=True)
    if is_ammeter:
        draw.text((cx, H * 0.62), title, fill=(45, 52, 58), font=t_font, anchor="mm")
        draw.text((W * 0.84, H * 0.78), unit, fill=(18, 22, 26), font=u_font, anchor="mm")
        return img.resize((int(size_px), int(size_px * 0.66)), Image.Resampling.LANCZOS)
    else:
        draw.text((cx, cy + 0.30 * R), title, fill=(48, 56, 62), font=t_font, anchor="mm")
        draw.text((cx, cy + 0.48 * R), unit, fill=(18, 22, 26), font=u_font, anchor="mm")
        return img.resize((int(size_px), int(size_px)), Image.Resampling.LANCZOS)


def render_extra_digital_screen(
    title: str,
    lines: list[tuple[str, str]],
    *,
    width: int = 1024,
    height: int = 512,
    accent_rgb: tuple[int, int, int] = (72, 236, 152),
) -> Image.Image:
    """Render a crisp digital OLED screen for extra instruments (flow, scale, V/Hz meter)."""
    img = Image.new("RGB", (width, height), (11, 20, 24))
    draw = ImageDraw.Draw(img)
    draw.rectangle([4, 4, width - 5, height - 5], outline=(38, 60, 68), width=4)
    hdr_font = load_font(int(height * 0.11), bold=True)
    draw.text((width * 0.06, height * 0.10), title, fill=(165, 192, 204), font=hdr_font, anchor="lm")
    draw.line([(int(width * 0.04), int(height * 0.18)), (int(width * 0.96), int(height * 0.18))],
              fill=(34, 54, 62), width=3)

    if len(lines) == 1:
        val_txt, unit_txt = lines[0]
        v_font = load_font(int(height * 0.44), bold=True, mono=True)
        u_font = load_font(int(height * 0.14), bold=True)
        draw.text((width * 0.50, height * 0.53), val_txt, fill=accent_rgb, font=v_font, anchor="mm")
        draw.text((width * 0.50, height * 0.84), unit_txt, fill=(215, 228, 236), font=u_font, anchor="mm")
    else:
        v_font = load_font(int(height * 0.27), bold=True, mono=True)
        u_font = load_font(int(height * 0.15), bold=True)
        ys = [height * 0.42, height * 0.76]
        for (val_txt, unit_txt), yc in zip(lines[:2], ys):
            draw.text((width * 0.64, yc), val_txt, fill=accent_rgb, font=v_font, anchor="rm")
            draw.text((width * 0.70, yc), unit_txt, fill=(210, 224, 234), font=u_font, anchor="lm")
        draw.line([(int(width * 0.08), int(height * 0.59)), (int(width * 0.92), int(height * 0.59))],
                  fill=(28, 46, 54), width=2)
    return img


def render_tank_level_scale(width: int = 512, height: int = 1024) -> Image.Image:
    """Render a crisp calibrated percentage scale faceplate for the tank sight-glass gauge."""
    img = Image.new("RGB", (width, height), (30, 38, 44))
    draw = ImageDraw.Draw(img)
    draw.rectangle([6, 6, width - 7, height - 7], outline=(140, 152, 162), width=6)
    draw.text((width * 0.5, height * 0.07), "LEVEL %", fill=(238, 244, 248),
              font=load_font(int(width * 0.13), bold=True), anchor="mm")
    n_font = load_font(int(width * 0.115), bold=True)
    # Match sight-glass vertical range
    y_bot, y_top = height * 0.88, height * 0.16
    for pct in range(0, 101, 5):
        y = y_bot - (pct / 100.0) * (y_bot - y_top)
        is_maj = (pct % 25 == 0)
        x1 = width * 0.48
        x0 = x1 - (width * 0.14 if is_maj else width * 0.07)
        draw.line([(x0, y), (x1, y)], fill=(235, 240, 244), width=6 if is_maj else 3)
        if is_maj:
            draw.text((width * 0.30, y), str(pct), fill=(240, 245, 250), font=n_font, anchor="rm")
    return img


# ---------------------------------------------------------------------------
# InstrumentSimulator & strictly isolated TruthProvider (Contract 1 §6)
# ---------------------------------------------------------------------------
def _det_rng(seed: int, *parts: Any) -> np.random.Generator:
    payload = "|".join(str(p) for p in (seed, *parts)).encode("utf-8")
    digest = hashlib.blake2b(payload, digest_size=8).digest()
    return np.random.default_rng(int.from_bytes(digest, "little"))


class InstrumentSimulator:
    """Deterministic dynamic simulator & photorealistic station frame synthesizer."""

    def __init__(
        self,
        seed: int = 42,
        mode: str = "normal",
        run_index: int = 0,
        defects: dict[str, str] | None = None,
    ) -> None:
        if mode not in VALID_MODES:
            raise ValueError(f"Unsupported mode {mode!r}; expected one of {VALID_MODES}")
        self.seed = int(seed)
        self.mode = mode
        self.run_index = int(run_index)
        self._defects: dict[str, str] = {}
        self._overrides: dict[str, float] = {}
        if defects:
            for inst_id, defect in defects.items():
                self.set_defect(inst_id, defect)

        self._values: dict[str, float] = {}
        self._regenerate_values()

    # -- Public mutation API per Contract 1 §6 --
    def set_defect(self, instrument_id: str, defect: str | None) -> None:
        self._validate_instrument_id(instrument_id)
        if defect is None:
            self._defects.pop(instrument_id, None)
            return
        if defect not in VALID_DEFECTS:
            raise ValueError(f"Unsupported defect {defect!r}; expected None or one of {VALID_DEFECTS}")
        self._defects[instrument_id] = defect

    def set_value_override(self, instrument_id: str, value: float) -> None:
        self._validate_instrument_id(instrument_id)
        suffix = instrument_id[-1]
        kind = INSTRUMENT_META[suffix]["type"]
        lo, hi = THRESHOLDS[kind]["scale"]
        val = max(lo, min(hi, float(value)))
        self._overrides[instrument_id] = round(val, 0) if suffix == "C" else round(val, 1)

    def set_run_index(self, run_index: int) -> None:
        """Advance or set patrol run index and deterministically update readings."""
        self.run_index = int(run_index)
        self._regenerate_values()

    @staticmethod
    def list_stations() -> list[str]:
        return [s.station_id for s in STATION_SPECS]

    @staticmethod
    def _validate_instrument_id(instrument_id: str) -> None:
        if len(instrument_id) != 4 or instrument_id[:3] not in STATION_BY_ID or instrument_id[3] not in INSTRUMENT_META:
            raise ValueError(f"Unknown instrument_id: {instrument_id!r}")

    def _compute_values(self, run_index: int) -> dict[str, float]:
        """Compute deterministic instrument readings according to (seed, mode, run_index)."""
        run_idx = int(run_index)
        values: dict[str, float] = {}

        if self.mode == "realistic":
            zone_shifts: dict[str, tuple[float, float, float, float]] = {}
            for zone_code in ZONE_META:
                z_rng = _det_rng(self.seed, "realistic_zone", zone_code, run_idx)
                zone_shifts[zone_code] = (
                    float(z_rng.uniform(-4.5, 4.5)),
                    float(z_rng.uniform(-0.9, 1.4)),
                    float(z_rng.uniform(-4.0, 4.0)),
                    float(z_rng.uniform(-65.0, 85.0)),
                )

            for spec in STATION_SPECS:
                base_t, base_g, base_h, base_c = spec.baseline
                zt, zg, zh, zc = zone_shifts.get(spec.zone, (0.0, 0.0, 0.0, 0.0))
                z_ranges = REALISTIC_ZONE_RANGES.get(spec.zone, REALISTIC_ZONE_RANGES["receiving"])
                rng = _det_rng(self.seed, "realistic_station", spec.station_id, run_idx)

                t = float(np.clip(base_t + zt + float(rng.uniform(-5.5, 5.5)), *z_ranges["T"]))
                g = float(np.clip(base_g + zg + float(rng.uniform(-1.2, 2.0)), *z_ranges["G"]))
                h = float(np.clip(base_h + zh + float(rng.uniform(-5.5, 5.5)), *z_ranges["H"]))
                c = float(np.clip(base_c + zc + float(rng.uniform(-80.0, 95.0)), *z_ranges["C"]))

                values[spec.station_id + "T"] = round(t, 1)
                values[spec.station_id + "G"] = round(g, 1)
                values[spec.station_id + "H"] = round(h, 1)
                values[spec.station_id + "C"] = float(int(round(c)))

            # Deterministically pick 2..4 instruments on DIFFERENT stations (1..2 alarms + 1..2 warnings)
            plan_rng = _det_rng(self.seed, "realistic_anomalies", run_idx)
            n_alarms = int(plan_rng.integers(1, 3))    # 1 or 2
            n_warnings = int(plan_rng.integers(1, 3))  # 1 or 2
            chosen_indices = plan_rng.choice(len(STATION_SPECS), size=n_alarms + n_warnings, replace=False)
            alarm_stations = [STATION_SPECS[int(i)].station_id for i in chosen_indices[:n_alarms]]
            warn_stations = [STATION_SPECS[int(i)].station_id for i in chosen_indices[n_alarms:]]

            alarm_suffixes = list(plan_rng.choice(["T", "G", "C"], size=n_alarms, replace=False))
            warn_suffixes = list(plan_rng.choice(["T", "G", "H", "C"], size=n_warnings, replace=False))

            for sid, suf in zip(alarm_stations, alarm_suffixes):
                if suf == "T":
                    values[sid + "T"] = round(float(plan_rng.uniform(86.0, 108.0)), 1)
                elif suf == "G":
                    values[sid + "G"] = round(float(plan_rng.uniform(22.0, 38.0)), 1)
                else:  # C
                    values[sid + "C"] = float(int(round(plan_rng.uniform(1650.0, 2600.0))))

            for sid, suf in zip(warn_stations, warn_suffixes):
                if suf == "T":
                    values[sid + "T"] = round(float(plan_rng.uniform(68.0, 78.0)), 1)
                elif suf == "G":
                    values[sid + "G"] = round(float(plan_rng.uniform(12.0, 18.0)), 1)
                elif suf == "H":
                    if float(plan_rng.random()) < 0.45:
                        values[sid + "H"] = round(float(plan_rng.uniform(21.5, 25.5)), 1)
                    else:
                        values[sid + "H"] = round(float(plan_rng.uniform(68.5, 73.5)), 1)
                else:  # C
                    values[sid + "C"] = float(int(round(plan_rng.uniform(1120.0, 1420.0))))
            return values

        mixed_rng = _det_rng(self.seed, "mixed_plan", run_idx)
        # In mixed mode, choose 3 warning stations and 3 alarm stations deterministically
        station_indices = np.arange(len(STATION_SPECS))
        mixed_rng.shuffle(station_indices)
        mixed_alarm_stations = {STATION_SPECS[i].station_id for i in station_indices[:3]}
        mixed_warn_stations = {STATION_SPECS[i].station_id for i in station_indices[3:7]}

        for spec in STATION_SPECS:
            base_t, base_g, base_h, base_c = spec.baseline
            rng = _det_rng(self.seed, spec.station_id, run_idx, self.mode)

            # Small deterministic per-run jitter around station baseline
            jt = float(rng.uniform(-3.0, 3.0))
            jg = float(rng.uniform(-0.8, 1.2))
            jh = float(rng.uniform(-3.5, 3.5))
            jc = float(rng.uniform(-45.0, 55.0))

            if self.mode == "normal":
                t = float(np.clip(base_t + jt, 18.0, 62.0))
                g = float(np.clip(base_g + jg, 0.4, 8.8))
                h = float(np.clip(base_h + jh, 33.0, 62.5))
                c = float(np.clip(base_c + jc, 390.0, 950.0))
            elif self.mode == "warning":
                t = float(rng.uniform(67.5, 78.0))
                g = float(rng.uniform(11.4, 18.8))
                h = float(rng.uniform(66.8, 73.8))
                c = float(rng.uniform(1060.0, 1440.0))
            elif self.mode == "alarm":
                t = float(rng.uniform(84.0, 114.0))
                g = float(rng.uniform(22.5, 44.0))
                h = float(rng.uniform(78.5, 95.5))
                c = float(rng.uniform(1680.0, 4200.0))
            elif self.mode == "drift":
                k = max(0, run_idx)
                t = float(np.clip(base_t + jt * 0.4 + k * 4.2, 16.0, 118.0))
                g = float(np.clip(base_g + jg * 0.3 + k * 2.4, 0.3, 49.0))
                h = float(np.clip(base_h + jh * 0.4 + k * 2.8, 22.0, 98.5))
                c = float(np.clip(base_c + jc * 0.4 + k * 145.0, 360.0, 4900.0))
            else:  # mixed
                t = float(np.clip(base_t + jt, 18.0, 62.0))
                g = float(np.clip(base_g + jg, 0.4, 8.8))
                h = float(np.clip(base_h + jh, 33.0, 62.5))
                c = float(np.clip(base_c + jc, 390.0, 950.0))
                if spec.station_id in mixed_alarm_stations:
                    pick = int(rng.integers(0, 4))
                    if pick == 0:
                        t = float(rng.uniform(85.0, 112.0))
                    elif pick == 1:
                        g = float(rng.uniform(23.0, 42.0))
                    elif pick == 2:
                        h = float(rng.uniform(79.0, 94.0))
                    else:
                        c = float(rng.uniform(1700.0, 3800.0))
                elif spec.station_id in mixed_warn_stations:
                    pick = int(rng.integers(0, 4))
                    if pick == 0:
                        t = float(rng.uniform(67.0, 78.0))
                    elif pick == 1:
                        g = float(rng.uniform(11.5, 18.5))
                    elif pick == 2:
                        h = float(rng.uniform(66.8, 73.8))
                    else:
                        c = float(rng.uniform(1080.0, 1440.0))

            values[spec.station_id + "T"] = round(t, 1)
            values[spec.station_id + "G"] = round(g, 1)
            values[spec.station_id + "H"] = round(h, 1)
            values[spec.station_id + "C"] = float(int(round(c)))
        return values

    def _regenerate_values(self) -> None:
        """Compute deterministic instrument readings according to (seed, mode, run_index)."""
        self._values = self._compute_values(self.run_index)

    def get_readings_map(self, run_index: int | None = None) -> dict[str, float]:
        """Return all 64 instrument readings `{inst_id: value}` for current or given run_index."""
        if run_index is None or int(run_index) == self.run_index:
            base = dict(self._values)
        else:
            base = self._compute_values(int(run_index))
        for inst_id, val in self._overrides.items():
            base[inst_id] = val
        return base

    def get_anomalies(self, run_index: int | None = None) -> list[dict[str, Any]]:
        """Return list of warning/alarm instruments with station, instrument_id, value, unit, status."""
        readings = self.get_readings_map(run_index=run_index)
        anomalies: list[dict[str, Any]] = []
        for spec in STATION_SPECS:
            for suffix in ("T", "G", "H", "C"):
                inst_id = f"{spec.station_id}{suffix}"
                meta = INSTRUMENT_META[suffix]
                val = float(readings[inst_id])
                status = classify_threshold(meta["type"], val)
                if status in ("warning", "alarm"):
                    anomalies.append({
                        "station": spec.station_id,
                        "station_id": spec.station_id,
                        "zone": spec.zone,
                        "instrument_id": inst_id,
                        "instrument_type": meta["type"],
                        "value": val,
                        "unit": meta["unit"],
                        "status": status,
                    })
        anomalies.sort(key=lambda item: (0 if item["status"] == "alarm" else 1, item["instrument_id"]))
        return anomalies

    def _effective_value(self, instrument_id: str) -> float:
        if instrument_id in self._overrides:
            return self._overrides[instrument_id]
        return self._values[instrument_id]

    def _effective_defect(self, instrument_id: str) -> str | None:
        return self._defects.get(instrument_id)

    # -- Photorealistic station panel synthesis --
    @staticmethod
    @lru_cache(maxsize=8)
    def _base_canvas_template(pad_x: int, pad_y: int, zone: str) -> Image.Image:
        """Build cached industrial hall backdrop + brushed panel backboard + mounting hardware."""
        full_w = CANONICAL_PANEL_W_PX + 2 * pad_x
        full_h = CANONICAL_PANEL_H_PX + 2 * pad_y
        rng = np.random.default_rng(1000 + abs(hash(zone)) % 997)

        # Industrial concrete/wall background behind the panel
        y_grid = np.linspace(0.0, 1.0, full_h, dtype=np.float32)[:, None]
        wall_base = np.zeros((full_h, full_w, 3), dtype=np.float32)
        wall_base[:, :, 0] = 92.0 - 24.0 * y_grid
        wall_base[:, :, 1] = 100.0 - 25.0 * y_grid
        wall_base[:, :, 2] = 104.0 - 24.0 * y_grid
        noise = rng.normal(0.0, 3.2, size=(full_h, full_w, 1))
        wall = np.clip(wall_base + noise, 0, 255).astype(np.uint8)
        img = Image.fromarray(wall, mode="RGB")
        draw = ImageDraw.Draw(img)

        # Subtle vertical industrial wall panel seams in backdrop
        for sx in range(0, full_w, 280):
            draw.line([(sx, 0), (sx, full_h)], fill=(66, 72, 76), width=3)

        # Steel support legs below panel
        ox, oy = pad_x + CANONICAL_ORIGIN_X, pad_y + CANONICAL_ORIGIN_Y
        for side_u in (-0.64, +0.64):
            lx = int(ox + side_u * PX_PER_M)
            draw.rectangle([lx - 42, int(oy + 455), lx + 42, full_h], fill=(38, 44, 50), outline=(22, 26, 30), width=3)

        # Panel backboard: u in [-0.84, +0.84], v in [-0.455, +0.495]
        px0 = int(ox - 0.84 * PX_PER_M)
        px1 = int(ox + 0.84 * PX_PER_M)
        py0 = int(oy - 0.495 * PX_PER_M)
        py1 = int(oy + 0.455 * PX_PER_M)

        # Drop shadow of backboard onto rear wall
        draw.rectangle([px0 + 14, py0 + 18, px1 + 18, py1 + 22], fill=(42, 48, 52))

        # Brushed dark metallic backboard surface
        bw, bh = px1 - px0, py1 - py0
        panel_tex = _brushed_metal_bg(bw, bh, (52, 64, 72), 2025)
        img.paste(panel_tex, (px0, py0))
        draw = ImageDraw.Draw(img)

        # Metallic perimeter bevel + bolt heads
        draw.rectangle([px0, py0, px1, py1], outline=(112, 126, 138), width=8)
        draw.rectangle([px0 + 12, py0 + 12, px1 - 12, py1 - 12], outline=(34, 42, 48), width=3)
        for bx in (px0 + 28, px1 - 28):
            for by in (py0 + 28, py1 - 28, (py0 + py1) // 2):
                draw.ellipse([bx - 9, by - 9, bx + 9, by + 9], fill=(142, 152, 162), outline=(24, 30, 34), width=2)

        # Horizontal DIN/bus mounting rail behind instruments & lower cable tray
        draw.rectangle([px0 + 24, int(oy - 24), px1 - 24, int(oy + 24)], fill=(72, 82, 90), outline=(36, 44, 50), width=2)
        draw.rectangle([px0 + 24, int(oy + 248), px1 - 24, int(oy + 272)], fill=(34, 40, 46), outline=(58, 66, 74), width=2)

        return img

    @staticmethod
    def _draw_missing_slot(draw: ImageDraw.ImageDraw, cx: int, cy: int, w: int, h: int) -> None:
        """Draw empty mounting bracket, 4 dark bolt holes, and loose cable plug when instrument is missing."""
        hw, hh = w // 2, h // 2
        # Faded clean mounting footprint on backboard
        draw.rectangle([cx - hw + 18, cy - hh + 24, cx + hw - 18, cy + hh - 24],
                       fill=(40, 48, 55), outline=(74, 84, 92), width=3)
        # Bare steel mounting bracket bars
        draw.rectangle([cx - hw + 44, cy - 22, cx + hw - 44, cy + 22],
                       fill=(92, 102, 112), outline=(34, 40, 46), width=2)
        # 4 dark empty screw holes
        for dx in (-hw + 56, hw - 56):
            for dy in (-hh + 56, hh - 56):
                draw.ellipse([cx + dx - 9, cy + dy - 9, cx + dx + 9, cy + dy + 9],
                             fill=(14, 18, 22), outline=(120, 130, 138), width=2)
        # Dangling disconnected sensor cable
        draw.line([(cx, cy + hh - 10), (cx + 16, cy + hh + 35), (cx + 8, cy + hh + 65)],
                  fill=(24, 28, 32), width=11)
        draw.rectangle([cx - 4, cy + hh + 58, cx + 20, cy + hh + 80], fill=(168, 132, 52), outline=(30, 34, 38), width=2)

    @staticmethod
    def _apply_glare_roi(canvas_arr: np.ndarray, x0: int, y0: int, x1: int, y1: int, seed: int) -> None:
        """Overlay an intense blown-out specular glare patch over the instrument face."""
        rng = np.random.default_rng(seed)
        H, W, _ = canvas_arr.shape
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(W, x1), min(H, y1)
        rw, rh = x1 - x0, y1 - y0
        if rw <= 4 or rh <= 4:
            return
        yy, xx = np.mgrid[0:rh, 0:rw].astype(np.float32)
        cx = rw * float(rng.uniform(0.38, 0.62))
        cy = rh * float(rng.uniform(0.35, 0.60))
        ang = float(rng.uniform(-0.45, 0.45))
        dx = xx - cx
        dy = yy - cy
        u = dx * math.cos(ang) + dy * math.sin(ang)
        v = -dx * math.sin(ang) + dy * math.cos(ang)
        # Intense elliptical specular core + soft halo covering ~55% of active screen/dial
        sx = rw * 0.42
        sy = rh * 0.36
        dist2 = (u / sx) ** 2 + (v / sy) ** 2
        alpha = np.clip(1.45 * np.exp(-dist2 * 1.15), 0.0, 1.0)[:, :, None]
        roi = canvas_arr[y0:y1, x0:x1, :].astype(np.float32)
        glare_color = np.array([255.0, 254.0, 250.0], dtype=np.float32)
        blended = roi * (1.0 - alpha) + glare_color * alpha
        canvas_arr[y0:y1, x0:x1, :] = np.clip(blended, 0, 255).astype(np.uint8)

    @staticmethod
    def _apply_occlusion_roi(canvas_img: Image.Image, x0: int, y0: int, x1: int, y1: int, seed: int) -> None:
        """Draw a realistic opaque industrial lockout cover/tag occluding >70% of the instrument."""
        draw = ImageDraw.Draw(canvas_img)
        rng = np.random.default_rng(seed)
        rw, rh = x1 - x0, y1 - y0
        # Large opaque maintenance lockout shroud / clipboard covering 75-85% of instrument face
        pad_l = int(rw * float(rng.uniform(0.02, 0.10)))
        pad_t = int(rh * float(rng.uniform(0.02, 0.08)))
        ox0, oy0 = x0 + pad_l, y0 + pad_t
        ox1, oy1 = x1 - int(rw * 0.04), y1 - int(rh * 0.04)
        # Shadow
        draw.rectangle([ox0 + 10, oy0 + 12, ox1 + 10, oy1 + 12], fill=(22, 26, 30))
        # Industrial dark/hazard cover plate
        draw.rectangle([ox0, oy0, ox1, oy1], fill=(44, 48, 52), outline=(218, 152, 22), width=7)
        # Diagonal yellow/black lockout stripes across center
        stripe_h = max(24, (oy1 - oy0) // 4)
        sy0 = (oy0 + oy1) // 2 - stripe_h // 2
        sy1 = sy0 + stripe_h
        draw.rectangle([ox0 + 8, sy0, ox1 - 8, sy1], fill=(228, 168, 20))
        for k in range(-2, (ox1 - ox0) // 42 + 2):
            sx = ox0 + k * 42
            x_bl = max(ox0 + 8, min(ox1 - 8, sx))
            x_br = max(ox0 + 8, min(ox1 - 8, sx + 22))
            x_tr = max(ox0 + 8, min(ox1 - 8, sx + 42))
            x_tl = max(ox0 + 8, min(ox1 - 8, sx + 20))
            if x_br > x_bl or x_tr > x_tl:
                poly = [(x_bl, sy1), (x_br, sy1), (x_tr, sy0), (x_tl, sy0)]
                draw.polygon(poly, fill=(24, 26, 28))
        draw.text(((ox0 + ox1) // 2, oy0 + int((oy1 - oy0) * 0.22)), "MAINTENANCE",
                  fill=(240, 242, 245), font=load_font(max(18, rw // 11), bold=True), anchor="mm")
        draw.text(((ox0 + ox1) // 2, oy1 - int((oy1 - oy0) * 0.18)), "LOCKED OUT",
                  fill=(232, 174, 34), font=load_font(max(16, rw // 12), bold=True), anchor="mm")

    @staticmethod
    def _apply_blur_roi(canvas_img: Image.Image, x0: int, y0: int, x1: int, y1: int) -> None:
        """Apply heavy out-of-focus / motion blur to the instrument region."""
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(canvas_img.width, x1), min(canvas_img.height, y1)
        crop = canvas_img.crop((x0, y0, x1, y1))
        blurred = crop.filter(ImageFilter.GaussianBlur(radius=14.0))
        canvas_img.paste(blurred, (x0, y0))

    def _compose_canonical_panel(self, station_id: str) -> tuple[Image.Image, int, int]:
        """Compose the full high-resolution panel (1000 px/m + backdrop padding) before perspective warp."""
        if station_id not in STATION_BY_ID:
            raise ValueError(f"Unknown station_id: {station_id!r}")
        spec = STATION_BY_ID[station_id]
        pad_x, pad_y = 440, 280
        ox, oy = pad_x + int(CANONICAL_ORIGIN_X), pad_y + int(CANONICAL_ORIGIN_Y)

        img = self._base_canvas_template(pad_x, pad_y, spec.zone).copy()
        draw = ImageDraw.Draw(img)

        def uv_to_px(u_m: float, v_m: float) -> tuple[int, int]:
            return int(round(ox + u_m * PX_PER_M)), int(round(oy - v_m * PX_PER_M))

        # 1. Left metallic station plate (`STATION <ID>`) at (-0.45, -0.345), 0.52 x 0.12 m
        pl_cx, pl_cy = uv_to_px(*PLATE_LEFT_UV_M)
        pl_w, pl_h = int(round(PLATE_SIZE_M[0] * PX_PER_M)), int(round(PLATE_SIZE_M[1] * PX_PER_M))
        draw.rectangle([pl_cx - pl_w // 2 + 5, pl_cy - pl_h // 2 + 6, pl_cx + pl_w // 2 + 5, pl_cy + pl_h // 2 + 6],
                       fill=(22, 26, 30))
        plate_img = render_station_plate(station_id).resize((pl_w, pl_h), Image.Resampling.LANCZOS)
        img.paste(plate_img, (pl_cx - pl_w // 2, pl_cy - pl_h // 2))

        # 2. Right zone & safety badge at (+0.45, -0.345), 0.52 x 0.12 m
        pr_cx, pr_cy = uv_to_px(*PLATE_RIGHT_UV_M)
        draw.rectangle([pr_cx - pl_w // 2 + 5, pr_cy - pl_h // 2 + 6, pr_cx + pl_w // 2 + 5, pr_cy + pl_h // 2 + 6],
                       fill=(22, 26, 30))
        badge_img = render_zone_badge(spec.zone, station_id).resize((pl_w, pl_h), Image.Resampling.LANCZOS)
        img.paste(badge_img, (pr_cx - pl_w // 2, pr_cy - pl_h // 2))

        # 3. Centered AprilTag 36h11 at (0.000, -0.345), quiet zone 190x190 px, inner black square 150x150 px
        tag_cx, tag_cy = uv_to_px(*APRILTAG_CENTER_UV_M)
        tag_sz = int(round(APRILTAG_QUIET_SIZE_M * PX_PER_M))  # 190 px
        # Standoff dark steel bezel slightly larger than quiet zone (does not touch black marker)
        draw.rectangle([tag_cx - tag_sz // 2 - 6, tag_cy - tag_sz // 2 - 6,
                        tag_cx + tag_sz // 2 + 6, tag_cy + tag_sz // 2 + 6],
                       fill=(30, 36, 42), outline=(88, 98, 108), width=2)
        tag_img = render_apriltag_plate(spec.tag_id, total_px=760).resize((tag_sz, tag_sz), Image.Resampling.NEAREST)
        img.paste(tag_img, (tag_cx - tag_sz // 2, tag_cy - tag_sz // 2))

        # Track post-paste defects (glare / occluded / blur) per instrument
        post_defects: list[tuple[str, tuple[int, int, int, int], int]] = []

        # 4. Draw all 4 mandatory instruments at exact Contract 1 coordinates
        # ---- C: CO2 NDIR monitor ----
        inst_c = f"{station_id}C"
        u_c = spec.instrument_u_m("C")
        cx, cy = uv_to_px(u_c, 0.0)
        cw, ch = 340, 340
        def_c = self._effective_defect(inst_c)
        val_c = self._effective_value(inst_c)
        if def_c == "missing":
            self._draw_missing_slot(draw, cx, cy, cw, ch)
        else:
            # Drop shadow + dark anodized housing (#2A333C)
            draw.rounded_rectangle([cx - cw // 2 + 10, cy - ch // 2 + 12, cx + cw // 2 + 10, cy + ch // 2 + 12],
                                   radius=16, fill=(20, 24, 28))
            draw.rounded_rectangle([cx - cw // 2, cy - ch // 2, cx + cw // 2, cy + ch // 2],
                                   radius=14, fill=(42, 51, 60), outline=(92, 104, 116), width=5)
            # Side NDIR intake vents
            for vy in range(cy - 85, cy + 75, 22):
                draw.rectangle([cx - cw // 2 + 12, vy, cx - cw // 2 + 28, vy + 9], fill=(18, 22, 26))
                draw.rectangle([cx + cw // 2 - 28, vy, cx + cw // 2 - 12, vy + 9], fill=(18, 22, 26))
            # Lower 3-color status LED bar
            st_c = classify_threshold("carbon_dioxide", val_c)
            led_colors = [
                (54, 232, 132) if st_c == "normal" else (32, 68, 48),
                (248, 186, 40) if st_c == "warning" else (70, 56, 26),
                (244, 58, 48) if st_c == "alarm" else (70, 32, 30),
            ]
            for k, lcol in enumerate(led_colors):
                lx0 = cx - 96 + k * 68
                draw.rounded_rectangle([lx0, cy + 92, lx0 + 54, cy + 112], radius=5, fill=lcol, outline=(18, 22, 26), width=2)
            # Bottom cable gland
            draw.rectangle([cx - 18, cy + ch // 2, cx + 18, cy + ch // 2 + 24], fill=(56, 64, 72), outline=(22, 26, 30), width=2)
            # Active screen at (u_c, +0.030 m), size 260 x 130 px
            sc_cx, sc_cy = uv_to_px(u_c, +0.030)
            sw, sh = 260, 130
            draw.rectangle([sc_cx - sw // 2 - 6, sc_cy - sh // 2 - 6, sc_cx + sw // 2 + 6, sc_cy + sh // 2 + 6],
                           fill=(14, 18, 22), outline=(72, 82, 92), width=3)
            scr = render_co2_screen(val_c, defect=def_c if def_c == "display_defect" else None,
                                    defect_seed=self.seed + 101 + spec.tag_id).resize((sw, sh), Image.Resampling.LANCZOS)
            img.paste(scr, (sc_cx - sw // 2, sc_cy - sh // 2))
            if def_c in ("glare", "occluded", "blur"):
                box = (sc_cx - sw // 2 - 14, sc_cy - sh // 2 - 14, sc_cx + sw // 2 + 14, sc_cy + sh // 2 + 14)
                post_defects.append((def_c, box if def_c != "occluded" else (cx - cw // 2, cy - ch // 2, cx + cw // 2, cy + ch // 2),
                                     self.seed + 201 + spec.tag_id))
        id_c = render_instrument_id_plate(inst_c, (175, 205, 232)).resize((130, 36), Image.Resampling.LANCZOS)
        img.paste(id_c, (cx - 65, oy + 216))

        # ---- H: Humidity Vaisala/Testo IP65 ----
        inst_h = f"{station_id}H"
        u_h = spec.instrument_u_m("H")
        hx, hy = uv_to_px(u_h, 0.0)
        hw, hh = 330, 370
        def_h = self._effective_defect(inst_h)
        val_h = self._effective_value(inst_h)
        if def_h == "missing":
            self._draw_missing_slot(draw, hx, hy, hw, hh)
        else:
            # Drop shadow + grey-teal IP65 housing (#265C66)
            draw.rounded_rectangle([hx - hw // 2 + 10, hy - hh // 2 + 12, hx + hw // 2 + 10, hy + hh // 2 + 12],
                                   radius=18, fill=(20, 24, 28))
            draw.rounded_rectangle([hx - hw // 2, hy - hh // 2, hx + hw // 2, hy + hh // 2],
                                   radius=16, fill=(38, 92, 102), outline=(88, 146, 156), width=5)
            # 4 corner stainless hex screws
            for dx in (-hw // 2 + 22, hw // 2 - 22):
                for dy in (-hh // 2 + 22, hh // 2 - 22):
                    draw.ellipse([hx + dx - 8, hy + dy - 8, hx + dx + 8, hy + dy + 8],
                                 fill=(176, 186, 194), outline=(24, 34, 38), width=2)
            # Lower vent slots
            for k in range(5):
                vx = hx - 68 + k * 34
                draw.rounded_rectangle([vx - 7, hy + 82, vx + 7, hy + 148], radius=4, fill=(18, 36, 40), outline=(66, 112, 120), width=1)
            # External stainless sensor probe at bottom right
            px_p = hx + 96
            draw.rectangle([px_p - 13, hy + hh // 2 - 4, px_p + 13, hy + hh // 2 + 48],
                           fill=(158, 168, 176), outline=(42, 50, 56), width=2)
            draw.rectangle([px_p - 10, hy + hh // 2 + 26, px_p + 10, hy + hh // 2 + 46], fill=(108, 118, 126))
            # Active screen at (u_h, +0.035 m), size 250 x 130 px
            sh_cx, sh_cy = uv_to_px(u_h, +0.035)
            sw, sh_h = 250, 130
            draw.rectangle([sh_cx - sw // 2 - 6, sh_cy - sh_h // 2 - 6, sh_cx + sw // 2 + 6, sh_cy + sh_h // 2 + 6],
                           fill=(12, 22, 26), outline=(74, 124, 134), width=3)
            scr_h = render_humidity_screen(val_h, defect=def_h if def_h == "display_defect" else None,
                                           defect_seed=self.seed + 301 + spec.tag_id).resize((sw, sh_h), Image.Resampling.LANCZOS)
            img.paste(scr_h, (sh_cx - sw // 2, sh_cy - sh_h // 2))
            if def_h in ("glare", "occluded", "blur"):
                box = (sh_cx - sw // 2 - 14, sh_cy - sh_h // 2 - 14, sh_cx + sw // 2 + 14, sh_cy + sh_h // 2 + 14)
                post_defects.append((def_h, box if def_h != "occluded" else (hx - hw // 2, hy - hh // 2, hx + hw // 2, hy + hh // 2),
                                     self.seed + 401 + spec.tag_id))
        id_h = render_instrument_id_plate(inst_h, (102, 240, 255)).resize((130, 36), Image.Resampling.LANCZOS)
        img.paste(id_h, (hx - 65, oy + 216))

        # ---- G: Gas CH4 Honeywell/Dräger ----
        inst_g = f"{station_id}G"
        u_g = spec.instrument_u_m("G")
        gx, gy = uv_to_px(u_g, 0.0)
        gw, gh = 340, 390
        def_g = self._effective_defect(inst_g)
        val_g = self._effective_value(inst_g)
        if def_g == "missing":
            self._draw_missing_slot(draw, gx, gy, gw, gh)
        else:
            # Drop shadow + industrial yellow polymer housing (#E8A817)
            draw.rounded_rectangle([gx - gw // 2 + 10, gy - gh // 2 + 12, gx + gw // 2 + 10, gy + gh // 2 + 12],
                                   radius=18, fill=(20, 24, 28))
            draw.rounded_rectangle([gx - gw // 2, gy - gh // 2, gx + gw // 2, gy + gh // 2],
                                   radius=16, fill=(232, 168, 23), outline=(176, 122, 14), width=5)
            # Top protective weather hood bar
            draw.rounded_rectangle([gx - gw // 2 + 8, gy - gh // 2 - 8, gx + gw // 2 - 8, gy - gh // 2 + 24],
                                   radius=8, fill=(214, 152, 18), outline=(120, 82, 10), width=3)
            # 3 status LEDs (green / amber / red) below screen
            st_g = classify_threshold("gas", val_g)
            g_leds = [
                (44, 240, 122) if st_g == "normal" else (24, 72, 42),
                (255, 190, 40) if st_g == "warning" else (82, 62, 18),
                (255, 52, 46) if st_g == "alarm" else (82, 26, 24),
            ]
            for k, col in enumerate(g_leds):
                lx = gx - 58 + k * 58
                ly = gy + 64
                draw.ellipse([lx - 11, ly - 11, lx + 11, ly + 11], fill=col, outline=(32, 34, 36), width=3)
            # Bottom flame-arrestor sensor cartridge & sintered grille + cable gland
            draw.rounded_rectangle([gx - 108, gy + 94, gx + 108, gy + 174], radius=10,
                                   fill=(34, 40, 46), outline=(92, 100, 108), width=3)
            for k in range(7):
                ix = gx - 84 + k * 28
                draw.ellipse([ix - 9, gy + 125, ix + 9, gy + 143], fill=(142, 152, 160), outline=(18, 22, 26), width=2)
            draw.rectangle([gx - 24, gy + gh // 2, gx + 24, gy + gh // 2 + 26], fill=(166, 134, 58), outline=(36, 38, 40), width=2)
            # Active OLED screen at (u_g, +0.040 m), size 260 x 135 px
            sg_cx, sg_cy = uv_to_px(u_g, +0.040)
            sw, sh_g = 260, 135
            draw.rectangle([sg_cx - sw // 2 - 7, sg_cy - sh_g // 2 - 7, sg_cx + sw // 2 + 7, sg_cy + sh_g // 2 + 7],
                           fill=(18, 22, 24), outline=(72, 68, 46), width=3)
            scr_g = render_gas_screen(val_g, defect=def_g if def_g == "display_defect" else None,
                                      defect_seed=self.seed + 501 + spec.tag_id).resize((sw, sh_g), Image.Resampling.LANCZOS)
            img.paste(scr_g, (sg_cx - sw // 2, sg_cy - sh_g // 2))
            if def_g in ("glare", "occluded", "blur"):
                box = (sg_cx - sw // 2 - 14, sg_cy - sh_g // 2 - 14, sg_cx + sw // 2 + 14, sg_cy + sh_g // 2 + 14)
                post_defects.append((def_g, box if def_g != "occluded" else (gx - gw // 2, gy - gh // 2, gx + gw // 2, gy + gh // 2),
                                     self.seed + 601 + spec.tag_id))
        id_g = render_instrument_id_plate(inst_g, (232, 168, 23)).resize((130, 36), Image.Resampling.LANCZOS)
        img.paste(id_g, (gx - 65, oy + 216))

        # ---- T: Temperature WIKA/Ashcroft analog dial ----
        inst_t = f"{station_id}T"
        u_t = spec.instrument_u_m("T")
        tx, ty = uv_to_px(u_t, 0.0)
        r_out = 176
        r_dial = 145
        def_t = self._effective_defect(inst_t)
        val_t = self._effective_value(inst_t)
        if def_t == "missing":
            self._draw_missing_slot(draw, tx, ty, r_out * 2, r_out * 2)
        else:
            # Brass bottom connection stem + hex nut
            draw.rectangle([tx - 24, ty + r_out - 6, tx + 24, ty + r_out + 24],
                           fill=(186, 146, 62), outline=(88, 66, 24), width=3)
            draw.rectangle([tx - 16, ty + r_out + 22, tx + 16, ty + r_out + 50],
                           fill=(164, 126, 48), outline=(76, 56, 20), width=2)
            # Drop shadow + brushed stainless steel beveled circular housing
            draw.ellipse([tx - r_out + 10, ty - r_out + 12, tx + r_out + 10, ty + r_out + 12], fill=(20, 24, 28))
            draw.ellipse([tx - r_out, ty - r_out, tx + r_out, ty + r_out],
                         fill=(146, 156, 164), outline=(74, 82, 88), width=5)
            # Inner chamfer bevel
            r_mid = 162
            draw.ellipse([tx - r_mid, ty - r_mid, tx + r_mid, ty + r_mid],
                         fill=(184, 192, 198), outline=(92, 100, 108), width=4)
            # 4 stainless bezel screws at 45/135/225/315 deg
            for ang_d in (45, 135, 225, 315):
                ar = math.radians(ang_d)
                sx = int(tx + 160 * math.cos(ar))
                sy = int(ty - 160 * math.sin(ar))
                draw.ellipse([sx - 8, sy - 8, sx + 8, sy + 8], fill=(110, 118, 126), outline=(42, 48, 54), width=2)
                draw.line([(sx - 5, sy - 3), (sx + 5, sy + 3)], fill=(38, 42, 46), width=2)
            # Crisp 1024x1024 dial downsampled smoothly to 290x290 (R_dial=145)
            dial_full = render_temperature_dial(
                size_px=1024,
                with_needle=True,
                value=val_t,
                defect=def_t if def_t == "display_defect" else None,
                defect_seed=self.seed + 701 + spec.tag_id,
            )
            dial_d = r_dial * 2
            dial_small = dial_full.resize((dial_d, dial_d), Image.Resampling.LANCZOS)
            mask = Image.new("L", (dial_d, dial_d), 0)
            ImageDraw.Draw(mask).ellipse([0, 0, dial_d - 1, dial_d - 1], fill=255)
            img.paste(dial_small, (tx - r_dial, ty - r_dial), mask)
            # Crisp inner recess ring shadow
            draw.ellipse([tx - r_dial, ty - r_dial, tx + r_dial, ty + r_dial], outline=(62, 68, 74), width=4)
            # Subtle anti-reflective glass sheen arc in top-left quadrant (very faint, never confuses needle)
            glass_overlay = Image.new("RGBA", (dial_d, dial_d), (0, 0, 0, 0))
            gdraw = ImageDraw.Draw(glass_overlay)
            gdraw.arc([16, 16, dial_d - 16, dial_d - 16], start=205, end=260, fill=(255, 255, 255, 28), width=18)
            img.paste(glass_overlay, (tx - r_dial, ty - r_dial), glass_overlay)
            if def_t in ("glare", "occluded", "blur"):
                box = (tx - r_dial - 8, ty - r_dial - 8, tx + r_dial + 8, ty + r_dial + 8)
                post_defects.append((def_t, box if def_t != "occluded" else (tx - r_out, ty - r_out, tx + r_out, ty + r_out),
                                     self.seed + 801 + spec.tag_id))
        id_t = render_instrument_id_plate(inst_t, (217, 30, 24)).resize((130, 36), Image.Resampling.LANCZOS)
        img.paste(id_t, (tx - 65, oy + 216))

        # Apply post-paste defects (occluded / blur / glare) cleanly
        for def_kind, (x0, y0, x1, y1), dseed in post_defects:
            if def_kind == "occluded":
                self._apply_occlusion_roi(img, x0, y0, x1, y1, dseed)
            elif def_kind == "blur":
                self._apply_blur_roi(img, x0, y0, x1, y1)

        arr = np.array(img, dtype=np.uint8)
        for def_kind, (x0, y0, x1, y1), dseed in post_defects:
            if def_kind == "glare":
                self._apply_glare_roi(arr, x0, y0, x1, y1, dseed)
        return Image.fromarray(arr, mode="RGB"), pad_x, pad_y

    def render_station_frame(
        self,
        station_id: str,
        lighting: str = "normal",
        yaw_deg: float = 0.0,
        pitch_deg: float = 0.0,
        distance_m: float = 1.85,
        noise_std: float = 1.5,
        resolution: tuple[int, int] = (1280, 720),
    ) -> np.ndarray:
        """Render a photorealistic RGB uint8 (H, W, 3) camera view of the station panel.

        Uses exact 3D pinhole projection matching Unitree Go2 FrontCamera intrinsics
        (fx = fy = 864.4 at 1280x720) so AprilTag homography rectifies back to the exact
        Contract 1 (1680x960) canonical panel coordinates with sub-pixel fidelity.
        """
        width, height = int(resolution[0]), int(resolution[1])
        distance_m = max(0.75, float(distance_m))

        canonical_img, pad_x, pad_y = self._compose_canonical_panel(station_id)
        src = np.array(canonical_img, dtype=np.uint8)

        # Build exact 3D pinhole camera -> planar homography from padded canonical image to camera image
        fx = 864.4 * (width / 1280.0)
        fy = 864.4 * (width / 1280.0)
        cx, cy = width * 0.5, height * 0.5
        K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)

        # Panel frame: X_p = u_m (right), Y_p = -v_m (down), Z_p = 0 (plane), +Z_p points INTO panel.
        # Camera sits at -Z_p side looking at panel center (0, 0.02, 0) (slightly centered on panel + tag).
        yaw_r = math.radians(float(yaw_deg))
        pitch_r = math.radians(float(pitch_deg))
        target = np.array([0.0, 0.015, 0.0], dtype=np.float64)
        cam_pos = target + np.array([
            distance_m * math.cos(pitch_r) * math.sin(yaw_r),
            distance_m * math.sin(pitch_r),
            -distance_m * math.cos(pitch_r) * math.cos(yaw_r),
        ], dtype=np.float64)

        # LookAt rotation: z_cam points from cam_pos toward target, y_cam points down (+Y_p)
        z_cam = target - cam_pos
        z_cam /= np.linalg.norm(z_cam)
        world_down = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x_cam = np.cross(world_down, z_cam)
        x_cam /= np.linalg.norm(x_cam)
        y_cam = np.cross(z_cam, x_cam)
        R = np.vstack([x_cam, y_cam, z_cam])  # world-to-cam rotation
        t = -R @ cam_pos

        # Project 4 known panel points (u_m, v_m) -> source pixels & target camera pixels
        ox = pad_x + CANONICAL_ORIGIN_X
        oy = pad_y + CANONICAL_ORIGIN_Y
        quad_uv = [(-0.84, 0.495), (0.84, 0.495), (0.84, -0.455), (-0.84, -0.455)]
        src_pts = []
        dst_pts = []
        for u_m, v_m in quad_uv:
            src_pts.append([ox + u_m * PX_PER_M, oy - v_m * PX_PER_M])
            p_w = np.array([u_m, -v_m, 0.0], dtype=np.float64)
            p_c = R @ p_w + t
            proj = K @ p_c
            dst_pts.append([proj[0] / proj[2], proj[1] / proj[2]])

        H_mat = cv2.getPerspectiveTransform(
            np.array(src_pts, dtype=np.float32),
            np.array(dst_pts, dtype=np.float32),
        )
        # Light pre-filter before perspective downsampling prevents aliasing shimmer on fine ticks
        scale_ratio = (PX_PER_M * distance_m) / max(1.0, fx)
        if scale_ratio > 1.35:
            src_filtered = cv2.GaussianBlur(src, (3, 3), sigmaX=0.55)
        else:
            src_filtered = src
        warped = cv2.warpPerspective(
            src_filtered,
            H_mat,
            (width, height),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        )

        # Apply realistic lighting gradient, vignette, and camera sensor noise
        frame = warped.astype(np.float32)
        yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
        xn = (xx - width * 0.5) / (width * 0.5)
        yn = (yy - height * 0.5) / (height * 0.5)

        # Top-down industrial task lamp gradient + mild radial lens vignette
        vignette = 1.0 - 0.11 * (xn * xn * 0.75 + yn * yn * 0.65)
        lamp_grad = 1.04 - 0.08 * yn

        mode_l = (lighting or "normal").lower()
        if mode_l in ("challenging", "dim", "low", "dark"):
            gain = np.array([0.74, 0.64, 0.52], dtype=np.float32)
            lamp_grad = 0.96 - 0.16 * yn + 0.08 * xn
            eff_noise = max(float(noise_std), 3.0)
        elif mode_l in ("bright", "harsh", "overlit"):
            gain = np.array([1.14, 1.13, 1.10], dtype=np.float32)
            lamp_grad = 1.08 - 0.10 * yn
            eff_noise = float(noise_std)
        elif mode_l == "glare":
            gain = np.array([1.06, 1.05, 1.02], dtype=np.float32)
            eff_noise = float(noise_std)
            # Overhead directional glare veil across top-center
            glare = 95.0 * np.exp(-((xn - 0.12) ** 2 / 0.25 + (yn + 0.15) ** 2 / 0.18))
            frame += glare[:, :, None]
        else:  # normal
            gain = np.array([1.00, 1.00, 1.00], dtype=np.float32)
            eff_noise = float(noise_std)

        frame *= (vignette * lamp_grad)[:, :, None] * gain[None, None, :]

        if eff_noise > 0.0:
            rng = _det_rng(
                self.seed,
                "frame_noise",
                station_id,
                self.run_index,
                lighting,
                round(yaw_deg, 2),
                round(pitch_deg, 2),
                round(distance_m, 3),
                width,
                height,
            )
            frame += rng.normal(0.0, eff_noise, size=frame.shape).astype(np.float32)

        return np.clip(frame, 0.0, 255.0).astype(np.uint8)


class TruthProvider:
    """Strictly isolated ground truth provider (NEVER imported by `cv/`).

    Used ONLY by evaluation harnesses and backend validation to score CV accuracy.
    """

    def __init__(self, simulator: InstrumentSimulator) -> None:
        self._simulator = simulator

    def get_station_truth(self, station_id: str) -> dict[str, dict[str, Any]]:
        if station_id not in STATION_BY_ID:
            raise ValueError(f"Unknown station_id: {station_id!r}")
        result: dict[str, dict[str, Any]] = {}
        for suffix in ("T", "G", "H", "C"):
            inst_id = f"{station_id}{suffix}"
            meta = INSTRUMENT_META[suffix]
            defect = self._simulator._effective_defect(inst_id)
            readable = defect is None
            val = self._simulator._effective_value(inst_id) if readable else None
            result[inst_id] = {
                "value": val,
                "readable": readable,
                "defect": defect,
                "unit": meta["unit"],
                "instrument_type": meta["type"],
            }
        return result

    def get_all_truth(self) -> dict[str, dict[str, Any]]:
        """Return flattened ground truth across all 16 stations (64 mandatory instruments)."""
        merged: dict[str, dict[str, Any]] = {}
        for spec in STATION_SPECS:
            merged.update(self.get_station_truth(spec.station_id))
        return merged
