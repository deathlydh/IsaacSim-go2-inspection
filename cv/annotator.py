"""Presentation-grade engineering overlay renderer using Pillow TrueType fonts.

Renders status-colored corner-bracket bounding boxes, Cyrillic/Latin instrument
badges, analog needle vectors, AprilTag outlines, and a compact HUD header.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .apriltag_align import PanelAlignment
from .station_spec import ERROR_LABELS_RU, STATION_ZONES

# Exact Contract / UI status colors (RGB)
STATUS_COLORS: dict[str, tuple[int, int, int]] = {
    "normal": (16, 185, 129),      # Emerald #10B981
    "warning": (245, 158, 11),     # Amber   #F59E0B
    "alarm": (239, 68, 68),        # Crimson #EF4444
    "unreadable": (148, 163, 184), # Slate   #94A3B8
    "not_found": (148, 163, 184),  # Slate   #94A3B8
}

TAG_COLOR = (34, 197, 94)        # Bright green #22C55E
NEEDLE_COLOR = (239, 68, 68)     # Vivid red    #EF4444
HUD_BG = (15, 23, 42, 220)       # Slate-900 semi-transparent
BADGE_BG = (15, 23, 42, 230)
TEXT_LIGHT = (248, 250, 252, 255)
TEXT_MUTED = (203, 213, 225, 255)

_FONT_CANDIDATES: tuple[str, ...] = (
    r"C:\Windows\Fonts\segoeuib.ttf",
    r"C:\Windows\Fonts\arialbd.ttf",
    r"C:\Windows\Fonts\bahnschrift.ttf",
    r"C:\Windows\Fonts\calibrib.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
)
_FONT_REG_CANDIDATES: tuple[str, ...] = (
    r"C:\Windows\Fonts\segoeui.ttf",
    r"C:\Windows\Fonts\arial.ttf",
    r"C:\Windows\Fonts\calibri.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
)


@lru_cache(maxsize=16)
def _load_font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    paths = _FONT_CANDIDATES if bold else _FONT_REG_CANDIDATES
    for candidate in paths:
        if Path(candidate).is_file():
            try:
                return ImageFont.truetype(candidate, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


def _status_color(reading: dict[str, Any]) -> tuple[int, int, int]:
    if reading.get("read_status") != "ok":
        return STATUS_COLORS["unreadable"]
    t_stat = str(reading.get("threshold_status", "normal"))
    return STATUS_COLORS.get(t_stat, STATUS_COLORS["normal"])


def _format_badge_text(reading: dict[str, Any]) -> str:
    inst_id = str(reading.get("instrument_id", "?"))
    status = str(reading.get("read_status", "unreadable"))
    if status == "ok" and reading.get("value") is not None:
        val = float(reading["value"])
        unit = str(reading.get("unit", ""))
        conf_pct = int(round(float(reading.get("confidence", 0.0)) * 100.0))
        if unit == "ppm":
            val_str = f"{int(round(val))}"
        else:
            val_str = f"{val:.1f}"
        return f"{inst_id} • {val_str} {unit} • {conf_pct}%"

    err = str(reading.get("error") or "low_confidence")
    reason_ru = ERROR_LABELS_RU.get(err, err)
    if err == "instrument_missing":
        return f"{inst_id} • ОТСУТСТВУЕТ"
    return f"{inst_id} • НЕ ПРОЧИТАНО ({reason_ru})"


def _draw_corner_bracket_box(
    draw: ImageDraw.ImageDraw,
    bbox: list[int],
    color: tuple[int, int, int],
) -> None:
    x, y, w, h = map(int, bbox)
    x1, y1 = x + w, y + h
    # Subtle full rounded frame
    draw.rounded_rectangle(
        [x, y, x1, y1],
        radius=6,
        outline=(*color, 130),
        width=2,
    )
    # Crisp corner brackets
    arm = max(12, min(26, int(min(w, h) * 0.22)))
    lw = 3
    rgba = (*color, 255)
    # Top-left
    draw.line([(x, y + arm), (x, y), (x + arm, y)], fill=rgba, width=lw)
    # Top-right
    draw.line([(x1 - arm, y), (x1, y), (x1, y + arm)], fill=rgba, width=lw)
    # Bottom-right
    draw.line([(x1, y1 - arm), (x1, y1), (x1 - arm, y1)], fill=rgba, width=lw)
    # Bottom-left
    draw.line([(x + arm, y1), (x, y1), (x, y1 - arm)], fill=rgba, width=lw)


def _draw_pill_badge(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    text: str,
    accent: tuple[int, int, int],
    font: ImageFont.FreeTypeFont | ImageFont.ImageFont,
    img_w: int,
    img_h: int,
) -> tuple[int, int, int, int]:
    tb = draw.textbbox((0, 0), text, font=font)
    tw = tb[2] - tb[0]
    th = tb[3] - tb[1]
    pad_x, pad_y = 10, 5
    stripe_w = 5
    bw = stripe_w + tw + pad_x * 2
    bh = th + pad_y * 2 + 2

    bx = max(8, min(img_w - bw - 8, x))
    by = max(44, min(img_h - bh - 8, y))

    draw.rounded_rectangle([bx, by, bx + bw, by + bh], radius=6, fill=BADGE_BG, outline=(*accent, 210), width=1)
    draw.rounded_rectangle([bx + 1, by + 1, bx + stripe_w + 1, by + bh - 1], radius=3, fill=(*accent, 255))
    draw.text((bx + stripe_w + pad_x - tb[0], by + pad_y - tb[1]), text, font=font, fill=TEXT_LIGHT)
    return (bx, by, bx + bw, by + bh)


def render_annotated_frame(
    image_rgb: np.ndarray,
    result: dict[str, Any],
    alignment: PanelAlignment | None = None,
) -> np.ndarray:
    """Render crisp engineering inspection overlay onto a copy of image_rgb."""
    base = Image.fromarray(image_rgb, mode="RGB").convert("RGBA")
    overlay = Image.new("RGBA", base.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay, "RGBA")
    img_w, img_h = base.size

    scale = max(0.75, min(1.35, img_w / 1280.0))
    font_hud = _load_font(int(round(16 * scale)), bold=True)
    font_badge = _load_font(int(round(14 * scale)), bold=True)
    font_tag = _load_font(int(round(13 * scale)), bold=True)

    # 1. AprilTag polygon + TAG badge
    if alignment is not None and alignment.tag_detected and alignment.tag_corners_img is not None:
        pts = [(float(p[0]), float(p[1])) for p in alignment.tag_corners_img]
        draw.polygon(pts, fill=(34, 197, 94, 32), outline=(*TAG_COLOR, 245), width=3)
        for px, py in pts:
            draw.ellipse([px - 4, py - 4, px + 4, py + 4], fill=(*TAG_COLOR, 255))
        tag_id = result.get("tag_id")
        st_id = result.get("station_id") or "?"
        tag_text = f"TAG #{tag_id} → {st_id}"
        tx = int(min(p[0] for p in pts))
        ty = int(max(p[1] for p in pts)) + 6
        if ty + 28 > img_h:
            ty = int(min(p[1] for p in pts)) - 30
        _draw_pill_badge(draw, tx, ty, tag_text, TAG_COLOR, font_tag, img_w, img_h)

    # 2. Instrument boxes, analog needle vector, and anti-overlap status badges
    placed_badges: list[tuple[int, int, int, int]] = []
    readings = result.get("readings") or []

    for idx, reading in enumerate(readings):
        bbox = reading.get("bbox")
        color = _status_color(reading)
        if bbox is not None and len(bbox) == 4:
            _draw_corner_bracket_box(draw, bbox, color)

            # Analog temperature needle & pivot overlay
            diag = reading.get("diagnostics") or {}
            if (
                reading.get("read_status") == "ok"
                and reading.get("display_kind") == "analog"
                and "dial_center_img" in diag
                and "needle_tip_img" in diag
            ):
                cx, cy = map(float, diag["dial_center_img"])
                tx, ty = map(float, diag["needle_tip_img"])
                # Crisp white halo + vivid red needle line
                draw.line([(cx, cy), (tx, ty)], fill=(255, 255, 255, 210), width=6)
                draw.line([(cx, cy), (tx, ty)], fill=(*NEEDLE_COLOR, 255), width=3)
                draw.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=(15, 23, 42, 245), outline=(255, 255, 255, 235), width=2)
                draw.ellipse([tx - 4, ty - 4, tx + 4, ty + 4], fill=(*NEEDLE_COLOR, 255), outline=(255, 255, 255, 235), width=1)

            badge_text = _format_badge_text(reading)
            # Alternate badge vertical offset cleanly if adjacent badges collide
            bx = int(bbox[0])
            by_above = int(bbox[1]) - 32
            by_below = int(bbox[1] + bbox[3]) + 6
            cand_y = by_above if by_above >= 46 else by_below

            tb = draw.textbbox((0, 0), badge_text, font=font_badge)
            est_w = (tb[2] - tb[0]) + 26
            est_h = (tb[3] - tb[1]) + 12

            def _overlaps(rx: int, ry: int) -> bool:
                r_box = (rx, ry, rx + est_w, ry + est_h)
                for px0, py0, px1, py1 in placed_badges:
                    if not (r_box[2] + 4 < px0 or r_box[0] - 4 > px1 or r_box[3] + 2 < py0 or r_box[1] - 2 > py1):
                        return True
                return False

            bx_clamped = max(8, min(img_w - est_w - 8, bx))
            if _overlaps(bx_clamped, cand_y):
                if cand_y == by_above and by_below + est_h < img_h - 8 and not _overlaps(bx_clamped, by_below):
                    cand_y = by_below
                else:
                    cand_y = max(44, cand_y - est_h - 4)

            rect = _draw_pill_badge(draw, bx_clamped, cand_y, badge_text, color, font_badge, img_w, img_h)
            placed_badges.append(rect)
        else:
            # No bbox (e.g., panel_not_found): stack neatly in left column
            badge_text = _format_badge_text(reading)
            rect = _draw_pill_badge(draw, 14, 52 + idx * 34, badge_text, color, font_badge, img_w, img_h)
            placed_badges.append(rect)

    # 3. Top semi-transparent telemetry HUD bar
    hud_h = int(round(38 * scale))
    draw.rectangle([0, 0, img_w, hud_h], fill=HUD_BG)
    draw.line([(0, hud_h), (img_w, hud_h)], fill=(51, 65, 85, 220), width=1)

    st_id = result.get("station_id") or "—"
    zone_ru = STATION_ZONES.get(str(st_id), ("", ""))[1]
    left_title = f"СТАНЦИЯ {st_id}" + (f"  •  {zone_ru}" if zone_ru else "")
    draw.text((14, int(round(9 * scale))), left_title, font=font_hud, fill=TEXT_LIGHT)

    n_total = len(readings)
    n_ok = sum(1 for r in readings if r.get("read_status") == "ok")
    n_alarm = sum(1 for r in readings if r.get("threshold_status") == "alarm")
    n_warn = sum(1 for r in readings if r.get("threshold_status") == "warning")
    n_bad = n_total - n_ok

    summary_parts = [f"OK {n_ok}/{n_total}"]
    if n_warn:
        summary_parts.append(f"WARN {n_warn}")
    if n_alarm:
        summary_parts.append(f"ALARM {n_alarm}")
    if n_bad:
        summary_parts.append(f"UNREAD {n_bad}")
    summary_text = "  |  ".join(summary_parts)

    method = str(result.get("detection_method", "none"))
    method_short = {
        "apriltag_homography": "AprilTag 36h11",
        "housing_fallback": "Fallback Align",
        "none": "No Panel",
    }.get(method, method)
    ms = float(result.get("processing_ms", 0.0))
    right_text = f"{summary_text}   •   {method_short}   •   {ms:.1f} ms"
    rtb = draw.textbbox((0, 0), right_text, font=font_badge)
    rx = img_w - (rtb[2] - rtb[0]) - 14
    draw.text((max(260, rx), int(round(10 * scale))), right_text, font=font_badge, fill=TEXT_MUTED)

    composed = Image.alpha_composite(base, overlay).convert("RGB")
    return np.asarray(composed, dtype=np.uint8)


def save_annotated_frame(
    save_path: str | Path,
    image_rgb: np.ndarray,
    result: dict[str, Any],
    alignment: PanelAlignment | None = None,
) -> str:
    """Render and persist an annotated PNG to save_path, returning resolved path string."""
    out_path = Path(save_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    annotated = render_annotated_frame(image_rgb, result, alignment=alignment)
    Image.fromarray(annotated, mode="RGB").save(out_path, format="PNG")
    return str(out_path)
