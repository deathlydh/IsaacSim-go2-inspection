"""Autonomous Demo Bench RobotHAL adapter (MockGo2Adapter) for Factory V2/V3.

Features:
- Smooth 10 Hz kinematics along Factory V2 primary & southern bypass aisles.
- Vectorized 2D LiDAR raycasting against Factory V2 walls, equipment, and moving worker.
- Exact >= 1.0 m dynamic obstacle stop + 10.0 s wait timer -> bypass reroute.
- Battery discharge, dock return at [-12.0, -8.3], and charging cycle.
- Lazy integration with sim/instrument_simulator.py (InstrumentSimulator + TruthProvider)
  with a crisp Contract-1 compliant local fallback renderer & truth provider.
- Live 1st-person corridor HUD rendering while driving + sharp station frames on capture.
"""
from __future__ import annotations

from datetime import datetime, timezone
import heapq
import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Callable

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from adapters.base import (
    CapturedFrame,
    NavigationResult,
    RobotHAL,
    RobotPose,
    RobotTelemetry,
)
from backend.models import STATION_TAG_MAP, ZONE_LABELS_RU


REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SITE_JSON = REPO_ROOT / "sites" / "factory_v2" / "site.json"
DEFAULT_EVAL_JSON = REPO_ROOT / "sites" / "factory_v2" / "evaluation.json"
DEFAULT_CAMERA_VIEWS_DIR = REPO_ROOT / "assets" / "ui_camera_views"

DOCK_XY: tuple[float, float] = (-12.0, -8.3)
_FONT_CACHE: dict[tuple[int, bool], ImageFont.FreeTypeFont | ImageFont.ImageFont] = {}

# Axis-aligned bounding boxes [xmin, xmax, ymin, ymax] for Factory V2 walls & equipment
# (derived from tools/isaac/factory_v2_hall.py).
FACTORY_V2_OBSTACLES: list[dict[str, Any]] = [
    # Interior walls / dividers
    {"name": "ReceivingDivider", "kind": "wall", "bounds": [-9.65, -9.35, -10.80, -0.90]},
    {"name": "ElectricalWest", "kind": "wall", "bounds": [-10.05, -8.15, 5.75, 6.05]},
    {"name": "ElectricalEast", "kind": "wall", "bounds": [-4.90, -0.46, 5.75, 6.05]},
    {"name": "ElectricalEnd", "kind": "wall", "bounds": [-0.47, -0.23, 5.75, 10.85]},
    {"name": "ProcessGuardWall", "kind": "wall", "bounds": [3.15, 7.35, 5.69, 5.95]},
    # Receiving zone equipment
    {"name": "DockCharger", "kind": "dock", "bounds": [-12.83, -11.17, -10.31, -9.69]},
    {"name": "ReceivingRack0", "kind": "equipment", "bounds": [-16.66, -15.24, 2.20, 4.50]},
    {"name": "ReceivingRack1", "kind": "equipment", "bounds": [-16.66, -15.24, 5.03, 7.33]},
    {"name": "ReceivingRack2", "kind": "equipment", "bounds": [-16.66, -15.24, 8.00, 10.30]},
    {"name": "DispatchBench", "kind": "equipment", "bounds": [-16.99, -15.97, 0.93, 2.17]},
    {"name": "ServiceRack0", "kind": "equipment", "bounds": [-7.98, -6.02, -9.22, -7.98]},
    {"name": "ServiceRack1", "kind": "equipment", "bounds": [-5.50, -3.54, -9.22, -7.98]},
    # Electrical switchgear cabinets
    {"name": "Switchboard0", "kind": "equipment", "bounds": [-9.63, -7.97, 9.37, 10.53]},
    {"name": "Switchboard1", "kind": "equipment", "bounds": [-7.33, -5.67, 9.37, 10.53]},
    {"name": "Switchboard2", "kind": "equipment", "bounds": [-4.73, -3.07, 9.37, 10.53]},
    {"name": "Switchboard3", "kind": "equipment", "bounds": [-2.38, -0.72, 9.37, 10.53]},
    # Water treatment central skid island
    {"name": "WaterIslandSkid", "kind": "equipment", "bounds": [-3.80, 4.00, -2.45, 1.40]},
    # Air systems cabinets & receiver
    {"name": "AirCabinet0", "kind": "equipment", "bounds": [15.53, 16.95, 3.15, 7.75]},
    {"name": "AirCabinet1", "kind": "equipment", "bounds": [15.53, 16.95, 0.53, 3.07]},
    {"name": "AirCabinet2", "kind": "equipment", "bounds": [15.53, 16.95, -4.68, -0.12]},
    {"name": "AirReceiver", "kind": "equipment", "bounds": [15.40, 16.84, -7.35, -5.77]},
]


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    key = (int(size), bool(bold))
    cached = _FONT_CACHE.get(key)
    if cached is not None:
        return cached
    candidates = (
        [r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\arial.ttf"]
        if bold
        else [r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\arial.ttf"]
    )
    for path in candidates:
        if Path(path).is_file():
            try:
                font = ImageFont.truetype(path, size)
                _FONT_CACHE[key] = font
                return font
            except Exception:
                pass
    font = ImageFont.load_default()
    _FONT_CACHE[key] = font
    return font


# Canonical 7-segment bitmaps: segments (a, b, c, d, e, f, g)
# a=top, b=upper-right, c=lower-right, d=bottom, e=lower-left, f=upper-left, g=middle
SEVEN_SEG_MAP: dict[str, tuple[int, int, int, int, int, int, int]] = {
    "0": (1, 1, 1, 1, 1, 1, 0),
    "1": (0, 1, 1, 0, 0, 0, 0),
    "2": (1, 1, 0, 1, 1, 0, 1),
    "3": (1, 1, 1, 1, 0, 0, 1),
    "4": (0, 1, 1, 0, 0, 1, 1),
    "5": (1, 0, 1, 1, 0, 1, 1),
    "6": (1, 0, 1, 1, 1, 1, 1),
    "7": (1, 1, 1, 0, 0, 0, 0),
    "8": (1, 1, 1, 1, 1, 1, 1),
    "9": (1, 1, 1, 1, 0, 1, 1),
    " ": (0, 0, 0, 0, 0, 0, 0),
}


def draw_seven_seg_digit(
    img: np.ndarray,
    x0: int,
    y0: int,
    w: int,
    h: int,
    char: str,
    on_color: tuple[int, int, int],
    off_color: tuple[int, int, int] = (22, 36, 40),
) -> None:
    """Draw a crisp Contract-1 §3.1 rectangular 7-segment digit (RGB uint8)."""
    bits = SEVEN_SEG_MAP.get(char, (0, 0, 0, 0, 0, 0, 0))
    t = max(5, int(round(w * 0.19)))
    pad = max(1, t // 3)
    mid_y = y0 + h // 2

    rects = [
        (x0 + t, y0, x0 + w - t, y0 + t),                              # a: top
        (x0 + w - t, y0 + t, x0 + w, mid_y - pad),                     # b: upper-right
        (x0 + w - t, mid_y + pad, x0 + w, y0 + h - t),                 # c: lower-right
        (x0 + t, y0 + h - t, x0 + w - t, y0 + h),                      # d: bottom
        (x0, mid_y + pad, x0 + t, y0 + h - t),                         # e: lower-left
        (x0, y0 + t, x0 + t, mid_y - pad),                             # f: upper-left
        (x0 + t, mid_y - t // 2, x0 + w - t, mid_y + (t - t // 2)),    # g: middle
    ]
    for bit, (rx1, ry1, rx2, ry2) in zip(bits, rects):
        color = on_color if bit else off_color
        cv2.rectangle(img, (rx1, ry1), (rx2, ry2), color, -1)


def _canonical_instrument_u(station_id: str, suffix: str) -> float:
    """Return Contract 1 §2.2 horizontal panel coordinate u_m for instrument suffix."""
    if station_id == "V03":
        return {"C": -0.575, "H": -0.210, "G": 0.150, "T": 0.510}[suffix]
    return {"C": -0.575, "H": -0.195, "G": 0.185, "T": 0.565}[suffix]


class FallbackInstrumentSimulator:
    """Contract-1 §6 compliant local simulator used when sim/instrument_simulator.py is absent."""

    def __init__(
        self,
        seed: int = 42,
        mode: str = "normal",
        run_index: int = 0,
        defects: dict[str, str] | None = None,
    ) -> None:
        self.seed = int(seed)
        self.mode = str(mode)
        self.run_index = int(run_index)
        self._defects: dict[str, str] = dict(defects or {})
        self._overrides: dict[str, float] = {}
        self._base_values = self._load_base_values()
        self._values = self._generate_values()
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)

    @staticmethod
    def _load_base_values() -> dict[str, float]:
        if DEFAULT_EVAL_JSON.is_file():
            try:
                data = json.loads(DEFAULT_EVAL_JSON.read_text(encoding="utf-8"))
                raw = data.get("normal", {})
                out: dict[str, float] = {}
                for k, v in raw.items():
                    if isinstance(v, (int, float)):
                        out[k] = float(v)
                return out
            except Exception:
                pass
        # Fallback defaults if evaluation.json is missing
        out = {}
        for sid in STATION_TAG_MAP:
            out[f"{sid}T"] = 42.0
            out[f"{sid}G"] = 3.2
            out[f"{sid}H"] = 48.0
            out[f"{sid}C"] = 610.0
        return out

    def _generate_values(self) -> dict[str, float]:
        rng = np.random.default_rng(self.seed + self.run_index * 997)
        vals: dict[str, float] = {}
        for sid in STATION_TAG_MAP:
            base_t = float(self._base_values.get(f"{sid}T", 40.0))
            base_g = float(self._base_values.get(f"{sid}G", 3.0))
            base_h = float(self._base_values.get(f"{sid}H", 48.0))
            base_c = float(self._base_values.get(f"{sid}C", 600.0))

            drift_t = self.run_index * 1.4 + float(rng.uniform(-2.0, 2.0))
            drift_g = self.run_index * 0.4 + float(rng.uniform(-0.5, 0.8))
            drift_h = self.run_index * 0.7 + float(rng.uniform(-2.0, 2.0))
            drift_c = self.run_index * 22.0 + float(rng.uniform(-25.0, 25.0))

            t_val = round(float(np.clip(base_t + drift_t, 16.0, 62.0)), 1)
            g_val = round(float(np.clip(base_g + drift_g, 0.5, 9.0)), 1)
            h_val = round(float(np.clip(base_h + drift_h, 32.0, 63.0)), 1)
            c_val = float(int(round(np.clip(base_c + drift_c, 390.0, 960.0))))

            if self.mode == "warning" and sid in ("P03", "E03"):
                t_val = 72.5
                g_val = 14.8
                c_val = 1240.0
            elif self.mode == "alarm" and sid in ("P03", "P04"):
                t_val = 88.0
                g_val = 26.4
                c_val = 1780.0
            elif self.mode == "mixed":
                if sid == "P03":
                    g_val = 24.6
                elif sid == "P04":
                    t_val = 84.5
                elif sid == "E03":
                    c_val = 1260.0

            vals[f"{sid}T"] = t_val
            vals[f"{sid}G"] = g_val
            vals[f"{sid}H"] = h_val
            vals[f"{sid}C"] = c_val

        if self.mode == "realistic":
            sids = list(STATION_TAG_MAP.keys())
            plan_rng = np.random.default_rng((self.seed * 7919 + self.run_index * 104729 + 17) & 0xFFFFFFFF)
            n_alarms = int(plan_rng.integers(1, 3))
            n_warnings = int(plan_rng.integers(1, 3))
            picks = list(plan_rng.choice(sids, size=n_alarms + n_warnings, replace=False))
            alarm_sufs = list(plan_rng.choice(["T", "G", "C"], size=n_alarms, replace=False))
            warn_sufs = list(plan_rng.choice(["T", "G", "H", "C"], size=n_warnings, replace=False))
            for sid, suf in zip(picks[:n_alarms], alarm_sufs):
                if suf == "T":
                    vals[f"{sid}T"] = round(float(plan_rng.uniform(86.0, 108.0)), 1)
                elif suf == "G":
                    vals[f"{sid}G"] = round(float(plan_rng.uniform(22.0, 38.0)), 1)
                else:
                    vals[f"{sid}C"] = float(int(round(plan_rng.uniform(1650.0, 2600.0))))
            for sid, suf in zip(picks[n_alarms:], warn_sufs):
                if suf == "T":
                    vals[f"{sid}T"] = round(float(plan_rng.uniform(68.0, 78.0)), 1)
                elif suf == "G":
                    vals[f"{sid}G"] = round(float(plan_rng.uniform(12.0, 18.0)), 1)
                elif suf == "H":
                    vals[f"{sid}H"] = round(
                        float(plan_rng.uniform(21.5, 25.5) if plan_rng.random() < 0.45 else plan_rng.uniform(68.5, 73.5)),
                        1,
                    )
                else:
                    vals[f"{sid}C"] = float(int(round(plan_rng.uniform(1120.0, 1420.0))))
        return vals

    def set_defect(self, instrument_id: str, defect: str | None) -> None:
        if defect is None:
            self._defects.pop(instrument_id, None)
        else:
            self._defects[instrument_id] = str(defect)

    def set_value_override(self, instrument_id: str, value: float) -> None:
        self._overrides[instrument_id] = float(value)

    def get_value(self, instrument_id: str) -> float:
        if instrument_id in self._overrides:
            return self._overrides[instrument_id]
        return self._values.get(instrument_id, 0.0)

    def get_readings_map(self, run_index: int | None = None) -> dict[str, float]:
        if run_index is None or int(run_index) == self.run_index:
            out = dict(self._values)
        else:
            saved = self.run_index
            try:
                self.run_index = int(run_index)
                out = self._generate_values()
            finally:
                self.run_index = saved
        out.update(self._overrides)
        return out

    def get_anomalies(self, run_index: int | None = None) -> list[dict[str, Any]]:
        from backend.models import evaluate_threshold_value

        readings = self.get_readings_map(run_index=run_index)
        meta = {
            "T": ("temperature", "°C"),
            "G": ("gas", "% LEL"),
            "H": ("humidity", "% RH"),
            "C": ("carbon_dioxide", "ppm"),
        }
        anomalies: list[dict[str, Any]] = []
        for sid in STATION_TAG_MAP:
            for suf, (kind, unit) in meta.items():
                iid = f"{sid}{suf}"
                val = float(readings.get(iid, 0.0))
                status = evaluate_threshold_value(kind, val)
                if status in ("warning", "alarm"):
                    anomalies.append({
                        "station": sid,
                        "station_id": sid,
                        "instrument_id": iid,
                        "instrument_type": kind,
                        "value": val,
                        "unit": unit,
                        "status": status,
                    })
        anomalies.sort(key=lambda item: (0 if item["status"] == "alarm" else 1, item["instrument_id"]))
        return anomalies

    def get_defect(self, instrument_id: str) -> str | None:
        return self._defects.get(instrument_id)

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
        """Render a Contract-1 compliant RGB uint8 station panel image."""
        panel = self._render_canonical_panel(station_id)
        out_w, out_h = int(resolution[0]), int(resolution[1])

        # Background factory wall
        canvas = np.full((out_h, out_w, 3), (44, 52, 62), dtype=np.uint8)
        # Subtle wall vertical seams
        for sx in range(0, out_w, 160):
            cv2.line(canvas, (sx, 0), (sx, out_h), (36, 43, 52), 2)

        # Project canonical 1680x960 panel into target camera frame with distance & mild tilt
        scale = min((out_w * 0.86) / 1680.0, (out_h * 0.86) / 960.0) * (1.85 / max(1.1, distance_m))
        pw = 1680.0 * scale
        ph = 960.0 * scale
        cx = out_w * 0.5 + yaw_deg * 2.2
        cy = out_h * 0.5 + pitch_deg * 2.0
        dx_skew = math.tan(math.radians(np.clip(yaw_deg, -20.0, 20.0))) * ph * 0.06
        dy_skew = math.tan(math.radians(np.clip(pitch_deg, -12.0, 12.0))) * pw * 0.05

        src = np.array([[0, 0], [1680, 0], [1680, 960], [0, 960]], dtype=np.float32)
        dst = np.array(
            [
                [cx - pw / 2 + dx_skew, cy - ph / 2 - dy_skew],
                [cx + pw / 2 - dx_skew, cy - ph / 2 + dy_skew],
                [cx + pw / 2 + dx_skew, cy + ph / 2 + dy_skew],
                [cx - pw / 2 - dx_skew, cy + ph / 2 - dy_skew],
            ],
            dtype=np.float32,
        )
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(panel, H, (out_w, out_h), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(
            np.full((960, 1680), 255, dtype=np.uint8), H, (out_w, out_h), flags=cv2.INTER_NEAREST
        )
        canvas[mask > 0] = warped[mask > 0]

        # Frame-level blur defect if any station instrument requests blur
        station_defects = [self._defects.get(f"{station_id}{s}") for s in ("T", "G", "H", "C")]
        if lighting == "challenging":
            # Warm dim industrial lighting cast
            canvas_f = canvas.astype(np.float32)
            canvas_f[:, :, 0] *= 0.84
            canvas_f[:, :, 1] *= 0.78
            canvas_f[:, :, 2] *= 0.72
            canvas = np.clip(canvas_f, 0, 255).astype(np.uint8)

        if noise_std > 0.0:
            rng = np.random.default_rng(
                (self.seed * 31 + STATION_TAG_MAP.get(station_id, 1) * 17 + self.run_index * 13) & 0xFFFFFFFF
            )
            noise = rng.normal(0.0, noise_std, size=canvas.shape)
            canvas = np.clip(canvas.astype(np.float32) + noise, 0, 255).astype(np.uint8)

        if "blur" in station_defects:
            canvas = cv2.GaussianBlur(canvas, (23, 23), 7.5)

        return canvas

    def _render_canonical_panel(self, station_id: str) -> np.ndarray:
        """Render exact 1680x960 canonical panel (1000 px/m, px=840+u*1000, py=480-v*1000)."""
        W, H = 1680, 960
        img = np.full((H, W, 3), (62, 68, 76), dtype=np.uint8)
        # Brushed steel panel frame & recessed inner plate
        cv2.rectangle(img, (8, 8), (W - 9, H - 9), (98, 108, 118), 6)
        cv2.rectangle(img, (24, 24), (W - 25, H - 25), (52, 58, 66), -1)
        # Subtle horizontal brushed lines
        for y in range(28, H - 28, 6):
            img[y : y + 1, 28 : W - 28] = (56, 62, 70)
        # Corner mounting bolts
        for bx, by in ((46, 46), (W - 46, 46), (46, H - 46), (W - 46, H - 46)):
            cv2.circle(img, (bx, by), 10, (140, 148, 156), -1)
            cv2.circle(img, (bx, by), 10, (35, 38, 42), 2)

        # AprilTag at u_m=0.0, v_m=-0.345 -> center (840, 825)
        tag_id = STATION_TAG_MAP.get(station_id, 1)
        # White quiet zone 190x190
        cv2.rectangle(img, (840 - 95, 825 - 95), (840 + 95, 825 + 95), (248, 248, 248), -1)
        # Inner black marker 150x150: TL=(765,750), BR=(915,900)
        tag_gray = cv2.aruco.generateImageMarker(self._aruco_dict, tag_id, 150)
        tag_rgb = cv2.cvtColor(tag_gray, cv2.COLOR_GRAY2RGB)
        img[750:900, 765:915] = tag_rgb

        # Left station plate (u_m=-0.45, v_m=-0.345 -> cx=390, cy=825, 520x120)
        cv2.rectangle(img, (130, 765), (650, 885), (30, 38, 48), -1)
        cv2.rectangle(img, (130, 765), (650, 885), (140, 154, 168), 3)
        # Right zone plate (u_m=+0.45, v_m=-0.345 -> cx=1290, cy=825, 520x120)
        cv2.rectangle(img, (1030, 765), (1550, 885), (26, 46, 58), -1)
        cv2.rectangle(img, (1030, 765), (1550, 885), (6, 182, 212), 3)

        # Draw plate typography via Pillow
        pil_img = Image.fromarray(img)
        draw = ImageDraw.Draw(pil_img)
        f_plate = _load_font(44, bold=True)
        f_zone = _load_font(30, bold=True)
        draw.text((225, 800), f"STATION {station_id}", fill=(238, 244, 250), font=f_plate)
        zone_code = {"R": "receiving", "E": "electrical", "P": "water", "V": "air"}.get(station_id[0], "receiving")
        zone_ru = ZONE_LABELS_RU.get(zone_code, zone_code).upper()
        draw.text((1065, 808), zone_ru, fill=(102, 240, 255), font=f_zone)
        img = np.array(pil_img)

        # Render the 4 mandatory instruments at exact Contract 1 coordinates
        self._draw_co2(img, station_id)
        self._draw_humidity(img, station_id)
        self._draw_gas(img, station_id)
        self._draw_temperature(img, station_id)
        return img

    def _apply_instrument_defect(
        self,
        img: np.ndarray,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        defect: str | None,
    ) -> None:
        if not defect or defect == "missing":
            return
        if defect == "glare":
            # Intense specular washout across the display/dial region
            overlay = img[y1:y2, x1:x2].astype(np.float32)
            hh, ww = overlay.shape[:2]
            yy, xx = np.mgrid[0:hh, 0:ww]
            cx, cy = ww * 0.48, hh * 0.48
            dist = np.sqrt(((xx - cx) / (ww * 0.45)) ** 2 + ((yy - cy) / (hh * 0.45)) ** 2)
            glare = np.clip(1.35 - dist * 0.85, 0.0, 1.0)[:, :, None]
            washed = overlay * (1.0 - glare * 0.92) + 255.0 * (glare * 0.96)
            img[y1:y2, x1:x2] = np.clip(washed, 0, 255).astype(np.uint8)
        elif defect == "occluded":
            # Opaque dark-orange industrial cover/object blocking >70% of the instrument
            w = x2 - x1
            h = y2 - y1
            cv2.rectangle(
                img,
                (x1 + int(w * 0.05), y1 + int(h * 0.05)),
                (x2 - int(w * 0.05), y2 - int(h * 0.08)),
                (92, 62, 34),
                -1,
            )
            for k in range(0, w + h, 36):
                cv2.line(img, (x1 + k, y1), (x1, y1 + k), (195, 130, 30), 8)
            cv2.rectangle(
                img,
                (x1 + int(w * 0.05), y1 + int(h * 0.05)),
                (x2 - int(w * 0.05), y2 - int(h * 0.08)),
                (35, 28, 22),
                4,
            )
        elif defect == "display_defect":
            # Corrupted dead black/magenta bands across screen
            h = y2 - y1
            cv2.rectangle(img, (x1 + 8, y1 + int(h * 0.2)), (x2 - 8, y1 + int(h * 0.8)), (8, 10, 12), -1)
            cv2.rectangle(img, (x1 + 20, y1 + int(h * 0.35)), (x2 - 30, y1 + int(h * 0.46)), (220, 40, 180), -1)
            cv2.rectangle(img, (x1 + 40, y1 + int(h * 0.56)), (x2 - 15, y1 + int(h * 0.65)), (250, 250, 250), -1)

    def _draw_missing_mount(self, img: np.ndarray, cx: int, cy: int, w: int, h: int) -> None:
        x1, y1 = cx - w // 2, cy - h // 2
        x2, y2 = cx + w // 2, cy + h // 2
        cv2.rectangle(img, (x1 + 12, y1 + 12), (x2 - 12, y2 - 12), (46, 51, 58), -1)
        cv2.rectangle(img, (x1 + 12, y1 + 12), (x2 - 12, y2 - 12), (74, 80, 88), 2)
        for hx, hy in ((x1 + 40, y1 + 40), (x2 - 40, y1 + 40), (x1 + 40, y2 - 40), (x2 - 40, y2 - 40)):
            cv2.circle(img, (hx, hy), 9, (18, 20, 24), -1)

    def _draw_co2(self, img: np.ndarray, station_id: str) -> None:
        inst_id = f"{station_id}C"
        u_m = _canonical_instrument_u(station_id, "C")
        cx = int(round(840.0 + u_m * 1000.0))
        cy = 480
        defect = self.get_defect(inst_id)
        if defect == "missing":
            self._draw_missing_mount(img, cx, cy, 340, 340)
            return

        # Housing 340x340 dark anodized #2A333C
        x1, y1, x2, y2 = cx - 170, cy - 170, cx + 170, cy + 170
        cv2.rectangle(img, (x1, y1), (x2, y2), (42, 51, 60), -1)
        cv2.rectangle(img, (x1, y1), (x2, y2), (105, 118, 130), 4)
        # Screen centered at (cx, 480 - 30 = 450), size 260x130
        sx1, sy1, sx2, sy2 = cx - 130, 450 - 65, cx + 130, 450 + 65
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (11, 16, 24), -1)
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (75, 92, 108), 2)

        val = int(round(self.get_value(inst_id)))
        text = f"{val:4d}"[-4:]
        # Digit band y in [0.16, 0.78], x in [0.08, 0.88]
        band_x = sx1 + int(260 * 0.08)
        band_w = int(260 * 0.80)
        band_y = sy1 + int(130 * 0.18)
        band_h = int(130 * 0.58)
        slot_w = band_w // 4
        digit_w = max(18, int(slot_w * 0.74))
        for i, ch in enumerate(text):
            dx = band_x + i * slot_w + (slot_w - digit_w) // 2
            draw_seven_seg_digit(img, dx, band_y, digit_w, band_h, ch, (240, 247, 255), (20, 28, 38))

        # Status LED bar at bottom
        led_col = (52, 245, 136) if val <= 1000 else ((255, 190, 46) if val <= 1500 else (255, 59, 48))
        cv2.rectangle(img, (cx - 90, y2 - 36), (cx + 90, y2 - 22), led_col, -1)
        cv2.putText(img, "CO2 NDIR", (sx1 + 8, sy1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 175, 200), 1, cv2.LINE_AA)
        cv2.putText(img, "ppm", (sx2 - 42, sy2 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (175, 205, 225), 1, cv2.LINE_AA)

        self._apply_instrument_defect(img, sx1 - 12, sy1 - 12, sx2 + 12, sy2 + 12, defect)

    def _draw_humidity(self, img: np.ndarray, station_id: str) -> None:
        inst_id = f"{station_id}H"
        u_m = _canonical_instrument_u(station_id, "H")
        cx = int(round(840.0 + u_m * 1000.0))
        cy = 480
        defect = self.get_defect(inst_id)
        if defect == "missing":
            self._draw_missing_mount(img, cx, cy, 330, 370)
            return

        # Grey-teal IP65 housing #265C66
        x1, y1, x2, y2 = cx - 165, cy - 185, cx + 165, cy + 185
        cv2.rectangle(img, (x1, y1), (x2, y2), (38, 92, 102), -1)
        cv2.rectangle(img, (x1, y1), (x2, y2), (96, 152, 162), 4)
        # Screen centered at (cx, 480 - 35 = 445), size 250x130
        sx1, sy1, sx2, sy2 = cx - 125, 445 - 65, cx + 125, 445 + 65
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (12, 23, 26), -1)
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (82, 142, 152), 2)

        val = float(np.clip(self.get_value(inst_id), 0.0, 99.9))
        s = f"{val:04.1f}"  # "XX.X"
        digits = [s[0], s[1], s[3]]
        band_x = sx1 + int(250 * 0.08)
        band_w = int(250 * 0.80)
        band_y = sy1 + int(130 * 0.18)
        band_h = int(130 * 0.58)
        slot_w = band_w // 3
        digit_w = max(20, int(slot_w * 0.66))
        for i, ch in enumerate(digits):
            offset = 10 if i == 2 else 0
            dx = band_x + i * slot_w + (slot_w - digit_w) // 2 + offset
            draw_seven_seg_digit(img, dx, band_y, digit_w, band_h, ch, (102, 240, 255), (20, 36, 40))
        # Decimal point between digit 1 and digit 2
        dp_x = band_x + 2 * slot_w + 2
        dp_y = band_y + band_h - 6
        cv2.circle(img, (dp_x, dp_y), 5, (102, 240, 255), -1)

        cv2.putText(img, "HUMIDITY", (sx1 + 8, sy1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (145, 220, 235), 1, cv2.LINE_AA)
        cv2.putText(img, "% RH", (sx2 - 48, sy2 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (165, 235, 245), 1, cv2.LINE_AA)
        self._apply_instrument_defect(img, sx1 - 12, sy1 - 12, sx2 + 12, sy2 + 12, defect)

    def _draw_gas(self, img: np.ndarray, station_id: str) -> None:
        inst_id = f"{station_id}G"
        u_m = _canonical_instrument_u(station_id, "G")
        cx = int(round(840.0 + u_m * 1000.0))
        cy = 480
        defect = self.get_defect(inst_id)
        if defect == "missing":
            self._draw_missing_mount(img, cx, cy, 340, 390)
            return

        # Yellow housing #E8A817
        x1, y1, x2, y2 = cx - 170, cy - 195, cx + 170, cy + 195
        cv2.rectangle(img, (x1, y1), (x2, y2), (232, 168, 23), -1)
        cv2.rectangle(img, (x1, y1), (x2, y2), (168, 118, 12), 4)
        # Screen centered at (cx, 480 - 40 = 440), size 260x135
        sx1, sy1, sx2, sy2 = cx - 130, 440 - 67, cx + 130, 440 + 68
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (11, 19, 22), -1)
        cv2.rectangle(img, (sx1, sy1), (sx2, sy2), (72, 82, 86), 2)

        val = float(np.clip(self.get_value(inst_id), 0.0, 50.0))
        if val <= 10.0:
            col = (52, 245, 136)
        elif val <= 20.0:
            col = (255, 190, 46)
        else:
            col = (255, 59, 48)
        s = f"{val:04.1f}"
        digits = [s[0], s[1], s[3]]
        band_x = sx1 + int(260 * 0.08)
        band_w = int(260 * 0.80)
        band_y = sy1 + int(135 * 0.18)
        band_h = int(135 * 0.58)
        slot_w = band_w // 3
        digit_w = max(20, int(slot_w * 0.66))
        for i, ch in enumerate(digits):
            offset = 10 if i == 2 else 0
            dx = band_x + i * slot_w + (slot_w - digit_w) // 2 + offset
            draw_seven_seg_digit(img, dx, band_y, digit_w, band_h, ch, col, (22, 36, 40))
        dp_x = band_x + 2 * slot_w + 2
        dp_y = band_y + band_h - 6
        cv2.circle(img, (dp_x, dp_y), 5, col, -1)

        # Bottom sensor grille & 3 LEDs
        cv2.circle(img, (cx, y2 - 52), 34, (45, 50, 56), -1)
        for lx, lcol in ((cx - 45, (52, 245, 136)), (cx, (255, 190, 46)), (cx + 45, (255, 59, 48))):
            cv2.circle(img, (lx, sy2 + 22), 7, lcol, -1)

        cv2.putText(img, "CH4 GAS", (sx1 + 8, sy1 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 215, 210), 1, cv2.LINE_AA)
        cv2.putText(img, "% LEL", (sx2 - 54, sy2 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        self._apply_instrument_defect(img, sx1 - 12, sy1 - 12, sx2 + 12, sy2 + 12, defect)

    def _draw_temperature(self, img: np.ndarray, station_id: str) -> None:
        inst_id = f"{station_id}T"
        u_m = _canonical_instrument_u(station_id, "T")
        cx = int(round(840.0 + u_m * 1000.0))
        cy = 480
        defect = self.get_defect(inst_id)
        if defect == "missing":
            self._draw_missing_mount(img, cx, cy, 352, 352)
            return

        # Steel circular housing R_outer=176, white dial R_dial=145
        cv2.circle(img, (cx, cy), 176, (158, 166, 174), -1)
        cv2.circle(img, (cx, cy), 176, (72, 78, 86), 5)
        cv2.circle(img, (cx, cy), 152, (92, 98, 106), 4)
        cv2.circle(img, (cx, cy), 145, (242, 244, 240), -1)

        # Colored arc segments (OpenCV ellipse uses CW degrees from +X; Contract 1 has +Y up!)
        # Value v in 0..120 -> angle_ccw = 225 - 270*v/120 -> screen angle CW from +X = -angle_ccw
        def draw_arc(v_start: float, v_end: float, color: tuple[int, int, int]) -> None:
            pts = []
            for k in range(36):
                v = v_start + (v_end - v_start) * k / 35.0
                ang = math.radians(225.0 - 270.0 * v / 120.0)
                px = int(round(cx + 128 * math.cos(ang)))
                py = int(round(cy - 128 * math.sin(ang)))
                pts.append([px, py])
            cv2.polylines(img, [np.array(pts, dtype=np.int32)], False, color, 8, cv2.LINE_AA)

        draw_arc(0.0, 65.0, (24, 168, 96))
        draw_arc(65.0, 80.0, (235, 165, 22))
        draw_arc(80.0, 120.0, (218, 42, 38))

        # Major ticks every 20 °C
        for v in range(0, 121, 10):
            ang = math.radians(225.0 - 270.0 * v / 120.0)
            r_in = 104 if v % 20 == 0 else 114
            r_out = 123
            p1 = (int(round(cx + r_in * math.cos(ang))), int(round(cy - r_in * math.sin(ang))))
            p2 = (int(round(cx + r_out * math.cos(ang))), int(round(cy - r_out * math.sin(ang))))
            cv2.line(img, p1, p2, (28, 32, 36), 3 if v % 20 == 0 else 2, cv2.LINE_AA)

        cv2.putText(img, "TEMP C", (cx - 38, cy + 72), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (45, 52, 60), 2, cv2.LINE_AA)

        # Vivid red needle #D91E18 at angle = 225 - 270*val/120
        val = float(np.clip(self.get_value(inst_id), 0.0, 120.0))
        ang = math.radians(225.0 - 270.0 * val / 120.0)
        tip = (int(round(cx + 118 * math.cos(ang))), int(round(cy - 118 * math.sin(ang))))
        tail = (int(round(cx - 24 * math.cos(ang))), int(round(cy + 24 * math.sin(ang))))
        perp_x, perp_y = -math.sin(ang), -math.cos(ang)
        poly = np.array(
            [
                tip,
                (int(round(tail[0] + 6 * perp_x)), int(round(tail[1] + 6 * perp_y))),
                (int(round(tail[0] - 6 * perp_x)), int(round(tail[1] - 6 * perp_y))),
            ],
            dtype=np.int32,
        )
        cv2.fillConvexPoly(img, poly, (217, 30, 24), cv2.LINE_AA)
        cv2.circle(img, (cx, cy), 14, (36, 40, 46), -1)

        self._apply_instrument_defect(img, cx - 148, cy - 148, cx + 148, cy + 148, defect)


class FallbackTruthProvider:
    """Strictly isolated truth provider matching Contract 1 §6."""

    def __init__(self, simulator: FallbackInstrumentSimulator) -> None:
        self._sim = simulator

    def get_station_truth(self, station_id: str) -> dict[str, dict[str, Any]]:
        specs = (
            ("T", "temperature", "°C"),
            ("G", "gas", "% LEL"),
            ("H", "humidity", "% RH"),
            ("C", "carbon_dioxide", "ppm"),
        )
        out: dict[str, dict[str, Any]] = {}
        for suffix, kind, unit in specs:
            inst_id = f"{station_id}{suffix}"
            defect = self._sim.get_defect(inst_id)
            readable = defect is None
            out[inst_id] = {
                "value": None if defect == "missing" else self._sim.get_value(inst_id),
                "readable": readable,
                "defect": defect,
                "unit": unit,
                "instrument_type": kind,
            }
        return out


def create_instrument_simulator(
    seed: int = 42,
    mode: str = "normal",
    run_index: int = 0,
    defects: dict[str, str] | None = None,
) -> tuple[Any, Any, bool]:
    """Lazily instantiate real sim.instrument_simulator if merged, else Contract-1 fallback."""
    try:
        from sim.instrument_simulator import InstrumentSimulator, TruthProvider  # type: ignore

        sim = InstrumentSimulator(seed=seed, mode=mode, run_index=run_index, defects=defects)
        truth = TruthProvider(sim)
        return sim, truth, True
    except Exception:
        sim = FallbackInstrumentSimulator(seed=seed, mode=mode, run_index=run_index, defects=defects)
        truth = FallbackTruthProvider(sim)
        return sim, truth, False


class MockGo2Adapter(RobotHAL):
    """Autonomous Demo Bench HAL implementing smooth Factory V2 navigation, LiDAR, and camera."""

    mode_name: str = "mock"

    def __init__(
        self,
        site_json_path: str | Path = DEFAULT_SITE_JSON,
        *,
        seed: int = 101,
        cruise_speed_mps: float = 2.4,
        yaw_speed_dps: float = 160.0,
        time_scale: float = 1.0,
        battery_return_pct: float = 20.0,
        battery_drain_pct_per_min: float = 2.5,
        battery_charge_pct_per_s: float = 9.0,
        obstacle_stop_distance_m: float = 1.0,
        obstacle_wait_limit_s: float = 10.0,
        camera_views_dir: str | Path | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self.site_json_path = Path(site_json_path)
        self.camera_views_dir = Path(camera_views_dir) if camera_views_dir is not None else DEFAULT_CAMERA_VIEWS_DIR
        self._camera_view_cache: dict[str, tuple[float, np.ndarray]] = {}
        self._corridor_phase: float = 0.0
        self.site_data = json.loads(self.site_json_path.read_text(encoding="utf-8"))
        self.world_waypoints: dict[str, tuple[float, float]] = {
            k: (float(v[0]), float(v[1]))
            for k, v in self.site_data.get("world_waypoints", {}).items()
        }
        self.primary_route: list[str] = list(self.site_data.get("routes", {}).get("primary", []))
        self.bypass_route: list[str] = list(self.site_data.get("routes", {}).get("bypass", []))
        self.bounds_xy: tuple[float, float, float, float] = tuple(
            float(v) for v in self.site_data.get("interior_bounds_xy_m", [-17, 17, -11, 11])
        )  # type: ignore[assignment]

        self._graph = self._build_navigation_graph()

        spawn = self.site_data.get("robot_spawn", {"position": [-12.0, -8.3, 0.0], "yaw_deg": 90.0})
        self._pose = RobotPose(
            float(spawn["position"][0]),
            float(spawn["position"][1]),
            float(spawn.get("yaw_deg", 90.0)),
        )
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._connected = True
        self._localization_ok = True
        self._localization_cov = 0.02
        self._battery_pct = 96.0
        self._charging = False
        self._docked = True
        self._estop_active = False
        self._manual_mode = False
        self._stop_requested = False

        self.cruise_speed_mps = float(cruise_speed_mps)
        self.yaw_speed_dps = float(yaw_speed_dps)
        self.time_scale = max(0.0, float(time_scale))
        self.battery_return_pct = float(battery_return_pct)
        self.battery_drain_pct_per_min = float(battery_drain_pct_per_min)
        self.battery_charge_pct_per_s = float(battery_charge_pct_per_s)
        self.obstacle_stop_distance_m = float(obstacle_stop_distance_m)
        self.obstacle_wait_limit_s = float(obstacle_wait_limit_s)

        # Dynamic obstacle & fault states
        self._obstacle_active = False
        self._obstacle_xy: tuple[float, float] = (5.0, 3.78)
        self._obstacle_clears_after_s: float | None = None
        self._obstacle_detected = False
        self._obstacle_distance_m: float | None = None
        self._obstacle_wait_elapsed_s = 0.0
        self._rerouting = False
        self._north_aisle_blocked = False
        self._unreachable_stations: set[str] = set()
        self._localization_fault_active = False
        self._lighting = "normal"

        self._active_path: list[list[float]] = []
        self._current_station_id: str | None = None
        self._last_frame_rgb: np.ndarray | None = None
        self._last_frame_ts: float = 0.0
        self._last_capture_pitch_deg: float = 10.5
        self._obstacle_callback: Callable[[str, dict[str, Any]], None] | None = None
        self._sim_seed: int = int(seed)
        self._sim_mode: str = "normal"
        self._sim_run_index: int = 0

        self.simulator, self.truth_provider, self.using_real_simulator = create_instrument_simulator(
            seed=seed, mode="normal", run_index=0
        )

    @property
    def last_capture_pitch_deg(self) -> float:
        return self._last_capture_pitch_deg

    def set_obstacle_callback(self, cb: Callable[[str, dict[str, Any]], None] | None) -> None:
        self._obstacle_callback = cb

    def reconfigure_simulator(
        self,
        *,
        seed: int = 101,
        mode: str = "normal",
        run_index: int = 0,
        defects: dict[str, str] | None = None,
        value_overrides: dict[str, float] | None = None,
        lighting: str = "normal",
    ) -> None:
        with self._lock:
            self._sim_seed = int(seed)
            self._sim_mode = str(mode)
            self._sim_run_index = int(run_index)
            self.simulator, self.truth_provider, self.using_real_simulator = create_instrument_simulator(
                seed=seed, mode=mode, run_index=run_index, defects=defects
            )
            if value_overrides:
                for inst_id, val in value_overrides.items():
                    self.simulator.set_value_override(inst_id, val)
            self._lighting = lighting

    def get_readings_map(self, run_index: int | None = None) -> dict[str, float]:
        with self._lock:
            return dict(self.simulator.get_readings_map(run_index=run_index))

    def get_anomalies(self, run_index: int | None = None) -> list[dict[str, Any]]:
        with self._lock:
            return list(self.simulator.get_anomalies(run_index=run_index))

    def get_station_truth(self, station_id: str) -> dict[str, dict[str, Any]]:
        """Return simulation ground truth for backend evaluation (never exposed to cv/)."""
        with self._lock:
            return self.truth_provider.get_station_truth(station_id)

    def teleport(self, x: float, y: float, yaw_deg: float = 0.0) -> None:
        with self._lock:
            self._pose = RobotPose(float(x), float(y), float(yaw_deg))
            self._docked = math.hypot(x - DOCK_XY[0], y - DOCK_XY[1]) < 0.8

    def set_battery_pct(self, pct: float) -> None:
        with self._lock:
            self._battery_pct = float(np.clip(pct, 1.0, 100.0))

    # --- RobotHAL Implementation ---
    def connect(self) -> bool:
        with self._lock:
            self._connected = True
            return True

    def disconnect(self) -> None:
        with self._lock:
            self._vx = self._vy = self._wz = 0.0
            self._connected = False

    def stop(self) -> None:
        with self._lock:
            self._stop_requested = True
            self._vx = self._vy = self._wz = 0.0

    def safe_stop(self) -> None:
        with self._lock:
            self._estop_active = True
            self._stop_requested = True
            self._vx = self._vy = self._wz = 0.0

    def clear_safe_stop(self) -> None:
        with self._lock:
            self._estop_active = False
            self._stop_requested = False

    def set_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        with self._lock:
            if self._estop_active:
                self._vx = self._vy = self._wz = 0.0
                return False
            self._manual_mode = True
            vx_c = float(np.clip(vx, -1.2, 1.2))
            vy_c = float(np.clip(vy, -0.8, 0.8))
            wz_c = float(np.clip(wz, -1.8, 1.8))
            dt = float(np.clip(duration_s, 0.05, 2.0))
            self._vx, self._vy, self._wz = vx_c, vy_c, wz_c
            yaw_rad = math.radians(self._pose.yaw_deg)
            nx = self._pose.x + (vx_c * math.cos(yaw_rad) - vy_c * math.sin(yaw_rad)) * dt
            ny = self._pose.y + (vx_c * math.sin(yaw_rad) + vy_c * math.cos(yaw_rad)) * dt
            nx = float(np.clip(nx, self.bounds_xy[0] + 0.6, self.bounds_xy[1] - 0.6))
            ny = float(np.clip(ny, self.bounds_xy[2] + 0.6, self.bounds_xy[3] - 0.6))
            nyaw = (self._pose.yaw_deg + math.degrees(wz_c * dt) + 180.0) % 360.0 - 180.0
            self._pose = RobotPose(nx, ny, nyaw)
            self._docked = math.hypot(nx - DOCK_XY[0], ny - DOCK_XY[1]) < 0.8
            self._charging = False
            # Settle velocities after teleop pulse
            self._vx = self._vy = self._wz = 0.0
            return True

    def inject_fault(self, fault_type: str, params: dict[str, Any] | None = None) -> None:
        p = params or {}
        with self._lock:
            if fault_type == "human_obstacle":
                self._obstacle_active = True
                xy = p.get("xy", (5.0, 3.78))
                self._obstacle_xy = (float(xy[0]), float(xy[1]))
                self._obstacle_clears_after_s = p.get("clears_after_s")
                self._north_aisle_blocked = False
                self._obstacle_wait_elapsed_s = 0.0
                self._rerouting = False
            elif fault_type == "clear_obstacle":
                self._obstacle_active = False
                self._obstacle_detected = False
                self._obstacle_distance_m = None
                self._obstacle_wait_elapsed_s = 0.0
                self._rerouting = False
                self._north_aisle_blocked = False
            elif fault_type == "unreachable_station":
                sid = p.get("station_id")
                if sid:
                    self._unreachable_stations.add(str(sid))
                for s in p.get("station_ids", []):
                    self._unreachable_stations.add(str(s))
            elif fault_type == "localization_lost":
                self._localization_fault_active = True
                self._localization_ok = False
                self._localization_cov = float(p.get("cov", 1.25))
                self._vx = self._vy = self._wz = 0.0
            elif fault_type == "localization_restore":
                self._localization_fault_active = False
                self._localization_ok = True
                self._localization_cov = 0.02
            elif fault_type == "low_battery":
                self._battery_pct = float(p.get("battery_pct", 18.0))
                self._charging = False
            elif fault_type == "defect":
                inst_id = p.get("instrument_id")
                defect = p.get("defect")
                if inst_id:
                    self.simulator.set_defect(str(inst_id), defect)
            elif fault_type == "value_override":
                inst_id = p.get("instrument_id")
                val = p.get("value")
                if inst_id is not None and val is not None:
                    self.simulator.set_value_override(str(inst_id), float(val))
            elif fault_type == "lighting":
                self._lighting = str(p.get("lighting", "challenging"))
            elif fault_type == "estop":
                self.safe_stop()

    def clear_faults(self) -> None:
        with self._lock:
            self._obstacle_active = False
            self._obstacle_detected = False
            self._obstacle_distance_m = None
            self._obstacle_wait_elapsed_s = 0.0
            self._rerouting = False
            self._north_aisle_blocked = False
            self._unreachable_stations.clear()
            self._localization_fault_active = False
            self._localization_ok = True
            self._localization_cov = 0.02
            self._lighting = "normal"
            self._estop_active = False
            self._stop_requested = False

    def get_telemetry(self) -> RobotTelemetry:
        with self._lock:
            pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
            lidar = self._compute_lidar_scan(pose)
            voltage_v = round(26.0 + 6.8 * (self._battery_pct / 100.0), 2)
            drain_rate = max(0.5, self.battery_drain_pct_per_min)
            remaining_min = round(max(0.0, self._battery_pct / drain_rate), 1)
            return RobotTelemetry(
                pose=pose,
                vx=round(self._vx, 3),
                vy=round(self._vy, 3),
                wz=round(self._wz, 3),
                connected=self._connected,
                localization_ok=self._localization_ok,
                localization_cov=round(self._localization_cov, 3),
                battery_pct=round(self._battery_pct, 1),
                charging=self._charging,
                docked=self._docked,
                voltage_v=voltage_v,
                remaining_min=remaining_min,
                dock_xy=DOCK_XY,
                estop_active=self._estop_active,
                obstacle_detected=self._obstacle_detected,
                obstacle_distance_m=(
                    round(self._obstacle_distance_m, 3)
                    if self._obstacle_distance_m is not None
                    else None
                ),
                obstacle_xy=self._obstacle_xy if (self._obstacle_active or self._obstacle_detected) else None,
                obstacle_wait_elapsed_s=round(self._obstacle_wait_elapsed_s, 2),
                obstacle_wait_limit_s=self.obstacle_wait_limit_s,
                rerouting=self._rerouting,
                manual_mode=self._manual_mode,
                lidar_points=lidar,
                active_path=[list(pt) for pt in self._active_path],
                mode=self.mode_name,
            )

    def navigate_to(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        station_id: str | None = None,
        timeout_s: float = 120.0,
        cancel_check: Any = None,
        *,
        is_dock_return: bool = False,
    ) -> NavigationResult:
        t0 = time.monotonic()
        with self._lock:
            self._stop_requested = False
            self._manual_mode = False
            self._charging = False
            self._current_station_id = None
            if self._estop_active:
                return NavigationResult("estop", RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg), 0.0, False, "ESTOP_ACTIVE", "E-STOP защёлкнут")
            if self._localization_fault_active:
                return NavigationResult("localization_lost", RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg), 0.0, False, "LOCALIZATION_LOST", "Потеря локализации")
            if station_id and station_id in self._unreachable_stations:
                return NavigationResult("unreachable", RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg), 0.2, False, "WAYPOINT_UNREACHABLE", f"Станция {station_id} временно недоступна")

            path = self._plan_path((self._pose.x, self._pose.y), (float(x), float(y)), block_north=self._north_aisle_blocked)
            self._active_path = [[round(px, 3), round(py, 3)] for px, py in path]

        sim_dt = 0.1  # 10 Hz kinematics step
        sim_elapsed = 0.0
        rerouted = False
        idx = 0
        notified_obstacle = False

        while idx < len(path):
            if sim_elapsed > timeout_s:
                with self._lock:
                    self._vx = self._vy = self._wz = 0.0
                    self._active_path = []
                return NavigationResult("failed", RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg), sim_elapsed, rerouted, "NAV_TIMEOUT", "Превышено время навигации")

            # Check cancel/pause/estop/localization/battery
            status_interrupt = self._check_interrupts(cancel_check, is_dock_return=is_dock_return)
            if status_interrupt is not None:
                code, msg = status_interrupt
                with self._lock:
                    self._vx = self._vy = self._wz = 0.0
                return NavigationResult(code, RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg), sim_elapsed, rerouted, code.upper(), msg)

            tx, ty = path[idx]
            with self._lock:
                cx, cy, cyaw = self._pose.x, self._pose.y, self._pose.yaw_deg
                dx, dy = tx - cx, ty - cy
                dist = math.hypot(dx, dy)

                if dist < 0.14:
                    self._pose = RobotPose(tx, ty, cyaw)
                    idx += 1
                    self._active_path = [[round(px, 3), round(py, 3)] for px, py in path[idx:]]
                    continue

                desired_yaw = math.degrees(math.atan2(dy, dx))
                # Check dynamic obstacle ahead in forward corridor
                if self._obstacle_active and not self._north_aisle_blocked:
                    ox, oy = self._obstacle_xy
                    obs_dx, obs_dy = ox - cx, oy - cy
                    obs_dist = math.hypot(obs_dx, obs_dy)
                    obs_bearing = abs(_angle_diff_deg(math.degrees(math.atan2(obs_dy, obs_dx)), desired_yaw))
                    if obs_bearing <= 45.0 and obs_dist <= self.obstacle_stop_distance_m + 0.18:
                        # Guarantee full stop at distance >= stop_distance_m (1.0 m)
                        safe_dist = max(self.obstacle_stop_distance_m + 0.02, obs_dist)
                        self._vx = self._vy = self._wz = 0.0
                        self._pose = RobotPose(cx, cy, desired_yaw)
                        self._obstacle_detected = True
                        self._obstacle_distance_m = safe_dist
                        self._obstacle_wait_elapsed_s += sim_dt
                        wait_el = self._obstacle_wait_elapsed_s
                        clears_after = self._obstacle_clears_after_s

                        if not notified_obstacle:
                            notified_obstacle = True
                            self._emit_obstacle("stopped", {
                                "distance_m": round(safe_dist, 3),
                                "obstacle_xy": list(self._obstacle_xy),
                                "wait_limit_s": self.obstacle_wait_limit_s,
                            })

                        if clears_after is not None and wait_el >= clears_after:
                            self._obstacle_active = False
                            self._obstacle_detected = False
                            self._obstacle_distance_m = None
                            self._obstacle_wait_elapsed_s = 0.0
                            notified_obstacle = False
                            self._emit_obstacle("cleared", {"wait_elapsed_s": round(wait_el, 2)})
                        elif wait_el >= self.obstacle_wait_limit_s:
                            # Trigger bypass reroute via southern corridor
                            self._north_aisle_blocked = True
                            self._rerouting = True
                            self._obstacle_detected = False
                            rerouted = True
                            path = self._plan_path((cx, cy), (float(x), float(y)), block_north=True)
                            self._active_path = [[round(px, 3), round(py, 3)] for px, py in path]
                            idx = 0
                            self._emit_obstacle("rerouted", {
                                "wait_elapsed_s": round(wait_el, 2),
                                "distance_m": round(safe_dist, 3),
                                "bypass_path": self._active_path,
                            })
                        sim_elapsed += sim_dt
                        # Sleep outside lock below
                        need_sleep = True
                    else:
                        need_sleep = False
                else:
                    need_sleep = False

                if not need_sleep:
                    # Compute step keeping guaranteed >= 1.0 m margin from active obstacle
                    step = min(dist, self.cruise_speed_mps * sim_dt)
                    if self._obstacle_active and not self._north_aisle_blocked:
                        ox, oy = self._obstacle_xy
                        obs_dx, obs_dy = ox - cx, oy - cy
                        obs_dist = math.hypot(obs_dx, obs_dy)
                        obs_bearing = abs(_angle_diff_deg(math.degrees(math.atan2(obs_dy, obs_dx)), desired_yaw))
                        if obs_bearing <= 45.0:
                            max_safe_step = max(0.0, obs_dist - (self.obstacle_stop_distance_m + 0.05))
                            step = min(step, max_safe_step)

                    nx = cx + (dx / dist) * step
                    ny = cy + (dy / dist) * step
                    yaw_diff = _angle_diff_deg(desired_yaw, cyaw)
                    max_yaw_step = self.yaw_speed_dps * sim_dt
                    nyaw = cyaw + float(np.clip(yaw_diff, -max_yaw_step, max_yaw_step))
                    nyaw = (nyaw + 180.0) % 360.0 - 180.0

                    self._pose = RobotPose(nx, ny, nyaw)
                    self._vx = step / sim_dt
                    self._vy = 0.0
                    self._wz = math.radians(np.clip(yaw_diff, -max_yaw_step, max_yaw_step)) / sim_dt
                    self._docked = math.hypot(nx - DOCK_XY[0], ny - DOCK_XY[1]) < 0.8
                    # Drain battery gently during motion
                    self._battery_pct = max(
                        1.0,
                        self._battery_pct - (self.battery_drain_pct_per_min / 60.0) * sim_dt,
                    )
                    self._active_path = [[round(nx, 3), round(ny, 3)]] + [
                        [round(px, 3), round(py, 3)] for px, py in path[idx:]
                    ]
                    sim_elapsed += sim_dt

            if self.time_scale > 0.0:
                time.sleep(sim_dt * self.time_scale)

        # Final orientation alignment & stop
        with self._lock:
            self._pose = RobotPose(float(x), float(y), float(yaw_deg))
            self._vx = self._vy = self._wz = 0.0
            self._active_path = []
            self._rerouting = False
            self._obstacle_detected = False
            self._docked = math.hypot(self._pose.x - DOCK_XY[0], self._pose.y - DOCK_XY[1]) < 0.8
            self._current_station_id = station_id
            final_pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)

        status = "blocked_rerouted" if rerouted else "reached"
        return NavigationResult(status=status, final_pose=final_pose, duration_s=round(sim_elapsed, 2), rerouted=rerouted)

    def _check_interrupts(self, cancel_check: Any, *, is_dock_return: bool) -> tuple[str, str] | None:
        with self._lock:
            if self._estop_active:
                return ("estop", "Аварийная остановка (E-STOP)")
            if self._localization_fault_active:
                return ("localization_lost", "Потеря локализации")
            if self._stop_requested:
                return ("paused", "Остановлено оператором")
            if not is_dock_return and self._battery_pct <= self.battery_return_pct:
                return ("low_battery", f"Низкий заряд батареи ({self._battery_pct:.1f}%)")
        if callable(cancel_check):
            res = cancel_check()
            if isinstance(res, str) and res:
                return (res, f"Прервано: {res}")
            if res is True:
                return ("cancelled", "Миссия отменена")
        return None

    def _emit_obstacle(self, event_kind: str, info: dict[str, Any]) -> None:
        if self._obstacle_callback is not None:
            try:
                self._obstacle_callback(event_kind, info)
            except Exception:
                pass

    def dock_and_charge(self, target_pct: float = 85.0, cancel_check: Any = None) -> bool:
        # First ensure we are at the dock if not close
        with self._lock:
            dist = math.hypot(self._pose.x - DOCK_XY[0], self._pose.y - DOCK_XY[1])
        if dist > 0.6:
            nav = self.navigate_to(DOCK_XY[0], DOCK_XY[1], 90.0, cancel_check=cancel_check, is_dock_return=True)
            if nav.status not in ("reached", "blocked_rerouted"):
                return False

        with self._lock:
            self._docked = True
            self._charging = True
            self._vx = self._vy = self._wz = 0.0

        sim_dt = 0.1
        while True:
            with self._lock:
                if self._estop_active:
                    self._charging = False
                    return False
                if self._battery_pct >= target_pct:
                    self._battery_pct = min(100.0, max(self._battery_pct, target_pct))
                    self._charging = False
                    return True
                self._battery_pct = min(100.0, self._battery_pct + self.battery_charge_pct_per_s * sim_dt)
            if callable(cancel_check):
                res = cancel_check()
                if res:
                    with self._lock:
                        self._charging = False
                    return False
            if self.time_scale > 0.0:
                time.sleep(sim_dt * self.time_scale)

    def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
        with self._lock:
            pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
            eff_lighting = lighting if lighting != "normal" else self._lighting
            sid = station_id or self._current_station_id
            if sid and sid in STATION_TAG_MAP:
                # Realistic upward PTZ mast pitch tilt (+8.5..+13.5 deg, strictly within +8..+14 deg)
                # matching Go2 top-deck PTZ looking up at chest-height panels; cleanly rectified by AprilTag+Homography.
                tag_num = int(STATION_TAG_MAP.get(sid, 1))
                ptz_pitch_deg = round(8.5 + ((tag_num - 1) % 6) * 1.0, 1)
                self._last_capture_pitch_deg = ptz_pitch_deg
                rgb = self.simulator.render_station_frame(
                    station_id=sid,
                    lighting=eff_lighting,
                    yaw_deg=0.0,
                    pitch_deg=ptz_pitch_deg,
                    distance_m=1.88,
                    noise_std=1.2,
                    resolution=(1280, 720),
                )
            else:
                rgb = self.render_corridor_view(pose)
            self._last_frame_rgb = rgb
            self._last_frame_ts = time.monotonic()
            return CapturedFrame(
                image_rgb=rgb,
                width=int(rgb.shape[1]),
                height=int(rgb.shape[0]),
                timestamp_utc=_utc_now_iso(),
                source="mock_sim",
                lighting=eff_lighting,
                pose=pose,
                station_hint=sid,
            )

    def get_live_camera_rgb(self) -> np.ndarray:
        """Return a fresh live camera image (station panel if inspecting, corridor view if moving)."""
        with self._lock:
            if (
                self._last_frame_rgb is not None
                and self._current_station_id is not None
                and abs(self._vx) < 0.05
                and abs(self._wz) < 0.05
            ):
                return self._last_frame_rgb.copy()
            pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
            return self.render_corridor_view(pose)

    def _load_camera_view(self, view_key: str) -> np.ndarray | None:
        """Load and cache an RTX camera PNG from ``assets/ui_camera_views/scene_<key>.png``."""
        img_path = self.camera_views_dir / f"scene_{view_key}.png"
        if not img_path.is_file():
            return None
        try:
            mtime = img_path.stat().st_mtime
        except OSError:
            return None
        cached = self._camera_view_cache.get(view_key)
        if cached is not None and cached[0] == mtime:
            return cached[1]
        try:
            bgr = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
            if bgr is None:
                return None
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            self._camera_view_cache[view_key] = (mtime, rgb)
            return rgb
        except Exception:
            return None

    def _resolve_camera_zone(self, pose: RobotPose) -> tuple[str, str, tuple[str, ...]]:
        """Map robot world (x, y) coordinates to Factory V2 zone and prioritized RTX view keys."""
        if math.hypot(pose.x - DOCK_XY[0], pose.y - DOCK_XY[1]) <= 3.2 or (pose.x < -9.5 and pose.y < -5.8):
            return ("dock", "ПРИЁМКА • ДОК-СТАНЦИЯ", ("dock", "receiving", "overview"))
        if pose.x <= -9.4 and pose.y <= 3.0:
            return ("receiving", "ПРИЁМКА", ("receiving", "dock", "overview"))
        if -10.5 <= pose.x <= -0.2 and pose.y >= 5.2:
            return ("electrical", "ЭЛЕКТРОЩИТОВАЯ", ("electrical", "overview"))
        if pose.x >= 9.0:
            return ("air", "ВЕНТИЛЯЦИЯ И ВОЗДУХ", ("air", "overview"))
        if -5.0 <= pose.x <= 9.0 and -3.5 <= pose.y <= 5.5:
            return ("water", "ВОДОПОДГОТОВКА", ("water", "overview"))
        label = "ЦЕХ-2 • ОБЪЕЗДНОЙ КОРИДОР" if self._rerouting else "ЦЕХ-2 • ОБЩИЙ ВИД"
        return ("overview", label, ("overview", "water", "dock"))

    @staticmethod
    def _crop_kinematic_rtx(
        src_rgb: np.ndarray,
        pose: RobotPose,
        speed_mps: float,
        phase: float,
        out_size: tuple[int, int] = (960, 540),
        zoom_override: float | None = None,
    ) -> np.ndarray:
        """Apply smooth kinematic pan, zoom, and subtle quadruped head-bob crop to an RTX render."""
        sh, sw = src_rgb.shape[:2]
        out_w, out_h = out_size
        if zoom_override is not None:
            zoom = float(np.clip(zoom_override, 0.72, 0.96))
        else:
            zoom = float(np.clip(0.88 + 0.03 * math.sin(pose.x * 0.35 + pose.y * 0.25), 0.84, 0.93))

        cw = max(64, min(sw, int(round(sw * zoom))))
        ch = max(36, min(sh, int(round(cw * (out_h / out_w)))))
        if ch > sh:
            ch = sh
            cw = max(64, min(sw, int(round(ch * (out_w / out_h)))))

        margin_x = max(0, sw - cw)
        margin_y = max(0, sh - ch)

        pan_norm = float(
            np.clip(
                0.62 * math.sin(math.radians(pose.yaw_deg)) + 0.38 * math.sin(pose.x * 0.28 - pose.y * 0.19),
                -1.0,
                1.0,
            )
        )
        bob_amp = 0.42 if speed_mps > 0.05 else 0.12
        bob_freq = 2.4 if speed_mps > 0.05 else 0.55
        bob_norm = float(np.clip(bob_amp * math.sin(phase * bob_freq), -1.0, 1.0))

        x0 = int(round(margin_x * (0.5 + 0.45 * pan_norm)))
        y0 = int(round(margin_y * (0.5 + 0.45 * bob_norm)))
        x0 = max(0, min(margin_x, x0))
        y0 = max(0, min(margin_y, y0))

        cropped = src_rgb[y0 : y0 + ch, x0 : x0 + cw]
        interp = cv2.INTER_AREA if cw >= out_w else cv2.INTER_LINEAR
        return cv2.resize(cropped, (out_w, out_h), interpolation=interp)

    @staticmethod
    def _blend_rect(
        img: np.ndarray,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        color: tuple[int, int, int],
        alpha: float,
    ) -> None:
        h, w = img.shape[:2]
        rx1, ry1 = max(0, x1), max(0, y1)
        rx2, ry2 = min(w, x2), min(h, y2)
        if rx2 <= rx1 or ry2 <= ry1:
            return
        roi = img[ry1:ry2, rx1:rx2].astype(np.float32)
        col = np.array(color, dtype=np.float32)
        img[ry1:ry2, rx1:rx2] = np.clip(roi * (1.0 - alpha) + col * alpha, 0, 255).astype(np.uint8)

    def _render_procedural_corridor_bg(self, pose: RobotPose, w: int, h: int) -> np.ndarray:
        """Clean procedural corridor fallback used ONLY if RTX PNG views are missing."""
        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[: h // 2, :] = (24, 32, 44)
        img[h // 2 :, :] = (46, 52, 60)

        vx_pt = int(w * 0.5 + math.sin(math.radians(pose.yaw_deg)) * 35)
        vy_pt = int(h * 0.46)
        for corner in ((0, 0), (w, 0), (0, h), (w, h)):
            cv2.line(img, (vx_pt, vy_pt), corner, (66, 78, 92), 2, cv2.LINE_AA)
        for k in range(1, 7):
            t = (k / 6.0) ** 1.5
            y_line = int(vy_pt + (h - vy_pt) * t)
            cv2.line(img, (0, y_line), (w, y_line), (58, 66, 76), 1)
        cv2.line(img, (vx_pt - 45, vy_pt + 20), (int(w * 0.16), h), (220, 170, 32), 4, cv2.LINE_AA)
        cv2.line(img, (vx_pt + 45, vy_pt + 20), (int(w * 0.84), h), (220, 170, 32), 4, cv2.LINE_AA)
        for k in range(1, 5):
            t = k / 5.0
            ly = int(vy_pt * (1.0 - t * 0.78))
            half_w = int(60 + 220 * t)
            cv2.rectangle(img, (vx_pt - half_w, ly - 5), (vx_pt + half_w, ly + 5), (195, 228, 245), -1)

        if self._obstacle_detected:
            wx, wy = vx_pt, int(h * 0.54)
            cv2.rectangle(img, (wx - 34, wy + 30), (wx - 8, wy + 130), (35, 42, 54), -1)
            cv2.rectangle(img, (wx + 8, wy + 30), (wx + 34, wy + 130), (35, 42, 54), -1)
            cv2.rectangle(img, (wx - 46, wy - 60), (wx + 46, wy + 35), (242, 188, 20), -1)
            cv2.rectangle(img, (wx - 46, wy - 20), (wx + 46, wy - 6), (235, 245, 250), -1)
            cv2.rectangle(img, (wx - 46, wy + 6), (wx + 46, wy + 20), (235, 245, 250), -1)
            cv2.circle(img, (wx, wy - 86), 22, (215, 178, 148), -1)
            cv2.ellipse(img, (wx, wy - 96), (28, 16), 0, 180, 360, (245, 200, 18), -1)
        return img

    def render_corridor_view(self, pose: RobotPose) -> np.ndarray:
        """Render photorealistic RTX 1st-person industrial view with kinematic motion & SCADA HUD."""
        w, h = 960, 540
        speed_mps = math.hypot(self._vx, self._vy) + 0.25 * abs(self._wz)
        self._corridor_phase += 0.32 if speed_mps > 0.05 else 0.14
        phase = self._corridor_phase

        _zone_key, zone_label_ru, candidates = self._resolve_camera_zone(pose)

        used_rtx = False
        used_worker_rtx = False
        img: np.ndarray | None = None

        if self._obstacle_detected:
            worker_src = self._load_camera_view("worker")
            if worker_src is not None:
                dist_m = float(self._obstacle_distance_m or 1.05)
                # Keep full worker (hard hat to boots) visible inside the frame with subtle distance framing
                worker_zoom = float(np.clip(0.95 + (dist_m - 1.0) * 0.04, 0.94, 0.98))
                img = self._crop_kinematic_rtx(
                    worker_src, pose, speed_mps=0.0, phase=phase, out_size=(w, h), zoom_override=worker_zoom
                )
                used_rtx = True
                used_worker_rtx = True

        if img is None:
            for key in candidates:
                src = self._load_camera_view(key)
                if src is not None:
                    img = self._crop_kinematic_rtx(src, pose, speed_mps=speed_mps, phase=phase, out_size=(w, h))
                    used_rtx = True
                    break

        if img is None:
            img = self._render_procedural_corridor_bg(pose, w, h)

        if self._lighting == "challenging":
            img_f = img.astype(np.float32)
            img_f[:, :, 0] *= 0.86
            img_f[:, :, 1] *= 0.80
            img_f[:, :, 2] *= 0.74
            img = np.clip(img_f, 0, 255).astype(np.uint8)

        # Dynamic obstacle safety bounding box + live wait timer overlay
        obstacle_bbox: tuple[int, int, int, int] | None = None
        if self._obstacle_detected:
            if used_worker_rtx:
                bx1, by1, bx2, by2 = int(w * 0.39), 40, int(w * 0.61), h - 32
            else:
                vx_pt = int(w * 0.5 + math.sin(math.radians(pose.yaw_deg)) * 35)
                bx1, by1, bx2, by2 = vx_pt - 72, int(h * 0.30), vx_pt + 72, int(h * 0.82)
            obstacle_bbox = (bx1, by1, bx2, by2)
            self._blend_rect(img, bx1, by1, bx2, by2, (239, 68, 68), 0.11)
            # Crisp crimson bounding box & reinforced corner brackets
            cv2.rectangle(img, (bx1, by1), (bx2, by2), (239, 68, 68), 2, cv2.LINE_AA)
            corner = 22
            for cx, cy, sx, sy in (
                (bx1, by1, 1, 1),
                (bx2, by1, -1, 1),
                (bx1, by2, 1, -1),
                (bx2, by2, -1, -1),
            ):
                cv2.line(img, (cx, cy), (cx + sx * corner, cy), (255, 92, 92), 4, cv2.LINE_AA)
                cv2.line(img, (cx, cy), (cx, cy + sy * corner), (255, 92, 92), 4, cv2.LINE_AA)
            # Subtle perimeter safety frame
            cv2.rectangle(img, (2, 36), (w - 3, h - 28), (220, 38, 38), 2)

            # Crimson obstacle distance pill cleanly docked on top-left (never covering worker head)
            tag_x1, tag_y1, tag_x2, tag_y2 = 16, 46, 256, 76
            self._blend_rect(img, tag_x1, tag_y1, tag_x2, tag_y2, (195, 24, 38), 0.90)
            cv2.rectangle(img, (tag_x1, tag_y1), (tag_x2, tag_y2), (255, 110, 110), 1)
            # Subtle leader line connecting distance tag to bounding box corner
            cv2.line(img, (tag_x2, (tag_y1 + tag_y2) // 2), (bx1, by1 + 20), (248, 113, 113), 1, cv2.LINE_AA)

            # Wait progress bar panel (top-right under HUD bar)
            bar_x1, bar_y1, bar_x2, bar_y2 = w - 264, 46, w - 16, 102
            self._blend_rect(img, bar_x1, bar_y1, bar_x2, bar_y2, (28, 12, 18), 0.80)
            cv2.rectangle(img, (bar_x1, bar_y1), (bar_x2, bar_y2), (239, 68, 68), 1)
            wait_limit = max(0.1, float(self.obstacle_wait_limit_s))
            frac = float(np.clip(self._obstacle_wait_elapsed_s / wait_limit, 0.0, 1.0))
            pb_x1, pb_y1, pb_x2, pb_y2 = bar_x1 + 12, bar_y2 - 14, bar_x2 - 12, bar_y2 - 6
            cv2.rectangle(img, (pb_x1, pb_y1), (pb_x2, pb_y2), (65, 28, 34), -1)
            fill_x = pb_x1 + int(round((pb_x2 - pb_x1) * frac))
            if fill_x > pb_x1:
                cv2.rectangle(img, (pb_x1, pb_y1), (fill_x, pb_y2), (248, 113, 113), -1)

        # Minimal translucent top & bottom SCADA HUD strips
        self._blend_rect(img, 0, 0, w, 34, (8, 13, 24), 0.72)
        cv2.line(img, (0, 34), (w, 34), (30, 58, 82), 1)
        self._blend_rect(img, 0, h - 26, w, h, (8, 13, 24), 0.66)
        cv2.line(img, (0, h - 26), (w, h - 26), (30, 58, 82), 1)

        # Status dot in top-left
        dot_color = (
            (239, 68, 68)
            if (self._estop_active or self._obstacle_detected)
            else ((245, 158, 11) if self._rerouting else ((16, 185, 129) if self._charging else (6, 182, 212)))
        )
        cv2.circle(img, (18, 17), 5, dot_color, -1, cv2.LINE_AA)

        if self._estop_active:
            self._blend_rect(img, w // 2 - 220, h // 2 - 34, w // 2 + 220, h // 2 + 34, (175, 20, 28), 0.88)
            cv2.rectangle(img, (w // 2 - 220, h // 2 - 34), (w // 2 + 220, h // 2 + 34), (255, 120, 120), 2)

        # Crisp Russian Cyrillic typography via cached Pillow TTF fonts
        pil = Image.fromarray(img)
        draw = ImageDraw.Draw(pil)
        f_top_bold = _load_font(14, bold=True)
        f_top = _load_font(13, bold=False)
        f_sub = _load_font(12, bold=False)
        f_badge = _load_font(13, bold=True)

        draw.text((32, 8), f"GO2 FRONT CAM  •  {zone_label_ru}", fill=(226, 242, 255), font=f_top_bold)

        right_hud = (
            f"X {pose.x:+.2f} м  Y {pose.y:+.2f} м  Ψ {pose.yaw_deg:+.0f}°   |   "
            f"АКБ {self._battery_pct:.0f}%   |   "
            f"{'РУЧН' if self._manual_mode else 'АВТО'}"
        )
        draw.text((w - 395, 9), right_hud, fill=(148, 226, 245), font=f_top)

        if self._estop_active:
            state_txt = "E-STOP АКТИВЕН"
            state_col = (255, 130, 130)
        elif self._obstacle_detected:
            state_txt = "ОСТАНОВКА: ЧЕЛОВЕК В КОРИДОРЕ"
            state_col = (255, 145, 145)
        elif self._rerouting:
            state_txt = "ОБЪЕЗД ПО ЮЖНОМУ КОРИДОРУ"
            state_col = (252, 211, 77)
        elif self._charging:
            state_txt = "ЗАРЯДКА НА ДОК-СТАНЦИИ"
            state_col = (110, 231, 183)
        else:
            state_txt = "ШТАТНЫЙ ОБХОД"
            state_col = (165, 243, 252)

        src_tag = "RTX ВИД" if used_rtx else "СХЕМА"
        draw.text(
            (14, h - 20),
            f"{src_tag}  •  V = {speed_mps:.2f} м/с  •  {state_txt}",
            fill=state_col,
            font=f_sub,
        )
        draw.text((w - 205, h - 20), "ЦЕХ-2 • FACTORY V2 • MOCK", fill=(148, 163, 184), font=f_sub)

        if self._obstacle_detected and obstacle_bbox is not None:
            dist_m = float(self._obstacle_distance_m or 1.05)
            draw.text(
                (28, 52),
                f"ПРЕПЯТСТВИЕ • {dist_m:.2f} м",
                fill=(255, 255, 255),
                font=f_badge,
            )
            bar_x1, bar_y1 = w - 264, 46
            draw.text(
                (bar_x1 + 12, bar_y1 + 7),
                f"ОЖИДАНИЕ {self._obstacle_wait_elapsed_s:.1f} / {self.obstacle_wait_limit_s:.1f} с",
                fill=(254, 202, 202),
                font=f_badge,
            )
            draw.text(
                (bar_x1 + 12, bar_y1 + 25),
                "Ожидание освобождения прохода",
                fill=(203, 213, 225),
                font=f_sub,
            )

        if self._estop_active:
            f_estop = _load_font(22, bold=True)
            draw.text(
                (w // 2 - 190, h // 2 - 14),
                "АВАРИЙНАЯ ОСТАНОВКА (E-STOP)",
                fill=(255, 255, 255),
                font=f_estop,
            )

        return np.array(pil)

    # --- Waypoint Graph & Path Planning ---
    def _build_navigation_graph(self) -> dict[str, list[tuple[str, float]]]:
        adj: dict[str, dict[str, float]] = {k: {} for k in self.world_waypoints}

        def link(a: str, b: str) -> None:
            if a in self.world_waypoints and b in self.world_waypoints and a != b:
                ax, ay = self.world_waypoints[a]
                bx, by = self.world_waypoints[b]
                d = math.hypot(bx - ax, by - ay)
                adj[a][b] = d
                adj[b][a] = d

        for seq in (self.primary_route, self.bypass_route):
            for u, v in zip(seq, seq[1:]):
                # Do not add a direct jump across the north pump aisle bypassing P01..P04
                if {u, v} == {"west_split", "east_join"}:
                    continue
                link(u, v)

        # Ensure full bypass loop connectivity
        link("west_split", "P01")
        link("P01", "P02")
        link("P02", "P03")
        link("P03", "P04")
        link("P04", "east_join")
        link("east_join", "air_crossover")
        link("air_crossover", "V01")
        link("V01", "V02")
        link("V02", "V03")
        link("V03", "V04")
        link("west_split", "blind_corner")
        link("blind_corner", "south_west")
        link("south_west", "south_east")
        link("south_east", "east_join")
        link("west_split", "electrical_door")
        link("electrical_door", "E02")
        link("E02", "E01")
        link("E02", "E03")
        link("E03", "E04")
        link("E02", "electrical_cross")
        link("R01_lane", "R02_lane")
        link("R02_lane", "R03_lane")
        link("R03_lane", "R04_lane")
        link("R04_lane", "receiving_north")
        link("receiving_north", "blind_corner")
        link("parking", "R01_lane")
        link("parking", "R01")

        return {k: list(v.items()) for k, v in adj.items()}

    def _nearest_node(self, xy: tuple[float, float]) -> str:
        best_k = "parking"
        best_d = 1e9
        for k, (nx, ny) in self.world_waypoints.items():
            d = math.hypot(nx - xy[0], ny - xy[1])
            if d < best_d:
                best_d = d
                best_k = k
        return best_k

    def _plan_path(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        block_north: bool = False,
    ) -> list[tuple[float, float]]:
        if math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]) < 0.2:
            return [goal_xy]

        start_node = self._nearest_node(start_xy)
        goal_node = self._nearest_node(goal_xy)

        blocked_edges = (
            {
                ("P04", "east_join"),
                ("east_join", "P04"),
                ("west_split", "east_join"),
                ("east_join", "west_split"),
            }
            if block_north
            else set()
        )

        # Dijkstra shortest path on aisle graph
        pq: list[tuple[float, str]] = [(0.0, start_node)]
        dist: dict[str, float] = {start_node: 0.0}
        prev: dict[str, str | None] = {start_node: None}

        while pq:
            cur_d, u = heapq.heappop(pq)
            if u == goal_node:
                break
            if cur_d > dist.get(u, 1e9):
                continue
            for v, w in self._graph.get(u, ()):
                if (u, v) in blocked_edges:
                    continue
                nd = cur_d + w
                if nd < dist.get(v, 1e9):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))

        if goal_node not in prev:
            return [goal_xy]

        nodes: list[str] = []
        cur: str | None = goal_node
        while cur is not None:
            nodes.append(cur)
            cur = prev.get(cur)
        nodes.reverse()

        pts = [self.world_waypoints[n] for n in nodes]
        # Skip first point if we're already right on it
        if pts and math.hypot(pts[0][0] - start_xy[0], pts[0][1] - start_xy[1]) < 0.25:
            pts = pts[1:]
        if not pts or math.hypot(pts[-1][0] - goal_xy[0], pts[-1][1] - goal_xy[1]) > 0.15:
            pts.append(goal_xy)
        return pts

    # --- Vectorized 2D LiDAR Raycasting ---
    def _compute_lidar_scan(self, pose: RobotPose, num_rays: int = 72, max_range: float = 12.0) -> list[list[float]]:
        angles = np.linspace(0.0, 2.0 * math.pi, num_rays, endpoint=False) + math.radians(pose.yaw_deg)
        dx = np.cos(angles)
        dy = np.sin(angles)
        ox, oy = pose.x, pose.y
        best_t = np.full(num_rays, max_range, dtype=np.float64)

        # Intersect interior hall walls
        xmin, xmax, ymin, ymax = self.bounds_xy
        with np.errstate(divide="ignore", invalid="ignore"):
            for wall_x in (xmin, xmax):
                t = (wall_x - ox) / dx
                valid = (t > 0.08) & (t < best_t)
                iy = oy + t * dy
                valid &= (iy >= ymin) & (iy <= ymax)
                best_t = np.where(valid, t, best_t)
            for wall_y in (ymin, ymax):
                t = (wall_y - oy) / dy
                valid = (t > 0.08) & (t < best_t)
                ix = ox + t * dx
                valid &= (ix >= xmin) & (ix <= xmax)
                best_t = np.where(valid, t, best_t)

            # Intersect obstacle AABBs
            for obs in FACTORY_V2_OBSTACLES:
                bx0, bx1, by0, by1 = obs["bounds"]
                tx0 = np.where(np.abs(dx) > 1e-8, (bx0 - ox) / dx, -np.inf if ox >= bx0 else np.inf)
                tx1 = np.where(np.abs(dx) > 1e-8, (bx1 - ox) / dx, np.inf if ox <= bx1 else -np.inf)
                ty0 = np.where(np.abs(dy) > 1e-8, (by0 - oy) / dy, -np.inf if oy >= by0 else np.inf)
                ty1 = np.where(np.abs(dy) > 1e-8, (by1 - oy) / dy, np.inf if oy <= by1 else -np.inf)
                tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
                tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
                hit = (tmax >= np.maximum(tmin, 0.08)) & (tmin > 0.08) & (tmin < best_t)
                best_t = np.where(hit, tmin, best_t)

        # Intersect dynamic worker obstacle cylinder if active
        if self._obstacle_active or self._obstacle_detected:
            cx, cy = self._obstacle_xy
            r = 0.35
            fx, fy = ox - cx, oy - cy
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - r * r
            disc = b * b - 4.0 * c
            hit = disc >= 0.0
            sqrt_d = np.sqrt(np.maximum(disc, 0.0))
            t_hit = (-b - sqrt_d) * 0.5
            valid = hit & (t_hit > 0.08) & (t_hit < best_t)
            best_t = np.where(valid, t_hit, best_t)

        hx = np.round(ox + best_t * dx, 2)
        hy = np.round(oy + best_t * dy, 2)
        return [[float(x), float(y)] for x, y in zip(hx, hy)]


def _angle_diff_deg(target_deg: float, current_deg: float) -> float:
    return (target_deg - current_deg + 180.0) % 360.0 - 180.0
