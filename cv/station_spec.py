"""Static physical layout, calibration, and threshold specs for Factory V2/V3 panels.

Pure static geometry and industrial thresholds matching docs/contracts/SCENE_AND_CV_CONTRACT.md.
Zero runtime simulator, USD, backend, mission, or ground-truth imports.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import cv2
import numpy as np

# Canonical rectified panel image dimensions (1000 px / meter)
PANEL_WIDTH_PX: int = 1680
PANEL_HEIGHT_PX: int = 960
PX_PER_METER: float = 1000.0
PANEL_ORIGIN_X_PX: float = 840.0
PANEL_ORIGIN_Y_PX: float = 480.0

# AprilTag dictionary & canonical corner coordinates in rectified panel (TL, TR, BR, BL)
APRILTAG_DICT_ID: int = cv2.aruco.DICT_APRILTAG_36h11
TAG_CENTER_UM: float = 0.0
TAG_CENTER_VM: float = -0.345
TAG_INNER_SIZE_M: float = 0.150
TAG_QUIET_SIZE_M: float = 0.190

TAG_CORNERS_CANONICAL: np.ndarray = np.array(
    [
        [765.0, 750.0],  # TL: u=-0.075, v=-0.270
        [915.0, 750.0],  # TR: u=+0.075, v=-0.270
        [915.0, 900.0],  # BR: u=+0.075, v=-0.420
        [765.0, 900.0],  # BL: u=-0.075, v=-0.420
    ],
    dtype=np.float32,
)

PANEL_CORNERS_CANONICAL: np.ndarray = np.array(
    [
        [0.0, 0.0],
        [float(PANEL_WIDTH_PX), 0.0],
        [float(PANEL_WIDTH_PX), float(PANEL_HEIGHT_PX)],
        [0.0, float(PANEL_HEIGHT_PX)],
    ],
    dtype=np.float32,
)

# 16 stations -> AprilTag IDs 1..16
STATION_ORDER: tuple[str, ...] = (
    "R01", "R02", "R03", "R04",
    "E01", "E02", "E03", "E04",
    "P01", "P02", "P03", "P04",
    "V01", "V02", "V03", "V04",
)

TAG_ID_TO_STATION: dict[int, str] = {
    idx + 1: station_id for idx, station_id in enumerate(STATION_ORDER)
}
STATION_TO_TAG_ID: dict[str, int] = {
    station_id: tag_id for tag_id, station_id in TAG_ID_TO_STATION.items()
}

STATION_ZONES: dict[str, tuple[str, str]] = {
    **{f"R0{i}": ("receiving", "Приёмка") for i in range(1, 5)},
    **{f"E0{i}": ("electrical", "Электрощитовая") for i in range(1, 5)},
    **{f"P0{i}": ("water", "Водоподготовка") for i in range(1, 5)},
    **{f"V0{i}": ("air", "Вентиляция и воздух") for i in range(1, 5)},
}

# Valid contract error codes
VALID_ERROR_CODES: frozenset[str] = frozenset(
    {
        "glare",
        "occluded",
        "blur",
        "display_defect",
        "instrument_missing",
        "low_confidence",
        "digit_ambiguous",
        "panel_not_found",
        "needle_not_found",
    }
)

ERROR_LABELS_RU: dict[str, str] = {
    "glare": "блик",
    "occluded": "перекрыт",
    "blur": "размытие",
    "display_defect": "дефект экрана",
    "instrument_missing": "отсутствует",
    "low_confidence": "низк. увер.",
    "digit_ambiguous": "нечёткие цифры",
    "panel_not_found": "щит не найден",
    "needle_not_found": "стрелка не найдена",
}


@dataclass(frozen=True)
class InstrumentSpec:
    """Static physical specification of one panel-mounted instrument."""

    suffix: str
    instrument_type: str
    display_kind: str  # "analog" | "digital"
    unit: str
    u_m: float
    v_m: float
    housing_w_m: float
    housing_h_m: float
    # Analog-specific
    dial_radius_m: float = 0.0
    start_angle_deg: float = 225.0
    sweep_deg: float = 270.0
    direction: str = "clockwise"
    # Digital-specific
    screen_dv_m: float = 0.0
    screen_w_m: float = 0.0
    screen_h_m: float = 0.0
    decimals: int = 0
    min_digits: int = 2
    max_digits: int = 4
    # Physical reading range
    vmin: float = 0.0
    vmax: float = 100.0

    @property
    def center_px(self) -> tuple[float, float]:
        return um_vm_to_px(self.u_m, self.v_m)

    @property
    def housing_bbox_px(self) -> tuple[int, int, int, int]:
        cx, cy = self.center_px
        w = int(round(self.housing_w_m * PX_PER_METER))
        h = int(round(self.housing_h_m * PX_PER_METER))
        return (int(round(cx - w / 2.0)), int(round(cy - h / 2.0)), w, h)

    @property
    def screen_bbox_px(self) -> tuple[int, int, int, int]:
        cx, cy = um_vm_to_px(self.u_m, self.v_m + self.screen_dv_m)
        w = int(round(self.screen_w_m * PX_PER_METER))
        h = int(round(self.screen_h_m * PX_PER_METER))
        return (int(round(cx - w / 2.0)), int(round(cy - h / 2.0)), w, h)

    @property
    def dial_radius_px(self) -> float:
        return self.dial_radius_m * PX_PER_METER


def um_vm_to_px(u_m: float, v_m: float) -> tuple[float, float]:
    """Convert canonical panel meters (u_m right, v_m up) to rectified pixel coords."""
    return (
        PANEL_ORIGIN_X_PX + float(u_m) * PX_PER_METER,
        PANEL_ORIGIN_Y_PX - float(v_m) * PX_PER_METER,
    )


def px_to_um_vm(px: float, py: float) -> tuple[float, float]:
    """Convert rectified panel pixel coords back to canonical meters (u_m, v_m)."""
    return (
        (float(px) - PANEL_ORIGIN_X_PX) / PX_PER_METER,
        (PANEL_ORIGIN_Y_PX - float(py)) / PX_PER_METER,
    )


# Standard u_m positions and V03-shifted positions per Contract 1 §2.2
STANDARD_U_M: dict[str, float] = {
    "T": +0.565,
    "G": +0.185,
    "H": -0.195,
    "C": -0.575,
}
V03_U_M: dict[str, float] = {
    "T": +0.510,
    "G": +0.150,
    "H": -0.210,
    "C": -0.575,
}


def get_station_instruments(
    station_id: str | None = None,
    site_config: dict[str, Any] | None = None,
) -> tuple[InstrumentSpec, ...]:
    """Return static instrument specs for a station (T, G, H, C order)."""
    u_map = dict(V03_U_M if station_id == "V03" else STANDARD_U_M)

    # Optional static layout override from site_config if explicit nominal_u_m provided
    if isinstance(site_config, dict) and station_id:
        for item in site_config.get("instruments", []):
            if not isinstance(item, dict):
                continue
            if item.get("station_id") != station_id:
                continue
            inst_id = str(item.get("id", ""))
            if len(inst_id) >= 1 and inst_id[-1] in u_map and "nominal_u_m" in item:
                try:
                    u_val = float(item["nominal_u_m"])
                    if math.isfinite(u_val) and -0.80 <= u_val <= 0.80:
                        u_map[inst_id[-1]] = u_val
                except (TypeError, ValueError):
                    pass

    return (
        InstrumentSpec(
            suffix="T",
            instrument_type="temperature",
            display_kind="analog",
            unit="°C",
            u_m=u_map["T"],
            v_m=0.0,
            housing_w_m=0.352,
            housing_h_m=0.352,
            dial_radius_m=0.145,
            start_angle_deg=225.0,
            sweep_deg=270.0,
            direction="clockwise",
            vmin=0.0,
            vmax=120.0,
        ),
        InstrumentSpec(
            suffix="G",
            instrument_type="gas",
            display_kind="digital",
            unit="% LEL",
            u_m=u_map["G"],
            v_m=0.0,
            housing_w_m=0.340,
            housing_h_m=0.390,
            screen_dv_m=0.040,
            screen_w_m=0.260,
            screen_h_m=0.135,
            decimals=1,
            min_digits=2,
            max_digits=3,
            vmin=0.0,
            vmax=50.0,
        ),
        InstrumentSpec(
            suffix="H",
            instrument_type="humidity",
            display_kind="digital",
            unit="% RH",
            u_m=u_map["H"],
            v_m=0.0,
            housing_w_m=0.330,
            housing_h_m=0.370,
            screen_dv_m=0.035,
            screen_w_m=0.250,
            screen_h_m=0.130,
            decimals=1,
            min_digits=2,
            max_digits=4,
            vmin=0.0,
            vmax=100.0,
        ),
        InstrumentSpec(
            suffix="C",
            instrument_type="carbon_dioxide",
            display_kind="digital",
            unit="ppm",
            u_m=u_map["C"],
            v_m=0.0,
            housing_w_m=0.340,
            housing_h_m=0.340,
            screen_dv_m=0.030,
            screen_w_m=0.260,
            screen_h_m=0.130,
            decimals=0,
            min_digits=3,
            max_digits=4,
            vmin=300.0,
            vmax=5000.0,
        ),
    )


# Default threshold configuration per Contract 1 §4
DEFAULT_THRESHOLDS: dict[str, dict[str, float | None]] = {
    "temperature": {
        "norm_min": 15.0,
        "norm_max": 65.0,
        "warn_min": 5.0,
        "warn_max": 80.0,
        "alarm_low": 5.0,
        "alarm_high": 80.0,
    },
    "gas": {
        "norm_min": 0.0,
        "norm_max": 10.0,
        "warn_min": 0.0,
        "warn_max": 20.0,
        "alarm_low": None,
        "alarm_high": 20.0,
    },
    "humidity": {
        "norm_min": 30.0,
        "norm_max": 65.0,
        "warn_min": 20.0,
        "warn_max": 75.0,
        "alarm_low": 20.0,
        "alarm_high": 75.0,
    },
    "carbon_dioxide": {
        "norm_min": 350.0,
        "norm_max": 1000.0,
        "warn_min": None,
        "warn_max": 1500.0,
        "alarm_low": None,
        "alarm_high": 1500.0,
    },
}


def evaluate_threshold(
    instrument_type: str,
    value: float | None,
    thresholds: dict[str, Any] | None = None,
) -> str:
    """Evaluate threshold status: 'normal' | 'warning' | 'alarm' | 'unreadable'.

    Supports both Contract 2 DB-style dicts (`norm_min`, `norm_max`, `warn_min`,
    `warn_max`, `alarm_low`, `alarm_high`) and compact nested dicts (`norm`: [lo, hi]).
    """
    if value is None:
        return "unreadable"
    try:
        val = float(value)
    except (TypeError, ValueError):
        return "unreadable"
    if not math.isfinite(val):
        return "unreadable"

    cfg_source = thresholds if isinstance(thresholds, dict) else DEFAULT_THRESHOLDS
    cfg = cfg_source.get(instrument_type)
    if cfg is None:
        cfg = DEFAULT_THRESHOLDS.get(instrument_type)
    if not isinstance(cfg, dict):
        return "normal"

    # Parse flexible schema
    norm_min = cfg.get("norm_min")
    norm_max = cfg.get("norm_max")
    if norm_min is None and isinstance(cfg.get("norm"), (list, tuple)) and len(cfg["norm"]) == 2:
        norm_min, norm_max = cfg["norm"][0], cfg["norm"][1]

    warn_min = cfg.get("warn_min")
    warn_max = cfg.get("warn_max")
    if warn_min is None and isinstance(cfg.get("warn"), (list, tuple)) and len(cfg["warn"]) == 2:
        warn_min, warn_max = cfg["warn"][0], cfg["warn"][1]

    alarm_low = cfg.get("alarm_low", warn_min)
    alarm_high = cfg.get("alarm_high", warn_max)

    if alarm_low is not None and val < float(alarm_low):
        return "alarm"
    if alarm_high is not None and val > float(alarm_high):
        return "alarm"
    if (
        norm_min is not None
        and norm_max is not None
        and float(norm_min) <= val <= float(norm_max)
    ):
        return "normal"
    if norm_min is not None and val < float(norm_min):
        return "warning"
    if norm_max is not None and val > float(norm_max):
        return "warning"
    return "normal"


def project_points(H: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Project (N, 2) float points through 3x3 homography matrix H."""
    pts_arr = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
    out = cv2.perspectiveTransform(pts_arr, np.asarray(H, dtype=np.float64))
    return out.reshape(-1, 2)


def project_panel_bbox_to_image(
    H_panel_to_img: np.ndarray | None,
    panel_bbox: tuple[float, float, float, float],
    img_w: int,
    img_h: int,
) -> list[int] | None:
    """Map canonical panel bbox (x, y, w, h) back into original camera frame [x, y, w, h]."""
    if H_panel_to_img is None:
        return None
    px, py, pw, ph = map(float, panel_bbox)
    corners = np.array(
        [
            [px, py],
            [px + pw, py],
            [px + pw, py + ph],
            [px, py + ph],
        ],
        dtype=np.float64,
    )
    img_pts = project_points(H_panel_to_img, corners)
    if not np.all(np.isfinite(img_pts)):
        return None
    x0 = max(0, min(img_w - 1, int(math.floor(float(np.min(img_pts[:, 0]))))))
    y0 = max(0, min(img_h - 1, int(math.floor(float(np.min(img_pts[:, 1]))))))
    x1 = max(0, min(img_w, int(math.ceil(float(np.max(img_pts[:, 0]))))))
    y1 = max(0, min(img_h, int(math.ceil(float(np.max(img_pts[:, 1]))))))
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    return [int(x0), int(y0), int(x1 - x0), int(y1 - y0)]
