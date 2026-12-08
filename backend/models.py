"""Pydantic request/response models and shared domain constants."""
from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field


ZONE_LABELS_RU: dict[str, str] = {
    "receiving": "Приёмка",
    "electrical": "Электрощитовая",
    "water": "Водоподготовка",
    "air": "Вентиляция и воздух",
}

STATION_TAG_MAP: dict[str, int] = {
    "R01": 1, "R02": 2, "R03": 3, "R04": 4,
    "E01": 5, "E02": 6, "E03": 7, "E04": 8,
    "P01": 9, "P02": 10, "P03": 11, "P04": 12,
    "V01": 13, "V02": 14, "V03": 15, "V04": 16,
}

TAG_STATION_MAP: dict[int, str] = {v: k for k, v in STATION_TAG_MAP.items()}

DEFAULT_THRESHOLDS: dict[str, dict[str, Any]] = {
    "temperature": {
        "unit": "°C",
        "norm_min": 15.0,
        "norm_max": 65.0,
        "warn_min": 5.0,
        "warn_max": 80.0,
        "alarm_low": 5.0,
        "alarm_high": 80.0,
    },
    "gas": {
        "unit": "% LEL",
        "norm_min": 0.0,
        "norm_max": 10.0,
        "warn_min": 0.0,
        "warn_max": 20.0,
        "alarm_low": None,
        "alarm_high": 20.0,
    },
    "humidity": {
        "unit": "% RH",
        "norm_min": 30.0,
        "norm_max": 65.0,
        "warn_min": 20.0,
        "warn_max": 75.0,
        "alarm_low": 20.0,
        "alarm_high": 75.0,
    },
    "carbon_dioxide": {
        "unit": "ppm",
        "norm_min": 350.0,
        "norm_max": 1000.0,
        "warn_min": 350.0,
        "warn_max": 1500.0,
        "alarm_low": None,
        "alarm_high": 1500.0,
    },
}

DEFAULT_SYSTEM_SETTINGS: dict[str, Any] = {
    "max_capture_retries": 2,
    "max_localization_retries": 3,
    "settle_time_s": 0.6,
    "battery_return_pct": 20.0,
    "battery_resume_pct": 85.0,
    "battery_drain_pct_per_min": 2.5,
    "battery_charge_pct_per_min": 15.0,
    "obstacle_stop_distance_m": 1.0,
    "obstacle_wait_limit_s": 10.0,
    "active_mode": "mock",
    "isaac_host": "127.0.0.1",
    "isaac_port": 8227,
    "ros2_domain_wsl": 45,
    "robot_profile": {
        "mode": "mock",
        "real_go2_ip": "192.168.123.161",
        "real_go2_interface": "eth0",
        "max_vx_mps": 0.6,
        "max_wz_rps": 0.8,
        "watchdog_timeout_s": 0.5,
    },
}


class SystemModeRequest(BaseModel):
    mode: Literal["mock", "isaac", "real_go2_edu"]


class WaypointItem(BaseModel):
    id: int | None = None
    station_id: str
    order_index: int = Field(ge=0)
    x: float
    y: float
    yaw_deg: float = 0.0
    camera_pitch_deg: float = 0.0
    camera_yaw_deg: float = 0.0
    expected_instruments: list[str] = Field(default_factory=list)
    max_retries: int = Field(default=2, ge=0, le=10)
    settle_time_s: float = Field(default=0.6, ge=0.0, le=10.0)
    enabled: bool = True


class UpdateWaypointsRequest(BaseModel):
    waypoints: list[WaypointItem]


class CreateMissionRequest(BaseModel):
    route_id: int = 1
    name: str | None = None
    scenario: str = "full_normal"
    seed: int = 101
    auto_start: bool = True


class ResolveInterventionRequest(BaseModel):
    action: Literal["retry", "skip_station", "resume"] = "resume"


class TeleopRequest(BaseModel):
    vx: float = Field(default=0.0, ge=-1.5, le=1.5)
    vy: float = Field(default=0.0, ge=-1.0, le=1.0)
    wz: float = Field(default=0.0, ge=-2.0, le=2.0)
    duration_s: float = Field(default=0.35, ge=0.05, le=3.0)


class MeasurementReviewRequest(BaseModel):
    status: Literal["pending", "confirmed", "flagged"]
    note: str | None = None


class UpdateSettingsRequest(BaseModel):
    settings: dict[str, Any]


class UpdateThresholdRequest(BaseModel):
    unit: str | None = None
    norm_min: float
    norm_max: float
    warn_min: float | None = None
    warn_max: float | None = None
    alarm_low: float | None = None
    alarm_high: float | None = None


class CreateUserRequest(BaseModel):
    username: str = Field(min_length=2, max_length=64)
    display_name: str = Field(min_length=2, max_length=128)
    role: Literal["operator", "admin"] = "operator"


class SwitchUserRequest(BaseModel):
    username: str


class DemoTriggerRequest(BaseModel):
    scenario: str
    params: dict[str, Any] | None = None


def evaluate_threshold_value(
    instrument_type: str,
    value: float | None,
    thresholds: dict[str, dict[str, Any]] | None = None,
) -> str:
    """Evaluate threshold status ('normal'|'warning'|'alarm'|'unreadable') per Contract 1 §4."""
    if value is None:
        return "unreadable"
    cfg_map = thresholds or DEFAULT_THRESHOLDS
    cfg = cfg_map.get(instrument_type)
    if not cfg:
        return "normal"
    alarm_low = cfg.get("alarm_low")
    alarm_high = cfg.get("alarm_high")
    norm_min = cfg.get("norm_min")
    norm_max = cfg.get("norm_max")
    if alarm_low is not None and value < float(alarm_low):
        return "alarm"
    if alarm_high is not None and value > float(alarm_high):
        return "alarm"
    if norm_min is not None and norm_max is not None:
        if float(norm_min) <= value <= float(norm_max):
            return "normal"
        return "warning"
    return "normal"
