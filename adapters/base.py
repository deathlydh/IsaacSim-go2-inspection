"""Shared RobotHAL protocol for Sim-to-Real parity across Mock, Isaac Sim, and Real Go2 EDU."""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass
class RobotPose:
    x: float
    y: float
    yaw_deg: float = 0.0

    def to_dict(self) -> dict[str, float]:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "yaw_deg": round(self.yaw_deg, 2)}


@dataclass
class RobotTelemetry:
    pose: RobotPose
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    connected: bool = True
    localization_ok: bool = True
    localization_cov: float = 0.02
    battery_pct: float = 95.0
    charging: bool = False
    docked: bool = True
    voltage_v: float = 32.4
    remaining_min: float = 55.0
    dock_xy: tuple[float, float] = (-12.0, -8.3)
    estop_active: bool = False
    obstacle_detected: bool = False
    obstacle_distance_m: float | None = None
    obstacle_xy: tuple[float, float] | None = None
    obstacle_wait_elapsed_s: float = 0.0
    obstacle_wait_limit_s: float = 10.0
    rerouting: bool = False
    manual_mode: bool = False
    lidar_points: list[list[float]] = field(default_factory=list)
    active_path: list[list[float]] = field(default_factory=list)
    mode: str = "mock"


@dataclass
class NavigationResult:
    status: str  # reached|blocked_rerouted|unreachable|paused|cancelled|estop|localization_lost|low_battery|failed
    final_pose: RobotPose
    duration_s: float = 0.0
    rerouted: bool = False
    error_code: str | None = None
    error_message: str | None = None


@dataclass
class CapturedFrame:
    image_rgb: np.ndarray
    width: int
    height: int
    timestamp_utc: str
    source: str  # mock_sim|isaac|real_go2_edu
    lighting: str = "normal"
    pose: RobotPose | None = None
    station_hint: str | None = None


class RobotHAL(ABC):
    """Abstract robot interface decoupling mission logic from simulator/hardware backend."""

    mode_name: str = "abstract"

    @abstractmethod
    def connect(self) -> bool:
        """Establish connection to robot or simulation backend."""

    @abstractmethod
    def disconnect(self) -> None:
        """Gracefully stop motion and release backend resources."""

    @abstractmethod
    def get_telemetry(self) -> RobotTelemetry:
        """Return latest snapshot of robot pose, battery, safety, and sensor summaries."""

    @abstractmethod
    def navigate_to(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        station_id: str | None = None,
        timeout_s: float = 60.0,
        cancel_check: Any = None,
    ) -> NavigationResult:
        """Move robot to target pose; honor obstacle supervisor, stop, pause, and battery rules."""

    @abstractmethod
    def stop(self) -> None:
        """Normal soft stop (zero velocity, resumable)."""

    @abstractmethod
    def safe_stop(self) -> None:
        """Latched E-STOP (immediate zero velocity, blocks movement until clear_safe_stop)."""

    @abstractmethod
    def clear_safe_stop(self) -> None:
        """Release latched E-STOP after operator verification."""

    @abstractmethod
    def set_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        """Manual teleoperation velocity command (m/s, rad/s); rejected if E-STOP is latched."""

    @abstractmethod
    def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
        """Capture a fresh RGB uint8 frame from the front camera."""

    @abstractmethod
    def dock_and_charge(self, target_pct: float = 85.0, cancel_check: Any = None) -> bool:
        """Dock at charging station and simulate/monitor charging until target_pct."""

    def inject_fault(self, fault_type: str, params: dict[str, Any] | None = None) -> None:
        """Optional simulation-only fault injection hook (no-op on real hardware)."""

    def clear_faults(self) -> None:
        """Clear all active simulated fault injections."""
