"""Fault injection controller and formal policies for all 10 TZ §12 non-standard scenarios."""
from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time
from typing import Any


@dataclass
class FaultState:
    """Thread-safe holder of active simulated faults and scenario overrides."""

    ui_link_up: bool = True
    comms_auto_restore_at: float | None = None
    db_write_error_count: int = 0
    unreachable_stations: set[str] = field(default_factory=set)
    instrument_defects: dict[str, str] = field(default_factory=dict)
    value_overrides: dict[str, float] = field(default_factory=dict)
    lighting: str = "normal"
    localization_lost_active: bool = False
    localization_recover_on_attempt: int | None = None  # None -> fail all retries -> intervention
    low_battery_trigger_after_stations: int | None = None
    low_battery_target_drop_pct: float = 18.0
    low_battery_triggered: bool = False
    human_obstacle_active: bool = False
    human_obstacle_xy: tuple[float, float] = (5.0, 3.78)
    human_obstacle_clears_after_s: float | None = None  # None -> stays >10s -> forces reroute
    active_scenario_id: str | None = None


class FaultController:
    """Coordinates simulated faults across MissionManager, DataService, and RobotHAL."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._state = FaultState()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            s = self._state
            return {
                "ui_link_up": s.ui_link_up,
                "comms_auto_restore_at": s.comms_auto_restore_at,
                "db_write_error_count": s.db_write_error_count,
                "unreachable_stations": sorted(s.unreachable_stations),
                "instrument_defects": dict(s.instrument_defects),
                "value_overrides": dict(s.value_overrides),
                "lighting": s.lighting,
                "localization_lost_active": s.localization_lost_active,
                "localization_recover_on_attempt": s.localization_recover_on_attempt,
                "low_battery_trigger_after_stations": s.low_battery_trigger_after_stations,
                "low_battery_target_drop_pct": s.low_battery_target_drop_pct,
                "low_battery_triggered": s.low_battery_triggered,
                "human_obstacle_active": s.human_obstacle_active,
                "human_obstacle_xy": list(s.human_obstacle_xy),
                "human_obstacle_clears_after_s": s.human_obstacle_clears_after_s,
                "active_scenario_id": s.active_scenario_id,
            }

    def reset(self) -> None:
        with self._lock:
            self._state = FaultState()

    @property
    def ui_link_up(self) -> bool:
        with self._lock:
            if (
                not self._state.ui_link_up
                and self._state.comms_auto_restore_at is not None
                and time.monotonic() >= self._state.comms_auto_restore_at
            ):
                self._state.ui_link_up = True
                self._state.comms_auto_restore_at = None
            return self._state.ui_link_up

    def set_comms_drop(self, dropped: bool, duration_s: float | None = None) -> None:
        with self._lock:
            self._state.ui_link_up = not dropped
            if dropped and duration_s is not None and duration_s > 0:
                self._state.comms_auto_restore_at = time.monotonic() + float(duration_s)
            else:
                self._state.comms_auto_restore_at = None

    def set_unreachable(self, station_ids: list[str] | set[str]) -> None:
        with self._lock:
            self._state.unreachable_stations = set(station_ids)

    def is_station_unreachable(self, station_id: str) -> bool:
        with self._lock:
            return station_id in self._state.unreachable_stations

    def set_instrument_defects(self, defects: dict[str, str]) -> None:
        with self._lock:
            self._state.instrument_defects.update(defects)

    def get_instrument_defects(self) -> dict[str, str]:
        with self._lock:
            return dict(self._state.instrument_defects)

    def set_value_overrides(self, overrides: dict[str, float]) -> None:
        with self._lock:
            self._state.value_overrides.update(overrides)

    def get_value_overrides(self) -> dict[str, float]:
        with self._lock:
            return dict(self._state.value_overrides)

    def set_lighting(self, lighting: str) -> None:
        with self._lock:
            self._state.lighting = lighting

    def get_lighting(self) -> str:
        with self._lock:
            return self._state.lighting

    def set_localization_lost(
        self,
        active: bool,
        recover_on_attempt: int | None = None,
    ) -> None:
        with self._lock:
            self._state.localization_lost_active = active
            self._state.localization_recover_on_attempt = recover_on_attempt

    def get_localization_fault(self) -> tuple[bool, int | None]:
        with self._lock:
            return self._state.localization_lost_active, self._state.localization_recover_on_attempt

    def set_low_battery_trigger(
        self,
        after_stations: int | None = 2,
        drop_to_pct: float = 18.0,
    ) -> None:
        with self._lock:
            self._state.low_battery_trigger_after_stations = after_stations
            self._state.low_battery_target_drop_pct = float(drop_to_pct)
            self._state.low_battery_triggered = False

    def check_and_consume_low_battery_trigger(self, completed_count: int) -> float | None:
        with self._lock:
            if (
                self._state.low_battery_trigger_after_stations is not None
                and not self._state.low_battery_triggered
                and completed_count >= self._state.low_battery_trigger_after_stations
            ):
                self._state.low_battery_triggered = True
                return self._state.low_battery_target_drop_pct
            return None

    def set_human_obstacle(
        self,
        active: bool,
        xy: tuple[float, float] = (5.0, 3.78),
        clears_after_s: float | None = None,
    ) -> None:
        with self._lock:
            self._state.human_obstacle_active = active
            self._state.human_obstacle_xy = (float(xy[0]), float(xy[1]))
            self._state.human_obstacle_clears_after_s = clears_after_s

    def get_human_obstacle(self) -> tuple[bool, tuple[float, float], float | None]:
        with self._lock:
            return (
                self._state.human_obstacle_active,
                self._state.human_obstacle_xy,
                self._state.human_obstacle_clears_after_s,
            )

    def set_active_scenario(self, scenario_id: str | None) -> None:
        with self._lock:
            self._state.active_scenario_id = scenario_id

    def get_active_scenario(self) -> str | None:
        with self._lock:
            return self._state.active_scenario_id
