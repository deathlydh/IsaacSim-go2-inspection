"""Realistic Unitree Go2 8S Li-ion battery simulator with docking, charging, and ROS 2 serializer."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any


# ROS 2 sensor_msgs/msg/BatteryState enum constants
POWER_SUPPLY_STATUS_UNKNOWN = 0
POWER_SUPPLY_STATUS_CHARGING = 1
POWER_SUPPLY_STATUS_DISCHARGING = 2
POWER_SUPPLY_STATUS_NOT_CHARGING = 3
POWER_SUPPLY_STATUS_FULL = 4

POWER_SUPPLY_HEALTH_GOOD = 1
POWER_SUPPLY_TECHNOLOGY_LION = 2


@dataclass
class BatteryConfig:
    """Physical and policy parameters for Unitree Go2 EDU 8S Li-ion battery."""

    initial_pct: float = 95.0
    return_threshold_pct: float = 20.0
    critical_threshold_pct: float = 10.0
    resume_threshold_pct: float = 85.0
    dock_xy: tuple[float, float] = (-12.0, -8.3)
    dock_radius_m: float = 0.65

    # 8S 8000 mAh pack (~29.6 V nominal, 236.8 Wh)
    capacity_ah: float = 8.0
    nominal_voltage_v: float = 29.6
    capacity_wh: float = 236.8
    cell_count: int = 8

    # Power model (Watts)
    idle_power_w: float = 55.0
    linear_load_w_per_mps: float = 140.0
    angular_load_w_per_rad_s: float = 35.0
    charge_power_w: float = 210.0  # CC phase power up to 80%, tapers smoothly in CV phase

    # Optional acceleration factor for deterministic demos/tests (1.0 = physical rate)
    time_scale: float = 1.0
    serial_number: str = "GO2-EDU-SIM-8S-001"


@dataclass(frozen=True)
class BatterySnapshot:
    pct: float
    voltage_v: float
    current_a: float
    power_w: float
    charging: bool
    docked: bool
    dock_distance_m: float
    remaining_min: float
    needs_return: bool
    ready_to_resume: bool


def _ocv_for_soc(pct: float) -> float:
    """Piecewise-linear 8S Li-ion open-circuit voltage curve (28.0 V @ 0% .. 33.6 V @ 100%)."""
    p = max(0.0, min(100.0, float(pct)))
    knots = (
        (0.0, 28.00),
        (10.0, 28.70),
        (20.0, 29.10),
        (50.0, 29.80),
        (80.0, 31.40),
        (95.0, 32.45),
        (100.0, 33.60),
    )
    for (p0, v0), (p1, v1) in zip(knots, knots[1:]):
        if p <= p1:
            t = (p - p0) / (p1 - p0) if p1 > p0 else 0.0
            return v0 + t * (v1 - v0)
    return 33.60


class BatterySimulator:
    """Simulates Go2 discharge (idle + motion load), docking at [-12.0, -8.3], and CC-CV charging."""

    def __init__(self, config: BatteryConfig | None = None) -> None:
        self.cfg = config or BatteryConfig()
        self._pct: float = max(0.0, min(100.0, float(self.cfg.initial_pct)))
        self._charging: bool = False
        self._docked: bool = True
        self._dock_distance_m: float = 0.0
        self._last_power_w: float = self.cfg.idle_power_w
        self._smoothed_power_w: float = self.cfg.idle_power_w
        self._drain_multiplier: float = 1.0
        self._charge_multiplier: float = 1.0

    # -------------------------------------------------------------- properties
    @property
    def pct(self) -> float:
        return self._pct

    @property
    def charging(self) -> bool:
        return self._charging

    @property
    def docked(self) -> bool:
        return self._docked

    @property
    def dock_xy(self) -> tuple[float, float]:
        return self.cfg.dock_xy

    @property
    def dock_distance_m(self) -> float:
        return self._dock_distance_m

    @property
    def needs_return_to_charge(self) -> bool:
        return (not self._charging) and (self._pct <= self.cfg.return_threshold_pct)

    @property
    def is_critical(self) -> bool:
        return (not self._charging) and (self._pct <= self.cfg.critical_threshold_pct)

    @property
    def ready_to_resume(self) -> bool:
        return self._pct >= self.cfg.resume_threshold_pct

    @property
    def voltage_v(self) -> float:
        ocv = _ocv_for_soc(self._pct)
        # Mild internal resistance drop (~0.05 Ohm pack)
        r_int = 0.05
        v = ocv + self.current_a * r_int
        return round(max(26.5, min(34.0, v)), 3)

    @property
    def current_a(self) -> float:
        """Signed pack current in Amperes (negative discharging, positive charging)."""
        ocv = max(26.5, _ocv_for_soc(self._pct))
        if self._charging:
            if self._pct >= 99.95:
                return 0.0
            return round(self._charge_power_w() / ocv, 3)
        return round(-self._last_power_w / ocv, 3)

    @property
    def remaining_min(self) -> float:
        """Estimated remaining runtime in minutes (or minutes to resume threshold while charging)."""
        if self._charging:
            if self._pct >= 100.0:
                return 0.0
            remaining_wh = self.cfg.capacity_wh * (100.0 - self._pct) / 100.0
            eff_w = max(5.0, self._charge_power_w() * self._charge_multiplier * self.cfg.time_scale)
            return round((remaining_wh / eff_w) * 60.0, 1)
        avail_wh = self.cfg.capacity_wh * max(0.0, self._pct) / 100.0
        eff_w = max(10.0, self._smoothed_power_w * self._drain_multiplier)
        return round((avail_wh / eff_w) * 60.0, 1)

    # -------------------------------------------------------------- controls
    def check_docked(self, robot_xy: tuple[float, float]) -> tuple[bool, float]:
        """Return ``(docked, distance_m)`` relative to charging dock ``[-12.0, -8.3]``."""
        dist = math.hypot(
            float(robot_xy[0]) - self.cfg.dock_xy[0],
            float(robot_xy[1]) - self.cfg.dock_xy[1],
        )
        return dist <= self.cfg.dock_radius_m, dist

    def set_level(self, pct: float) -> None:
        self._pct = max(0.0, min(100.0, float(pct)))

    def set_drain_multiplier(self, multiplier: float) -> None:
        self._drain_multiplier = max(0.0, float(multiplier))

    def set_charge_multiplier(self, multiplier: float) -> None:
        self._charge_multiplier = max(0.1, float(multiplier))

    def start_charging(self, robot_xy: tuple[float, float] | None = None) -> bool:
        """Engage charging if robot is at the charging dock."""
        if robot_xy is not None:
            self._docked, self._dock_distance_m = self.check_docked(robot_xy)
        if not self._docked:
            self._charging = False
            return False
        self._charging = True
        return True

    def stop_charging(self) -> None:
        self._charging = False

    def _charge_power_w(self) -> float:
        """CC-CV taper: full charge_power_w up to 80%, smooth linear taper from 80% to 100%."""
        if self._pct <= 80.0:
            return self.cfg.charge_power_w
        taper = max(0.20, 1.0 - 0.80 * ((self._pct - 80.0) / 20.0))
        return self.cfg.charge_power_w * taper

    # -------------------------------------------------------------- simulation
    def step(
        self,
        dt_s: float,
        *,
        vx: float = 0.0,
        vy: float = 0.0,
        wz: float = 0.0,
        robot_xy: tuple[float, float] | None = None,
        auto_charge_when_docked: bool = False,
    ) -> BatterySnapshot:
        """Advance battery state by ``dt_s`` seconds under motion or charging load."""
        dt = max(0.0, float(dt_s))
        if robot_xy is not None:
            self._docked, self._dock_distance_m = self.check_docked(robot_xy)
            if not self._docked:
                self._charging = False
            elif auto_charge_when_docked and self._pct < 100.0:
                self._charging = True

        speed = math.hypot(float(vx), float(vy))
        ang = abs(float(wz))
        moving = speed > 0.02 or ang > 0.02
        if moving:
            self._charging = False

        eff_dt_h = (dt * self.cfg.time_scale) / 3600.0
        if self._charging and self._docked:
            power_w = self._charge_power_w() * self._charge_multiplier
            delta_wh = power_w * eff_dt_h
            self._pct = min(100.0, self._pct + (delta_wh / self.cfg.capacity_wh) * 100.0)
            self._last_power_w = power_w
        else:
            load_w = (
                self.cfg.idle_power_w
                + self.cfg.linear_load_w_per_mps * speed
                + self.cfg.angular_load_w_per_rad_s * ang
            )
            self._last_power_w = load_w
            alpha = min(1.0, dt / 5.0) if dt > 0 else 0.0
            self._smoothed_power_w = (1.0 - alpha) * self._smoothed_power_w + alpha * load_w
            delta_wh = load_w * self._drain_multiplier * eff_dt_h
            self._pct = max(0.0, self._pct - (delta_wh / self.cfg.capacity_wh) * 100.0)

        return self.snapshot()

    def snapshot(self) -> BatterySnapshot:
        return BatterySnapshot(
            pct=round(self._pct, 2),
            voltage_v=self.voltage_v,
            current_a=self.current_a,
            power_w=round(self._last_power_w, 2),
            charging=self._charging,
            docked=self._docked,
            dock_distance_m=round(self._dock_distance_m, 3),
            remaining_min=self.remaining_min,
            needs_return=self.needs_return_to_charge,
            ready_to_resume=self.ready_to_resume,
        )

    # --------------------------------------------------------- ROS 2 payloads
    def dock_state_payload(self, robot_xy: tuple[float, float] | None = None) -> dict[str, Any]:
        """Contract 4 ``/go2/dock_state`` JSON payload."""
        if robot_xy is not None:
            self._docked, self._dock_distance_m = self.check_docked(robot_xy)
        return {
            "docked": self._docked,
            "charging": self._charging,
            "dock_xy": [self.cfg.dock_xy[0], self.cfg.dock_xy[1]],
            "distance_m": round(self._dock_distance_m, 3),
        }

    def to_ros_battery_state_dict(self, *, stamp_ns: int = 0) -> dict[str, Any]:
        """Serialize as a ROS 2 ``sensor_msgs/msg/BatteryState``-compatible dictionary."""
        sec, nanosec = divmod(max(0, int(stamp_ns)), 1_000_000_000)
        if self._charging:
            status = POWER_SUPPLY_STATUS_FULL if self._pct >= 99.9 else POWER_SUPPLY_STATUS_CHARGING
        elif self._docked and self._pct >= 99.9:
            status = POWER_SUPPLY_STATUS_FULL
        else:
            status = POWER_SUPPLY_STATUS_DISCHARGING

        v = self.voltage_v
        cell_v = round(v / self.cfg.cell_count, 4)
        charge_ah = round(self.cfg.capacity_ah * (self._pct / 100.0), 4)
        return {
            "header": {
                "stamp": {"sec": sec, "nanosec": nanosec},
                "frame_id": "base_link",
            },
            "voltage": float(v),
            "temperature": 31.5 if not self._charging else 34.0,
            "current": float(self.current_a),
            "charge": float(charge_ah),
            "capacity": float(self.cfg.capacity_ah),
            "design_capacity": float(self.cfg.capacity_ah),
            "percentage": round(self._pct / 100.0, 4),
            "power_supply_status": int(status),
            "power_supply_health": POWER_SUPPLY_HEALTH_GOOD,
            "power_supply_technology": POWER_SUPPLY_TECHNOLOGY_LION,
            "present": True,
            "cell_voltage": [cell_v] * self.cfg.cell_count,
            "cell_temperature": [31.5] * self.cfg.cell_count,
            "location": "dock" if self._docked else "body",
            "serial_number": self.cfg.serial_number,
        }

    def to_ros_battery_state_msg(self, *, stamp_ns: int = 0) -> Any:
        """Construct a ``sensor_msgs.msg.BatteryState`` instance when ROS 2 is available."""
        from sensor_msgs.msg import BatteryState

        d = self.to_ros_battery_state_dict(stamp_ns=stamp_ns)
        msg = BatteryState()
        msg.header.stamp.sec = d["header"]["stamp"]["sec"]
        msg.header.stamp.nanosec = d["header"]["stamp"]["nanosec"]
        msg.header.frame_id = d["header"]["frame_id"]
        msg.voltage = d["voltage"]
        msg.temperature = d["temperature"]
        msg.current = d["current"]
        msg.charge = d["charge"]
        msg.capacity = d["capacity"]
        msg.design_capacity = d["design_capacity"]
        msg.percentage = d["percentage"]
        msg.power_supply_status = d["power_supply_status"]
        msg.power_supply_health = d["power_supply_health"]
        msg.power_supply_technology = d["power_supply_technology"]
        msg.present = d["present"]
        msg.cell_voltage = d["cell_voltage"]
        msg.cell_temperature = d["cell_temperature"]
        msg.location = d["location"]
        msg.serial_number = d["serial_number"]
        return msg
