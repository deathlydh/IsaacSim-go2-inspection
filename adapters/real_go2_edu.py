"""Sim-to-Real Unitree Go2 EDU RobotHAL adapter with independent dead-man watchdog.

Maps every :class:`adapters.base.RobotHAL` call to Unitree Go2 EDU SDK2 / ROS 2
interfaces configured in ``robots/real_go2_edu.json``:
- ``/api/sport/request`` (``unitree_api/msg/Request``) — SportClient RPC (Move, StopMove, Damp, BalanceStand)
- ``/ut/sportstate`` (``unitree_go/msg/SportModeState``) — pose, velocity, gait mode
- ``/ut/lowstate`` (``unitree_go/msg/LowState``) — 8S Li-ion BMS (SOC, cell voltages, current, status)
- ``/utlidar/cloud`` (``sensor_msgs/msg/PointCloud2``) & ``/scan`` — Unitree L1 LiDAR
- ``/camera/color/image_raw`` (``sensor_msgs/msg/Image``) — 1280x720 front RGB camera

Includes:
- Independent dead-man watchdog thread (0.5 s timeout -> automatic SportClient ``StopMove``).
- Strict velocity clamping + NaN/Inf rejection + latched E-STOP.
- ``DryRunGo2Transport`` for deterministic offline unit testing without physical hardware.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable, Protocol

import numpy as np

from adapters.base import CapturedFrame, NavigationResult, RobotHAL, RobotPose, RobotTelemetry

ROOT = Path(__file__).resolve().parents[1]
ROS_DIR = str(ROOT / "tools/ros")
if ROS_DIR not in sys.path:
    sys.path.insert(0, ROS_DIR)

from obstacle_supervisor import MotionSafetySupervisor, SupervisorConfig  # noqa: E402

DEFAULT_PROFILE = ROOT / "robots/real_go2_edu.json"

# Standard Unitree Go2 EDU SDK2 SportClient API IDs
SPORT_API_DAMP = 1001
SPORT_API_BALANCE_STAND = 1002
SPORT_API_STOP_MOVE = 1003
SPORT_API_STAND_UP = 1004
SPORT_API_STAND_DOWN = 1005
SPORT_API_RECOVERY_STAND = 1006
SPORT_API_MOVE = 1008


@dataclass
class BmsReading:
    """Decoded Unitree Go2 EDU /ut/lowstate BMS telemetry."""

    soc_pct: float = 90.0
    voltage_v: float = 31.8
    current_a: float = -2.0
    charging: bool = False
    temperature_c: float = 30.0
    cell_voltages_v: list[float] = field(default_factory=lambda: [3.975] * 8)
    remaining_min: float = 50.0


def parse_lowstate_bms(lowstate: dict[str, Any], *, capacity_ah: float = 8.0) -> BmsReading:
    """Decode Unitree ``/ut/lowstate`` ``bms_state`` fields into :class:`BmsReading`."""
    bms = lowstate.get("bms_state", lowstate)
    soc = max(0.0, min(100.0, float(bms.get("soc", 0.0))))
    raw_cells = bms.get("cell_vol") or bms.get("cell_voltages_mv") or []
    cells_v = [round(float(mv) / 1000.0, 4) for mv in raw_cells if float(mv) > 0]
    if cells_v:
        voltage_v = round(sum(cells_v), 3)
    else:
        voltage_v = round(float(bms.get("voltage_v", 29.6)), 3)
        cells_v = [round(voltage_v / 8.0, 4)] * 8

    # Unitree LowState bms_state.current is in mA (negative when discharging, positive charging)
    if "current_a" in bms:
        current_a = float(bms["current_a"])
    else:
        current_a = float(bms.get("current", -2000.0)) / 1000.0

    # Unitree BMS status bit / positive current indicates charging
    status_val = int(bms.get("status", 0))
    charging = bool(bms.get("charging", current_a > 0.25 or status_val == 1))

    ntc = bms.get("bq_ntc") or [30.0]
    temp_c = float(sum(ntc) / len(ntc)) if isinstance(ntc, (list, tuple)) and ntc else float(ntc)

    if charging:
        rem_ah = capacity_ah * max(0.0, 100.0 - soc) / 100.0
        rem_min = round((rem_ah / max(0.5, abs(current_a))) * 60.0, 1)
    else:
        avail_ah = capacity_ah * soc / 100.0
        rem_min = round((avail_ah / max(0.5, abs(current_a))) * 60.0, 1)

    return BmsReading(
        soc_pct=round(soc, 2),
        voltage_v=voltage_v,
        current_a=round(current_a, 3),
        charging=charging,
        temperature_c=round(temp_c, 1),
        cell_voltages_v=cells_v,
        remaining_min=rem_min,
    )


class Go2Transport(Protocol):
    """Transport abstraction separating Unitree SDK2 / ROS 2 I/O from HAL logic."""

    def connect(self) -> bool: ...
    def disconnect(self) -> None: ...
    def send_sport_request(self, api_id: int, parameter: dict[str, Any] | None = None) -> bool: ...
    def read_sport_state(self) -> dict[str, Any]: ...
    def read_low_state(self) -> dict[str, Any]: ...
    def read_front_image(self) -> np.ndarray | None: ...
    def send_nav2_goal(self, x: float, y: float, yaw_deg: float, timeout_s: float) -> dict[str, Any]: ...


class DryRunGo2Transport:
    """Deterministic stub transport for offline unit tests and bench dry-runs."""

    def __init__(self, *, initial_pose: tuple[float, float, float] = (-12.0, -8.3, 90.0)) -> None:
        self.connected = False
        self.pose = list(initial_pose)
        self.velocity = [0.0, 0.0, 0.0]
        self.sport_requests: list[dict[str, Any]] = []
        self.nav_goals: list[dict[str, Any]] = []
        self.low_state: dict[str, Any] = {
            "bms_state": {
                "soc": 88,
                "current": -2400,  # -2.4 A discharging
                "cell_vol": [3980, 3985, 3978, 3982, 3980, 3979, 3981, 3985],
                "bq_ntc": [31, 32],
                "status": 0,
            }
        }
        self._lock = threading.Lock()
        self.front_frame: np.ndarray = np.full((720, 1280, 3), 42, dtype=np.uint8)
        self.nav_outcome: dict[str, Any] = {"ok": True}

    def connect(self) -> bool:
        self.connected = True
        return True

    def disconnect(self) -> None:
        self.connected = False

    def send_sport_request(self, api_id: int, parameter: dict[str, Any] | None = None) -> bool:
        with self._lock:
            entry = {
                "topic": "/api/sport/request",
                "api_id": int(api_id),
                "parameter": dict(parameter or {}),
                "ts": time.monotonic(),
            }
            self.sport_requests.append(entry)
            if api_id == SPORT_API_MOVE and parameter:
                self.velocity = [
                    float(parameter.get("x", 0.0)),
                    float(parameter.get("y", 0.0)),
                    float(parameter.get("z", 0.0)),
                ]
            elif api_id in (SPORT_API_STOP_MOVE, SPORT_API_DAMP):
                self.velocity = [0.0, 0.0, 0.0]
        return self.connected

    def read_sport_state(self) -> dict[str, Any]:
        with self._lock:
            return {
                "position": [self.pose[0], self.pose[1], 0.32],
                "yaw_deg": self.pose[2],
                "velocity": list(self.velocity),
                "imu_tilt_deg": 1.2,
            }

    def read_low_state(self) -> dict[str, Any]:
        with self._lock:
            return json.loads(json.dumps(self.low_state))

    def read_front_image(self) -> np.ndarray | None:
        return self.front_frame.copy()

    def send_nav2_goal(self, x: float, y: float, yaw_deg: float, timeout_s: float) -> dict[str, Any]:
        with self._lock:
            self.nav_goals.append({"x": x, "y": y, "yaw_deg": yaw_deg, "timeout_s": timeout_s})
            if self.nav_outcome.get("ok", True):
                self.pose = [float(x), float(y), float(yaw_deg)]
            return dict(self.nav_outcome)


class Ros2Sdk2Go2Transport:
    """Production ROS 2 / Unitree SDK2 transport skeleton for physical Go2 EDU.

    Maps HAL operations directly to Unitree Go2 EDU ROS 2 Humble topics:
    ``/api/sport/request``, ``/ut/sportstate``, ``/ut/lowstate``, ``/utlidar/cloud``,
    and ``/camera/color/image_raw``.
    """

    def __init__(self, profile: dict[str, Any]) -> None:
        self.profile = profile
        self.topics = profile["topics"]
        self._node = None
        self._pub_sport = None
        self._connected = False
        self._lock = threading.Lock()
        self._latest_sport_state: dict[str, Any] = {
            "position": [0.0, 0.0, 0.32],
            "yaw_deg": 0.0,
            "velocity": [0.0, 0.0, 0.0],
        }
        self._latest_low_state: dict[str, Any] = {}
        self._latest_image: np.ndarray | None = None
        self.last_error: str | None = None

    def connect(self) -> bool:
        try:
            import rclpy
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import Image, PointCloud2
        except ImportError as exc:
            self.last_error = f"ROS 2 rclpy not available on this host: {exc}"
            self._connected = False
            return False

        try:
            if not rclpy.ok():
                rclpy.init()
            self._node = rclpy.create_node("go2_edu_hal_adapter")
            sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
            self._node.create_subscription(
                Image, self.topics["front_camera_image"]["name"], self._on_image, sensor_qos
            )
            self._node.create_subscription(
                PointCloud2, self.topics["lidar_cloud"]["name"], lambda _m: None, sensor_qos
            )
            # Optional Unitree SDK2 ROS 2 message packages (unitree_api / unitree_go)
            try:
                from unitree_api.msg import Request as SportRequest
                from unitree_go.msg import LowState, SportModeState

                self._pub_sport = self._node.create_publisher(
                    SportRequest, self.topics["sport_request"]["name"], 10
                )
                self._node.create_subscription(
                    SportModeState, self.topics["sport_state"]["name"], self._on_sport_state, 10
                )
                self._node.create_subscription(
                    LowState, self.topics["low_state"]["name"], self._on_low_state, 10
                )
            except ImportError as exc:
                self.last_error = (
                    f"unitree_api/unitree_go ROS 2 packages not installed ({exc}); "
                    "install unitree_ros2 for physical hardware deployment"
                )
                self.disconnect()
                return False

            self._connected = True
            self.last_error = None
            return True
        except Exception as exc:  # pragma: no cover - hardware only
            self.last_error = str(exc)
            self.disconnect()
            return False

    def _on_image(self, msg: Any) -> None:
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        arr = buf.reshape((int(msg.height), int(msg.width), 3))
        if msg.encoding.lower() == "bgr8":
            arr = arr[:, :, ::-1]
        with self._lock:
            self._latest_image = np.ascontiguousarray(arr).copy()

    def _on_sport_state(self, msg: Any) -> None:
        pos = list(msg.position)
        vel = list(msg.velocity)
        yaw_rad = float(msg.imu_state.rpy[2])
        with self._lock:
            self._latest_sport_state = {
                "position": [float(pos[0]), float(pos[1]), float(pos[2])],
                "yaw_deg": math.degrees(yaw_rad),
                "velocity": [float(vel[0]), float(vel[1]), float(msg.yaw_speed)],
            }

    def _on_low_state(self, msg: Any) -> None:
        bms = msg.bms_state
        with self._lock:
            self._latest_low_state = {
                "bms_state": {
                    "soc": int(bms.soc),
                    "current": int(bms.current),
                    "cell_vol": [int(v) for v in bms.cell_vol],
                    "bq_ntc": [int(t) for t in bms.bq_ntc],
                    "status": int(bms.status),
                }
            }

    def disconnect(self) -> None:
        self._connected = False
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._pub_sport = None

    def send_sport_request(self, api_id: int, parameter: dict[str, Any] | None = None) -> bool:
        if not self._connected or self._pub_sport is None:
            return False
        from unitree_api.msg import Request as SportRequest

        req = SportRequest()
        req.header.identity.api_id = int(api_id)
        req.parameter = json.dumps(parameter or {})
        self._pub_sport.publish(req)
        return True

    def read_sport_state(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._latest_sport_state)

    def read_low_state(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._latest_low_state)

    def read_front_image(self) -> np.ndarray | None:
        with self._lock:
            return self._latest_image.copy() if self._latest_image is not None else None

    def send_nav2_goal(self, x: float, y: float, yaw_deg: float, timeout_s: float) -> dict[str, Any]:
        _ = (x, y, yaw_deg, timeout_s)
        if not self._connected:
            return {"ok": False, "error_code": "GO2_OFFLINE", "error": self.last_error or "Not connected"}
        return {"ok": False, "error_code": "NAV2_CLIENT_UNWIRED", "error": "Run Nav2 action client on Go2 ROS 2 host"}


class RealGo2EduAdapter(RobotHAL):
    """Engineering-grade Sim-to-Real RobotHAL adapter for physical Unitree Go2 EDU."""

    mode_name: str = "real_go2_edu"

    def __init__(
        self,
        profile_path: Path = DEFAULT_PROFILE,
        *,
        transport: Go2Transport | None = None,
        dry_run: bool = False,
        supervisor: MotionSafetySupervisor | None = None,
        watchdog_timeout_s: float | None = None,
        watchdog_poll_s: float | None = None,
    ) -> None:
        self.profile_path = Path(profile_path)
        self.profile: dict[str, Any] = json.loads(self.profile_path.read_text(encoding="utf-8"))
        self.limits = self.profile["limits"]
        self.safety_cfg = self.profile["safety"]
        self.battery_cfg = self.profile["battery"]
        self.api_ids = self.profile["sport_api_ids"]

        self.watchdog_timeout_s = float(
            watchdog_timeout_s if watchdog_timeout_s is not None else self.limits["watchdog_timeout_s"]
        )
        self.watchdog_poll_s = float(
            watchdog_poll_s if watchdog_poll_s is not None else self.limits.get("watchdog_poll_s", 0.05)
        )

        if transport is not None:
            self.transport: Go2Transport = transport
        elif dry_run:
            dock = self.battery_cfg["dock_xy"]
            self.transport = DryRunGo2Transport(initial_pose=(dock[0], dock[1], 90.0))
        else:
            self.transport = Ros2Sdk2Go2Transport(self.profile)

        self.supervisor = supervisor or MotionSafetySupervisor(
            SupervisorConfig(
                stop_distance_m=float(self.safety_cfg["obstacle_stop_distance_m"]),
                slowdown_margin_m=float(self.safety_cfg["obstacle_slowdown_margin_m"]),
                clear_distance_m=float(self.safety_cfg["obstacle_clear_distance_m"]),
                wait_limit_s=float(self.safety_cfg["obstacle_wait_limit_s"]),
                forward_sector_half_angle_deg=float(self.safety_cfg["forward_sector_half_angle_deg"]),
                max_localization_retries=int(self.safety_cfg["max_localization_retries"]),
                cmd_vel_timeout_s=self.watchdog_timeout_s,
                max_linear_mps=float(self.limits["max_vx_mps"]),
                max_yaw_rad_s=float(self.limits["max_wz_rad_s"]),
            )
        )

        self._lock = threading.Lock()
        self._connected = False
        self._estop_latched = False
        self._manual_mode = False
        self._moving = False
        self._last_cmd_wall_s = 0.0
        self._current_cmd = (0.0, 0.0, 0.0)
        self.watchdog_trips = 0

        self._wd_stop = threading.Event()
        self._wd_thread: threading.Thread | None = None

    # ------------------------------------------------------ Independent WD
    def _start_watchdog(self) -> None:
        self._wd_stop.clear()
        if self._wd_thread is not None and self._wd_thread.is_alive():
            return
        self._wd_thread = threading.Thread(
            target=self._watchdog_loop, name="go2-edu-deadman-watchdog", daemon=True
        )
        self._wd_thread.start()

    def _stop_watchdog(self) -> None:
        self._wd_stop.set()
        if self._wd_thread is not None and self._wd_thread.is_alive():
            self._wd_thread.join(timeout=1.5)
        self._wd_thread = None

    def _watchdog_loop(self) -> None:
        """Independent dead-man watchdog: StopMove if no velocity command within 0.5 s."""
        while not self._wd_stop.wait(self.watchdog_poll_s):
            trigger = False
            with self._lock:
                if self._connected and self._moving:
                    if (time.monotonic() - self._last_cmd_wall_s) > self.watchdog_timeout_s:
                        self._moving = False
                        self._current_cmd = (0.0, 0.0, 0.0)
                        self.watchdog_trips += 1
                        trigger = True
            if trigger:
                self.transport.send_sport_request(int(self.api_ids["stop_move"]))

    # --------------------------------------------------------- RobotHAL API
    def connect(self) -> bool:
        ok = bool(self.transport.connect())
        with self._lock:
            self._connected = ok
        if ok:
            self.transport.send_sport_request(int(self.api_ids["balance_stand"]))
            self.supervisor.update_tf()
            self._start_watchdog()
        return ok

    def disconnect(self) -> None:
        self.stop()
        self._stop_watchdog()
        self.transport.disconnect()
        with self._lock:
            self._connected = False

    def clamp_velocity(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        """Strictly clamp velocities to physical Unitree Go2 EDU indoor safety limits."""
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
            raise ValueError("Non-finite velocity command rejected")
        min_vx = float(self.limits.get("min_vx_mps", -self.limits["max_vx_mps"]))
        max_vx = float(self.limits["max_vx_mps"])
        max_vy = float(self.limits["max_vy_mps"])
        max_wz = float(self.limits["max_wz_rad_s"])
        return (
            max(min_vx, min(max_vx, float(vx))),
            max(-max_vy, min(max_vy, float(vy))),
            max(-max_wz, min(max_wz, float(wz))),
        )

    def read_bms(self) -> BmsReading:
        raw = self.transport.read_low_state()
        return parse_lowstate_bms(raw, capacity_ah=float(self.battery_cfg["capacity_ah"]))

    def get_telemetry(self) -> RobotTelemetry:
        st = self.transport.read_sport_state()
        pos = st.get("position", [0.0, 0.0, 0.32])
        vel = st.get("velocity", [0.0, 0.0, 0.0])
        yaw_deg = float(st.get("yaw_deg", 0.0))
        bms = self.read_bms()

        dock_xy = (float(self.battery_cfg["dock_xy"][0]), float(self.battery_cfg["dock_xy"][1]))
        dock_dist = math.hypot(float(pos[0]) - dock_xy[0], float(pos[1]) - dock_xy[1])
        docked = dock_dist <= float(self.battery_cfg["dock_radius_m"])

        safety = self.supervisor.safety_state_payload()
        obs = self.supervisor.dynamic_obstacle_payload()
        return RobotTelemetry(
            pose=RobotPose(float(pos[0]), float(pos[1]), yaw_deg),
            vx=round(float(vel[0]), 3),
            vy=round(float(vel[1]), 3),
            wz=round(float(vel[2]), 3),
            connected=self._connected,
            localization_ok=safety["localization_ok"] and not safety["intervention_required"],
            localization_cov=safety["localization_cov"],
            battery_pct=bms.soc_pct,
            charging=bms.charging,
            docked=docked,
            voltage_v=bms.voltage_v,
            remaining_min=bms.remaining_min,
            dock_xy=dock_xy,
            estop_active=self._estop_latched or safety["estop"],
            obstacle_detected=obs["detected"],
            obstacle_distance_m=obs["distance_m"],
            obstacle_xy=None,
            obstacle_wait_elapsed_s=obs["wait_elapsed_s"],
            obstacle_wait_limit_s=obs["wait_limit_s"],
            rerouting=obs["reroute_requested"],
            manual_mode=self._manual_mode,
            lidar_points=[],
            active_path=[],
            mode=self.mode_name,
        )

    def stop(self) -> None:
        with self._lock:
            self._moving = False
            self._current_cmd = (0.0, 0.0, 0.0)
        self.supervisor.update_cmd_vel(0.0, 0.0, 0.0)
        self.transport.send_sport_request(int(self.api_ids["stop_move"]))

    def safe_stop(self) -> None:
        """Latched hardware/software E-STOP: StopMove immediately (+ optional Damp)."""
        with self._lock:
            self._estop_latched = True
            self._moving = False
            self._current_cmd = (0.0, 0.0, 0.0)
        self.supervisor.trigger_estop("RealGo2EduAdapter E-STOP", actor="operator")
        self.transport.send_sport_request(int(self.api_ids["stop_move"]))
        if self.safety_cfg.get("estop_engage_damp", False):
            self.transport.send_sport_request(int(self.api_ids["damp"]))

    def clear_safe_stop(self) -> None:
        with self._lock:
            self._estop_latched = False
        self.supervisor.clear_estop(actor="operator")
        if self._connected:
            self.transport.send_sport_request(int(self.api_ids["balance_stand"]))

    def set_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        _ = duration_s
        with self._lock:
            if self._estop_latched or self.supervisor.estop or not self._connected:
                return False
        try:
            cvx, cvy, cwz = self.clamp_velocity(vx, vy, wz)
        except ValueError:
            self.stop()
            return False

        safe = self.supervisor.update_cmd_vel(cvx, cvy, cwz)
        if safe.is_zero():
            self.stop()
            return False

        ok = self.transport.send_sport_request(
            int(self.api_ids["move"]),
            {"x": safe.vx, "y": safe.vy, "z": safe.wz},
        )
        with self._lock:
            self._manual_mode = True
            self._moving = ok
            self._current_cmd = (safe.vx, safe.vy, safe.wz)
            self._last_cmd_wall_s = time.monotonic()
        return ok

    def navigate_to(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        station_id: str | None = None,
        timeout_s: float = 60.0,
        cancel_check: Any = None,
    ) -> NavigationResult:
        _ = station_id
        start = time.monotonic()
        tel = self.get_telemetry()
        if self._estop_latched or self.supervisor.estop:
            self.stop()
            return NavigationResult(
                status="estop",
                final_pose=tel.pose,
                error_code="ESTOP_ACTIVE",
                error_message="Hardware E-STOP is latched",
            )
        if not self._connected:
            return NavigationResult(
                status="failed",
                final_pose=tel.pose,
                error_code="GO2_OFFLINE",
                error_message="Physical Go2 EDU transport is not connected",
            )
        if not self.supervisor.localization_ok or self.supervisor.intervention_required:
            self.stop()
            return NavigationResult(
                status="localization_lost",
                final_pose=tel.pose,
                error_code="LOCALIZATION_LOST",
                error_message="Localization invalid on Go2 EDU",
            )

        dock_xy = self.battery_cfg["dock_xy"]
        going_to_dock = math.hypot(x - dock_xy[0], y - dock_xy[1]) <= float(self.battery_cfg["dock_radius_m"])
        if tel.battery_pct <= float(self.battery_cfg["low_battery_return_pct"]) and not going_to_dock:
            return NavigationResult(
                status="low_battery",
                final_pose=tel.pose,
                error_code="BATTERY_LOW",
                error_message=f"Go2 EDU BMS SOC {tel.battery_pct:.1f}% below return threshold",
            )

        if callable(cancel_check):
            flag = cancel_check()
            if flag in ("paused", "cancelled") or flag is True:
                self.stop()
                return NavigationResult(
                    status="paused" if flag == "paused" else "cancelled",
                    final_pose=tel.pose,
                )

        self._manual_mode = False
        res = self.transport.send_nav2_goal(float(x), float(y), float(yaw_deg), float(timeout_s))
        final_pose = self.get_telemetry().pose
        duration = round(time.monotonic() - start, 3)
        if not res.get("ok"):
            self.stop()
            return NavigationResult(
                status="failed",
                final_pose=final_pose,
                duration_s=duration,
                error_code=res.get("error_code", "NAV2_GOAL_FAILED"),
                error_message=res.get("error", "Go2 EDU navigation goal failed"),
            )
        return NavigationResult(status="reached", final_pose=final_pose, duration_s=duration)

    def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
        rgb = self.transport.read_front_image()
        if rgb is None:
            raise RuntimeError("No frame available on /camera/color/image_raw")
        ts = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")
        return CapturedFrame(
            image_rgb=rgb,
            width=int(rgb.shape[1]),
            height=int(rgb.shape[0]),
            timestamp_utc=ts,
            source="real_go2_edu",
            lighting=lighting,
            pose=self.get_telemetry().pose,
            station_hint=station_id,
        )

    def dock_and_charge(self, target_pct: float = 85.0, cancel_check: Any = None) -> bool:
        dock_xy = self.battery_cfg["dock_xy"]
        tel = self.get_telemetry()
        if not tel.docked:
            res = self.navigate_to(float(dock_xy[0]), float(dock_xy[1]), 90.0, cancel_check=cancel_check)
            if res.status != "reached":
                return False
        self.stop()
        # Stand down on charging contacts and check BMS SOC
        self.transport.send_sport_request(int(self.api_ids["stand_down"]))
        return self.read_bms().soc_pct >= float(target_pct)

    def inject_fault(self, fault_type: str, params: dict[str, Any] | None = None) -> None:
        """No-op on physical hardware per Contract 5 (Sim-to-Real HAL)."""
        _ = (fault_type, params)

    def clear_faults(self) -> None:
        """No-op on physical hardware per Contract 5 (Sim-to-Real HAL)."""
        return None
