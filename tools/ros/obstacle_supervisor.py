"""Motion safety and dynamic obstacle supervisor for Factory V2 Go2 navigation.

Pure-Python core (:class:`MotionSafetySupervisor`) operates independently of ROS 2
so all safety invariants can be verified deterministically in ``unittest``.
:class:`ObstacleSupervisorNode` wraps the core as a ROS 2 Humble node bridging
``/go2/nav2_cmd_vel`` -> ``/cmd_vel`` and publishing ``/go2/safety_state`` and
``/go2/dynamic_obstacle`` plus the ``/go2/safe_stop`` service.
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
import queue
import threading
import time
from typing import Any, Callable, Sequence
import urllib.error
import urllib.request
import uuid


@dataclass(frozen=True)
class TwistCommand:
    """Planar robot velocity command in base_link frame."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    def is_zero(self, eps: float = 1e-9) -> bool:
        return abs(self.vx) <= eps and abs(self.vy) <= eps and abs(self.wz) <= eps

    def is_finite(self) -> bool:
        return math.isfinite(self.vx) and math.isfinite(self.vy) and math.isfinite(self.wz)

    def to_dict(self) -> dict[str, float]:
        return {"vx": round(self.vx, 4), "vy": round(self.vy, 4), "wz": round(self.wz, 4)}


ZERO_TWIST = TwistCommand(0.0, 0.0, 0.0)


@dataclass
class SupervisorConfig:
    """Contract 4 motion safety thresholds."""

    # Forward LiDAR sector for dynamic obstacle detection
    forward_sector_half_angle_deg: float = 35.0
    min_valid_range_m: float = 0.15
    max_valid_range_m: float = 6.0

    # Dynamic obstacle stopping, slowdown, clear hysteresis, and wait timer
    stop_distance_m: float = 1.0
    slowdown_margin_m: float = 0.15  # starts slowing at 1.15 m, guaranteed zero Twist <= 1.0 m
    clear_distance_m: float = 1.35
    clear_hold_s: float = 1.0
    wait_limit_s: float = 10.0

    # Localization loss thresholds (AMCL covariance and TF staleness)
    max_xy_covariance: float = 0.65
    max_yaw_covariance: float = 0.35
    tf_stale_timeout_s: float = 2.0
    max_localization_retries: int = 3
    localization_retry_interval_s: float = 1.5

    # Independent cmd_vel watchdog and kinematic bounds
    cmd_vel_timeout_s: float = 0.6
    max_linear_mps: float = 0.5
    max_yaw_rad_s: float = 0.8

    # Bypass corridor metadata
    bypass_route_name: str = "bypass"
    bypass_waypoints_world: tuple[tuple[float, float], ...] = (
        (-6.5, 3.78),
        (-6.5, 1.8),
        (-6.5, -4.5),
        (8.0, -4.5),
        (8.0, 3.78),
    )

    @property
    def slowdown_distance_m(self) -> float:
        return self.stop_distance_m + self.slowdown_margin_m


@dataclass
class SupervisorEvent:
    """Structured event compatible with Backend Data Service API."""

    code: str
    category: str
    severity: str
    message: str
    payload: dict[str, Any] = field(default_factory=dict)
    actor: str = "system"
    client_event_id: str = field(default_factory=lambda: f"sup-{uuid.uuid4().hex[:16]}")
    created_at: str = field(
        default_factory=lambda: datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")
    )

    def to_dict(self) -> dict[str, Any]:
        return {
            "client_event_id": self.client_event_id,
            "category": self.category,
            "severity": self.severity,
            "code": self.code,
            "message": self.message,
            "payload": self.payload,
            "actor": self.actor,
            "created_at": self.created_at,
        }


@dataclass
class ScanAnalysis:
    """Summary of the closest valid return inside the forward LiDAR sector."""

    detected: bool
    distance_m: float | None
    bearing_rad: float | None
    valid_rays_in_sector: int = 0


def analyze_forward_scan(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    *,
    half_angle_deg: float = 35.0,
    min_valid_range_m: float = 0.15,
    max_valid_range_m: float = 6.0,
) -> ScanAnalysis:
    """Find the closest valid obstacle return within ``±half_angle_deg`` ahead."""
    half_angle_rad = math.radians(abs(half_angle_deg))
    best_dist: float | None = None
    best_bearing: float | None = None
    valid_rays = 0

    for idx, raw_r in enumerate(ranges):
        angle = math.remainder(angle_min + idx * angle_increment, math.tau)
        if abs(angle) > half_angle_rad:
            continue
        if raw_r is None or not math.isfinite(raw_r):
            continue
        r = float(raw_r)
        if r < min_valid_range_m or r > max_valid_range_m:
            continue
        valid_rays += 1
        if best_dist is None or r < best_dist:
            best_dist = r
            best_bearing = angle

    return ScanAnalysis(
        detected=best_dist is not None,
        distance_m=best_dist,
        bearing_rad=best_bearing,
        valid_rays_in_sector=valid_rays,
    )


class BackendEventPoster:
    """Non-blocking HTTP client posting structured supervisor events to Backend API."""

    def __init__(
        self,
        backend_url: str | None = None,
        *,
        endpoint: str = "/api/v1/events",
        timeout_s: float = 1.5,
        max_queue: int = 256,
        start_worker: bool = True,
    ) -> None:
        self.base_url = backend_url.rstrip("/") if backend_url else None
        self.endpoint = endpoint
        self.timeout_s = timeout_s
        self._queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=max_queue)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.sent_count = 0
        self.failed_count = 0
        self.dropped_count = 0
        self.last_error: str | None = None
        if self.base_url and start_worker:
            self._thread = threading.Thread(
                target=self._worker, name="supervisor-event-poster", daemon=True
            )
            self._thread.start()

    @property
    def enabled(self) -> bool:
        return bool(self.base_url)

    def submit(self, event: SupervisorEvent | dict[str, Any]) -> bool:
        if not self.base_url:
            return False
        payload = event.to_dict() if isinstance(event, SupervisorEvent) else dict(event)
        try:
            self._queue.put_nowait(payload)
            return True
        except queue.Full:
            self.dropped_count += 1
            return False

    def post_once(self, payload: dict[str, Any]) -> bool:
        if not self.base_url:
            return False
        url = f"{self.base_url}{self.endpoint}"
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            url,
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                ok = 200 <= resp.status < 300
                if ok:
                    self.sent_count += 1
                else:
                    self.failed_count += 1
                return ok
        except (urllib.error.URLError, OSError, TimeoutError) as exc:
            self.failed_count += 1
            self.last_error = str(exc)
            return False

    def _worker(self) -> None:
        while not self._stop.is_set():
            try:
                item = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if item is None:
                return
            self.post_once(item)

    def close(self) -> None:
        self._stop.set()
        try:
            self._queue.put_nowait(None)
        except queue.Full:
            pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)


class MotionSafetySupervisor:
    """Pure-Python deterministic motion safety supervisor (Contract 4)."""

    def __init__(
        self,
        config: SupervisorConfig | None = None,
        *,
        clock: Callable[[], float] | None = None,
        event_sink: Callable[[SupervisorEvent], None] | None = None,
    ) -> None:
        self.cfg = config or SupervisorConfig()
        self._clock = clock or time.monotonic
        self._event_sink = event_sink

        # Latched E-STOP
        self.estop: bool = False
        self.estop_reason: str | None = None

        # Incoming cmd_vel watchdog state
        self._raw_cmd: TwistCommand = ZERO_TWIST
        self._last_cmd_s: float | None = None
        self.cmd_vel_stale: bool = True

        # Dynamic obstacle state
        self.obstacle_detected: bool = False
        self.obstacle_distance_m: float | None = None
        self.obstacle_bearing_rad: float | None = None
        self.waiting_for_clear_path: bool = False
        self.reroute_requested: bool = False
        self._wait_start_s: float | None = None
        self._clear_since_s: float | None = None
        self.wait_elapsed_s: float = 0.0
        self._reroute_event_emitted: bool = False
        self._last_scan_s: float | None = None

        # Localization watchdog state
        self.localization_ok: bool = True
        self.localization_cov_xy: float = 0.02
        self.localization_cov_yaw: float = 0.01
        self.localization_retries: int = 0
        self.intervention_required: bool = False
        self.tf_stale: bool = False
        self._last_tf_s: float | None = None
        self._last_recovery_attempt_s: float | None = None
        self._loc_lost_emitted: bool = False
        self._intervention_emitted: bool = False

        # Aggregate state name & event history
        self.state: str = "clear"
        self.last_output: TwistCommand = ZERO_TWIST
        self._events: deque[SupervisorEvent] = deque(maxlen=500)
        self._pending_events: deque[SupervisorEvent] = deque(maxlen=500)

    def _now(self, now_s: float | None) -> float:
        return self._clock() if now_s is None else float(now_s)

    def _emit(
        self,
        code: str,
        category: str,
        severity: str,
        message: str,
        payload: dict[str, Any] | None = None,
        actor: str = "system",
    ) -> SupervisorEvent:
        ev = SupervisorEvent(
            code=code,
            category=category,
            severity=severity,
            message=message,
            payload=payload or {},
            actor=actor,
        )
        self._events.append(ev)
        self._pending_events.append(ev)
        if self._event_sink is not None:
            try:
                self._event_sink(ev)
            except Exception:
                pass
        return ev

    def drain_events(self) -> list[SupervisorEvent]:
        """Pop and return all unread supervisor events in chronological order."""
        items = list(self._pending_events)
        self._pending_events.clear()
        return items

    @property
    def event_history(self) -> list[SupervisorEvent]:
        return list(self._events)

    # ------------------------------------------------------------------ E-STOP
    def trigger_estop(self, reason: str = "Operator safe stop", actor: str = "operator") -> None:
        """Latch E-STOP immediately and zero output velocity."""
        was_active = self.estop
        self.estop = True
        self.estop_reason = reason
        self._raw_cmd = ZERO_TWIST
        self.last_output = ZERO_TWIST
        self.state = "intervention_required"
        if not was_active:
            self._emit(
                code="OPERATOR_SAFE_STOP",
                category="safety",
                severity="critical",
                message=f"E-STOP latched: {reason}",
                payload={"reason": reason, "estop": True},
                actor=actor,
            )

    def clear_estop(self, actor: str = "operator", now_s: float | None = None) -> None:
        """Release latched E-STOP after explicit operator confirmation."""
        if not self.estop:
            return
        self.estop = False
        self.estop_reason = None
        self._emit(
            code="OPERATOR_CLEAR_ESTOP",
            category="safety",
            severity="info",
            message="E-STOP cleared by operator",
            payload={"estop": False},
            actor=actor,
        )
        self.compute_cmd_vel(now_s=now_s)

    # ------------------------------------------------------------------ Inputs
    def update_cmd_vel(
        self,
        vx: float,
        vy: float,
        wz: float,
        *,
        now_s: float | None = None,
    ) -> TwistCommand:
        """Accept an incoming desired velocity command and return the safe clamped Twist."""
        t = self._now(now_s)
        candidate = TwistCommand(float(vx), float(vy), float(wz))
        if not candidate.is_finite():
            self._raw_cmd = ZERO_TWIST
        else:
            self._raw_cmd = self._clamp_twist(candidate)
            self._last_cmd_s = t
        return self.compute_cmd_vel(now_s=t)

    def _clamp_twist(self, cmd: TwistCommand) -> TwistCommand:
        lin_mag = math.hypot(cmd.vx, cmd.vy)
        scale = max(1.0, lin_mag / self.cfg.max_linear_mps) if self.cfg.max_linear_mps > 0 else 1.0
        wz = max(-self.cfg.max_yaw_rad_s, min(self.cfg.max_yaw_rad_s, cmd.wz))
        return TwistCommand(cmd.vx / scale, cmd.vy / scale, wz)

    def update_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        *,
        now_s: float | None = None,
    ) -> ScanAnalysis:
        """Process a planar LaserScan and update dynamic obstacle state."""
        t = self._now(now_s)
        analysis = analyze_forward_scan(
            ranges,
            angle_min,
            angle_increment,
            half_angle_deg=self.cfg.forward_sector_half_angle_deg,
            min_valid_range_m=self.cfg.min_valid_range_m,
            max_valid_range_m=self.cfg.max_valid_range_m,
        )
        self.update_obstacle_distance(analysis.distance_m, analysis.bearing_rad, now_s=t)
        return analysis

    def update_obstacle_distance(
        self,
        distance_m: float | None,
        bearing_rad: float | None = 0.0,
        *,
        now_s: float | None = None,
    ) -> None:
        """Update dynamic obstacle state from the closest forward obstacle distance."""
        t = self._now(now_s)
        self._last_scan_s = t
        if distance_m is not None and not math.isfinite(distance_m):
            distance_m = None
        self.obstacle_distance_m = distance_m
        self.obstacle_bearing_rad = bearing_rad if distance_m is not None else None

        in_stop_zone = distance_m is not None and distance_m <= self.cfg.stop_distance_m
        in_slow_zone = distance_m is not None and distance_m <= self.cfg.slowdown_distance_m
        is_clear = distance_m is None or distance_m > self.cfg.clear_distance_m

        if in_stop_zone:
            self.obstacle_detected = True
            self._clear_since_s = None
            if not self.waiting_for_clear_path:
                self.waiting_for_clear_path = True
                self._wait_start_s = t
                self.wait_elapsed_s = 0.0
                self.reroute_requested = False
                self._reroute_event_emitted = False
                self._emit(
                    code="DYNAMIC_OBSTACLE_STOP",
                    category="obstacle",
                    severity="warning",
                    message=(
                        f"Dynamic obstacle at {distance_m:.2f} m (<= {self.cfg.stop_distance_m:.2f} m); "
                        "robot stopped and waiting for clear path"
                    ),
                    payload={
                        "distance_m": round(distance_m, 3),
                        "bearing_rad": round(bearing_rad or 0.0, 4),
                        "stop_distance_m": self.cfg.stop_distance_m,
                        "wait_limit_s": self.cfg.wait_limit_s,
                    },
                )
        elif self.waiting_for_clear_path:
            if is_clear:
                if self._clear_since_s is None:
                    self._clear_since_s = t
                elif t - self._clear_since_s >= self.cfg.clear_hold_s:
                    elapsed = self.wait_elapsed_s
                    self.waiting_for_clear_path = False
                    self.obstacle_detected = False
                    self.reroute_requested = False
                    self._reroute_event_emitted = False
                    self._wait_start_s = None
                    self._clear_since_s = None
                    self.wait_elapsed_s = 0.0
                    self._emit(
                        code="DYNAMIC_OBSTACLE_CLEARED",
                        category="obstacle",
                        severity="info",
                        message=f"Forward path clear for {self.cfg.clear_hold_s:.1f} s; resuming navigation",
                        payload={"waited_s": round(elapsed, 2)},
                    )
            else:
                # Still within clear hysteresis band (1.0 .. 1.35 m): remain stopped & keep waiting
                self._clear_since_s = None
                self.obstacle_detected = True
        else:
            self.obstacle_detected = in_slow_zone
            self._clear_since_s = None
            self.wait_elapsed_s = 0.0

        self._update_wait_timer(t)

    def _update_wait_timer(self, t: float) -> None:
        if not self.waiting_for_clear_path or self._wait_start_s is None:
            return
        self.wait_elapsed_s = max(0.0, t - self._wait_start_s)
        if self.wait_elapsed_s >= self.cfg.wait_limit_s and not self.reroute_requested:
            self.reroute_requested = True
            if not self._reroute_event_emitted:
                self._reroute_event_emitted = True
                self._emit(
                    code="DYNAMIC_OBSTACLE_REROUTE",
                    category="obstacle",
                    severity="warning",
                    message=(
                        f"Path blocked for {self.wait_elapsed_s:.1f} s (>= {self.cfg.wait_limit_s:.1f} s); "
                        f"requesting reroute via {self.cfg.bypass_route_name}"
                    ),
                    payload={
                        "wait_elapsed_s": round(self.wait_elapsed_s, 2),
                        "distance_m": (
                            round(self.obstacle_distance_m, 3)
                            if self.obstacle_distance_m is not None
                            else None
                        ),
                        "bypass_route": self.cfg.bypass_route_name,
                    },
                )

    def acknowledge_reroute(self, *, now_s: float | None = None) -> None:
        """Called by navigation layer once bypass replanning has been initiated."""
        _ = self._now(now_s)
        self.reroute_requested = False
        self.waiting_for_clear_path = False
        self.obstacle_detected = False
        self._wait_start_s = None
        self._clear_since_s = None
        self.wait_elapsed_s = 0.0
        self._reroute_event_emitted = False

    # ------------------------------------------------------------ Localization
    def update_tf(self, *, now_s: float | None = None) -> None:
        """Record a fresh ``map -> odom`` / ``odom -> base_link`` transform."""
        t = self._now(now_s)
        self._last_tf_s = t
        self.tf_stale = False
        self._evaluate_localization(t)

    def update_amcl_covariance(
        self,
        cov_xx: float,
        cov_yy: float,
        cov_yaw: float,
        *,
        now_s: float | None = None,
    ) -> None:
        """Update AMCL pose covariance trace and yaw variance."""
        t = self._now(now_s)
        self.localization_cov_xy = max(0.0, float(cov_xx) + float(cov_yy))
        self.localization_cov_yaw = max(0.0, float(cov_yaw))
        self._evaluate_localization(t)

    def report_localization_recovery_attempt(
        self,
        succeeded: bool,
        *,
        now_s: float | None = None,
    ) -> bool:
        """Record one explicit localization recovery attempt (AMCL relocalization/spin).

        Returns ``True`` if localization is healthy, ``False`` if still lost.
        """
        t = self._now(now_s)
        self._last_recovery_attempt_s = t
        if succeeded:
            self.localization_ok = True
            self.tf_stale = False
            self._last_tf_s = t
            self.localization_cov_xy = 0.02
            self.localization_cov_yaw = 0.01
            self.localization_retries = 0
            self.intervention_required = False
            self._loc_lost_emitted = False
            self._intervention_emitted = False
            self._emit(
                code="LOCALIZATION_RECOVERED",
                category="localization",
                severity="info",
                message="Localization recovered successfully",
                payload={"localization_cov": self.localization_cov_xy},
            )
            return True

        self.localization_ok = False
        self.localization_retries += 1
        self._emit(
            code="LOCALIZATION_RECOVERY_RETRY",
            category="localization",
            severity="warning",
            message=(
                f"Localization recovery attempt {self.localization_retries}/"
                f"{self.cfg.max_localization_retries} failed"
            ),
            payload={
                "attempt": self.localization_retries,
                "max_retries": self.cfg.max_localization_retries,
                "localization_cov": round(self.localization_cov_xy, 4),
                "tf_stale": self.tf_stale,
            },
        )
        if self.localization_retries >= self.cfg.max_localization_retries:
            self._escalate_intervention()
        return False

    def resolve_intervention(self, actor: str = "operator", *, now_s: float | None = None) -> None:
        """Clear localization intervention after operator recovery."""
        t = self._now(now_s)
        self.intervention_required = False
        self.localization_retries = 0
        self.localization_ok = True
        self.tf_stale = False
        self._last_tf_s = t
        self.localization_cov_xy = 0.02
        self.localization_cov_yaw = 0.01
        self._loc_lost_emitted = False
        self._intervention_emitted = False
        self._emit(
            code="OPERATOR_RESOLVE_INTERVENTION",
            category="localization",
            severity="info",
            message="Localization intervention resolved by operator",
            payload={},
            actor=actor,
        )

    def _escalate_intervention(self) -> None:
        self.intervention_required = True
        if not self._intervention_emitted:
            self._intervention_emitted = True
            self._emit(
                code="INTERVENTION_REQUIRED",
                category="localization",
                severity="critical",
                message=(
                    f"Localization recovery exhausted after {self.localization_retries} attempts; "
                    "operator intervention required"
                ),
                payload={
                    "retries": self.localization_retries,
                    "max_retries": self.cfg.max_localization_retries,
                    "localization_cov": round(self.localization_cov_xy, 4),
                    "tf_stale": self.tf_stale,
                },
            )

    def _evaluate_localization(self, t: float, *, auto_retry: bool = False) -> None:
        tf_bad = (
            self._last_tf_s is not None
            and (t - self._last_tf_s) > self.cfg.tf_stale_timeout_s
        )
        self.tf_stale = tf_bad
        cov_bad = (
            self.localization_cov_xy > self.cfg.max_xy_covariance
            or self.localization_cov_yaw > self.cfg.max_yaw_covariance
        )

        if tf_bad or cov_bad:
            was_ok = self.localization_ok
            self.localization_ok = False
            if was_ok and not self._loc_lost_emitted:
                self._loc_lost_emitted = True
                self._emit(
                    code="LOCALIZATION_LOST",
                    category="localization",
                    severity="critical",
                    message=(
                        "Localization lost "
                        f"(cov_xy={self.localization_cov_xy:.3f}, cov_yaw={self.localization_cov_yaw:.3f}, "
                        f"tf_stale={tf_bad}); zeroing cmd_vel"
                    ),
                    payload={
                        "cov_xy": round(self.localization_cov_xy, 4),
                        "cov_yaw": round(self.localization_cov_yaw, 4),
                        "tf_stale": tf_bad,
                    },
                )
            if auto_retry and not self.intervention_required:
                if (
                    self._last_recovery_attempt_s is None
                    or (t - self._last_recovery_attempt_s) >= self.cfg.localization_retry_interval_s
                ):
                    self.report_localization_recovery_attempt(False, now_s=t)
        else:
            if not self.localization_ok and not self.intervention_required:
                self.localization_ok = True
                self.localization_retries = 0
                self._loc_lost_emitted = False
                self._emit(
                    code="LOCALIZATION_RECOVERED",
                    category="localization",
                    severity="info",
                    message="Localization covariance and TF returned within safe limits",
                    payload={"cov_xy": round(self.localization_cov_xy, 4)},
                )

    # -------------------------------------------------------- Main step output
    def compute_cmd_vel(
        self,
        *,
        now_s: float | None = None,
        auto_retry_localization: bool = False,
    ) -> TwistCommand:
        """Compute the safe outgoing ``/cmd_vel`` Twist command at time ``now_s``."""
        t = self._now(now_s)
        self._update_wait_timer(t)
        self._evaluate_localization(t, auto_retry=auto_retry_localization)

        # Independent cmd_vel watchdog
        self.cmd_vel_stale = (
            self._last_cmd_s is None
            or (t - self._last_cmd_s) > self.cfg.cmd_vel_timeout_s
        )

        # Priority 1: Latched E-STOP
        if self.estop:
            self.state = "intervention_required"
            self.last_output = ZERO_TWIST
            return ZERO_TWIST

        # Priority 2: Localization loss or intervention required
        if self.intervention_required:
            self.state = "intervention_required"
            self.last_output = ZERO_TWIST
            return ZERO_TWIST

        if not self.localization_ok:
            self.state = "localization_recovery"
            self.last_output = ZERO_TWIST
            return ZERO_TWIST

        # Priority 3: Dynamic obstacle hard stop / wait for clear path (guaranteed v=0 <= 1.0 m)
        if self.waiting_for_clear_path or (
            self.obstacle_distance_m is not None
            and self.obstacle_distance_m <= self.cfg.stop_distance_m
        ):
            self.state = "waiting_for_clear_path"
            self.last_output = ZERO_TWIST
            return ZERO_TWIST

        # Priority 4: Stale cmd_vel watchdog
        if self.cmd_vel_stale:
            self.state = "watchdog_idle"
            self.last_output = ZERO_TWIST
            return ZERO_TWIST

        # Priority 5: Slowdown buffer (1.0 m < d <= 1.15 m)
        cmd = self._raw_cmd
        if (
            self.obstacle_distance_m is not None
            and self.obstacle_distance_m <= self.cfg.slowdown_distance_m
            and self.cfg.slowdown_margin_m > 0
        ):
            self.state = "slowing_for_obstacle"
            ratio = (self.obstacle_distance_m - self.cfg.stop_distance_m) / self.cfg.slowdown_margin_m
            ratio = max(0.0, min(1.0, ratio))
            # Dampen forward velocity smoothly to zero as distance approaches 1.0 m
            safe_vx = cmd.vx * ratio if cmd.vx > 0.0 else cmd.vx
            safe_vy = cmd.vy * ratio
            cmd = TwistCommand(safe_vx, safe_vy, cmd.wz)
        else:
            self.state = "clear"

        self.last_output = cmd
        return cmd

    # --------------------------------------------------------------- Payloads
    def safety_state_payload(self, *, now_s: float | None = None) -> dict[str, Any]:
        """Serialize ``/go2/safety_state`` JSON payload (Contract 4)."""
        t = self._now(now_s)
        self._update_wait_timer(t)
        return {
            "estop": self.estop,
            "state": self.state,
            "obstacle_distance_m": (
                round(self.obstacle_distance_m, 3)
                if self.obstacle_distance_m is not None
                else None
            ),
            "wait_elapsed_s": round(self.wait_elapsed_s, 2),
            "wait_limit_s": self.cfg.wait_limit_s,
            "localization_ok": self.localization_ok,
            "localization_cov": round(self.localization_cov_xy, 4),
            "localization_cov_yaw": round(self.localization_cov_yaw, 4),
            "localization_retries": self.localization_retries,
            "max_localization_retries": self.cfg.max_localization_retries,
            "intervention_required": self.intervention_required,
            "reroute_requested": self.reroute_requested,
            "cmd_vel_stale": self.cmd_vel_stale,
            "tf_stale": self.tf_stale,
        }

    def dynamic_obstacle_payload(self, *, now_s: float | None = None) -> dict[str, Any]:
        """Serialize ``/go2/dynamic_obstacle`` JSON payload (Contract 4)."""
        t = self._now(now_s)
        self._update_wait_timer(t)
        return {
            "detected": self.obstacle_detected or self.waiting_for_clear_path,
            "distance_m": (
                round(self.obstacle_distance_m, 3)
                if self.obstacle_distance_m is not None
                else None
            ),
            "bearing_rad": (
                round(self.obstacle_bearing_rad, 4)
                if self.obstacle_bearing_rad is not None
                else None
            ),
            "wait_elapsed_s": round(self.wait_elapsed_s, 2),
            "wait_limit_s": self.cfg.wait_limit_s,
            "reroute_requested": self.reroute_requested,
            "bypass_route": self.cfg.bypass_route_name if self.reroute_requested else None,
        }


def run_ros_node(argv: Sequence[str] | None = None) -> int:
    """Run the ROS 2 Humble ObstacleSupervisorNode."""
    parser = argparse.ArgumentParser(description="Go2 Factory V2 Motion Safety & Obstacle Supervisor")
    parser.add_argument("--raw-cmd-topic", default="/go2/nav2_cmd_vel")
    parser.add_argument("--cmd-vel-topic", default="/cmd_vel")
    parser.add_argument(
        "--cmd-vel-type",
        choices=("twist_stamped", "twist"),
        default="twist_stamped",
        help="Message type for outgoing /cmd_vel (twist_stamped matches Isaac relay)",
    )
    parser.add_argument("--drive", action="store_true", help="Actually publish outgoing /cmd_vel")
    parser.add_argument("--use-sim-time", action="store_true", default=True)
    parser.add_argument("--backend-url", default=None, help="Optional Backend HTTP base URL for events")
    parser.add_argument("--publish-hz", type=float, default=20.0)
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.clock import Clock as RosClock, ClockType
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from tf2_msgs.msg import TFMessage

    poster = BackendEventPoster(args.backend_url)
    supervisor = MotionSafetySupervisor(event_sink=poster.submit if poster.enabled else None)

    rclpy.init()
    node = rclpy.create_node(
        "go2_obstacle_supervisor",
        parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=bool(args.use_sim_time))
        ],
    )
    last_clock = {"msg": None}

    pub_safety = node.create_publisher(String, "/go2/safety_state", 10)
    pub_obstacle = node.create_publisher(String, "/go2/dynamic_obstacle", 10)
    pub_cmd = None
    if args.drive:
        msg_cls = TwistStamped if args.cmd_vel_type == "twist_stamped" else Twist
        pub_cmd = node.create_publisher(msg_cls, args.cmd_vel_topic, 1)

    def publish_cmd(safe_cmd: TwistCommand) -> None:
        if pub_cmd is None:
            return
        if args.cmd_vel_type == "twist_stamped":
            out = TwistStamped()
            out.header.frame_id = "base_link"
            out.header.stamp = (
                last_clock["msg"] if last_clock["msg"] is not None else node.get_clock().now().to_msg()
            )
            out.twist.linear.x = safe_cmd.vx
            out.twist.linear.y = safe_cmd.vy
            out.twist.angular.z = safe_cmd.wz
            pub_cmd.publish(out)
        else:
            out = Twist()
            out.linear.x = safe_cmd.vx
            out.linear.y = safe_cmd.vy
            out.angular.z = safe_cmd.wz
            pub_cmd.publish(out)

    def on_clock(msg: Clock) -> None:
        last_clock["msg"] = msg.clock

    def on_scan(msg: LaserScan) -> None:
        supervisor.update_scan(msg.ranges, msg.angle_min, msg.angle_increment)
        if supervisor.waiting_for_clear_path:
            publish_cmd(ZERO_TWIST)

    def on_cmd(msg: Twist) -> None:
        safe = supervisor.update_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z)
        publish_cmd(safe)

    def on_amcl(msg: PoseWithCovarianceStamped) -> None:
        cov = msg.pose.covariance
        if len(cov) >= 36:
            supervisor.update_amcl_covariance(cov[0], cov[7], cov[35])

    def on_tf(msg: TFMessage) -> None:
        for tr in msg.transforms:
            if (tr.header.frame_id, tr.child_frame_id) in (
                ("map", "odom"),
                ("odom", "base_link"),
            ):
                supervisor.update_tf()
                break

    def on_safe_stop(request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            supervisor.trigger_estop("ROS /go2/safe_stop service", actor="ros_service")
            publish_cmd(ZERO_TWIST)
            response.success = True
            response.message = "E-STOP latched"
        else:
            supervisor.clear_estop(actor="ros_service")
            response.success = True
            response.message = "E-STOP cleared"
        return response

    node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    node.create_subscription(Twist, args.raw_cmd_topic, on_cmd, 10)
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl, 10)
    node.create_subscription(TFMessage, "/tf", on_tf, 50)
    node.create_service(SetBool, "/go2/safe_stop", on_safe_stop)

    def on_timer() -> None:
        safe_cmd = supervisor.compute_cmd_vel(auto_retry_localization=True)
        publish_cmd(safe_cmd)

        s_msg = String()
        s_msg.data = json.dumps(supervisor.safety_state_payload(), ensure_ascii=False)
        pub_safety.publish(s_msg)

        o_msg = String()
        o_msg.data = json.dumps(supervisor.dynamic_obstacle_payload(), ensure_ascii=False)
        pub_obstacle.publish(o_msg)

    # Use STEADY_TIME so safety watchdog & status keep firing even if /clock pauses
    period_s = 1.0 / max(1.0, float(args.publish_hz))
    node.create_timer(period_s, on_timer, clock=RosClock(clock_type=ClockType.STEADY_TIME))

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        poster.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_ros_node())
