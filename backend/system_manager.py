"""Zero-CLI System Manager: Isaac Sim 8227 probe, headless WSL2 ROS 2 stack, and HAL profile switcher."""
from __future__ import annotations

import logging
import os
from pathlib import Path
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
from typing import Any

from adapters.base import RobotHAL
from adapters.mock_go2 import MockGo2Adapter
from adapters.sim_go2 import TcpKitClient
from backend.database import DataService, utc_now_iso
from mission.fsm import TERMINAL_STATES
from mission.manager import MissionManager, get_cv_runtime_stats
from sim.instrument_simulator import InstrumentSimulator, VALID_MODES


REPO_ROOT = Path(__file__).resolve().parent.parent
BACKEND_VERSION = "3.0.0"
VALID_ROS2_MODES = ("navigation", "mapping")
logger = logging.getLogger(__name__)


def _win_to_wsl_path(p: Path) -> str:
    resolved = str(p.resolve()).replace("\\", "/")
    if len(resolved) >= 2 and resolved[1] == ":":
        drive = resolved[0].lower()
        return f"/mnt/{drive}{resolved[2:]}"
    return resolved


def _read_log_tail(path: Path | None, max_chars: int = 1200) -> str:
    if path is None or not path.is_file():
        return ""
    try:
        text = path.read_text(encoding="utf-8", errors="replace").strip()
        if len(text) > max_chars:
            return text[-max_chars:]
        return text
    except OSError:
        return ""


class SystemManager:
    """Manages robot HAL profiles, Isaac Sim probing, and headless WSL2 ROS 2 processes."""

    def __init__(
        self,
        db: DataService,
        mission_manager: MissionManager,
        mock_adapter: MockGo2Adapter,
        *,
        liveness_wait_s: float = 0.8,
        log_dir: Path | None = None,
        auto_monitor_interval_s: float = 3.0,
    ) -> None:
        self.db = db
        self.mission_manager = mission_manager
        self.mock_adapter = mock_adapter
        self._lock = threading.RLock()

        settings = db.get_settings()
        actual_adapter_mode = str(getattr(mission_manager.adapter, "mode_name", "mock") or "mock")
        if actual_adapter_mode not in ("mock", "isaac", "real_go2_edu"):
            actual_adapter_mode = "mock"
        # Always boot with active_mode aligned to the actually attached MissionManager adapter
        # (never load a stale 'isaac' label from SQLite while MockGo2Adapter is still attached;
        # the background 8227 monitor will immediately auto-switch and attach SimGo2Adapter).
        self.active_mode: str = actual_adapter_mode
        self.isaac_host: str = str(settings.get("isaac_host", "127.0.0.1"))
        self.isaac_port: int = int(settings.get("isaac_port", 8227))
        self.ros2_domain_wsl: int = int(settings.get("ros2_domain_wsl", 45))
        self.liveness_wait_s: float = max(0.0, float(liveness_wait_s))

        if log_dir is not None:
            self._log_dir = Path(log_dir)
        elif hasattr(db, "db_path"):
            self._log_dir = Path(db.db_path).parent / "logs"
        else:
            self._log_dir = REPO_ROOT / "data" / "logs"

        self._isaac_connected: bool = False
        self._isaac_ready: bool = False
        self._isaac_playing: bool = False
        self._isaac_launching: bool = False
        self._isaac_launch_started_ts: float = 0.0
        self._isaac_launch_timeout_s: float = 180.0
        self._isaac_direct_walk_ready: bool = False
        self._isaac_camera_http_port: int = 8765
        self._isaac_walk_status: str = "idle"
        self._user_pinned_mock: bool = False
        self._auto_switched: bool = False
        self._auto_switch_attempted_online: bool = False
        self._auto_monitor_interval_s: float = float(auto_monitor_interval_s)
        self._monitor_stop_event = threading.Event()
        self._monitor_thread: threading.Thread | None = None

        self._relay_proc: subprocess.Popen[Any] | None = None
        self._nav2_proc: subprocess.Popen[Any] | None = None
        self._relay_log_path: Path | None = None
        self._nav2_log_path: Path | None = None
        self._ros2_mode: str | None = None
        self._ros2_last_message: str | None = None
        self._ros2_last_diagnostics: dict[str, Any] = {}
        self._last_adapter_error: str | None = None
        self._wsl_available: bool = self._detect_wsl()
        self._extra_adapters: dict[str, RobotHAL] = {}
        self._kit_client: Any = None
        self._last_instrument_sync: dict[str, Any] | None = None
        self._worker_state: dict[str, Any] = {
            "running": False,
            "loop": True,
            "hold_s": 10.5,
            "isaac_synced": False,
            "mode": "mock",
            "phase": None,
            "clip": None,
            "position": None,
            "updated_at": None,
        }
        self.mission_manager.set_isaac_sync_hooks(
            on_sync_instruments=self._auto_sync_mission_instruments,
            on_worker_patrol=self._auto_control_worker_patrol,
        )

        if self._auto_monitor_interval_s > 0.0:
            self._monitor_thread = threading.Thread(
                target=self._monitor_isaac_loop,
                name="isaac-port-monitor",
                daemon=True,
            )
            self._monitor_thread.start()

    @staticmethod
    def _detect_wsl() -> bool:
        return shutil.which("wsl.exe") is not None or shutil.which("wsl") is not None

    def _is_isaac_launching_unlocked(self) -> bool:
        if not self._isaac_launching:
            return False
        if (time.monotonic() - self._isaac_launch_started_ts) >= self._isaac_launch_timeout_s:
            self._isaac_launching = False
            self._isaac_launch_started_ts = 0.0
            return False
        return True

    def _is_mission_active(self) -> bool:
        if self.mission_manager.is_running():
            return True
        _mid, state, _state_ru = self.mission_manager.get_active_state()
        return state != "idle" and state not in TERMINAL_STATES

    @staticmethod
    def _build_live_state_snippet(repo_root: Path = REPO_ROOT) -> str:
        root_str = str(Path(repo_root).resolve())
        return (
            "import importlib, json, sys\n"
            f"repo_root = {root_str!r}\n"
            "if repo_root not in sys.path: sys.path.insert(0, repo_root)\n"
            "try:\n"
            "    import tools.isaac.live_scene_controller as _lsc\n"
            "    if not hasattr(_lsc, 'get_live_state'):\n"
            "        _lsc = importlib.reload(_lsc)\n"
            "    if hasattr(_lsc, 'get_live_state'):\n"
            "        print(json.dumps(_lsc.get_live_state(), ensure_ascii=False))\n"
            "    else:\n"
            "        print(json.dumps({'ok': False, 'reason': 'no_get_live_state'}))\n"
            "except Exception as _exc:\n"
            "    print(json.dumps({'ok': False, 'error': str(_exc)}))\n"
        )

    def _query_isaac_live_state(self, timeout_s: float = 1.5) -> dict[str, Any] | None:
        """Query live Go2 readiness/playing state from Kit 8227 quietly (supports pre- and post-merge TcpKitClient)."""
        kit = self._get_kit_client(timeout_s=timeout_s)
        get_ls = getattr(kit, "get_live_state", None)
        if callable(get_ls):
            try:
                res = get_ls(timeout_s=timeout_s)
            except TypeError:
                try:
                    res = get_ls()
                except Exception:
                    return None
            except Exception:
                return None
            if isinstance(res, dict):
                if "ready" not in res and isinstance(res.get("result"), dict):
                    return res["result"]
                return res
            return None

        exec_py = getattr(kit, "execute_python", None)
        if callable(exec_py):
            try:
                resp = exec_py(self._build_live_state_snippet(REPO_ROOT), timeout_s=timeout_s)
                if isinstance(resp, dict) and resp.get("status") == "ok":
                    parsed = TcpKitClient._parse_json_output(resp)
                    if isinstance(parsed, dict):
                        return parsed
            except Exception:
                return None
        return None

    def _monitor_isaac_loop(self) -> None:
        initial_delay = min(0.5, self._auto_monitor_interval_s)
        if self._monitor_stop_event.wait(timeout=initial_delay):
            return
        while not self._monitor_stop_event.is_set():
            try:
                self._monitor_isaac_once()
            except Exception:
                pass
            if self._monitor_stop_event.wait(timeout=self._auto_monitor_interval_s):
                break

    def _monitor_isaac_once(self) -> dict[str, Any]:
        """Single quiet probe + auto-switch check for Isaac Sim port 8227."""
        probe = self.probe_isaac_sim(timeout_s=0.25)
        reachable = bool(probe["connected"])
        if not reachable:
            adapter_to_disconnect: Any = None
            with self._lock:
                self._isaac_connected = False
                self._isaac_ready = False
                self._isaac_playing = False
                self._isaac_direct_walk_ready = False
                self._isaac_walk_status = "idle"
                self._auto_switch_attempted_online = False
                launching = self._is_isaac_launching_unlocked()
                cur_ad = self.mission_manager.adapter
                if (
                    getattr(cur_ad, "mode_name", "") == "isaac"
                    and bool(getattr(cur_ad, "_connected", getattr(cur_ad, "connected", False)))
                    and not self._is_mission_active()
                ):
                    adapter_to_disconnect = cur_ad
            if adapter_to_disconnect is not None and callable(getattr(adapter_to_disconnect, "disconnect", None)):
                try:
                    adapter_to_disconnect.disconnect()
                except Exception:
                    pass
            return {
                "connected": False,
                "ready": False,
                "playing": False,
                "launching": launching,
                "auto_switched": False,
            }

        with self._lock:
            self._isaac_connected = True
            self._isaac_launching = False
            self._isaac_launch_started_ts = 0.0
            cur_mode = self.active_mode
            cur_adapter = self.mission_manager.adapter

        ready = False
        playing = False
        direct_walk = False
        cam_port = self._isaac_camera_http_port
        walk_status = self._isaac_walk_status

        if (
            cur_mode == "isaac"
            and getattr(cur_adapter, "mode_name", "") == "isaac"
            and hasattr(cur_adapter, "isaac_ready")
            and self._kit_client is None
        ):
            ready = bool(getattr(cur_adapter, "isaac_ready", False))
            playing = bool(getattr(cur_adapter, "isaac_playing", False))
            direct_walk = bool(getattr(cur_adapter, "direct_walk_ready", ready and playing))
            cam_port = int(getattr(cur_adapter, "camera_http_port", cam_port))
            walk_status = str(getattr(cur_adapter, "walk_status", walk_status))
        else:
            live_state = self._query_isaac_live_state(timeout_s=1.5)
            if isinstance(live_state, dict) and live_state.get("ok") is not False:
                ready = bool(live_state.get("ready", False))
                playing = bool(live_state.get("playing", False))
                direct_walk = bool(live_state.get("direct_walk_ready", ready and playing))
                if live_state.get("camera_http_port") is not None:
                    try:
                        cam_port = int(live_state["camera_http_port"])
                    except (TypeError, ValueError):
                        pass
                if live_state.get("walk_status"):
                    walk_status = str(live_state["walk_status"])
            else:
                isaac_adapter = self._extra_adapters.get("isaac")
                if isaac_adapter is not None and bool(getattr(isaac_adapter, "isaac_ready", False)):
                    ready = True
                    playing = bool(getattr(isaac_adapter, "isaac_playing", True))
                    direct_walk = bool(getattr(isaac_adapter, "direct_walk_ready", True))
                    cam_port = int(getattr(isaac_adapter, "camera_http_port", cam_port))
                    walk_status = str(getattr(isaac_adapter, "walk_status", walk_status))

        with self._lock:
            self._isaac_connected = True
            self._isaac_ready = ready
            self._isaac_playing = playing
            self._isaac_direct_walk_ready = direct_walk
            self._isaac_camera_http_port = cam_port
            self._isaac_walk_status = walk_status
            live_adapter = self.mission_manager.adapter
            live_adapter_mode = getattr(live_adapter, "mode_name", "")
            live_adapter_connected = bool(
                getattr(live_adapter, "_connected", getattr(live_adapter, "connected", False))
            )
            needs_isaac_attach = (
                (self.active_mode == "mock" and not self._user_pinned_mock)
                or (self.active_mode == "isaac" and (live_adapter_mode != "isaac" or not live_adapter_connected))
            )
            should_auto_switch = (
                ready
                and playing
                and needs_isaac_attach
                and not self._auto_switch_attempted_online
                and not self._is_mission_active()
            )

        auto_switched_now = False
        if should_auto_switch:
            with self._lock:
                self._auto_switch_attempted_online = True
            res = self.switch_mode("isaac", actor="system_auto", manual=False)
            if res.get("robot_connected"):
                with self._lock:
                    self._auto_switched = True
                auto_switched_now = True

        return {
            "connected": True,
            "ready": ready,
            "playing": playing,
            "launching": False,
            "auto_switched": auto_switched_now,
        }

    def launch_isaac_sim(self, actor: str | None = None) -> dict[str, Any]:
        """Launch start_factory_v2.bat in a separate visible console if Kit 8227 is not running."""
        user_actor = actor or self.db.get_active_user()["username"]
        probe = self.probe_isaac_sim(timeout_s=0.35)
        if probe["connected"]:
            with self._lock:
                self._isaac_launching = False
                self._isaac_launch_started_ts = 0.0
            return {
                "ok": True,
                "already_running": True,
                "launching": False,
                "message": f"Isaac Sim 6.1 ({self.isaac_port}) уже запущен",
            }

        bat_path = REPO_ROOT / "start_factory_v2.bat"
        with self._lock:
            if self._is_isaac_launching_unlocked():
                return {
                    "ok": True,
                    "already_running": False,
                    "launching": True,
                    "message": "Запускается NVIDIA Isaac Sim 6.1 (Factory V2)…",
                }
            if not bat_path.is_file():
                return {
                    "ok": False,
                    "already_running": False,
                    "launching": False,
                    "message": f"Скрипт запуска не найден: {bat_path}",
                }

            creationflags = getattr(subprocess, "CREATE_NEW_CONSOLE", 0)
            try:
                subprocess.Popen(
                    ["cmd.exe", "/c", str(bat_path)],
                    cwd=str(REPO_ROOT),
                    close_fds=True,
                    creationflags=creationflags,
                )
            except OSError as exc:
                self._isaac_launching = False
                self._isaac_launch_started_ts = 0.0
                return {
                    "ok": False,
                    "already_running": False,
                    "launching": False,
                    "message": f"Не удалось запустить NVIDIA Isaac Sim 6.1: {exc}",
                }

            self._isaac_launching = True
            self._isaac_launch_started_ts = time.monotonic()
            self._user_pinned_mock = False
            self._auto_switch_attempted_online = False

        msg = "Запускается NVIDIA Isaac Sim 6.1 (Factory V2)…"
        self.db.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_ISAAC_LAUNCH",
            message=msg,
            actor=user_actor,
            payload={"script": str(bat_path), "port": self.isaac_port},
            bypass_fault=True,
        )
        return {
            "ok": True,
            "already_running": False,
            "launching": True,
            "message": msg,
        }

    def probe_isaac_sim(self, timeout_s: float = 0.35) -> dict[str, Any]:
        """Non-destructive TCP socket probe to Isaac Sim remote bridge port (8227)."""
        connected = False
        try:
            with socket.create_connection((self.isaac_host, self.isaac_port), timeout=timeout_s):
                connected = True
        except OSError:
            connected = False
        with self._lock:
            self._isaac_connected = connected
            if connected:
                self._isaac_launching = False
                self._isaac_launch_started_ts = 0.0
            else:
                self._isaac_ready = False
                self._isaac_playing = False
                self._isaac_direct_walk_ready = False
        return {
            "connected": connected,
            "host": self.isaac_host,
            "port": self.isaac_port,
            "scene": "factory_v2",
        }

    def _get_kit_client(self, timeout_s: float = 2.5) -> Any:
        """Return active TcpKitClient (injected override, active SimGo2Adapter.kit, or fresh client)."""
        if self._kit_client is not None:
            return self._kit_client
        adapter_kit = getattr(self.mission_manager.adapter, "kit", None)
        if adapter_kit is not None:
            return adapter_kit
        return TcpKitClient(self.isaac_host, self.isaac_port, timeout_s=timeout_s)

    def sync_isaac_instruments(
        self,
        *,
        sim_mode: str = "realistic",
        seed: int | None = None,
        run_index: int = 0,
        readings: dict[str, float] | None = None,
        defects: dict[str, str] | None = None,
        actor: str | None = None,
        timeout_s: float = 12.0,
    ) -> dict[str, Any]:
        """Update mock simulator readings and sync live 3D Isaac Sim scene if Kit 8227 is reachable."""
        if sim_mode not in VALID_MODES:
            raise ValueError(f"Unsupported sim_mode {sim_mode!r}; expected one of {VALID_MODES}")

        user_actor = actor or self.db.get_active_user()["username"]
        resolved_seed = int(secrets.randbelow(899_999) + 100_000) if seed is None else int(seed)
        eff_run_index = int(run_index)

        sim = InstrumentSimulator(
            seed=resolved_seed,
            mode=sim_mode,
            run_index=eff_run_index,
            defects=defects,
        )
        clean_overrides: dict[str, float] | None = None
        if readings:
            clean_overrides = {}
            for inst_id, val in readings.items():
                sim.set_value_override(str(inst_id), float(val))
                clean_overrides[str(inst_id)] = float(val)

        readings_map = sim.get_readings_map()
        anomalies = sim.get_anomalies()

        # Immediately update Mock stand simulator so both Mock and 3D share identical live readings
        self.mock_adapter.reconfigure_simulator(
            seed=resolved_seed,
            mode=sim_mode,
            run_index=eff_run_index,
            defects=defects,
            value_overrides=clean_overrides,
        )

        # Attempt live 3D sync via TcpKitClient using realism-3d's exact live_scene_controller contract
        snippet = TcpKitClient.build_apply_readings_snippet(
            readings_map,
            defects=defects,
            repo_root=REPO_ROOT,
        )
        eff_timeout = max(0.5, float(timeout_s))
        kit = self._get_kit_client(timeout_s=eff_timeout)
        isaac_synced = False
        isaac_result: dict[str, Any] | None = None
        kit_error: str | None = None

        # Fast 0.35 s reachability probe when using a live TcpKitClient so offline Mock fallback stays instant
        can_execute = True
        if self._kit_client is None and isinstance(kit, TcpKitClient):
            probe = self.probe_isaac_sim(timeout_s=0.35)
            if not probe.get("connected"):
                can_execute = False
                kit_error = f"Isaac Sim port {self.isaac_host}:{self.isaac_port} unreachable"

        if can_execute:
            try:
                resp = kit.execute_python(snippet, timeout_s=eff_timeout)
                if isinstance(resp, dict) and resp.get("status") == "ok":
                    parsed = TcpKitClient._parse_json_output(resp)
                    if isinstance(parsed, dict) and parsed.get("ok") is not False:
                        isaac_synced = True
                        isaac_result = parsed
                    else:
                        kit_error = str((parsed or {}).get("error") or "Некорректный ответ live_scene_controller")
                else:
                    kit_error = str((resp or {}).get("error") or getattr(kit, "last_error", None) or "Isaac Sim недоступен")
            except Exception as exc:
                kit_error = str(exc)

        if isaac_synced:
            mode = "isaac"
            updated_analog = int((isaac_result or {}).get("updated_analog", 0))
            updated_digital = int((isaac_result or {}).get("updated_digital", 0))
            updated_count = (updated_analog + updated_digital) or len(readings_map)
            detail = (
                f"Синхронизировано с Isaac Sim 3D ({updated_count} приборов, "
                f"режим {sim_mode}, seed={resolved_seed}, аномалий: {len(anomalies)})"
            )
        else:
            mode = "mock"
            updated_count = len(readings_map)
            detail = (
                f"Isaac Sim ({self.isaac_host}:{self.isaac_port}) недоступен — показания обновлены "
                f"в Mock-стенде ({updated_count} приборов, seed={resolved_seed}, аномалий: {len(anomalies)})"
            )
            if kit_error:
                detail = f"{detail} [{kit_error}]"

        sync_snapshot = {
            "ts": utc_now_iso(),
            "sim_mode": sim_mode,
            "seed": resolved_seed,
            "run_index": eff_run_index,
            "isaac_synced": isaac_synced,
            "mode": mode,
            "updated_count": updated_count,
            "anomalies_count": len(anomalies),
            "anomalies": anomalies,
            "detail": detail,
        }
        with self._lock:
            self._isaac_connected = isaac_synced
            self._last_instrument_sync = sync_snapshot

        self.db.record_event(
            category="operator",
            severity="info",
            code="ISAAC_INSTRUMENTS_SYNCED",
            message=detail,
            actor=user_actor,
            payload={
                "isaac_synced": isaac_synced,
                "mode": mode,
                "sim_mode": sim_mode,
                "seed": resolved_seed,
                "run_index": eff_run_index,
                "updated_count": updated_count,
                "anomalies_count": len(anomalies),
            },
            bypass_fault=True,
        )

        return {
            "ok": True,
            "isaac_synced": isaac_synced,
            "mode": mode,
            "sim_mode": sim_mode,
            "seed": resolved_seed,
            "run_index": eff_run_index,
            "updated_count": updated_count,
            "anomalies": anomalies,
            "detail": detail,
            "isaac_result": isaac_result,
        }

    def control_isaac_worker(
        self,
        *,
        action: str,
        loop: bool = True,
        hold_s: float = 10.5,
        park: bool = True,
        actor: str | None = None,
        timeout_s: float = 8.0,
    ) -> dict[str, Any]:
        """Start or stop live 3D Worker01 patrol in Isaac Sim (with graceful Mock fallback)."""
        act = str(action).strip().lower()
        if act not in ("start", "stop"):
            raise ValueError(f"Unsupported worker action {action!r}; expected 'start' or 'stop'")

        user_actor = actor or self.db.get_active_user()["username"]
        snippet = TcpKitClient.build_worker_patrol_snippet(
            act,
            loop=bool(loop),
            hold_s=float(hold_s),
            park=bool(park),
            repo_root=REPO_ROOT,
        )
        eff_timeout = max(0.5, float(timeout_s))
        kit = self._get_kit_client(timeout_s=eff_timeout)
        isaac_synced = False
        parsed: dict[str, Any] | None = None
        kit_error: str | None = None

        can_execute = True
        if self._kit_client is None and isinstance(kit, TcpKitClient):
            probe = self.probe_isaac_sim(timeout_s=0.35)
            if not probe.get("connected"):
                can_execute = False
                kit_error = f"Isaac Sim port {self.isaac_host}:{self.isaac_port} unreachable"

        if can_execute:
            try:
                resp = kit.execute_python(snippet, timeout_s=eff_timeout)
                if isinstance(resp, dict) and resp.get("status") == "ok":
                    out = TcpKitClient._parse_json_output(resp)
                    if isinstance(out, dict) and out.get("ok") is not False:
                        isaac_synced = True
                        parsed = out
                    else:
                        kit_error = str((out or {}).get("error") or "Некорректный ответ контроллера рабочего")
                else:
                    kit_error = str((resp or {}).get("error") or getattr(kit, "last_error", None) or "Isaac Sim недоступен")
            except Exception as exc:
                kit_error = str(exc)

        if isaac_synced:
            mode = "isaac"
            running = bool((parsed or {}).get("running", act == "start"))
            phase = (parsed or {}).get("phase")
            clip = (parsed or {}).get("clip")
            position = (parsed or {}).get("position")
            detail = (
                f"Ходьба рабочего в 3D-сцене Isaac Sim запущена (цикл={bool(loop)}, пауза {float(hold_s):.1f} с)"
                if running
                else "Рабочий в 3D-сцене Isaac Sim остановлен и возвращён в зону ожидания"
            )
        else:
            mode = "mock"
            running = act == "start"
            phase = "mock_crossing" if running else "mock_parked"
            clip = "Walk" if running else "Idle"
            position = [5.0, 3.78, 0.0] if running else None
            if running:
                self.mock_adapter.inject_fault("human_obstacle", {"xy": (5.0, 3.78), "clears_after_s": None})
            else:
                self.mock_adapter.inject_fault("clear_obstacle")
            detail = (
                "Isaac Sim недоступен — патруль рабочего активирован в автономном стенде Mock"
                if running
                else "Isaac Sim недоступен — рабочий остановлен в автономном стенде Mock"
            )
            if kit_error:
                detail = f"{detail} [{kit_error}]"

        worker_snapshot = {
            "running": running,
            "loop": bool(loop),
            "hold_s": float(hold_s),
            "isaac_synced": isaac_synced,
            "mode": mode,
            "phase": phase,
            "clip": clip,
            "position": position,
            "updated_at": utc_now_iso(),
        }
        with self._lock:
            self._isaac_connected = isaac_synced
            self._worker_state = worker_snapshot

        self.db.record_event(
            category="operator",
            severity="info",
            code="ISAAC_WORKER_START" if running else "ISAAC_WORKER_STOP",
            message=detail,
            actor=user_actor,
            payload={
                "action": act,
                "running": running,
                "isaac_synced": isaac_synced,
                "mode": mode,
                "loop": bool(loop),
                "hold_s": float(hold_s),
            },
            bypass_fault=True,
        )

        return {
            "ok": True,
            "action": act,
            "running": running,
            "isaac_synced": isaac_synced,
            "mode": mode,
            "loop": bool(loop),
            "hold_s": float(hold_s),
            "phase": phase,
            "clip": clip,
            "position": position,
            "detail": detail,
        }

    def get_isaac_status(self) -> dict[str, Any]:
        """Return live Isaac Sim connection, readiness, worker patrol, and last instrument sync status."""
        status = self.get_status()
        isaac_block = dict(status["isaac_sim"])
        isaac_block["active_mode"] = status["active_mode"]
        return isaac_block

    def _auto_sync_mission_instruments(
        self,
        *,
        sim_mode: str,
        seed: int,
        run_index: int = 0,
        readings: dict[str, float] | None = None,
        defects: dict[str, str] | None = None,
    ) -> dict[str, Any] | None:
        """Auto-sync mission readings to live 3D Isaac Sim whenever active_mode == 'isaac'."""
        with self._lock:
            is_isaac = (
                self.active_mode == "isaac"
                or getattr(self.mission_manager.adapter, "mode_name", "") == "isaac"
            )
            if not is_isaac:
                return None
        return self.sync_isaac_instruments(
            sim_mode=sim_mode,
            seed=seed,
            run_index=run_index,
            readings=readings,
            defects=defects,
            timeout_s=12.0,
        )

    def _auto_control_worker_patrol(
        self,
        *,
        action: str,
        loop: bool = True,
        hold_s: float = 10.5,
        park: bool = True,
        only_if_running: bool = False,
    ) -> dict[str, Any] | None:
        """Auto-start/stop 3D Worker01 patrol when active_mode == 'isaac'."""
        with self._lock:
            is_isaac = (
                self.active_mode == "isaac"
                or getattr(self.mission_manager.adapter, "mode_name", "") == "isaac"
            )
            if not is_isaac:
                return None
            if only_if_running and not self._worker_state.get("running", False):
                return None
        return self.control_isaac_worker(
            action=action,
            loop=loop,
            hold_s=hold_s,
            park=park,
            timeout_s=8.0,
        )

    def _proc_running(self, proc: subprocess.Popen[Any] | None) -> bool:
        return proc is not None and proc.poll() is None

    def _terminate_proc(self, proc: subprocess.Popen[Any] | None) -> None:
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _spawn_logged_process(
        self,
        cmd: list[str],
        log_path: Path,
        creationflags: int,
    ) -> tuple[subprocess.Popen[Any] | None, str | None]:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        fh = None
        try:
            fh = open(log_path, "wb")
            proc = subprocess.Popen(
                cmd,
                stdout=fh,
                stderr=subprocess.STDOUT,
                creationflags=creationflags,
            )
            return proc, None
        except OSError as exc:
            logger.warning("Failed to launch WSL2 process %s: %s", cmd, exc)
            return None, str(exc)
        finally:
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass

    def _collect_proc_diagnostics(
        self,
        name: str,
        proc: subprocess.Popen[Any] | None,
        log_path: Path | None,
        spawn_error: str | None,
    ) -> dict[str, Any]:
        info: dict[str, Any] = {}
        if spawn_error:
            info["spawn_error"] = spawn_error
        if proc is not None:
            rc = proc.poll()
            if rc is not None:
                info["returncode"] = rc
        tail = _read_log_tail(log_path)
        if not tail and proc is not None and getattr(proc, "stderr", None) is not None:
            try:
                raw_err = proc.stderr.read()
                if isinstance(raw_err, bytes):
                    tail = raw_err.decode("utf-8", errors="replace").strip()[-1200:]
                elif isinstance(raw_err, str):
                    tail = raw_err.strip()[-1200:]
            except Exception:
                pass
        if tail:
            info["log_tail"] = tail
        if not info:
            info["reason"] = f"{name} не запущен"
        return info

    def start_ros2_stack(
        self,
        actor: str | None = None,
        mode: str = "navigation",
        liveness_wait_s: float | None = None,
    ) -> dict[str, Any]:
        """Launch WSL2 Go2 relay + Nav2 (Factory V2, domain 45) headlessly without console windows."""
        if mode not in VALID_ROS2_MODES:
            raise ValueError(
                f"Unsupported ROS 2 mode: {mode!r} (expected one of {', '.join(VALID_ROS2_MODES)})"
            )
        user_actor = actor or self.db.get_active_user()["username"]
        wait_s = self.liveness_wait_s if liveness_wait_s is None else max(0.0, float(liveness_wait_s))

        with self._lock:
            if not self._wsl_available:
                msg = "WSL2 недоступен на данной системе"
                self._ros2_last_message = msg
                self._ros2_last_diagnostics = {"wsl": "wsl.exe not found in PATH"}
                return {
                    "ok": False,
                    "wsl_available": False,
                    "relay_running": False,
                    "nav2_running": False,
                    "mode": mode,
                    "ros2_mode": None,
                    "domain_wsl": self.ros2_domain_wsl,
                    "message": msg,
                    "diagnostics": dict(self._ros2_last_diagnostics),
                }

            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            wsl_repo = _win_to_wsl_path(REPO_ROOT)
            wsl_win_python = _win_to_wsl_path(Path(sys.executable))

            relay_spawn_error: str | None = None
            nav2_spawn_error: str | None = None
            launched_any = False

            if not self._proc_running(self._relay_proc):
                relay_script = REPO_ROOT / "tools" / "ros" / "wsl_go2_relay.py"
                if relay_script.is_file():
                    self._relay_log_path = self._log_dir / "ros2_relay.log"
                    cmd_relay = [
                        "wsl.exe",
                        "-d",
                        "Ubuntu-22.04",
                        "bash",
                        "-lc",
                        f"source /opt/ros/humble/setup.bash && cd '{wsl_repo}' && "
                        f"python3 tools/ros/wsl_go2_relay.py "
                        f"--kit-domain 44 --wsl-domain {self.ros2_domain_wsl} "
                        f"--camera --windows-python '{wsl_win_python}'",
                    ]
                    self._relay_proc, relay_spawn_error = self._spawn_logged_process(
                        cmd_relay, self._relay_log_path, flags
                    )
                    launched_any = True
                else:
                    relay_spawn_error = f"Скрипт не найден: {relay_script}"

            # If Nav2 is already running in a different mode (e.g. navigation -> mapping), restart it cleanly
            if self._proc_running(self._nav2_proc) and self._ros2_mode != mode:
                self._terminate_proc(self._nav2_proc)
                self._nav2_proc = None

            if not self._proc_running(self._nav2_proc):
                nav2_script = REPO_ROOT / "tools" / "ros" / "go2_nav2.sh"
                if nav2_script.is_file():
                    self._nav2_log_path = self._log_dir / "ros2_nav2.log"
                    cmd_nav2 = [
                        "wsl.exe",
                        "-d",
                        "Ubuntu-22.04",
                        "bash",
                        "-lc",
                        f"source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID={self.ros2_domain_wsl} && "
                        f"cd '{wsl_repo}' && bash tools/ros/go2_nav2.sh --site factory_v2 {mode}",
                    ]
                    self._nav2_proc, nav2_spawn_error = self._spawn_logged_process(
                        cmd_nav2, self._nav2_log_path, flags
                    )
                    launched_any = True
                else:
                    nav2_spawn_error = f"Скрипт не найден: {nav2_script}"

            if launched_any and wait_s > 0.0:
                time.sleep(wait_s)

            relay_up = self._proc_running(self._relay_proc)
            nav2_up = self._proc_running(self._nav2_proc)

            diagnostics: dict[str, Any] = {}
            if not relay_up:
                diagnostics["relay"] = self._collect_proc_diagnostics(
                    "wsl_go2_relay", self._relay_proc, self._relay_log_path, relay_spawn_error
                )
            if not nav2_up:
                diagnostics["nav2"] = self._collect_proc_diagnostics(
                    "go2_nav2", self._nav2_proc, self._nav2_log_path, nav2_spawn_error
                )

            ok = relay_up and nav2_up
            mode_ru = "картирования (SLAM)" if mode == "mapping" else "навигации (Nav2)"
            if ok:
                self._ros2_mode = mode
                message = f"Стек ROS 2 запущен в режиме {mode_ru}, domain {self.ros2_domain_wsl}"
            else:
                self._ros2_mode = mode if (relay_up or nav2_up) else None
                failed_parts = []
                if not relay_up:
                    rc = diagnostics.get("relay", {}).get("returncode")
                    failed_parts.append(f"relay (код {rc})" if rc is not None else "relay")
                if not nav2_up:
                    rc = diagnostics.get("nav2", {}).get("returncode")
                    failed_parts.append(f"nav2 (код {rc})" if rc is not None else "nav2")
                detail_tail = (
                    diagnostics.get("nav2", {}).get("log_tail")
                    or diagnostics.get("relay", {}).get("log_tail")
                    or diagnostics.get("nav2", {}).get("spawn_error")
                    or diagnostics.get("relay", {}).get("spawn_error")
                    or ""
                )
                snippet = f": {detail_tail.splitlines()[-1][:160]}" if detail_tail else ""
                message = (
                    f"Стек ROS 2 ({mode_ru}) запустился с ошибкой — завершились процессы: "
                    f"{', '.join(failed_parts)}{snippet}"
                )

            self._ros2_last_message = message
            self._ros2_last_diagnostics = diagnostics
            active_ros2_mode = self._ros2_mode

        self.db.record_event(
            category="operator",
            severity="info" if ok else "warning",
            code="OPERATOR_ROS2_START",
            message=message,
            actor=user_actor,
            payload={
                "ok": ok,
                "mode": mode,
                "relay_running": relay_up,
                "nav2_running": nav2_up,
                "diagnostics": diagnostics,
            },
            bypass_fault=True,
        )
        return {
            "ok": ok,
            "wsl_available": True,
            "relay_running": relay_up,
            "nav2_running": nav2_up,
            "mode": mode,
            "ros2_mode": active_ros2_mode,
            "domain_wsl": self.ros2_domain_wsl,
            "message": message,
            "diagnostics": diagnostics,
        }

    def stop_ros2_stack(self, actor: str | None = None) -> dict[str, Any]:
        """Gracefully terminate headless WSL2 relay & Nav2 subprocesses."""
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            for attr in ("_nav2_proc", "_relay_proc"):
                proc = getattr(self, attr)
                self._terminate_proc(proc)
                setattr(self, attr, None)
            self._ros2_mode = None
            self._ros2_last_message = "Стек ROS 2 Nav2 (WSL2) остановлен"
            self._ros2_last_diagnostics = {}
        self.db.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_ROS2_STOP",
            message="Остановка фонового стека ROS 2 Nav2 (WSL2)",
            actor=user_actor,
            bypass_fault=True,
        )
        return {
            "ok": True,
            "wsl_available": self._wsl_available,
            "relay_running": False,
            "nav2_running": False,
            "mode": None,
            "ros2_mode": None,
            "domain_wsl": self.ros2_domain_wsl,
            "message": "Стек ROS 2 Nav2 (WSL2) остановлен",
        }

    def switch_mode(
        self,
        mode: str,
        actor: str | None = None,
        *,
        manual: bool = False,
    ) -> dict[str, Any]:
        if mode not in ("mock", "isaac", "real_go2_edu"):
            raise ValueError(f"Unsupported mode: {mode!r}")
        user_actor = actor or self.db.get_active_user()["username"]
        note = ""
        connected = False

        with self._lock:
            prev_adapter = self.mission_manager.adapter
            if mode == "mock":
                if (
                    prev_adapter is not self.mock_adapter
                    and getattr(prev_adapter, "mode_name", "") == "isaac"
                    and callable(getattr(prev_adapter, "disconnect", None))
                ):
                    try:
                        prev_adapter.disconnect()
                    except Exception:
                        pass
                self.mission_manager.set_adapter(self.mock_adapter)
                self.mock_adapter.connect()
                connected = True
                if manual:
                    self._user_pinned_mock = True
                self._auto_switched = False
                note = "Активирован автономный демонстрационный стенд (MockGo2Adapter)"
            elif mode == "isaac":
                self._user_pinned_mock = False
                probe = self.probe_isaac_sim()
                adapter = self._load_optional_adapter("isaac")
                if adapter is not None:
                    self.mission_manager.set_adapter(adapter)
                    connected = bool(adapter.connect()) if probe["connected"] else False
                    if connected:
                        self._isaac_connected = True
                        self._isaac_launching = False
                        self._isaac_launch_started_ts = 0.0
                        self._isaac_ready = bool(getattr(adapter, "isaac_ready", self._isaac_ready))
                        self._isaac_playing = bool(getattr(adapter, "isaac_playing", self._isaac_playing))
                        if hasattr(adapter, "direct_walk_ready"):
                            self._isaac_direct_walk_ready = bool(getattr(adapter, "direct_walk_ready"))
                        else:
                            self._isaac_direct_walk_ready = bool(self._isaac_ready or True)
                        self._isaac_camera_http_port = int(
                            getattr(adapter, "camera_http_port", self._isaac_camera_http_port)
                        )
                        self._isaac_walk_status = str(
                            getattr(adapter, "walk_status", self._isaac_walk_status)
                        )
                        if manual:
                            self._auto_switched = False
                        nav2_ready = bool(getattr(adapter, "nav2_available", False))
                        note = (
                            "Подключено к живому Isaac Sim 6.1 (ROS 2 Nav2 + живая 3D PTZ-камера)"
                            if nav2_ready
                            else "Подключено к живому Isaac Sim 6.1 (прямая походка robot_lab + живая 3D PTZ-камера)"
                        )
                    else:
                        self._isaac_ready = False
                        self._isaac_playing = False
                        self._isaac_direct_walk_ready = False
                        note = f"Профиль Isaac Sim выбран, но Kit (порт {self.isaac_port}) не отвечает"
                else:
                    # Keep mock adapter underneath so telemetry stays safe while mode flag reflects choice
                    connected = False
                    err_suffix = f": {self._last_adapter_error}" if self._last_adapter_error else ""
                    note = f"Профиль Isaac Sim выбран, но не удалось загрузить SimGo2Adapter{err_suffix}"
            elif mode == "real_go2_edu":
                adapter = self._load_optional_adapter("real_go2_edu")
                if adapter is not None:
                    self.mission_manager.set_adapter(adapter)
                    connected = bool(adapter.connect())
                    note = "Профиль Unitree Go2 EDU активирован (Sim-to-Real HAL)"
                else:
                    connected = False
                    err_suffix = f": {self._last_adapter_error}" if self._last_adapter_error else ""
                    note = f"Профиль Unitree Go2 EDU выбран (перспективный режим Sim-to-Real, робот не в сети){err_suffix}"
            self.active_mode = mode

        self.db.update_settings({"active_mode": mode}, actor=user_actor)
        is_auto = (not manual) and user_actor == "system_auto"
        self.db.record_event(
            category="system" if is_auto else "operator",
            severity="info",
            code="SYSTEM_AUTO_MODE_SWITCH" if is_auto else "OPERATOR_MODE_SWITCH",
            message=(
                f"Автоматическое переключение в режим '{mode}': {note}"
                if is_auto
                else f"Режим работы переключён на '{mode}': {note}"
            ),
            actor=user_actor,
            payload={"mode": mode, "connected": connected, "manual": manual, "auto_switched": is_auto},
            bypass_fault=True,
        )
        return {
            "ok": True,
            "active_mode": mode,
            "robot_connected": connected,
            "message": note,
        }

    def _load_optional_adapter(self, mode: str) -> RobotHAL | None:
        if mode in self._extra_adapters:
            cached = self._extra_adapters[mode]
            if mode == "isaac":
                cfg = getattr(cached, "cfg", None)
                if (
                    cfg is not None
                    and getattr(cfg, "isaac_host", None) == self.isaac_host
                    and getattr(cfg, "isaac_port", None) == self.isaac_port
                    and getattr(cfg, "ros_domain_wsl", None) == self.ros2_domain_wsl
                ):
                    return cached
            else:
                return cached
        try:
            if mode == "isaac":
                from adapters.sim_go2 import SimGo2Adapter, SimGo2Config

                inst = SimGo2Adapter(
                    SimGo2Config(
                        isaac_host=self.isaac_host,
                        isaac_port=self.isaac_port,
                        ros_domain_wsl=self.ros2_domain_wsl,
                    )
                )
                self._extra_adapters[mode] = inst
                self._last_adapter_error = None
                return inst
            if mode == "real_go2_edu":
                from adapters.real_go2_edu import RealGo2EduAdapter

                inst = RealGo2EduAdapter()
                self._extra_adapters[mode] = inst
                self._last_adapter_error = None
                return inst
        except Exception as exc:
            self._last_adapter_error = f"{type(exc).__name__}: {exc}"
            logger.exception("Failed to load optional adapter %r", mode)
            return None
        return None

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            relay_up = self._proc_running(self._relay_proc)
            nav2_up = self._proc_running(self._nav2_proc)
            active_ros2_mode = self._ros2_mode if (relay_up or nav2_up) else None
            if active_ros2_mode is None and self._ros2_mode is not None:
                self._ros2_mode = None
            ros2_message = self._ros2_last_message
            if active_ros2_mode == "mapping" and nav2_up:
                ros2_message = "Картирование (SLAM)"
            elif active_ros2_mode == "navigation" and nav2_up:
                ros2_message = "Навигация (Nav2)"
            mode = self.active_mode
            isaac_conn = self._isaac_connected
            isaac_ready = self._isaac_ready if isaac_conn else False
            isaac_playing = self._isaac_playing if isaac_conn else False
            isaac_launching = False if isaac_conn else self._is_isaac_launching_unlocked()
            direct_walk_ready = self._isaac_direct_walk_ready if isaac_conn else False
            camera_http_port = self._isaac_camera_http_port
            walk_status = self._isaac_walk_status if isaac_conn else "idle"
            user_pinned_mock = self._user_pinned_mock
            auto_switched = self._auto_switched
            last_adapter_err = self._last_adapter_error
            worker_state = dict(self._worker_state)
            last_sync = dict(self._last_instrument_sync) if self._last_instrument_sync else None

        adapter = self.mission_manager.adapter
        if isaac_conn and getattr(adapter, "mode_name", "") == "isaac":
            isaac_ready = bool(getattr(adapter, "isaac_ready", isaac_ready))
            isaac_playing = bool(getattr(adapter, "isaac_playing", isaac_playing))
            direct_walk_ready = bool(getattr(adapter, "direct_walk_ready", direct_walk_ready))
            camera_http_port = int(getattr(adapter, "camera_http_port", camera_http_port))
            walk_status = str(getattr(adapter, "walk_status", walk_status))

        telem = adapter.get_telemetry()
        if mode == "mock":
            robot_conn = bool(telem.connected)
        elif mode == "isaac":
            robot_conn = bool(isaac_conn and getattr(adapter, "mode_name", "") == "isaac" and telem.connected)
        else:
            robot_conn = bool(telem.connected and mode == getattr(adapter, "mode_name", ""))
        return {
            "backend": {"ok": True, "version": BACKEND_VERSION},
            "cv": get_cv_runtime_stats(),
            "isaac_sim": {
                "connected": isaac_conn,
                "ready": isaac_ready,
                "playing": isaac_playing,
                "launching": isaac_launching,
                "direct_walk_ready": direct_walk_ready,
                "camera_http_port": camera_http_port,
                "walk_status": walk_status,
                "user_pinned_mock": user_pinned_mock,
                "auto_switched": auto_switched,
                "host": self.isaac_host,
                "port": self.isaac_port,
                "scene": "factory_v2",
                "message": last_adapter_err,
                "worker": worker_state,
                "last_sync": last_sync,
            },
            "ros2_nav2": {
                "wsl_available": self._wsl_available,
                "relay_running": relay_up,
                "nav2_running": nav2_up,
                "ros2_mode": active_ros2_mode,
                "domain_wsl": self.ros2_domain_wsl,
                "message": ros2_message,
            },
            "active_mode": mode,
            "robot_connected": robot_conn,
            "ui_link_up": self.mission_manager.faults.ui_link_up,
            "outbox_pending": self.mission_manager.outbox.pending_count(),
            "db_ok": self.db.health_check(),
            "active_user": self.db.get_active_user(),
        }

    def shutdown(self) -> None:
        self._monitor_stop_event.set()
        mon = self._monitor_thread
        if mon is not None and mon.is_alive():
            mon.join(timeout=2.0)
        with self._lock:
            isaac_adapter = self._extra_adapters.get("isaac")
            if isaac_adapter is not None and callable(getattr(isaac_adapter, "disconnect", None)):
                try:
                    isaac_adapter.disconnect()
                except Exception:
                    pass
            for attr in ("_nav2_proc", "_relay_proc"):
                proc = getattr(self, attr)
                if proc is not None and proc.poll() is None:
                    try:
                        proc.terminate()
                    except Exception:
                        pass
                setattr(self, attr, None)
            self._ros2_mode = None
