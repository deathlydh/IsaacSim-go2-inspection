"""Zero-CLI System Manager: Isaac Sim 8227 probe, headless WSL2 ROS 2 stack, and HAL profile switcher."""
from __future__ import annotations

import logging
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import threading
import time
from typing import Any

from adapters.base import RobotHAL
from adapters.mock_go2 import MockGo2Adapter
from backend.database import DataService
from mission.manager import MissionManager, get_cv_runtime_stats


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
    ) -> None:
        self.db = db
        self.mission_manager = mission_manager
        self.mock_adapter = mock_adapter
        self._lock = threading.RLock()

        settings = db.get_settings()
        self.active_mode: str = str(settings.get("active_mode", "mock"))
        if self.active_mode not in ("mock", "isaac", "real_go2_edu"):
            self.active_mode = "mock"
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

    @staticmethod
    def _detect_wsl() -> bool:
        return shutil.which("wsl.exe") is not None or shutil.which("wsl") is not None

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
        return {
            "connected": connected,
            "host": self.isaac_host,
            "port": self.isaac_port,
            "scene": "factory_v2",
        }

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

    def switch_mode(self, mode: str, actor: str | None = None) -> dict[str, Any]:
        if mode not in ("mock", "isaac", "real_go2_edu"):
            raise ValueError(f"Unsupported mode: {mode!r}")
        user_actor = actor or self.db.get_active_user()["username"]
        note = ""
        connected = False

        with self._lock:
            if mode == "mock":
                self.mission_manager.set_adapter(self.mock_adapter)
                self.mock_adapter.connect()
                connected = True
                note = "Активирован автономный демонстрационный стенд (MockGo2Adapter)"
            elif mode == "isaac":
                probe = self.probe_isaac_sim()
                adapter = self._load_optional_adapter("isaac")
                if adapter is not None:
                    self.mission_manager.set_adapter(adapter)
                    connected = bool(adapter.connect()) if probe["connected"] else False
                    if connected:
                        nav2_ready = bool(getattr(adapter, "nav2_available", False))
                        note = (
                            f"Подключено к NVIDIA Isaac Sim 6.1 ({self.isaac_port}) + ROS 2 Nav2"
                            if nav2_ready
                            else f"Подключено к NVIDIA Isaac Sim 6.1 ({self.isaac_port}); ROS 2 Nav2 ожидает запуска"
                        )
                    else:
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
        self.db.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_MODE_SWITCH",
            message=f"Режим работы переключён на '{mode}': {note}",
            actor=user_actor,
            payload={"mode": mode, "connected": connected},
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
            last_adapter_err = self._last_adapter_error
        telem = self.mission_manager.adapter.get_telemetry()
        if mode == "mock":
            robot_conn = bool(telem.connected)
        elif mode == "isaac":
            robot_conn = bool(telem.connected or isaac_conn)
        else:
            robot_conn = bool(telem.connected and mode == getattr(self.mission_manager.adapter, "mode_name", ""))
        return {
            "backend": {"ok": True, "version": BACKEND_VERSION},
            "cv": get_cv_runtime_stats(),
            "isaac_sim": {
                "connected": isaac_conn,
                "host": self.isaac_host,
                "port": self.isaac_port,
                "scene": "factory_v2",
                "message": last_adapter_err,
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
        with self._lock:
            for attr in ("_nav2_proc", "_relay_proc"):
                proc = getattr(self, attr)
                if proc is not None and proc.poll() is None:
                    try:
                        proc.terminate()
                    except Exception:
                        pass
                setattr(self, attr, None)
            self._ros2_mode = None
