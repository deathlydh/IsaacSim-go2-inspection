"""Zero-CLI System Manager: Isaac Sim 8227 probe, headless WSL2 ROS 2 stack, and HAL profile switcher."""
from __future__ import annotations

import os
from pathlib import Path
import shutil
import socket
import subprocess
import threading
from typing import Any

from adapters.base import RobotHAL
from adapters.mock_go2 import MockGo2Adapter
from backend.database import DataService
from mission.manager import MissionManager, get_cv_runtime_stats


REPO_ROOT = Path(__file__).resolve().parent.parent
BACKEND_VERSION = "3.0.0"


def _win_to_wsl_path(p: Path) -> str:
    resolved = str(p.resolve()).replace("\\", "/")
    if len(resolved) >= 2 and resolved[1] == ":":
        drive = resolved[0].lower()
        return f"/mnt/{drive}{resolved[2:]}"
    return resolved


class SystemManager:
    """Manages robot HAL profiles, Isaac Sim probing, and headless WSL2 ROS 2 processes."""

    def __init__(
        self,
        db: DataService,
        mission_manager: MissionManager,
        mock_adapter: MockGo2Adapter,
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

        self._isaac_connected: bool = False
        self._relay_proc: subprocess.Popen[Any] | None = None
        self._nav2_proc: subprocess.Popen[Any] | None = None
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

    def start_ros2_stack(self, actor: str | None = None) -> dict[str, Any]:
        """Launch WSL2 Go2 relay + Nav2 (Factory V2, domain 45) headlessly without console windows."""
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            if not self._wsl_available:
                return {
                    "ok": False,
                    "wsl_available": False,
                    "relay_running": False,
                    "nav2_running": False,
                    "message": "WSL2 недоступен на данной системе",
                }
            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            wsl_repo = _win_to_wsl_path(REPO_ROOT)

            if not self._proc_running(self._relay_proc):
                relay_script = REPO_ROOT / "tools" / "ros" / "wsl_go2_relay.py"
                if relay_script.is_file():
                    cmd_relay = [
                        "wsl.exe",
                        "-d",
                        "Ubuntu-22.04",
                        "bash",
                        "-lc",
                        f"source /opt/ros/humble/setup.bash && cd '{wsl_repo}' && python3 tools/ros/wsl_go2_relay.py",
                    ]
                    try:
                        self._relay_proc = subprocess.Popen(
                            cmd_relay,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            creationflags=flags,
                        )
                    except OSError:
                        self._relay_proc = None

            if not self._proc_running(self._nav2_proc):
                nav2_script = REPO_ROOT / "tools" / "ros" / "go2_nav2.sh"
                if nav2_script.is_file():
                    cmd_nav2 = [
                        "wsl.exe",
                        "-d",
                        "Ubuntu-22.04",
                        "bash",
                        "-lc",
                        f"source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID={self.ros2_domain_wsl} && "
                        f"cd '{wsl_repo}' && bash tools/ros/go2_nav2.sh --site factory_v2",
                    ]
                    try:
                        self._nav2_proc = subprocess.Popen(
                            cmd_nav2,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            creationflags=flags,
                        )
                    except OSError:
                        self._nav2_proc = None

            relay_up = self._proc_running(self._relay_proc)
            nav2_up = self._proc_running(self._nav2_proc)

        self.db.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_ROS2_START",
            message=f"Запуск фонового стека ROS 2 Nav2 (WSL2, domain {self.ros2_domain_wsl})",
            actor=user_actor,
            payload={"relay_running": relay_up, "nav2_running": nav2_up},
            bypass_fault=True,
        )
        return {
            "ok": True,
            "wsl_available": True,
            "relay_running": relay_up,
            "nav2_running": nav2_up,
            "domain_wsl": self.ros2_domain_wsl,
        }

    def stop_ros2_stack(self, actor: str | None = None) -> dict[str, Any]:
        """Gracefully terminate headless WSL2 relay & Nav2 subprocesses."""
        user_actor = actor or self.db.get_active_user()["username"]
        with self._lock:
            for attr in ("_nav2_proc", "_relay_proc"):
                proc = getattr(self, attr)
                if proc is not None and proc.poll() is None:
                    try:
                        proc.terminate()
                        proc.wait(timeout=2.0)
                    except Exception:
                        try:
                            proc.kill()
                        except Exception:
                            pass
                setattr(self, attr, None)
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
            "domain_wsl": self.ros2_domain_wsl,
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
                    note = (
                        "Подключено к NVIDIA Isaac Sim 6.1 (8227)"
                        if connected
                        else "Профиль Isaac Sim выбран, но Kit (порт 8227) не отвечает"
                    )
                else:
                    # Keep mock adapter underneath so telemetry stays safe while mode flag reflects choice
                    connected = False
                    note = "Профиль Isaac Sim выбран (SimGo2Adapter ожидает интеграции или запуска Isaac Sim 8227)"
            elif mode == "real_go2_edu":
                adapter = self._load_optional_adapter("real_go2_edu")
                if adapter is not None:
                    self.mission_manager.set_adapter(adapter)
                    connected = bool(adapter.connect())
                    note = "Профиль Unitree Go2 EDU активирован (Sim-to-Real HAL)"
                else:
                    connected = False
                    note = "Профиль Unitree Go2 EDU выбран (перспективный режим Sim-to-Real, робот не в сети)"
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
            return self._extra_adapters[mode]
        try:
            if mode == "isaac":
                from adapters.sim_go2 import SimGo2Adapter  # type: ignore

                inst = SimGo2Adapter(host=self.isaac_host, port=self.isaac_port)
                self._extra_adapters[mode] = inst
                return inst
            if mode == "real_go2_edu":
                from adapters.real_go2_edu import RealGo2EduAdapter  # type: ignore

                inst = RealGo2EduAdapter()
                self._extra_adapters[mode] = inst
                return inst
        except Exception:
            return None
        return None

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            relay_up = self._proc_running(self._relay_proc)
            nav2_up = self._proc_running(self._nav2_proc)
            mode = self.active_mode
            isaac_conn = self._isaac_connected
        telem = self.mission_manager.adapter.get_telemetry()
        robot_conn = bool(telem.connected) if mode == "mock" else (isaac_conn if mode == "isaac" else bool(telem.connected and mode == getattr(self.mission_manager.adapter, "mode_name", "")))
        return {
            "backend": {"ok": True, "version": BACKEND_VERSION},
            "cv": get_cv_runtime_stats(),
            "isaac_sim": {
                "connected": isaac_conn,
                "host": self.isaac_host,
                "port": self.isaac_port,
                "scene": "factory_v2",
            },
            "ros2_nav2": {
                "wsl_available": self._wsl_available,
                "relay_running": relay_up,
                "nav2_running": nav2_up,
                "domain_wsl": self.ros2_domain_wsl,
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
