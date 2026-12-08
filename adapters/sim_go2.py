"""Isaac Sim 6.1 + ROS 2 Humble Nav2 RobotHAL adapter for Factory V2.

Bridges ``MissionManager`` to:
- Live Isaac Sim Python Server (port 8227) via pluggable ``kit_client``
- WSL2 ROS 2 Humble Nav2 (``ROS_DOMAIN_ID=45``) via pluggable ``nav2_client``
- ``MotionSafetySupervisor`` (1.0 m obstacle stop, 10.0 s wait -> bypass reroute,
  localization loss watchdog, cmd_vel watchdog, latched E-STOP)
- ``BatterySimulator`` (realistic drain, return <= 20%, dock at [-12.0, -8.3], charge >= 85%)
- Front camera RGB frame capture via ``camera_client`` / ``BackendFrameClient``

Never connects to live Isaac Sim in ``__init__``; reports structured offline errors
gracefully if Kit or WSL2 Nav2 is unavailable.
"""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import base64
import heapq
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Sequence
import urllib.parse

import numpy as np

from adapters.base import CapturedFrame, NavigationResult, RobotHAL, RobotPose, RobotTelemetry
from adapters.battery_sim import BatteryConfig, BatterySimulator

ROOT = Path(__file__).resolve().parents[1]
ROS_DIR = str(ROOT / "tools/ros")
ISAAC_DIR = str(ROOT / "tools/isaac")
for _d in (ROS_DIR, ISAAC_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from camera_ros_bridge import BackendFrameClient, decode_image_bytes, encode_jpeg  # noqa: E402
from obstacle_supervisor import MotionSafetySupervisor, SupervisorConfig  # noqa: E402


DEFAULT_CALIBRATION = ROOT / "sites/factory_v2/nav2/nav2_calibration.json"
DEFAULT_SITE = ROOT / "sites/factory_v2/site.json"
DEFAULT_CAMERA_HTTP_PORT = 8765
_LIVE_CTRL_EXPECTED_REV = 2


@dataclass
class SimGo2Config:
    isaac_host: str = "127.0.0.1"
    isaac_port: int = 8227
    ros_domain_kit: int = 44
    ros_domain_wsl: int = 45
    wsl_distro: str = "Ubuntu-22.04"
    calibration_path: Path = DEFAULT_CALIBRATION
    site_path: Path = DEFAULT_SITE
    camera_http_url: str | None = "http://127.0.0.1:8765"
    camera_http_port: int = DEFAULT_CAMERA_HTTP_PORT
    camera_http_timeout_s: float = 1.0
    backend_url: str | None = None
    probe_timeout_s: float = 1.5
    step_dt_s: float = 0.25
    telemetry_poll_hz: float = 4.0
    walk_max_speed_mps: float = 0.48
    walk_pos_tol_m: float = 0.22
    walk_yaw_tol_deg: float = 6.0
    stabilize_s: float | None = None


class TcpKitClient:
    """Live TCP client for Isaac Sim's ``isaacsim.code_editor.python_server`` (port 8227).

    Wire protocol (matching ``isaacsim_send.py``):
      1. Connect TCP socket to ``(host, port)`` with timeout.
      2. ``sendall(python_code.encode("utf-8"))`` + ``shutdown(socket.SHUT_WR)``.
      3. Read JSON response until EOF (``{"status": "ok"|"error", "output": ..., "error": ...}``).

    Strictly read-only with respect to USD stage, timeline, and render-product lifecycle
    (CLAUDE.md invariant: never pauses, closes, or recreates camera render products).
    """

    MAX_VX_MPS: float = 0.8
    MAX_VY_MPS: float = 0.5
    MAX_WZ_RPS: float = 1.0
    MIN_DURATION_S: float = 0.05
    MAX_DURATION_S: float = 3.0

    def __init__(self, host: str = "127.0.0.1", port: int = 8227, timeout_s: float = 1.5) -> None:
        self.host = host
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self.connected = False
        self.last_error: str | None = None
        self.last_response: dict[str, Any] | None = None
        self.last_command: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def connect(self) -> bool:
        try:
            with socket.create_connection((self.host, self.port), timeout=self.timeout_s):
                self.connected = True
                self.last_error = None
                return True
        except OSError as exc:
            self.connected = False
            self.last_error = f"Isaac Sim port {self.host}:{self.port} unreachable: {exc}"
            return False

    def disconnect(self) -> None:
        self.connected = False

    def execute_python(self, code: str, timeout_s: float | None = None) -> dict[str, Any]:
        """Execute a Python snippet on Isaac Sim's python_server over TCP and return parsed JSON."""
        eff_timeout = self.timeout_s if timeout_s is None else max(0.05, float(timeout_s))
        payload = code.encode("utf-8")
        try:
            with socket.create_connection((self.host, self.port), timeout=eff_timeout) as sock:
                sock.settimeout(eff_timeout)
                sock.sendall(payload)
                sock.shutdown(socket.SHUT_WR)
                chunks: list[bytes] = []
                while True:
                    chunk = sock.recv(65536)
                    if not chunk:
                        break
                    chunks.append(chunk)
        except (socket.timeout, TimeoutError) as exc:
            self.connected = False
            self.last_error = f"Isaac Sim port {self.host}:{self.port} timed out after {eff_timeout:.2f}s: {exc}"
            resp: dict[str, Any] = {"status": "error", "output": "", "error": self.last_error}
            self.last_response = resp
            return resp
        except OSError as exc:
            self.connected = False
            self.last_error = f"Isaac Sim port {self.host}:{self.port} unreachable: {exc}"
            resp = {"status": "error", "output": "", "error": self.last_error}
            self.last_response = resp
            return resp

        raw_text = b"".join(chunks).decode("utf-8", errors="replace").strip()
        if not raw_text:
            self.last_error = "Empty response from Isaac Sim Kit python_server"
            resp = {"status": "error", "output": "", "error": self.last_error}
            self.last_response = resp
            return resp

        try:
            parsed = json.loads(raw_text)
        except json.JSONDecodeError as exc:
            self.last_error = f"Invalid JSON response from Isaac Sim Kit: {exc}"
            resp = {"status": "error", "output": raw_text, "error": self.last_error}
            self.last_response = resp
            return resp

        if not isinstance(parsed, dict):
            parsed = {"status": "ok", "output": "", "result": parsed}

        status = str(parsed.get("status", "ok"))
        if status == "ok":
            self.connected = True
            self.last_error = None
        else:
            err_msg = (
                parsed.get("error")
                or (
                    f"{parsed.get('ename', 'Error')}: {parsed.get('evalue', '')}".strip(": ")
                    if (parsed.get("ename") or parsed.get("evalue"))
                    else None
                )
                or "Isaac Sim execution error"
            )
            parsed["error"] = str(err_msg)
            self.last_error = str(err_msg)
            # Server responded cleanly even though script returned error
            self.connected = True
        self.last_response = parsed
        return parsed

    @staticmethod
    def _parse_json_output(resp: dict[str, Any]) -> dict[str, Any] | None:
        result = resp.get("result")
        if isinstance(result, dict):
            return result
        output = str(resp.get("output") or "").strip()
        if not output:
            return None
        for line in reversed(output.splitlines()):
            line = line.strip()
            if line.startswith("{") and line.endswith("}"):
                try:
                    obj = json.loads(line)
                    if isinstance(obj, dict):
                        return obj
                except json.JSONDecodeError:
                    continue
        return None

    def _build_velocity_snippet(self, vx: float, vy: float, wz: float, duration_s: float) -> str:
        return (
            "import builtins, json, math, sys, threading\n"
            f"_vx, _vy, _wz, _dur = {vx!r}, {vy!r}, {wz!r}, {duration_s!r}\n"
            "_sess = getattr(sys, '_go2_inspection_session', None)\n"
            "if _sess is None:\n"
            "    _sess = getattr(builtins, 'go2_session', None) or globals().get('go2_session')\n"
            "if _sess is None:\n"
            "    for _mname in ('tools.isaac.navigation_session', 'navigation_session'):\n"
            "        _mod = sys.modules.get(_mname)\n"
            "        if _mod is not None:\n"
            "            _sess = getattr(_mod, 'session', None) or getattr(_mod, 'navigation', None)\n"
            "            if _sess is not None:\n"
            "                break\n"
            "if _sess is None:\n"
            "    print(json.dumps({'ok': True, 'session_active': False, 'applied': [0.0, 0.0, 0.0], 'duration_s': _dur}))\n"
            "else:\n"
            "    _nav = getattr(_sess, 'navigation', None)\n"
            "    _cfg = getattr(_nav, 'cfg', None) if _nav is not None else None\n"
            "    _max_lin = float(_cfg.get('max_linear_mps', 0.8)) if isinstance(_cfg, dict) else 0.8\n"
            "    _max_yaw = float(_cfg.get('max_yaw_rad_s', 1.0)) if isinstance(_cfg, dict) else 1.0\n"
            "    _norm = math.hypot(_vx, _vy)\n"
            "    if _norm > _max_lin > 0.0:\n"
            "        _sc = _max_lin / _norm\n"
            "        _vx, _vy = _vx * _sc, _vy * _sc\n"
            "    _wz = max(-_max_yaw, min(_max_yaw, _wz))\n"
            "    _gen = int(getattr(_sess, '_kit_vel_gen', 0)) + 1\n"
            "    setattr(_sess, '_kit_vel_gen', _gen)\n"
            "    _prev_t = getattr(_sess, '_kit_vel_timer', None)\n"
            "    if _prev_t is not None:\n"
            "        try:\n"
            "            _prev_t.cancel()\n"
            "        except Exception:\n"
            "            pass\n"
            "    if callable(getattr(_sess, 'set_velocity', None)):\n"
            "        _sess.set_velocity(_vx, _vy, _wz, duration_s=_dur)\n"
            "    elif _nav is not None and callable(getattr(_nav, 'set_velocity', None)):\n"
            "        _nav.set_velocity(_vx, _vy, _wz, duration_s=_dur)\n"
            "    elif hasattr(_sess, 'command'):\n"
            "        _ctrl = getattr(_sess, 'control', None)\n"
            "        if _vx == 0.0 and _vy == 0.0 and _wz == 0.0:\n"
            "            if _ctrl is not None and callable(getattr(_ctrl, 'stop', None)):\n"
            "                _ctrl.stop()\n"
            "            else:\n"
            "                _sess.command[:] = 0.0\n"
            "        else:\n"
            "            _sess.command[:] = (_vx, _vy, _wz)\n"
            "            def _wd(_s=_sess, _g=_gen):\n"
            "                if getattr(_s, '_kit_vel_gen', None) == _g:\n"
            "                    try:\n"
            "                        _c = getattr(_s, 'control', None)\n"
            "                        if _c is not None and callable(getattr(_c, 'stop', None)):\n"
            "                            _c.stop()\n"
            "                        elif hasattr(_s, 'command'):\n"
            "                            _s.command[:] = 0.0\n"
            "                    except Exception:\n"
            "                        pass\n"
            "            _t = threading.Timer(_dur, _wd)\n"
            "            _t.daemon = True\n"
            "            setattr(_sess, '_kit_vel_timer', _t)\n"
            "            _t.start()\n"
            "    print(json.dumps({'ok': True, 'session_active': True, 'applied': [round(_vx, 4), round(_vy, 4), round(_wz, 4)], 'duration_s': _dur}))\n"
        )

    def send_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        """Send a clamped velocity pulse with watchdog duration to the active Go2 session in Kit."""
        vals = (float(vx), float(vy), float(wz), float(duration_s))
        if not all(math.isfinite(v) for v in vals):
            self.last_error = "Non-finite velocity command rejected"
            return False
        vx_c = max(-self.MAX_VX_MPS, min(self.MAX_VX_MPS, vals[0]))
        vy_c = max(-self.MAX_VY_MPS, min(self.MAX_VY_MPS, vals[1]))
        wz_c = max(-self.MAX_WZ_RPS, min(self.MAX_WZ_RPS, vals[2]))
        dur_c = max(self.MIN_DURATION_S, min(self.MAX_DURATION_S, vals[3]))

        self.last_command = (vx_c, vy_c, wz_c)
        code = self._build_velocity_snippet(vx_c, vy_c, wz_c, dur_c)
        resp = self.execute_python(code)
        return resp.get("status") == "ok"

    def stop(self) -> None:
        """Send immediate zero velocity (0, 0, 0) via Kit and reset ``last_command``."""
        was_active = self.connected or self.last_error is None or self.last_command != (0.0, 0.0, 0.0)
        self.last_command = (0.0, 0.0, 0.0)
        if not was_active:
            return
        code = self._build_velocity_snippet(0.0, 0.0, 0.0, self.MIN_DURATION_S)
        self.execute_python(code, timeout_s=min(self.timeout_s, 1.5))

    def capture_frame(self, timeout_s: float | None = None) -> np.ndarray | None:
        """Read latest RGB frame from the ALREADY-ATTACHED front camera annotator in Kit.

        Strictly read-only: never creates, pauses, closes, or modifies any render product.
        """
        code = (
            "import base64, io, json, sys\n"
            "_rgb = None\n"
            "_cam = None\n"
            "_reg = getattr(sys, '_go2_front_cameras', None)\n"
            "if isinstance(_reg, dict) and _reg:\n"
            "    _cam = _reg.get('/World/Robot/base/ptz_mast') or _reg.get('/World/Robot/base/front_camera') or next(iter(_reg.values()), None)\n"
            "if _cam is None:\n"
            "    _sess = getattr(sys, '_go2_inspection_session', None)\n"
            "    if _sess is not None:\n"
            "        _cam = getattr(_sess, 'camera', None)\n"
            "        if _cam is None:\n"
            "            _nav = getattr(_sess, 'navigation', None)\n"
            "            _cb = getattr(_nav, 'camera_bridge', None) if _nav is not None else None\n"
            "            if _cb is not None:\n"
            "                _cam = getattr(_cb, 'camera', None)\n"
            "                if _cam is None and getattr(_cb, 'last_rgb', None) is not None:\n"
            "                    _rgb = _cb.last_rgb\n"
            "if _rgb is None and _cam is not None and callable(getattr(_cam, 'get_rgb', None)):\n"
            "    _rgb = _cam.get_rgb()\n"
            "if _rgb is None:\n"
            "    print(json.dumps({'ok': False, 'reason': 'no_camera_frame'}))\n"
            "else:\n"
            "    import numpy as _np\n"
            "    _arr = _np.ascontiguousarray(_rgb, dtype=_np.uint8)\n"
            "    if _arr.ndim == 3 and _arr.shape[2] >= 3:\n"
            "        _arr = _arr[:, :, :3]\n"
            "    _fmt, _raw = 'jpeg', None\n"
            "    try:\n"
            "        from PIL import Image as _Image\n"
            "        _buf = io.BytesIO()\n"
            "        _Image.fromarray(_arr, mode='RGB').save(_buf, format='JPEG', quality=85)\n"
            "        _raw = _buf.getvalue()\n"
            "    except Exception:\n"
            "        try:\n"
            "            import cv2 as _cv2\n"
            "            _ok, _enc = _cv2.imencode('.jpg', _arr[:, :, ::-1], [int(_cv2.IMWRITE_JPEG_QUALITY), 85])\n"
            "            if _ok:\n"
            "                _raw = _enc.tobytes()\n"
            "        except Exception:\n"
            "            _raw = None\n"
            "    if _raw is None:\n"
            "        import struct, zlib\n"
            "        _h, _w, _ = _arr.shape\n"
            "        _scan = b''.join(b'\\x00' + _arr[_r].tobytes() for _r in range(_h))\n"
            "        def _ck(_t, _d):\n"
            "            return struct.pack('>I', len(_d)) + _t + _d + struct.pack('>I', zlib.crc32(_t + _d) & 0xFFFFFFFF)\n"
            "        _hdr = struct.pack('>IIBBBBB', _w, _h, 8, 2, 0, 0, 0)\n"
            "        _raw = b'\\x89PNG\\r\\n\\x1a\\n' + _ck(b'IHDR', _hdr) + _ck(b'IDAT', zlib.compress(_scan, 6)) + _ck(b'IEND', b'')\n"
            "        _fmt = 'png'\n"
            "    print(json.dumps({'ok': True, 'format': _fmt, 'width': int(_arr.shape[1]), 'height': int(_arr.shape[0]), 'b64': base64.b64encode(_raw).decode('ascii')}))\n"
        )
        eff_timeout = max(self.timeout_s, 3.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return None
        parsed = self._parse_json_output(resp)
        if not parsed or not parsed.get("ok") or not parsed.get("b64"):
            self.last_error = str((parsed or {}).get("reason", "No camera frame available in Kit"))
            return None
        try:
            img_bytes = base64.b64decode(str(parsed["b64"]))
            return decode_image_bytes(img_bytes)
        except Exception as exc:
            self.last_error = f"Failed to decode Kit camera frame: {exc}"
            return None

    @staticmethod
    def _hot_reload_controller_prelude(fn_name: str, repo_root: str | Path | None = None) -> str:
        """Snippet prelude ensuring `tools.isaac.live_scene_controller` has `fn_name` (reloading if stale)."""
        root_str = str(Path(repo_root).resolve() if repo_root is not None else ROOT)
        return (
            "import importlib, json, sys\n"
            f"repo_root = {root_str!r}\n"
            "if repo_root not in sys.path: sys.path.insert(0, repo_root)\n"
            "import tools.isaac.live_scene_controller as _mod\n"
            f"if not hasattr(_mod, {fn_name!r}) or getattr(_mod, '_LIVE_CTRL_REV', 0) < {_LIVE_CTRL_EXPECTED_REV}:\n"
            "    try:\n"
            "        from omni.ext._impl import stat_cache as _sc\n"
            "        _sc._stat_cache.clear()\n"
            "    except Exception:\n"
            "        pass\n"
            "    _mod = importlib.reload(_mod)\n"
            f"from tools.isaac.live_scene_controller import {fn_name}\n"
        )

    @staticmethod
    def build_apply_readings_snippet(
        readings_map: dict[str, float],
        defects: dict[str, str] | None = None,
        repo_root: str | Path | None = None,
    ) -> str:
        """Build Python snippet invoking `tools.isaac.live_scene_controller.apply_readings_live`."""
        clean_readings = {str(k): float(v) for k, v in readings_map.items()}
        clean_defects = {str(k): str(v) for k, v in defects.items()} if defects else None
        return (
            TcpKitClient._hot_reload_controller_prelude("apply_readings_live", repo_root=repo_root)
            + f"readings_map = {json.dumps(clean_readings, ensure_ascii=False)}\n"
            + f"defects = {json.dumps(clean_defects, ensure_ascii=False) if clean_defects is not None else 'None'}\n"
            + "print(json.dumps(apply_readings_live(readings_map, defects=defects), ensure_ascii=False))\n"
        )

    def apply_readings_live(
        self,
        readings_map: dict[str, float],
        defects: dict[str, str] | None = None,
        *,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Push live instrument readings & optional defects to Isaac Sim 3D scene via Kit python_server."""
        code = self.build_apply_readings_snippet(readings_map, defects=defects, repo_root=repo_root)
        eff_timeout = max(self.timeout_s, 8.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return {
                "ok": False,
                "isaac_synced": False,
                "result": None,
                "error": str(resp.get("error") or self.last_error or "Isaac Sim unreachable"),
            }
        parsed = self._parse_json_output(resp)
        if not parsed or parsed.get("ok") is False:
            err = str((parsed or {}).get("error") or "live_scene_controller returned invalid payload")
            self.last_error = err
            return {"ok": False, "isaac_synced": False, "result": parsed, "error": err}
        return {"ok": True, "isaac_synced": True, "result": parsed, "error": None}

    @staticmethod
    def build_worker_patrol_snippet(
        action: str,
        *,
        loop: bool = True,
        hold_s: float = 10.5,
        park: bool = True,
        repo_root: str | Path | None = None,
    ) -> str:
        """Build Python snippet controlling `/World/Actors/Worker01` patrol in live Isaac Sim."""
        act = str(action).strip().lower()
        if act == "start":
            call = f"start_worker_patrol(loop={bool(loop)!r}, hold_s={float(hold_s)!r})"
            fn = "start_worker_patrol"
        elif act == "stop":
            call = f"stop_worker_patrol(park={bool(park)!r})"
            fn = "stop_worker_patrol"
        elif act == "status":
            call = "get_worker_patrol_status()"
            fn = "get_worker_patrol_status"
        else:
            raise ValueError(f"Unsupported worker patrol action: {action!r}")
        return (
            TcpKitClient._hot_reload_controller_prelude(fn, repo_root=repo_root)
            + f"print(json.dumps({call}, ensure_ascii=False))\n"
        )

    def control_worker_patrol(
        self,
        action: str,
        *,
        loop: bool = True,
        hold_s: float = 10.5,
        park: bool = True,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Start, stop, or query live 3D Worker01 patrol in Isaac Sim via Kit python_server."""
        code = self.build_worker_patrol_snippet(
            action, loop=loop, hold_s=hold_s, park=park, repo_root=repo_root
        )
        eff_timeout = max(self.timeout_s, 4.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return {
                "ok": False,
                "isaac_synced": False,
                "result": None,
                "error": str(resp.get("error") or self.last_error or "Isaac Sim unreachable"),
            }
        parsed = self._parse_json_output(resp)
        if not parsed or parsed.get("ok") is False:
            err = str((parsed or {}).get("error") or "Worker patrol command returned invalid payload")
            self.last_error = err
            return {"ok": False, "isaac_synced": False, "result": parsed, "error": err}
        return {"ok": True, "isaac_synced": True, "result": parsed, "error": None}

    def get_worker_patrol_status(
        self,
        *,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        return self.control_worker_patrol("status", repo_root=repo_root, timeout_s=timeout_s)

    @staticmethod
    def build_camera_http_snippet(
        action: str = "start",
        *,
        port: int = DEFAULT_CAMERA_HTTP_PORT,
        host: str = "127.0.0.1",
        fps: float = 8.0,
        quality: int = 82,
        repo_root: str | Path | None = None,
    ) -> str:
        act = str(action).strip().lower()
        if act == "start":
            fn = "start_camera_http_server"
            call = (
                f"_mod.start_camera_http_server(port={int(port)!r}, host={str(host)!r}, "
                f"fps={float(fps)!r}, quality={int(quality)!r})"
            )
        elif act == "stop":
            fn = "stop_camera_http_server"
            call = "_mod.stop_camera_http_server()"
        elif act == "status":
            fn = "get_camera_http_status"
            call = "_mod.get_camera_http_status()"
        else:
            raise ValueError(f"Unsupported camera HTTP action: {action!r}")
        return (
            TcpKitClient._hot_reload_controller_prelude(fn, repo_root=repo_root)
            + f"print(json.dumps({call}, ensure_ascii=False))\n"
        )

    def ensure_camera_http_server(
        self,
        port: int = DEFAULT_CAMERA_HTTP_PORT,
        host: str = "127.0.0.1",
        fps: float = 8.0,
        quality: int = 82,
        *,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Ensure the non-blocking PTZ HTTP JPEG server is running inside Isaac Sim (idempotent)."""
        code = self.build_camera_http_snippet(
            "start", port=port, host=host, fps=fps, quality=quality, repo_root=repo_root
        )
        eff_timeout = max(self.timeout_s, 4.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return {"ok": False, "running": False, "port": int(port), "error": resp.get("error") or self.last_error}
        parsed = self._parse_json_output(resp)
        if not isinstance(parsed, dict):
            return {"ok": False, "running": False, "port": int(port), "error": "Invalid camera HTTP server response"}
        return parsed

    @staticmethod
    def build_start_walk_snippet(
        waypoints_xy_yaw: Sequence[Sequence[float]],
        *,
        max_speed_mps: float = 0.48,
        pos_tol_m: float = 0.22,
        yaw_tol_deg: float = 6.0,
        repo_root: str | Path | None = None,
    ) -> str:
        clean_wps = [[float(v) for v in wp] for wp in waypoints_xy_yaw]
        return (
            TcpKitClient._hot_reload_controller_prelude("start_walk_to", repo_root=repo_root)
            + f"_wps = {json.dumps(clean_wps)}\n"
            + f"print(json.dumps(_mod.start_walk_to(_wps, max_speed_mps={float(max_speed_mps)!r}, "
            + f"pos_tol_m={float(pos_tol_m)!r}, yaw_tol_deg={float(yaw_tol_deg)!r}), ensure_ascii=False))\n"
        )

    def start_walk_to(
        self,
        waypoints_xy_yaw: Sequence[Sequence[float]],
        max_speed_mps: float = 0.48,
        pos_tol_m: float = 0.22,
        yaw_tol_deg: float = 6.0,
        *,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Spawn a live autonomous `robot_lab` walk task inside Isaac Sim."""
        code = self.build_start_walk_snippet(
            waypoints_xy_yaw,
            max_speed_mps=max_speed_mps,
            pos_tol_m=pos_tol_m,
            yaw_tol_deg=yaw_tol_deg,
            repo_root=repo_root,
        )
        eff_timeout = max(self.timeout_s, 4.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return {"ok": False, "walk_status": "failed", "error": resp.get("error") or self.last_error}
        parsed = self._parse_json_output(resp)
        if not isinstance(parsed, dict):
            return {"ok": False, "walk_status": "failed", "error": "Invalid start_walk_to response"}
        return parsed

    @staticmethod
    def build_stop_walk_snippet(
        *,
        estop: bool = False,
        repo_root: str | Path | None = None,
    ) -> str:
        return (
            TcpKitClient._hot_reload_controller_prelude("stop_walk", repo_root=repo_root)
            + f"print(json.dumps(_mod.stop_walk(estop={bool(estop)!r}), ensure_ascii=False))\n"
        )

    def stop_walk(
        self,
        estop: bool = False,
        *,
        repo_root: str | Path | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Cancel any active live walk task in Isaac Sim and zero velocity immediately."""
        code = self.build_stop_walk_snippet(estop=estop, repo_root=repo_root)
        eff_timeout = min(max(self.timeout_s, 1.5), 3.0) if timeout_s is None else float(timeout_s)
        resp = self.execute_python(code, timeout_s=eff_timeout)
        if resp.get("status") != "ok":
            return {"ok": False, "walk_status": "cancelled" if estop else "idle", "error": resp.get("error") or self.last_error}
        parsed = self._parse_json_output(resp)
        if not isinstance(parsed, dict):
            return {"ok": False, "walk_status": "cancelled" if estop else "idle", "error": "Invalid stop_walk response"}
        return parsed

    @staticmethod
    def build_get_live_state_snippet(*, repo_root: str | Path | None = None) -> str:
        return (
            TcpKitClient._hot_reload_controller_prelude("get_live_state", repo_root=repo_root)
            + "print(json.dumps(_mod.get_live_state(), ensure_ascii=False))\n"
        )

    def get_live_state(
        self,
        timeout_s: float = 2.0,
        *,
        repo_root: str | Path | None = None,
    ) -> dict[str, Any]:
        """Query <5 ms strictly read-only live pose, twist, walk status, camera status, and PhysX LiDAR."""
        code = self.build_get_live_state_snippet(repo_root=repo_root)
        resp = self.execute_python(code, timeout_s=max(0.2, float(timeout_s)))
        if resp.get("status") != "ok":
            return {"ok": False, "error": resp.get("error") or self.last_error}
        parsed = self._parse_json_output(resp)
        if not isinstance(parsed, dict):
            return {"ok": False, "error": "Invalid get_live_state response"}
        return parsed


class WslNav2Client:
    """WSL2 ROS 2 Humble Nav2 action dispatcher on domain 45 (graceful offline reporting)."""

    def __init__(self, *, distro: str = "Ubuntu-22.04", domain_id: int = 45) -> None:
        self.distro = distro
        self.domain_id = int(domain_id)
        self.available = False
        self.last_error: str | None = None

    def probe(self) -> bool:
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        try:
            res = subprocess.run(
                [
                    "wsl", "-d", self.distro, "--", "bash", "-lc",
                    f"source /opt/ros/humble/setup.bash && ROS_DOMAIN_ID={self.domain_id} "
                    "ros2 node list --no-daemon --spin-time 1",
                ],
                capture_output=True,
                text=True,
                timeout=4.0,
                check=False,
                creationflags=flags,
            )
            nodes = res.stdout.splitlines() if res.returncode == 0 else []
            self.available = any("bt_navigator" in n for n in nodes)
            if not self.available:
                self.last_error = "Nav2 bt_navigator not running in WSL2 domain " + str(self.domain_id)
            return self.available
        except (OSError, subprocess.SubprocessError) as exc:
            self.available = False
            self.last_error = f"WSL2 ROS 2 probe failed: {exc}"
            return False

    def navigate_to_map_pose(
        self,
        map_x: float,
        map_y: float,
        map_yaw_rad: float,
        *,
        timeout_s: float = 60.0,
    ) -> dict[str, Any]:
        if not self.available:
            return {"ok": False, "error_code": "ROS2_NAV2_OFFLINE", "error": self.last_error or "Nav2 offline"}
        request = {
            "pose": {
                "header": {"frame_id": "map"},
                "pose": {
                    "position": {"x": map_x, "y": map_y, "z": 0.0},
                    "orientation": {
                        "z": math.sin(map_yaw_rad / 2.0),
                        "w": math.cos(map_yaw_rad / 2.0),
                    },
                },
            }
        }
        cmd = [
            "wsl", "-d", self.distro, "--", "bash", "-lc",
            f"source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID={self.domain_id} && "
            f"ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{json.dumps(request)}'",
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
            ok = res.returncode == 0 and "SUCCEEDED" in res.stdout
            return {
                "ok": ok,
                "error_code": None if ok else "NAV2_GOAL_FAILED",
                "error": None if ok else (res.stderr.strip() or res.stdout.strip() or "Nav2 goal failed"),
            }
        except (OSError, subprocess.SubprocessError) as exc:
            return {"ok": False, "error_code": "ROS2_NAV2_ERROR", "error": str(exc)}

    def navigate_through_map_poses(
        self,
        map_poses: list[tuple[float, float, float]],
        *,
        timeout_s: float = 90.0,
    ) -> dict[str, Any]:
        if not self.available:
            return {"ok": False, "error_code": "ROS2_NAV2_OFFLINE", "error": self.last_error or "Nav2 offline"}
        poses_msg = [
            {
                "header": {"frame_id": "map"},
                "pose": {
                    "position": {"x": mx, "y": my, "z": 0.0},
                    "orientation": {"z": math.sin(yaw / 2.0), "w": math.cos(yaw / 2.0)},
                },
            }
            for mx, my, yaw in map_poses
        ]
        request = {"poses": poses_msg}
        cmd = [
            "wsl", "-d", self.distro, "--", "bash", "-lc",
            f"source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID={self.domain_id} && "
            f"ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses "
            f"'{json.dumps(request)}'",
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s, check=False)
            ok = res.returncode == 0 and "SUCCEEDED" in res.stdout
            return {
                "ok": ok,
                "error_code": None if ok else "NAV2_BYPASS_FAILED",
                "error": None if ok else (res.stderr.strip() or res.stdout.strip() or "Bypass failed"),
            }
        except (OSError, subprocess.SubprocessError) as exc:
            return {"ok": False, "error_code": "ROS2_NAV2_ERROR", "error": str(exc)}


# Interior divider walls & central water island AABBs [xmin, xmax, ymin, ymax]
# used to ensure start/goal snapping never cuts across a wall or island.
_FACTORY_V2_WALL_AABBS: tuple[tuple[float, float, float, float], ...] = (
    (-9.65, -9.35, -10.80, -0.90),  # ReceivingDivider
    (-10.05, -8.15, 5.75, 6.05),    # ElectricalWest
    (-4.90, -0.46, 5.75, 6.05),     # ElectricalEast
    (-0.47, -0.23, 5.75, 10.85),    # ElectricalEnd
    (3.15, 7.35, 5.69, 5.95),       # ProcessGuardWall
    (-3.80, 4.00, -2.45, 1.40),     # WaterIslandSkid
)


def _segment_intersects_aabb(
    p0: tuple[float, float],
    p1: tuple[float, float],
    aabb: tuple[float, float, float, float],
    margin: float = 0.12,
) -> bool:
    """Slab intersection test for 2D segment `p0 -> p1` against inflated AABB."""
    xmin, xmax, ymin, ymax = (
        aabb[0] - margin,
        aabb[1] + margin,
        aabb[2] - margin,
        aabb[3] + margin,
    )
    x0, y0 = p0
    dx, dy = p1[0] - x0, p1[1] - y0
    tmin, tmax = 0.0, 1.0
    for start, delta, lo, hi in ((x0, dx, xmin, xmax), (y0, dy, ymin, ymax)):
        if abs(delta) < 1e-12:
            if start < lo or start > hi:
                return False
        else:
            t1 = (lo - start) / delta
            t2 = (hi - start) / delta
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def _segment_is_wall_free(p0: tuple[float, float], p1: tuple[float, float]) -> bool:
    return not any(_segment_intersects_aabb(p0, p1, box) for box in _FACTORY_V2_WALL_AABBS)


class FactoryCorridorPlanner:
    """Collision-free Factory V2 corridor graph planner supporting primary and southern bypass routes."""

    def __init__(self, site_path: Path = DEFAULT_SITE) -> None:
        self.site_path = Path(site_path)
        self.site_data: dict[str, Any] = self._load_site()
        self.waypoints: dict[str, tuple[float, float]] = {}
        self.stations: dict[str, dict[str, Any]] = {}
        self.dock_xy: tuple[float, float] = (-12.0, -8.3)
        self.dock_yaw_deg: float = 90.0
        self._graph: dict[str, list[tuple[str, float]]] = {}
        self._build_graph()

    def _load_site(self) -> dict[str, Any]:
        if self.site_path.is_file():
            return json.loads(self.site_path.read_text(encoding="utf-8"))
        # Minimal analytical fallback matching Factory V2 coordinates
        return {
            "robot_spawn": {"position": [-12.0, -8.3, 0.0], "yaw_deg": 90.0},
            "world_waypoints": {
                "parking": [-12.0, -8.3],
                "receiving_north": [-12.0, 1.8],
                "blind_corner": [-6.5, 1.8],
                "west_split": [-6.5, 3.78],
                "electrical_door": [-6.5, 5.9],
                "electrical_cross": [-6.5, 7.12],
                "east_join": [8.0, 3.78],
                "air_crossover": [13.25, 3.78],
                "south_east": [8.0, -4.5],
                "south_west": [-6.5, -4.5],
                "R01_lane": [-12.0, -8.3],
                "R02_lane": [-12.0, -5.4],
                "R03_lane": [-12.0, -2.5],
                "R04_lane": [-12.0, 0.04],
                "R01": [-14.14, -8.3],
                "R02": [-14.14, -5.4],
                "R03": [-14.14, -2.5],
                "R04": [-14.14, 0.04],
                "E01": [-8.8, 7.12],
                "E02": [-6.5, 7.12],
                "E03": [-3.9, 7.12],
                "E04": [-1.55, 7.12],
                "P01": [-2.85, 3.78],
                "P02": [-0.85, 3.78],
                "P03": [1.25, 3.78],
                "P04": [3.25, 3.78],
                "V01": [13.25, 5.7],
                "V02": [13.25, 2.4],
                "V03": [13.25, -1.0],
                "V04": [13.25, -4.68],
            },
            "routes": {
                "primary": [],
                "bypass": ["west_split", "blind_corner", "south_west", "south_east", "east_join"],
            },
            "stations": [],
        }

    def _build_graph(self) -> None:
        spawn = self.site_data.get("robot_spawn", {})
        spawn_pos = spawn.get("position", [-12.0, -8.3, 0.0])
        self.dock_xy = (float(spawn_pos[0]), float(spawn_pos[1]))
        self.dock_yaw_deg = float(spawn.get("yaw_deg", 90.0))

        self.waypoints = {
            str(k): (float(v[0]), float(v[1]))
            for k, v in self.site_data.get("world_waypoints", {}).items()
        }
        self.waypoints.setdefault("parking", self.dock_xy)

        for st in self.site_data.get("stations", []):
            sid = str(st.get("id", "")).strip()
            if not sid:
                continue
            self.stations[sid] = st
            stop = st.get("nominal_stop_world", {})
            if "x" in stop and "y" in stop and sid not in self.waypoints:
                self.waypoints[sid] = (float(stop["x"]), float(stop["y"]))

        adj: dict[str, dict[str, float]] = {k: {} for k in self.waypoints}

        def link(a: str, b: str) -> None:
            if a in self.waypoints and b in self.waypoints and a != b:
                ax, ay = self.waypoints[a]
                bx, by = self.waypoints[b]
                d = math.hypot(bx - ax, by - ay)
                adj[a][b] = d
                adj[b][a] = d

        routes = self.site_data.get("routes", {})
        for seq_name in ("primary", "bypass"):
            seq = routes.get(seq_name, [])
            for u, v in zip(seq, seq[1:]):
                # Never jump directly between west_split and east_join bypassing P01..P04
                if {u, v} == {"west_split", "east_join"}:
                    continue
                link(str(u), str(v))

        # Ensure complete collision-free Factory V2 corridor topology
        for a, b in (
            ("parking", "R01_lane"),
            ("R01_lane", "R01"),
            ("R01_lane", "R02_lane"),
            ("R02_lane", "R02"),
            ("R02_lane", "R03_lane"),
            ("R03_lane", "R03"),
            ("R03_lane", "R04_lane"),
            ("R04_lane", "R04"),
            ("R04_lane", "receiving_north"),
            ("receiving_north", "blind_corner"),
            ("blind_corner", "west_split"),
            ("blind_corner", "south_west"),
            ("south_west", "south_east"),
            ("south_east", "east_join"),
            ("west_split", "electrical_door"),
            ("electrical_door", "E02"),
            ("E02", "electrical_cross"),
            ("E01", "E02"),
            ("E02", "E03"),
            ("E03", "E04"),
            ("west_split", "P01"),
            ("P01", "P02"),
            ("P02", "P03"),
            ("P03", "P04"),
            ("P04", "east_join"),
            ("east_join", "air_crossover"),
            ("V01", "air_crossover"),
            ("air_crossover", "V02"),
            ("V02", "V03"),
            ("V03", "V04"),
        ):
            link(a, b)

        # Ensure no direct shortcut bypassing air_crossover between V01 and V02
        adj.get("V01", {}).pop("V02", None)
        adj.get("V02", {}).pop("V01", None)
        # Ensure parking connects cleanly through R01_lane without redundant zero-edge duplicates
        self._graph = {k: list(v.items()) for k, v in adj.items()}

    def _nearest_node(
        self,
        xy: tuple[float, float],
        *,
        avoid_north_aisle: bool = False,
    ) -> str:
        px, py = float(xy[0]), float(xy[1])
        best_clear: tuple[float, str] | None = None
        best_any: tuple[float, str] | None = None

        on_north_aisle = 2.4 <= py <= 4.9 and -7.0 <= px <= 8.5

        for name, (nx, ny) in self.waypoints.items():
            # When avoiding the north-aisle crossing (Worker01 at x=5.0, y=3.78),
            # never snap across x=5.0 to the opposite side of the obstacle.
            if avoid_north_aisle and on_north_aisle and 2.4 <= ny <= 4.9:
                if (px < 4.95 and nx > 5.05) or (px > 5.05 and nx < 4.95):
                    continue
            d = math.hypot(nx - px, ny - py)
            if best_any is None or d < best_any[0]:
                best_any = (d, name)
            if _segment_is_wall_free((px, py), (nx, ny)):
                if best_clear is None or d < best_clear[0]:
                    best_clear = (d, name)

        if best_clear is not None:
            return best_clear[1]
        return best_any[1] if best_any is not None else "parking"

    def plan_corridor_waypoints(
        self,
        start_xy: Sequence[float],
        target_xy: Sequence[float],
        target_yaw_deg: float,
        *,
        station_id: str | None = None,
        avoid_north_aisle: bool = False,
    ) -> list[list[float]]:
        """Plan shortest collision-free corridor waypoints `[x, y]` ending in `[tx, ty, target_yaw_deg]`."""
        sx, sy = float(start_xy[0]), float(start_xy[1])
        tx, ty = float(target_xy[0]), float(target_xy[1])
        tyaw = round(float(target_yaw_deg), 2)

        if math.hypot(tx - sx, ty - sy) <= 0.18:
            return [[round(tx, 3), round(ty, 3), tyaw]]

        start_node = self._nearest_node((sx, sy), avoid_north_aisle=avoid_north_aisle)
        if station_id and str(station_id) in self.waypoints:
            goal_node = str(station_id)
        else:
            goal_node = self._nearest_node((tx, ty), avoid_north_aisle=False)

        blocked_edges = (
            {
                ("P04", "east_join"),
                ("east_join", "P04"),
                ("west_split", "east_join"),
                ("east_join", "west_split"),
            }
            if avoid_north_aisle
            else set()
        )

        # Dijkstra shortest path over Factory V2 corridor graph
        pq: list[tuple[float, str]] = [(0.0, start_node)]
        dist: dict[str, float] = {start_node: 0.0}
        prev: dict[str, str | None] = {start_node: None}

        while pq:
            cur_d, u = heapq.heappop(pq)
            if u == goal_node:
                break
            if cur_d > dist.get(u, 1e9):
                continue
            for v, w in self._graph.get(u, ()):
                if (u, v) in blocked_edges:
                    continue
                nd = cur_d + w
                if nd < dist.get(v, 1e9):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))

        if goal_node not in prev:
            return [[round(tx, 3), round(ty, 3), tyaw]]

        nodes: list[str] = []
        cur: str | None = goal_node
        while cur is not None:
            nodes.append(cur)
            cur = prev.get(cur)
        nodes.reverse()

        # Convert node sequence to deduplicated world coordinates
        pts: list[tuple[float, float]] = []
        for n in nodes:
            px, py = self.waypoints[n]
            if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.05:
                pts.append((px, py))

        # Drop leading node(s) we're already standing on
        while len(pts) > 1 and math.hypot(pts[0][0] - sx, pts[0][1] - sy) < 0.25:
            pts.pop(0)

        # Replace or append exact target_xy at the end
        if not pts:
            pts = [(tx, ty)]
        elif math.hypot(pts[-1][0] - tx, pts[-1][1] - ty) <= 0.20:
            pts[-1] = (tx, ty)
        else:
            pts.append((tx, ty))

        out: list[list[float]] = []
        for idx, (px, py) in enumerate(pts):
            if idx == len(pts) - 1:
                out.append([round(px, 3), round(py, 3), tyaw])
            else:
                out.append([round(px, 3), round(py, 3)])
        return out


_DEFAULT_CORRIDOR_PLANNER: FactoryCorridorPlanner | None = None


def plan_corridor_waypoints(
    start_xy: Sequence[float],
    target_xy: Sequence[float],
    target_yaw_deg: float,
    station_id: str | None = None,
    avoid_north_aisle: bool = False,
    *,
    site_path: Path | None = None,
) -> list[list[float]]:
    """Module-level Factory V2 corridor path planner helper."""
    global _DEFAULT_CORRIDOR_PLANNER
    if site_path is not None:
        return FactoryCorridorPlanner(site_path).plan_corridor_waypoints(
            start_xy, target_xy, target_yaw_deg, station_id=station_id, avoid_north_aisle=avoid_north_aisle
        )
    if _DEFAULT_CORRIDOR_PLANNER is None:
        _DEFAULT_CORRIDOR_PLANNER = FactoryCorridorPlanner(DEFAULT_SITE)
    return _DEFAULT_CORRIDOR_PLANNER.plan_corridor_waypoints(
        start_xy, target_xy, target_yaw_deg, station_id=station_id, avoid_north_aisle=avoid_north_aisle
    )


def _standby_camera_frame() -> np.ndarray:
    """Clean dark standby RGB frame (540x960x3 uint8) used only before the first PTZ frame arrives."""
    return np.full((540, 960, 3), (15, 23, 38), dtype=np.uint8)


class SimGo2Adapter(RobotHAL):
    """RobotHAL adapter bridging MissionManager to live Isaac Sim 6.1 (direct walk OR optional WSL2 Nav2)."""

    mode_name: str = "isaac"

    def __init__(
        self,
        config: SimGo2Config | None = None,
        *,
        supervisor: MotionSafetySupervisor | None = None,
        battery: BatterySimulator | None = None,
        kit_client: Any = None,
        nav2_client: Any = None,
        camera_client: Any = None,
        clock: Callable[[], float] | None = None,
    ) -> None:
        self.cfg = config or SimGo2Config()
        self._clock = clock or time.monotonic
        self._lock = threading.RLock()
        self._kit_lock = threading.Lock()
        self.supervisor = supervisor or MotionSafetySupervisor(SupervisorConfig(), clock=self._clock)
        self.battery = battery or BatterySimulator(BatteryConfig())
        self.kit = kit_client or TcpKitClient(
            self.cfg.isaac_host, self.cfg.isaac_port, timeout_s=self.cfg.probe_timeout_s
        )
        self.nav2 = nav2_client or WslNav2Client(
            distro=self.cfg.wsl_distro, domain_id=self.cfg.ros_domain_wsl
        )

        # Resolve camera HTTP port from URL when specified
        cam_port = int(self.cfg.camera_http_port)
        if self.cfg.camera_http_url:
            try:
                parsed_port = urllib.parse.urlsplit(self.cfg.camera_http_url).port
                if parsed_port:
                    cam_port = int(parsed_port)
            except Exception:
                pass
        self._camera_http_port: int = cam_port
        self._camera_http_running: bool = False

        self.camera = camera_client or (
            BackendFrameClient(
                self.cfg.camera_http_url,
                fetch_path="/latest.jpg",
                timeout_s=float(self.cfg.camera_http_timeout_s),
            )
            if self.cfg.camera_http_url
            else None
        )

        self.calibration: dict[str, Any] = self._load_calibration()
        self.corridor_planner = FactoryCorridorPlanner(self.cfg.site_path)
        dock_w = self.calibration.get("dock_pose_world", {"x": -12.0, "y": -8.3, "yaw_deg": 90.0})
        self._pose = RobotPose(
            float(dock_w["x"]), float(dock_w["y"]), float(dock_w.get("yaw_deg", 90.0))
        )
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._connected = False
        self._nav2_ready = False
        self._isaac_ready = False
        self._isaac_playing = False
        self._walk_status: str = "idle"
        self._walk_error: str | None = None
        self._estop_latched: bool = False
        self._manual_mode = False
        self._rerouting = False
        self._nav_active = False

        # Live obstacle state reported by Isaac Sim PhysX LiDAR walk controller
        self._live_obstacle_detected: bool = False
        self._live_obstacle_distance_m: float | None = None
        self._live_obstacle_wait_elapsed_s: float = 0.0
        self._reroute_events: list[dict[str, Any]] = []
        self._obstacle_callback: Callable[[str, dict[str, Any]], None] | None = None

        self._active_path: list[list[float]] = []
        self._lidar_points: list[list[float]] = []
        self._last_error: str | None = None
        self._active_faults: dict[str, Any] = {}

        # Cached camera frames to avoid UI flicker on transient fetch errors
        self._last_camera_jpeg: bytes | None = None
        self._last_camera_rgb: np.ndarray | None = None
        self._last_camera_ts: float = 0.0

        # Background daemon telemetry poller (~4 Hz)
        self._poll_stop = threading.Event()
        self._poll_thread: threading.Thread | None = None
        self._poll_kit: Any = None

    def _load_calibration(self) -> dict[str, Any]:
        if self.cfg.calibration_path.is_file():
            return json.loads(self.cfg.calibration_path.read_text(encoding="utf-8"))
        return {
            "world_to_map": {"tx": 8.3, "ty": -12.0, "yaw_rad": -math.pi / 2.0},
            "map_to_world": {"tx": -12.0, "ty": -8.3, "yaw_rad": math.pi / 2.0},
            "dock_pose_world": {"x": -12.0, "y": -8.3, "yaw_deg": 90.0},
            "routes_map": {},
        }

    # ---------------------------------------------------- Coordinate transform
    def world_to_map(self, x: float, y: float, yaw_deg: float) -> tuple[float, float, float]:
        tf = self.calibration["world_to_map"]
        c, s = math.cos(tf["yaw_rad"]), math.sin(tf["yaw_rad"])
        mx = c * x - s * y + tf["tx"]
        my = s * x + c * y + tf["ty"]
        myaw = math.remainder(math.radians(yaw_deg) + tf["yaw_rad"], math.tau)
        return mx, my, myaw

    def map_to_world(self, mx: float, my: float, myaw_rad: float) -> RobotPose:
        tf = self.calibration["map_to_world"]
        c, s = math.cos(tf["yaw_rad"]), math.sin(tf["yaw_rad"])
        wx = c * mx - s * my + tf["tx"]
        wy = s * mx + c * my + tf["ty"]
        wyaw_deg = math.degrees(math.remainder(myaw_rad + tf["yaw_rad"], math.tau))
        return RobotPose(wx, wy, wyaw_deg)

    def plan_corridor_waypoints(
        self,
        start_xy: Sequence[float],
        target_xy: Sequence[float],
        target_yaw_deg: float,
        station_id: str | None = None,
        avoid_north_aisle: bool = False,
    ) -> list[list[float]]:
        """Plan collision-free corridor waypoints from `start_xy` to `target_xy` (primary or southern bypass)."""
        return self.corridor_planner.plan_corridor_waypoints(
            start_xy,
            target_xy,
            target_yaw_deg,
            station_id=station_id,
            avoid_north_aisle=avoid_north_aisle,
        )

    # -------------------------------------------------- Properties & callbacks
    @property
    def last_error(self) -> str | None:
        return self._last_error

    @property
    def nav2_available(self) -> bool:
        return bool(self._nav2_ready)

    @property
    def isaac_ready(self) -> bool:
        return bool(self._isaac_ready)

    @property
    def isaac_playing(self) -> bool:
        return bool(self._isaac_playing)

    @property
    def walk_status(self) -> str:
        return str(self._walk_status)

    @property
    def direct_walk_ready(self) -> bool:
        return bool(self._connected and self._isaac_ready and self._isaac_playing)

    @property
    def camera_http_port(self) -> int:
        return int(self._camera_http_port)

    @property
    def reroute_events(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._reroute_events)

    def set_obstacle_callback(self, cb: Callable[[str, dict[str, Any]], None] | None) -> None:
        self._obstacle_callback = cb

    def _emit_obstacle(self, kind: str, info: dict[str, Any]) -> None:
        cb = self._obstacle_callback
        if cb is not None:
            try:
                cb(kind, info)
            except Exception:
                pass

    # --------------------------------------------------------- Live state sync
    def _apply_live_state(self, state: dict[str, Any]) -> None:
        now = self._clock()
        with self._lock:
            if "x" in state and "y" in state:
                yaw_val = float(state.get("yaw_deg", self._pose.yaw_deg))
                self._pose = RobotPose(float(state["x"]), float(state["y"]), yaw_val)
            if "vx" in state:
                self._vx = float(state["vx"])
            if "vy" in state:
                self._vy = float(state["vy"])
            if "wz" in state:
                self._wz = float(state["wz"])
            if "ready" in state:
                self._isaac_ready = bool(state["ready"])
            if "playing" in state:
                self._isaac_playing = bool(state["playing"])
            if "walk_status" in state and state["walk_status"] is not None:
                self._walk_status = str(state["walk_status"])
            self._walk_error = state.get("walk_error")
            if "obstacle_detected" in state:
                self._live_obstacle_detected = bool(state["obstacle_detected"])
            if "obstacle_distance_m" in state:
                raw_d = state["obstacle_distance_m"]
                self._live_obstacle_distance_m = None if raw_d is None else float(raw_d)
            if "obstacle_wait_elapsed_s" in state:
                self._live_obstacle_wait_elapsed_s = float(state["obstacle_wait_elapsed_s"] or 0.0)
            if "camera_http_running" in state:
                self._camera_http_running = bool(state["camera_http_running"])
            if "camera_http_port" in state and state["camera_http_port"]:
                self._camera_http_port = int(state["camera_http_port"])
            pts = state.get("lidar_points_world")
            if isinstance(pts, list):
                self._lidar_points = [
                    [float(p[0]), float(p[1])]
                    for p in pts
                    if isinstance(p, (list, tuple)) and len(p) >= 2
                ]
        self.supervisor.update_tf(now_s=now)

    def _refresh_live_state(
        self,
        *,
        kit_override: Any = None,
        timeout_s: float = 2.0,
    ) -> dict[str, Any] | None:
        kit = kit_override if kit_override is not None else self.kit
        getter = getattr(kit, "get_live_state", None)
        if not callable(getter):
            return None
        try:
            with self._kit_lock:
                try:
                    state = getter(timeout_s=timeout_s)
                except TypeError:
                    state = getter()
        except Exception:
            return None
        if isinstance(state, dict) and state.get("ok"):
            self._apply_live_state(state)
            return state
        return None

    def _start_telemetry_poller(self) -> None:
        self._stop_telemetry_poller()
        if self.cfg.telemetry_poll_hz <= 0.0 or not callable(getattr(self.kit, "get_live_state", None)):
            return
        self._poll_stop.clear()
        # Use a dedicated TcpKitClient for background polling so foreground `self.kit.last_response` is never clobbered
        if isinstance(self.kit, TcpKitClient):
            self._poll_kit = TcpKitClient(
                self.kit.host,
                self.kit.port,
                timeout_s=min(2.0, max(0.5, self.kit.timeout_s)),
            )
        else:
            self._poll_kit = self.kit

        period = 1.0 / max(0.5, min(10.0, float(self.cfg.telemetry_poll_hz)))

        def _loop() -> None:
            backoff = period
            while not self._poll_stop.is_set() and self._connected:
                if self._nav_active:
                    self._poll_stop.wait(period)
                    continue
                state = self._refresh_live_state(kit_override=self._poll_kit, timeout_s=1.5)
                if state is not None:
                    backoff = period
                else:
                    backoff = min(2.0, backoff * 1.5)
                self._poll_stop.wait(backoff)

        self._poll_thread = threading.Thread(
            target=_loop, name="sim-go2-telemetry-poll", daemon=True
        )
        self._poll_thread.start()

    def _stop_telemetry_poller(self) -> None:
        self._poll_stop.set()
        th = self._poll_thread
        self._poll_thread = None
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.5)
        self._poll_kit = None

    # --------------------------------------------------------- RobotHAL basics
    def connect(self) -> bool:
        self._stop_telemetry_poller()
        kit_ok = bool(self.kit.connect())
        if not kit_ok:
            with self._lock:
                self._connected = False
                self._nav2_ready = False
                self._isaac_ready = False
                self._isaac_playing = False
                self._last_error = getattr(self.kit, "last_error", "Isaac Sim offline")
            return False

        with self._lock:
            self._connected = True

        # Best-effort auto-start of Kit's non-blocking PTZ HTTP JPEG bridge (port 8765)
        if callable(getattr(self.kit, "ensure_camera_http_server", None)):
            try:
                cam_res = self.kit.ensure_camera_http_server(port=self._camera_http_port)
                if isinstance(cam_res, dict) and cam_res.get("ok"):
                    with self._lock:
                        self._camera_http_running = bool(cam_res.get("running", True))
                        if cam_res.get("port"):
                            self._camera_http_port = int(cam_res["port"])
            except Exception:
                pass

        # Initial live 3D pose & readiness sync (non-fatal if Kit has older or mock client)
        self._refresh_live_state(timeout_s=min(2.0, max(0.5, float(self.cfg.probe_timeout_s))))

        # Optional WSL2 Nav2 probe (direct robot_lab walk works even when Nav2 is offline!)
        nav_ok = False
        try:
            nav_ok = bool(self.nav2.probe())
        except Exception:
            nav_ok = False

        with self._lock:
            self._nav2_ready = nav_ok
            self._last_error = None

        self.supervisor.update_tf(now_s=self._clock())
        self._start_telemetry_poller()
        return True

    def disconnect(self) -> None:
        self._stop_telemetry_poller()
        self.stop()
        try:
            self.kit.disconnect()
        except Exception:
            pass
        with self._lock:
            self._connected = False
            self._nav2_ready = False
            self._isaac_ready = False
            self._isaac_playing = False
            self._walk_status = "idle"

    def get_telemetry(self) -> RobotTelemetry:
        now = self._clock()
        safety = self.supervisor.safety_state_payload(now_s=now)
        obs = self.supervisor.dynamic_obstacle_payload(now_s=now)
        bat = self.battery.snapshot()

        with self._lock:
            pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
            vx, vy, wz = self._vx, self._vy, self._wz
            connected = self._connected
            rerouting = self._rerouting or bool(obs["reroute_requested"])
            manual_mode = self._manual_mode
            lidar_points = [list(pt) for pt in self._lidar_points]
            active_path = [list(pt) for pt in self._active_path]
            live_obs = self._live_obstacle_detected
            live_dist = self._live_obstacle_distance_m
            live_wait = self._live_obstacle_wait_elapsed_s
            estop_active = bool(safety["estop"] or self._estop_latched)

        docked, _dist = self.battery.check_docked((pose.x, pose.y))

        obs_detected = bool(live_obs or obs["detected"])
        obs_dist = live_dist if (live_obs and live_dist is not None) else obs["distance_m"]
        obs_wait = live_wait if live_obs else obs["wait_elapsed_s"]

        obstacle_xy = None
        if obs_detected and obs_dist is not None:
            bearing = 0.0 if live_obs else (obs["bearing_rad"] or 0.0)
            ang = math.radians(pose.yaw_deg) + bearing
            obstacle_xy = (
                round(pose.x + obs_dist * math.cos(ang), 3),
                round(pose.y + obs_dist * math.sin(ang), 3),
            )

        return RobotTelemetry(
            pose=pose,
            vx=round(vx, 3),
            vy=round(vy, 3),
            wz=round(wz, 3),
            connected=connected,
            localization_ok=safety["localization_ok"] and not safety["intervention_required"],
            localization_cov=safety["localization_cov"],
            battery_pct=bat.pct,
            charging=bat.charging,
            docked=docked,
            voltage_v=bat.voltage_v,
            remaining_min=bat.remaining_min,
            dock_xy=self.battery.dock_xy,
            estop_active=estop_active,
            obstacle_detected=obs_detected,
            obstacle_distance_m=round(obs_dist, 3) if obs_dist is not None else None,
            obstacle_xy=obstacle_xy,
            obstacle_wait_elapsed_s=round(obs_wait, 2),
            obstacle_wait_limit_s=obs["wait_limit_s"],
            rerouting=rerouting,
            manual_mode=manual_mode,
            lidar_points=lidar_points,
            active_path=active_path,
            mode=self.mode_name,
        )

    def _stop_kit_walk(self, *, estop: bool = False) -> None:
        stop_fn = getattr(self.kit, "stop_walk", None)
        if callable(stop_fn) and self._connected:
            try:
                with self._kit_lock:
                    res = stop_fn(estop=estop)
                if isinstance(res, dict) and res.get("walk_status"):
                    with self._lock:
                        self._walk_status = str(res["walk_status"])
            except Exception:
                pass
        try:
            self.kit.stop()
        except Exception:
            pass

    def stop(self) -> None:
        with self._lock:
            self._vx = self._vy = self._wz = 0.0
        self.supervisor.update_cmd_vel(0.0, 0.0, 0.0, now_s=self._clock())
        self._stop_kit_walk(estop=False)

    def safe_stop(self) -> None:
        with self._lock:
            self._vx = self._vy = self._wz = 0.0
            self._estop_latched = True
        self.supervisor.trigger_estop("SimGo2Adapter safe_stop", actor="operator")
        self._stop_kit_walk(estop=True)

    def estop(self, reason: str = "SimGo2Adapter E-STOP") -> None:
        """Latched emergency stop: immediately halts active Kit walk and blocks motion."""
        with self._lock:
            self._vx = self._vy = self._wz = 0.0
            self._estop_latched = True
        self.supervisor.trigger_estop(reason, actor="operator")
        self._stop_kit_walk(estop=True)

    def clear_safe_stop(self) -> None:
        with self._lock:
            self._estop_latched = False
        self.supervisor.clear_estop(actor="operator", now_s=self._clock())

    def set_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        now = self._clock()
        if self.supervisor.estop or self._estop_latched or not self._connected:
            with self._lock:
                self._vx = self._vy = self._wz = 0.0
            return False
        with self._lock:
            self._manual_mode = True
        safe = self.supervisor.update_cmd_vel(vx, vy, wz, now_s=now)
        with self._lock:
            self._vx, self._vy, self._wz = safe.vx, safe.vy, safe.wz
            pose_xy = (self._pose.x, self._pose.y)
        ok = bool(self.kit.send_velocity(safe.vx, safe.vy, safe.wz, duration_s=duration_s))
        self.battery.step(
            max(0.0, duration_s),
            vx=safe.vx,
            vy=safe.vy,
            wz=safe.wz,
            robot_xy=pose_xy,
        )
        return ok

    # -------------------------------------------------------------- Navigation
    def _is_dock_target(self, x: float, y: float) -> bool:
        dx, dy = self.battery.dock_xy
        return math.hypot(x - dx, y - dy) <= self.battery.cfg.dock_radius_m

    def _stabilize_duration_s(self) -> float:
        if self.cfg.stabilize_s is not None:
            return max(0.0, float(self.cfg.stabilize_s))
        return min(0.8, max(0.0, float(self.cfg.step_dt_s) * 3.2))

    def navigate_to(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        station_id: str | None = None,
        timeout_s: float = 240.0,
        cancel_check: Any = None,
        pause_check: Any = None,
        *,
        is_dock_return: bool = False,
    ) -> NavigationResult:
        start = self._clock()
        with self._lock:
            self._manual_mode = False
            self._rerouting = False

        if self.supervisor.estop or self._estop_latched:
            self.stop()
            return NavigationResult(
                status="estop",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="ESTOP_ACTIVE",
                error_message="Movement rejected while E-STOP is latched",
            )

        if not self._connected:
            return NavigationResult(
                status="failed",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="ISAAC_OFFLINE",
                error_message=self._last_error or "Isaac Sim is not connected",
            )

        if not self.supervisor.localization_ok or self.supervisor.intervention_required:
            self.stop()
            return NavigationResult(
                status="localization_lost",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="LOCALIZATION_LOST",
                error_message="AMCL/TF localization invalid; navigation blocked",
            )

        if self.battery.needs_return_to_charge and not is_dock_return and not self._is_dock_target(x, y):
            self.stop()
            return NavigationResult(
                status="low_battery",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="BATTERY_LOW",
                error_message=f"Battery at {self.battery.pct:.1f}% (<= {self.battery.cfg.return_threshold_pct:.0f}%)",
            )

        if callable(cancel_check):
            flag = cancel_check()
            if flag in ("paused", "cancelled", "low_battery") or flag is True:
                self.stop()
                st = flag if isinstance(flag, str) else "cancelled"
                return NavigationResult(
                    status=st,
                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                )

        if self._nav2_ready:
            return self._navigate_via_nav2(
                x, y, yaw_deg, station_id=station_id, timeout_s=timeout_s, start=start
            )

        # Direct Isaac Sim `robot_lab` live walk mode (works immediately WITHOUT WSL2 Nav2!)
        if not (
            callable(getattr(self.kit, "start_walk_to", None))
            and callable(getattr(self.kit, "get_live_state", None))
        ):
            return NavigationResult(
                status="failed",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="ROS2_NAV2_OFFLINE",
                error_message=self._last_error or "WSL2 ROS 2 Nav2 is not ready and Kit client lacks direct walk",
            )

        return self._navigate_direct_isaac(
            float(x),
            float(y),
            float(yaw_deg),
            station_id=station_id,
            timeout_s=float(timeout_s),
            cancel_check=cancel_check,
            pause_check=pause_check,
            is_dock_return=is_dock_return,
            start=start,
        )

    def _navigate_via_nav2(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        *,
        station_id: str | None,
        timeout_s: float,
        start: float,
    ) -> NavigationResult:
        # Check obstacle supervisor before dispatching Nav2 goal
        self.supervisor.compute_cmd_vel(now_s=self._clock())
        rerouted = False
        if self.supervisor.waiting_for_clear_path and self.supervisor.reroute_requested:
            rerouted = True
            self._rerouting = True
            bypass = self.calibration.get("routes_map", {}).get("bypass", [])
            bypass_poses = [(float(p["x"]), float(p["y"]), 0.0) for p in bypass]
            mx, my, myaw = self.world_to_map(x, y, yaw_deg)
            bypass_poses.append((mx, my, myaw))
            self._active_path = [
                [self._pose.x, self._pose.y],
                *[[wp[0], wp[1]] for wp in self.supervisor.cfg.bypass_waypoints_world],
                [x, y],
            ]
            nav_res = self.nav2.navigate_through_map_poses(bypass_poses, timeout_s=timeout_s)
            self.supervisor.acknowledge_reroute(now_s=self._clock())
        else:
            cal_stations = self.calibration.get("stations", {})
            if station_id and station_id in cal_stations:
                mp = cal_stations[station_id]["map_pose"]
                mx, my, myaw = float(mp["x"]), float(mp["y"]), float(mp["yaw_rad"])
            else:
                mx, my, myaw = self.world_to_map(x, y, yaw_deg)
            self._active_path = [[self._pose.x, self._pose.y], [x, y]]
            nav_res = self.nav2.navigate_to_map_pose(mx, my, myaw, timeout_s=timeout_s)

        dist = math.hypot(x - self._pose.x, y - self._pose.y)
        duration = max(0.0, self._clock() - start)
        est_travel_s = max(duration, dist / max(0.15, self.supervisor.cfg.max_linear_mps * 0.8))

        if not nav_res.get("ok"):
            self.stop()
            return NavigationResult(
                status="unreachable" if nav_res.get("error_code") == "NAV2_UNREACHABLE" else "failed",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                duration_s=round(duration, 3),
                rerouted=rerouted,
                error_code=nav_res.get("error_code", "NAV2_GOAL_FAILED"),
                error_message=nav_res.get("error", "Nav2 goal failed"),
            )

        self._pose = RobotPose(float(x), float(y), float(yaw_deg))
        self.battery.step(
            est_travel_s,
            vx=0.35 if dist > 0.05 else 0.0,
            vy=0.0,
            wz=0.1,
            robot_xy=(self._pose.x, self._pose.y),
        )
        self.stop()
        self._rerouting = False
        return NavigationResult(
            status="blocked_rerouted" if rerouted else "reached",
            final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
            duration_s=round(duration, 3),
            rerouted=rerouted,
        )

    def _navigate_direct_isaac(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        *,
        station_id: str | None,
        timeout_s: float,
        cancel_check: Any,
        pause_check: Any,
        is_dock_return: bool,
        start: float,
    ) -> NavigationResult:
        poll_dt = max(0.0, float(self.cfg.step_dt_s))
        self._nav_active = True
        try:
            # Sync real current 3D pose before planning corridor waypoints
            self._refresh_live_state(timeout_s=2.0)

            self.supervisor.compute_cmd_vel(now_s=self._clock())
            avoid_north = bool(self.supervisor.waiting_for_clear_path and self.supervisor.reroute_requested)
            rerouted = avoid_north
            bypass_attempted = avoid_north
            if avoid_north:
                self.supervisor.acknowledge_reroute(now_s=self._clock())

            def _plan_and_start(use_bypass: bool) -> tuple[list[list[float]], dict[str, Any]]:
                with self._lock:
                    cur_xy = (self._pose.x, self._pose.y)
                wps = self.plan_corridor_waypoints(
                    cur_xy,
                    (x, y),
                    yaw_deg,
                    station_id=station_id,
                    avoid_north_aisle=use_bypass,
                )
                with self._lock:
                    self._active_path = [
                        [round(cur_xy[0], 3), round(cur_xy[1], 3)],
                        *[[round(float(wp[0]), 3), round(float(wp[1]), 3)] for wp in wps],
                    ]
                    self._rerouting = use_bypass
                with self._kit_lock:
                    res = self.kit.start_walk_to(
                        wps,
                        max_speed_mps=float(self.cfg.walk_max_speed_mps),
                        pos_tol_m=float(self.cfg.walk_pos_tol_m),
                        yaw_tol_deg=float(self.cfg.walk_yaw_tol_deg),
                    )
                return wps, (res if isinstance(res, dict) else {"ok": False, "error": "Invalid start_walk_to reply"})

            remaining_wps, start_res = _plan_and_start(avoid_north)
            if not start_res.get("ok"):
                with self._lock:
                    self._active_path = []
                    self._rerouting = False
                return NavigationResult(
                    status="failed",
                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                    duration_s=round(max(0.0, self._clock() - start), 3),
                    rerouted=rerouted,
                    error_code="ISAAC_WALK_START_FAILED",
                    error_message=str(start_res.get("error") or "start_walk_to failed"),
                )

            last_tick = self._clock()
            was_obs_waiting = False
            consecutive_poll_failures = 0

            while True:
                # 1. Check E-STOP
                if self.supervisor.estop or self._estop_latched:
                    self._stop_kit_walk(estop=True)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="estop",
                        final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                        error_code="ESTOP_ACTIVE",
                        error_message="Emergency stop latched during live Isaac walk",
                    )

                # 2. Check cancel_check
                if callable(cancel_check):
                    flag = cancel_check()
                    if flag in ("paused", "cancelled", "low_battery") or flag is True:
                        self._stop_kit_walk(estop=False)
                        st = flag if isinstance(flag, str) else "cancelled"
                        with self._lock:
                            if st != "paused":
                                self._active_path = []
                            self._rerouting = False
                        return NavigationResult(
                            status=st,
                            final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                            duration_s=round(max(0.0, self._clock() - start), 3),
                            rerouted=rerouted,
                        )

                # 3. Check pause_check (stop walk -> wait until unpaused -> replan & resume!)
                if callable(pause_check) and pause_check():
                    self._stop_kit_walk(estop=False)
                    while pause_check():
                        if self.supervisor.estop or self._estop_latched:
                            self._stop_kit_walk(estop=True)
                            with self._lock:
                                self._active_path = []
                                self._rerouting = False
                            return NavigationResult(
                                status="estop",
                                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                                duration_s=round(max(0.0, self._clock() - start), 3),
                                rerouted=rerouted,
                                error_code="ESTOP_ACTIVE",
                                error_message="Emergency stop latched while paused",
                            )
                        if callable(cancel_check):
                            flag = cancel_check()
                            if flag in ("cancelled", "low_battery") or flag is True:
                                self._stop_kit_walk(estop=False)
                                st = flag if isinstance(flag, str) else "cancelled"
                                with self._lock:
                                    self._active_path = []
                                    self._rerouting = False
                                return NavigationResult(
                                    status=st,
                                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                                    duration_s=round(max(0.0, self._clock() - start), 3),
                                    rerouted=rerouted,
                                )
                        if poll_dt > 0.0:
                            time.sleep(poll_dt)
                    # Resumed after pause: refresh real pose, replan corridor & restart walk
                    self._refresh_live_state(timeout_s=2.0)
                    remaining_wps, start_res = _plan_and_start(avoid_north)
                    if not start_res.get("ok"):
                        with self._lock:
                            self._active_path = []
                            self._rerouting = False
                        return NavigationResult(
                            status="failed",
                            final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                            duration_s=round(max(0.0, self._clock() - start), 3),
                            rerouted=rerouted,
                            error_code="ISAAC_WALK_RESUME_FAILED",
                            error_message=str(start_res.get("error") or "Failed to resume walk after pause"),
                        )
                    last_tick = self._clock()
                    continue

                # 4. Localization & battery guards
                if not self.supervisor.localization_ok or self.supervisor.intervention_required:
                    self._stop_kit_walk(estop=False)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="localization_lost",
                        final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                        error_code="LOCALIZATION_LOST",
                        error_message="Localization invalid during live walk",
                    )

                if self.battery.needs_return_to_charge and not is_dock_return and not self._is_dock_target(x, y):
                    self._stop_kit_walk(estop=False)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="low_battery",
                        final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                        error_code="BATTERY_LOW",
                        error_message=f"Battery at {self.battery.pct:.1f}%",
                    )

                now = self._clock()
                if (now - start) >= timeout_s:
                    self._stop_kit_walk(estop=False)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="failed",
                        final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                        duration_s=round(max(0.0, now - start), 3),
                        rerouted=rerouted,
                        error_code="ISAAC_WALK_TIMEOUT",
                        error_message=f"Live Isaac walk timed out after {timeout_s:.1f}s",
                    )

                # 5. Poll live state from Isaac Sim Kit
                state = self._refresh_live_state(timeout_s=2.0)
                dt_step = max(0.0, now - last_tick)
                if dt_step <= 0.0:
                    dt_step = poll_dt if poll_dt > 0.0 else 0.05
                last_tick = now

                if state is None:
                    consecutive_poll_failures += 1
                    if consecutive_poll_failures >= 12:
                        self._stop_kit_walk(estop=False)
                        with self._lock:
                            self._active_path = []
                            self._rerouting = False
                        return NavigationResult(
                            status="failed",
                            final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                            duration_s=round(max(0.0, self._clock() - start), 3),
                            rerouted=rerouted,
                            error_code="ISAAC_STATE_UNREACHABLE",
                            error_message="Lost telemetry from Isaac Sim during live walk",
                        )
                    if poll_dt > 0.0:
                        time.sleep(poll_dt)
                    continue
                consecutive_poll_failures = 0

                with self._lock:
                    cur_pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
                    cur_vx, cur_vy, cur_wz = self._vx, self._vy, self._wz
                    w_status = self._walk_status
                    w_error = self._walk_error
                    obs_dist = self._live_obstacle_distance_m
                    obs_wait = self._live_obstacle_wait_elapsed_s

                # Step battery drain proportionally to live motion
                self.battery.step(
                    dt_step,
                    vx=cur_vx,
                    vy=cur_vy,
                    wz=cur_wz,
                    robot_xy=(cur_pose.x, cur_pose.y),
                )

                # Trim passed waypoints from self._active_path
                trim_radius = max(0.45, float(self.cfg.walk_pos_tol_m) * 2.0)
                while (
                    len(remaining_wps) > 1
                    and math.hypot(cur_pose.x - float(remaining_wps[0][0]), cur_pose.y - float(remaining_wps[0][1]))
                    <= trim_radius
                ):
                    remaining_wps.pop(0)
                with self._lock:
                    self._active_path = [
                        [round(cur_pose.x, 3), round(cur_pose.y, 3)],
                        *[[round(float(wp[0]), 3), round(float(wp[1]), 3)] for wp in remaining_wps],
                    ]

                # Emit obstacle transition notifications
                if w_status == "obstacle_waiting" and not was_obs_waiting:
                    was_obs_waiting = True
                    self._emit_obstacle(
                        "stopped",
                        {"distance_m": obs_dist, "wait_limit_s": 10.0, "pose": cur_pose.to_dict()},
                    )
                elif was_obs_waiting and w_status == "walking":
                    was_obs_waiting = False
                    self._emit_obstacle("cleared", {"wait_elapsed_s": obs_wait})

                # 6. Handle walk status outcomes
                if w_status == "blocked_timeout":
                    was_obs_waiting = False
                    if not bypass_attempted:
                        bypass_attempted = True
                        avoid_north = True
                        rerouted = True
                        remaining_wps, start_res = _plan_and_start(True)
                        ev_rec = {
                            "ts": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
                            "station_id": station_id,
                            "from_xy": [round(cur_pose.x, 3), round(cur_pose.y, 3)],
                            "distance_m": obs_dist,
                            "wait_elapsed_s": obs_wait,
                            "bypass_waypoints": remaining_wps,
                        }
                        with self._lock:
                            self._reroute_events.append(ev_rec)
                        self._emit_obstacle("rerouted", ev_rec)
                        if not start_res.get("ok"):
                            with self._lock:
                                self._active_path = []
                                self._rerouting = False
                            return NavigationResult(
                                status="failed",
                                final_pose=cur_pose,
                                duration_s=round(max(0.0, self._clock() - start), 3),
                                rerouted=True,
                                error_code="ISAAC_BYPASS_START_FAILED",
                                error_message=str(start_res.get("error") or "Bypass walk failed to start"),
                            )
                        continue
                    self._stop_kit_walk(estop=False)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="unreachable",
                        final_pose=cur_pose,
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                        error_code="PATH_BLOCKED",
                        error_message="Primary and bypass corridors both blocked",
                    )

                if w_status == "reached":
                    # Hold camera stabilization before returning so PTZ frame settles cleanly
                    stab_s = self._stabilize_duration_s()
                    if stab_s > 0.0:
                        stab_end = time.monotonic() + stab_s
                        while time.monotonic() < stab_end:
                            if self.supervisor.estop or self._estop_latched:
                                self._stop_kit_walk(estop=True)
                                with self._lock:
                                    self._active_path = []
                                    self._rerouting = False
                                return NavigationResult(
                                    status="estop",
                                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                                    duration_s=round(max(0.0, self._clock() - start), 3),
                                    rerouted=rerouted,
                                    error_code="ESTOP_ACTIVE",
                                    error_message="Emergency stop during stabilization",
                                )
                            if callable(cancel_check) and cancel_check():
                                self._stop_kit_walk(estop=False)
                                with self._lock:
                                    self._active_path = []
                                    self._rerouting = False
                                return NavigationResult(
                                    status="cancelled",
                                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                                    duration_s=round(max(0.0, self._clock() - start), 3),
                                    rerouted=rerouted,
                                )
                            time.sleep(min(0.05, max(0.0, stab_end - time.monotonic())))
                        self._refresh_live_state(timeout_s=1.5)
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                        self._live_obstacle_detected = False
                        self._live_obstacle_distance_m = None
                        self._live_obstacle_wait_elapsed_s = 0.0
                        final_pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
                    return NavigationResult(
                        status="blocked_rerouted" if rerouted else "reached",
                        final_pose=final_pose,
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                    )

                if w_status == "cancelled":
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="estop" if (self.supervisor.estop or self._estop_latched) else "cancelled",
                        final_pose=cur_pose,
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                    )

                if w_status == "failed":
                    with self._lock:
                        self._active_path = []
                        self._rerouting = False
                    return NavigationResult(
                        status="failed",
                        final_pose=cur_pose,
                        duration_s=round(max(0.0, self._clock() - start), 3),
                        rerouted=rerouted,
                        error_code="ISAAC_WALK_FAILED",
                        error_message=w_error or "Isaac live walk failed",
                    )

                if poll_dt > 0.0:
                    time.sleep(poll_dt)
        finally:
            self._nav_active = False

    # ------------------------------------------------------------ Camera/Dock
    def _fetch_http_camera(self) -> tuple[bytes | None, np.ndarray | None]:
        """Try fetching fresh JPEG or RGB frame from the live PTZ HTTP server (port 8765)."""
        cam = self.camera
        if cam is None:
            return None, None
        fetch_jpeg = getattr(cam, "fetch_latest_jpeg", None)
        if callable(fetch_jpeg):
            try:
                raw = fetch_jpeg(overlay=False)
            except TypeError:
                try:
                    raw = fetch_jpeg()
                except Exception:
                    raw = None
            except Exception:
                raw = None
            if raw:
                return bytes(raw), None
        fetch_rgb = getattr(cam, "fetch_latest_rgb", None)
        if callable(fetch_rgb):
            try:
                rgb = fetch_rgb(overlay=False)
            except TypeError:
                try:
                    rgb = fetch_rgb()
                except Exception:
                    rgb = None
            except Exception:
                rgb = None
            if rgb is not None:
                return None, np.ascontiguousarray(rgb, dtype=np.uint8)
        return None, None

    def _fetch_kit_camera_rgb(self) -> np.ndarray | None:
        if not self._connected or not callable(getattr(self.kit, "capture_frame", None)):
            return None
        try:
            with self._kit_lock:
                try:
                    rgb = self.kit.capture_frame(timeout_s=1.5)
                except TypeError:
                    rgb = self.kit.capture_frame()
        except Exception:
            return None
        if rgb is None:
            return None
        return np.ascontiguousarray(rgb, dtype=np.uint8)

    def get_live_camera_jpeg(self) -> bytes | None:
        """Fast-path live PTZ JPEG bytes from HTTP 8765 with fallback to Kit 8227 and cached frame."""
        jpeg, rgb = self._fetch_http_camera()
        if jpeg is not None:
            with self._lock:
                self._last_camera_jpeg = jpeg
                self._last_camera_ts = time.monotonic()
            return jpeg
        if rgb is not None:
            try:
                jpeg = encode_jpeg(rgb, quality=82)
            except Exception:
                jpeg = None
            with self._lock:
                self._last_camera_rgb = rgb
                if jpeg is not None:
                    self._last_camera_jpeg = jpeg
                self._last_camera_ts = time.monotonic()
            if jpeg is not None:
                return jpeg

        kit_rgb = self._fetch_kit_camera_rgb()
        if kit_rgb is not None:
            try:
                jpeg = encode_jpeg(kit_rgb, quality=82)
            except Exception:
                jpeg = None
            with self._lock:
                self._last_camera_rgb = kit_rgb
                if jpeg is not None:
                    self._last_camera_jpeg = jpeg
                self._last_camera_ts = time.monotonic()
            if jpeg is not None:
                return jpeg

        with self._lock:
            return self._last_camera_jpeg

    def get_live_camera_rgb(self) -> np.ndarray:
        """Return fresh live 3D PTZ RGB uint8 array (HTTP 8765 -> Kit 8227 -> cached -> standby)."""
        jpeg, rgb = self._fetch_http_camera()
        if jpeg is not None:
            try:
                rgb = decode_image_bytes(jpeg)
            except Exception:
                rgb = None
        if rgb is not None:
            with self._lock:
                self._last_camera_rgb = rgb
                if jpeg is not None:
                    self._last_camera_jpeg = jpeg
                self._last_camera_ts = time.monotonic()
            return rgb.copy()

        kit_rgb = self._fetch_kit_camera_rgb()
        if kit_rgb is not None:
            with self._lock:
                self._last_camera_rgb = kit_rgb
                self._last_camera_ts = time.monotonic()
            return kit_rgb.copy()

        with self._lock:
            if self._last_camera_rgb is not None:
                return self._last_camera_rgb.copy()
            if self._last_camera_jpeg is not None:
                try:
                    decoded = decode_image_bytes(self._last_camera_jpeg)
                    self._last_camera_rgb = decoded
                    return decoded.copy()
                except Exception:
                    pass
        return _standby_camera_frame()

    def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
        rgb: np.ndarray | None = None
        jpeg, http_rgb = self._fetch_http_camera()
        if jpeg is not None:
            try:
                rgb = decode_image_bytes(jpeg)
            except Exception:
                rgb = None
        elif http_rgb is not None:
            rgb = http_rgb

        if rgb is None:
            rgb = self._fetch_kit_camera_rgb()

        if rgb is not None:
            with self._lock:
                self._last_camera_rgb = rgb
                if jpeg is not None:
                    self._last_camera_jpeg = jpeg
                self._last_camera_ts = time.monotonic()
        else:
            # Reuse very recent cached valid frame (<1.5s) to absorb single-frame HTTP hiccups
            with self._lock:
                if self._last_camera_rgb is not None and (time.monotonic() - self._last_camera_ts) <= 1.5:
                    rgb = self._last_camera_rgb.copy()

        if rgb is None:
            raise RuntimeError(
                "No RGB frame available from Isaac FrontCamera / PTZ HTTP server "
                f"(url={self.cfg.camera_http_url}, kit={self.cfg.isaac_host}:{self.cfg.isaac_port})"
            )
        ts = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")
        with self._lock:
            pose = RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg)
        return CapturedFrame(
            image_rgb=rgb,
            width=int(rgb.shape[1]),
            height=int(rgb.shape[0]),
            timestamp_utc=ts,
            source="isaac",
            lighting=lighting,
            pose=pose,
            station_hint=station_id,
        )

    def dock_and_charge(self, target_pct: float = 85.0, cancel_check: Any = None) -> bool:
        dock_x, dock_y = self.battery.dock_xy
        docked, _dist = self.battery.check_docked((self._pose.x, self._pose.y))
        if not docked:
            res = self.navigate_to(
                dock_x, dock_y, 90.0, timeout_s=240.0, cancel_check=cancel_check, is_dock_return=True
            )
            if res.status not in ("reached", "blocked_rerouted"):
                return False
        if not self.battery.start_charging((self._pose.x, self._pose.y)):
            return False

        # Step charging curve cleanly until target_pct is reached
        max_steps = 10_000
        for _ in range(max_steps):
            if self.supervisor.estop or self._estop_latched:
                self.battery.stop_charging()
                return False
            if callable(cancel_check):
                flag = cancel_check()
                if flag in ("paused", "cancelled") or flag is True:
                    self.battery.stop_charging()
                    return False
            if self.battery.pct >= target_pct:
                self.battery.stop_charging()
                return True
            self.battery.step(1.0, robot_xy=(self._pose.x, self._pose.y))
        return self.battery.pct >= target_pct

    # --------------------------------------------------------- Fault injection
    def inject_fault(self, fault_type: str, params: dict[str, Any] | None = None) -> None:
        p = params or {}
        now = self._clock()
        self._active_faults[fault_type] = p
        if fault_type == "low_battery":
            self.battery.set_level(float(p.get("battery_pct", 18.0)))
        elif fault_type == "dynamic_obstacle":
            self.supervisor.update_obstacle_distance(
                float(p.get("distance_m", 0.85)),
                float(p.get("bearing_rad", 0.0)),
                now_s=now,
            )
        elif fault_type == "localization_lost":
            self.supervisor.update_amcl_covariance(
                float(p.get("cov_xx", 0.9)),
                float(p.get("cov_yy", 0.9)),
                float(p.get("cov_yaw", 0.6)),
                now_s=now,
            )
        elif fault_type == "estop":
            self.safe_stop()

    def sync_instruments_live(
        self,
        readings_map: dict[str, float],
        defects: dict[str, str] | None = None,
        *,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Delegate live 3D instrument synchronization to the underlying Kit client."""
        if hasattr(self.kit, "apply_readings_live"):
            return self.kit.apply_readings_live(readings_map, defects=defects, timeout_s=timeout_s)
        return {"ok": False, "isaac_synced": False, "result": None, "error": "Kit client does not support live sync"}

    def control_worker_patrol(
        self,
        action: str,
        *,
        loop: bool = True,
        hold_s: float = 10.5,
        park: bool = True,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Delegate live 3D Worker01 patrol control to the underlying Kit client."""
        if hasattr(self.kit, "control_worker_patrol"):
            return self.kit.control_worker_patrol(
                action, loop=loop, hold_s=hold_s, park=park, timeout_s=timeout_s
            )
        return {"ok": False, "isaac_synced": False, "result": None, "error": "Kit client does not support worker patrol"}

    def clear_faults(self) -> None:
        now = self._clock()
        with self._lock:
            self._active_faults.clear()
            self._estop_latched = False
            self._live_obstacle_detected = False
            self._live_obstacle_distance_m = None
            self._live_obstacle_wait_elapsed_s = 0.0
            self._rerouting = False
        self.supervisor.update_obstacle_distance(None, None, now_s=now)
        self.supervisor.resolve_intervention(actor="system", now_s=now)
        self.supervisor.clear_estop(actor="system", now_s=now)
