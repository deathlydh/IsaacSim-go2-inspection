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
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time
from typing import Any, Callable

import numpy as np

from adapters.base import CapturedFrame, NavigationResult, RobotHAL, RobotPose, RobotTelemetry
from adapters.battery_sim import BatteryConfig, BatterySimulator

ROOT = Path(__file__).resolve().parents[1]
ROS_DIR = str(ROOT / "tools/ros")
ISAAC_DIR = str(ROOT / "tools/isaac")
for _d in (ROS_DIR, ISAAC_DIR):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from camera_ros_bridge import BackendFrameClient, decode_image_bytes  # noqa: E402
from obstacle_supervisor import MotionSafetySupervisor, SupervisorConfig  # noqa: E402


DEFAULT_CALIBRATION = ROOT / "sites/factory_v2/nav2/nav2_calibration.json"
DEFAULT_SITE = ROOT / "sites/factory_v2/site.json"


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
    backend_url: str | None = None
    probe_timeout_s: float = 1.5
    step_dt_s: float = 0.25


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
            "    _cam = _reg.get('/World/Robot/base/front_camera') or next(iter(_reg.values()), None)\n"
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
    def build_apply_readings_snippet(
        readings_map: dict[str, float],
        defects: dict[str, str] | None = None,
        repo_root: str | Path | None = None,
    ) -> str:
        """Build Python snippet invoking `tools.isaac.live_scene_controller.apply_readings_live`."""
        root_str = str(Path(repo_root).resolve() if repo_root is not None else ROOT)
        clean_readings = {str(k): float(v) for k, v in readings_map.items()}
        clean_defects = {str(k): str(v) for k, v in defects.items()} if defects else None
        return (
            "import json, sys\n"
            f"repo_root = {root_str!r}\n"
            "if repo_root not in sys.path: sys.path.insert(0, repo_root)\n"
            "from tools.isaac.live_scene_controller import apply_readings_live\n"
            f"readings_map = {json.dumps(clean_readings, ensure_ascii=False)}\n"
            f"defects = {json.dumps(clean_defects, ensure_ascii=False) if clean_defects is not None else 'None'}\n"
            "print(json.dumps(apply_readings_live(readings_map, defects=defects), ensure_ascii=False))\n"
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
        root_str = str(Path(repo_root).resolve() if repo_root is not None else ROOT)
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
            "import json, sys\n"
            f"repo_root = {root_str!r}\n"
            "if repo_root not in sys.path: sys.path.insert(0, repo_root)\n"
            f"from tools.isaac.live_scene_controller import {fn}\n"
            f"print(json.dumps({call}, ensure_ascii=False))\n"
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


class SimGo2Adapter(RobotHAL):
    """RobotHAL adapter bridging MissionManager to Isaac Sim 6.1 + ROS 2 Nav2 (domain 45)."""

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
        self.supervisor = supervisor or MotionSafetySupervisor(SupervisorConfig(), clock=self._clock)
        self.battery = battery or BatterySimulator(BatteryConfig())
        self.kit = kit_client or TcpKitClient(
            self.cfg.isaac_host, self.cfg.isaac_port, timeout_s=self.cfg.probe_timeout_s
        )
        self.nav2 = nav2_client or WslNav2Client(
            distro=self.cfg.wsl_distro, domain_id=self.cfg.ros_domain_wsl
        )
        self.camera = camera_client or (
            BackendFrameClient(self.cfg.camera_http_url, fetch_path="/latest.jpg")
            if self.cfg.camera_http_url
            else None
        )

        self.calibration: dict[str, Any] = self._load_calibration()
        dock_w = self.calibration.get("dock_pose_world", {"x": -12.0, "y": -8.3, "yaw_deg": 90.0})
        self._pose = RobotPose(
            float(dock_w["x"]), float(dock_w["y"]), float(dock_w.get("yaw_deg", 90.0))
        )
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._connected = False
        self._nav2_ready = False
        self._manual_mode = False
        self._rerouting = False
        self._active_path: list[list[float]] = []
        self._lidar_points: list[list[float]] = []
        self._last_error: str | None = None
        self._active_faults: dict[str, Any] = {}

    def _load_calibration(self) -> dict[str, Any]:
        if self.cfg.calibration_path.is_file():
            return json.loads(self.cfg.calibration_path.read_text(encoding="utf-8"))
        # Fallback analytical Factory V2 spawn calibration if file hasn't been generated yet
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

    # --------------------------------------------------------- RobotHAL basics
    @property
    def last_error(self) -> str | None:
        return self._last_error

    @property
    def nav2_available(self) -> bool:
        return self._nav2_ready

    def connect(self) -> bool:
        kit_ok = bool(self.kit.connect())
        nav_ok = bool(self.nav2.probe()) if kit_ok else False
        self._connected = kit_ok
        self._nav2_ready = nav_ok
        if not kit_ok:
            self._last_error = getattr(self.kit, "last_error", "Isaac Sim offline")
            return False
        if not nav_ok:
            self._last_error = getattr(self.nav2, "last_error", "WSL2 ROS 2 Nav2 offline")
        else:
            self._last_error = None
        self.supervisor.update_tf(now_s=self._clock())
        return True

    def disconnect(self) -> None:
        self.stop()
        self.kit.disconnect()
        self._connected = False
        self._nav2_ready = False

    def get_telemetry(self) -> RobotTelemetry:
        now = self._clock()
        safety = self.supervisor.safety_state_payload(now_s=now)
        obs = self.supervisor.dynamic_obstacle_payload(now_s=now)
        bat = self.battery.snapshot()
        docked, _dist = self.battery.check_docked((self._pose.x, self._pose.y))

        obstacle_xy = None
        if obs["detected"] and obs["distance_m"] is not None:
            ang = math.radians(self._pose.yaw_deg) + (obs["bearing_rad"] or 0.0)
            obstacle_xy = (
                round(self._pose.x + obs["distance_m"] * math.cos(ang), 3),
                round(self._pose.y + obs["distance_m"] * math.sin(ang), 3),
            )

        return RobotTelemetry(
            pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
            vx=round(self._vx, 3),
            vy=round(self._vy, 3),
            wz=round(self._wz, 3),
            connected=self._connected,
            localization_ok=safety["localization_ok"] and not safety["intervention_required"],
            localization_cov=safety["localization_cov"],
            battery_pct=bat.pct,
            charging=bat.charging,
            docked=docked,
            voltage_v=bat.voltage_v,
            remaining_min=bat.remaining_min,
            dock_xy=self.battery.dock_xy,
            estop_active=safety["estop"],
            obstacle_detected=obs["detected"],
            obstacle_distance_m=obs["distance_m"],
            obstacle_xy=obstacle_xy,
            obstacle_wait_elapsed_s=obs["wait_elapsed_s"],
            obstacle_wait_limit_s=obs["wait_limit_s"],
            rerouting=self._rerouting or obs["reroute_requested"],
            manual_mode=self._manual_mode,
            lidar_points=list(self._lidar_points),
            active_path=list(self._active_path),
            mode=self.mode_name,
        )

    def stop(self) -> None:
        self._vx = self._vy = self._wz = 0.0
        self.supervisor.update_cmd_vel(0.0, 0.0, 0.0, now_s=self._clock())
        self.kit.stop()

    def safe_stop(self) -> None:
        self._vx = self._vy = self._wz = 0.0
        self.supervisor.trigger_estop("SimGo2Adapter safe_stop", actor="operator")
        self.kit.stop()

    def clear_safe_stop(self) -> None:
        self.supervisor.clear_estop(actor="operator", now_s=self._clock())

    def set_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        now = self._clock()
        if self.supervisor.estop or not self._connected:
            self._vx = self._vy = self._wz = 0.0
            return False
        self._manual_mode = True
        safe = self.supervisor.update_cmd_vel(vx, vy, wz, now_s=now)
        self._vx, self._vy, self._wz = safe.vx, safe.vy, safe.wz
        ok = bool(self.kit.send_velocity(safe.vx, safe.vy, safe.wz, duration_s=duration_s))
        self.battery.step(
            max(0.0, duration_s),
            vx=safe.vx,
            vy=safe.vy,
            wz=safe.wz,
            robot_xy=(self._pose.x, self._pose.y),
        )
        return ok

    # -------------------------------------------------------------- Navigation
    def _is_dock_target(self, x: float, y: float) -> bool:
        dx, dy = self.battery.dock_xy
        return math.hypot(x - dx, y - dy) <= self.battery.cfg.dock_radius_m

    def navigate_to(
        self,
        x: float,
        y: float,
        yaw_deg: float,
        station_id: str | None = None,
        timeout_s: float = 60.0,
        cancel_check: Any = None,
        *,
        is_dock_return: bool = False,
    ) -> NavigationResult:
        _ = is_dock_return
        start = self._clock()
        self._manual_mode = False
        self._rerouting = False

        if self.supervisor.estop:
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

        if not self._nav2_ready:
            return NavigationResult(
                status="failed",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="ROS2_NAV2_OFFLINE",
                error_message=self._last_error or "WSL2 ROS 2 Nav2 is not ready",
            )

        if not self.supervisor.localization_ok or self.supervisor.intervention_required:
            self.stop()
            return NavigationResult(
                status="localization_lost",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="LOCALIZATION_LOST",
                error_message="AMCL/TF localization invalid; navigation blocked",
            )

        if self.battery.needs_return_to_charge and not self._is_dock_target(x, y):
            self.stop()
            return NavigationResult(
                status="low_battery",
                final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                error_code="BATTERY_LOW",
                error_message=f"Battery at {self.battery.pct:.1f}% (<= {self.battery.cfg.return_threshold_pct:.0f}%)",
            )

        if callable(cancel_check):
            flag = cancel_check()
            if flag in ("paused", "cancelled") or flag is True:
                self.stop()
                return NavigationResult(
                    status="paused" if flag == "paused" else "cancelled",
                    final_pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
                )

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
            # Prefer exact calibrated station map_pose when station_id matches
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

    # ------------------------------------------------------------ Camera/Dock
    def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
        rgb: np.ndarray | None = None
        if self.camera is not None:
            rgb = self.camera.fetch_latest_rgb(overlay=False)
        if rgb is None and self._connected and hasattr(self.kit, "capture_frame"):
            rgb = self.kit.capture_frame()
        if rgb is None:
            raise RuntimeError(
                "No RGB frame available from Isaac FrontCamera / camera_bridge_node "
                f"(url={self.cfg.camera_http_url}, kit={self.cfg.isaac_host}:{self.cfg.isaac_port})"
            )
        ts = datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")
        return CapturedFrame(
            image_rgb=rgb,
            width=int(rgb.shape[1]),
            height=int(rgb.shape[0]),
            timestamp_utc=ts,
            source="isaac",
            lighting=lighting,
            pose=RobotPose(self._pose.x, self._pose.y, self._pose.yaw_deg),
            station_hint=station_id,
        )

    def dock_and_charge(self, target_pct: float = 85.0, cancel_check: Any = None) -> bool:
        dock_x, dock_y = self.battery.dock_xy
        docked, _dist = self.battery.check_docked((self._pose.x, self._pose.y))
        if not docked:
            res = self.navigate_to(dock_x, dock_y, 90.0, timeout_s=120.0, cancel_check=cancel_check)
            if res.status not in ("reached", "blocked_rerouted"):
                return False
        if not self.battery.start_charging((self._pose.x, self._pose.y)):
            return False

        # Step charging curve cleanly until target_pct is reached
        max_steps = 10_000
        for _ in range(max_steps):
            if self.supervisor.estop:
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
        self._active_faults.clear()
        self.supervisor.update_obstacle_distance(None, None, now_s=now)
        self.supervisor.resolve_intervention(actor="system", now_s=now)
        self.supervisor.clear_estop(actor="system", now_s=now)
