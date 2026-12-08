"""Comprehensive tests for BatterySimulator, SimGo2Adapter, and RealGo2EduAdapter (RobotHAL)."""
from __future__ import annotations

import base64
import contextlib
import io
import json
import math
from pathlib import Path
import socket
import sys
import tempfile
import threading
import time
import unittest

import numpy as np

from adapters.base import CapturedFrame, NavigationResult, RobotHAL, RobotPose, RobotTelemetry
from adapters.battery_sim import (
    BatteryConfig,
    BatterySimulator,
    POWER_SUPPLY_STATUS_CHARGING,
    POWER_SUPPLY_STATUS_DISCHARGING,
)
from adapters.mock_go2 import MockGo2Adapter
from adapters.real_go2_edu import (
    DryRunGo2Transport,
    RealGo2EduAdapter,
    Ros2Sdk2Go2Transport,
    SPORT_API_BALANCE_STAND,
    SPORT_API_MOVE,
    SPORT_API_STOP_MOVE,
    parse_lowstate_bms,
)
from adapters.sim_go2 import (
    FactoryCorridorPlanner,
    SimGo2Adapter,
    SimGo2Config,
    TcpKitClient,
    _segment_is_wall_free,
    plan_corridor_waypoints,
)

ROOT = Path(__file__).resolve().parents[1]


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.t = float(start)

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += float(dt)
        return self.t


class BatterySimulatorTest(unittest.TestCase):
    def test_discharge_motion_higher_than_idle_and_voltage_curve(self) -> None:
        idle_bat = BatterySimulator(BatteryConfig(initial_pct=90.0, time_scale=10.0))
        move_bat = BatterySimulator(BatteryConfig(initial_pct=90.0, time_scale=10.0))

        idle_bat.step(60.0, vx=0.0, vy=0.0, wz=0.0, robot_xy=(0.0, 0.0))
        move_bat.step(60.0, vx=0.45, vy=0.0, wz=0.4, robot_xy=(0.0, 0.0))

        self.assertLess(move_bat.pct, idle_bat.pct)
        self.assertGreater(idle_bat.voltage_v, 28.0)
        self.assertLess(idle_bat.voltage_v, 33.8)
        self.assertGreater(idle_bat.remaining_min, move_bat.remaining_min)

    def test_full_drain_return_dock_charge_resume_cycle(self) -> None:
        bat = BatterySimulator(BatteryConfig(initial_pct=25.0, time_scale=60.0))
        self.assertFalse(bat.needs_return_to_charge)

        # Drain away from dock until <= 20%
        while not bat.needs_return_to_charge:
            bat.step(5.0, vx=0.4, vy=0.0, wz=0.2, robot_xy=(5.0, 3.0))
        self.assertLessEqual(bat.pct, 20.0)
        self.assertTrue(bat.needs_return_to_charge)

        # Refuses to charge away from dock [-12.0, -8.3]
        self.assertFalse(bat.start_charging((5.0, 3.0)))
        self.assertFalse(bat.charging)

        # Dock at [-12.0, -8.3] -> engages charging
        docked, dist = bat.check_docked((-12.0, -8.3))
        self.assertTrue(docked)
        self.assertAlmostEqual(dist, 0.0, places=4)
        self.assertTrue(bat.start_charging((-12.0, -8.3)))
        self.assertTrue(bat.charging)

        # Charge along CC-CV curve until ready_to_resume (>= 85%)
        steps = 0
        while not bat.ready_to_resume and steps < 500:
            bat.step(2.0, robot_xy=(-12.0, -8.3))
            steps += 1
        self.assertTrue(bat.ready_to_resume)
        self.assertGreaterEqual(bat.pct, 85.0)
        self.assertFalse(bat.needs_return_to_charge)

        # Moving off dock stops charging automatically
        bat.step(1.0, vx=0.3, robot_xy=(-11.0, -8.3))
        self.assertFalse(bat.charging)
        self.assertFalse(bat.docked)

    def test_ros_battery_state_and_dock_state_serialization(self) -> None:
        bat = BatterySimulator(BatteryConfig(initial_pct=78.0))
        bat.step(1.0, vx=0.2, robot_xy=(0.0, 0.0))
        ros_d = bat.to_ros_battery_state_dict(stamp_ns=12_345_000_000)
        self.assertEqual(ros_d["header"]["stamp"], {"sec": 12, "nanosec": 345_000_000})
        self.assertEqual(ros_d["power_supply_status"], POWER_SUPPLY_STATUS_DISCHARGING)
        self.assertLess(ros_d["current"], 0.0)
        self.assertEqual(len(ros_d["cell_voltage"]), 8)
        self.assertGreater(ros_d["percentage"], 0.70)
        self.assertLessEqual(ros_d["percentage"], 1.0)

        bat.start_charging((-12.0, -8.3))
        ros_chg = bat.to_ros_battery_state_dict()
        self.assertEqual(ros_chg["power_supply_status"], POWER_SUPPLY_STATUS_CHARGING)
        self.assertGreater(ros_chg["current"], 0.0)

        dock_d = bat.dock_state_payload((-12.0, -8.3))
        self.assertTrue(dock_d["docked"])
        self.assertTrue(dock_d["charging"])
        self.assertEqual(dock_d["dock_xy"], [-12.0, -8.3])


class _FakeKitClient:
    def __init__(self, *, online: bool = True) -> None:
        self.online = online
        self.connected = False
        self.last_error = None if online else "Simulated Kit offline"
        self.commands: list[tuple[float, float, float]] = []
        self.stops = 0

    def connect(self) -> bool:
        self.connected = self.online
        return self.online

    def disconnect(self) -> None:
        self.connected = False

    def send_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        _ = duration_s
        self.commands.append((vx, vy, wz))
        return self.connected

    def stop(self) -> None:
        self.stops += 1
        self.commands.append((0.0, 0.0, 0.0))


class _FakeNav2Client:
    def __init__(self, *, online: bool = True) -> None:
        self.online = online
        self.available = False
        self.last_error = None if online else "Simulated Nav2 offline"
        self.goals: list[tuple[float, float, float]] = []
        self.bypass_calls: list[list[tuple[float, float, float]]] = []

    def probe(self) -> bool:
        self.available = self.online
        return self.online

    def navigate_to_map_pose(self, mx: float, my: float, myaw: float, timeout_s: float = 60.0) -> dict:
        _ = timeout_s
        self.goals.append((mx, my, myaw))
        return {"ok": True}

    def navigate_through_map_poses(self, poses: list[tuple[float, float, float]], timeout_s: float = 90.0) -> dict:
        _ = timeout_s
        self.bypass_calls.append(poses)
        return {"ok": True}


class _FakeCameraClient:
    def fetch_latest_rgb(self, *, overlay: bool = False) -> np.ndarray:
        _ = overlay
        return np.full((720, 1280, 3), 120, dtype=np.uint8)


class SimGo2AdapterTest(unittest.TestCase):
    def test_graceful_offline_failure_without_live_isaac(self) -> None:
        # Bind an ephemeral port and close it immediately to guarantee a closed localhost port
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.bind(("127.0.0.1", 0))
            closed_port = s.getsockname()[1]

        adapter = SimGo2Adapter(
            SimGo2Config(isaac_host="127.0.0.1", isaac_port=closed_port, probe_timeout_s=0.15)
        )
        self.assertIsInstance(adapter, RobotHAL)
        self.assertEqual(adapter.mode_name, "isaac")
        self.assertFalse(adapter.connect())
        self.assertIsNotNone(adapter.last_error)

        res = adapter.navigate_to(-14.14, -8.3, 180.0, station_id="R01")
        self.assertEqual(res.status, "failed")
        self.assertEqual(res.error_code, "ISAAC_OFFLINE")

    def test_full_hal_navigation_bypass_estop_battery_and_camera(self) -> None:
        clk = FakeClock(100.0)
        kit = _FakeKitClient(online=True)
        nav = _FakeNav2Client(online=True)
        cam = _FakeCameraClient()
        bat = BatterySimulator(BatteryConfig(initial_pct=90.0, time_scale=120.0))

        adapter = SimGo2Adapter(
            kit_client=kit,
            nav2_client=nav,
            camera_client=cam,
            battery=bat,
            clock=clk,
        )
        self.assertTrue(adapter.connect())

        # World <-> map round-trip accuracy using real Factory V2 nav2_calibration.json
        mx, my, myaw = adapter.world_to_map(13.25, -4.68, 0.0)
        back = adapter.map_to_world(mx, my, myaw)
        self.assertAlmostEqual(back.x, 13.25, places=4)
        self.assertAlmostEqual(back.y, -4.68, places=4)
        self.assertAlmostEqual(back.yaw_deg, 0.0, places=2)

        # Navigate to R01
        res = adapter.navigate_to(-14.14, -8.3, 180.0, station_id="R01")
        self.assertIsInstance(res, NavigationResult)
        self.assertEqual(res.status, "reached")
        self.assertEqual(len(nav.goals), 1)

        # Capture frame
        frame = adapter.capture_frame(station_id="R01")
        self.assertIsInstance(frame, CapturedFrame)
        self.assertEqual(frame.source, "isaac")
        self.assertEqual((frame.width, frame.height), (1280, 720))

        # Dynamic obstacle blocked >= 10 s -> triggers bypass reroute
        adapter.inject_fault("dynamic_obstacle", {"distance_m": 0.85})
        clk.advance(10.2)
        adapter.supervisor.update_tf(now_s=clk.t)
        adapter.supervisor.update_obstacle_distance(0.85, 0.0, now_s=clk.t)
        res_bypass = adapter.navigate_to(13.25, 5.7, 0.0, station_id="V01")
        self.assertEqual(res_bypass.status, "blocked_rerouted")
        self.assertTrue(res_bypass.rerouted)
        self.assertEqual(len(nav.bypass_calls), 1)

        # Low battery -> navigate away from dock returns low_battery, dock_and_charge recovers to >= 85%
        adapter.inject_fault("low_battery", {"battery_pct": 18.0})
        res_low = adapter.navigate_to(13.25, -1.0, 0.0, station_id="V03")
        self.assertEqual(res_low.status, "low_battery")
        self.assertTrue(adapter.dock_and_charge(target_pct=85.0))
        self.assertGreaterEqual(adapter.get_telemetry().battery_pct, 85.0)

        # Latched E-STOP blocks velocity and navigation until cleared
        adapter.safe_stop()
        self.assertTrue(adapter.get_telemetry().estop_active)
        self.assertFalse(adapter.set_velocity(0.3, 0.0, 0.0))
        self.assertEqual(adapter.navigate_to(-14.14, -5.4, 180.0).status, "estop")

        adapter.clear_safe_stop()
        self.assertFalse(adapter.get_telemetry().estop_active)
        self.assertTrue(adapter.set_velocity(0.25, 0.0, 0.0))
        adapter.disconnect()


class RealGo2EduAdapterTest(unittest.TestCase):
    def test_profile_schema_and_bms_decoding(self) -> None:
        profile_path = ROOT / "robots/real_go2_edu.json"
        self.assertTrue(profile_path.is_file())
        profile = json.loads(profile_path.read_text(encoding="utf-8"))
        self.assertEqual(profile["topics"]["sport_request"]["name"], "/api/sport/request")
        self.assertEqual(profile["topics"]["sport_state"]["name"], "/ut/sportstate")
        self.assertEqual(profile["topics"]["low_state"]["name"], "/ut/lowstate")
        self.assertEqual(profile["topics"]["lidar_cloud"]["name"], "/utlidar/cloud")
        self.assertEqual(profile["topics"]["front_camera_image"]["name"], "/camera/color/image_raw")
        self.assertAlmostEqual(profile["limits"]["watchdog_timeout_s"], 0.5)

        bms = parse_lowstate_bms(
            {
                "bms_state": {
                    "soc": 76,
                    "current": -3200,
                    "cell_vol": [3900] * 8,
                    "bq_ntc": [30, 32],
                    "status": 0,
                }
            }
        )
        self.assertEqual(bms.soc_pct, 76.0)
        self.assertAlmostEqual(bms.voltage_v, 31.2, places=2)
        self.assertAlmostEqual(bms.current_a, -3.2, places=2)
        self.assertFalse(bms.charging)
        self.assertAlmostEqual(bms.temperature_c, 31.0, places=1)

    def test_dry_run_hal_clamping_estop_and_independent_deadman_watchdog(self) -> None:
        transport = DryRunGo2Transport()
        adapter = RealGo2EduAdapter(
            transport=transport,
            watchdog_timeout_s=0.12,
            watchdog_poll_s=0.02,
        )
        self.assertIsInstance(adapter, RobotHAL)
        self.assertEqual(adapter.mode_name, "real_go2_edu")
        self.assertTrue(adapter.connect())

        try:
            # Verify BalanceStand sent on connect
            self.assertEqual(transport.sport_requests[-1]["api_id"], SPORT_API_BALANCE_STAND)

            # Speed clamping enforces axis bounds (0.5, 0.3, 0.8) and planar speed bound <= 0.5 m/s
            self.assertTrue(adapter.set_velocity(2.5, 0.0, 3.0))
            move_x = transport.sport_requests[-1]
            self.assertEqual(move_x["api_id"], SPORT_API_MOVE)
            self.assertAlmostEqual(move_x["parameter"]["x"], 0.5, places=4)
            self.assertAlmostEqual(move_x["parameter"]["z"], 0.8, places=4)

            self.assertTrue(adapter.set_velocity(0.0, -1.5, 0.0))
            move_y = transport.sport_requests[-1]
            self.assertAlmostEqual(move_y["parameter"]["y"], -0.3, places=4)

            self.assertTrue(adapter.set_velocity(2.5, -1.5, 3.0))
            move_diag = transport.sport_requests[-1]
            self.assertLessEqual(
                math.hypot(move_diag["parameter"]["x"], move_diag["parameter"]["y"]),
                0.5 + 1e-6,
            )

            # NaN command rejected safely
            self.assertFalse(adapter.set_velocity(float("nan"), 0.0, 0.0))

            # Independent dead-man watchdog thread MUST send StopMove automatically after timeout!
            self.assertTrue(adapter.set_velocity(0.3, 0.0, 0.0))
            time.sleep(0.28)
            self.assertGreaterEqual(adapter.watchdog_trips, 1)
            self.assertEqual(transport.sport_requests[-1]["api_id"], SPORT_API_STOP_MOVE)
            self.assertEqual(transport.velocity, [0.0, 0.0, 0.0])

            # Latched E-STOP blocks velocity and navigation until clear_safe_stop
            adapter.safe_stop()
            self.assertTrue(adapter.get_telemetry().estop_active)
            self.assertFalse(adapter.set_velocity(0.2, 0.0, 0.0))
            self.assertEqual(adapter.navigate_to(-14.14, -8.3, 180.0).status, "estop")

            adapter.clear_safe_stop()
            self.assertFalse(adapter.get_telemetry().estop_active)

            # Navigation & frame capture in dry-run
            nav_res = adapter.navigate_to(-14.14, -8.3, 180.0, station_id="R01")
            self.assertEqual(nav_res.status, "reached")
            tel = adapter.get_telemetry()
            self.assertIsInstance(tel, RobotTelemetry)
            self.assertAlmostEqual(tel.pose.x, -14.14, places=3)
            self.assertAlmostEqual(tel.battery_pct, 88.0, places=1)

            frame = adapter.capture_frame(station_id="R01")
            self.assertEqual(frame.source, "real_go2_edu")
            self.assertEqual((frame.width, frame.height), (1280, 720))

            # inject_fault is a safe no-op on physical hardware per Contract 5
            adapter.inject_fault("low_battery", {"battery_pct": 5.0})
            self.assertAlmostEqual(adapter.get_telemetry().battery_pct, 88.0, places=1)
        finally:
            adapter.disconnect()

    def test_real_ros2_transport_fails_cleanly_without_unitree_sdk(self) -> None:
        profile = json.loads((ROOT / "robots/real_go2_edu.json").read_text(encoding="utf-8"))
        transport = Ros2Sdk2Go2Transport(profile)
        self.assertFalse(transport.connect())
        self.assertIsNotNone(transport.last_error)


class _LocalMockKitServer:
    """Ephemeral localhost TCP server speaking Isaac Sim python_server JSON wire protocol."""

    def __init__(self, *, exec_locally: bool = False, delay_s: float = 0.0) -> None:
        self.exec_locally = exec_locally
        self.delay_s = delay_s
        self.received_code: list[str] = []
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.bind(("127.0.0.1", 0))
        self.port = self._sock.getsockname()[1]
        self._sock.listen(8)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        self._sock.settimeout(0.1)
        while not self._stop.is_set():
            try:
                conn, _ = self._sock.accept()
            except OSError:
                continue
            with conn:
                conn.settimeout(2.0)
                buf = bytearray()
                while True:
                    try:
                        chunk = conn.recv(65536)
                    except OSError:
                        break
                    if not chunk:
                        break
                    buf.extend(chunk)
                code = buf.decode("utf-8", errors="replace")
                if not code:
                    continue
                self.received_code.append(code)
                if self.delay_s > 0.0:
                    time.sleep(self.delay_s)
                if self.exec_locally:
                    out_io = io.StringIO()
                    ns: dict = {}
                    try:
                        with contextlib.redirect_stdout(out_io):
                            exec(code, ns, ns)
                        resp = {"status": "ok", "output": out_io.getvalue()}
                    except Exception as exc:
                        resp = {
                            "status": "error",
                            "output": out_io.getvalue(),
                            "ename": type(exc).__name__,
                            "evalue": str(exc),
                        }
                else:
                    resp = {"status": "ok", "output": '{"ok": true}'}
                try:
                    conn.sendall(json.dumps(resp).encode("utf-8"))
                except OSError:
                    pass

    def close(self) -> None:
        self._stop.set()
        self._sock.close()
        self._thread.join(timeout=1.5)


class TcpKitClientLiveProtocolTest(unittest.TestCase):
    def test_live_tcp_velocity_stop_watchdog_and_capture_frame(self) -> None:
        class _FakeControl:
            def __init__(self, sess: "_FakeSession") -> None:
                self.sess = sess
                self.stop_calls = 0

            def stop(self) -> None:
                self.stop_calls += 1
                self.sess.command[:] = 0.0

        class _FakeSession:
            def __init__(self) -> None:
                self.command = np.zeros(3, dtype=np.float32)
                self.control = _FakeControl(self)
                self.navigation = None

        sample_rgb = np.zeros((120, 160, 3), dtype=np.uint8)
        sample_rgb[:, :80] = (20, 180, 240)
        sample_rgb[:, 80:] = (230, 80, 40)

        class _FakeFrontCamera:
            def get_rgb(self) -> np.ndarray:
                return sample_rgb

        srv = _LocalMockKitServer(exec_locally=True)
        fake_sess = _FakeSession()
        orig_sess = getattr(sys, "_go2_inspection_session", None)
        orig_cams = getattr(sys, "_go2_front_cameras", None)
        sys._go2_inspection_session = fake_sess
        sys._go2_front_cameras = {"/World/Robot/base/front_camera": _FakeFrontCamera()}

        try:
            client = TcpKitClient("127.0.0.1", srv.port, timeout_s=2.0)
            self.assertTrue(client.connect())

            # execute_python raw exchange
            r = client.execute_python("print('kit-hello')")
            self.assertEqual(r["status"], "ok")
            self.assertIn("kit-hello", r["output"])

            # send_velocity clamps to safe limits and applies to active session + watchdog auto-zeros
            ok = client.send_velocity(2.5, -1.2, 3.0, duration_s=0.12)
            self.assertTrue(ok)
            self.assertEqual(client.last_command, (0.8, -0.5, 1.0))
            self.assertGreater(float(np.linalg.norm(fake_sess.command[:2])), 0.1)
            self.assertAlmostEqual(float(fake_sess.command[2]), 1.0, places=3)

            # Wait for watchdog timer to auto-zero session command
            time.sleep(0.22)
            self.assertEqual(fake_sess.command.tolist(), [0.0, 0.0, 0.0])
            self.assertGreaterEqual(fake_sess.control.stop_calls, 1)

            # stop() sends zero velocity over TCP and resets last_command
            self.assertTrue(client.send_velocity(0.4, 0.0, 0.2, duration_s=1.0))
            client.stop()
            self.assertEqual(client.last_command, (0.0, 0.0, 0.0))
            self.assertEqual(fake_sess.command.tolist(), [0.0, 0.0, 0.0])

            # capture_frame() reads already-attached FrontCamera over TCP and decodes RGB
            rgb = client.capture_frame(timeout_s=2.0)
            self.assertIsNotNone(rgb)
            assert rgb is not None
            self.assertEqual(rgb.shape, (120, 160, 3))
            self.assertEqual(rgb.dtype, np.uint8)
            # Left half bluish-cyan (B > R), right half reddish-orange (R > B)
            self.assertGreater(float(rgb[:, :60, 2].mean()), float(rgb[:, :60, 0].mean()) + 100.0)
            self.assertGreater(float(rgb[:, 100:, 0].mean()), float(rgb[:, 100:, 2].mean()) + 100.0)

            # SimGo2Adapter.connect() returns True when Kit is online even if Nav2 is offline,
            # and capture_frame() seamlessly falls back to Kit TCP when HTTP camera returns None
            class _NullHttpCam:
                def fetch_latest_rgb(self, *, overlay: bool = False) -> None:
                    _ = overlay
                    return None

            adapter = SimGo2Adapter(
                SimGo2Config(isaac_host="127.0.0.1", isaac_port=srv.port, probe_timeout_s=2.0),
                kit_client=client,
                nav2_client=_FakeNav2Client(online=False),
                camera_client=_NullHttpCam(),
            )
            self.assertTrue(adapter.connect())
            self.assertFalse(adapter.nav2_available)
            frame = adapter.capture_frame(station_id="P01")
            self.assertEqual((frame.width, frame.height), (160, 120))
            self.assertEqual(frame.source, "isaac")
            adapter.disconnect()

            # Graceful behavior when no active Go2 session exists in Kit
            sys._go2_inspection_session = None
            self.assertTrue(client.send_velocity(0.2, 0.0, 0.0, duration_s=0.1))
            parsed_out = json.loads(client.last_response["output"].strip())
            self.assertFalse(parsed_out["session_active"])
        finally:
            if orig_sess is None:
                if hasattr(sys, "_go2_inspection_session"):
                    delattr(sys, "_go2_inspection_session")
            else:
                sys._go2_inspection_session = orig_sess
            if orig_cams is None:
                if hasattr(sys, "_go2_front_cameras"):
                    delattr(sys, "_go2_front_cameras")
            else:
                sys._go2_front_cameras = orig_cams
            srv.close()

    def test_timeout_and_offline_error_handling(self) -> None:
        # Offline closed port
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.bind(("127.0.0.1", 0))
            closed_port = s.getsockname()[1]

        offline_client = TcpKitClient("127.0.0.1", closed_port, timeout_s=0.2)
        self.assertFalse(offline_client.connect())
        self.assertFalse(offline_client.send_velocity(0.3, 0.0, 0.0))
        self.assertIsNone(offline_client.capture_frame(timeout_s=0.2))
        self.assertIsNotNone(offline_client.last_error)

        # Slow server timeout handling
        slow_srv = _LocalMockKitServer(exec_locally=False, delay_s=0.45)
        try:
            timeout_client = TcpKitClient("127.0.0.1", slow_srv.port, timeout_s=0.1)
            resp = timeout_client.execute_python("print('slow')", timeout_s=0.1)
            self.assertEqual(resp["status"], "error")
            self.assertIn("timed out", resp["error"].lower())
        finally:
            slow_srv.close()


class MockGo2AdapterRtxCameraTest(unittest.TestCase):
    def test_rtx_corridor_views_zone_switching_and_obstacle_overlay(self) -> None:
        adapter = MockGo2Adapter(time_scale=0.0)
        views_dir = ROOT / "assets" / "ui_camera_views"
        self.assertTrue((views_dir / "scene_dock.png").is_file())
        self.assertTrue((views_dir / "scene_worker.png").is_file())

        # Render distinct Factory V2 zones using real RTX renders
        frame_dock = adapter.render_corridor_view(RobotPose(-12.0, -8.3, 90.0))
        frame_water = adapter.render_corridor_view(RobotPose(1.25, 3.78, 0.0))
        frame_air = adapter.render_corridor_view(RobotPose(13.25, 2.4, 0.0))

        for fr in (frame_dock, frame_water, frame_air):
            self.assertEqual(fr.shape, (540, 960, 3))
            self.assertEqual(fr.dtype, np.uint8)
            # Photorealistic RTX frames have rich spatial luminance/texture variance
            self.assertGreater(float(fr.std()), 22.0)

        # Zones produce distinctly different RTX views
        diff_dock_water = float(np.abs(frame_dock.astype(np.float32) - frame_water.astype(np.float32)).mean())
        diff_water_air = float(np.abs(frame_water.astype(np.float32) - frame_air.astype(np.float32)).mean())
        self.assertGreater(diff_dock_water, 10.0)
        self.assertGreater(diff_water_air, 10.0)

        # Verify RTX view differs substantially from procedural fallback
        with tempfile.TemporaryDirectory() as empty_dir:
            fallback_adapter = MockGo2Adapter(time_scale=0.0, camera_views_dir=Path(empty_dir))
            frame_fallback = fallback_adapter.render_corridor_view(RobotPose(1.25, 3.78, 0.0))
            self.assertEqual(frame_fallback.shape, (540, 960, 3))
            diff_rtx_vs_fallback = float(
                np.abs(frame_water.astype(np.float32) - frame_fallback.astype(np.float32)).mean()
            )
            self.assertGreater(diff_rtx_vs_fallback, 12.0)

        # Obstacle overlay adds crimson safety bounding box + distance/wait HUD
        adapter._obstacle_detected = True
        adapter._obstacle_distance_m = 1.05
        adapter._obstacle_wait_elapsed_s = 4.2
        frame_obs = adapter.render_corridor_view(RobotPose(3.25, 3.78, 0.0))
        self.assertEqual(frame_obs.shape, (540, 960, 3))
        diff_obs = float(np.abs(frame_obs.astype(np.float32) - frame_water.astype(np.float32)).mean())
        self.assertGreater(diff_obs, 10.0)

        # Count high-contrast crimson pixels (safety bbox / corner brackets / crimson alert tag)
        r_ch = frame_obs[:, :, 0].astype(np.int16)
        g_ch = frame_obs[:, :, 1].astype(np.int16)
        b_ch = frame_obs[:, :, 2].astype(np.int16)
        crimson_mask = (r_ch > 180) & (g_ch < 105) & (b_ch < 105)
        self.assertGreater(int(crimson_mask.sum()), 2500)


class _FakeDirectWalkKitClient:
    """Deterministic mock Kit 8227 client implementing live state, walk control, and camera capture."""

    def __init__(self, *, start_xy: tuple[float, float] = (-12.0, -8.3), start_yaw: float = 90.0) -> None:
        self.online = True
        self.connected = False
        self.last_error: str | None = None
        self.x, self.y, self.yaw_deg = float(start_xy[0]), float(start_xy[1]), float(start_yaw)
        self.vx, self.vy, self.wz = 0.0, 0.0, 0.0
        self.ready = True
        self.playing = True
        self.walk_status = "idle"
        self.walk_error: str | None = None
        self.obstacle_detected = False
        self.obstacle_distance_m: float | None = None
        self.obstacle_wait_elapsed_s = 0.0
        self.camera_http_port = 8765
        self.camera_http_running = True
        self.lidar_points_world: list[list[float]] = [[-11.0, -8.3], [-12.0, -7.0], [-13.5, -8.3]]

        self.ensure_camera_calls: list[int] = []
        self.start_walk_calls: list[list[list[float]]] = []
        self.stop_walk_calls: list[bool] = []
        self.stop_calls = 0
        self.fallback_rgb: np.ndarray | None = None
        # Optional scripted sequence of state dicts returned by successive get_live_state calls after start_walk_to
        self._walk_script: list[dict] = []
        self._active_target: list[float] | None = None

    def connect(self) -> bool:
        self.connected = self.online
        return self.online

    def disconnect(self) -> None:
        self.connected = False

    def ensure_camera_http_server(self, port: int = 8765, **_kwargs) -> dict:
        self.camera_http_port = int(port)
        self.camera_http_running = True
        self.ensure_camera_calls.append(int(port))
        return {"ok": True, "running": True, "port": self.camera_http_port}

    def start_walk_to(
        self,
        waypoints_xy_yaw,
        max_speed_mps: float = 0.48,
        pos_tol_m: float = 0.22,
        yaw_tol_deg: float = 6.0,
    ) -> dict:
        _ = (max_speed_mps, pos_tol_m, yaw_tol_deg)
        wps = [[float(v) for v in wp] for wp in waypoints_xy_yaw]
        self.start_walk_calls.append(wps)
        self._active_target = wps[-1] if wps else None
        self.walk_status = "walking"
        self.walk_error = None
        self.obstacle_detected = False
        self.obstacle_distance_m = None
        self.obstacle_wait_elapsed_s = 0.0
        return {"ok": True, "walk_status": "walking", "waypoints_count": len(wps)}

    def stop_walk(self, estop: bool = False) -> dict:
        self.stop_walk_calls.append(bool(estop))
        self.vx = self.vy = self.wz = 0.0
        self.walk_status = "cancelled" if (estop or self.walk_status in ("walking", "obstacle_waiting")) else "idle"
        return {"ok": True, "walk_status": self.walk_status, "estop": bool(estop)}

    def stop(self) -> None:
        self.stop_calls += 1
        self.vx = self.vy = self.wz = 0.0

    def send_velocity(self, vx: float, vy: float, wz: float, duration_s: float = 0.3) -> bool:
        _ = duration_s
        self.vx, self.vy, self.wz = vx, vy, wz
        return self.connected

    def get_live_state(self, timeout_s: float = 2.0) -> dict:
        _ = timeout_s
        if self._walk_script and self.walk_status in ("walking", "obstacle_waiting"):
            step = self._walk_script.pop(0)
            for k, v in step.items():
                setattr(self, k, v)
        elif self.walk_status == "walking" and self._active_target is not None:
            # Default immediate progression to target if no script queued
            self.x = float(self._active_target[0])
            self.y = float(self._active_target[1])
            if len(self._active_target) >= 3:
                self.yaw_deg = float(self._active_target[2])
            self.vx = 0.42
            self.walk_status = "reached"
        return {
            "ok": True,
            "playing": self.playing,
            "ready": self.ready,
            "x": self.x,
            "y": self.y,
            "yaw_deg": self.yaw_deg,
            "vx": self.vx,
            "vy": self.vy,
            "wz": self.wz,
            "walk_status": self.walk_status,
            "walk_error": self.walk_error,
            "obstacle_detected": self.obstacle_detected,
            "obstacle_distance_m": self.obstacle_distance_m,
            "obstacle_wait_elapsed_s": self.obstacle_wait_elapsed_s,
            "camera_http_port": self.camera_http_port,
            "camera_http_running": self.camera_http_running,
            "lidar_points_world": list(self.lidar_points_world),
        }

    def capture_frame(self, timeout_s: float = 1.5) -> np.ndarray | None:
        _ = timeout_s
        return self.fallback_rgb


class DirectIsaacWalkAndCorridorTest(unittest.TestCase):
    def test_corridor_path_planning_dock_to_stations_and_bypass(self) -> None:
        planner = FactoryCorridorPlanner()
        dock = (-12.0, -8.3)

        # Dock -> R01 goes straight into R01 stall with final yaw 180
        wps_r01 = plan_corridor_waypoints(dock, (-14.14, -8.3), 180.0, station_id="R01")
        self.assertEqual(len(wps_r01), 1)
        self.assertEqual(wps_r01[-1], [-14.14, -8.3, 180.0])

        # Dock -> R02 goes up R02_lane (-12.0, -5.4) then west into R02 (-14.14, -5.4, 180)
        wps_r02 = plan_corridor_waypoints(dock, (-14.14, -5.4), 180.0, station_id="R02")
        self.assertGreaterEqual(len(wps_r02), 2)
        self.assertEqual(wps_r02[0], [-12.0, -5.4])
        self.assertEqual(wps_r02[-1], [-14.14, -5.4, 180.0])

        # R01 -> R02 exits R01 back to R01_lane (-12.0, -8.3) first (never cuts through stands)
        wps_r01_r02 = plan_corridor_waypoints((-14.14, -8.3), (-14.14, -5.4), 180.0, station_id="R02")
        self.assertEqual(wps_r01_r02[0], [-12.0, -8.3])
        self.assertIn([-12.0, -5.4], wps_r01_r02)
        self.assertEqual(wps_r01_r02[-1], [-14.14, -5.4, 180.0])

        # Dock -> V04 primary uses north aisle (P04 -> east_join), NOT southern bypass
        wps_v04_primary = plan_corridor_waypoints(dock, (13.25, -4.68), 0.0, station_id="V04", avoid_north_aisle=False)
        self.assertIn([3.25, 3.78], wps_v04_primary)
        self.assertIn([8.0, 3.78], wps_v04_primary)
        self.assertNotIn([-6.5, -4.5], wps_v04_primary)
        self.assertEqual(wps_v04_primary[-1], [13.25, -4.68, 0.0])

        # Dock -> V04 with avoid_north_aisle=True routes via southern bypass corridor
        wps_v04_bypass = plan_corridor_waypoints(dock, (13.25, -4.68), 0.0, station_id="V04", avoid_north_aisle=True)
        self.assertIn([-6.5, -4.5], wps_v04_bypass)
        self.assertIn([8.0, -4.5], wps_v04_bypass)
        self.assertIn([8.0, 3.78], wps_v04_bypass)
        self.assertEqual(wps_v04_bypass[-1], [13.25, -4.68, 0.0])

        # Mid-corridor blocked pose (4.0, 3.78) west of Worker01 (5.0, 3.78) reroutes back west & south
        wps_mid_bypass = plan_corridor_waypoints(
            (4.0, 3.78), (13.25, 5.7), 0.0, station_id="V01", avoid_north_aisle=True
        )
        self.assertIn([-6.5, -4.5], wps_mid_bypass)
        self.assertIn([8.0, -4.5], wps_mid_bypass)
        self.assertEqual(wps_mid_bypass[-1], [13.25, 5.7, 0.0])
        # First move goes west toward P04 (3.25, 3.78), never east across Worker01 at x=5.0
        self.assertLess(wps_mid_bypass[0][0], 4.0)

        # Verify every single station is reachable from dock and back with zero wall crossings
        for st_id, st in planner.stations.items():
            stop = st["nominal_stop_world"]
            goal = (float(stop["x"]), float(stop["y"]))
            wps = planner.plan_corridor_waypoints(dock, goal, float(stop["yaw_deg"]), station_id=st_id)
            pts = [dock] + [(float(p[0]), float(p[1])) for p in wps]
            for a, b in zip(pts, pts[1:]):
                self.assertTrue(_segment_is_wall_free(a, b), f"Wall hit on dock->{st_id} segment {a}->{b}")
            back = planner.plan_corridor_waypoints(goal, dock, 90.0)
            bpts = [goal] + [(float(p[0]), float(p[1])) for p in back]
            for a, b in zip(bpts, bpts[1:]):
                self.assertTrue(_segment_is_wall_free(a, b), f"Wall hit on {st_id}->dock segment {a}->{b}")

    def test_direct_isaac_walk_without_nav2_connect_telemetry_lidar_and_reach(self) -> None:
        clk = FakeClock(500.0)
        kit = _FakeDirectWalkKitClient(start_xy=(-12.0, -8.3), start_yaw=90.0)
        nav = _FakeNav2Client(online=False)  # WSL2 Nav2 intentionally OFFLINE!
        bat = BatterySimulator(BatteryConfig(initial_pct=92.0, time_scale=60.0))

        adapter = SimGo2Adapter(
            SimGo2Config(step_dt_s=0.005, telemetry_poll_hz=20.0, stabilize_s=0.0),
            kit_client=kit,
            nav2_client=nav,
            camera_client=_FakeCameraClient(),
            battery=bat,
            clock=clk,
        )
        try:
            self.assertTrue(adapter.connect())
            self.assertFalse(adapter.nav2_available)
            self.assertTrue(adapter.isaac_ready)
            self.assertTrue(adapter.isaac_playing)
            self.assertTrue(adapter.direct_walk_ready)
            self.assertEqual(adapter.camera_http_port, 8765)
            self.assertEqual(adapter.mode_name, "isaac")
            self.assertEqual(kit.ensure_camera_calls, [8765])

            # Confirm background telemetry poller updates live pose and 360° LiDAR points
            kit.x, kit.y, kit.yaw_deg = -12.0, -8.2, 91.5
            kit.lidar_points_world = [[-10.2, -8.2], [-12.0, -6.1], [-14.0, -8.2]]
            time.sleep(0.12)
            tel = adapter.get_telemetry()
            self.assertTrue(tel.connected)
            self.assertAlmostEqual(tel.pose.y, -8.2, places=2)
            self.assertEqual(len(tel.lidar_points), 3)

            # Script multi-step direct walk from dock to R02
            kit._walk_script = [
                {"x": -12.0, "y": -6.8, "yaw_deg": 90.0, "vx": 0.45, "walk_status": "walking"},
                {"x": -12.0, "y": -5.4, "yaw_deg": 180.0, "vx": 0.40, "walk_status": "walking"},
                {"x": -14.14, "y": -5.4, "yaw_deg": 180.0, "vx": 0.0, "walk_status": "reached"},
            ]
            res = adapter.navigate_to(-14.14, -5.4, 180.0, station_id="R02")
            self.assertEqual(res.status, "reached")
            self.assertFalse(res.rerouted)
            self.assertAlmostEqual(res.final_pose.x, -14.14, places=2)
            self.assertAlmostEqual(res.final_pose.y, -5.4, places=2)
            self.assertAlmostEqual(res.final_pose.yaw_deg, 180.0, places=1)
            self.assertEqual(len(kit.start_walk_calls), 1)
            self.assertEqual(kit.start_walk_calls[0][-1], [-14.14, -5.4, 180.0])
            self.assertEqual(adapter.get_telemetry().active_path, [])
            self.assertLess(adapter.get_telemetry().battery_pct, 92.0)
        finally:
            adapter.disconnect()
            self.assertFalse(adapter.direct_walk_ready)

    def test_direct_isaac_walk_cancel_pause_and_estop(self) -> None:
        clk = FakeClock(200.0)
        kit = _FakeDirectWalkKitClient(start_xy=(-12.0, -8.3), start_yaw=90.0)
        adapter = SimGo2Adapter(
            SimGo2Config(step_dt_s=0.005, telemetry_poll_hz=0.0, stabilize_s=0.0),
            kit_client=kit,
            nav2_client=_FakeNav2Client(online=False),
            camera_client=_FakeCameraClient(),
            clock=clk,
        )
        self.assertTrue(adapter.connect())

        # 1. Cancel mid-walk via cancel_check
        polls = {"n": 0}
        kit._walk_script = [
            {"x": -12.0, "y": -7.0, "yaw_deg": 90.0, "vx": 0.4, "walk_status": "walking"},
            {"x": -12.0, "y": -6.0, "yaw_deg": 90.0, "vx": 0.4, "walk_status": "walking"},
        ]

        def cancel_on_second():
            polls["n"] += 1
            return "cancelled" if polls["n"] >= 3 else None

        res_cancel = adapter.navigate_to(-14.14, -5.4, 180.0, station_id="R02", cancel_check=cancel_on_second)
        self.assertEqual(res_cancel.status, "cancelled")
        self.assertIn(False, kit.stop_walk_calls)

        # 2. Pause via pause_check -> stops walk, waits, unpauses -> replans & resumes to reach goal!
        kit.start_walk_calls.clear()
        kit.stop_walk_calls.clear()
        kit.x, kit.y, kit.yaw_deg = -12.0, -8.3, 90.0
        kit._walk_script = [
            {"x": -12.0, "y": -6.5, "yaw_deg": 90.0, "vx": 0.4, "walk_status": "walking"},
            {"x": -14.14, "y": -5.4, "yaw_deg": 180.0, "vx": 0.0, "walk_status": "reached"},
        ]
        pause_state = {"calls": 0}

        def pause_check_fn() -> bool:
            pause_state["calls"] += 1
            # Pause briefly on checks 2 & 3, then resume on check 4
            return pause_state["calls"] in (2, 3)

        res_pause = adapter.navigate_to(-14.14, -5.4, 180.0, station_id="R02", pause_check=pause_check_fn)
        self.assertEqual(res_pause.status, "reached")
        self.assertEqual(len(kit.start_walk_calls), 2)
        self.assertIn(False, kit.stop_walk_calls)

        # 3. Latched E-STOP via adapter.estop() triggers stop_walk(estop=True) and blocks walk
        kit.stop_walk_calls.clear()
        adapter.estop("Test emergency stop")
        self.assertIn(True, kit.stop_walk_calls)
        self.assertTrue(adapter.get_telemetry().estop_active)
        res_estop = adapter.navigate_to(-14.14, -8.3, 180.0, station_id="R01")
        self.assertEqual(res_estop.status, "estop")
        adapter.clear_safe_stop()
        self.assertFalse(adapter.get_telemetry().estop_active)
        adapter.disconnect()

    def test_direct_isaac_walk_blocked_timeout_triggers_southern_bypass_reroute(self) -> None:
        clk = FakeClock(300.0)
        kit = _FakeDirectWalkKitClient(start_xy=(3.25, 3.78), start_yaw=0.0)
        adapter = SimGo2Adapter(
            SimGo2Config(step_dt_s=0.005, telemetry_poll_hz=0.0, stabilize_s=0.0),
            kit_client=kit,
            nav2_client=_FakeNav2Client(online=False),
            camera_client=_FakeCameraClient(),
            clock=clk,
        )
        obs_events: list[tuple[str, dict]] = []
        adapter.set_obstacle_callback(lambda kind, info: obs_events.append((kind, info)))
        self.assertTrue(adapter.connect())

        # Script: walk east toward Worker01 -> wait -> blocked_timeout -> bypass walk reaches V01!
        kit._walk_script = [
            {
                "x": 3.85,
                "y": 3.78,
                "yaw_deg": 0.0,
                "vx": 0.0,
                "walk_status": "obstacle_waiting",
                "obstacle_detected": True,
                "obstacle_distance_m": 0.94,
                "obstacle_wait_elapsed_s": 4.5,
            },
            {
                "x": 3.85,
                "y": 3.78,
                "yaw_deg": 0.0,
                "vx": 0.0,
                "walk_status": "blocked_timeout",
                "obstacle_detected": True,
                "obstacle_distance_m": 0.92,
                "obstacle_wait_elapsed_s": 10.1,
            },
            # After replanning via bypass, Kit walks south & reaches V01
            {
                "x": 8.0,
                "y": -4.5,
                "yaw_deg": 90.0,
                "vx": 0.45,
                "walk_status": "walking",
                "obstacle_detected": False,
                "obstacle_distance_m": None,
                "obstacle_wait_elapsed_s": 0.0,
            },
            {
                "x": 13.25,
                "y": 5.7,
                "yaw_deg": 0.0,
                "vx": 0.0,
                "walk_status": "reached",
            },
        ]

        res = adapter.navigate_to(13.25, 5.7, 0.0, station_id="V01")
        self.assertEqual(res.status, "blocked_rerouted")
        self.assertTrue(res.rerouted)
        self.assertAlmostEqual(res.final_pose.x, 13.25, places=2)
        self.assertAlmostEqual(res.final_pose.y, 5.7, places=2)
        self.assertEqual(len(kit.start_walk_calls), 2)

        # First call used primary north aisle; second call used southern bypass!
        primary_wps = kit.start_walk_calls[0]
        bypass_wps = kit.start_walk_calls[1]
        self.assertNotIn([-6.5, -4.5], primary_wps)
        self.assertIn([-6.5, -4.5], bypass_wps)
        self.assertIn([8.0, -4.5], bypass_wps)
        self.assertEqual(bypass_wps[-1], [13.25, 5.7, 0.0])
        self.assertEqual(len(adapter.reroute_events), 1)
        self.assertIn("stopped", [k for k, _ in obs_events])
        self.assertIn("rerouted", [k for k, _ in obs_events])
        adapter.disconnect()

    def test_live_camera_http_fetch_caching_and_kit_fallback(self) -> None:
        from tools.isaac.live_scene_controller import CameraHttpServer

        srv = CameraHttpServer(host="127.0.0.1", port=0, fps=8.0, quality=82)
        st = srv.start(attach_kit_stream=False)
        self.assertTrue(st["ok"])
        port = st["port"]

        http_rgb = np.zeros((180, 320, 3), dtype=np.uint8)
        http_rgb[:, :] = (30, 210, 80)  # vivid green frame from HTTP 8765
        self.assertTrue(srv.update_frame(http_rgb))

        kit = _FakeDirectWalkKitClient()
        kit_rgb = np.zeros((180, 320, 3), dtype=np.uint8)
        kit_rgb[:, :] = (220, 40, 40)  # vivid red fallback frame from Kit 8227
        kit.fallback_rgb = kit_rgb

        adapter = SimGo2Adapter(
            SimGo2Config(
                camera_http_url=f"http://127.0.0.1:{port}",
                camera_http_port=port,
                camera_http_timeout_s=1.0,
                telemetry_poll_hz=0.0,
            ),
            kit_client=kit,
            nav2_client=_FakeNav2Client(online=False),
        )
        try:
            self.assertTrue(adapter.connect())
            self.assertEqual(adapter.camera_http_port, port)

            # 1. Fast JPEG & RGB fetch from live HTTP bridge
            raw_jpg = adapter.get_live_camera_jpeg()
            self.assertIsNotNone(raw_jpg)
            assert raw_jpg is not None
            self.assertTrue(raw_jpg.startswith(b"\xff\xd8"))  # JPEG SOI marker

            rgb = adapter.get_live_camera_rgb()
            self.assertEqual(rgb.shape, (180, 320, 3))
            self.assertGreater(float(rgb[:, :, 1].mean()), float(rgb[:, :, 0].mean()) + 100.0)

            cap = adapter.capture_frame(station_id="R01")
            self.assertEqual(cap.source, "isaac")
            self.assertEqual((cap.width, cap.height), (320, 180))

            # 2. Stop HTTP server -> falls back cleanly to Kit capture_frame (red frame)
            srv.stop()
            rgb_fb = adapter.get_live_camera_rgb()
            self.assertEqual(rgb_fb.shape, (180, 320, 3))
            self.assertGreater(float(rgb_fb[:, :, 0].mean()), float(rgb_fb[:, :, 1].mean()) + 100.0)

            # 3. Both HTTP and Kit return None -> returns cached frame without flicker!
            kit.fallback_rgb = None
            rgb_cached = adapter.get_live_camera_rgb()
            self.assertEqual(rgb_cached.shape, (180, 320, 3))
            self.assertGreater(float(rgb_cached[:, :, 0].mean()), 150.0)
            self.assertIsNotNone(adapter.get_live_camera_jpeg())
        finally:
            srv.stop()
            adapter.disconnect()


if __name__ == "__main__":
    unittest.main()
