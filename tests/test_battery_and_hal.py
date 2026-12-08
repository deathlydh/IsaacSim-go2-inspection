"""Comprehensive tests for BatterySimulator, SimGo2Adapter, and RealGo2EduAdapter (RobotHAL)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import socket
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
from adapters.real_go2_edu import (
    DryRunGo2Transport,
    RealGo2EduAdapter,
    Ros2Sdk2Go2Transport,
    SPORT_API_BALANCE_STAND,
    SPORT_API_MOVE,
    SPORT_API_STOP_MOVE,
    parse_lowstate_bms,
)
from adapters.sim_go2 import SimGo2Adapter, SimGo2Config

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


if __name__ == "__main__":
    unittest.main()
