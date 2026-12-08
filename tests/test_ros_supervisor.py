"""Comprehensive tests for MotionSafetySupervisor, Camera ROS 2 Bridge, and Factory V2 SLAM/Nav2."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import threading
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for sub in ("tools/ros", "tools/isaac"):
    p = str(ROOT / sub)
    if p not in sys.path:
        sys.path.insert(0, p)

from calibrate_factory_v2_map import load_pgm  # noqa: E402
from camera_bridge_node import (  # noqa: E402
    CameraFrameBuffer,
    create_camera_http_server,
    ros_image_to_rgb,
)
from camera_ros_bridge import (  # noqa: E402
    BackendFrameClient,
    IsaacCameraRosBridge,
    build_camera_info_dict,
    build_image_payload,
    default_go2_intrinsics,
)
from obstacle_supervisor import (  # noqa: E402
    BackendEventPoster,
    MotionSafetySupervisor,
    SupervisorConfig,
    analyze_forward_scan,
)


def make_scan(
    obstacle_dist: float | None = None,
    obstacle_deg: float = 0.0,
    rays: int = 360,
    default_range: float = 10.0,
) -> tuple[list[float], float, float]:
    angle_min = -math.pi
    inc = math.tau / rays
    ranges = [default_range] * rays
    if obstacle_dist is not None:
        target_rad = math.radians(obstacle_deg)
        idx = int(round((target_rad - angle_min) / inc)) % rays
        ranges[idx] = obstacle_dist
    return ranges, angle_min, inc


class FakeClock:
    def __init__(self, start: float = 100.0) -> None:
        self.t = float(start)

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += float(dt)
        return self.t


class MotionSafetySupervisorTest(unittest.TestCase):
    def test_forward_sector_filters_side_and_invalid_rays(self) -> None:
        # Obstacle at 0.5 m at +60 deg (outside ±35 deg sector) must be ignored
        ranges, amin, inc = make_scan(obstacle_dist=0.5, obstacle_deg=60.0)
        # Put NaN and too-close (<0.15m) ray dead ahead
        center = len(ranges) // 2
        ranges[center] = math.nan
        ranges[center + 1] = 0.10
        analysis = analyze_forward_scan(ranges, amin, inc)
        self.assertFalse(analysis.detected)
        self.assertIsNone(analysis.distance_m)

        # Obstacle at 1.4 m at -25 deg (inside ±35 deg sector) must be detected
        ranges2, amin2, inc2 = make_scan(obstacle_dist=1.4, obstacle_deg=-25.0)
        analysis2 = analyze_forward_scan(ranges2, amin2, inc2)
        self.assertTrue(analysis2.detected)
        self.assertAlmostEqual(analysis2.distance_m, 1.4, places=3)
        self.assertAlmostEqual(math.degrees(analysis2.bearing_rad), -25.0, delta=1.5)

    def test_dynamic_obstacle_slowdown_and_guaranteed_stop_at_1m(self) -> None:
        clk = FakeClock(10.0)
        sup = MotionSafetySupervisor(SupervisorConfig(), clock=clk)
        sup.update_tf(now_s=clk.t)

        # Clear path -> full desired velocity passes through
        ranges, amin, inc = make_scan(obstacle_dist=3.0, obstacle_deg=0.0)
        sup.update_scan(ranges, amin, inc)
        cmd = sup.update_cmd_vel(0.40, 0.0, 0.0)
        self.assertAlmostEqual(cmd.vx, 0.40, places=4)
        self.assertEqual(sup.state, "clear")

        # Slowdown buffer (1.075 m = halfway between 1.15 m and 1.0 m) -> ~50% speed
        clk.advance(0.1)
        sup.update_scan(*make_scan(obstacle_dist=1.075, obstacle_deg=5.0))
        cmd_slow = sup.update_cmd_vel(0.40, 0.0, 0.0)
        self.assertGreater(cmd_slow.vx, 0.0)
        self.assertLess(cmd_slow.vx, 0.25)
        self.assertEqual(sup.state, "slowing_for_obstacle")

        # Exactly 1.0 m -> GUARANTEED zero Twist and waiting_for_clear_path
        clk.advance(0.1)
        sup.update_scan(*make_scan(obstacle_dist=1.0, obstacle_deg=0.0))
        cmd_stop = sup.update_cmd_vel(0.40, 0.1, 0.3)
        self.assertTrue(cmd_stop.is_zero())
        self.assertEqual(sup.state, "waiting_for_clear_path")
        self.assertTrue(sup.waiting_for_clear_path)
        self.assertFalse(sup.reroute_requested)

        codes = [ev.code for ev in sup.drain_events()]
        self.assertIn("DYNAMIC_OBSTACLE_STOP", codes)

    def test_exact_10s_wait_triggers_reroute_and_clear_resumes(self) -> None:
        clk = FakeClock(50.0)
        sup = MotionSafetySupervisor(SupervisorConfig(), clock=clk)
        sup.update_tf(now_s=clk.t)

        # Trigger stop at t=50.0 with obstacle at 0.90 m
        sup.update_scan(*make_scan(obstacle_dist=0.90, obstacle_deg=0.0))
        self.assertTrue(sup.update_cmd_vel(0.35, 0.0, 0.0).is_zero())

        # At 9.9 s: still waiting, reroute NOT yet requested
        clk.advance(9.9)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=0.92, obstacle_deg=2.0))
        self.assertTrue(sup.update_cmd_vel(0.35, 0.0, 0.0).is_zero())
        self.assertAlmostEqual(sup.wait_elapsed_s, 9.9, places=2)
        self.assertFalse(sup.reroute_requested)

        # At 10.0 s: reroute_requested MUST flip True
        clk.advance(0.1)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=0.92, obstacle_deg=2.0))
        self.assertTrue(sup.update_cmd_vel(0.35, 0.0, 0.0).is_zero())
        self.assertTrue(sup.reroute_requested)
        obs_payload = sup.dynamic_obstacle_payload()
        self.assertTrue(obs_payload["reroute_requested"])
        self.assertEqual(obs_payload["bypass_route"], "bypass")
        self.assertIn("DYNAMIC_OBSTACLE_REROUTE", [e.code for e in sup.drain_events()])

        # Hysteresis check: 1.20 m is <= 1.35 m clear_distance_m -> stays stopped
        clk.advance(0.5)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=1.20, obstacle_deg=0.0))
        self.assertTrue(sup.update_cmd_vel(0.35, 0.0, 0.0).is_zero())
        self.assertTrue(sup.waiting_for_clear_path)

        # Clear > 1.35 m for 0.5 s (< 1.0 s clear_hold_s) -> still holding stop
        clk.advance(0.2)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=2.50, obstacle_deg=0.0))
        clk.advance(0.5)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=2.50, obstacle_deg=0.0))
        self.assertTrue(sup.waiting_for_clear_path)

        # After 1.0 s clear hold -> resumes cleanly!
        clk.advance(0.6)
        sup.update_tf(now_s=clk.t)
        sup.update_scan(*make_scan(obstacle_dist=2.50, obstacle_deg=0.0))
        cmd_resumed = sup.update_cmd_vel(0.35, 0.0, 0.0)
        self.assertFalse(sup.waiting_for_clear_path)
        self.assertFalse(sup.reroute_requested)
        self.assertAlmostEqual(cmd_resumed.vx, 0.35, places=4)
        self.assertIn("DYNAMIC_OBSTACLE_CLEARED", [e.code for e in sup.drain_events()])

    def test_localization_loss_3_retries_escalates_to_intervention_required(self) -> None:
        clk = FakeClock(200.0)
        sup = MotionSafetySupervisor(SupervisorConfig(), clock=clk)
        sup.update_tf(now_s=clk.t)

        # High AMCL covariance (> 0.65) -> immediate zero Twist
        sup.update_amcl_covariance(0.45, 0.40, 0.10, now_s=clk.t)
        cmd = sup.update_cmd_vel(0.3, 0.0, 0.0, now_s=clk.t)
        self.assertTrue(cmd.is_zero())
        self.assertFalse(sup.localization_ok)
        self.assertFalse(sup.intervention_required)

        # Retries 1 and 2 fail -> not yet escalated
        self.assertFalse(sup.report_localization_recovery_attempt(False, now_s=clk.advance(1.5)))
        self.assertEqual(sup.localization_retries, 1)
        self.assertFalse(sup.intervention_required)

        self.assertFalse(sup.report_localization_recovery_attempt(False, now_s=clk.advance(1.5)))
        self.assertEqual(sup.localization_retries, 2)
        self.assertFalse(sup.intervention_required)

        # Retry 3 fails -> intervention_required = True
        self.assertFalse(sup.report_localization_recovery_attempt(False, now_s=clk.advance(1.5)))
        self.assertEqual(sup.localization_retries, 3)
        self.assertTrue(sup.intervention_required)
        self.assertTrue(sup.update_cmd_vel(0.3, 0.0, 0.0).is_zero())
        self.assertEqual(sup.state, "intervention_required")

        events = [e.code for e in sup.drain_events()]
        self.assertIn("LOCALIZATION_LOST", events)
        self.assertIn("INTERVENTION_REQUIRED", events)

        # Operator resolves intervention -> motion permitted again
        sup.resolve_intervention(actor="operator", now_s=clk.advance(0.2))
        self.assertFalse(sup.intervention_required)
        self.assertTrue(sup.localization_ok)
        self.assertAlmostEqual(sup.update_cmd_vel(0.25, 0.0, 0.0).vx, 0.25, places=4)

    def test_tf_staleness_triggers_localization_loss(self) -> None:
        clk = FakeClock(300.0)
        sup = MotionSafetySupervisor(SupervisorConfig(), clock=clk)
        sup.update_tf(now_s=clk.t)
        self.assertAlmostEqual(sup.update_cmd_vel(0.3, 0.0, 0.0).vx, 0.3, places=4)

        # Advance past tf_stale_timeout_s = 2.0 s without updating TF
        clk.advance(2.1)
        cmd = sup.update_cmd_vel(0.3, 0.0, 0.0)
        self.assertTrue(cmd.is_zero())
        self.assertTrue(sup.tf_stale)
        self.assertFalse(sup.localization_ok)

    def test_cmd_vel_watchdog_and_latched_estop(self) -> None:
        clk = FakeClock(400.0)
        sup = MotionSafetySupervisor(SupervisorConfig(), clock=clk)
        sup.update_tf(now_s=clk.t)

        # Fresh command passes within 0.6 s
        self.assertAlmostEqual(sup.update_cmd_vel(0.3, 0.0, 0.2).vx, 0.3, places=4)
        clk.advance(0.5)
        self.assertAlmostEqual(sup.compute_cmd_vel().vx, 0.3, places=4)
        self.assertFalse(sup.cmd_vel_stale)

        # Stale (> 0.6 s) -> guaranteed zero Twist
        clk.advance(0.2)
        self.assertTrue(sup.compute_cmd_vel().is_zero())
        self.assertTrue(sup.cmd_vel_stale)

        # Latched E-STOP blocks even fresh commands until clear_estop
        sup.trigger_estop("Unit test E-STOP", actor="operator")
        self.assertTrue(sup.estop)
        self.assertTrue(sup.update_cmd_vel(0.4, 0.0, 0.0).is_zero())
        self.assertEqual(sup.state, "intervention_required")

        sup.clear_estop(actor="operator")
        self.assertFalse(sup.estop)
        self.assertAlmostEqual(sup.update_cmd_vel(0.4, 0.0, 0.0).vx, 0.4, places=4)

    def test_velocity_clamping_and_nan_rejection(self) -> None:
        clk = FakeClock(500.0)
        sup = MotionSafetySupervisor(SupervisorConfig(max_linear_mps=0.5, max_yaw_rad_s=0.8), clock=clk)
        sup.update_tf(now_s=clk.t)

        clamped = sup.update_cmd_vel(2.0, 0.0, -5.0)
        self.assertAlmostEqual(clamped.vx, 0.5, places=4)
        self.assertAlmostEqual(clamped.wz, -0.8, places=4)

        nan_cmd = sup.update_cmd_vel(float("nan"), 0.0, 0.0)
        self.assertTrue(nan_cmd.is_zero())

    def test_backend_event_poster_nonblocking_offline_fallback(self) -> None:
        # Unreachable closed local port must never raise
        poster = BackendEventPoster("http://127.0.0.1:1", timeout_s=0.1, start_worker=False)
        ok = poster.post_once({"code": "TEST", "message": "offline"})
        self.assertFalse(ok)
        self.assertEqual(poster.failed_count, 1)
        poster.close()


class CameraBridgeTest(unittest.TestCase):
    def test_camera_info_and_image_payload_and_safe_bridge_teardown(self) -> None:
        intr = default_go2_intrinsics(1280, 720)
        info = build_camera_info_dict(intr, stamp_ns=1_500_000_000)
        self.assertEqual(info["width"], 1280)
        self.assertEqual(info["height"], 720)
        self.assertEqual(info["header"]["stamp"], {"sec": 1, "nanosec": 500_000_000})
        self.assertAlmostEqual(info["k"][0], 864.4, places=1)
        self.assertEqual(len(info["k"]), 9)
        self.assertEqual(len(info["p"]), 12)

        rgb = np.zeros((360, 640, 3), dtype=np.uint8)
        rgb[:, :, 0] = 200
        payload = build_image_payload(rgb, stamp_ns=2_000_000_000)
        self.assertEqual(payload["encoding"], "rgb8")
        self.assertEqual(payload["step"], 640 * 3)
        self.assertEqual(len(payload["data"]), 640 * 360 * 3)

        # Fake FrontCamera verifying bridge NEVER calls pause/updates_enabled
        class FakeFrontCamera:
            def __init__(self) -> None:
                self.render_count = 1
                self.closed = False

            def get_rgb(self) -> np.ndarray:
                return rgb

            def intrinsics(self) -> dict:
                return default_go2_intrinsics(640, 360)

            def close(self) -> None:
                self.closed = True

        cam = FakeFrontCamera()
        bridge = IsaacCameraRosBridge(
            cam,
            owns_camera=False,
            publish_hz=10.0,
            stamp_provider=lambda: 123_000_000,
            enable_ros=False,
            attach_kit_hooks=False,
        )
        self.assertTrue(bridge.poll_and_publish(now_wall_s=10.0))
        self.assertEqual(bridge.published_frames, 1)
        # Same render_count is not re-published needlessly
        self.assertFalse(bridge.poll_and_publish(now_wall_s=10.5))
        cam.render_count = 2
        self.assertTrue(bridge.poll_and_publish(now_wall_s=10.5))
        self.assertEqual(bridge.published_frames, 2)

        # Safe idempotent teardown does NOT close externally-owned camera
        bridge.close()
        bridge.close()
        self.assertTrue(bridge.closed)
        self.assertFalse(cam.closed)

    def test_camera_http_server_and_backend_frame_client_roundtrip(self) -> None:
        buf = CameraFrameBuffer(jpeg_quality=90)
        rgb = np.full((120, 160, 3), [180, 60, 30], dtype=np.uint8)
        buf.update_frame(rgb, stamp_ns=9_000_000_000)
        buf.update_camera_info(build_camera_info_dict(default_go2_intrinsics(160, 120)))

        # Verify bgr8 decoding helper too
        bgr_bytes = rgb[:, :, ::-1].tobytes()
        decoded = ros_image_to_rgb(bgr_bytes, 160, 120, "bgr8")
        self.assertTrue(np.array_equal(decoded, rgb))

        srv = create_camera_http_server(buf, host="127.0.0.1", port=0)
        port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        try:
            client = BackendFrameClient(f"http://127.0.0.1:{port}", fetch_path="/latest.jpg")
            fetched = client.fetch_latest_rgb()
            self.assertIsNotNone(fetched)
            self.assertEqual(fetched.shape, (120, 160, 3))
            self.assertGreater(float(fetched[:, :, 0].mean()), 150.0)
        finally:
            srv.shutdown()
            srv.server_close()
            t.join(timeout=2.0)


class FactoryV2SlamMapAndNav2ConfigTest(unittest.TestCase):
    def test_factory_v2_slam_map_yaml_pgm_and_calibration_valid(self) -> None:
        nav2_dir = ROOT / "sites/factory_v2/nav2"
        pgm_path = nav2_dir / "factory_v2.pgm"
        yaml_path = nav2_dir / "factory_v2.yaml"
        cal_path = nav2_dir / "nav2_calibration.json"

        self.assertTrue(pgm_path.is_file(), "Missing sites/factory_v2/nav2/factory_v2.pgm")
        self.assertTrue(yaml_path.is_file(), "Missing sites/factory_v2/nav2/factory_v2.yaml")
        self.assertTrue(cal_path.is_file(), "Missing sites/factory_v2/nav2/nav2_calibration.json")

        map_cfg = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        self.assertEqual(map_cfg["image"], "factory_v2.pgm")
        self.assertAlmostEqual(float(map_cfg["resolution"]), 0.05, places=4)
        self.assertEqual(len(map_cfg["origin"]), 3)
        self.assertTrue(all(math.isfinite(float(v)) for v in map_cfg["origin"]))

        img = load_pgm(pgm_path)
        self.assertEqual(img.shape, (682, 441))
        self.assertGreater(int(np.count_nonzero(img == 254)), 200_000)
        self.assertGreater(int(np.count_nonzero(img == 0)), 4_000)

        cal = json.loads(cal_path.read_text(encoding="utf-8"))
        self.assertEqual(cal["site_id"], "factory_v2")
        self.assertEqual(cal["frame_id"], "map")
        self.assertEqual(cal["dock_pose_world"]["x"], -12.0)
        self.assertEqual(cal["dock_pose_world"]["y"], -8.3)
        self.assertTrue(cal["dock_pose_map"]["free_cell"])
        self.assertLess(cal["calibration"]["wall_alignment_rmse_m"], 0.05)
        self.assertLess(cal["calibration"]["roundtrip_max_error_m"], 1e-5)

        expected_stations = {
            "R01", "R02", "R03", "R04",
            "E01", "E02", "E03", "E04",
            "P01", "P02", "P03", "P04",
            "V01", "V02", "V03", "V04",
        }
        self.assertEqual(set(cal["stations"].keys()), expected_stations)
        for sid, st in cal["stations"].items():
            self.assertTrue(st["free_cell"], f"Station {sid} not in free PGM cell")
            self.assertGreaterEqual(st["clearance_m"], 0.95, f"Station {sid} clearance too tight")
            self.assertIn("map_pose", st)
            self.assertIn("world_pose", st)

        # Bypass waypoints must all be calibrated in map frame and free
        self.assertIn("bypass", cal["routes_map"])
        self.assertGreaterEqual(len(cal["routes_map"]["bypass"]), 5)

    def test_v1_and_v2_nav2_yaml_configs_parse_cleanly(self) -> None:
        for fname in (
            "tools/ros/go2_nav2.yaml",
            "tools/ros/go2_slam.yaml",
            "tools/ros/go2_nav2_factory_v2.yaml",
            "tools/ros/go2_slam_factory_v2.yaml",
        ):
            parsed = yaml.safe_load((ROOT / fname).read_text(encoding="utf-8"))
            self.assertIsInstance(parsed, dict, f"{fname} did not parse to dict")
        # V1 site profile untouched
        v1 = json.loads((ROOT / "sites/factory_hall/site.json").read_text(encoding="utf-8"))
        self.assertEqual(v1["site_id"], "factory_hall")
        self.assertEqual(v1["nav2"]["map_yaml"], "nav2/factory_hall.yaml")


if __name__ == "__main__":
    unittest.main()
