"""Integration tests for FastAPI backend, SQLite WAL DataService, seeding, WebSockets, and PDF/CSV reports."""
from __future__ import annotations

from pathlib import Path
import socket
import sqlite3
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from adapters.mock_go2 import MockGo2Adapter
from adapters.sim_go2 import SimGo2Adapter, SimGo2Config
from backend.database import DataService
from backend.main import create_app
from backend.system_manager import _win_to_wsl_path


EXPECTED_13_TABLES = {
    "users",
    "maps",
    "routes",
    "stations",
    "instruments",
    "waypoints",
    "threshold_configs",
    "system_settings",
    "missions",
    "mission_attempts",
    "images",
    "measurements",
    "events",
}


class TestBackendAPIAndDatabase(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls._tmpdir = tempfile.TemporaryDirectory()
        root = Path(cls._tmpdir.name)
        cls.db_path = root / "inspection.db"
        cls.media_dir = root / "media"
        cls.outbox_path = root / "outbox.jsonl"
        cls.adapter = MockGo2Adapter(time_scale=0.0, cruise_speed_mps=8.0)
        cls.app = create_app(
            db_path=cls.db_path,
            media_dir=cls.media_dir,
            outbox_path=cls.outbox_path,
            adapter=cls.adapter,
            seed_historical=True,
            auto_monitor_interval_s=0.0,
        )
        cls.client_cm = TestClient(cls.app)
        cls.client = cls.client_cm.__enter__()

    @classmethod
    def tearDownClass(cls) -> None:
        cls.client_cm.__exit__(None, None, None)
        cls._tmpdir.cleanup()

    def test_01_sqlite_wal_and_all_13_tables(self) -> None:
        conn = sqlite3.connect(str(self.db_path))
        try:
            mode = conn.execute("PRAGMA journal_mode;").fetchone()[0]
            self.assertEqual(mode.lower(), "wal")
            tables = {
                r[0]
                for r in conn.execute(
                    "SELECT name FROM sqlite_master WHERE type='table' AND name NOT LIKE 'sqlite_%'"
                ).fetchall()
            }
            self.assertTrue(EXPECTED_13_TABLES.issubset(tables), f"Missing tables: {EXPECTED_13_TABLES - tables}")
        finally:
            conn.close()

    def test_02_auto_seeding_stations_instruments_users_and_historical_runs(self) -> None:
        # 16 stations
        r = self.client.get("/api/v1/stations")
        self.assertEqual(r.status_code, 200)
        stations = r.json()
        self.assertEqual(len(stations), 16)
        self.assertEqual([s["tag_id"] for s in stations], list(range(1, 17)))

        # 64 required + 8 optional = 72 instruments
        r_all = self.client.get("/api/v1/instruments")
        self.assertEqual(r_all.status_code, 200)
        self.assertEqual(len(r_all.json()), 72)

        r_req = self.client.get("/api/v1/instruments?required_only=true")
        self.assertEqual(r_req.status_code, 200)
        self.assertEqual(len(r_req.json()), 64)

        # 2 users, operator active by default
        users = self.client.get("/api/v1/users").json()
        self.assertGreaterEqual(len(users), 2)
        active = [u for u in users if u["is_active"]]
        self.assertEqual(len(active), 1)
        self.assertEqual(active[0]["username"], "operator")

        # 2 seeded completed historical missions
        missions = self.client.get("/api/v1/missions").json()
        self.assertGreaterEqual(len(missions), 2)
        by_id = {m["id"]: m for m in missions}
        self.assertEqual(by_id[1]["status"], "completed_success")
        self.assertEqual(by_id[2]["status"], "completed_with_warnings")

        # Verify Mission #2 has deviations (P03G alarm, P04T alarm) and honest glare unreadable (V02H)
        m2_meas = self.client.get("/api/v1/measurements?mission_id=2").json()
        self.assertEqual(len(m2_meas), 64)
        m2_map = {m["instrument_id"]: m for m in m2_meas}
        self.assertEqual(m2_map["P03G"]["threshold_status"], "alarm")
        self.assertEqual(m2_map["P04T"]["threshold_status"], "alarm")
        self.assertEqual(m2_map["E03C"]["threshold_status"], "warning")
        self.assertEqual(m2_map["V02H"]["threshold_status"], "unreadable")
        self.assertIsNone(m2_map["V02H"]["recognized_value"])
        self.assertEqual(m2_map["V02H"]["error_text"], "glare")

        # Verify real PNG images exist on disk and are served via /api/v1/media/
        raw_url = m2_map["P03G"]["raw_image_url"]
        ann_url = m2_map["P03G"]["annotated_image_url"]
        self.assertTrue(raw_url.startswith("/api/v1/media/raw/"))
        self.assertTrue(ann_url.startswith("/api/v1/media/annotated/"))
        r_raw = self.client.get(raw_url)
        r_ann = self.client.get(ann_url)
        self.assertEqual(r_raw.status_code, 200)
        self.assertTrue(r_raw.content.startswith(b"\x89PNG"))
        self.assertEqual(r_ann.status_code, 200)
        self.assertTrue(r_ann.content.startswith(b"\x89PNG"))

    def test_03_system_endpoints_and_map_slam(self) -> None:
        st = self.client.get("/api/v1/system/status").json()
        self.assertTrue(st["backend"]["ok"])
        self.assertTrue(st["cv"]["ok"])
        self.assertEqual(st["active_mode"], "mock")
        self.assertTrue(st["robot_connected"])
        self.assertTrue(st["db_ok"])
        self.assertEqual(st["active_user"]["username"], "operator")

        # Isaac probe returns valid JSON cleanly without touching live Kit port 8227
        sys_mgr = self.app.state.services["system_manager"]
        orig_port = sys_mgr.isaac_port
        closed_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        closed_sock.bind(("127.0.0.1", 0))
        closed_port = closed_sock.getsockname()[1]
        closed_sock.close()
        try:
            sys_mgr.isaac_port = closed_port
            pr = self.client.post("/api/v1/system/isaac/probe")
            self.assertEqual(pr.status_code, 200)
            self.assertFalse(pr.json()["connected"])
        finally:
            sys_mgr.isaac_port = orig_port

        # Mode switch and switch back
        m_resp = self.client.post("/api/v1/system/mode", json={"mode": "real_go2_edu"})
        self.assertEqual(m_resp.status_code, 200)
        self.assertEqual(m_resp.json()["active_mode"], "real_go2_edu")
        self.client.post("/api/v1/system/mode", json={"mode": "mock"})

        # Map & SLAM PNG
        mp = self.client.get("/api/v1/map").json()
        self.assertEqual(mp["width_m"], 34.0)
        self.assertEqual(mp["height_m"], 22.0)
        self.assertEqual(mp["dock_xy"], [-12.0, -8.3])
        self.assertEqual(len(mp["stations"]), 16)
        self.assertIn("primary", mp["routes"])
        self.assertIn("bypass", mp["routes"])
        slam = self.client.get("/api/v1/map/slam.png")
        self.assertEqual(slam.status_code, 200)
        self.assertEqual(slam.headers["content-type"], "image/png")
        self.assertTrue(slam.content.startswith(b"\x89PNG"))

    def test_04_camera_latest_jpeg_and_instrument_history(self) -> None:
        cam = self.client.get("/api/v1/camera/latest.jpg?overlay=1")
        self.assertEqual(cam.status_code, 200)
        self.assertEqual(cam.headers["content-type"], "image/jpeg")
        self.assertIn("no-store", cam.headers.get("cache-control", ""))
        self.assertEqual(cam.headers.get("pragma"), "no-cache")
        self.assertTrue(cam.content.startswith(b"\xff\xd8"))

        # Verify MJPEG stream yields valid JPEG chunks, sets no-store headers, and exits cleanly on disconnect
        stream_resp = self.client.get("/api/v1/camera/stream?overlay=1&max_frames=2")
        self.assertEqual(stream_resp.status_code, 200)
        self.assertIn("no-store", stream_resp.headers.get("cache-control", ""))
        self.assertEqual(stream_resp.headers.get("pragma"), "no-cache")
        self.assertEqual(stream_resp.content.count(b"--frame"), 2)

        # Verify mjpeg_generator stops immediately when request.is_disconnected() turns True
        import asyncio

        class _FakeDisconnectReq:
            def __init__(self) -> None:
                self.calls = 0

            async def is_disconnected(self) -> bool:
                self.calls += 1
                return self.calls > 2  # allow 1 frame (2 checks), then disconnect

        async def _consume() -> int:
            cam_mgr = self.app.state.services["camera"]
            req = _FakeDisconnectReq()
            chunks = []
            async for ch in cam_mgr.mjpeg_generator(overlay=True, fps=20.0, request=req):
                chunks.append(ch)
            return len(chunks)

        self.assertEqual(asyncio.run(_consume()), 1)

        # Verify cv.avg_ms reflects CV inference processing_ms (not PNG disk write time)
        st = self.client.get("/api/v1/system/status").json()
        self.assertGreater(st["cv"]["avg_ms"], 0.0)
        self.assertLess(st["cv"]["avg_ms"], 80.0)

        hist = self.client.get("/api/v1/instruments/P03G/history?limit=50")
        self.assertEqual(hist.status_code, 200)
        body = hist.json()
        self.assertEqual(body["instrument"]["id"], "P03G")
        self.assertGreaterEqual(len(body["history"]), 2)
        self.assertIsNotNone(body["thresholds"])
        self.assertGreaterEqual(len(body["status_transitions"]), 1)

    def test_05_routes_review_settings_thresholds_users_audit(self) -> None:
        # Routes & waypoint edit
        routes = self.client.get("/api/v1/routes").json()
        self.assertEqual(len(routes), 1)
        wps = routes[0]["waypoints"]
        self.assertEqual(len(wps), 16)
        wps[0]["max_retries"] = 3
        upd_r = self.client.put(f"/api/v1/routes/{routes[0]['id']}/waypoints", json={"waypoints": wps})
        self.assertEqual(upd_r.status_code, 200)
        self.assertEqual(upd_r.json()["waypoints"][0]["max_retries"], 3)

        # Operator review patch
        meas = self.client.get("/api/v1/measurements?mission_id=2&station_id=P03").json()
        mid = meas[0]["id"]
        rev = self.client.patch(
            f"/api/v1/measurements/{mid}/review",
            json={"status": "confirmed", "note": "Проверено на стенде"},
        )
        self.assertEqual(rev.status_code, 200)
        self.assertEqual(rev.json()["operator_review_status"], "confirmed")
        self.assertEqual(rev.json()["operator_note"], "Проверено на стенде")

        # Settings & thresholds
        st_upd = self.client.put("/api/v1/settings", json={"max_localization_retries": 3, "settle_time_s": 0.5})
        self.assertEqual(st_upd.status_code, 200)
        self.assertEqual(st_upd.json()["settle_time_s"], 0.5)

        th_upd = self.client.put(
            "/api/v1/thresholds/gas",
            json={"norm_min": 0.0, "norm_max": 10.0, "warn_min": 0.0, "warn_max": 20.0, "alarm_high": 20.0},
        )
        self.assertEqual(th_upd.status_code, 200)
        self.assertEqual(th_upd.json()["norm_max"], 10.0)

        # User creation & switch
        u_new = self.client.post(
            "/api/v1/users",
            json={"username": "inspector2", "display_name": "Инженер ОТК", "role": "operator"},
        )
        self.assertEqual(u_new.status_code, 200)
        sw = self.client.post("/api/v1/auth/switch", json={"username": "admin"})
        self.assertEqual(sw.status_code, 200)
        self.assertEqual(sw.json()["role"], "admin")
        self.client.post("/api/v1/auth/switch", json={"username": "operator"})

        # Audit events recorded
        evts = self.client.get("/api/v1/events?category=operator&limit=50").json()
        codes = {e["code"] for e in evts}
        self.assertIn("OPERATOR_ROUTE_UPDATED", codes)
        self.assertIn("OPERATOR_MEASUREMENT_REVIEW", codes)
        self.assertIn("OPERATOR_SETTINGS_UPDATED", codes)
        self.assertIn("OPERATOR_THRESHOLD_UPDATED", codes)
        self.assertIn("OPERATOR_USER_SWITCH", codes)

    def test_06_reports_json_pdf_and_utf8_bom_csv(self) -> None:
        # Mission execution report (§11.1)
        mrep = self.client.get("/api/v1/reports/mission/2")
        self.assertEqual(mrep.status_code, 200)
        mb = mrep.json()
        self.assertEqual(mb["report_type"], "mission_execution")
        self.assertEqual(mb["metrics"]["visited_count"], 16)
        self.assertIn("navigation", mb["errors_by_subsystem"])
        self.assertIn("cv", mb["errors_by_subsystem"])
        self.assertIn("database", mb["errors_by_subsystem"])
        self.assertIn("comms", mb["errors_by_subsystem"])

        # Inspection report (§11.2) with delta comparison vs Mission #1
        irep = self.client.get("/api/v1/reports/inspection/2")
        self.assertEqual(irep.status_code, 200)
        ib = irep.json()
        self.assertEqual(ib["report_type"], "inspection")
        self.assertEqual(ib["previous_mission_id"], 1)
        self.assertEqual(ib["kpi"]["total_instruments"], 64)
        self.assertGreaterEqual(ib["kpi"]["alarm"], 2)
        self.assertGreaterEqual(ib["kpi"]["unreadable"], 1)
        by_inst = {r["instrument_id"]: r for r in ib["instruments"]}
        self.assertIsNotNone(by_inst["P03G"]["previous_value"])
        self.assertIsNotNone(by_inst["P03G"]["delta"])
        self.assertGreater(by_inst["P03G"]["delta"], 10.0)
        self.assertEqual(by_inst["P03G"]["trend"], "up")

        # PDF exports (both reports must produce valid %PDF- documents)
        for url in ("/api/v1/reports/mission/2/pdf", "/api/v1/reports/inspection/2/pdf"):
            resp = self.client.get(url)
            self.assertEqual(resp.status_code, 200)
            self.assertEqual(resp.headers["content-type"], "application/pdf")
            self.assertTrue(resp.content.startswith(b"%PDF-"), f"Invalid PDF from {url}")
            self.assertGreater(len(resp.content), 2000)

        # CSV exports (UTF-8 BOM for Excel + Russian content)
        for url in ("/api/v1/reports/mission/2/csv", "/api/v1/reports/inspection/2/csv"):
            resp = self.client.get(url)
            self.assertEqual(resp.status_code, 200)
            self.assertIn("text/csv", resp.headers["content-type"])
            self.assertTrue(resp.content.startswith(b"\xef\xbb\xbf"), f"Missing UTF-8 BOM from {url}")
            text = resp.content.decode("utf-8-sig")
            self.assertGreater(len(text.splitlines()), 10)

    def test_07_idempotency_on_client_event_id(self) -> None:
        db: DataService = self.app.state.services["db"]
        before_m = db.count_measurements(mission_id=1)
        payload = {
            "client_event_id": "idem-test-meas-001",
            "mission_id": 1,
            "route_id": 1,
            "station_id": "R01",
            "instrument_id": "R01T",
            "instrument_type": "temperature",
            "recognized_value": 25.4,
            "truth_value": 25.0,
            "unit": "°C",
            "confidence": 0.97,
            "read_status": "ok",
            "threshold_status": "normal",
        }
        r1 = db.record_measurement(payload)
        r2 = db.record_measurement(payload)
        self.assertEqual(r1["id"], r2["id"])
        self.assertEqual(db.count_measurements(mission_id=1), before_m + 1)

        before_e = db.count_events(mission_id=1)
        e1 = db.record_event(
            mission_id=1,
            category="system",
            severity="info",
            code="IDEM_TEST",
            message="Idempotency check",
            client_event_id="idem-test-evt-001",
        )
        e2 = db.record_event(
            mission_id=1,
            category="system",
            severity="info",
            code="IDEM_TEST",
            message="Idempotency check duplicate",
            client_event_id="idem-test-evt-001",
        )
        self.assertEqual(e1["id"], e2["id"])
        self.assertEqual(db.count_events(mission_id=1), before_e + 1)

    def test_08_demo_scenarios_list_and_websockets(self) -> None:
        sc = self.client.get("/api/v1/demo/scenarios").json()
        ids = {s["id"] for s in sc}
        expected_ids = {
            "full_normal",
            "gas_leak_overheat",
            "glare_challenging",
            "human_obstacle",
            "low_battery_charge",
            "comms_drop",
            "db_write_error",
            "localization_lost",
            "occluded_instrument",
            "unreachable_station",
            "estop",
        }
        self.assertEqual(ids, expected_ids)

        # WS /ws/telemetry
        with self.client.websocket_connect("/ws/telemetry") as ws:
            msg = ws.receive_json()
            for key in ("ts", "mission_state", "mission_state_ru", "progress", "robot", "battery", "safety", "comms", "lidar_points"):
                self.assertIn(key, msg)
            self.assertGreater(len(msg["lidar_points"]), 10)

        # WS /ws/events receives live event pushed by operator action
        with self.client.websocket_connect("/ws/events") as ws_ev:
            self.client.post("/api/v1/robot/safe-stop")
            evt = ws_ev.receive_json()
            self.assertEqual(evt["code"], "OPERATOR_ESTOP")
            self.client.post("/api/v1/robot/clear-estop")

    def test_09_launcher_check_only(self) -> None:
        proc = subprocess.run(
            [sys.executable, "launcher.py", "--check-only"],
            capture_output=True,
            text=True,
            timeout=15,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)

    def test_10_system_manager_isaac_adapter_loading_and_switch(self) -> None:
        sys_mgr = self.app.state.services["system_manager"]
        orig_port = sys_mgr.isaac_port
        # Bind an ephemeral localhost listener (NEVER port 8227!) to test connect=True safely
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(("127.0.0.1", 0))
        srv.listen(4)
        eph_port = srv.getsockname()[1]
        stop_evt = threading.Event()

        def _accept_loop() -> None:
            srv.settimeout(0.1)
            while not stop_evt.is_set():
                try:
                    conn, _ = srv.accept()
                    conn.close()
                except OSError:
                    continue

        t = threading.Thread(target=_accept_loop, daemon=True)
        t.start()
        try:
            sys_mgr.isaac_port = eph_port
            adapter = sys_mgr._load_optional_adapter("isaac")
            self.assertIsNotNone(adapter)
            self.assertIsInstance(adapter, SimGo2Adapter)
            self.assertIsInstance(adapter.cfg, SimGo2Config)
            self.assertEqual(adapter.cfg.isaac_host, sys_mgr.isaac_host)
            self.assertEqual(adapter.cfg.isaac_port, eph_port)
            self.assertEqual(adapter.cfg.ros_domain_wsl, sys_mgr.ros2_domain_wsl)
            self.assertIsNone(sys_mgr._last_adapter_error)

            with patch.object(adapter.nav2, "probe", return_value=False):
                res = sys_mgr.switch_mode("isaac")
            self.assertTrue(res["ok"])
            self.assertEqual(res["active_mode"], "isaac")
            self.assertTrue(res["robot_connected"])
            self.assertFalse(adapter.nav2_available)
            st = sys_mgr.get_status()
            self.assertEqual(st["active_mode"], "isaac")
            self.assertTrue(st["robot_connected"])
        finally:
            sys_mgr.switch_mode("mock")
            sys_mgr.isaac_port = orig_port
            sys_mgr._extra_adapters.pop("isaac", None)
            stop_evt.set()
            srv.close()
            t.join(timeout=1.0)

    def test_11_ros2_stack_commands_modes_and_liveness_check(self) -> None:
        sys_mgr = self.app.state.services["system_manager"]
        orig_wsl = sys_mgr._wsl_available
        sys_mgr._wsl_available = True
        expected_win_py = _win_to_wsl_path(Path(sys.executable))

        class _FakeProc:
            def __init__(self, rc: int | None = None) -> None:
                self._rc = rc
                self.terminated = False

            def poll(self) -> int | None:
                return self._rc

            def terminate(self) -> None:
                self.terminated = True
                self._rc = 0

            def wait(self, timeout: float | None = None) -> int:
                _ = timeout
                return self._rc if self._rc is not None else 0

            def kill(self) -> None:
                self._rc = -9

        launched_cmds: list[list[str]] = []
        created_procs: list[_FakeProc] = []

        def _fake_popen_alive(cmd: list[str], **kwargs: object) -> _FakeProc:
            _ = kwargs
            launched_cmds.append(cmd)
            p = _FakeProc(rc=None)
            created_procs.append(p)
            return p

        try:
            with patch("backend.system_manager.subprocess.Popen", side_effect=_fake_popen_alive):
                nav_res = sys_mgr.start_ros2_stack(mode="navigation", liveness_wait_s=0.01)

            self.assertTrue(nav_res["ok"])
            self.assertTrue(nav_res["relay_running"])
            self.assertTrue(nav_res["nav2_running"])
            self.assertEqual(nav_res["mode"], "navigation")
            self.assertEqual(nav_res["ros2_mode"], "navigation")
            self.assertEqual(len(launched_cmds), 2)

            relay_bash = launched_cmds[0][-1]
            nav2_bash = launched_cmds[1][-1]
            self.assertIn("tools/ros/wsl_go2_relay.py", relay_bash)
            self.assertIn("--kit-domain 44", relay_bash)
            self.assertIn(f"--wsl-domain {sys_mgr.ros2_domain_wsl}", relay_bash)
            self.assertIn("--camera", relay_bash)
            self.assertIn(f"--windows-python '{expected_win_py}'", relay_bash)
            self.assertIn("bash tools/ros/go2_nav2.sh --site factory_v2 navigation", nav2_bash)
            self.assertEqual(sys_mgr.get_status()["ros2_nav2"]["ros2_mode"], "navigation")

            # Switching to mapping terminates previous Nav2 process and launches mapping mode
            old_nav2_proc = created_procs[1]
            with patch("backend.system_manager.subprocess.Popen", side_effect=_fake_popen_alive):
                map_res = sys_mgr.start_ros2_stack(mode="mapping", liveness_wait_s=0.01)

            self.assertTrue(old_nav2_proc.terminated)
            self.assertTrue(map_res["ok"])
            self.assertEqual(map_res["mode"], "mapping")
            self.assertEqual(map_res["ros2_mode"], "mapping")
            self.assertIn("bash tools/ros/go2_nav2.sh --site factory_v2 mapping", launched_cmds[-1][-1])
            self.assertEqual(sys_mgr.get_status()["ros2_nav2"]["ros2_mode"], "mapping")

            stop_res = sys_mgr.stop_ros2_stack()
            self.assertTrue(stop_res["ok"])
            self.assertFalse(stop_res["relay_running"])
            self.assertFalse(stop_res["nav2_running"])
            self.assertIsNone(sys_mgr.get_status()["ros2_nav2"]["ros2_mode"])

            # Verify liveness check detects immediate process crash and captures log tail
            def _fake_popen_nav2_crash(cmd: list[str], **kwargs: object) -> _FakeProc:
                is_nav2 = "go2_nav2.sh" in cmd[-1]
                stdout_fh = kwargs.get("stdout")
                if is_nav2 and stdout_fh is not None and hasattr(stdout_fh, "write"):
                    stdout_fh.write(b"flock: lock busy on /tmp/go2-nav2-45.lock\n")
                    stdout_fh.flush()
                return _FakeProc(rc=2 if is_nav2 else None)

            with patch("backend.system_manager.subprocess.Popen", side_effect=_fake_popen_nav2_crash):
                crash_res = sys_mgr.start_ros2_stack(mode="navigation", liveness_wait_s=0.01)

            self.assertFalse(crash_res["ok"])
            self.assertTrue(crash_res["relay_running"])
            self.assertFalse(crash_res["nav2_running"])
            self.assertIn("nav2", crash_res["diagnostics"])
            self.assertEqual(crash_res["diagnostics"]["nav2"]["returncode"], 2)
            self.assertIn("lock busy", crash_res["diagnostics"]["nav2"]["log_tail"])
            self.assertIn("lock busy", crash_res["message"])
            sys_mgr.stop_ros2_stack()

            # Verify REST endpoint accepts empty body (default navigation), mapping, and rejects invalid mode
            with patch.object(sys_mgr, "start_ros2_stack", return_value={"ok": True, "mode": "navigation"}) as m_start:
                r_default = self.client.post("/api/v1/system/ros2/start")
                self.assertEqual(r_default.status_code, 200)
                m_start.assert_called_with(mode="navigation")

                r_map = self.client.post("/api/v1/system/ros2/start", json={"mode": "mapping"})
                self.assertEqual(r_map.status_code, 200)
                m_start.assert_called_with(mode="mapping")

                r_bad = self.client.post("/api/v1/system/ros2/start", json={"mode": "invalid_mode"})
                self.assertEqual(r_bad.status_code, 422)
        finally:
            sys_mgr.stop_ros2_stack()
            sys_mgr._wsl_available = orig_wsl

    def test_12_mission_create_sim_mode_and_seed_persistence(self) -> None:
        # Default POST /api/v1/missions uses sim_mode='realistic' and auto-generates random seed
        r1 = self.client.post("/api/v1/missions", json={"auto_start": False})
        self.assertEqual(r1.status_code, 200)
        m1 = r1.json()
        self.assertEqual(m1["sim_mode"], "realistic")
        self.assertIsInstance(m1["seed"], int)

        r2 = self.client.post("/api/v1/missions", json={"auto_start": False, "seed": None})
        self.assertEqual(r2.status_code, 200)
        m2 = r2.json()
        self.assertEqual(m2["sim_mode"], "realistic")
        self.assertIsInstance(m2["seed"], int)
        self.assertNotEqual(m1["seed"], m2["seed"])

        # Explicit seed + sim_mode='normal' persisted and returned on GET /missions and GET /missions/{id}
        r3 = self.client.post(
            "/api/v1/missions",
            json={"sim_mode": "normal", "seed": 314159, "auto_start": False},
        )
        self.assertEqual(r3.status_code, 200)
        m3 = r3.json()
        self.assertEqual(m3["sim_mode"], "normal")
        self.assertEqual(m3["seed"], 314159)

        detail = self.client.get(f"/api/v1/missions/{m3['id']}").json()
        self.assertEqual(detail["sim_mode"], "normal")
        self.assertEqual(detail["seed"], 314159)

        all_missions = {m["id"]: m for m in self.client.get("/api/v1/missions").json()}
        self.assertEqual(all_missions[m1["id"]]["sim_mode"], "realistic")
        self.assertEqual(all_missions[m3["id"]]["sim_mode"], "normal")

        # Unsupported sim_mode rejected with 400
        r_bad = self.client.post(
            "/api/v1/missions",
            json={"sim_mode": "invalid_sim_mode", "auto_start": False},
        )
        self.assertEqual(r_bad.status_code, 400)

    def test_13_isaac_sync_instruments_and_worker_endpoints_online_and_offline(self) -> None:
        import json
        from sim.instrument_simulator import InstrumentSimulator

        sys_mgr = self.app.state.services["system_manager"]
        executed_snippets: list[str] = []

        class _FakeOnlineKit:
            connected = True
            last_error = None

            def execute_python(self, code: str, timeout_s: float | None = None) -> dict:
                executed_snippets.append(code)
                if "apply_readings_live" in code:
                    assert timeout_s is not None and timeout_s >= 12.0, f"Expected >=12s timeout, got {timeout_s}"
                    return {
                        "status": "ok",
                        "output": json.dumps({
                            "ok": True,
                            "updated_analog": 16,
                            "updated_digital": 48,
                            "missing": [],
                            "tex_dir": "scenes/textures/v2/live",
                        }),
                    }
                if "start_worker_patrol" in code:
                    assert timeout_s is not None and timeout_s >= 8.0, f"Expected >=8s timeout, got {timeout_s}"
                    return {
                        "status": "ok",
                        "output": json.dumps({
                            "ok": True,
                            "running": True,
                            "loop": True,
                            "hold_s": 10.5,
                            "phase": "crossing_north_aisle",
                            "position": [5.0, 3.78, 0.0],
                            "clip": "Walk",
                        }),
                    }
                if "stop_worker_patrol" in code:
                    assert timeout_s is not None and timeout_s >= 8.0, f"Expected >=8s timeout, got {timeout_s}"
                    return {
                        "status": "ok",
                        "output": json.dumps({
                            "ok": True,
                            "running": False,
                            "loop": False,
                            "hold_s": 10.5,
                            "phase": "parked",
                            "position": [5.0, 5.15, 0.0],
                            "clip": "Idle",
                        }),
                    }
                return {"status": "error", "error": "unexpected snippet"}

        class _FakeOfflineKit:
            connected = False
            last_error = "Connection refused (mocked offline)"

            def execute_python(self, code: str, timeout_s: float | None = None) -> dict:
                _ = code, timeout_s
                return {"status": "error", "output": "", "error": self.last_error}

        orig_kit = sys_mgr._kit_client
        try:
            # --- 1. Online (mocked TcpKitClient, ZERO live 8227 traffic) ---
            sys_mgr._kit_client = _FakeOnlineKit()
            r_sync = self.client.post(
                "/api/v1/system/isaac/sync-instruments",
                json={"sim_mode": "realistic", "seed": 4242, "run_index": 3},
            )
            self.assertEqual(r_sync.status_code, 200)
            body = r_sync.json()
            self.assertTrue(body["ok"])
            self.assertTrue(body["isaac_synced"])
            self.assertEqual(body["mode"], "isaac")
            self.assertEqual(body["sim_mode"], "realistic")
            self.assertEqual(body["seed"], 4242)
            self.assertEqual(body["updated_count"], 64)
            self.assertGreaterEqual(len(body["anomalies"]), 2)
            self.assertLessEqual(len(body["anomalies"]), 4)
            self.assertIn("from tools.isaac.live_scene_controller import apply_readings_live", executed_snippets[-1])
            self.assertIn("apply_readings_live(readings_map, defects=defects)", executed_snippets[-1])

            # Verify mock simulator readings were synchronized identically
            expected_map = InstrumentSimulator(seed=4242, mode="realistic", run_index=3).get_readings_map()
            self.assertEqual(self.adapter.get_readings_map(), expected_map)

            # Start worker patrol
            r_w_start = self.client.post(
                "/api/v1/system/isaac/worker",
                json={"action": "start", "loop": True, "hold_s": 10.5, "park": True},
            )
            self.assertEqual(r_w_start.status_code, 200)
            ws_body = r_w_start.json()
            self.assertTrue(ws_body["ok"])
            self.assertTrue(ws_body["running"])
            self.assertTrue(ws_body["isaac_synced"])
            self.assertEqual(ws_body["mode"], "isaac")
            self.assertEqual(ws_body["clip"], "Walk")
            self.assertIn("start_worker_patrol(loop=True, hold_s=10.5)", executed_snippets[-1])

            # Status endpoints reflect live worker + last sync state
            isaac_st = self.client.get("/api/v1/system/isaac/status").json()
            self.assertTrue(isaac_st["connected"])
            self.assertTrue(isaac_st["worker"]["running"])
            self.assertEqual(isaac_st["last_sync"]["seed"], 4242)

            sys_st = self.client.get("/api/v1/system/status").json()
            self.assertTrue(sys_st["isaac_sim"]["worker"]["running"])
            self.assertEqual(sys_st["isaac_sim"]["last_sync"]["seed"], 4242)

            # Stop worker patrol
            r_w_stop = self.client.post(
                "/api/v1/system/isaac/worker",
                json={"action": "stop", "park": True},
            )
            self.assertEqual(r_w_stop.status_code, 200)
            self.assertFalse(r_w_stop.json()["running"])
            self.assertTrue(r_w_stop.json()["isaac_synced"])
            self.assertIn("stop_worker_patrol(park=True)", executed_snippets[-1])

            # --- 2. Graceful offline fallback when Isaac Sim 8227 is unavailable ---
            sys_mgr._kit_client = _FakeOfflineKit()
            r_off = self.client.post("/api/v1/system/isaac/sync-instruments", json={})
            self.assertEqual(r_off.status_code, 200)
            off_body = r_off.json()
            self.assertTrue(off_body["ok"])
            self.assertFalse(off_body["isaac_synced"])
            self.assertEqual(off_body["mode"], "mock")
            self.assertEqual(off_body["sim_mode"], "realistic")
            self.assertIsInstance(off_body["seed"], int)
            self.assertEqual(off_body["updated_count"], 64)
            self.assertGreaterEqual(len(off_body["anomalies"]), 2)

            r_wo_start = self.client.post("/api/v1/system/isaac/worker", json={"action": "start"})
            self.assertEqual(r_wo_start.status_code, 200)
            self.assertTrue(r_wo_start.json()["ok"])
            self.assertTrue(r_wo_start.json()["running"])
            self.assertFalse(r_wo_start.json()["isaac_synced"])
            self.assertEqual(r_wo_start.json()["mode"], "mock")

            r_wo_stop = self.client.post("/api/v1/system/isaac/worker", json={"action": "stop"})
            self.assertEqual(r_wo_stop.status_code, 200)
            self.assertFalse(r_wo_stop.json()["running"])
            self.assertEqual(r_wo_stop.json()["mode"], "mock")

            # --- 3. Fast 0.35 s probe short-circuit when real TcpKitClient hits closed ephemeral port (NEVER 8227) ---
            sys_mgr._kit_client = None
            orig_port = sys_mgr.isaac_port
            closed_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            closed_sock.bind(("127.0.0.1", 0))
            closed_port = closed_sock.getsockname()[1]
            closed_sock.close()
            try:
                sys_mgr.isaac_port = closed_port
                import time as _time

                t0 = _time.monotonic()
                r_fast = self.client.post("/api/v1/system/isaac/sync-instruments", json={"seed": 9999})
                elapsed = _time.monotonic() - t0
                self.assertEqual(r_fast.status_code, 200)
                self.assertFalse(r_fast.json()["isaac_synced"])
                self.assertEqual(r_fast.json()["mode"], "mock")
                self.assertLess(elapsed, 2.0, f"Offline probe fallback took too long: {elapsed:.2f}s")
            finally:
                sys_mgr.isaac_port = orig_port

            # Validation errors
            self.assertEqual(
                self.client.post("/api/v1/system/isaac/sync-instruments", json={"sim_mode": "bogus"}).status_code,
                400,
            )
            self.assertEqual(
                self.client.post("/api/v1/system/isaac/worker", json={"action": "dance"}).status_code,
                422,
            )
        finally:
            sys_mgr._kit_client = orig_kit

    def test_14_auto_sync_mission_and_worker_patrol_in_isaac_mode(self) -> None:
        import json

        sys_mgr = self.app.state.services["system_manager"]
        mm = self.app.state.services["mission_manager"]
        snippets: list[str] = []

        class _FakeKit:
            connected = True
            last_error = None

            def execute_python(self, code: str, timeout_s: float | None = None) -> dict:
                _ = timeout_s
                snippets.append(code)
                if "apply_readings_live" in code:
                    return {
                        "status": "ok",
                        "output": json.dumps({"ok": True, "updated_analog": 16, "updated_digital": 48, "missing": []}),
                    }
                if "start_worker_patrol" in code:
                    return {"status": "ok", "output": json.dumps({"ok": True, "running": True, "clip": "Walk"})}
                if "stop_worker_patrol" in code:
                    return {"status": "ok", "output": json.dumps({"ok": True, "running": False, "clip": "Idle"})}
                return {"status": "ok", "output": json.dumps({"ok": True})}

        orig_mode = sys_mgr.active_mode
        orig_kit = sys_mgr._kit_client
        try:
            sys_mgr.active_mode = "isaac"
            sys_mgr._kit_client = _FakeKit()

            # Starting a mission in 'isaac' mode auto-syncs instrument readings to 3D
            r_m = self.client.post(
                "/api/v1/missions",
                json={"sim_mode": "realistic", "seed": 8888, "auto_start": True},
            )
            self.assertEqual(r_m.status_code, 200)
            mid = r_m.json()["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))
            self.assertTrue(any("apply_readings_live" in s for s in snippets), "Mission start must auto-sync 3D readings")
            self.assertEqual(sys_mgr.get_isaac_status()["last_sync"]["seed"], 8888)

            # Triggering human_obstacle demo in 'isaac' mode auto-starts worker patrol AND syncs readings
            snippets.clear()
            r_demo = self.client.post("/api/v1/demo/trigger", json={"scenario": "human_obstacle"})
            self.assertEqual(r_demo.status_code, 200)
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))
            self.assertTrue(any("start_worker_patrol" in s for s in snippets), "human_obstacle must auto-start 3D worker")
            self.assertTrue(any("apply_readings_live" in s for s in snippets), "human_obstacle mission must sync readings")
            _ = mid
        finally:
            sys_mgr.active_mode = orig_mode
            sys_mgr._kit_client = orig_kit
            mm.reset_demo_faults(silent=True)

    def test_15_isaac_launch_endpoint_already_running_and_spawning(self) -> None:
        sys_mgr = self.app.state.services["system_manager"]
        orig_port = sys_mgr.isaac_port
        try:
            sys_mgr.isaac_port = 8227
            # 1. Already running path (mocked probe=True, never touches real 8227)
            with (
                patch.object(
                    sys_mgr,
                    "probe_isaac_sim",
                    return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                ),
                patch("backend.system_manager.subprocess.Popen") as m_popen,
            ):
                r_up = self.client.post("/api/v1/system/isaac/launch")
            self.assertEqual(r_up.status_code, 200)
            body_up = r_up.json()
            self.assertTrue(body_up["ok"])
            self.assertTrue(body_up["already_running"])
            self.assertFalse(body_up["launching"])
            self.assertEqual(body_up["message"], "Isaac Sim 6.1 (8227) уже запущен")
            m_popen.assert_not_called()

            # 2. Launching path (mocked probe=False + mocked Popen)
            sys_mgr._isaac_connected = False
            sys_mgr._isaac_launching = False
            sys_mgr._isaac_launch_started_ts = 0.0
            with (
                patch.object(
                    sys_mgr,
                    "probe_isaac_sim",
                    return_value={"connected": False, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                ),
                patch("backend.system_manager.subprocess.Popen") as m_popen,
            ):
                r_launch = self.client.post("/api/v1/system/isaac/launch")
                self.assertEqual(r_launch.status_code, 200)
                body_l = r_launch.json()
                self.assertTrue(body_l["ok"])
                self.assertFalse(body_l["already_running"])
                self.assertTrue(body_l["launching"])
                self.assertIn("Запускается NVIDIA Isaac Sim 6.1", body_l["message"])
                self.assertEqual(m_popen.call_count, 1)
                spawn_cmd = m_popen.call_args.args[0]
                self.assertTrue(any("start_factory_v2.bat" in str(part) for part in spawn_cmd))
                expected_flags = getattr(subprocess, "CREATE_NEW_CONSOLE", 0)
                self.assertEqual(m_popen.call_args.kwargs.get("creationflags"), expected_flags)

                st = self.client.get("/api/v1/system/status").json()
                self.assertTrue(st["isaac_sim"]["launching"])

                # Second launch call while already launching must NOT spawn a duplicate process
                r_dup = self.client.post("/api/v1/system/isaac/launch")
                self.assertEqual(r_dup.status_code, 200)
                self.assertTrue(r_dup.json()["launching"])
                self.assertEqual(m_popen.call_count, 1)
        finally:
            sys_mgr.isaac_port = orig_port
            sys_mgr._isaac_launching = False
            sys_mgr._isaac_launch_started_ts = 0.0
            sys_mgr._isaac_connected = False

    def test_16_background_monitor_auto_switch_pin_mission_guard_and_offline(self) -> None:
        from adapters.base import RobotPose, RobotTelemetry
        from backend.system_manager import SystemManager
        from mission.manager import MissionManager

        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            db = DataService(db_path=root / "mon.db", media_dir=root / "media")
            mock_ad = MockGo2Adapter(time_scale=0.0, cruise_speed_mps=8.0)
            mm = MissionManager(data_service=db, adapter=mock_ad)
            sys_mgr = SystemManager(
                db=db,
                mission_manager=mm,
                mock_adapter=mock_ad,
                auto_monitor_interval_s=0.0,
            )

            class _FakeSimAdapter:
                mode_name = "isaac"
                nav2_available = False
                isaac_ready = True
                isaac_playing = True
                direct_walk_ready = True
                camera_http_port = 8765
                walk_status = "idle"

                def __init__(self) -> None:
                    self.connected = False
                    self.disconnect_calls = 0

                def connect(self) -> bool:
                    self.connected = True
                    return True

                def disconnect(self) -> None:
                    self.disconnect_calls += 1
                    self.connected = False

                def get_telemetry(self) -> RobotTelemetry:
                    return RobotTelemetry(
                        pose=RobotPose(-12.0, -8.3, 90.0),
                        connected=self.connected,
                        mode="isaac",
                    )

                def clear_faults(self) -> None:
                    pass

            class _FakeKitLive:
                def __init__(self, state: dict) -> None:
                    self.state = state

                def get_live_state(self, timeout_s: float = 1.5) -> dict:
                    _ = timeout_s
                    return dict(self.state)

            fake_sim = _FakeSimAdapter()
            fake_kit = _FakeKitLive(
                {
                    "ok": True,
                    "ready": False,
                    "playing": True,
                    "direct_walk_ready": False,
                    "camera_http_port": 8765,
                    "walk_status": "idle",
                }
            )
            sys_mgr._kit_client = fake_kit
            sys_mgr._extra_adapters["isaac"] = fake_sim

            try:
                # 1. Reachable but ready=False -> must NOT auto-switch
                with patch.object(
                    sys_mgr,
                    "probe_isaac_sim",
                    return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                ):
                    r1 = sys_mgr._monitor_isaac_once()
                    self.assertTrue(r1["connected"])
                    self.assertFalse(r1["ready"])
                    self.assertFalse(r1["auto_switched"])
                    self.assertEqual(sys_mgr.active_mode, "mock")

                    # 2. Ready & playing, idle, not pinned -> MUST auto-switch mock -> isaac
                    fake_kit.state.update({"ready": True, "playing": True, "direct_walk_ready": True})
                    with patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim):
                        r2 = sys_mgr._monitor_isaac_once()
                    self.assertTrue(r2["auto_switched"])
                    self.assertEqual(sys_mgr.active_mode, "isaac")
                    st = sys_mgr.get_status()
                    self.assertTrue(st["robot_connected"])
                    self.assertTrue(st["isaac_sim"]["connected"])
                    self.assertTrue(st["isaac_sim"]["ready"])
                    self.assertTrue(st["isaac_sim"]["playing"])
                    self.assertTrue(st["isaac_sim"]["direct_walk_ready"])
                    self.assertEqual(st["isaac_sim"]["camera_http_port"], 8765)
                    self.assertEqual(st["isaac_sim"]["walk_status"], "idle")
                    self.assertTrue(st["isaac_sim"]["auto_switched"])
                    self.assertFalse(st["isaac_sim"]["user_pinned_mock"])

                    # Subsequent tick must NOT record duplicate auto-switch events
                    auto_evts_before = [
                        e for e in db.list_events(limit=50) if e["code"] == "SYSTEM_AUTO_MODE_SWITCH"
                    ]
                    self.assertEqual(len(auto_evts_before), 1)
                    r2_again = sys_mgr._monitor_isaac_once()
                    self.assertFalse(r2_again["auto_switched"])
                    auto_evts_after = [
                        e for e in db.list_events(limit=50) if e["code"] == "SYSTEM_AUTO_MODE_SWITCH"
                    ]
                    self.assertEqual(len(auto_evts_after), 1)

                    # 3. Verify direct walk vs Nav2 messages in switch_mode("isaac")
                    fake_sim.nav2_available = False
                    with patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim):
                        sw_direct = sys_mgr.switch_mode("isaac", manual=True)
                    self.assertEqual(
                        sw_direct["message"],
                        "Подключено к живому Isaac Sim 6.1 (прямая походка robot_lab + живая 3D PTZ-камера)",
                    )
                    fake_sim.nav2_available = True
                    with patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim):
                        sw_nav2 = sys_mgr.switch_mode("isaac", manual=True)
                    self.assertEqual(
                        sw_nav2["message"],
                        "Подключено к живому Isaac Sim 6.1 (ROS 2 Nav2 + живая 3D PTZ-камера)",
                    )
                    fake_sim.nav2_available = False

                # 4. Graceful offline handling when 8227 disappears while idle in isaac mode
                with patch.object(
                    sys_mgr,
                    "probe_isaac_sim",
                    return_value={"connected": False, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                ):
                    r_off = sys_mgr._monitor_isaac_once()
                self.assertFalse(r_off["connected"])
                self.assertFalse(r_off["ready"])
                st_off = sys_mgr.get_status()
                self.assertEqual(st_off["active_mode"], "isaac")
                self.assertFalse(st_off["isaac_sim"]["connected"])
                self.assertFalse(st_off["isaac_sim"]["ready"])
                self.assertFalse(st_off["isaac_sim"]["direct_walk_ready"])
                self.assertFalse(st_off["robot_connected"])

                # 5. User manually pins mock -> must NOT auto-switch even when 8227 returns ready
                sys_mgr.switch_mode("mock", manual=True)
                self.assertTrue(sys_mgr._user_pinned_mock)
                with (
                    patch.object(
                        sys_mgr,
                        "probe_isaac_sim",
                        return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                    ),
                    patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim),
                ):
                    r_pinned = sys_mgr._monitor_isaac_once()
                self.assertFalse(r_pinned["auto_switched"])
                self.assertEqual(sys_mgr.active_mode, "mock")
                self.assertTrue(sys_mgr.get_status()["isaac_sim"]["user_pinned_mock"])

                # 6. Active mission running -> must NOT auto-switch even when not pinned
                sys_mgr._user_pinned_mock = False
                sys_mgr._auto_switch_attempted_online = False
                with (
                    patch.object(
                        sys_mgr,
                        "probe_isaac_sim",
                        return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                    ),
                    patch.object(mm, "is_running", return_value=True),
                    patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim),
                ):
                    r_busy = sys_mgr._monitor_isaac_once()
                self.assertFalse(r_busy["auto_switched"])
                self.assertEqual(sys_mgr.active_mode, "mock")

                # 7. Background daemon thread starts & shuts down cleanly when interval > 0
                sys_mgr_bg = SystemManager(
                    db=db,
                    mission_manager=mm,
                    mock_adapter=mock_ad,
                    auto_monitor_interval_s=0.05,
                )
                try:
                    self.assertIsNotNone(sys_mgr_bg._monitor_thread)
                    self.assertTrue(sys_mgr_bg._monitor_thread.daemon)
                finally:
                    sys_mgr_bg.shutdown()
                    if sys_mgr_bg._monitor_thread is not None:
                        self.assertFalse(sys_mgr_bg._monitor_thread.is_alive())
            finally:
                sys_mgr.shutdown()
                db.close()

    def test_17_camera_stream_isaac_ptz_fast_path_and_station_cv_hold(self) -> None:
        import cv2
        import numpy as np
        from backend.camera_stream import CameraStreamManager

        fake_ptz_jpeg = b"\xff\xd8\xff\xe0FAKE_ISAAC_8765_JPEG\xff\xd9"
        live_rgb_frame = np.full((120, 160, 3), (20, 180, 90), dtype=np.uint8)
        raw_station = np.full((120, 160, 3), (220, 30, 30), dtype=np.uint8)
        ann_station = np.full((120, 160, 3), (30, 60, 230), dtype=np.uint8)

        class _FakeIsaacCameraAdapter:
            mode_name = "isaac"

            def __init__(self) -> None:
                self.jpeg_payload: bytes | None = fake_ptz_jpeg
                self.jpeg_calls = 0
                self.rgb_calls = 0

            def get_live_camera_jpeg(self) -> bytes | None:
                self.jpeg_calls += 1
                return self.jpeg_payload

            def get_live_camera_rgb(self) -> np.ndarray:
                self.rgb_calls += 1
                return live_rgb_frame

        fake_ad = _FakeIsaacCameraAdapter()
        cam = CameraStreamManager(lambda: fake_ad)

        # 1. No station frame held -> fast-path zero-reencode live PTZ JPEG
        out_fast = cam.get_latest_jpeg(overlay=True)
        self.assertEqual(out_fast, fake_ptz_jpeg)
        self.assertEqual(fake_ad.jpeg_calls, 1)
        self.assertEqual(cam._resolve_target_fps(None), 8.0)

        # 2. When get_live_camera_jpeg returns None -> falls back to get_live_camera_rgb()
        fake_ad.jpeg_payload = None
        rgb_live = cam.get_frame_rgb(overlay=True)
        self.assertEqual(fake_ad.rgb_calls, 1)
        self.assertEqual(int(rgb_live[60, 80, 1]), 180)
        enc_live = cam.get_latest_jpeg(overlay=True)
        self.assertTrue(enc_live.startswith(b"\xff\xd8"))

        # 3. Station capture held for 3.5 s: CV overlay toggle serves annotated vs raw station frame
        fake_ad.jpeg_payload = fake_ptz_jpeg
        cam.update_station_frames(raw_station, ann_station)
        jpeg_ann = cam.get_latest_jpeg(overlay=True)
        jpeg_raw = cam.get_latest_jpeg(overlay=False)
        self.assertNotEqual(jpeg_ann, fake_ptz_jpeg)
        self.assertNotEqual(jpeg_raw, fake_ptz_jpeg)

        dec_ann = cv2.imdecode(np.frombuffer(jpeg_ann, dtype=np.uint8), cv2.IMREAD_COLOR)
        dec_raw = cv2.imdecode(np.frombuffer(jpeg_raw, dtype=np.uint8), cv2.IMREAD_COLOR)
        # BGR channel check: annotated is blue-dominant (R=30, B=230), raw is red-dominant (R=220, B=30)
        self.assertGreater(int(dec_ann[60, 80, 0]), int(dec_ann[60, 80, 2]))
        self.assertGreater(int(dec_raw[60, 80, 2]), int(dec_raw[60, 80, 0]))

        # 4. After 3.5 s hold window expires -> returns to fast-path live PTZ JPEG
        cam._station_capture_ts -= 4.0
        out_after = cam.get_latest_jpeg(overlay=True)
        self.assertEqual(out_after, fake_ptz_jpeg)

    def test_18_mission_start_in_isaac_mode_syncs_before_navigation(self) -> None:
        from adapters.base import CapturedFrame, NavigationResult, RobotPose, RobotTelemetry
        from backend.seed import seed_database_if_empty
        from mission.manager import MissionManager
        import numpy as np

        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            db = DataService(db_path=root / "sync_order.db", media_dir=root / "media")
            seed_database_if_empty(db, include_historical_runs=False)
            # Keep only 1 enabled waypoint so test finishes instantly
            route = db.get_default_route()
            wps = route["waypoints"]
            for idx, wp in enumerate(wps):
                wp["enabled"] = idx == 0
                wp["settle_time_s"] = 0.0
                wp["max_retries"] = 0
            db.update_route_waypoints(route["id"], wps, actor="test")

            timeline: list[tuple] = []

            class _OrderCheckIsaacAdapter:
                mode_name = "isaac"
                time_scale = 0.0

                def get_telemetry(self) -> RobotTelemetry:
                    return RobotTelemetry(pose=RobotPose(-12.0, -8.3, 90.0), connected=True, mode="isaac")

                def navigate_to(self, x: float, y: float, yaw_deg: float, **kwargs: object) -> NavigationResult:
                    timeline.append(("navigate_to", kwargs.get("station_id")))
                    return NavigationResult(status="reached", final_pose=RobotPose(x, y, yaw_deg))

                def capture_frame(self, station_id: str | None = None, lighting: str = "normal") -> CapturedFrame:
                    blank = np.full((64, 64, 3), 20, dtype=np.uint8)
                    return CapturedFrame(
                        image_rgb=blank,
                        width=64,
                        height=64,
                        timestamp_utc="2026-01-01T00:00:00Z",
                        source="isaac",
                        lighting=lighting,
                        pose=RobotPose(-14.14, -8.3, 180.0),
                        station_hint=station_id,
                    )

                def stop(self) -> None:
                    pass

                def clear_faults(self) -> None:
                    pass

            ad = _OrderCheckIsaacAdapter()
            mm = MissionManager(data_service=db, adapter=ad)

            def _sync_hook(**kwargs: object) -> dict:
                timeline.append(("sync", kwargs.get("sim_mode"), kwargs.get("seed")))
                return {"ok": True, "isaac_synced": True}

            mm.set_isaac_sync_hooks(on_sync_instruments=_sync_hook)
            try:
                mission = mm.create_mission(sim_mode="realistic", seed=777123, auto_start=True)
                self.assertTrue(mm.wait_for_idle(timeout_s=15.0))
                self.assertGreaterEqual(len(timeline), 2)
                self.assertEqual(timeline[0], ("sync", "realistic", 777123))
                self.assertEqual(timeline[1][0], "navigate_to")
                sync_calls = [ev for ev in timeline if ev[0] == "sync"]
                self.assertEqual(len(sync_calls), 1, "Sync hook must run once before navigation (no duplicates)")
                _ = mission

                # Non-fatal fallback: if sync hook raises, mission still starts & navigates cleanly
                timeline.clear()

                def _failing_sync_hook(**kwargs: object) -> dict:
                    timeline.append(("sync_fail", kwargs.get("sim_mode"), kwargs.get("seed")))
                    raise RuntimeError("Simulated Kit sync error")

                mm.set_isaac_sync_hooks(on_sync_instruments=_failing_sync_hook)
                mm.create_mission(sim_mode="normal", seed=111222, auto_start=True)
                self.assertTrue(mm.wait_for_idle(timeout_s=15.0))
                self.assertEqual(timeline[0], ("sync_fail", "normal", 111222))
                self.assertEqual(timeline[1][0], "navigate_to")
                fallback_evts = [
                    e for e in db.list_events(limit=50) if e["code"] == "ISAAC_INSTRUMENTS_SYNC_FALLBACK"
                ]
                self.assertEqual(len(fallback_evts), 1)
            finally:
                db.close()

    def test_19_persisted_isaac_mode_on_restart_never_leaves_mock_split_brain(self) -> None:
        from adapters.base import RobotPose, RobotTelemetry
        from backend.system_manager import SystemManager
        from mission.manager import MissionManager

        with tempfile.TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            db = DataService(db_path=root / "persisted.db", media_dir=root / "media")
            # Simulate an existing DB where a previous session saved active_mode='isaac'
            db.update_settings({"active_mode": "isaac"}, actor="operator")

            mock_ad = MockGo2Adapter(time_scale=0.0, cruise_speed_mps=8.0)
            mm = MissionManager(data_service=db, adapter=mock_ad)
            sys_mgr = SystemManager(
                db=db,
                mission_manager=mm,
                mock_adapter=mock_ad,
                auto_monitor_interval_s=0.0,
            )

            class _FakeSim:
                mode_name = "isaac"
                nav2_available = False
                isaac_ready = True
                isaac_playing = True
                direct_walk_ready = True
                camera_http_port = 8765
                walk_status = "idle"

                def __init__(self) -> None:
                    self._connected = False

                def connect(self) -> bool:
                    self._connected = True
                    return True

                def disconnect(self) -> None:
                    self._connected = False

                def get_telemetry(self) -> RobotTelemetry:
                    return RobotTelemetry(
                        pose=RobotPose(-12.0, -8.3, 90.0),
                        connected=self._connected,
                        mode="isaac",
                    )

                def clear_faults(self) -> None:
                    pass

            class _FakeKitReady:
                def get_live_state(self, timeout_s: float = 1.5) -> dict:
                    _ = timeout_s
                    return {
                        "ok": True,
                        "ready": True,
                        "playing": True,
                        "direct_walk_ready": True,
                        "camera_http_port": 8765,
                        "walk_status": "idle",
                    }

            fake_sim = _FakeSim()
            sys_mgr._kit_client = _FakeKitReady()
            sys_mgr._extra_adapters["isaac"] = fake_sim
            try:
                # 1. At boot, active_mode MUST match attached mock_adapter (no split-brain!)
                self.assertEqual(sys_mgr.active_mode, "mock")
                self.assertIs(mm.adapter, mock_ad)

                # 2. First monitor tick sees ready & playing -> swaps adapter to SimGo2Adapter!
                with (
                    patch.object(
                        sys_mgr,
                        "probe_isaac_sim",
                        return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                    ),
                    patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim),
                ):
                    r_on = sys_mgr._monitor_isaac_once()
                self.assertTrue(r_on["auto_switched"])
                self.assertEqual(sys_mgr.active_mode, "isaac")
                self.assertIs(mm.adapter, fake_sim)
                self.assertTrue(sys_mgr.get_status()["robot_connected"])

                # 3. Isaac Sim goes offline while idle -> disconnects adapter cleanly
                with patch.object(
                    sys_mgr,
                    "probe_isaac_sim",
                    return_value={"connected": False, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                ):
                    sys_mgr._monitor_isaac_once()
                self.assertFalse(fake_sim._connected)
                self.assertFalse(sys_mgr.get_status()["robot_connected"])

                # 4. Isaac Sim restarts and comes back ready -> auto-reconnects SimGo2Adapter!
                with (
                    patch.object(
                        sys_mgr,
                        "probe_isaac_sim",
                        return_value={"connected": True, "host": "127.0.0.1", "port": 8227, "scene": "factory_v2"},
                    ),
                    patch.object(sys_mgr, "_load_optional_adapter", return_value=fake_sim),
                ):
                    r_re = sys_mgr._monitor_isaac_once()
                self.assertTrue(r_re["auto_switched"])
                self.assertTrue(fake_sim._connected)
                self.assertTrue(sys_mgr.get_status()["robot_connected"])
            finally:
                sys_mgr.shutdown()
                db.close()


if __name__ == "__main__":
    unittest.main()
