"""Integration tests for FastAPI backend, SQLite WAL DataService, seeding, WebSockets, and PDF/CSV reports."""
from __future__ import annotations

from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import unittest

from fastapi.testclient import TestClient

from adapters.mock_go2 import MockGo2Adapter
from backend.database import DataService
from backend.main import create_app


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

        # Isaac probe returns valid JSON even when Isaac Sim is offline
        pr = self.client.post("/api/v1/system/isaac/probe")
        self.assertEqual(pr.status_code, 200)
        self.assertIn("connected", pr.json())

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


if __name__ == "__main__":
    unittest.main()
