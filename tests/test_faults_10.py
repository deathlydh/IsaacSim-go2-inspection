"""End-to-end verification tests for ALL 10 TZ §12 non-standard fault scenarios."""
from __future__ import annotations

from contextlib import contextmanager
from pathlib import Path
import tempfile
import time
import unittest

from adapters.mock_go2 import MockGo2Adapter
from backend.database import DataService
from backend.seed import seed_database_if_empty
from mission.fsm import MissionState
from mission.manager import MissionManager
from mission.outbox import PersistentOutbox


@contextmanager
def _stack(*, time_scale: float = 0.0, cruise_speed_mps: float = 12.0):
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        db = DataService(root / "test.db", root / "media")
        try:
            seed_database_if_empty(db, include_historical_runs=False)
            adapter = MockGo2Adapter(
                time_scale=time_scale,
                cruise_speed_mps=cruise_speed_mps,
                battery_charge_pct_per_s=45.0,
            )
            outbox = PersistentOutbox(root / "outbox.jsonl")
            mm = MissionManager(db, adapter, outbox)
            yield db, adapter, outbox, mm
        finally:
            if mm.is_running() and mm._active_mission_id is not None:
                try:
                    mm.cancel_mission(mm._active_mission_id, actor="system")
                    mm.wait_for_idle(timeout_s=3.0)
                except Exception:
                    pass
            db.close()


class TestAll10FaultScenarios(unittest.TestCase):
    def test_01_dynamic_obstacle_stop_1m_wait_10s_then_bypass_reroute(self) -> None:
        """TZ §12.1: moving human blocks north aisle -> stop >= 1.0m -> wait 10.0s -> southern bypass."""
        with _stack(time_scale=0.0, cruise_speed_mps=10.0) as (db, adapter, _, mm):
            res = mm.trigger_demo_scenario("human_obstacle")
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            evts = db.get_mission_events(mid)
            stop_evts = [e for e in evts if e["code"] == "DYNAMIC_OBSTACLE_STOP"]
            reroute_evts = [e for e in evts if e["code"] == "DYNAMIC_OBSTACLE_REROUTED"]
            self.assertGreaterEqual(len(stop_evts), 1, "Must log DYNAMIC_OBSTACLE_STOP")
            self.assertGreaterEqual(len(reroute_evts), 1, "Must reroute after 10s wait")

            self.assertGreaterEqual(stop_evts[0]["payload"]["distance_m"], 1.0)
            self.assertGreaterEqual(reroute_evts[0]["payload"]["wait_elapsed_s"], 10.0)
            bypass_pts = reroute_evts[0]["payload"]["bypass_path"]
            self.assertTrue(any(pt[1] <= -4.0 for pt in bypass_pts), f"Expected southern bypass in {bypass_pts}")

            final = db.get_mission(mid)
            self.assertEqual(len(final["completed_stations"]), 16)
            self.assertIn(final["status"], ("completed_success", "completed_with_warnings"))

    def test_02_unreachable_station_2_retries_then_skip_with_warning(self) -> None:
        """TZ §12.2: P02 unreachable -> 2 approach attempts -> marked unreachable -> continues 15 others."""
        with _stack() as (db, _, _, mm):
            res = mm.trigger_demo_scenario("unreachable_station", params={"station_id": "P02"})
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final = db.get_mission(mid)
            self.assertEqual(final["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            self.assertIn("P02", final["unreachable_stations"])
            self.assertEqual(len(final["completed_stations"]), 15)

            p02_attempts = [a for a in db.get_mission_attempts(mid) if a["station_id"] == "P02"]
            self.assertEqual(len(p02_attempts), 2)
            ev_codes = {e["code"] for e in db.get_mission_events(mid)}
            self.assertIn("WAYPOINT_UNREACHABLE", ev_codes)

    def test_03_occluded_and_missing_instrument_zero_fabrication(self) -> None:
        """TZ §12.3: occluded (R02G) and missing (P01T) -> max_retries=2 -> value=None, unreadable/not_found."""
        with _stack() as (db, _, _, mm):
            res = mm.trigger_demo_scenario("occluded_instrument")
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final = db.get_mission(mid)
            self.assertEqual(final["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            meas_map = {m["instrument_id"]: m for m in db.get_mission_measurements(mid)}

            self.assertIsNone(meas_map["R02G"]["recognized_value"])
            self.assertEqual(meas_map["R02G"]["threshold_status"], "unreadable")
            self.assertEqual(meas_map["R02G"]["attempt_no"], 3)

            self.assertIsNone(meas_map["P01T"]["recognized_value"])
            self.assertEqual(meas_map["P01T"]["threshold_status"], "unreadable")
            self.assertEqual(meas_map["P01T"]["read_status"], "not_found")
            self.assertEqual(meas_map["P01T"]["attempt_no"], 3)

            ev_codes = {e["code"] for e in db.get_mission_events(mid)}
            self.assertTrue("INSTRUMENT_UNREADABLE" in ev_codes or "INSTRUMENT_NOT_FOUND" in ev_codes)

    def test_04_glare_and_challenging_lighting_quality_gate(self) -> None:
        """TZ §12.4: glare under challenging light -> honest Quality Gate unreadable on V02H & E02G."""
        with _stack() as (db, _, _, mm):
            res = mm.trigger_demo_scenario("glare_challenging")
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final = db.get_mission(mid)
            self.assertEqual(final["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            meas_map = {m["instrument_id"]: m for m in db.get_mission_measurements(mid)}
            for iid in ("V02H", "E02G"):
                self.assertIsNone(meas_map[iid]["recognized_value"])
                self.assertEqual(meas_map[iid]["threshold_status"], "unreadable")
                self.assertEqual(meas_map[iid]["error_text"], "glare")

    def test_05_threshold_alarm_and_warning_continues_autonomously(self) -> None:
        """TZ §12.5: gas leak & overheat -> valid reading (0 capture retries), alerts logged, continues."""
        with _stack() as (db, _, _, mm):
            res = mm.trigger_demo_scenario("gas_leak_overheat")
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final = db.get_mission(mid)
            self.assertEqual(final["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            self.assertEqual(len(final["completed_stations"]), 16)
            meas_map = {m["instrument_id"]: m for m in db.get_mission_measurements(mid)}
            self.assertEqual(meas_map["P03G"]["threshold_status"], "alarm")
            self.assertEqual(meas_map["P03G"]["attempt_no"], 1)
            self.assertEqual(meas_map["P04T"]["threshold_status"], "alarm")
            self.assertEqual(meas_map["E03C"]["threshold_status"], "warning")

            ev_codes = {e["code"] for e in db.get_mission_events(mid)}
            self.assertIn("THRESHOLD_ALARM", ev_codes)
            self.assertIn("THRESHOLD_WARNING", ev_codes)

    def test_06_localization_lost_3_retries_then_intervention_and_resolve(self) -> None:
        """TZ §12.6: localization lost -> immediate stop -> 3 recovery attempts -> intervention_required."""
        with _stack(time_scale=0.005, cruise_speed_mps=15.0) as (db, _, _, mm):
            res = mm.trigger_demo_scenario("localization_lost")
            mid = res["mission"]["id"]

            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                if mm.get_active_state()[1] == MissionState.INTERVENTION_REQUIRED.value:
                    break
                time.sleep(0.02)
            self.assertEqual(mm.get_active_state()[1], MissionState.INTERVENTION_REQUIRED.value)

            evts = db.get_mission_events(mid)
            rec_attempts = [e for e in evts if e["code"] == "LOCALIZATION_RECOVERY_ATTEMPT"]
            self.assertEqual(len(rec_attempts), 3)
            self.assertTrue(any(e["code"] == "INTERVENTION_REQUIRED" for e in evts))

            mm.resolve_intervention(mid, action="resume", actor="operator")
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))
            final = db.get_mission(mid)
            self.assertEqual(final["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            self.assertEqual(len(final["completed_stations"]), 16)

    def test_07_db_write_error_buffers_in_outbox_and_recovers_zero_duplicates(self) -> None:
        """TZ §12.7: real DB write failures -> PersistentOutbox buffers -> flushes cleanly with 0 duplicates."""
        with _stack() as (db, _, outbox, mm):
            res = mm.trigger_demo_scenario("db_write_error", params={"fail_count": 10})
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            self.assertEqual(db.get_injected_write_failures(), 0)
            mm.flush_outbox_now()
            self.assertEqual(outbox.pending_count(), 0)

            meas = db.get_mission_measurements(mid)
            self.assertEqual(len(meas), 64)
            self.assertEqual(len({m["instrument_id"] for m in meas}), 64)
            ev_codes = {e["code"] for e in db.get_mission_events(mid)}
            self.assertIn("DB_WRITE_FAILED", ev_codes)

    def test_08_comms_drop_autonomous_outbox_and_idempotent_flush(self) -> None:
        """TZ §12.8: comms dropped -> mission finishes autonomously -> outbox persists & flushes with 0 dups."""
        with _stack() as (db, _, outbox, mm):
            mm.faults.set_comms_drop(True, duration_s=None)
            mission = mm.create_mission(scenario="comms_drop", seed=101, auto_start=True)
            mid = mission["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            self.assertEqual(db.count_measurements(mid), 0)
            self.assertGreaterEqual(outbox.pending_count(), 64)

            reloaded = PersistentOutbox(outbox.path)
            self.assertEqual(reloaded.pending_count(), outbox.pending_count())

            mm.faults.set_comms_drop(False)
            queued_copy = outbox.peek_all()
            flush1 = mm.flush_outbox_now()
            self.assertGreaterEqual(flush1["flushed"], 64)
            self.assertEqual(outbox.pending_count(), 0)
            self.assertEqual(db.count_measurements(mid), 64)

            for item in queued_copy:
                outbox.enqueue(item["kind"], item["payload"])
            outbox.flush(db, ui_link_up=True)
            self.assertEqual(db.count_measurements(mid), 64)

    def test_09_low_battery_return_dock_charge_resume_from_first_unvisited(self) -> None:
        """TZ §12.9: low battery (18%) after 2 stations -> dock -> charge >=85% -> resume at 3rd station (R03)."""
        with _stack() as (db, adapter, _, mm):
            res = mm.trigger_demo_scenario("low_battery_charge", params={"after_stations": 2, "battery_pct": 18.0})
            mid = res["mission"]["id"]
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final = db.get_mission(mid)
            self.assertEqual(len(final["completed_stations"]), 16)
            self.assertEqual(final["completed_stations"][:4], ["R01", "R02", "R03", "R04"])

            evts = db.get_mission_events(mid)
            codes = [e["code"] for e in evts]
            self.assertIn("BATTERY_LOW_RETURN", codes)
            self.assertIn("BATTERY_CHARGED_RESUMING", codes)
            self.assertLess(codes.index("BATTERY_LOW_RETURN"), codes.index("BATTERY_CHARGED_RESUMING"))

            states_visited = [h["to"] for h in mm._fsm.history]
            self.assertIn("returning_to_charge", states_visited)
            self.assertIn("charging", states_visited)
            self.assertIn("resuming_unfinished", states_visited)

            self.assertEqual(db.count_measurements(mid), 64)
            self.assertGreaterEqual(adapter.get_telemetry().battery_pct, 75.0)

    def test_10_estop_latch_and_clear_works_without_active_mission(self) -> None:
        """TZ §12.10: E-STOP works standalone and during missions, latches motion until explicit clear."""
        with _stack() as (db, adapter, _, mm):
            res = mm.trigger_demo_scenario("estop")
            self.assertTrue(res["estop_active"])
            self.assertTrue(adapter.get_telemetry().estop_active)
            tp = mm.teleop(0.4, 0.0, 0.0, 0.2, actor="operator")
            self.assertFalse(tp["ok"])
            mm.clear_estop(actor="operator")
            self.assertFalse(adapter.get_telemetry().estop_active)
            tp2 = mm.teleop(0.4, 0.0, 0.0, 0.2, actor="operator")
            self.assertTrue(tp2["ok"])

    def test_11_full_normal_explicit_normal_and_realistic_mode_mission_anomalies(self) -> None:
        """Verify full_normal stays completed_success while realistic mode detects anomalies & persists seed."""
        from mission.demo_scenarios import get_demo_scenario

        sc_normal = get_demo_scenario("full_normal")
        self.assertIsNotNone(sc_normal)
        self.assertEqual(sc_normal["sim_mode"], "normal")

        with _stack() as (db, _, _, mm):
            # 1. full_normal demo scenario explicitly uses sim_mode='normal' -> completed_success
            res = mm.trigger_demo_scenario("full_normal")
            mid_norm = res["mission"]["id"]
            self.assertEqual(res["mission"]["sim_mode"], "normal")
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))
            final_norm = db.get_mission(mid_norm)
            self.assertEqual(final_norm["status"], MissionState.COMPLETED_SUCCESS.value)
            self.assertEqual(len(final_norm["completed_stations"]), 16)
            self.assertEqual(final_norm["summary"].get("sim_mode"), "normal")

            # 2. Auto-random seed when seed=None produces fresh seeds on each creation
            m_auto_1 = mm.create_mission(sim_mode="realistic", seed=None, auto_start=False)
            m_auto_2 = mm.create_mission(sim_mode="realistic", seed=None, auto_start=False)
            self.assertEqual(m_auto_1["sim_mode"], "realistic")
            self.assertIsInstance(m_auto_1["seed"], int)
            self.assertIsInstance(m_auto_2["seed"], int)
            self.assertNotEqual(m_auto_1["seed"], m_auto_2["seed"])

            # 3. Full patrol in 'realistic' mode with explicit seed detects injected anomalies via CV
            m_real = mm.create_mission(sim_mode="realistic", seed=54321, auto_start=True)
            mid_real = m_real["id"]
            self.assertEqual(m_real["sim_mode"], "realistic")
            self.assertEqual(m_real["seed"], 54321)
            self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

            final_real = db.get_mission(mid_real)
            self.assertEqual(final_real["status"], MissionState.COMPLETED_WITH_WARNINGS.value)
            self.assertEqual(final_real["seed"], 54321)
            self.assertEqual(final_real["summary"].get("sim_mode"), "realistic")
            self.assertEqual(len(final_real["completed_stations"]), 16)

            meas = db.get_mission_measurements(mid_real)
            self.assertEqual(len(meas), 64)
            alarms = [m for m in meas if m["threshold_status"] == "alarm"]
            warns = [m for m in meas if m["threshold_status"] == "warning"]
            self.assertGreaterEqual(len(alarms), 1)
            self.assertGreaterEqual(len(warns), 1)
            anomaly_stations = {m["station_id"] for m in alarms + warns}
            self.assertEqual(len(anomaly_stations), len(alarms) + len(warns))
            ev_codes = {e["code"] for e in db.get_mission_events(mid_real)}
            self.assertIn("THRESHOLD_ALARM", ev_codes)
            self.assertIn("THRESHOLD_WARNING", ev_codes)


if __name__ == "__main__":
    unittest.main()
