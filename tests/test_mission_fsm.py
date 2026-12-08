"""Unit tests for the exact 14-state Mission FSM, transition table, and autonomous 10-step loop."""
from __future__ import annotations

from pathlib import Path
import tempfile
import time
import unittest

from adapters.mock_go2 import MockGo2Adapter
from backend.database import DataService
from backend.seed import seed_database_if_empty
from mission.fsm import (
    ALL_STATES,
    ALLOWED_TRANSITIONS,
    InvalidTransitionError,
    MissionFSM,
    MissionState,
    STATE_LABELS_RU,
    TERMINAL_STATES,
)
from mission.manager import MissionManager
from mission.outbox import PersistentOutbox


class TestMissionFSM(unittest.TestCase):
    def test_exact_14_states_and_russian_labels(self) -> None:
        self.assertEqual(len(ALL_STATES), 14)
        self.assertEqual(set(STATE_LABELS_RU.keys()), set(ALL_STATES))
        for st in ALL_STATES:
            self.assertTrue(len(STATE_LABELS_RU[st]) >= 4)
        self.assertEqual(
            TERMINAL_STATES,
            frozenset({"cancelled", "completed_with_warnings", "completed_success", "completed_with_error"}),
        )

    def test_all_legal_transitions_succeed_and_all_illegal_transitions_raise(self) -> None:
        for src in ALL_STATES:
            allowed = ALLOWED_TRANSITIONS[src]
            for dst in ALL_STATES:
                fsm = MissionFSM(src)
                if dst in allowed:
                    self.assertTrue(fsm.can_transition(dst))
                    res = fsm.transition(dst, reason="test_legal")
                    self.assertEqual(res, dst)
                    self.assertEqual(fsm.state, dst)
                else:
                    self.assertFalse(fsm.can_transition(dst))
                    with self.assertRaises(InvalidTransitionError):
                        fsm.transition(dst, reason="test_illegal")
                    self.assertEqual(fsm.state, src)

    def test_terminal_states_have_no_exits(self) -> None:
        for term in TERMINAL_STATES:
            fsm = MissionFSM(term)
            self.assertTrue(fsm.is_terminal)
            self.assertEqual(len(ALLOWED_TRANSITIONS[term]), 0)
            for dst in ALL_STATES:
                with self.assertRaises(InvalidTransitionError):
                    fsm.transition(dst)

    def test_full_10_step_autonomous_mission_execution(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            db = DataService(root / "test.db", root / "media")
            try:
                seed_database_if_empty(db, include_historical_runs=False)
                adapter = MockGo2Adapter(time_scale=0.0, cruise_speed_mps=12.0)
                mm = MissionManager(db, adapter, PersistentOutbox(root / "outbox.jsonl"))

                mission = mm.create_mission(scenario="full_normal", seed=101, auto_start=True)
                self.assertTrue(mm.wait_for_idle(timeout_s=25.0))

                final = db.get_mission(mission["id"])
                self.assertIsNotNone(final)
                self.assertEqual(final["status"], MissionState.COMPLETED_SUCCESS.value)
                self.assertEqual(len(final["completed_stations"]), 16)

                meas = db.get_mission_measurements(mission["id"])
                self.assertEqual(len(meas), 64)
                ok_count = sum(1 for m in meas if m["read_status"] == "ok")
                self.assertEqual(ok_count, 64, "All 64 nominal instruments should read cleanly via CV")

                # Verify robot returned to dock [-12.0, -8.3]
                telem = adapter.get_telemetry()
                self.assertTrue(telem.docked)
            finally:
                db.close()

    def test_pause_resume_cancel_and_estop_separation(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            db = DataService(root / "test.db", root / "media")
            try:
                seed_database_if_empty(db, include_historical_runs=False)
                adapter = MockGo2Adapter(time_scale=0.04, cruise_speed_mps=3.0)
                mm = MissionManager(db, adapter, PersistentOutbox(root / "outbox.jsonl"))

                mission = mm.create_mission(scenario="full_normal", seed=101, auto_start=True)
                mid = mission["id"]

                # Wait until running
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    _, st, _ = mm.get_active_state()
                    if st == MissionState.RUNNING.value:
                        break
                    time.sleep(0.02)

                # Pause -> teleop allowed -> Resume
                mm.pause_mission(mid, actor="operator")
                self.assertEqual(mm.get_active_state()[1], MissionState.PAUSED.value)
                tp = mm.teleop(0.2, 0.0, 0.1, 0.2, actor="operator")
                self.assertTrue(tp["ok"])
                mm.resume_mission(mid, actor="operator")
                self.assertEqual(mm.get_active_state()[1], MissionState.RUNNING.value)

                # Safe-stop latches E-STOP -> intervention_required, blocks teleop & resume
                mm.safe_stop(mid, actor="operator")
                self.assertEqual(mm.get_active_state()[1], MissionState.INTERVENTION_REQUIRED.value)
                self.assertTrue(adapter.get_telemetry().estop_active)
                tp_blocked = mm.teleop(0.3, 0.0, 0.0, 0.2, actor="operator")
                self.assertFalse(tp_blocked["ok"])
                with self.assertRaises(RuntimeError):
                    mm.resolve_intervention(mid, action="resume", actor="operator")

                # Clear E-STOP -> cancel cleanly (terminal)
                mm.clear_estop(actor="operator")
                self.assertFalse(adapter.get_telemetry().estop_active)
                mm.cancel_mission(mid, actor="operator")
                self.assertTrue(mm.wait_for_idle(timeout_s=5.0))
                self.assertEqual(db.get_mission(mid)["status"], MissionState.CANCELLED.value)
            finally:
                db.close()


if __name__ == "__main__":
    unittest.main()
