"""Single DataService layer backed by SQLite 3 (WAL mode) + file media storage.

Implements ALL 13 tables from docs/contracts/API_AND_DB_SCHEMA.md:
users, maps, routes, stations, instruments, waypoints, threshold_configs,
system_settings, missions, mission_attempts, images, measurements, events.
"""
from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
import threading
from typing import Any, Callable
import uuid

from backend.models import DEFAULT_SYSTEM_SETTINGS, DEFAULT_THRESHOLDS


def utc_now_iso() -> str:
    """Return ISO-8601 UTC timestamp with millisecond precision."""
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class DatabaseWriteError(RuntimeError):
    """Raised on simulated or real SQLite write failures (TZ §12)."""


SCHEMA_SQL = """
CREATE TABLE IF NOT EXISTS users (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    username TEXT NOT NULL UNIQUE,
    display_name TEXT NOT NULL,
    role TEXT NOT NULL CHECK(role IN ('operator', 'admin')),
    is_active INTEGER NOT NULL DEFAULT 0,
    created_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS maps (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    site_id TEXT NOT NULL,
    name TEXT NOT NULL,
    yaml_path TEXT,
    pgm_path TEXT,
    resolution_m REAL NOT NULL DEFAULT 0.05,
    origin_x REAL NOT NULL DEFAULT -17.0,
    origin_y REAL NOT NULL DEFAULT -11.0,
    width_px INTEGER NOT NULL DEFAULT 680,
    height_px INTEGER NOT NULL DEFAULT 440,
    is_active INTEGER NOT NULL DEFAULT 1,
    created_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS routes (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    map_id INTEGER NOT NULL REFERENCES maps(id),
    name TEXT NOT NULL,
    description TEXT,
    is_default INTEGER NOT NULL DEFAULT 0,
    created_by TEXT NOT NULL,
    created_at TEXT NOT NULL,
    updated_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS stations (
    id TEXT PRIMARY KEY,
    site_id TEXT NOT NULL,
    zone TEXT NOT NULL,
    zone_label TEXT NOT NULL,
    mount TEXT,
    tag_id INTEGER NOT NULL UNIQUE,
    face_x REAL NOT NULL,
    face_y REAL NOT NULL,
    face_z REAL NOT NULL,
    stop_x REAL NOT NULL,
    stop_y REAL NOT NULL,
    stop_yaw_deg REAL NOT NULL,
    approach_x REAL NOT NULL,
    approach_y REAL NOT NULL
);

CREATE TABLE IF NOT EXISTS instruments (
    id TEXT PRIMARY KEY,
    station_id TEXT NOT NULL REFERENCES stations(id),
    kind TEXT NOT NULL,
    display_kind TEXT NOT NULL,
    unit TEXT NOT NULL,
    required INTEGER NOT NULL DEFAULT 1,
    scale_min REAL,
    scale_max REAL,
    nominal_u_m REAL,
    nominal_v_m REAL
);

CREATE TABLE IF NOT EXISTS waypoints (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    route_id INTEGER NOT NULL REFERENCES routes(id) ON DELETE CASCADE,
    station_id TEXT NOT NULL REFERENCES stations(id),
    order_index INTEGER NOT NULL,
    x REAL NOT NULL,
    y REAL NOT NULL,
    yaw_deg REAL NOT NULL,
    camera_pitch_deg REAL NOT NULL DEFAULT 0.0,
    camera_yaw_deg REAL NOT NULL DEFAULT 0.0,
    expected_instruments_json TEXT NOT NULL,
    max_retries INTEGER NOT NULL DEFAULT 2,
    settle_time_s REAL NOT NULL DEFAULT 0.6,
    enabled INTEGER NOT NULL DEFAULT 1
);

CREATE TABLE IF NOT EXISTS threshold_configs (
    instrument_type TEXT PRIMARY KEY,
    unit TEXT NOT NULL,
    norm_min REAL NOT NULL,
    norm_max REAL NOT NULL,
    warn_min REAL,
    warn_max REAL,
    alarm_low REAL,
    alarm_high REAL,
    updated_at TEXT NOT NULL,
    updated_by TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS system_settings (
    key TEXT PRIMARY KEY,
    value_json TEXT NOT NULL,
    updated_at TEXT NOT NULL,
    updated_by TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS missions (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    route_id INTEGER NOT NULL REFERENCES routes(id),
    name TEXT NOT NULL,
    status TEXT NOT NULL,
    adapter_mode TEXT NOT NULL DEFAULT 'mock',
    scenario_name TEXT NOT NULL DEFAULT 'full_normal',
    seed INTEGER NOT NULL DEFAULT 101,
    started_by TEXT NOT NULL,
    created_at TEXT NOT NULL,
    started_at TEXT,
    finished_at TEXT,
    current_waypoint_index INTEGER NOT NULL DEFAULT 0,
    completed_stations TEXT NOT NULL DEFAULT '[]',
    skipped_stations TEXT NOT NULL DEFAULT '[]',
    unreachable_stations TEXT NOT NULL DEFAULT '[]',
    summary_json TEXT NOT NULL DEFAULT '{}'
);

CREATE TABLE IF NOT EXISTS mission_attempts (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    mission_id INTEGER NOT NULL REFERENCES missions(id),
    station_id TEXT NOT NULL REFERENCES stations(id),
    waypoint_id INTEGER,
    attempt_no INTEGER NOT NULL DEFAULT 1,
    status TEXT NOT NULL,
    robot_x REAL,
    robot_y REAL,
    robot_yaw_deg REAL,
    started_at TEXT NOT NULL,
    finished_at TEXT,
    error_code TEXT,
    error_message TEXT
);

CREATE TABLE IF NOT EXISTS images (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    mission_id INTEGER NOT NULL REFERENCES missions(id),
    station_id TEXT NOT NULL REFERENCES stations(id),
    attempt_no INTEGER NOT NULL DEFAULT 1,
    raw_path TEXT NOT NULL,
    annotated_path TEXT,
    width INTEGER NOT NULL,
    height INTEGER NOT NULL,
    source TEXT NOT NULL,
    lighting TEXT NOT NULL DEFAULT 'normal',
    captured_at TEXT NOT NULL
);

CREATE TABLE IF NOT EXISTS measurements (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    client_event_id TEXT NOT NULL UNIQUE,
    mission_id INTEGER NOT NULL REFERENCES missions(id),
    route_id INTEGER NOT NULL REFERENCES routes(id),
    waypoint_id INTEGER,
    station_id TEXT NOT NULL REFERENCES stations(id),
    instrument_id TEXT NOT NULL REFERENCES instruments(id),
    instrument_type TEXT NOT NULL,
    recognized_value REAL,
    truth_value REAL,
    unit TEXT NOT NULL,
    measured_at TEXT NOT NULL,
    robot_x REAL,
    robot_y REAL,
    robot_yaw_deg REAL,
    confidence REAL NOT NULL DEFAULT 0.0,
    abs_error REAL,
    read_status TEXT NOT NULL,
    threshold_status TEXT NOT NULL,
    bbox_json TEXT,
    image_id INTEGER REFERENCES images(id),
    raw_image_url TEXT,
    annotated_image_url TEXT,
    attempt_no INTEGER NOT NULL DEFAULT 1,
    error_text TEXT,
    operator_review_status TEXT NOT NULL DEFAULT 'pending'
        CHECK(operator_review_status IN ('pending', 'confirmed', 'flagged')),
    operator_note TEXT,
    reviewed_by TEXT,
    reviewed_at TEXT
);

CREATE TABLE IF NOT EXISTS events (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    client_event_id TEXT NOT NULL UNIQUE,
    mission_id INTEGER,
    station_id TEXT,
    category TEXT NOT NULL,
    severity TEXT NOT NULL,
    code TEXT NOT NULL,
    message TEXT NOT NULL,
    payload_json TEXT NOT NULL DEFAULT '{}',
    actor TEXT NOT NULL DEFAULT 'system',
    created_at TEXT NOT NULL
);

CREATE INDEX IF NOT EXISTS idx_measurements_mission ON measurements(mission_id);
CREATE INDEX IF NOT EXISTS idx_measurements_instrument ON measurements(instrument_id, measured_at);
CREATE INDEX IF NOT EXISTS idx_measurements_station ON measurements(station_id);
CREATE INDEX IF NOT EXISTS idx_events_mission ON events(mission_id, created_at);
CREATE INDEX IF NOT EXISTS idx_attempts_mission ON mission_attempts(mission_id);
CREATE INDEX IF NOT EXISTS idx_waypoints_route ON waypoints(route_id, order_index);
"""


class DataService:
    """Thread-safe single persistence service for Go2 Inspection (SQLite WAL + media)."""

    def __init__(
        self,
        db_path: str | Path = "data/inspection.db",
        media_dir: str | Path = "data/media",
    ) -> None:
        self.db_path = Path(db_path)
        self.media_dir = Path(media_dir)
        self.raw_media_dir = self.media_dir / "raw"
        self.annotated_media_dir = self.media_dir / "annotated"
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.raw_media_dir.mkdir(parents=True, exist_ok=True)
        self.annotated_media_dir.mkdir(parents=True, exist_ok=True)

        self._lock = threading.RLock()
        self._injected_write_failures = 0
        self._event_listeners: list[Callable[[dict[str, Any]], None]] = []

        self._conn = sqlite3.connect(
            str(self.db_path),
            check_same_thread=False,
            timeout=15.0,
        )
        self._conn.row_factory = sqlite3.Row
        with self._lock:
            self._conn.execute("PRAGMA journal_mode=WAL;")
            self._conn.execute("PRAGMA foreign_keys=ON;")
            self._conn.execute("PRAGMA synchronous=NORMAL;")
            self._conn.executescript(SCHEMA_SQL)
            self._conn.commit()

    def close(self) -> None:
        with self._lock:
            try:
                self._conn.close()
            except Exception:
                pass

    def add_event_listener(self, listener: Callable[[dict[str, Any]], None]) -> None:
        self._event_listeners.append(listener)

    def remove_event_listener(self, listener: Callable[[dict[str, Any]], None]) -> None:
        if listener in self._event_listeners:
            self._event_listeners.remove(listener)

    def _notify_event(self, event_dict: dict[str, Any]) -> None:
        for listener in list(self._event_listeners):
            try:
                listener(event_dict)
            except Exception:
                pass

    # --- Fault injection hook (TZ §12: ошибка записи в базу) ---
    def inject_db_write_error(self, fail_count: int) -> None:
        """Cause the next `fail_count` measurement/event writes to raise DatabaseWriteError."""
        with self._lock:
            self._injected_write_failures = max(0, int(fail_count))

    def get_injected_write_failures(self) -> int:
        with self._lock:
            return self._injected_write_failures

    def _check_write_fault(self, operation: str) -> None:
        if self._injected_write_failures > 0:
            self._injected_write_failures -= 1
            raise DatabaseWriteError(
                f"Simulated DB write failure during {operation} "
                f"(remaining={self._injected_write_failures})"
            )

    def health_check(self) -> bool:
        try:
            with self._lock:
                row = self._conn.execute("SELECT 1").fetchone()
                return row is not None and self._injected_write_failures == 0
        except Exception:
            return False

    def is_empty(self) -> bool:
        with self._lock:
            row = self._conn.execute("SELECT COUNT(*) AS c FROM stations").fetchone()
            return int(row["c"]) == 0

    def list_tables(self) -> list[str]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT name FROM sqlite_master WHERE type='table' AND name NOT LIKE 'sqlite_%' ORDER BY name"
            ).fetchall()
            return [r["name"] for r in rows]

    # --- Users ---
    def list_users(self) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute("SELECT * FROM users ORDER BY id ASC").fetchall()
            return [self._row_user(r) for r in rows]

    def get_active_user(self) -> dict[str, Any]:
        with self._lock:
            row = self._conn.execute(
                "SELECT * FROM users WHERE is_active = 1 ORDER BY id ASC LIMIT 1"
            ).fetchone()
            if row is None:
                row = self._conn.execute("SELECT * FROM users ORDER BY id ASC LIMIT 1").fetchone()
            if row is None:
                return {
                    "id": 0,
                    "username": "operator",
                    "display_name": "Оператор смены",
                    "role": "operator",
                    "is_active": True,
                    "created_at": utc_now_iso(),
                }
            return self._row_user(row)

    def create_user(
        self,
        username: str,
        display_name: str,
        role: str = "operator",
        is_active: bool = False,
    ) -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            if is_active:
                self._conn.execute("UPDATE users SET is_active = 0")
            cur = self._conn.execute(
                """
                INSERT INTO users (username, display_name, role, is_active, created_at)
                VALUES (?, ?, ?, ?, ?)
                """,
                (username, display_name, role, 1 if is_active else 0, now),
            )
            self._conn.commit()
            row = self._conn.execute("SELECT * FROM users WHERE id = ?", (cur.lastrowid,)).fetchone()
            return self._row_user(row)

    def switch_active_user(self, username: str) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute(
                "SELECT * FROM users WHERE username = ?", (username,)
            ).fetchone()
            if row is None:
                return None
            self._conn.execute("UPDATE users SET is_active = 0")
            self._conn.execute("UPDATE users SET is_active = 1 WHERE id = ?", (row["id"],))
            self._conn.commit()
            updated = self._conn.execute("SELECT * FROM users WHERE id = ?", (row["id"],)).fetchone()
            user = self._row_user(updated)
        self.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_USER_SWITCH",
            message=f"Активный пользователь переключён на {user['display_name']} ({user['username']}, {user['role']})",
            actor=user["username"],
            payload={"username": user["username"], "role": user["role"]},
            bypass_fault=True,
        )
        return user

    @staticmethod
    def _row_user(row: sqlite3.Row) -> dict[str, Any]:
        return {
            "id": row["id"],
            "username": row["username"],
            "display_name": row["display_name"],
            "role": row["role"],
            "is_active": bool(row["is_active"]),
            "created_at": row["created_at"],
        }

    # --- Maps ---
    def create_map(
        self,
        site_id: str,
        name: str,
        yaml_path: str | None = None,
        pgm_path: str | None = None,
        resolution_m: float = 0.05,
        origin_x: float = -17.0,
        origin_y: float = -11.0,
        width_px: int = 680,
        height_px: int = 440,
        is_active: bool = True,
    ) -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            if is_active:
                self._conn.execute("UPDATE maps SET is_active = 0")
            cur = self._conn.execute(
                """
                INSERT INTO maps (
                    site_id, name, yaml_path, pgm_path, resolution_m,
                    origin_x, origin_y, width_px, height_px, is_active, created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    site_id, name, yaml_path, pgm_path, resolution_m,
                    origin_x, origin_y, width_px, height_px, 1 if is_active else 0, now,
                ),
            )
            self._conn.commit()
            row = self._conn.execute("SELECT * FROM maps WHERE id = ?", (cur.lastrowid,)).fetchone()
            return dict(row)

    def get_active_map(self) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute(
                "SELECT * FROM maps WHERE is_active = 1 ORDER BY id DESC LIMIT 1"
            ).fetchone()
            return dict(row) if row else None

    # --- Stations & Instruments ---
    def upsert_station(self, station: dict[str, Any]) -> None:
        with self._lock:
            self._conn.execute(
                """
                INSERT INTO stations (
                    id, site_id, zone, zone_label, mount, tag_id,
                    face_x, face_y, face_z, stop_x, stop_y, stop_yaw_deg,
                    approach_x, approach_y
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    site_id=excluded.site_id,
                    zone=excluded.zone,
                    zone_label=excluded.zone_label,
                    mount=excluded.mount,
                    tag_id=excluded.tag_id,
                    face_x=excluded.face_x,
                    face_y=excluded.face_y,
                    face_z=excluded.face_z,
                    stop_x=excluded.stop_x,
                    stop_y=excluded.stop_y,
                    stop_yaw_deg=excluded.stop_yaw_deg,
                    approach_x=excluded.approach_x,
                    approach_y=excluded.approach_y
                """,
                (
                    station["id"],
                    station["site_id"],
                    station["zone"],
                    station["zone_label"],
                    station.get("mount", ""),
                    int(station["tag_id"]),
                    float(station["face_x"]),
                    float(station["face_y"]),
                    float(station["face_z"]),
                    float(station["stop_x"]),
                    float(station["stop_y"]),
                    float(station["stop_yaw_deg"]),
                    float(station["approach_x"]),
                    float(station["approach_y"]),
                ),
            )
            self._conn.commit()

    def upsert_instrument(self, inst: dict[str, Any]) -> None:
        with self._lock:
            self._conn.execute(
                """
                INSERT INTO instruments (
                    id, station_id, kind, display_kind, unit, required,
                    scale_min, scale_max, nominal_u_m, nominal_v_m
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    station_id=excluded.station_id,
                    kind=excluded.kind,
                    display_kind=excluded.display_kind,
                    unit=excluded.unit,
                    required=excluded.required,
                    scale_min=excluded.scale_min,
                    scale_max=excluded.scale_max,
                    nominal_u_m=excluded.nominal_u_m,
                    nominal_v_m=excluded.nominal_v_m
                """,
                (
                    inst["id"],
                    inst["station_id"],
                    inst["kind"],
                    inst["display_kind"],
                    inst["unit"],
                    1 if inst.get("required", True) else 0,
                    inst.get("scale_min"),
                    inst.get("scale_max"),
                    inst.get("nominal_u_m"),
                    inst.get("nominal_v_m"),
                ),
            )
            self._conn.commit()

    def list_stations(self, with_instruments: bool = True) -> list[dict[str, Any]]:
        with self._lock:
            station_rows = self._conn.execute(
                "SELECT * FROM stations ORDER BY tag_id ASC"
            ).fetchall()
            latest_by_inst = self._get_latest_measurements_map()
            inst_by_station: dict[str, list[dict[str, Any]]] = {}
            if with_instruments:
                inst_rows = self._conn.execute(
                    "SELECT * FROM instruments ORDER BY required DESC, id ASC"
                ).fetchall()
                for ir in inst_rows:
                    item = self._row_instrument(ir, latest_by_inst.get(ir["id"]))
                    inst_by_station.setdefault(ir["station_id"], []).append(item)

            result: list[dict[str, Any]] = []
            for sr in station_rows:
                st = dict(sr)
                insts = inst_by_station.get(st["id"], [])
                st["instruments"] = insts
                st["latest_status"] = self._aggregate_station_status(insts)
                # Latest photo for station
                latest_img = self._conn.execute(
                    """
                    SELECT raw_image_url, annotated_image_url, measured_at
                    FROM measurements
                    WHERE station_id = ? AND raw_image_url IS NOT NULL
                    ORDER BY id DESC LIMIT 1
                    """,
                    (st["id"],),
                ).fetchone()
                st["latest_raw_image_url"] = latest_img["raw_image_url"] if latest_img else None
                st["latest_annotated_image_url"] = (
                    latest_img["annotated_image_url"] if latest_img else None
                )
                st["last_measured_at"] = latest_img["measured_at"] if latest_img else None
                result.append(st)
            return result

    def get_station(self, station_id: str) -> dict[str, Any] | None:
        with self._lock:
            sr = self._conn.execute("SELECT * FROM stations WHERE id = ?", (station_id,)).fetchone()
            if sr is None:
                return None
            st = dict(sr)
            latest_by_inst = self._get_latest_measurements_map()
            inst_rows = self._conn.execute(
                "SELECT * FROM instruments WHERE station_id = ? ORDER BY required DESC, id ASC",
                (station_id,),
            ).fetchall()
            st["instruments"] = [self._row_instrument(r, latest_by_inst.get(r["id"])) for r in inst_rows]
            st["latest_status"] = self._aggregate_station_status(st["instruments"])
            return st

    def list_instruments(self, required_only: bool = False) -> list[dict[str, Any]]:
        with self._lock:
            sql = """
                SELECT i.*, s.zone, s.zone_label, s.tag_id
                FROM instruments i
                JOIN stations s ON s.id = i.station_id
            """
            if required_only:
                sql += " WHERE i.required = 1"
            sql += " ORDER BY s.tag_id ASC, i.required DESC, i.id ASC"
            rows = self._conn.execute(sql).fetchall()
            latest_by_inst = self._get_latest_measurements_map()
            out = []
            for r in rows:
                item = self._row_instrument(r, latest_by_inst.get(r["id"]))
                item["zone"] = r["zone"]
                item["zone_label"] = r["zone_label"]
                item["tag_id"] = r["tag_id"]
                out.append(item)
            return out

    def get_instrument_history(self, instrument_id: str, limit: int = 100) -> dict[str, Any] | None:
        with self._lock:
            ir = self._conn.execute(
                """
                SELECT i.*, s.zone, s.zone_label, s.tag_id, s.mount
                FROM instruments i
                JOIN stations s ON s.id = i.station_id
                WHERE i.id = ?
                """,
                (instrument_id,),
            ).fetchone()
            if ir is None:
                return None
            rows = self._conn.execute(
                """
                SELECT m.*, ms.name AS mission_name, ms.scenario_name
                FROM measurements m
                LEFT JOIN missions ms ON ms.id = m.mission_id
                WHERE m.instrument_id = ?
                ORDER BY m.measured_at ASC, m.id ASC
                LIMIT ?
                """,
                (instrument_id, int(limit)),
            ).fetchall()
            thresholds = self.get_thresholds()
            history = [self._row_measurement(r, extra_keys=("mission_name", "scenario_name")) for r in rows]
            transitions: list[dict[str, Any]] = []
            prev_status = None
            for h in history:
                st = h["threshold_status"]
                if prev_status is not None and st != prev_status:
                    transitions.append({
                        "measured_at": h["measured_at"],
                        "mission_id": h["mission_id"],
                        "from_status": prev_status,
                        "to_status": st,
                        "value": h["recognized_value"],
                    })
                prev_status = st
            inst = self._row_instrument(ir, history[-1] if history else None)
            inst["zone"] = ir["zone"]
            inst["zone_label"] = ir["zone_label"]
            inst["tag_id"] = ir["tag_id"]
            inst["mount"] = ir["mount"]
            return {
                "instrument": inst,
                "thresholds": thresholds.get(ir["kind"]),
                "history": history,
                "status_transitions": transitions,
            }

    def _get_latest_measurements_map(self) -> dict[str, dict[str, Any]]:
        rows = self._conn.execute(
            """
            SELECT m.*
            FROM measurements m
            INNER JOIN (
                SELECT instrument_id, MAX(id) AS max_id
                FROM measurements
                GROUP BY instrument_id
            ) latest ON latest.max_id = m.id
            """
        ).fetchall()
        return {r["instrument_id"]: self._row_measurement(r) for r in rows}

    @staticmethod
    def _row_instrument(row: sqlite3.Row, latest: dict[str, Any] | None) -> dict[str, Any]:
        return {
            "id": row["id"],
            "station_id": row["station_id"],
            "kind": row["kind"],
            "display_kind": row["display_kind"],
            "unit": row["unit"],
            "required": bool(row["required"]),
            "scale_min": row["scale_min"],
            "scale_max": row["scale_max"],
            "nominal_u_m": row["nominal_u_m"],
            "nominal_v_m": row["nominal_v_m"],
            "latest_measurement": latest,
        }

    @staticmethod
    def _aggregate_station_status(instruments: list[dict[str, Any]]) -> str:
        statuses = []
        for inst in instruments:
            if not inst.get("required", True):
                continue
            lm = inst.get("latest_measurement")
            if lm:
                statuses.append(lm.get("threshold_status", "unreadable"))
        if not statuses:
            return "unknown"
        if "alarm" in statuses:
            return "alarm"
        if "warning" in statuses:
            return "warning"
        if "unreadable" in statuses:
            return "unreadable"
        return "normal"

    # --- Routes & Waypoints ---
    def create_route(
        self,
        map_id: int,
        name: str,
        description: str = "",
        is_default: bool = True,
        created_by: str = "system",
        waypoints: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            if is_default:
                self._conn.execute("UPDATE routes SET is_default = 0")
            cur = self._conn.execute(
                """
                INSERT INTO routes (map_id, name, description, is_default, created_by, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (map_id, name, description, 1 if is_default else 0, created_by, now, now),
            )
            route_id = int(cur.lastrowid)
            if waypoints:
                self._replace_waypoints_unlocked(route_id, waypoints)
            self._conn.commit()
        return self.get_route(route_id)  # type: ignore[return-value]

    def list_routes(self) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute("SELECT * FROM routes ORDER BY is_default DESC, id ASC").fetchall()
            return [self._attach_waypoints(dict(r)) for r in rows]

    def get_route(self, route_id: int) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute("SELECT * FROM routes WHERE id = ?", (route_id,)).fetchone()
            if row is None:
                return None
            return self._attach_waypoints(dict(row))

    def get_default_route(self) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute(
                "SELECT * FROM routes ORDER BY is_default DESC, id ASC LIMIT 1"
            ).fetchone()
            return self._attach_waypoints(dict(row)) if row else None

    def update_route_waypoints(
        self,
        route_id: int,
        waypoints: list[dict[str, Any]],
        actor: str = "operator",
    ) -> dict[str, Any] | None:
        now = utc_now_iso()
        with self._lock:
            row = self._conn.execute("SELECT id FROM routes WHERE id = ?", (route_id,)).fetchone()
            if row is None:
                return None
            self._replace_waypoints_unlocked(route_id, waypoints)
            self._conn.execute("UPDATE routes SET updated_at = ? WHERE id = ?", (now, route_id))
            self._conn.commit()
        route = self.get_route(route_id)
        self.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_ROUTE_UPDATED",
            message=f"Обновлён маршрут #{route_id} ({len(waypoints)} контрольных точек)",
            actor=actor,
            payload={"route_id": route_id, "waypoint_count": len(waypoints)},
            bypass_fault=True,
        )
        return route

    def _replace_waypoints_unlocked(self, route_id: int, waypoints: list[dict[str, Any]]) -> None:
        self._conn.execute("DELETE FROM waypoints WHERE route_id = ?", (route_id,))
        for idx, wp in enumerate(waypoints):
            exp = wp.get("expected_instruments")
            if exp is None:
                exp = json.loads(wp.get("expected_instruments_json", "[]"))
            self._conn.execute(
                """
                INSERT INTO waypoints (
                    route_id, station_id, order_index, x, y, yaw_deg,
                    camera_pitch_deg, camera_yaw_deg, expected_instruments_json,
                    max_retries, settle_time_s, enabled
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    route_id,
                    wp["station_id"],
                    int(wp.get("order_index", idx)),
                    float(wp["x"]),
                    float(wp["y"]),
                    float(wp.get("yaw_deg", 0.0)),
                    float(wp.get("camera_pitch_deg", 0.0)),
                    float(wp.get("camera_yaw_deg", 0.0)),
                    json.dumps(exp, ensure_ascii=False),
                    int(wp.get("max_retries", 2)),
                    float(wp.get("settle_time_s", 0.6)),
                    1 if wp.get("enabled", True) else 0,
                ),
            )

    def _attach_waypoints(self, route: dict[str, Any]) -> dict[str, Any]:
        route["is_default"] = bool(route["is_default"])
        rows = self._conn.execute(
            """
            SELECT w.*, s.zone, s.zone_label, s.tag_id
            FROM waypoints w
            JOIN stations s ON s.id = w.station_id
            WHERE w.route_id = ?
            ORDER BY w.order_index ASC, w.id ASC
            """,
            (route["id"],),
        ).fetchall()
        wps = []
        for r in rows:
            wps.append({
                "id": r["id"],
                "route_id": r["route_id"],
                "station_id": r["station_id"],
                "zone": r["zone"],
                "zone_label": r["zone_label"],
                "tag_id": r["tag_id"],
                "order_index": r["order_index"],
                "x": r["x"],
                "y": r["y"],
                "yaw_deg": r["yaw_deg"],
                "camera_pitch_deg": r["camera_pitch_deg"],
                "camera_yaw_deg": r["camera_yaw_deg"],
                "expected_instruments": json.loads(r["expected_instruments_json"]),
                "max_retries": r["max_retries"],
                "settle_time_s": r["settle_time_s"],
                "enabled": bool(r["enabled"]),
            })
        route["waypoints"] = wps
        return route

    # --- Thresholds ---
    def ensure_default_thresholds(self, actor: str = "system") -> None:
        now = utc_now_iso()
        with self._lock:
            for inst_type, cfg in DEFAULT_THRESHOLDS.items():
                self._conn.execute(
                    """
                    INSERT OR IGNORE INTO threshold_configs (
                        instrument_type, unit, norm_min, norm_max,
                        warn_min, warn_max, alarm_low, alarm_high,
                        updated_at, updated_by
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        inst_type,
                        cfg["unit"],
                        cfg["norm_min"],
                        cfg["norm_max"],
                        cfg["warn_min"],
                        cfg["warn_max"],
                        cfg["alarm_low"],
                        cfg["alarm_high"],
                        now,
                        actor,
                    ),
                )
            self._conn.commit()

    def get_thresholds(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute("SELECT * FROM threshold_configs ORDER BY instrument_type").fetchall()
            if not rows:
                return {k: dict(v) for k, v in DEFAULT_THRESHOLDS.items()}
            return {r["instrument_type"]: dict(r) for r in rows}

    def update_threshold(
        self,
        instrument_type: str,
        data: dict[str, Any],
        actor: str = "operator",
    ) -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            existing = self._conn.execute(
                "SELECT * FROM threshold_configs WHERE instrument_type = ?",
                (instrument_type,),
            ).fetchone()
            unit = data.get("unit") or (existing["unit"] if existing else DEFAULT_THRESHOLDS.get(instrument_type, {}).get("unit", ""))
            self._conn.execute(
                """
                INSERT INTO threshold_configs (
                    instrument_type, unit, norm_min, norm_max,
                    warn_min, warn_max, alarm_low, alarm_high,
                    updated_at, updated_by
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(instrument_type) DO UPDATE SET
                    unit=excluded.unit,
                    norm_min=excluded.norm_min,
                    norm_max=excluded.norm_max,
                    warn_min=excluded.warn_min,
                    warn_max=excluded.warn_max,
                    alarm_low=excluded.alarm_low,
                    alarm_high=excluded.alarm_high,
                    updated_at=excluded.updated_at,
                    updated_by=excluded.updated_by
                """,
                (
                    instrument_type,
                    unit,
                    float(data["norm_min"]),
                    float(data["norm_max"]),
                    float(data["warn_min"]) if data.get("warn_min") is not None else None,
                    float(data["warn_max"]) if data.get("warn_max") is not None else None,
                    float(data["alarm_low"]) if data.get("alarm_low") is not None else None,
                    float(data["alarm_high"]) if data.get("alarm_high") is not None else None,
                    now,
                    actor,
                ),
            )
            self._conn.commit()
            row = self._conn.execute(
                "SELECT * FROM threshold_configs WHERE instrument_type = ?",
                (instrument_type,),
            ).fetchone()
            out = dict(row)
        self.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_THRESHOLD_UPDATED",
            message=f"Обновлены пороги для {instrument_type}: норма [{out['norm_min']}, {out['norm_max']}] {out['unit']}",
            actor=actor,
            payload=out,
            bypass_fault=True,
        )
        return out

    # --- System Settings ---
    def ensure_default_settings(self, actor: str = "system") -> None:
        now = utc_now_iso()
        with self._lock:
            for k, v in DEFAULT_SYSTEM_SETTINGS.items():
                self._conn.execute(
                    """
                    INSERT OR IGNORE INTO system_settings (key, value_json, updated_at, updated_by)
                    VALUES (?, ?, ?, ?)
                    """,
                    (k, json.dumps(v, ensure_ascii=False), now, actor),
                )
            self._conn.commit()

    def get_settings(self) -> dict[str, Any]:
        with self._lock:
            rows = self._conn.execute("SELECT key, value_json FROM system_settings").fetchall()
            out = dict(DEFAULT_SYSTEM_SETTINGS)
            for r in rows:
                try:
                    out[r["key"]] = json.loads(r["value_json"])
                except Exception:
                    out[r["key"]] = r["value_json"]
            return out

    def update_settings(self, updates: dict[str, Any], actor: str = "operator") -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            for k, v in updates.items():
                self._conn.execute(
                    """
                    INSERT INTO system_settings (key, value_json, updated_at, updated_by)
                    VALUES (?, ?, ?, ?)
                    ON CONFLICT(key) DO UPDATE SET
                        value_json=excluded.value_json,
                        updated_at=excluded.updated_at,
                        updated_by=excluded.updated_by
                    """,
                    (k, json.dumps(v, ensure_ascii=False), now, actor),
                )
            self._conn.commit()
        merged = self.get_settings()
        self.record_event(
            category="operator",
            severity="info",
            code="OPERATOR_SETTINGS_UPDATED",
            message=f"Изменены системные настройки: {', '.join(sorted(updates.keys()))}",
            actor=actor,
            payload={"updated_keys": sorted(updates.keys())},
            bypass_fault=True,
        )
        return merged

    # --- Missions ---
    def create_mission(
        self,
        route_id: int,
        name: str,
        status: str = "created",
        adapter_mode: str = "mock",
        scenario_name: str = "full_normal",
        seed: int = 101,
        started_by: str = "operator",
        created_at: str | None = None,
        started_at: str | None = None,
        finished_at: str | None = None,
    ) -> dict[str, Any]:
        now = created_at or utc_now_iso()
        with self._lock:
            cur = self._conn.execute(
                """
                INSERT INTO missions (
                    route_id, name, status, adapter_mode, scenario_name, seed,
                    started_by, created_at, started_at, finished_at,
                    current_waypoint_index, completed_stations, skipped_stations,
                    unreachable_stations, summary_json
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, 0, '[]', '[]', '[]', '{}')
                """,
                (
                    route_id, name, status, adapter_mode, scenario_name, int(seed),
                    started_by, now, started_at, finished_at,
                ),
            )
            self._conn.commit()
            mission_id = int(cur.lastrowid)
        return self.get_mission(mission_id)  # type: ignore[return-value]

    def update_mission(
        self,
        mission_id: int,
        *,
        status: str | None = None,
        started_at: str | None = None,
        finished_at: str | None = None,
        current_waypoint_index: int | None = None,
        completed_stations: list[str] | None = None,
        skipped_stations: list[str] | None = None,
        unreachable_stations: list[str] | None = None,
        summary: dict[str, Any] | None = None,
    ) -> dict[str, Any] | None:
        fields: list[str] = []
        values: list[Any] = []
        if status is not None:
            fields.append("status = ?")
            values.append(status)
        if started_at is not None:
            fields.append("started_at = ?")
            values.append(started_at)
        if finished_at is not None:
            fields.append("finished_at = ?")
            values.append(finished_at)
        if current_waypoint_index is not None:
            fields.append("current_waypoint_index = ?")
            values.append(int(current_waypoint_index))
        if completed_stations is not None:
            fields.append("completed_stations = ?")
            values.append(json.dumps(completed_stations, ensure_ascii=False))
        if skipped_stations is not None:
            fields.append("skipped_stations = ?")
            values.append(json.dumps(skipped_stations, ensure_ascii=False))
        if unreachable_stations is not None:
            fields.append("unreachable_stations = ?")
            values.append(json.dumps(unreachable_stations, ensure_ascii=False))
        if summary is not None:
            fields.append("summary_json = ?")
            values.append(json.dumps(summary, ensure_ascii=False))
        if not fields:
            return self.get_mission(mission_id)
        values.append(mission_id)
        with self._lock:
            self._conn.execute(
                f"UPDATE missions SET {', '.join(fields)} WHERE id = ?",
                values,
            )
            self._conn.commit()
        return self.get_mission(mission_id)

    def list_missions(self, limit: int = 100) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT * FROM missions ORDER BY id DESC LIMIT ?", (int(limit),)
            ).fetchall()
            return [self._row_mission(r) for r in rows]

    def get_mission(self, mission_id: int, include_attempts: bool = False) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute("SELECT * FROM missions WHERE id = ?", (mission_id,)).fetchone()
            if row is None:
                return None
            m = self._row_mission(row)
            if include_attempts:
                att_rows = self._conn.execute(
                    "SELECT * FROM mission_attempts WHERE mission_id = ? ORDER BY id ASC",
                    (mission_id,),
                ).fetchall()
                m["attempts"] = [dict(ar) for ar in att_rows]
            return m

    @staticmethod
    def _row_mission(row: sqlite3.Row) -> dict[str, Any]:
        return {
            "id": row["id"],
            "route_id": row["route_id"],
            "name": row["name"],
            "status": row["status"],
            "adapter_mode": row["adapter_mode"],
            "scenario_name": row["scenario_name"],
            "seed": row["seed"],
            "started_by": row["started_by"],
            "created_at": row["created_at"],
            "started_at": row["started_at"],
            "finished_at": row["finished_at"],
            "current_waypoint_index": row["current_waypoint_index"],
            "completed_stations": json.loads(row["completed_stations"] or "[]"),
            "skipped_stations": json.loads(row["skipped_stations"] or "[]"),
            "unreachable_stations": json.loads(row["unreachable_stations"] or "[]"),
            "summary": json.loads(row["summary_json"] or "{}"),
        }

    # --- Mission Attempts ---
    def record_attempt(
        self,
        mission_id: int,
        station_id: str,
        *,
        waypoint_id: int | None = None,
        attempt_no: int = 1,
        status: str = "ok",
        robot_x: float | None = None,
        robot_y: float | None = None,
        robot_yaw_deg: float | None = None,
        started_at: str | None = None,
        finished_at: str | None = None,
        error_code: str | None = None,
        error_message: str | None = None,
    ) -> dict[str, Any]:
        now = utc_now_iso()
        with self._lock:
            cur = self._conn.execute(
                """
                INSERT INTO mission_attempts (
                    mission_id, station_id, waypoint_id, attempt_no, status,
                    robot_x, robot_y, robot_yaw_deg, started_at, finished_at,
                    error_code, error_message
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    mission_id, station_id, waypoint_id, int(attempt_no), status,
                    robot_x, robot_y, robot_yaw_deg,
                    started_at or now, finished_at or now,
                    error_code, error_message,
                ),
            )
            self._conn.commit()
            row = self._conn.execute(
                "SELECT * FROM mission_attempts WHERE id = ?", (cur.lastrowid,)
            ).fetchone()
            return dict(row)

    # --- Images ---
    def record_image(
        self,
        mission_id: int,
        station_id: str,
        *,
        attempt_no: int = 1,
        raw_path: str,
        annotated_path: str | None = None,
        width: int = 1280,
        height: int = 720,
        source: str = "mock_sim",
        lighting: str = "normal",
        captured_at: str | None = None,
    ) -> dict[str, Any]:
        ts = captured_at or utc_now_iso()
        with self._lock:
            cur = self._conn.execute(
                """
                INSERT INTO images (
                    mission_id, station_id, attempt_no, raw_path, annotated_path,
                    width, height, source, lighting, captured_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    mission_id, station_id, int(attempt_no), raw_path, annotated_path,
                    int(width), int(height), source, lighting, ts,
                ),
            )
            self._conn.commit()
            row = self._conn.execute("SELECT * FROM images WHERE id = ?", (cur.lastrowid,)).fetchone()
            return dict(row)

    # --- Measurements (Idempotent on client_event_id + DB write fault hook) ---
    def record_measurement(
        self,
        payload: dict[str, Any],
        *,
        bypass_fault: bool = False,
    ) -> dict[str, Any]:
        client_event_id = payload.get("client_event_id") or f"meas-{uuid.uuid4().hex}"
        with self._lock:
            if not bypass_fault:
                self._check_write_fault("record_measurement")
            existing = self._conn.execute(
                "SELECT * FROM measurements WHERE client_event_id = ?",
                (client_event_id,),
            ).fetchone()
            if existing is not None:
                return self._row_measurement(existing)

            bbox = payload.get("bbox")
            bbox_json = (
                payload.get("bbox_json")
                if payload.get("bbox_json") is not None
                else (json.dumps(bbox) if bbox is not None else None)
            )
            rec_val = payload.get("recognized_value")
            truth_val = payload.get("truth_value")
            abs_err = payload.get("abs_error")
            if abs_err is None and rec_val is not None and truth_val is not None:
                abs_err = round(abs(float(rec_val) - float(truth_val)), 4)

            cur = self._conn.execute(
                """
                INSERT INTO measurements (
                    client_event_id, mission_id, route_id, waypoint_id, station_id,
                    instrument_id, instrument_type, recognized_value, truth_value,
                    unit, measured_at, robot_x, robot_y, robot_yaw_deg,
                    confidence, abs_error, read_status, threshold_status,
                    bbox_json, image_id, raw_image_url, annotated_image_url,
                    attempt_no, error_text, operator_review_status, operator_note,
                    reviewed_by, reviewed_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    client_event_id,
                    int(payload["mission_id"]),
                    int(payload["route_id"]),
                    payload.get("waypoint_id"),
                    payload["station_id"],
                    payload["instrument_id"],
                    payload["instrument_type"],
                    float(rec_val) if rec_val is not None else None,
                    float(truth_val) if truth_val is not None else None,
                    payload["unit"],
                    payload.get("measured_at") or utc_now_iso(),
                    payload.get("robot_x"),
                    payload.get("robot_y"),
                    payload.get("robot_yaw_deg"),
                    float(payload.get("confidence", 0.0)),
                    float(abs_err) if abs_err is not None else None,
                    payload["read_status"],
                    payload["threshold_status"],
                    bbox_json,
                    payload.get("image_id"),
                    payload.get("raw_image_url"),
                    payload.get("annotated_image_url"),
                    int(payload.get("attempt_no", 1)),
                    payload.get("error_text"),
                    payload.get("operator_review_status", "pending"),
                    payload.get("operator_note"),
                    payload.get("reviewed_by"),
                    payload.get("reviewed_at"),
                ),
            )
            self._conn.commit()
            row = self._conn.execute(
                "SELECT * FROM measurements WHERE id = ?", (cur.lastrowid,)
            ).fetchone()
            return self._row_measurement(row)

    def list_measurements(
        self,
        *,
        mission_id: int | None = None,
        zone: str | None = None,
        station_id: str | None = None,
        instrument_type: str | None = None,
        threshold_status: str | None = None,
        read_status: str | None = None,
        review_status: str | None = None,
        limit: int = 500,
    ) -> list[dict[str, Any]]:
        clauses: list[str] = []
        params: list[Any] = []
        if mission_id is not None:
            clauses.append("m.mission_id = ?")
            params.append(int(mission_id))
        if zone:
            clauses.append("s.zone = ?")
            params.append(zone)
        if station_id:
            clauses.append("m.station_id = ?")
            params.append(station_id)
        if instrument_type:
            clauses.append("m.instrument_type = ?")
            params.append(instrument_type)
        if threshold_status:
            clauses.append("m.threshold_status = ?")
            params.append(threshold_status)
        if read_status:
            clauses.append("m.read_status = ?")
            params.append(read_status)
        if review_status:
            clauses.append("m.operator_review_status = ?")
            params.append(review_status)

        where_sql = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        sql = f"""
            SELECT m.*, s.zone, s.zone_label, s.tag_id
            FROM measurements m
            JOIN stations s ON s.id = m.station_id
            {where_sql}
            ORDER BY m.id DESC
            LIMIT ?
        """
        params.append(int(limit))
        with self._lock:
            rows = self._conn.execute(sql, params).fetchall()
            return [self._row_measurement(r, extra_keys=("zone", "zone_label", "tag_id")) for r in rows]

    def review_measurement(
        self,
        measurement_id: int,
        *,
        status: str,
        note: str | None = None,
        actor: str = "operator",
    ) -> dict[str, Any] | None:
        now = utc_now_iso()
        with self._lock:
            existing = self._conn.execute(
                "SELECT * FROM measurements WHERE id = ?", (measurement_id,)
            ).fetchone()
            if existing is None:
                return None
            self._conn.execute(
                """
                UPDATE measurements
                SET operator_review_status = ?, operator_note = ?, reviewed_by = ?, reviewed_at = ?
                WHERE id = ?
                """,
                (status, note, actor, now, measurement_id),
            )
            self._conn.commit()
            row = self._conn.execute(
                "SELECT * FROM measurements WHERE id = ?", (measurement_id,)
            ).fetchone()
            updated = self._row_measurement(row)
        self.record_event(
            mission_id=updated["mission_id"],
            station_id=updated["station_id"],
            category="operator",
            severity="info",
            code="OPERATOR_MEASUREMENT_REVIEW",
            message=f"Проверка измерения #{measurement_id} ({updated['instrument_id']}): {status}",
            actor=actor,
            payload={"measurement_id": measurement_id, "status": status, "note": note},
            bypass_fault=True,
        )
        return updated

    @staticmethod
    def _row_measurement(row: sqlite3.Row, extra_keys: tuple[str, ...] = ()) -> dict[str, Any]:
        bbox_raw = row["bbox_json"]
        try:
            bbox = json.loads(bbox_raw) if bbox_raw else None
        except Exception:
            bbox = None
        out: dict[str, Any] = {
            "id": row["id"],
            "client_event_id": row["client_event_id"],
            "mission_id": row["mission_id"],
            "route_id": row["route_id"],
            "waypoint_id": row["waypoint_id"],
            "station_id": row["station_id"],
            "instrument_id": row["instrument_id"],
            "instrument_type": row["instrument_type"],
            "recognized_value": row["recognized_value"],
            "truth_value": row["truth_value"],
            "unit": row["unit"],
            "measured_at": row["measured_at"],
            "robot_x": row["robot_x"],
            "robot_y": row["robot_y"],
            "robot_yaw_deg": row["robot_yaw_deg"],
            "confidence": row["confidence"],
            "abs_error": row["abs_error"],
            "read_status": row["read_status"],
            "threshold_status": row["threshold_status"],
            "bbox": bbox,
            "bbox_json": bbox_raw,
            "image_id": row["image_id"],
            "raw_image_url": row["raw_image_url"],
            "annotated_image_url": row["annotated_image_url"],
            "attempt_no": row["attempt_no"],
            "error_text": row["error_text"],
            "operator_review_status": row["operator_review_status"],
            "operator_note": row["operator_note"],
            "reviewed_by": row["reviewed_by"],
            "reviewed_at": row["reviewed_at"],
        }
        for k in extra_keys:
            if k in row.keys():
                out[k] = row[k]
        return out

    # --- Events (Idempotent on client_event_id + DB write fault hook) ---
    def record_event(
        self,
        *,
        category: str,
        severity: str,
        code: str,
        message: str,
        mission_id: int | None = None,
        station_id: str | None = None,
        payload: dict[str, Any] | None = None,
        actor: str = "system",
        client_event_id: str | None = None,
        created_at: str | None = None,
        bypass_fault: bool = False,
    ) -> dict[str, Any]:
        cid = client_event_id or f"evt-{uuid.uuid4().hex}"
        ts = created_at or utc_now_iso()
        is_new = False
        with self._lock:
            if not bypass_fault:
                self._check_write_fault("record_event")
            existing = self._conn.execute(
                "SELECT * FROM events WHERE client_event_id = ?", (cid,)
            ).fetchone()
            if existing is not None:
                return self._row_event(existing)

            cur = self._conn.execute(
                """
                INSERT INTO events (
                    client_event_id, mission_id, station_id, category, severity,
                    code, message, payload_json, actor, created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    cid,
                    mission_id,
                    station_id,
                    category,
                    severity,
                    code,
                    message,
                    json.dumps(payload or {}, ensure_ascii=False),
                    actor,
                    ts,
                ),
            )
            self._conn.commit()
            row = self._conn.execute("SELECT * FROM events WHERE id = ?", (cur.lastrowid,)).fetchone()
            evt = self._row_event(row)
            is_new = True
        if is_new:
            self._notify_event(evt)
        return evt

    def list_events(
        self,
        *,
        mission_id: int | None = None,
        category: str | None = None,
        severity: str | None = None,
        limit: int = 200,
    ) -> list[dict[str, Any]]:
        clauses: list[str] = []
        params: list[Any] = []
        if mission_id is not None:
            clauses.append("mission_id = ?")
            params.append(int(mission_id))
        if category:
            clauses.append("category = ?")
            params.append(category)
        if severity:
            clauses.append("severity = ?")
            params.append(severity)
        where_sql = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        sql = f"SELECT * FROM events {where_sql} ORDER BY id DESC LIMIT ?"
        params.append(int(limit))
        with self._lock:
            rows = self._conn.execute(sql, params).fetchall()
            return [self._row_event(r) for r in rows]

    @staticmethod
    def _row_event(row: sqlite3.Row) -> dict[str, Any]:
        try:
            payload = json.loads(row["payload_json"] or "{}")
        except Exception:
            payload = {}
        return {
            "id": row["id"],
            "client_event_id": row["client_event_id"],
            "mission_id": row["mission_id"],
            "station_id": row["station_id"],
            "category": row["category"],
            "severity": row["severity"],
            "code": row["code"],
            "message": row["message"],
            "payload": payload,
            "payload_json": row["payload_json"],
            "actor": row["actor"],
            "created_at": row["created_at"],
        }

    # --- Helpers for Reports / KPIs ---
    def get_mission_measurements(self, mission_id: int) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                """
                SELECT m.*, s.zone, s.zone_label, s.tag_id
                FROM measurements m
                JOIN stations s ON s.id = m.station_id
                WHERE m.mission_id = ?
                ORDER BY s.tag_id ASC, m.instrument_id ASC, m.id ASC
                """,
                (int(mission_id),),
            ).fetchall()
            return [self._row_measurement(r, extra_keys=("zone", "zone_label", "tag_id")) for r in rows]

    def get_previous_completed_mission(self, mission_id: int) -> dict[str, Any] | None:
        with self._lock:
            row = self._conn.execute(
                """
                SELECT * FROM missions
                WHERE id < ? AND status IN ('completed_success', 'completed_with_warnings')
                ORDER BY id DESC LIMIT 1
                """,
                (int(mission_id),),
            ).fetchone()
            return self._row_mission(row) if row else None

    def get_mission_events(self, mission_id: int) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT * FROM events WHERE mission_id = ? ORDER BY id ASC",
                (int(mission_id),),
            ).fetchall()
            return [self._row_event(r) for r in rows]

    def get_mission_attempts(self, mission_id: int) -> list[dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT * FROM mission_attempts WHERE mission_id = ? ORDER BY id ASC",
                (int(mission_id),),
            ).fetchall()
            return [dict(r) for r in rows]

    def count_measurements(self, mission_id: int | None = None) -> int:
        with self._lock:
            if mission_id is None:
                row = self._conn.execute("SELECT COUNT(*) AS c FROM measurements").fetchone()
            else:
                row = self._conn.execute(
                    "SELECT COUNT(*) AS c FROM measurements WHERE mission_id = ?", (int(mission_id),)
                ).fetchone()
            return int(row["c"])

    def count_events(self, mission_id: int | None = None) -> int:
        with self._lock:
            if mission_id is None:
                row = self._conn.execute("SELECT COUNT(*) AS c FROM events").fetchone()
            else:
                row = self._conn.execute(
                    "SELECT COUNT(*) AS c FROM events WHERE mission_id = ?", (int(mission_id),)
                ).fetchone()
            return int(row["c"])
