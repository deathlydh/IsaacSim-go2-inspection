"""FastAPI application for Go2 Autonomous Industrial Inspection System (Product V3).

Implements ALL REST endpoints, WebSockets (/ws/telemetry, /ws/events),
MJPEG live camera stream, TZ §11 PDF/CSV reports, and frontend SPA serving.
"""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import io
import json
import os
from pathlib import Path
import threading
from typing import Any, Literal

import cv2
from fastapi import Body, FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
import numpy as np
from PIL import Image
from pydantic import BaseModel

from adapters.mock_go2 import DOCK_XY, FACTORY_V2_OBSTACLES, MockGo2Adapter
from backend.camera_stream import CameraStreamManager
from backend.database import DataService
from backend.models import (
    CreateMissionRequest,
    CreateUserRequest,
    DemoTriggerRequest,
    MeasurementReviewRequest,
    ResolveInterventionRequest,
    SwitchUserRequest,
    SystemModeRequest,
    TeleopRequest,
    UpdateThresholdRequest,
    ZONE_LABELS_RU,
)
from backend.reports import (
    build_inspection_report,
    build_mission_report,
    render_inspection_report_csv,
    render_inspection_report_pdf,
    render_mission_report_csv,
    render_mission_report_pdf,
)
from backend.seed import seed_database_if_empty
from backend.system_manager import SystemManager
from mission.demo_scenarios import list_demo_scenarios
from mission.faults import FaultController
from mission.fsm import InvalidTransitionError
from mission.manager import MissionManager
from mission.outbox import PersistentOutbox


REPO_ROOT = Path(__file__).resolve().parent.parent
SITE_JSON_PATH = REPO_ROOT / "sites" / "factory_v2" / "site.json"
FRONTEND_DIST_DIR = REPO_ROOT / "frontend" / "dist"


class Ros2StartRequest(BaseModel):
    mode: Literal["navigation", "mapping"] = "navigation"


class CreateMissionV3Request(BaseModel):
    route_id: int = 1
    name: str | None = None
    scenario: str | None = None
    sim_mode: str | None = None
    seed: int | None = None
    auto_start: bool = True


class IsaacSyncInstrumentsRequest(BaseModel):
    sim_mode: str = "realistic"
    seed: int | None = None
    run_index: int = 0
    readings: dict[str, float] | None = None
    defects: dict[str, str] | None = None


class IsaacWorkerRequest(BaseModel):
    action: Literal["start", "stop"]
    loop: bool = True
    hold_s: float = 10.5
    park: bool = True


class EventBroadcastHub:
    """Thread-safe pub-sub hub bridging synchronous DataService events to async WS /ws/events."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._queues: set[asyncio.Queue[dict[str, Any]]] = set()

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        with self._lock:
            self._loop = loop

    def subscribe(self) -> asyncio.Queue[dict[str, Any]]:
        q: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=256)
        with self._lock:
            self._queues.add(q)
        return q

    def unsubscribe(self, q: asyncio.Queue[dict[str, Any]]) -> None:
        with self._lock:
            self._queues.discard(q)

    def publish_from_thread(self, event: dict[str, Any]) -> None:
        with self._lock:
            loop = self._loop
            queues = list(self._queues)
        if loop is None or not queues or loop.is_closed():
            return

        def _deliver() -> None:
            for q in queues:
                try:
                    q.put_nowait(event)
                except asyncio.QueueFull:
                    try:
                        q.get_nowait()
                        q.put_nowait(event)
                    except Exception:
                        pass

        try:
            loop.call_soon_threadsafe(_deliver)
        except RuntimeError:
            pass


def _load_slam_png_bytes() -> tuple[bytes, dict[str, Any]]:
    """Return PNG bytes and metadata for /api/v1/map/slam.png (real PGM if merged, else architectural grid)."""
    nav2_dir = REPO_ROOT / "sites" / "factory_v2" / "nav2"
    pgm_path = nav2_dir / "factory_v2.pgm"
    yaml_path = nav2_dir / "factory_v2.yaml"
    meta: dict[str, Any] = {
        "resolution_m": 0.05,
        "origin_x": -17.0,
        "origin_y": -11.0,
        "width_px": 680,
        "height_px": 440,
        "source": "architectural_fallback",
    }

    if yaml_path.is_file():
        try:
            for line in yaml_path.read_text(encoding="utf-8").splitlines():
                line = line.strip()
                if line.startswith("resolution:"):
                    meta["resolution_m"] = float(line.split(":", 1)[1].strip())
                elif line.startswith("origin:"):
                    raw = line.split(":", 1)[1].strip().strip("[]")
                    parts = [float(x.strip()) for x in raw.split(",")]
                    if len(parts) >= 2:
                        meta["origin_x"] = parts[0]
                        meta["origin_y"] = parts[1]
        except Exception:
            pass

    if pgm_path.is_file():
        try:
            pil = Image.open(pgm_path).convert("RGBA")
            meta["width_px"], meta["height_px"] = pil.size
            meta["source"] = "slam_toolbox_pgm"
            buf = io.BytesIO()
            pil.save(buf, format="PNG")
            return buf.getvalue(), meta
        except Exception:
            pass

    # Generate crisp Factory V2 occupancy grid PNG (34x22m @ 0.05 m/px = 680x440)
    w, h = 680, 440
    res = 0.05
    ox, oy = -17.0, -11.0
    grid = np.full((h, w), 232, dtype=np.uint8)  # free space
    # Outer walls
    cv2.rectangle(grid, (0, 0), (w - 1, h - 1), 24, 5)
    for obs in FACTORY_V2_OBSTACLES:
        x0, x1, y0, y1 = obs["bounds"]
        px0 = int(np.clip((x0 - ox) / res, 0, w - 1))
        px1 = int(np.clip((x1 - ox) / res, 0, w - 1))
        py0 = int(np.clip(h - (y1 - oy) / res, 0, h - 1))
        py1 = int(np.clip(h - (y0 - oy) / res, 0, h - 1))
        cv2.rectangle(grid, (px0, py0), (px1, py1), 20 if obs["kind"] == "wall" else 55, -1)

    rgba = cv2.cvtColor(grid, cv2.COLOR_GRAY2RGBA)
    buf = io.BytesIO()
    Image.fromarray(rgba).save(buf, format="PNG")
    return buf.getvalue(), meta


def create_app(
    *,
    db_path: str | Path | None = None,
    media_dir: str | Path | None = None,
    outbox_path: str | Path | None = None,
    adapter: MockGo2Adapter | None = None,
    seed_historical: bool = True,
    site_json_path: str | Path = SITE_JSON_PATH,
    frontend_dist_dir: str | Path = FRONTEND_DIST_DIR,
    auto_monitor_interval_s: float = 3.0,
) -> FastAPI:
    """Create a configured FastAPI application instance (isolated paths supported for tests)."""
    data_root = Path(os.environ.get("GO2_DATA_DIR", str(REPO_ROOT / "data")))
    eff_db = Path(db_path) if db_path else data_root / "inspection.db"
    eff_media = Path(media_dir) if media_dir else data_root / "media"
    eff_outbox = Path(outbox_path) if outbox_path else data_root / "outbox.jsonl"
    eff_site = Path(site_json_path)
    eff_dist = Path(frontend_dist_dir)

    state_holder: dict[str, Any] = {}
    event_hub = EventBroadcastHub()

    def _init_services() -> None:
        if state_holder.get("initialized"):
            return
        db = DataService(db_path=eff_db, media_dir=eff_media)
        seed_database_if_empty(db, site_json_path=eff_site, include_historical_runs=seed_historical)
        db.add_event_listener(event_hub.publish_from_thread)

        mock_adapter = adapter or MockGo2Adapter(site_json_path=eff_site)
        outbox = PersistentOutbox(eff_outbox)
        faults = FaultController()
        cam_mgr = CameraStreamManager(lambda: state_holder["mission_manager"].adapter)
        mm = MissionManager(
            data_service=db,
            adapter=mock_adapter,
            outbox=outbox,
            fault_controller=faults,
            on_frame_captured=cam_mgr.update_station_frames,
        )
        sys_mgr = SystemManager(
            db=db,
            mission_manager=mm,
            mock_adapter=mock_adapter,
            auto_monitor_interval_s=auto_monitor_interval_s,
        )
        site_raw = json.loads(eff_site.read_text(encoding="utf-8"))
        slam_bytes, slam_meta = _load_slam_png_bytes()

        state_holder.update({
            "initialized": True,
            "db": db,
            "mock_adapter": mock_adapter,
            "outbox": outbox,
            "faults": faults,
            "camera": cam_mgr,
            "mission_manager": mm,
            "system_manager": sys_mgr,
            "site_raw": site_raw,
            "slam_bytes": slam_bytes,
            "slam_meta": slam_meta,
        })

    @asynccontextmanager
    async def lifespan(app_inst: FastAPI):
        _init_services()
        event_hub.bind_loop(asyncio.get_running_loop())
        app_inst.state.services = state_holder
        yield
        sys_mgr: SystemManager | None = state_holder.get("system_manager")
        if sys_mgr is not None:
            sys_mgr.shutdown()
        mm: MissionManager | None = state_holder.get("mission_manager")
        if mm is not None and mm.is_running() and mm._active_mission_id is not None:
            try:
                mm.cancel_mission(mm._active_mission_id, actor="system")
            except Exception:
                pass
        db: DataService | None = state_holder.get("db")
        if db is not None:
            db.close()

    app = FastAPI(
        title="Go2 EDU Industrial Inspection API",
        version="3.0.0",
        description="Автономная инспекция промышленных объектов на базе Unitree Go2 EDU",
        lifespan=lifespan,
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    def svc() -> dict[str, Any]:
        if not state_holder.get("initialized"):
            _init_services()
        return state_holder

    # -----------------------------------------------------------------------
    # 3.1 System Management (Zero-CLI)
    # -----------------------------------------------------------------------
    @app.get("/api/v1/system/status")
    def get_system_status() -> dict[str, Any]:
        return svc()["system_manager"].get_status()

    @app.post("/api/v1/system/mode")
    def post_system_mode(req: SystemModeRequest) -> dict[str, Any]:
        try:
            return svc()["system_manager"].switch_mode(req.mode, manual=True)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/system/isaac/launch")
    def post_isaac_launch() -> dict[str, Any]:
        return svc()["system_manager"].launch_isaac_sim()

    @app.post("/api/v1/system/isaac/probe")
    def post_isaac_probe() -> dict[str, Any]:
        return svc()["system_manager"].probe_isaac_sim()

    @app.get("/api/v1/system/isaac/status")
    def get_isaac_status() -> dict[str, Any]:
        return svc()["system_manager"].get_isaac_status()

    @app.post("/api/v1/system/isaac/sync-instruments")
    def post_isaac_sync_instruments(
        req: IsaacSyncInstrumentsRequest | None = Body(default=None),
    ) -> dict[str, Any]:
        body = req or IsaacSyncInstrumentsRequest()
        try:
            return svc()["system_manager"].sync_isaac_instruments(
                sim_mode=body.sim_mode,
                seed=body.seed,
                run_index=body.run_index,
                readings=body.readings,
                defects=body.defects,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/system/isaac/worker")
    def post_isaac_worker(req: IsaacWorkerRequest) -> dict[str, Any]:
        try:
            return svc()["system_manager"].control_isaac_worker(
                action=req.action,
                loop=req.loop,
                hold_s=req.hold_s,
                park=req.park,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/system/ros2/start")
    def post_ros2_start(req: Ros2StartRequest | None = Body(default=None)) -> dict[str, Any]:
        mode = req.mode if req is not None else "navigation"
        try:
            return svc()["system_manager"].start_ros2_stack(mode=mode)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/system/ros2/stop")
    def post_ros2_stop() -> dict[str, Any]:
        return svc()["system_manager"].stop_ros2_stack()

    # -----------------------------------------------------------------------
    # 3.2 Map, Stations, Instruments & Routes
    # -----------------------------------------------------------------------
    @app.get("/api/v1/map")
    def get_map() -> dict[str, Any]:
        s = svc()
        site = s["site_raw"]
        wpts = site.get("world_waypoints", {})
        routes_xy: dict[str, list[list[float]]] = {}
        for rname, names in site.get("routes", {}).items():
            routes_xy[rname] = [list(wpts[n]) for n in names if n in wpts]

        zones_out = {}
        for zcode, zcfg in site.get("zones", {}).items():
            zones_out[zcode] = {
                "code": zcode,
                "label": zcfg.get("label", zcode),
                "label_ru": ZONE_LABELS_RU.get(zcode, zcode),
                "bounds": zcfg.get("bounds", []),
            }

        return {
            "site_id": site.get("site_id", "factory_v2"),
            "name": "Цех №2 — Factory V2",
            "bounds_xy_m": site.get("interior_bounds_xy_m", [-17, 17, -11, 11]),
            "width_m": 34.0,
            "height_m": 22.0,
            "dock_xy": list(DOCK_XY),
            "zones": zones_out,
            "obstacles": FACTORY_V2_OBSTACLES,
            "routes": routes_xy,
            "world_waypoints": wpts,
            "stations": s["db"].list_stations(with_instruments=True),
            "slam_available": True,
            "slam_image_url": "/api/v1/map/slam.png",
            "slam_meta": s["slam_meta"],
        }

    @app.get("/api/v1/map/slam.png")
    def get_map_slam_png() -> Response:
        return Response(content=svc()["slam_bytes"], media_type="image/png")

    @app.get("/api/v1/stations")
    def get_stations() -> list[dict[str, Any]]:
        return svc()["db"].list_stations(with_instruments=True)

    @app.get("/api/v1/instruments")
    def get_instruments(required_only: bool = Query(default=False)) -> list[dict[str, Any]]:
        return svc()["db"].list_instruments(required_only=required_only)

    @app.get("/api/v1/instruments/{instrument_id}/history")
    def get_instrument_history(
        instrument_id: str,
        limit: int = Query(default=100, ge=1, le=1000),
    ) -> dict[str, Any]:
        hist = svc()["db"].get_instrument_history(instrument_id, limit=limit)
        if hist is None:
            raise HTTPException(status_code=404, detail=f"Instrument {instrument_id} not found")
        return hist

    @app.get("/api/v1/routes")
    def get_routes() -> list[dict[str, Any]]:
        return svc()["db"].list_routes()

    @app.put("/api/v1/routes/{route_id}/waypoints")
    def put_route_waypoints(route_id: int, payload: Any = Body(...)) -> dict[str, Any]:
        s = svc()
        if isinstance(payload, dict) and "waypoints" in payload:
            wps = payload["waypoints"]
        elif isinstance(payload, list):
            wps = payload
        else:
            raise HTTPException(status_code=422, detail="Expected {'waypoints': [...]} or [...]")
        actor = s["db"].get_active_user()["username"]
        updated = s["db"].update_route_waypoints(route_id, wps, actor=actor)
        if updated is None:
            raise HTTPException(status_code=404, detail=f"Route {route_id} not found")
        return updated

    # -----------------------------------------------------------------------
    # 3.3 Missions & Robot Control
    # -----------------------------------------------------------------------
    @app.get("/api/v1/telemetry")
    def get_telemetry_snapshot() -> dict[str, Any]:
        return svc()["mission_manager"].get_telemetry_payload()

    @app.get("/api/v1/missions")
    def get_missions(limit: int = Query(default=100, ge=1, le=500)) -> list[dict[str, Any]]:
        s = svc()
        mm: MissionManager = s["mission_manager"]
        return [mm.enrich_mission(m) or m for m in s["db"].list_missions(limit=limit)]

    @app.get("/api/v1/missions/{mission_id}")
    def get_mission_detail(mission_id: int) -> dict[str, Any]:
        s = svc()
        m = s["db"].get_mission(mission_id, include_attempts=True)
        if m is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return s["mission_manager"].enrich_mission(m) or m

    @app.post("/api/v1/missions")
    def post_create_mission(req: CreateMissionV3Request | None = Body(default=None)) -> dict[str, Any]:
        body = req or CreateMissionV3Request()
        try:
            return svc()["mission_manager"].create_mission(
                route_id=body.route_id,
                name=body.name,
                scenario=body.scenario,
                sim_mode=body.sim_mode,
                seed=body.seed,
                auto_start=body.auto_start,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/start")
    def post_start_mission(mission_id: int) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].start_mission(mission_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/pause")
    def post_pause_mission(mission_id: int) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].pause_mission(mission_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/resume")
    def post_resume_mission(mission_id: int) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].resume_mission(mission_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/cancel")
    def post_cancel_mission(mission_id: int) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].cancel_mission(mission_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/safe-stop")
    def post_mission_safe_stop(mission_id: int) -> dict[str, Any]:
        return svc()["mission_manager"].safe_stop(mission_id=mission_id)

    @app.post("/api/v1/robot/safe-stop")
    def post_robot_safe_stop() -> dict[str, Any]:
        return svc()["mission_manager"].safe_stop(mission_id=None)

    @app.post("/api/v1/robot/clear-estop")
    def post_clear_estop() -> dict[str, Any]:
        return svc()["mission_manager"].clear_estop()

    @app.post("/api/v1/missions/{mission_id}/return-to-charge")
    def post_return_to_charge(mission_id: int) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].return_to_charge(mission_id)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/missions/{mission_id}/resolve-intervention")
    def post_resolve_intervention(
        mission_id: int,
        req: ResolveInterventionRequest,
    ) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].resolve_intervention(mission_id, action=req.action)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc))
        except (InvalidTransitionError, RuntimeError) as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    @app.post("/api/v1/robot/teleop")
    def post_robot_teleop(req: TeleopRequest) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].teleop(
                vx=req.vx, vy=req.vy, wz=req.wz, duration_s=req.duration_s
            )
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc))

    # -----------------------------------------------------------------------
    # 3.4 Results, Events, Media & Live Camera
    # -----------------------------------------------------------------------
    @app.get("/api/v1/measurements")
    def get_measurements(
        mission_id: int | None = Query(default=None),
        zone: str | None = Query(default=None),
        station_id: str | None = Query(default=None),
        instrument_type: str | None = Query(default=None),
        threshold_status: str | None = Query(default=None),
        read_status: str | None = Query(default=None),
        review_status: str | None = Query(default=None),
        limit: int = Query(default=500, ge=1, le=2000),
    ) -> list[dict[str, Any]]:
        return svc()["db"].list_measurements(
            mission_id=mission_id,
            zone=zone,
            station_id=station_id,
            instrument_type=instrument_type,
            threshold_status=threshold_status,
            read_status=read_status,
            review_status=review_status,
            limit=limit,
        )

    @app.patch("/api/v1/measurements/{measurement_id}/review")
    def patch_measurement_review(
        measurement_id: int,
        req: MeasurementReviewRequest,
    ) -> dict[str, Any]:
        s = svc()
        actor = s["db"].get_active_user()["username"]
        updated = s["db"].review_measurement(
            measurement_id, status=req.status, note=req.note, actor=actor
        )
        if updated is None:
            raise HTTPException(status_code=404, detail=f"Measurement {measurement_id} not found")
        return updated

    @app.get("/api/v1/events")
    def get_events(
        mission_id: int | None = Query(default=None),
        category: str | None = Query(default=None),
        severity: str | None = Query(default=None),
        limit: int = Query(default=200, ge=1, le=2000),
    ) -> list[dict[str, Any]]:
        return svc()["db"].list_events(
            mission_id=mission_id,
            category=category,
            severity=severity,
            limit=limit,
        )

    @app.post("/api/v1/events")
    def post_external_event(payload: dict[str, Any] = Body(...)) -> dict[str, Any]:
        """Accept structured events from ROS 2 supervisor / external bridges into unified DB."""
        return svc()["db"].record_event(
            mission_id=payload.get("mission_id"),
            station_id=payload.get("station_id"),
            category=str(payload.get("category", "ros2")),
            severity=str(payload.get("severity", "info")),
            code=str(payload.get("code", "EXTERNAL_EVENT")),
            message=str(payload.get("message", "")),
            payload=payload.get("payload") if isinstance(payload.get("payload"), dict) else {},
            actor=str(payload.get("actor", "ros2")),
            client_event_id=payload.get("client_event_id"),
            bypass_fault=False,
        )

    @app.get("/api/v1/media/{subpath:path}")
    def get_media_file(subpath: str) -> FileResponse:
        media_root = svc()["db"].media_dir.resolve()
        target = (media_root / subpath).resolve()
        if not str(target).startswith(str(media_root)) or not target.is_file():
            raise HTTPException(status_code=404, detail="Media file not found")
        return FileResponse(str(target))

    _NO_CACHE_HEADERS = {
        "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
        "Pragma": "no-cache",
    }

    @app.get("/api/v1/camera/latest.jpg")
    def get_camera_latest(overlay: int = Query(default=1)) -> Response:
        jpeg = svc()["camera"].get_latest_jpeg(overlay=bool(overlay))
        return Response(content=jpeg, media_type="image/jpeg", headers=_NO_CACHE_HEADERS)

    @app.get("/api/v1/camera/stream")
    async def get_camera_stream(
        request: Request,
        overlay: int = Query(default=1),
        max_frames: int | None = Query(default=None, ge=1, le=1000),
    ) -> StreamingResponse:
        return StreamingResponse(
            svc()["camera"].mjpeg_generator(
                overlay=bool(overlay),
                fps=None,
                request=request,
                max_frames=max_frames,
            ),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={**_NO_CACHE_HEADERS, "X-Accel-Buffering": "no"},
        )

    @app.post("/api/v1/camera/frame")
    async def post_camera_frame(request: Request) -> dict[str, Any]:
        """Optional ingestion endpoint for Isaac Sim / ROS 2 camera bridge pushing JPEG/PNG bytes."""
        raw_bytes = await request.body()
        if not raw_bytes:
            raise HTTPException(status_code=400, detail="Empty frame payload")
        arr = np.frombuffer(raw_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            raise HTTPException(status_code=400, detail="Invalid image payload")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        svc()["camera"].push_external_frame(rgb)
        return {"ok": True, "width": int(rgb.shape[1]), "height": int(rgb.shape[0])}

    # -----------------------------------------------------------------------
    # 3.5 Reports (TZ §11) + PDF / CSV Exports
    # -----------------------------------------------------------------------
    @app.get("/api/v1/reports/mission/{mission_id}")
    def get_mission_report(mission_id: int) -> dict[str, Any]:
        rep = build_mission_report(svc()["db"], mission_id)
        if rep is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return rep

    @app.get("/api/v1/reports/inspection/{mission_id}")
    def get_inspection_report(mission_id: int) -> dict[str, Any]:
        rep = build_inspection_report(svc()["db"], mission_id)
        if rep is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return rep

    @app.get("/api/v1/reports/mission/{mission_id}/pdf")
    def get_mission_report_pdf(mission_id: int) -> Response:
        pdf_bytes = render_mission_report_pdf(svc()["db"], mission_id)
        if pdf_bytes is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return Response(
            content=pdf_bytes,
            media_type="application/pdf",
            headers={"Content-Disposition": f'attachment; filename="mission_{mission_id}_report.pdf"'},
        )

    @app.get("/api/v1/reports/mission/{mission_id}/csv")
    def get_mission_report_csv(mission_id: int) -> Response:
        csv_bytes = render_mission_report_csv(svc()["db"], mission_id)
        if csv_bytes is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return Response(
            content=csv_bytes,
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="mission_{mission_id}_report.csv"'},
        )

    @app.get("/api/v1/reports/inspection/{mission_id}/pdf")
    def get_inspection_report_pdf(mission_id: int) -> Response:
        pdf_bytes = render_inspection_report_pdf(svc()["db"], mission_id)
        if pdf_bytes is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return Response(
            content=pdf_bytes,
            media_type="application/pdf",
            headers={"Content-Disposition": f'attachment; filename="inspection_{mission_id}_report.pdf"'},
        )

    @app.get("/api/v1/reports/inspection/{mission_id}/csv")
    def get_inspection_report_csv(mission_id: int) -> Response:
        csv_bytes = render_inspection_report_csv(svc()["db"], mission_id)
        if csv_bytes is None:
            raise HTTPException(status_code=404, detail=f"Mission {mission_id} not found")
        return Response(
            content=csv_bytes,
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="inspection_{mission_id}_report.csv"'},
        )

    # -----------------------------------------------------------------------
    # 3.6 Settings, Thresholds & Users
    # -----------------------------------------------------------------------
    @app.get("/api/v1/settings")
    def get_settings() -> dict[str, Any]:
        return svc()["db"].get_settings()

    @app.put("/api/v1/settings")
    def put_settings(payload: dict[str, Any] = Body(...)) -> dict[str, Any]:
        s = svc()
        updates = payload.get("settings") if ("settings" in payload and isinstance(payload["settings"], dict)) else payload
        actor = s["db"].get_active_user()["username"]
        return s["db"].update_settings(updates, actor=actor)

    @app.get("/api/v1/thresholds")
    def get_thresholds() -> dict[str, dict[str, Any]]:
        return svc()["db"].get_thresholds()

    @app.put("/api/v1/thresholds/{instrument_type}")
    def put_threshold(instrument_type: str, req: UpdateThresholdRequest) -> dict[str, Any]:
        s = svc()
        actor = s["db"].get_active_user()["username"]
        return s["db"].update_threshold(instrument_type, req.model_dump(), actor=actor)

    @app.get("/api/v1/users")
    def get_users() -> list[dict[str, Any]]:
        return svc()["db"].list_users()

    @app.post("/api/v1/users")
    def post_create_user(req: CreateUserRequest) -> dict[str, Any]:
        try:
            return svc()["db"].create_user(req.username, req.display_name, role=req.role)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/auth/switch")
    def post_switch_user(req: SwitchUserRequest) -> dict[str, Any]:
        user = svc()["db"].switch_active_user(req.username)
        if user is None:
            raise HTTPException(status_code=404, detail=f"User {req.username!r} not found")
        return user

    # -----------------------------------------------------------------------
    # 3.7 1-Click Demo Scenarios Panel
    # -----------------------------------------------------------------------
    @app.get("/api/v1/demo/scenarios")
    def get_demo_scenarios() -> list[dict[str, Any]]:
        return list_demo_scenarios()

    @app.post("/api/v1/demo/trigger")
    def post_demo_trigger(req: DemoTriggerRequest) -> dict[str, Any]:
        try:
            return svc()["mission_manager"].trigger_demo_scenario(req.scenario, params=req.params)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/demo/reset")
    def post_demo_reset() -> dict[str, Any]:
        return svc()["mission_manager"].reset_demo_faults()

    # -----------------------------------------------------------------------
    # 4. WebSockets: /ws/telemetry (10 Hz) and /ws/events
    # -----------------------------------------------------------------------
    @app.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        await websocket.accept()
        mm: MissionManager = svc()["mission_manager"]
        try:
            while True:
                payload = mm.get_telemetry_payload()
                await websocket.send_json(payload)
                await asyncio.sleep(0.1)  # ~10 Hz
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass
        except Exception:
            pass

    @app.websocket("/ws/events")
    async def ws_events(websocket: WebSocket) -> None:
        await websocket.accept()
        q = event_hub.subscribe()
        try:
            while True:
                evt = await q.get()
                await websocket.send_json(evt)
        except (WebSocketDisconnect, asyncio.CancelledError):
            pass
        finally:
            event_hub.unsubscribe(q)

    # -----------------------------------------------------------------------
    # Frontend SPA Serving (frontend/dist) + Friendly Fallback Page
    # -----------------------------------------------------------------------
    @app.get("/", include_in_schema=False)
    @app.get("/{full_path:path}", include_in_schema=False)
    def serve_frontend_spa(full_path: str = "") -> Response:
        if full_path.startswith("api/") or full_path.startswith("ws/"):
            return JSONResponse({"detail": "Not found"}, status_code=404)
        index_html = eff_dist / "index.html"
        if eff_dist.is_dir():
            candidate = (eff_dist / full_path).resolve()
            if full_path and str(candidate).startswith(str(eff_dist.resolve())) and candidate.is_file():
                return FileResponse(str(candidate))
            if index_html.is_file():
                return FileResponse(str(index_html))
        return HTMLResponse(
            content="""<!doctype html>
<html lang="ru"><head><meta charset="utf-8"><title>Go2 EDU • Инспекция ЦЕХ-2</title>
<style>
  body { background:#090D16; color:#E2E8F0; font-family:Segoe UI,Inter,sans-serif; display:flex; align-items:center; justify-content:center; min-height:100vh; margin:0; }
  .card { background:#111827; border:1px solid rgba(148,163,184,0.2); border-radius:14px; padding:32px 36px; max-width:560px; box-shadow:0 20px 50px rgba(0,0,0,0.5); }
  h1 { color:#06B6D4; margin:0 0 10px; font-size:22px; }
  p { color:#94A3B8; line-height:1.55; font-size:14px; }
  a { color:#10B981; text-decoration:none; font-weight:600; }
  code { background:#1E293B; padding:2px 6px; border-radius:4px; color:#67E8F9; }
</style></head>
<body><div class="card">
  <h1>Go2 EDU • Инспекция ЦЕХ-2 (Backend v3.0)</h1>
  <p>Сервер FastAPI, единая БД SQLite WAL (16 станций, 72 прибора, 2 исторических обхода), Mission Manager и WebSocket-телеметрия работают штатно.</p>
  <p>Фронтенд <code>frontend/dist</code> ещё не собран. После сборки он автоматически откроется здесь.</p>
  <p>Ссылки: <a href="/api/v1/system/status">/api/v1/system/status</a> · <a href="/docs">/docs (Swagger API)</a> · <a href="/api/v1/camera/latest.jpg">Камера (JPEG)</a></p>
</div></body></html>""",
            status_code=200,
        )

    return app


app = create_app()
