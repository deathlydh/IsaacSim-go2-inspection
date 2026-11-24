"""Capture Factory V2 review views or run both paths in an already-open V2 Kit.

Run via isaacsim_send.py on port 8227. Actions: status, views, walk, metrics.
"""
import asyncio
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import sys
import time

import omni.kit.app
import omni.physx
import omni.usd
from omni.kit.viewport.utility import capture_viewport_to_file, get_viewport_from_window_name
from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom

ROOT = Path(os.environ["GO2_PROJECT_ROOT"]).resolve()
scene_dir = ROOT / "scenes"
stage = omni.usd.get_context().get_stage()
scene_path = Path(stage.GetRootLayer().realPath).resolve()
if scene_path.parent != scene_dir or scene_path.stem not in ("factory_v2", "factory_v2_blockout", "factory_v2_review_before"):
    raise RuntimeError(f"Open Factory V2 with its own launcher first, current scene is {scene_path}")
session = getattr(sys, "_go2_inspection_session", None)
if session is None or getattr(session, "navigation", None) is None:
    raise RuntimeError("Wait for the Factory V2 launcher to attach Go2 and LiDAR")
nav = session.navigation
app = omni.kit.app.get_app()
mode = action if "action" in dir() else "status"
duration = float(window_s) if "window_s" in dir() else 12.0
profile = json.loads((ROOT / "sites/factory_v2/site.json").read_text(encoding="utf-8"))

if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from inspection.actions import MotionConfig, approach_pose
from inspection.adapters.isaac import KitCamera, KitIO, stage_obstacles
from inspection.geometry import Clearance

if mode == "status":
    print(f"{scene_path} | ready={session.ready} | failed={session.failed} | "
          f"playing={nav.timeline.is_playing()} | ROS={nav.ros is not None} | scans={nav.scans}")
else:
    folder = ROOT / "reports/factory_v2" / (run_id if "run_id" in dir() else "review")
    folder = folder.resolve()
    if not folder.is_relative_to(ROOT / "reports/factory_v2"):
        raise ValueError("run_id must identify a folder inside reports/factory_v2")
    folder.mkdir(parents=True, exist_ok=True)


def write_json(name, value):
    (folder / name).write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                               encoding="utf-8")


async def capture_views():
    viewport = get_viewport_from_window_name()
    if viewport is None:
        raise RuntimeError("The main Isaac viewport is unavailable")
    former = viewport.camera_path
    try:
        for view in profile["review_views"]:
            path = folder / f"isaac_{view}.png"
            if path.exists():
                raise FileExistsError(path)
            viewport.camera_path = f"/World/Review/{view}"
            await asyncio.wait_for(viewport.wait_for_rendered_frames(8), timeout=40)
            pending = capture_viewport_to_file(viewport, file_path=str(path))
            await asyncio.wait_for(pending.wait_for_result(), timeout=30)
            deadline = time.monotonic() + 10
            while not path.is_file():
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"Viewport produced no file: {path}")
                await app.next_update_async()
    finally:
        viewport.camera_path = former


def lidar_sample():
    stamp, origin, ranges, hits, cost, basis = nav.sample
    lidar = nav.lidar
    from go2_navigation import rotation
    return {
        "source": "Kit PlanarLidar raycasts", "ros_publisher_attached": nav.ros is not None,
        "frame_id": "lidar_link", "world_frame_id": "world", "stamp_ns": stamp,
        "world_from_lidar": {
            "translation_m": [float(v) for v in origin],
            "rotation": (basis @ rotation(lidar.quat)).tolist(),
        },
        "base_from_lidar_translation_m": lidar.translation.tolist(),
        "angle_min_rad": lidar.first, "angle_increment_rad": lidar.increment,
        "maximum_range_m": lidar.far, "ranges_m": [r if math.isfinite(r) else None for r in ranges],
        "collision_paths": hits, "query_time_s": cost,
    }


async def metrics():
    if not session.ready or session.failed or any(session.command) or not nav.timeline.is_playing():
        raise RuntimeError("Wait for Play with the robot standing and no commands")
    viewport = get_viewport_from_window_name()
    if viewport is None:
        raise RuntimeError("No main viewport")
    start = time.monotonic()
    sim, scans, camera = nav.sim_ns, nav.scans, session.camera.render_count
    frames = 0

    def on_frame(*_):
        nonlocal frames
        frames += 1

    subscription = viewport.subscribe_to_frame_change(on_frame)
    try:
        while time.monotonic() - start < duration:
            await app.next_update_async()
    finally:
        subscription = None
    elapsed = time.monotonic() - start
    write_json("metrics.json", {
        "scene": str(scene_path), "duration_wall_s": elapsed, "viewport_fps": frames / elapsed,
        "viewport_resolution_px": list(viewport.resolution),
        "front_camera_resolution_px": list(session.camera.resolution),
        "front_camera_fps": (session.camera.render_count - camera) / elapsed,
        "rtf": (nav.sim_ns - sim) / 1e9 / elapsed,
        "kit_scan_hz_wall": (nav.scans - scans) / elapsed, "ros_publisher_attached": nav.ros is not None,
    })


async def walk():
    points = profile["world_waypoints"]
    equipped = {row["id"]: row["nominal_stop_world"]["yaw_deg"]
                for row in profile["stations"] if row["status"] == "equipped"}
    plan = profile["review_walk"][1:]
    stations = {row["id"]: row for row in profile["stations"]}
    pose_yaw = []
    for target, onward in zip(plan, plan[1:]+["parking"]):
        x, y = points[target]
        dx, dy = points[onward][0]-x, points[onward][1]-y
        heading = profile["robot_spawn"]["yaw_deg"] if target == "parking" else math.degrees(math.atan2(dy, dx))
        pose_yaw.append(equipped.get(target, heading))

    cfg = MotionConfig(max_speed_mps=.48, position_tolerance_m=.19, yaw_tolerance_deg=5,
                       timeout_s=210.0, no_progress_s=32.0)
    io = KitIO(session, session.control, cfg)
    io.frame_id = "world"
    camera = KitCamera(session, io)
    obstacles, _ = stage_obstacles(stage)
    radius = profile["planning_envelope"]["turn_radius_m"]
    clearance = Clearance(obstacles, radius, profile["interior_bounds_xy_m"])
    io.pose_safe = lambda p: not clearance.blockers((p.x, p.y), (p.x, p.y)) and not unexpected
    owner = object()
    unexpected = []
    floor_hits = 0
    floor = "/World/Structure/Floor"
    extra_path = "/World/Robot/"
    reports = {
        "scene": str(scene_path), "sim_pose_frame": "world", "motion": "bounded velocity via KitIO",
        "plan": plan, "legs": [], "trajectory": [], "stations": {},
        "result": "incomplete", "nonfloor_contacts": unexpected, "moving_frames": [],
    }
    report_path = folder / "walk.json"
    if report_path.exists():
        raise FileExistsError(report_path)

    def on_contacts(headers, _):
        nonlocal floor_hits
        for header in headers:
            a = str(PhysicsSchemaTools.intToSdfPath(header.collider0))
            b = str(PhysicsSchemaTools.intToSdfPath(header.collider1))
            if a.startswith(extra_path) == b.startswith(extra_path):
                continue
            if floor in (a, b):
                floor_hits += 1
            else:
                unexpected.append([nav.sim_ns, a, b])
                session.control.cancel()

    last_trace = -1.0
    last_moving_render = -1

    def record_paint(pose):
        nonlocal last_moving_render
        records = reports["moving_frames"]
        # Sample the front stream as Go2 walks across the main-lane seam at x=0.
        if len(records) >= 6 or not (-.8 <= pose.x <= .22 and 3.25 <= pose.y <= 4.25
                                    and abs(pose.yaw) < .24 and session.command[0] > .10):
            return
        render_count = session.camera.render_count
        if render_count == last_moving_render:
            return
        image = session.camera.get_rgb()
        name = f"moving_paint_{len(records):02}.png"
        if image is not None and session.camera.save_png(str(folder / name), image=image):
            last_moving_render = render_count
            records.append({"image": name, "camera_render_count": render_count,
                            "sim_ns": nav.sim_ns, "pose": asdict(pose),
                            "command": session.command.tolist()})

    def trace(pose):
        nonlocal last_trace
        t = io.control_time()
        if t - last_trace >= .1:
            reports["trajectory"].append({"sim_ns": nav.sim_ns, **asdict(pose)})
            last_trace = t
            record_paint(pose)

    async def save_frame(label):
        io.stop()
        deadline = time.monotonic() + 15
        settle = io.control_time() + .7
        while io.control_time() < settle:
            await io.update()
            if not io.healthy() or io.cancelled() or time.monotonic() > deadline:
                raise RuntimeError("Could not settle the robot")
        before = io.pose()
        image, record = await camera.capture(timeout_s=12)
        after = io.pose()
        if not io.healthy() or io.cancelled() or any(session.command):
            raise RuntimeError("Robot became unavailable during capture")
        if math.hypot(after.x - before.x, after.y - before.y) > .07:
            raise RuntimeError("Robot moved while taking a station frame")
        fx = UsdGeom.Xformable(stage.GetPrimAtPath(session.camera.camera_path))
        matrix = fx.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        record.update({"robot_pose_world": asdict(after),
                       "robot_quaternion_wxyz": io.pose_sample()["quaternion_wxyz"],
                       "camera_world_xyz": [float(v) for v in matrix.ExtractTranslation()],
                       "camera_world_view_axis": [float(v) for v in matrix.TransformDir(Gf.Vec3d(0, 0, -1))],
                       "image": f"{label}.png"})
        if not camera.save(folder / record["image"], image):
            raise RuntimeError("Could not save full-resolution original")
        return record

    if not io.healthy():
        raise RuntimeError("Wait for the Go2 policy to be ready in Play")
    p = io.pose()
    if math.hypot(p.x - points["parking"][0], p.y - points["parking"][1]) > .4:
        raise RuntimeError("Start a fresh V2 scene and let Go2 stand in its parking bay")
    io.acquire(owner)
    contact_subscription = None
    try:
        contact_subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(on_contacts)
        trace(p)
        for index, target in enumerate(plan):
            x, y = points[target]
            p = io.pose()
            if blockers := clearance.blockers((p.x, p.y), (x, y)):
                raise RuntimeError(f"Unsafe measured start for {target}: {blockers}")
            leg = await approach_pose(io, (x, y, math.radians(pose_yaw[index])), cfg, event=trace)
            reports["legs"].append({"target": target, **leg})
            write_json("walk.json", reports)
            if leg["outcome"] != "reached":
                raise RuntimeError(f"{target}: {leg['error']}")
            if target in profile["scan_waypoints"] and nav.sample is not None:
                write_json(f"scan_{index:02}_{target}.json", lidar_sample())
            if scene_path.stem != "factory_v2_blockout" and target in equipped and target not in reports["stations"]:
                record = await save_frame(f"front_{target}")
                record["expected_instrument_ids"] = stations[target]["instrument_ids"]
                reports["stations"][target] = record
                write_json("walk.json", reports)
        reports["result"] = "completed" if floor_hits and not unexpected else "contact_check_inconclusive"
    except BaseException as error:
        reports["error"] = str(error)
        raise
    finally:
        contact_subscription = None
        if session.control.owner is owner:
            io.release(owner)
        else:
            io.stop()
        io.close()
        reports["floor_contact_events"] = floor_hits
        reports["final_command"] = io.command_state()
        write_json("walk.json", reports)


if mode == "views":
    await asyncio.ensure_future(capture_views())
elif mode == "walk":
    await asyncio.ensure_future(walk())
elif mode == "metrics":
    await metrics()
elif mode != "status":
    raise ValueError(f"Unknown action: {mode}")
