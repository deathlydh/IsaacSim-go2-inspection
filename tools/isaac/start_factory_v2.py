"""Open only a Factory V2 scene, using the existing robot and navigation entry points."""
import ast
import os
from pathlib import Path

import carb
import omni.timeline
import omni.usd
from omni.kit.viewport.utility import get_viewport_from_window_name
from pxr import PhysxSchema, Usd, UsdPhysics


ROOT = Path(os.environ["GO2_PROJECT_ROOT"]).resolve()
HERE = ROOT / "tools/isaac"
current = omni.usd.get_context().get_stage()
names = ("factory_v2", "factory_v2_blockout", "factory_v2_review_before")
paths = {candidate: ROOT / "scenes" / f"{candidate}.usda" for candidate in names}
current_path = current.GetRootLayer().realPath if current else ""
if current_path and Path(current_path).resolve() not in paths.values():
    raise RuntimeError(f"Factory V2 cannot replace the current stage: {current_path}")
name = scene_name if "scene_name" in dir() else "factory_v2"
if name not in paths:
    raise ValueError(f"Unexpected Factory V2 scene: {name}")
scene = paths[name]
if not scene.is_file():
    raise FileNotFoundError(scene)


async def run(name, **settings):
    path = HERE / name
    scope = {"__file__": str(path), "__name__": "__main__", "project_root": str(ROOT), **settings}
    program = compile(path.read_text(encoding="utf-8"), str(path), "exec",
                      flags=ast.PyCF_ALLOW_TOP_LEVEL_AWAIT)
    pending = eval(program, scope)
    if pending is not None:
        await pending


await run("start_go2.py", scene_path=str(scene), camera=True, camera_window=True,
          camera_mount="ptz_mast", policy="robot_lab", speed=.5, autoplay=False)
stage = omni.usd.get_context().get_stage()
with Usd.EditContext(stage, stage.GetSessionLayer()):
    robot = stage.GetPrimAtPath("/World/Robot")
    for prim in Usd.PrimRange(robot, Usd.TraverseInstanceProxies()):
        if not prim.IsInstanceProxy() and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
try:
    await run("navigation_session.py", rmw="rmw_fastrtps_cpp")
except Exception as error:
    carb.log_warn(f"Factory V2 ROS attach failed, using local LiDAR: {error!r}")
    await run("navigation_session.py", bridge=False)

viewport = get_viewport_from_window_name()
overview = "/World/Review/Overview"
if viewport is not None and stage.GetPrimAtPath(overview):
    viewport.camera_path = overview
omni.timeline.get_timeline_interface().play()
try:
    import sys as _sys
    for _p in (str(ROOT), str(HERE)):
        if _p not in _sys.path:
            _sys.path.insert(0, _p)
    from tools.isaac.live_scene_controller import start_camera_http_server
    start_camera_http_server(8765)
except Exception as error:
    carb.log_warn(f"Factory V2 live PTZ camera HTTP server failed to start: {error!r}")
