"""Capture stationary lighting and framing replays and restore the normal V2 session.

The pose is seeded from the recorded stop. This capture is a separate stationary
episode because recomposing variants in Play can invalidate PhysX tensors in 6.1.
"""
import ast
import json
import math
import os
from pathlib import Path
import sys
from textwrap import dedent

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom


root = Path(os.environ["GO2_PROJECT_ROOT"]).resolve()
normal_scene = root / "scenes/factory_v2.usda"
ctx = omni.usd.get_context()
if Path(ctx.get_stage().GetRootLayer().realPath).resolve() != normal_scene:
    raise RuntimeError("Start the normal Factory V2 scene first")
session = sys._go2_inspection_session
if session.control.owner is not None or any(session.command):
    raise RuntimeError("Finish the walk and stop Go2 first")

reports = root / "reports/factory_v2"
folder = (reports / (run_id if "run_id" in dir() else "review")).resolve()
if not folder.is_relative_to(reports):
    raise ValueError("run_id must identify a folder inside reports/factory_v2")
walk = json.loads((folder / "walk.json").read_text(encoding="utf-8"))
nominal = walk["stations"]["pump"]["robot_pose_world"]
profile = json.loads((root / "sites/factory_v2/site.json").read_text(encoding="utf-8"))
vent = next(item["nominal_stop_world"] for item in profile["stations"] if item["id"] == "vent")

async def execute(name, **args):
    path = root / "tools/isaac" / name
    scope = {"__name__": "__main__", "__file__": str(path), "project_root": str(root), **args}
    program = compile(path.read_text(encoding="utf-8"), str(path), "exec",
                      flags=ast.PyCF_ALLOW_TOP_LEVEL_AWAIT)
    await eval(program, scope)


async def restore():
    active = getattr(sys, "_go2_inspection_session", None)
    if active is not None:
        active.close()
        sys._go2_inspection_session = None
    omni.timeline.get_timeline_interface().stop()
    app = omni.kit.app.get_app()
    for _ in range(12):
        await app.next_update_async()
    await ctx.new_stage_async()
    for _ in range(12):
        await app.next_update_async()
    await execute("start_factory_v2.py")


async def capture(station, name, x, y, yaw_deg, lighting, indication):
    case = folder / name
    case.mkdir()
    photo_stage = case / "replay.usda"
    reference = os.path.relpath(normal_scene, case).replace(os.sep, "/")
    photo_stage.write_text(dedent(f'''
    #usda 1.0
    (
        defaultPrim = "World"
        metersPerUnit = 1
        upAxis = "Z"
        subLayers = [@{reference}@]
    )
    over "World" (
        variants = {{
            string indication = "{indication}"
            string lighting = "{lighting}"
        }}
    )
    {{
    }}
    ''').lstrip(), encoding="utf-8")
    meta = {"robot_spawn": {"position": [x, y, 0],
                            "yaw_deg": yaw_deg}}
    (case / "replay_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    await execute("start_go2.py", scene_path=str(photo_stage), camera=True, camera_window=True,
                  policy="robot_lab", speed=.5)
    active = sys._go2_inspection_session
    app = omni.kit.app.get_app()
    for _ in range(40):
        await app.next_update_async()
    if not active.ready or active.failed or any(active.command):
        raise RuntimeError("Photo replay Go2 did not settle")
    stage = ctx.get_stage()
    world = stage.GetDefaultPrim()
    variants = {name: world.GetVariantSet(name).GetVariantSelection() for name in ("lighting", "indication")}
    if variants != {"lighting": lighting, "indication": indication}:
        raise RuntimeError(f"Wrong photo replay conditions: {variants}")
    camera = active.camera
    before = camera.render_count
    frame = await camera.wait_for_rgb(fresh=True, timeout_s=15)
    path = case / f"front_{station}_{name}.png"
    if frame is None or active.failed or any(active.command) or not camera.save_png(str(path), image=frame):
        raise RuntimeError("No original FrontCamera frame from the replay")
    mount = UsdGeom.Xformable(stage.GetPrimAtPath(camera.camera_path))
    matrix = mount.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    (case / "capture.json").write_text(json.dumps({
        "station": station, "simulation": "stationary replay independent of traversal",
        "spawn": meta["robot_spawn"], "variants": variants, "camera_path": camera.camera_path,
        "intrinsics": camera.intrinsics(), "camera_render_counts": [before, camera.render_count],
        "camera_world_xyz": list(matrix.ExtractTranslation()),
        "camera_world_view_axis": list(matrix.TransformDir(Gf.Vec3d(0, 0, -1))),
        "image": path.name, "command": active.command.tolist(),
    }, indent=2), encoding="utf-8")
    print(path)

try:
    await capture("pump", "challenging", nominal["x"], nominal["y"],
                  math.degrees(nominal["yaw"]), "challenging", "deviation")
    await capture("vent", "framing", vent["x"] - .20, vent["y"], vent["yaw_deg"], "normal", "normal")
finally:
    await restore()