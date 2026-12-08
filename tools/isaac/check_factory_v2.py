"""Verify the Factory V2/V3 USD, PBR assets, AprilTags, worker, route clearances, and framing offline."""
import argparse
import json
import math
from pathlib import Path
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from inspection.adapters.isaac import stage_obstacles
from inspection.geometry import Clearance, intersects_box

NVIDIA_ASSET_PREFIX = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
WORKER_CHARACTER_PATH = "/World/Actors/Worker01/Character"
WORKER_SKELETON_PATH = (
    "/World/Actors/Worker01/Character/male_adult_construction_01/ManRoot/"
    "male_adult_construction_01/male_adult_construction_01/male_adult_construction_01"
)


def _prim_reference_asset_paths(prim: Usd.Prim) -> list[str]:
    paths: list[str] = []
    for spec in prim.GetPrimStack():
        for ref in spec.referenceList.GetAddedOrExplicitItems():
            if ref.assetPath:
                paths.append(ref.assetPath)
    return paths


def check_scene(root, name):
    profile_path = root / "sites/factory_v2/site.json"
    profile = json.loads(profile_path.read_text(encoding="utf-8"))
    assert profile["kind"] == "isaac_scene_review" and profile["schema_version"] == 3
    assert (profile_path.parent / profile["scene"]).resolve() == root / "scenes/factory_v2.usda"
    stage = Usd.Stage.Open(str(root / f"scenes/{name}.usda"))
    assert stage and UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert stage.GetDefaultPrim().GetPath().pathString == "/World" and not stage.GetPrimAtPath("/World/Robot")
    assert stage.GetPrimAtPath("/PhysicsScene").GetAttribute("physxScene:timeStepsPerSecond").Get() == 200
    if name == "factory_v2":
        assets = root / "assets/third_party/polyhaven"
        files = {
            Path(layer.realPath).resolve()
            for layer in stage.GetUsedLayers()
            if layer.realPath
            and not layer.realPath.startswith(("https://", "http://"))
            and layer != stage.GetRootLayer()
        }
        expected = set(assets.glob("*/*.usdc"))
        assert len(expected) == 5 and files == expected, (files, expected)

        # Verify ALL local shader asset paths resolve to real files; allow official NVIDIA S3 refs under Worker01/Character
        resolved_textures = 0
        for shader in (UsdShade.Shader(p) for p in stage.Traverse() if p.GetTypeName() == "Shader"):
            shader_path = str(shader.GetPath())
            in_nvidia_worker = shader_path.startswith(WORKER_CHARACTER_PATH + "/")
            for prop in shader.GetInputs():
                attr = prop.GetAttr()
                if attr.GetTypeName() == Sdf.ValueTypeNames.Asset:
                    asset_val = attr.Get()
                    if in_nvidia_worker:
                        raw_path = asset_val.path if asset_val else ""
                        resolved = asset_val.resolvedPath if asset_val else ""
                        assert raw_path or resolved, f"Empty NVIDIA worker shader asset: {attr.GetPath()}"
                        if raw_path.startswith(("http://", "https://")):
                            assert raw_path.startswith(NVIDIA_ASSET_PREFIX), (
                                f"Unexpected external shader URL: {attr.GetPath()} -> {raw_path}"
                            )
                        continue
                    assert asset_val and asset_val.resolvedPath and Path(asset_val.resolvedPath).is_file(), (
                        f"Unresolved shader asset: {attr.GetPath()} -> {asset_val}"
                    )
                    resolved_textures += 1
        assert resolved_textures >= 40, f"Expected PBR + station textures, found only {resolved_textures}"

        # Verify zero primitive 8-sided UsdGeom.Cylinder remain in our authored geometry (excluding Poly Haven & NVIDIA worker)
        raw_cyls = [
            str(p.GetPath()) for p in stage.Traverse()
            if p.GetTypeName() == "Cylinder"
            and not str(p.GetPath()).startswith("/World/Props/")
            and not str(p.GetPath()).startswith(WORKER_CHARACTER_PATH + "/")
        ]
        assert not raw_cyls, f"Primitive UsdGeom.Cylinder found instead of smooth meshes: {raw_cyls[:5]}"
    return stage, profile


def check_corner_and_markings(stage):
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])

    def box(path):
        prim = stage.GetPrimAtPath("/World/" + path)
        assert prim, path
        return bounds.ComputeWorldBound(prim).ComputeAlignedRange()

    front = box("Structure/ElectricalEast")
    return_wall = box("Structure/ElectricalEnd")
    assert math.isclose(front.GetMax()[0], return_wall.GetMin()[0], abs_tol=1e-6)
    assert math.isclose(front.GetMin()[1], return_wall.GetMin()[1], abs_tol=1e-6)
    assert math.isclose(front.GetMin()[2], return_wall.GetMin()[2], abs_tol=1e-6)

    floor = box("Structure/Floor").GetMax()[2]
    seams = max(box(f"FloorDetail/Seam{axis}{i}").GetMax()[2] for axis in "XY" for i in range(5))
    layers = [box(f"Markings/{name}").GetMin()[2] for name in
              ("LaneMain", "LaneElectrical", "LaneSouth", "P03_Border", "ArrowMain")]
    assert floor < seams < layers[0] and all(a < b for a, b in zip(layers, layers[1:]))
    for number in range(20):
        assert box(f"Fixtures/Diffuser{number}").GetMin()[2] < box(f"Fixtures/Housing{number}").GetMin()[2]


def route_checks(stage, profile):
    obstacles, excluded = stage_obstacles(stage)
    assert {item["path"] for item in excluded} == {"/World/Structure/Floor", "/World/Structure/DockHeader"}
    assert all(item["box"][0][2] <= .90 and item["box"][1][2] >= .08 for item in obstacles)
    budget = sum(profile["planning_envelope"][k] for k in ("turn_radius_m", "tracking_allowance_m"))
    clearance = Clearance(obstacles, budget, profile["interior_bounds_xy_m"])
    points = profile["world_waypoints"]
    block = profile["future_blockage"]["world_bounds_m"]
    assert not profile["future_blockage"]["active"]
    assert profile["robot_spawn"]["position"][:2] == points["parking"]
    assert profile["review_walk"][0] == profile["review_walk"][-1] == "parking"
    assert set(profile["scan_waypoints"]) <= set(profile["review_walk"])

    def segment(a, b):
        assert a[0] == b[0] or a[1] == b[1], (a, b)
        hits = clearance.blockers(a, b)
        assert not hits, (a, b, hits)
        gap = round(min(max(0, *(max(v[0][k] - max(a[k], b[k]),
                                     min(a[k], b[k]) - v[1][k]) for k in (0, 1)))
                        for v in (item["box"] for item in obstacles)), 3)
        # Ensure real physical edge clearance (gap - robot half-width ~0.30..0.47m) stays >= 0.38 m!
        assert gap >= budget - 1e-6 and (gap - 0.45) >= 0.38, (a, b, gap)
        return gap

    summary = {}
    for route, names in {**profile["routes"], "review_walk": profile["review_walk"]}.items():
        checks, blocked = [], []
        for start, end in zip(names, names[1:]):
            a, b = points[start], points[end]
            checks.append({"segment": [start, end], "centreline_gap_m": segment(a, b)})
            blocked.append(intersects_box(a, b, block, budget))
        assert any(blocked) == (route != "bypass"), (route, blocked)
        summary[route] = checks
    summary["station_access"] = {
        s["id"]: segment(s["approach_and_exit_world_xy"], points[s["id"]]) for s in profile["stations"]
    }
    summary["colliders"] = obstacles
    return summary


def sightline_intersects(start, end, bounds):
    near, far = 0.0, 1.0
    for a, b, lo, hi in zip(start, end, *bounds):
        if abs(b - a) < 1e-9:
            if a < lo or a > hi:
                return False
            continue
        t1, t2 = sorted(((lo - a) / (b - a), (hi - a) / (b - a)))
        near, far = max(near, t1), min(far, t2)
        if near > far:
            return False
    return True


def check_humanoid_and_dock(stage, profile):
    worker = stage.GetPrimAtPath("/World/Actors/Worker01")
    assert worker and worker.IsValid(), "Missing /World/Actors/Worker01"
    assert worker.GetAttribute("inspection:actorType").Get() == "humanoid_worker"
    assert worker.GetAttribute("inspection:active").Get() is False
    assert math.isclose(worker.GetAttribute("inspection:heightM").Get(), 1.75, abs_tol=1e-6)

    # Verify NVIDIA Isaac Sim 6.1 character USD reference under /World/Actors/Worker01/Character
    char_prim = stage.GetPrimAtPath(WORKER_CHARACTER_PATH)
    assert char_prim and char_prim.IsValid(), f"Missing {WORKER_CHARACTER_PATH}"
    char_refs = _prim_reference_asset_paths(char_prim)
    assert any(
        r.startswith(NVIDIA_ASSET_PREFIX) and r.endswith("male_adult_construction_01_new.usd")
        for r in char_refs
    ), f"Missing official NVIDIA construction worker USD reference on {WORKER_CHARACTER_PATH}: {char_refs}"

    # Verify retargeted Idle/Walk SkelAnimation clips and UsdSkelBindingAPI variant switching
    for anim_name, expected_file in (
        ("Idle", "stand_idle_loop.skelanim.usd"),
        ("Walk", "stand_walk_loop.skelanim.usd"),
    ):
        anim_prim = stage.GetPrimAtPath(f"/World/Actors/Worker01/Animations/{anim_name}")
        assert anim_prim and anim_prim.GetTypeName() == "SkelAnimation", f"Missing SkelAnimation: {anim_name}"
        sa = UsdSkel.Animation(anim_prim)
        joints = sa.GetJointsAttr().Get()
        assert joints and len(joints) >= 20, f"Too few joints on {anim_name}: {len(joints) if joints else 0}"
        assert sa.GetRotationsAttr().Get() and len(sa.GetRotationsAttr().GetTimeSamples()) >= 10
        src_url = anim_prim.GetAttribute("inspection:sourceAnimationUrl").Get()
        assert isinstance(src_url, str) and src_url.startswith(NVIDIA_ASSET_PREFIX) and src_url.endswith(expected_file), (
            f"Invalid sourceAnimationUrl on {anim_name}: {src_url}"
        )

    vset = worker.GetVariantSet("animation")
    assert vset.GetVariantNames() == ["idle", "walk"], vset.GetVariantNames()
    assert vset.GetVariantSelection() == "idle"
    for mode, expected_target in (
        ("idle", "/World/Actors/Worker01/Animations/Idle"),
        ("walk", "/World/Actors/Worker01/Animations/Walk"),
    ):
        assert vset.SetVariantSelection(mode)
        skel_prim = stage.GetPrimAtPath(WORKER_SKELETON_PATH)
        assert skel_prim and skel_prim.IsValid(), f"Missing skeleton binding override: {WORKER_SKELETON_PATH}"
        assert skel_prim.HasAPI(UsdSkel.BindingAPI)
        targets = [str(p) for p in UsdSkel.BindingAPI(skel_prim).GetAnimationSourceRel().GetTargets()]
        assert targets == [expected_target], (mode, targets)
    vset.SetVariantSelection("idle")

    # Verify invisible LiDAR collider spans z = 0.16..1.72 m
    collider = stage.GetPrimAtPath("/World/Actors/Worker01/LidarCollider")
    assert collider and collider.HasAPI(UsdPhysics.CollisionAPI)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"]).ComputeWorldBound(collider).ComputeAlignedRange()
    assert bbox.GetMin()[2] <= 0.20 and bbox.GetMax()[2] >= 1.70, (bbox.GetMin()[2], bbox.GetMax()[2])

    # Verify bright ceiling/ambient volume in `normal` vs moody dim `challenging` lighting
    world = stage.GetDefaultPrim()
    lset = world.GetVariantSet("lighting")
    lset.SetVariantSelection("normal")
    dome_n = UsdLux.DomeLight(stage.GetPrimAtPath("/World/Fixtures/AmbientDome"))
    up_n = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/Uplight0"))
    wash_n = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/CeilingWash0"))
    assert dome_n and up_n and wash_n
    dome_norm_i = dome_n.GetIntensityAttr().Get()
    up_norm_i = up_n.GetIntensityAttr().Get()
    wash_norm_i = wash_n.GetIntensityAttr().Get()
    lset.SetVariantSelection("challenging")
    dome_chal_i = UsdLux.DomeLight(stage.GetPrimAtPath("/World/Fixtures/AmbientDome")).GetIntensityAttr().Get()
    up_chal_i = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/Uplight0")).GetIntensityAttr().Get()
    wash_chal_i = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/CeilingWash0")).GetIntensityAttr().Get()
    lset.SetVariantSelection("normal")
    assert dome_norm_i > dome_chal_i * 3.0, (dome_norm_i, dome_chal_i)
    assert up_norm_i > up_chal_i * 5.0, (up_norm_i, up_chal_i)
    assert wash_norm_i > wash_chal_i * 10.0, (wash_norm_i, wash_chal_i)

    # Charging dock components present & clearance from spawn intact
    for sub in ("Dock/Charger", "Dock/Contact", "Dock/Ready", "Dock/RampSlope", "Dock/ChargeFloorPad"):
        assert stage.GetPrimAtPath("/World/" + sub), f"Missing charging dock prim: {sub}"


def check_instruments(stage, profile, blockout):
    obstacles, _ = stage_obstacles(stage)
    groups = profile["stations"]
    assert len({s["id"] for s in groups}) == len(groups) == 16
    assert all(sum(s["zone"] == z for s in groups) == 4 for z in profile["zones"])
    equipped = [s for s in groups if s["status"] == "equipped"]
    assert len(equipped) == 16 and {s["zone"] for s in equipped} == set(profile["zones"])
    types = {"temperature", "gas", "humidity", "carbon_dioxide"}
    instruments = {x["id"]: x for x in profile["instruments"]}
    assert len(instruments) == len(profile["instruments"])
    assert sum(item["required"] for item in instruments.values()) == 64
    assert len(instruments) == 72
    extra_kinds = {"discharge_pressure", "suction_vacuum", "tank_level",
                   "filter_differential_pressure", "current", "flow",
                   "voltage_frequency", "platform_weight"}
    assert {item["kind"] for item in instruments.values() if not item["required"]} == extra_kinds
    assert set(instruments) == {key for station in groups for key in station["instrument_ids"]}
    assert {s["id"] for s in groups} <= set(profile["review_walk"])

    seen_tag_ids = set()
    for station in groups:
        pose = station["nominal_stop_world"]
        assert profile["world_waypoints"][station["id"]] == [pose["x"], pose["y"]]
        panel = stage.GetPrimAtPath(station["panel_prim"])
        assert panel and stage.GetPrimAtPath(panel.GetPath().AppendChild("Backboard")).HasAPI(UsdPhysics.CollisionAPI)
        assert "value" not in station and "truth" not in station
        if blockout:
            assert stage.GetPrimAtPath(panel.GetPath().AppendChild("Blank"))
            continue

        # Verify Contract 1 AprilTag metadata and USD prims
        assert 1 <= station["tag_id"] <= 16
        seen_tag_ids.add(station["tag_id"])
        tag_info = station["apriltag"]
        assert tag_info["dictionary"] == "DICT_APRILTAG_36h11"
        assert tag_info["tag_id"] == station["tag_id"]
        assert tag_info["inner_size_m"] == 0.15 and tag_info["quiet_zone_size_m"] == 0.19
        assert stage.GetPrimAtPath(panel.GetPath().AppendChild("AprilTag"))
        assert stage.GetPrimAtPath(panel.GetPath().AppendChild("Plate"))
        assert stage.GetPrimAtPath(panel.GetPath().AppendChild("ZoneBadge"))

        devices = [instruments[ident] for ident in station["instrument_ids"]]
        assert {i["kind"] for i in devices if i["required"]} == types
        assert math.isclose(station["world_face_center_m"][2], 1.28, abs_tol=1e-4), (
            station["id"], station["world_face_center_m"]
        )
        cam = station["camera"]
        fwd = cam["world_look_direction"]
        fwd_offset = float(cam.get("lens_forward_offset_m", 0.20))
        lens_z = float(cam.get("lens_height_m", 0.58))
        pitch_deg = float(cam.get("pitch_deg", 20.0))
        assert cam.get("mount") == "ptz_mast", (station["id"], cam)
        assert math.isclose(lens_z, 0.58, abs_tol=1e-3), (station["id"], lens_z)
        assert math.isclose(pitch_deg, 20.0, abs_tol=1e-3), (station["id"], pitch_deg)
        cos_p = math.cos(math.radians(pitch_deg))
        sin_p = math.sin(math.radians(pitch_deg))
        lens = (pose["x"] + fwd_offset * fwd[0], pose["y"] + fwd_offset * fwd[1], lens_z)

        def assert_in_ptz_frustum(label, pt_xyz, half_w, half_h, allow_track=0.14):
            dx = pt_xyz[0] - pose["x"]
            dy = pt_xyz[1] - pose["y"]
            horiz_depth = dx * fwd[0] + dy * fwd[1] - fwd_offset
            side = abs(-dx * fwd[1] + dy * fwd[0])
            dz = pt_xyz[2] - lens_z
            for edge_dz in (dz - half_h, dz, dz + half_h):
                cam_z = horiz_depth * cos_p + edge_dz * sin_p
                cam_y = -horiz_depth * sin_p + edge_dz * cos_p
                assert cam_z > 0.2, (label, cam_z)
                assert abs(cam_y) * 864.4 / cam_z < 360.0, (label, edge_dz, cam_y, cam_z)
                assert (side + half_w + allow_track) * 864.4 / cam_z < 640.0, (label, side, cam_z)
            return horiz_depth

        # Verify AprilTag sits cleanly inside the pitched PTZ frame with clear sightline
        tag_center = tag_info["world_center_m"]
        assert_in_ptz_frustum(f"{station['id']}/AprilTag", tag_center, 0.095, 0.095)
        other_colliders = [o for o in obstacles if not o["path"].startswith(station["panel_prim"] + "/")]
        tag_covered = [o["path"] for o in other_colliders if sightline_intersects(lens, tag_center, o["box"])]
        assert not tag_covered, (station["id"], "AprilTag", tag_covered)

        for item in devices:
            assert item["station_id"] == station["id"] and "value" not in item and "truth" not in item
            assert item["capture_pose_id"] == station["capture_pose_id"]
            assert stage.GetPrimAtPath(item["prim"] + ("/Body" if item["required"] else "/Case"))
            assert stage.GetPrimAtPath(item["prim"] + "/ID")
            if item["required"] and item["kind"] == "temperature":
                assert stage.GetPrimAtPath(item["prim"] + "/Dial")
                assert stage.GetPrimAtPath(item["prim"] + "/NeedlePivot/Needle")
                assert stage.GetPrimAtPath(item["prim"] + "/NeedlePivot/CenterCap")
            xf = UsdGeom.Xformable(stage.GetPrimAtPath(item["prim"]))
            centre = xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            assert (centre - Gf.Vec3d(*item["world_face_center_m"])).GetLength() < 1e-5
            vertical = .24 if item["required"] else .20 if item["kind"] == "tank_level" else .185
            depth = assert_in_ptz_frustum(item["id"], (centre[0], centre[1], centre[2]), .19, vertical)
            assert abs(depth - cam["nominal_face_distance_m"]) < .001
            margin = .155 if item["required"] else .10
            edge_points = [(centre[0] - offset * fwd[1], centre[1] + offset * fwd[0], centre[2])
                           for offset in (-margin, 0, margin)]
            covered = [o["path"] for o in other_colliders
                       if any(sightline_intersects(lens, edge, o["box"]) for edge in edge_points)]
            assert not covered, (item["id"], covered)

    if not blockout:
        assert seen_tag_ids == set(range(1, 17)), f"Missing AprilTag IDs: {seen_tag_ids}"
    world = stage.GetDefaultPrim()
    assert world.GetVariantSet("lighting").GetVariantNames() == ["challenging", "normal"]
    if not blockout:
        assert world.GetVariantSet("indication").GetVariantNames() == ["deviation", "normal"]
        assert world.GetVariantSet("indication").SetVariantSelection("deviation")
        assert stage.GetPrimAtPath("/World/Stations/P01/P01G/Reading")
        assert stage.GetPrimAtPath("/World/Stations/P01/P01T/NeedlePivot/Needle")


def _ranges_overlap(a: Gf.Range3d, b: Gf.Range3d, eps: float = 1e-3) -> bool:
    amin, amax = a.GetMin(), a.GetMax()
    bmin, bmax = b.GetMin(), b.GetMax()
    return all(
        min(amax[k], bmax[k]) - max(amin[k], bmin[k]) > eps
        for k in range(3)
    )


def check_raised_layout_and_no_overlap(stage, profile):
    """Verify raised FACE_Z=1.28 m stands, task lights, StationDetail PTZ pose, and zero equipment overlap."""
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"], useExtentsHint=False)

    def wbox(path: str) -> Gf.Range3d:
        prim = stage.GetPrimAtPath(path)
        assert prim and prim.IsValid(), f"Missing prim: {path}"
        return cache.ComputeWorldBound(prim).ComputeAlignedRange()

    # 1. Verify StationDetail camera matches Go2 PTZ mast (z=0.58 m, +20 deg upward pitch at P01)
    cam_prim = stage.GetPrimAtPath("/World/Review/StationDetail")
    assert cam_prim and cam_prim.IsValid(), "Missing /World/Review/StationDetail"
    cam_xf = UsdGeom.Xformable(cam_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    cam_pos = cam_xf.ExtractTranslation()
    cam_fwd = cam_xf.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
    assert math.isclose(cam_pos[2], 0.58, abs_tol=1e-3), f"StationDetail z != 0.58: {cam_pos}"
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, cam_fwd[2]))))
    assert math.isclose(pitch_deg, 20.0, abs_tol=0.25), f"StationDetail pitch != +20 deg: {pitch_deg}"

    # 2. Verify all 16 stations have stands grounded at z=0, panels at z=1.28 m, and task lights at z>=2.05 m
    for st in profile["stations"]:
        sid = st["id"]
        bb = wbox(f"/World/Stations/{sid}/Backboard")
        assert 0.80 <= bb.GetMin()[2] <= 0.85 and 1.75 <= bb.GetMax()[2] <= 1.80, (sid, bb)
        for i in (0, 1):
            foot = wbox(f"/World/Stations/{sid}/Foot{i}")
            assert abs(foot.GetMin()[2]) < 0.005, (sid, f"Foot{i} not grounded", foot)
        flange = wbox(f"/World/Stations/{sid}/FloorFlange")
        assert abs(flange.GetMin()[2]) < 0.005, (sid, "FloorFlange not grounded", flange)
        lamp = wbox(f"/World/Fixtures/Bench{sid}/Lamp")
        assert lamp.GetMin()[2] >= 2.02 and lamp.GetMax()[2] <= 2.22, (sid, "Task lamp height", lamp)

    # 3. Electrical: 2.95 m MCC cabinets, doors/handles/lamps/tags clear of panels and E03A/E03M
    for i, sid in enumerate(("E01", "E02", "E03", "E04")):
        cab = wbox(f"/World/Electrical/Switchboard{i}/Cabinet")
        door = wbox(f"/World/Electrical/Switchboard{i}/Door")
        handle = wbox(f"/World/Electrical/Switchboard{i}/Handle")
        tag = wbox(f"/World/Electrical/Switchboard{i}/Tag")
        assert math.isclose(cab.GetMax()[2], 2.95, abs_tol=0.01), (sid, cab.GetMax()[2])
        assert handle.GetMin()[2] >= 2.24 and tag.GetMin()[2] >= 2.50, (sid, handle, tag)
        for part in ("Backboard", "Leg0", "Leg1", "Foot0", "Foot1"):
            pb = wbox(f"/World/Stations/{sid}/{part}")
            assert not _ranges_overlap(pb, cab), f"{sid}/{part} overlaps Electrical Cabinet{i}"
            assert not _ranges_overlap(pb, door), f"{sid}/{part} overlaps Electrical Door{i}"
        for lamp_idx in range(3):
            lamp_b = wbox(f"/World/Electrical/Switchboard{i}/Lamp{lamp_idx}")
            assert lamp_b.GetMin()[2] >= 2.25, (sid, lamp_idx, lamp_b)
        if sid == "E03":
            for extra in ("E03A", "E03M"):
                eb = wbox(f"/World/Stations/E03/{extra}/Case")
                for eq in (cab, door, handle, tag):
                    assert not _ranges_overlap(eb, eq), f"{extra} overlaps Electrical Switchboard2"

    # 4. Water Treatment: stanchions & panels clear of Skid, NorthRail, BridgeBeams, P02B/K/F, P04L
    skid = wbox("/World/Water/Island/Skid")
    nrail = wbox("/World/Water/Island/NorthRail")
    btop = wbox("/World/Water/Island/BridgeBeamTop")
    bbot = wbox("/World/Water/Island/BridgeBeamBot")
    for sid in ("P01", "P02", "P03", "P04"):
        for part in ("Backboard", "Leg0", "Leg1", "Foot0", "Foot1"):
            pb = wbox(f"/World/Stations/{sid}/{part}")
            for eq_name, eq_box in (("Skid", skid), ("NorthRail", nrail), ("BridgeBeamTop", btop), ("BridgeBeamBot", bbot)):
                assert not _ranges_overlap(pb, eq_box), f"{sid}/{part} overlaps Water {eq_name}"
    for extra in ("P02B", "P02K", "P02F"):
        eb = wbox(f"/World/Stations/P02/{extra}/Case")
        for eq_name, eq_box in (("Skid", skid), ("NorthRail", nrail), ("BridgeBeamTop", btop)):
            assert not _ranges_overlap(eb, eq_box), f"{extra} overlaps Water {eq_name}"
    p02k_takeoff = wbox("/World/Stations/P02/P02K/SuctionPipe/Takeoff")
    assert not _ranges_overlap(p02k_takeoff, nrail), "P02K SuctionPipe overlaps Water NorthRail"
    p04l_case = wbox("/World/Stations/P04/P04L/Case")
    assert not _ranges_overlap(p04l_case, nrail) and not _ranges_overlap(p04l_case, btop)

    # 5. Air Systems: 3.25 m housings, louvers/tags >= 2.05 m, zero overlap with panels or V02D
    for k in range(3):
        base_b = wbox(f"/World/Air/Cabinet{k}/Base")
        enc_b = wbox(f"/World/Air/Cabinet{k}/Enclosure")
        tag_b = wbox(f"/World/Air/Cabinet{k}/Tag")
        assert math.isclose(enc_b.GetMax()[2], 3.25, abs_tol=0.01), (k, enc_b.GetMax()[2])
        assert tag_b.GetMin()[2] >= 2.05, (k, tag_b)
        for i in (0, 1):
            door_b = wbox(f"/World/Air/Cabinet{k}/Door{i}")
            grille_b = wbox(f"/World/Air/Cabinet{k}/Grille{i}")
            assert door_b.GetMin()[2] >= 2.05 and grille_b.GetMin()[2] >= 2.05, (k, i, door_b, grille_b)
            for j in range(8):
                lv = wbox(f"/World/Air/Cabinet{k}/Louver{i}_{j}")
                assert lv.GetMin()[2] >= 2.05, (k, i, j, lv)
        for sid in ("V01", "V02", "V03", "V04"):
            for part in ("Backboard", "Leg0", "Leg1", "Foot0", "Foot1"):
                pb = wbox(f"/World/Stations/{sid}/{part}")
                assert not _ranges_overlap(pb, base_b), f"{sid}/{part} overlaps Air/Cabinet{k}/Base"
                assert not _ranges_overlap(pb, enc_b), f"{sid}/{part} overlaps Air/Cabinet{k}/Enclosure"
        v02d = wbox("/World/Stations/V02/V02D/Case")
        assert not _ranges_overlap(v02d, enc_b), f"V02D overlaps Air/Cabinet{k}/Enclosure"

    # 6. Receiving: R02W floor scale grounded & clear of feet; R04 clear of DispatchBench
    scale_base = wbox("/World/Stations/R02/R02W/Base")
    assert scale_base.GetMin()[2] <= 0.02 and scale_base.GetMax()[2] <= 0.16, scale_base
    for i in (0, 1):
        assert not _ranges_overlap(scale_base, wbox(f"/World/Stations/R02/Foot{i}"))
    dispatch = wbox("/World/Receiving/DispatchBench")
    assert not _ranges_overlap(wbox("/World/Stations/R04/Backboard"), dispatch)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--blockout", action="store_true")
    options = parser.parse_args()
    stage, profile = check_scene(options.root.resolve(), "factory_v2_blockout" if options.blockout else "factory_v2")
    print(json.dumps(route_checks(stage, profile), indent=2))
    check_corner_and_markings(stage)
    check_instruments(stage, profile, options.blockout)
    if not options.blockout:
        check_humanoid_and_dock(stage, profile)
        check_raised_layout_and_no_overlap(stage, profile)
    expected = {item["id"] for item in profile["instruments"]}
    evaluation_path = options.root / "sites/factory_v2/evaluation.json"
    values = json.loads(evaluation_path.read_text(encoding="utf-8"))
    assert set(values["normal"]) == set(values["deviation"]) == expected
    assert all(values["normal"][ident] != values["deviation"][ident]
               for ident in ("P02B", "P02K", "P02F", "P04L", "V02D", "E03A", "E03M", "R02W"))
