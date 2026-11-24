"""Verify the Factory V2 USD, route, inspection bays and instrument framing offline."""
import argparse
import json
import math
from pathlib import Path
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from inspection.adapters.isaac import stage_obstacles
from inspection.geometry import Clearance, intersects_box


def check_scene(root, name):
    profile_path = root / "sites/factory_v2/site.json"
    profile = json.loads(profile_path.read_text(encoding="utf-8"))
    assert profile["kind"] == "isaac_scene_review" and profile["schema_version"] == 2
    assert (profile_path.parent / profile["scene"]).resolve() == root / "scenes/factory_v2.usda"
    stage = Usd.Stage.Open(str(root / f"scenes/{name}.usda"))
    assert stage and UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert stage.GetDefaultPrim().GetPath().pathString == "/World" and not stage.GetPrimAtPath("/World/Robot")
    assert stage.GetPrimAtPath("/PhysicsScene").GetAttribute("physxScene:timeStepsPerSecond").Get() == 200
    if name == "factory_v2":
        assets = root / "assets/third_party/polyhaven"
        files = {Path(layer.realPath).resolve() for layer in stage.GetUsedLayers()
                 if layer.realPath and layer != stage.GetRootLayer()}
        expected = set(assets.glob("*/*.usdc"))
        assert len(expected) == 3 and files == expected, (files, expected)
        for shader in (UsdShade.Shader(p) for p in stage.Traverse() if p.GetTypeName() == "Shader"):
            for prop in shader.GetInputs():
                attr = prop.GetAttr()
                if attr.GetTypeName() == Sdf.ValueTypeNames.Asset:
                    assert attr.Get().resolvedPath, str(attr.GetPath())
    return stage, profile


def route_checks(stage, profile):
    obstacles, excluded = stage_obstacles(stage)
    assert {item["path"] for item in excluded} == {"/World/Structure/Floor", "/World/Structure/DockHeader"}
    assert all(item["box"][0][2] < .51 < item["box"][1][2] for item in obstacles)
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
        return round(min(max(0, *(max(v[0][k] - max(a[k], b[k]),
                                       min(a[k], b[k]) - v[1][k]) for k in (0, 1)))
                         for v in (item["box"] for item in obstacles)), 3)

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


def check_instruments(stage, profile, blockout):
    groups = profile["stations"]
    assert len({s["id"] for s in groups}) == len(groups) == 16
    assert all(sum(s["zone"] == z for s in groups) == 4 for z in profile["zones"])
    equipped = [s for s in groups if s["status"] == "equipped"]
    assert len(equipped) >= 6 and {s["zone"] for s in equipped} == set(profile["zones"])
    types = {"temperature", "gas", "humidity", "carbon_dioxide"}
    instruments = {x["id"]: x for x in profile["instruments"]}
    assert len(instruments) == 4 * len(equipped)
    for station in groups:
        pose = station["nominal_stop_world"]
        assert profile["world_waypoints"][station["id"]] == [pose["x"], pose["y"]]
        panel = stage.GetPrimAtPath(station["panel_prim"])
        assert panel and stage.GetPrimAtPath(panel.GetPath().AppendChild("Backboard")).HasAPI(UsdPhysics.CollisionAPI)
        assert "value" not in station and "truth" not in station
        if station["status"] == "planned" or blockout:
            assert stage.GetPrimAtPath(panel.GetPath().AppendChild("Blank"))
            continue
        devices = [instruments[ident] for ident in station["instrument_ids"]]
        assert {i["kind"] for i in devices} == types
        fwd = station["camera"]["world_look_direction"]
        for item in devices:
            assert item["station_id"] == station["id"] and "value" not in item and "truth" not in item
            assert stage.GetPrimAtPath(item["prim"] + "/Body")
            assert stage.GetPrimAtPath(item["prim"] + "/ID")
            xf = UsdGeom.Xformable(stage.GetPrimAtPath(item["prim"]))
            centre = xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            assert (centre - Gf.Vec3d(*item["world_face_center_m"])).GetLength() < 1e-5
            dx, dy = centre[0] - pose["x"], centre[1] - pose["y"]
            depth = dx*fwd[0] + dy*fwd[1] - .32715
            side = abs(-dx*fwd[1] + dy*fwd[0])
            assert abs(depth - station["camera"]["nominal_face_distance_m"]) < .001
            assert (side + .19 + .14) * 864.4 / depth < 640
            assert (abs(centre[2] - .35) + .24 + .08) * 864.4 / depth < 360
    world = stage.GetDefaultPrim()
    assert world.GetVariantSet("lighting").GetVariantNames() == ["challenging", "normal"]
    if not blockout:
        assert world.GetVariantSet("indication").GetVariantNames() == ["deviation", "normal"]
        assert world.GetVariantSet("indication").SetVariantSelection("deviation")
        assert stage.GetPrimAtPath("/World/Stations/P01/P01G/Reading")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--blockout", action="store_true")
    options = parser.parse_args()
    stage, profile = check_scene(options.root.resolve(), "factory_v2_blockout" if options.blockout else "factory_v2")
    print(json.dumps(route_checks(stage, profile), indent=2))
    check_instruments(stage, profile, options.blockout)
