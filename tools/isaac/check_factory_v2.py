"""Offline checks of authored Factory V2 colliders, inspection profiles and route clearances."""
import argparse
import json
from pathlib import Path
import sys

from pxr import Usd, UsdGeom

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from inspection.adapters.isaac import stage_obstacles
from inspection.geometry import Clearance, intersects_box


def load_review(root, scene_name):
    profile = json.loads((root / "sites/factory_v2/site.json").read_text(encoding="utf-8"))
    assert profile["kind"] == "isaac_scene_review"
    assert (root / "sites/factory_v2" / profile["scene"]).resolve() == (root / "scenes/factory_v2.usda")
    stage = Usd.Stage.Open(str(root / f"scenes/{scene_name}.usda"))
    assert stage and UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert stage.GetDefaultPrim().GetPath().pathString == "/World"
    assert not stage.GetPrimAtPath("/World/Robot")
    physics = stage.GetPrimAtPath("/PhysicsScene")
    assert physics.GetAttribute("physxScene:timeStepsPerSecond").Get() == 200
    return stage, profile


def route_checks(stage, profile):
    obstacles, excluded = stage_obstacles(stage)
    assert [item["path"] for item in excluded] == ["/World/Structure/Floor"]
    assert all(item["box"][0][2] < .45 and item["box"][1][2] > .65 for item in obstacles)
    clearance_cfg = profile["planning_envelope"]
    budget = clearance_cfg["turn_radius_m"] + clearance_cfg["tracking_allowance_m"]
    clearance = Clearance(obstacles, budget, (-8, 8, -5, 5))
    points = profile["world_waypoints"]
    block = profile["future_blockage"]["world_bounds_m"]
    assert not profile["future_blockage"]["active"]
    assert profile["robot_spawn"]["position"][:2] == points["parking"]
    summary = {}
    for route, names in profile["routes"].items():
        bounds = []
        blocked = []
        for start, end in zip(names, names[1:]):
            a, b = points[start], points[end]
            assert a[0] == b[0] or a[1] == b[1], (a, b)
            blockers = clearance.blockers(a, b)
            assert not blockers, (route, start, end, blockers)
            blocked.append(intersects_box(a, b, block, budget))
            # Conservative separation from the rectangle to the axis-aligned centreline.
            gap = min(max(0, *(max(v[0][k] - max(a[k], b[k]),
                                  min(a[k], b[k]) - v[1][k]) for k in (0, 1)))
                      for v in (item["box"] for item in obstacles))
            bounds.append({"segment": [start, end], "centreline_gap_m": round(gap, 3)})
        assert any(blocked) == (route == "primary")
        summary[route] = bounds
    return summary


def check_instruments(stage, profile):
    instruments = {row["id"]: row for row in profile["instruments"]}
    assert len(instruments) == 4
    for station in profile["stations"]:
        x, y = profile["world_waypoints"][station["id"]]
        assert station["nominal_stop_world"] == {"x": x, "y": y, "yaw_deg": 0}
        for ident in station["instrument_ids"]:
            item = instruments[ident]
            assert item["station_id"] == station["id"]
            assert "value" not in item and "truth" not in item
            assert item["world_face_normal"] == [-1, 0, 0]
            # Pinhole estimate at nominal z=0.42 for the unchanged 1280x720 lens.
            xx, yy, zz = item["world_face_center_m"]
            depth = xx - x - .32715
            assert depth > 0 and abs(depth - station["camera"]["nominal_face_distance_m"]) < .001
            assert (abs(yy - y) + .24) * 864.4 / depth < 640
            assert (abs(zz - .42) + .21) * 864.4 / depth < 360
            assert stage.GetPrimAtPath(item["prim"] + "/ID")
    world = stage.GetDefaultPrim()
    assert world.GetVariantSet("indication").GetVariantNames() == ["deviation", "normal"]
    assert world.GetVariantSet("lighting").GetVariantNames() == ["challenging", "normal"]
    assert world.GetVariantSet("indication").SetVariantSelection("deviation")
    assert stage.GetPrimAtPath("/World/Instruments/GD102/Reading")
    assert world.GetVariantSet("lighting").SetVariantSelection("challenging")
    assert stage.GetPrimAtPath("/World/Fixtures/RakingLight")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--blockout", action="store_true")
    args = parser.parse_args()
    stage, profile = load_review(ROOT, "factory_v2_blockout" if args.blockout else "factory_v2")
    print(json.dumps(route_checks(stage, profile), indent=2))
    if not args.blockout:
        check_instruments(stage, profile)
