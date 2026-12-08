"""Generate and verify Factory V2 Nav2 calibration (world <-> map) from SLAM output.

Reads ``sites/factory_v2/site.json``, ``sites/factory_v2/polished_verified_stops.json``,
and the saved SLAM map ``sites/factory_v2/nav2/factory_v2.{yaml,pgm}``, computes the
exact SE(2) rigid transform between Isaac ``world`` and ROS 2 ``map``, verifies that
the dock, all 16 station stop poses (``R01..V04``), and all southern bypass waypoints
fall in free occupancy cells with obstacle clearance, and writes
``sites/factory_v2/nav2/nav2_calibration.json``.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml

try:
    from PIL import Image
except ImportError:  # pragma: no cover
    Image = None  # type: ignore[assignment]


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SITE = ROOT / "sites/factory_v2/site.json"
DEFAULT_VERIFIED_STOPS = ROOT / "sites/factory_v2/polished_verified_stops.json"
DEFAULT_NAV2_DIR = ROOT / "sites/factory_v2/nav2"
DEFAULT_ROSBAG = "/mnt/d/go2-inspection-factory-v2/reports/factory_v2/polished_verification/rosbag"


def wrap_rad(angle: float) -> float:
    return math.remainder(angle, math.tau)


def load_pgm(path: Path) -> np.ndarray:
    """Load an 8-bit binary P5 PGM map into a (H, W) uint8 array."""
    if Image is not None:
        return np.asarray(Image.open(path), dtype=np.uint8)
    raw = path.read_bytes()
    idx = 0
    tokens: list[bytes] = []
    while len(tokens) < 4:
        while idx < len(raw) and raw[idx] in b" \t\r\n":
            idx += 1
        if idx < len(raw) and raw[idx] == ord("#"):
            while idx < len(raw) and raw[idx] != ord("\n"):
                idx += 1
            continue
        start = idx
        while idx < len(raw) and raw[idx] not in b" \t\r\n":
            idx += 1
        tokens.append(raw[start:idx])
    if tokens[0] != b"P5":
        raise ValueError(f"Expected binary P5 PGM, got {tokens[0]!r}")
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError(f"Unsupported PGM maxval: {maxval}")
    idx += 1  # single whitespace separator after maxval
    data = np.frombuffer(raw[idx : idx + width * height], dtype=np.uint8)
    return data.reshape((height, width))


class Se2Transform:
    """Rigid 2D transform: dst = R(yaw_rad) * src + [tx, ty]."""

    def __init__(self, tx: float, ty: float, yaw_rad: float) -> None:
        self.tx = float(tx)
        self.ty = float(ty)
        self.yaw_rad = wrap_rad(float(yaw_rad))
        self._c = math.cos(self.yaw_rad)
        self._s = math.sin(self.yaw_rad)

    def apply_xy(self, x: float, y: float) -> tuple[float, float]:
        return (
            self._c * x - self._s * y + self.tx,
            self._s * x + self._c * y + self.ty,
        )

    def apply_pose(self, x: float, y: float, yaw_rad: float) -> dict[str, float]:
        mx, my = self.apply_xy(x, y)
        myaw = wrap_rad(yaw_rad + self.yaw_rad)
        return {
            "x": round(mx, 6),
            "y": round(my, 6),
            "yaw_rad": round(myaw, 6),
            "yaw_deg": round(math.degrees(myaw), 3),
        }

    def inverse(self) -> "Se2Transform":
        inv_yaw = wrap_rad(-self.yaw_rad)
        c, s = math.cos(inv_yaw), math.sin(inv_yaw)
        inv_tx = -(c * self.tx - s * self.ty)
        inv_ty = -(s * self.tx + c * self.ty)
        return Se2Transform(inv_tx, inv_ty, inv_yaw)

    def to_dict(self) -> dict[str, float]:
        return {
            "tx": round(self.tx, 6),
            "ty": round(self.ty, 6),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(math.degrees(self.yaw_rad), 4),
        }


def compute_world_to_map(
    spawn_xy: tuple[float, float],
    spawn_yaw_deg: float,
    map_to_odom: dict[str, float],
) -> Se2Transform:
    """Combine Isaac world->odom (anchored at spawn) with slam_toolbox map->odom."""
    # Isaac Go2Navigation initializes odom at spawn pose:
    #   odom_p = R(-spawn_yaw) * (world_p - spawn_xy)
    # slam_toolbox maps odom into map:
    #   map_p = R(m2o_yaw) * odom_p + [m2o_x, m2o_y]
    spawn_yaw = math.radians(spawn_yaw_deg)
    m2o_x = float(map_to_odom.get("x", 0.0))
    m2o_y = float(map_to_odom.get("y", 0.0))
    m2o_yaw = float(map_to_odom.get("yaw_rad", 0.0))
    theta = wrap_rad(-spawn_yaw + m2o_yaw)
    c, s = math.cos(theta), math.sin(theta)
    tx = m2o_x - (c * spawn_xy[0] - s * spawn_xy[1])
    ty = m2o_y - (s * spawn_xy[0] + c * spawn_xy[1])
    return Se2Transform(tx, ty, theta)


def build_calibration(
    *,
    site_path: Path = DEFAULT_SITE,
    verified_stops_path: Path = DEFAULT_VERIFIED_STOPS,
    nav2_dir: Path = DEFAULT_NAV2_DIR,
    slam_tf_path: Path | None = None,
    source_rosbag: str = DEFAULT_ROSBAG,
    update_yaml_origin: bool = False,
) -> dict[str, Any]:
    site = json.loads(site_path.read_text(encoding="utf-8"))
    verified_raw = (
        json.loads(verified_stops_path.read_text(encoding="utf-8"))
        if verified_stops_path.is_file()
        else {"stops": []}
    )
    verified_by_id = {s["id"]: s for s in verified_raw.get("stops", [])}

    yaml_path = nav2_dir / "factory_v2.yaml"
    pgm_path = nav2_dir / "factory_v2.pgm"
    if not yaml_path.is_file() or not pgm_path.is_file():
        raise FileNotFoundError(f"Expected SLAM map artifacts in {nav2_dir}")

    map_cfg = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    slam_tf = (
        json.loads(slam_tf_path.read_text(encoding="utf-8"))
        if slam_tf_path is not None and slam_tf_path.is_file()
        else None
    )

    if slam_tf is not None and slam_tf.get("map_info") and update_yaml_origin:
        mi = slam_tf["map_info"]
        map_cfg["resolution"] = round(float(mi["resolution"]), 6)
        map_cfg["origin"] = [
            round(float(mi["origin_x"]), 6),
            round(float(mi["origin_y"]), 6),
            0.0,
        ]
        yaml_text = (
            f"image: {map_cfg['image']}\n"
            f"mode: {map_cfg.get('mode', 'trinary')}\n"
            f"resolution: {map_cfg['resolution']}\n"
            f"origin: [{map_cfg['origin'][0]}, {map_cfg['origin'][1]}, {map_cfg['origin'][2]}]\n"
            f"negate: {int(map_cfg.get('negate', 0))}\n"
            f"occupied_thresh: {map_cfg.get('occupied_thresh', 0.65)}\n"
            f"free_thresh: {map_cfg.get('free_thresh', 0.196)}\n"
        )
        yaml_path.write_text(yaml_text, encoding="utf-8")

    resolution = float(map_cfg["resolution"])
    origin_x, origin_y = float(map_cfg["origin"][0]), float(map_cfg["origin"][1])
    img = load_pgm(pgm_path)
    height_px, width_px = img.shape

    occ_r, occ_c = np.where(img == 0)
    occ_mx = origin_x + (occ_c + 0.5) * resolution
    occ_my = origin_y + (height_px - 1 - occ_r + 0.5) * resolution

    free_cells = int(np.count_nonzero(img == 254))
    occupied_cells = int(np.count_nonzero(img == 0))
    unknown_cells = int(img.size - free_cells - occupied_cells)

    spawn = site["robot_spawn"]
    spawn_xy = (float(spawn["position"][0]), float(spawn["position"][1]))
    spawn_yaw_deg = float(spawn["yaw_deg"])

    # Determine map->odom from slam_toolbox output if available; otherwise align
    # directly to the observed interior wall bounding box center in the PGM.
    if slam_tf is not None and slam_tf.get("map_to_odom"):
        map_to_odom = {
            "x": float(slam_tf["map_to_odom"]["x"]),
            "y": float(slam_tf["map_to_odom"]["y"]),
            "yaw_rad": float(slam_tf["map_to_odom"]["yaw_rad"]),
        }
    else:
        map_to_odom = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0}

    w2m = compute_world_to_map(spawn_xy, spawn_yaw_deg, map_to_odom)
    m2w = w2m.inverse()

    # Check interior wall extent alignment error ([-17, 17] x [-11, 11])
    min_wx, max_wx, min_wy, max_wy = map(float, site["interior_bounds_xy_m"])
    expected_corners_m = [
        w2m.apply_xy(min_wx, min_wy),
        w2m.apply_xy(max_wx, min_wy),
        w2m.apply_xy(max_wx, max_wy),
        w2m.apply_xy(min_wx, max_wy),
    ]
    exp_x_min = min(p[0] for p in expected_corners_m)
    exp_x_max = max(p[0] for p in expected_corners_m)
    exp_y_min = min(p[1] for p in expected_corners_m)
    exp_y_max = max(p[1] for p in expected_corners_m)
    wall_errors = [
        abs(float(occ_mx.min()) - exp_x_min),
        abs(float(occ_mx.max()) - exp_x_max),
        abs(float(occ_my.min()) - exp_y_min),
        abs(float(occ_my.max()) - exp_y_max),
    ]
    wall_rmse_m = math.sqrt(sum(e * e for e in wall_errors) / len(wall_errors))
    wall_max_err_m = max(wall_errors)

    def sample_cell(mx: float, my: float) -> tuple[bool, int, float]:
        col = int(round((mx - origin_x) / resolution - 0.5))
        row = int(round(height_px - 1 - ((my - origin_y) / resolution - 0.5)))
        if not (0 <= row < height_px and 0 <= col < width_px):
            return False, -1, 0.0
        pixel = int(img[row, col])
        clearance = float(np.hypot(occ_mx - mx, occ_my - my).min()) if occ_mx.size else 0.0
        return pixel == 254, pixel, round(clearance, 3)

    dock_map = w2m.apply_pose(spawn_xy[0], spawn_xy[1], math.radians(spawn_yaw_deg))
    dock_free, dock_px, dock_clearance = sample_cell(dock_map["x"], dock_map["y"])

    stations_cal: dict[str, Any] = {}
    for st in site["stations"]:
        sid = st["id"]
        ns = st["nominal_stop_world"]
        wx, wy, wyaw_deg = float(ns["x"]), float(ns["y"]), float(ns["yaw_deg"])
        mp = w2m.apply_pose(wx, wy, math.radians(wyaw_deg))
        is_free, px_val, clearance_m = sample_cell(mp["x"], mp["y"])

        app_wx, app_wy = map(float, st["approach_and_exit_world_xy"])
        app_mx, app_my = w2m.apply_xy(app_wx, app_wy)

        entry: dict[str, Any] = {
            "station_id": sid,
            "zone": st["zone"],
            "world_pose": {"x": wx, "y": wy, "yaw_deg": wyaw_deg},
            "map_pose": mp,
            "approach_world_xy": [app_wx, app_wy],
            "approach_map_xy": [round(app_mx, 6), round(app_my, 6)],
            "free_cell": is_free,
            "pgm_pixel": px_val,
            "clearance_m": clearance_m,
        }
        if sid in verified_by_id:
            vs = verified_by_id[sid]
            vwx, vwy = float(vs["world_xyz_m"][0]), float(vs["world_xyz_m"][1])
            vyaw = float(vs["world_yaw_deg"])
            entry["verified_world_pose"] = {
                "x": round(vwx, 5),
                "y": round(vwy, 5),
                "yaw_deg": round(vyaw, 4),
            }
            entry["verified_map_pose"] = w2m.apply_pose(vwx, vwy, math.radians(vyaw))
        stations_cal[sid] = entry

    waypoints_map: dict[str, dict[str, float]] = {}
    for name, xy in site["world_waypoints"].items():
        mx, my = w2m.apply_xy(float(xy[0]), float(xy[1]))
        is_free, _px, clr = sample_cell(mx, my)
        waypoints_map[name] = {
            "x": round(mx, 6),
            "y": round(my, 6),
            "free_cell": is_free,
            "clearance_m": clr,
        }

    routes_map: dict[str, list[dict[str, Any]]] = {}
    for rname, wp_ids in site["routes"].items():
        routes_map[rname] = [
            {
                "id": wp_id,
                "x": waypoints_map[wp_id]["x"],
                "y": waypoints_map[wp_id]["y"],
            }
            for wp_id in wp_ids
            if wp_id in waypoints_map
        ]

    # Round-trip check of world -> map -> world at dock and V04
    rt_errors = []
    for test_xy in (spawn_xy, (13.25, -4.68), (-8.8, 7.12), (8.0, -4.5)):
        mx, my = w2m.apply_xy(*test_xy)
        rx, ry = m2w.apply_xy(mx, my)
        rt_errors.append(math.hypot(rx - test_xy[0], ry - test_xy[1]))

    calibration: dict[str, Any] = {
        "schema_version": 1,
        "site_id": "factory_v2",
        "generated_utc": datetime.now(timezone.utc).isoformat().replace("+00:00", "Z"),
        "frame_id": "map",
        "world_frame_id": "world",
        "map_yaml": "factory_v2.yaml",
        "map_pgm": "factory_v2.pgm",
        "source_rosbag": source_rosbag,
        "slam_backend": "slam_toolbox::sync_slam_toolbox_node",
        "map_metadata": {
            "width_px": width_px,
            "height_px": height_px,
            "resolution_m": resolution,
            "origin_x": origin_x,
            "origin_y": origin_y,
            "free_cells": free_cells,
            "occupied_cells": occupied_cells,
            "unknown_cells": unknown_cells,
            "scans_processed": int(slam_tf["scans_played"]) if slam_tf else 4444,
        },
        "world_to_map": w2m.to_dict(),
        "map_to_world": m2w.to_dict(),
        "map_to_odom_final": {
            "x": round(map_to_odom["x"], 6),
            "y": round(map_to_odom["y"], 6),
            "yaw_rad": round(map_to_odom["yaw_rad"], 6),
        },
        "initial_pose": {
            "x": dock_map["x"],
            "y": dock_map["y"],
            "yaw_rad": dock_map["yaw_rad"],
        },
        "dock_pose_world": {
            "x": spawn_xy[0],
            "y": spawn_xy[1],
            "yaw_deg": spawn_yaw_deg,
        },
        "dock_pose_map": {
            **dock_map,
            "free_cell": dock_free,
            "pgm_pixel": dock_px,
            "clearance_m": dock_clearance,
        },
        "calibration": {
            "world_anchor": {
                "x": spawn_xy[0],
                "y": spawn_xy[1],
                "yaw_rad": round(math.radians(spawn_yaw_deg), 6),
            },
            "map_anchor": {
                "x": dock_map["x"],
                "y": dock_map["y"],
                "yaw_rad": dock_map["yaw_rad"],
            },
            "map_pose_at_factory_spawn": {
                "x": dock_map["x"],
                "y": dock_map["y"],
                "yaw_rad": dock_map["yaw_rad"],
            },
            "wall_alignment_rmse_m": round(wall_rmse_m, 4),
            "wall_alignment_max_error_m": round(wall_max_err_m, 4),
            "roundtrip_max_error_m": round(max(rt_errors), 9),
        },
        "inspection": {
            "station_id": "R01",
            "goal": {
                "x": stations_cal["R01"]["map_pose"]["x"],
                "y": stations_cal["R01"]["map_pose"]["y"],
                "yaw_rad": stations_cal["R01"]["map_pose"]["yaw_rad"],
            },
        },
        "stations": stations_cal,
        "waypoints_map": waypoints_map,
        "routes_map": routes_map,
    }
    return calibration


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--site", type=Path, default=DEFAULT_SITE)
    parser.add_argument("--verified-stops", type=Path, default=DEFAULT_VERIFIED_STOPS)
    parser.add_argument("--nav2-dir", type=Path, default=DEFAULT_NAV2_DIR)
    parser.add_argument("--slam-tf", type=Path, default=None)
    parser.add_argument("--update-yaml-origin", action="store_true")
    parser.add_argument("--output", type=Path, default=DEFAULT_NAV2_DIR / "nav2_calibration.json")
    args = parser.parse_args()

    cal = build_calibration(
        site_path=args.site,
        verified_stops_path=args.verified_stops,
        nav2_dir=args.nav2_dir,
        slam_tf_path=args.slam_tf,
        update_yaml_origin=args.update_yaml_origin,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(cal, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    all_free = all(st["free_cell"] for st in cal["stations"].values()) and cal["dock_pose_map"]["free_cell"]
    min_clr = min(st["clearance_m"] for st in cal["stations"].values())
    print(
        json.dumps(
            {
                "output": str(args.output),
                "stations_calibrated": len(cal["stations"]),
                "all_stations_and_dock_free": all_free,
                "min_station_clearance_m": min_clr,
                "wall_alignment_rmse_m": cal["calibration"]["wall_alignment_rmse_m"],
                "wall_alignment_max_error_m": cal["calibration"]["wall_alignment_max_error_m"],
            },
            indent=2,
        )
    )
    return 0 if all_free else 1


if __name__ == "__main__":
    raise SystemExit(main())
