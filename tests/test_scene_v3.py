"""Comprehensive verification tests for Factory V3 scene, PBR textures, AprilTags, humanoid, and InstrumentSimulator."""

from __future__ import annotations

import ast
import asyncio
import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

import cv2
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(ROOT / "tools/isaac") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools/isaac"))

from humanoid_actor import (  # noqa: E402
    CHARACTER_USD_URL,
    CROSSING_X,
    CROSSING_Y_BLOCK,
    IDLE_ANIM_USD_URL,
    LIDAR_COLLIDER_Z_MAX,
    LIDAR_COLLIDER_Z_MIN,
    NorthAisleCrossingAnimator,
    SKELETON_REL_PATH,
    WALK_ANIM_USD_URL,
    WORKER_HEIGHT_M,
    WORKER_PRIM_PATH,
    set_worker_animation,
)
from sim.instrument_simulator import (  # noqa: E402
    APRILTAG_CORNERS_UV_M,
    InstrumentSimulator,
    STATION_SPECS,
    STATION_TAG_IDS,
    TruthProvider,
    VALID_DEFECTS,
    VALID_MODES,
    classify_threshold,
)


def _try_import_pxr():
    """Import pxr either from current PYTHONPATH or Isaac Sim's offline omni.usd.libs."""
    try:
        from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel
        return Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel
    except ImportError:
        ext_root = Path(r"D:\isaacsim\extscache")
        if ext_root.is_dir():
            matches = sorted(ext_root.glob("omni.usd.libs-*"))
            if matches:
                usd_dir = matches[0]
                if str(usd_dir) not in sys.path:
                    sys.path.insert(0, str(usd_dir))
                bin_dir = usd_dir / "bin"
                if bin_dir.is_dir() and hasattr(os, "add_dll_directory"):
                    os.add_dll_directory(str(bin_dir))
                try:
                    from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel
                    return Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel
                except ImportError:
                    return None
        return None


def _aruco_detector():
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    return cv2.aruco.ArucoDetector(aruco_dict, params)


class TestInstrumentSimulatorAndTruth(unittest.TestCase):
    def test_determinism_and_seed_variation(self):
        sim_a = InstrumentSimulator(seed=101, mode="normal", run_index=2)
        sim_b = InstrumentSimulator(seed=101, mode="normal", run_index=2)
        sim_c = InstrumentSimulator(seed=202, mode="normal", run_index=2)

        self.assertEqual(TruthProvider(sim_a).get_all_truth(), TruthProvider(sim_b).get_all_truth())
        self.assertNotEqual(TruthProvider(sim_a).get_all_truth(), TruthProvider(sim_c).get_all_truth())

        frame_a = sim_a.render_station_frame("P01", yaw_deg=5.0, pitch_deg=-3.0, distance_m=1.85)
        frame_b = sim_b.render_station_frame("P01", yaw_deg=5.0, pitch_deg=-3.0, distance_m=1.85)
        self.assertEqual(frame_a.shape, (720, 1280, 3))
        self.assertEqual(frame_a.dtype, np.uint8)
        self.assertTrue(np.array_equal(frame_a, frame_b))

    def test_all_five_modes_respect_contract_thresholds(self):
        for mode in VALID_MODES:
            sim = InstrumentSimulator(seed=42, mode=mode, run_index=0)
            truth = TruthProvider(sim).get_all_truth()
            self.assertEqual(len(truth), 64)
            statuses = [classify_threshold(item["instrument_type"], item["value"]) for item in truth.values()]
            if mode == "normal":
                self.assertTrue(all(st == "normal" for st in statuses))
            elif mode == "warning":
                self.assertTrue(all(st == "warning" for st in statuses))
            elif mode == "alarm":
                self.assertTrue(all(st == "alarm" for st in statuses))
            elif mode == "mixed":
                self.assertIn("normal", statuses)
                self.assertIn("warning", statuses)
                self.assertIn("alarm", statuses)

    def test_drift_mode_increases_with_run_index(self):
        t0 = TruthProvider(InstrumentSimulator(seed=7, mode="drift", run_index=0)).get_station_truth("P01")
        t4 = TruthProvider(InstrumentSimulator(seed=7, mode="drift", run_index=4)).get_station_truth("P01")
        for inst_id in ("P01T", "P01G", "P01H", "P01C"):
            self.assertGreater(t4[inst_id]["value"], t0[inst_id]["value"])

    def test_defects_and_overrides_truth_contract(self):
        sim = InstrumentSimulator(seed=42, mode="normal", run_index=0, defects={"R01G": "glare"})
        tp = TruthProvider(sim)
        r01 = tp.get_station_truth("R01")
        self.assertFalse(r01["R01G"]["readable"])
        self.assertIsNone(r01["R01G"]["value"])
        self.assertEqual(r01["R01G"]["defect"], "glare")
        self.assertTrue(r01["R01T"]["readable"])
        self.assertIsNotNone(r01["R01T"]["value"])

        # Clear defect and test override
        sim.set_defect("R01G", None)
        sim.set_value_override("R01G", 27.5)
        r01_after = tp.get_station_truth("R01")
        self.assertTrue(r01_after["R01G"]["readable"])
        self.assertIsNone(r01_after["R01G"]["defect"])
        self.assertAlmostEqual(r01_after["R01G"]["value"], 27.5)

        for defect in VALID_DEFECTS:
            sim.set_defect("P02T", defect)
            item = tp.get_station_truth("P02")["P02T"]
            self.assertFalse(item["readable"])
            self.assertIsNone(item["value"])
            self.assertEqual(item["defect"], defect)

        with self.assertRaises(ValueError):
            InstrumentSimulator(mode="bogus")
        with self.assertRaises(ValueError):
            sim.set_defect("R01T", "not_a_defect")
        with self.assertRaises(ValueError):
            sim.render_station_frame("Z99")


class TestRenderedFrameGeometryAndOptics(unittest.TestCase):
    def test_apriltag_detected_on_all_16_stations_and_poses(self):
        sim = InstrumentSimulator(seed=42, mode="mixed", run_index=0)
        det = _aruco_detector()
        for spec in STATION_SPECS:
            img = sim.render_station_frame(spec.station_id, distance_m=1.85)
            corners, ids, _ = det.detectMarkers(img)
            self.assertIsNotNone(ids, f"AprilTag not detected on {spec.station_id}")
            self.assertIn(spec.tag_id, ids.flatten().tolist(), f"Wrong tag on {spec.station_id}: {ids}")

        # Verify detection across yaw, pitch, distance, and lighting variations
        for yaw, pitch, dist, light in (
            (-18.0, 6.0, 1.85, "normal"),
            (18.0, -8.0, 2.25, "challenging"),
            (0.0, 0.0, 1.45, "bright"),
            (10.0, 5.0, 1.90, "normal"),
        ):
            img = sim.render_station_frame("P03", lighting=light, yaw_deg=yaw, pitch_deg=pitch, distance_m=dist)
            corners, ids, _ = det.detectMarkers(img)
            self.assertIsNotNone(ids, f"AprilTag missed at yaw={yaw} pitch={pitch} dist={dist} light={light}")
            self.assertEqual(int(ids[0][0]), STATION_TAG_IDS["P03"])

    def test_rectified_needle_and_digital_contrast(self):
        sim = InstrumentSimulator(seed=42, mode="normal", run_index=0)
        sim.set_value_override("P01T", 60.0)   # exact 12 o'clock (90 deg)
        sim.set_value_override("P01G", 24.5)   # alarm scarlet digits
        sim.set_value_override("P01H", 48.2)   # cyan digits
        sim.set_value_override("P01C", 1250.0) # white digits
        det = _aruco_detector()
        dst_tag = np.array([[840.0 + u * 1000.0, 480.0 - v * 1000.0] for u, v in APRILTAG_CORNERS_UV_M], dtype=np.float32)

        img = sim.render_station_frame("P01", yaw_deg=0.0, pitch_deg=0.0, distance_m=1.85, noise_std=0.5)
        corners, ids, _ = det.detectMarkers(img)
        self.assertEqual(int(ids[0][0]), 9)
        H = cv2.getPerspectiveTransform(corners[0].reshape(4, 2).astype(np.float32), dst_tag)
        rect = cv2.warpPerspective(img, H, (1680, 960))

        # Check temperature needle points straight up (~90 deg for 60.0°C) relative to refined dial center
        tx, ty = int(840 + 565), 480
        roi = rect[ty - 160:ty + 160, tx - 160:tx + 160].astype(np.float32)
        white_mask = (roi.min(axis=2) > 195)
        wy, wx = np.where(white_mask)
        cx_d, cy_d = float(wx.mean()), float(wy.mean())
        self.assertLess(math.hypot(cx_d - 160.0, cy_d - 160.0), 18.0)
        red_score = roi[:, :, 0] - np.maximum(roi[:, :, 1], roi[:, :, 2])
        yy, xx = np.mgrid[0:320, 0:320]
        dx_d, dy_d = xx - cx_d, yy - cy_d
        rr = np.hypot(dx_d, dy_d)
        tip_mask = (rr > 30) & (rr < 108) & (red_score > 110)
        self.assertGreater(int(tip_mask.sum()), 120)
        est_ang = math.degrees(math.atan2(float(np.mean(-dy_d[tip_mask])), float(np.mean(dx_d[tip_mask]))))
        self.assertLess(abs(est_ang - 90.0), 1.5)

        # Check digital screens (G, H, C) have crisp bright digits on dark OLED background
        for u_m, v_m, w_px, h_px in ((-0.575, 0.030, 260, 130), (-0.195, 0.035, 250, 130), (0.185, 0.040, 260, 135)):
            sx, sy = int(840 + u_m * 1000), int(480 - v_m * 1000)
            scr = rect[sy - h_px // 2:sy + h_px // 2, sx - w_px // 2:sx + w_px // 2]
            band = scr[int(h_px * 0.16):int(h_px * 0.78), int(w_px * 0.08):int(w_px * 0.88)]
            luma = band.max(axis=2)
            self.assertLess(float(np.percentile(luma, 25)), 55.0, "OLED background should be dark")
            self.assertGreater(float(np.percentile(luma, 97)), 175.0, "7-segment active digits should be bright")

    def test_defect_visual_signatures(self):
        clean_sim = InstrumentSimulator(seed=42, mode="normal", run_index=0)
        clean_img = clean_sim.render_station_frame("R01", noise_std=0.0)

        det = _aruco_detector()
        dst_tag = np.array([[840.0 + u * 1000.0, 480.0 - v * 1000.0] for u, v in APRILTAG_CORNERS_UV_M], dtype=np.float32)

        def rectify(img):
            c, _, _ = det.detectMarkers(img)
            H = cv2.getPerspectiveTransform(c[0].reshape(4, 2).astype(np.float32), dst_tag)
            return cv2.warpPerspective(img, H, (1680, 960))

        clean_rect = rectify(clean_img)

        # Glare on R01G spikes overexposed pixels
        glare_sim = InstrumentSimulator(seed=42, mode="normal", run_index=0, defects={"R01G": "glare"})
        glare_rect = rectify(glare_sim.render_station_frame("R01", noise_std=0.0))
        gx, gy = int(840 + 185), int(480 - 40)
        g_clean = clean_rect[gy - 67:gy + 67, gx - 130:gx + 130]
        g_glare = glare_rect[gy - 67:gy + 67, gx - 130:gx + 130]
        overexp_clean = float((g_clean.mean(axis=2) > 240).mean())
        overexp_glare = float((g_glare.mean(axis=2) > 240).mean())
        self.assertGreater(overexp_glare, overexp_clean + 0.15)

        # Blur on R01T drops Laplacian sharpness dramatically
        blur_sim = InstrumentSimulator(seed=42, mode="normal", run_index=0, defects={"R01T": "blur"})
        blur_rect = rectify(blur_sim.render_station_frame("R01", noise_std=0.0))
        tx, ty = int(840 + 565), 480
        lap_clean = cv2.Laplacian(cv2.cvtColor(clean_rect[ty - 140:ty + 140, tx - 140:tx + 140], cv2.COLOR_RGB2GRAY), cv2.CV_64F).var()
        lap_blur = cv2.Laplacian(cv2.cvtColor(blur_rect[ty - 140:ty + 140, tx - 140:tx + 140], cv2.COLOR_RGB2GRAY), cv2.CV_64F).var()
        self.assertLess(lap_blur, lap_clean * 0.25)

        # Missing & occluded change ROI strongly
        for defect in ("missing", "occluded", "display_defect"):
            dsim = InstrumentSimulator(seed=42, mode="normal", run_index=0, defects={"R01H": defect})
            drect = rectify(dsim.render_station_frame("R01", noise_std=0.0))
            hx, hy = int(840 - 195), int(480 - 35)
            diff = np.abs(drect[hy - 65:hy + 65, hx - 125:hx + 125].astype(np.float32) -
                          clean_rect[hy - 65:hy + 65, hx - 125:hx + 125].astype(np.float32)).mean()
            self.assertGreater(diff, 12.0, f"Defect {defect} did not visibly alter instrument ROI")


class TestHumanoidCrossingAnimator(unittest.TestCase):
    def test_north_aisle_crossing_trajectory_and_bounds(self):
        self.assertAlmostEqual(WORKER_HEIGHT_M, 1.75)
        self.assertLessEqual(LIDAR_COLLIDER_Z_MIN, 0.20)
        self.assertGreaterEqual(LIDAR_COLLIDER_Z_MAX, 1.70)

        anim = NorthAisleCrossingAnimator(hold_duration_s=10.5, walk_speed_mps=0.85)
        s0 = anim.sample_pose(0.0)
        self.assertAlmostEqual(s0.x, CROSSING_X)
        self.assertFalse(s0.in_corridor)
        self.assertGreater(s0.speed_mps, 0.0)

        # Mid-hold inside corridor at y = 3.78
        s_hold = anim.sample_pose(anim.t_in + 5.0)
        self.assertTrue(s_hold.in_corridor)
        self.assertAlmostEqual(s_hold.y, CROSSING_Y_BLOCK, places=3)
        self.assertEqual(s_hold.speed_mps, 0.0)
        self.assertEqual(s_hold.left_hip_deg, 0.0)

        # After hold + walk-out, exits corridor cleanly
        s_out = anim.sample_pose(anim.t_out_end + 0.5)
        self.assertFalse(s_out.in_corridor)


class TestSceneV3AssetsAndUSD(unittest.TestCase):
    def test_pbr_and_v2_textures_exist_and_tags_decode(self):
        pbr_dir = ROOT / "assets/textures"
        for name in ("concrete_floor", "wall_panel", "brushed_steel", "switchgear",
                     "safety_stripes", "yellow_polymer", "dark_anodized", "rubber"):
            alb = pbr_dir / f"{name}_albedo.png"
            nrm = pbr_dir / f"{name}_normal.png"
            rgh = pbr_dir / f"{name}_roughness.png"
            for p in (alb, nrm, rgh):
                self.assertTrue(p.is_file(), f"Missing PBR map: {p}")
            with Image.open(alb) as im:
                self.assertEqual(im.size, (1024, 1024))

        v2_dir = ROOT / "scenes/textures/v2"
        dial_p = v2_dir / "dial_temperature_wika.png"
        self.assertTrue(dial_p.is_file())
        with Image.open(dial_p) as im:
            self.assertEqual(im.size, (1024, 1024))

        det = _aruco_detector()
        for tag_id in range(1, 17):
            tag_p = v2_dir / f"apriltag_36h11_{tag_id:02d}.png"
            self.assertTrue(tag_p.is_file(), f"Missing AprilTag texture: {tag_p}")
            arr = np.array(Image.open(tag_p).convert("RGB"))
            _, ids, _ = det.detectMarkers(arr)
            self.assertIsNotNone(ids)
            self.assertEqual(int(ids[0][0]), tag_id)

    def test_site_json_contract_and_no_truth_leak(self):
        site = json.loads((ROOT / "sites/factory_v2/site.json").read_text(encoding="utf-8"))
        self.assertEqual(len(site["stations"]), 16)
        self.assertEqual({st["tag_id"] for st in site["stations"]}, set(range(1, 17)))
        for st in site["stations"]:
            self.assertNotIn("value", st)
            self.assertNotIn("truth", st)
            tag = st["apriltag"]
            self.assertEqual(tag["dictionary"], "DICT_APRILTAG_36h11")
            self.assertEqual(tag["inner_size_m"], 0.15)
            self.assertEqual(tag["quiet_zone_size_m"], 0.19)
            self.assertEqual(tag["panel_center_uv_m"], [0.0, -0.345])
        self.assertIn("humanoid_actor", site)
        self.assertFalse(site["humanoid_actor"]["active"])

        # Ensure evaluation.json covers all 72 instruments
        eval_data = json.loads((ROOT / "sites/factory_v2/evaluation.json").read_text(encoding="utf-8"))
        self.assertEqual(len(eval_data["normal"]), 72)
        self.assertEqual(len(eval_data["deviation"]), 72)

    def test_usd_stage_offline_when_pxr_available(self):
        pxr_mods = _try_import_pxr()
        if pxr_mods is None:
            self.skipTest("OpenUSD pxr not available on current Python path")
        Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel = pxr_mods
        stage = Usd.Stage.Open(str(ROOT / "scenes/factory_v2.usda"))
        self.assertIsNotNone(stage)
        # Zero raw Cylinder primitives in our authored scene geometry
        raw_cyls = [
            str(p.GetPath()) for p in stage.Traverse()
            if p.GetTypeName() == "Cylinder"
            and not str(p.GetPath()).startswith("/World/Props/")
            and not str(p.GetPath()).startswith(f"{WORKER_PRIM_PATH}/Character/")
        ]
        self.assertEqual(raw_cyls, [])
        # Worker collider spans LiDAR Z plane
        worker_col = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/LidarCollider")
        self.assertTrue(worker_col and worker_col.HasAPI(UsdPhysics.CollisionAPI))
        # Worker references official NVIDIA construction worker USD and binds Idle/Walk SkelAnimations
        char_prim = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/Character")
        self.assertTrue(char_prim and char_prim.IsValid())
        ref_urls = [
            ref.assetPath
            for spec in char_prim.GetPrimStack()
            for ref in spec.referenceList.GetAddedOrExplicitItems()
        ]
        self.assertIn(CHARACTER_USD_URL, ref_urls)
        idle_anim = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/Animations/Idle")
        walk_anim = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/Animations/Walk")
        self.assertEqual(idle_anim.GetTypeName(), "SkelAnimation")
        self.assertEqual(walk_anim.GetTypeName(), "SkelAnimation")
        self.assertEqual(len(UsdSkel.Animation(idle_anim).GetJointsAttr().Get()), 101)
        self.assertEqual(len(UsdSkel.Animation(walk_anim).GetJointsAttr().Get()), 101)
        self.assertEqual(idle_anim.GetAttribute("inspection:sourceAnimationUrl").Get(), IDLE_ANIM_USD_URL)
        self.assertEqual(walk_anim.GetAttribute("inspection:sourceAnimationUrl").Get(), WALK_ANIM_USD_URL)
        skel_prim = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/{SKELETON_REL_PATH}")
        self.assertTrue(skel_prim and skel_prim.HasAPI(UsdSkel.BindingAPI))
        self.assertEqual(
            [str(p) for p in UsdSkel.BindingAPI(skel_prim).GetAnimationSourceRel().GetTargets()],
            [f"{WORKER_PRIM_PATH}/Animations/Idle"],
        )
        set_worker_animation(stage, "walk")
        self.assertEqual(
            [str(p) for p in UsdSkel.BindingAPI(skel_prim).GetAnimationSourceRel().GetTargets()],
            [f"{WORKER_PRIM_PATH}/Animations/Walk"],
        )
        set_worker_animation(stage, "idle")
        # Ambient DomeLight + ceiling Uplight & CeilingWash contrast between normal and challenging lighting
        world = stage.GetDefaultPrim()
        lset = world.GetVariantSet("lighting")
        lset.SetVariantSelection("normal")
        dome_norm = UsdLux.DomeLight(stage.GetPrimAtPath("/World/Fixtures/AmbientDome")).GetIntensityAttr().Get()
        up_norm = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/Uplight0")).GetIntensityAttr().Get()
        wash_norm = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/CeilingWash0")).GetIntensityAttr().Get()
        lset.SetVariantSelection("challenging")
        dome_chal = UsdLux.DomeLight(stage.GetPrimAtPath("/World/Fixtures/AmbientDome")).GetIntensityAttr().Get()
        up_chal = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/Uplight0")).GetIntensityAttr().Get()
        wash_chal = UsdLux.RectLight(stage.GetPrimAtPath("/World/Fixtures/CeilingWash0")).GetIntensityAttr().Get()
        lset.SetVariantSelection("normal")
        self.assertGreater(dome_norm, dome_chal * 3.0)
        self.assertGreater(up_norm, up_chal * 5.0)
        self.assertGreater(wash_norm, wash_chal * 10.0)
        # Spot-check AprilTag, NeedlePivot, and digital Reading on P01
        self.assertTrue(stage.GetPrimAtPath("/World/Stations/P01/AprilTag"))
        self.assertTrue(stage.GetPrimAtPath("/World/Stations/P01/P01T/NeedlePivot/Needle"))
        self.assertTrue(stage.GetPrimAtPath("/World/Stations/P01/P01G/Reading"))


class TestRealismV31LayoutPTZAndLiveController(unittest.TestCase):
    def test_face_z_128_and_station_xy_invariance(self):
        site = json.loads((ROOT / "sites/factory_v2/site.json").read_text(encoding="utf-8"))
        # Critical invariant: station stops & corridors XY must remain identical for existing Nav2 SLAM map
        expected_stops = {
            "R01": [-14.14, -8.3], "R02": [-14.14, -5.4], "R03": [-14.14, -2.5], "R04": [-14.14, 0.04],
            "E01": [-8.8, 7.12], "E02": [-6.5, 7.12], "E03": [-3.9, 7.12], "E04": [-1.55, 7.12],
            "P01": [-2.85, 3.78], "P02": [-0.85, 3.78], "P03": [1.25, 3.78], "P04": [3.25, 3.78],
            "V01": [13.25, 5.7], "V02": [13.25, 2.4], "V03": [13.25, -1.0], "V04": [13.25, -4.68],
        }
        for st in site["stations"]:
            sid = st["id"]
            self.assertAlmostEqual(st["world_face_center_m"][2], 1.28, places=4)
            self.assertEqual(site["world_waypoints"][sid], expected_stops[sid])
            self.assertAlmostEqual(st["nominal_stop_world"]["x"], expected_stops[sid][0], places=4)
            self.assertAlmostEqual(st["nominal_stop_world"]["y"], expected_stops[sid][1], places=4)
            self.assertEqual(st["camera"]["mount"], "ptz_mast")
            self.assertAlmostEqual(st["camera"]["lens_height_m"], 0.58, places=4)
            self.assertAlmostEqual(st["camera"]["pitch_deg"], 20.0, places=4)
            # AprilTag world center moved up with FACE_Z=1.28
            self.assertAlmostEqual(st["apriltag"]["world_center_m"][2], 1.28 - 0.345, places=4)

        if _try_import_pxr() is not None:
            import factory_v2_layout as layout

            self.assertAlmostEqual(layout.FACE_Z, 1.28, places=4)
            self.assertAlmostEqual(layout.PTZ_LENS_HEIGHT_M, 0.58, places=4)
            self.assertAlmostEqual(layout.PTZ_PITCH_DEG, 20.0, places=4)

    def test_ptz_mast_config_and_pitch_math(self):
        cfg = json.loads((ROOT / "robots/go2_edu.json").read_text(encoding="utf-8"))
        self.assertIn("camera", cfg)
        self.assertEqual(cfg["camera"]["default_mount"], "ptz_mast")
        self.assertAlmostEqual(cfg["camera"]["mounts"]["ptz_mast"]["pitch_deg"], 20.0, places=3)
        self.assertAlmostEqual(cfg["camera"]["mounts"]["ptz_mast"]["lens_height_nominal_m"], 0.58, places=3)
        self.assertAlmostEqual(cfg["camera"]["mounts"]["front"]["pitch_deg"], 0.0, places=3)

        pxr_mods = _try_import_pxr()
        if pxr_mods is None:
            self.skipTest("OpenUSD pxr not available on current Python path")
        Usd, UsdGeom, _UsdLux, UsdPhysics, _UsdShade, _UsdSkel = pxr_mods
        from pxr import Gf
        import go2_camera

        self.assertIn("front", go2_camera.MOUNT_PRESETS)
        self.assertIn("ptz_mast", go2_camera.MOUNT_PRESETS)
        self.assertAlmostEqual(go2_camera.MOUNT_PRESETS["ptz_mast"]["pitch_deg"], 20.0, places=4)
        self.assertEqual(go2_camera.MOUNT_PRESETS["ptz_mast"]["mount_name"], "ptz_mast")

        # Verify quaternion transforms USD camera axes (-Z forward, +Y up, +X right) into robot base frame
        q0 = Gf.Quatd(*go2_camera.camera_orientation_wxyz(0.0))
        self.assertLess((q0.Transform(Gf.Vec3d(0, 0, -1)) - Gf.Vec3d(1, 0, 0)).GetLength(), 1e-6)
        self.assertLess((q0.Transform(Gf.Vec3d(0, 1, 0)) - Gf.Vec3d(0, 0, 1)).GetLength(), 1e-6)
        self.assertLess((q0.Transform(Gf.Vec3d(1, 0, 0)) - Gf.Vec3d(0, -1, 0)).GetLength(), 1e-6)

        q20 = Gf.Quatd(*go2_camera.camera_orientation_wxyz(20.0))
        fwd20 = q20.Transform(Gf.Vec3d(0, 0, -1))
        up20 = q20.Transform(Gf.Vec3d(0, 1, 0))
        right20 = q20.Transform(Gf.Vec3d(1, 0, 0))
        c20, s20 = math.cos(math.radians(20.0)), math.sin(math.radians(20.0))
        self.assertLess((fwd20 - Gf.Vec3d(c20, 0.0, s20)).GetLength(), 1e-6)
        self.assertLess((up20 - Gf.Vec3d(-s20, 0.0, c20)).GetLength(), 1e-6)
        self.assertLess((right20 - Gf.Vec3d(0.0, -1.0, 0.0)).GetLength(), 1e-6)

        # Verify 3D PTZ mast visuals author cleanly with ZERO PhysX colliders and housing strictly behind lens
        mem_stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(mem_stage, "/World/Robot/base/ptz_mast")
        vis = go2_camera.build_ptz_mast_visuals(mem_stage, "/World/Robot/base/ptz_mast", pitch_deg=20.0)
        self.assertTrue(vis and vis.IsValid())
        for p in Usd.PrimRange(vis):
            self.assertFalse(p.HasAPI(UsdPhysics.CollisionAPI), f"PTZ mast visual must not have collider: {p.GetPath()}")
        self.assertTrue(mem_stage.GetPrimAtPath("/World/Robot/base/ptz_mast/Visuals/MastColumn").IsValid())
        self.assertTrue(mem_stage.GetPrimAtPath("/World/Robot/base/ptz_mast/Visuals/CameraHead/LensGlass").IsValid())

    def test_snippet_builders_are_valid_python(self):
        from tools.isaac.live_scene_controller import (
            build_apply_readings_snippet,
            build_worker_patrol_snippet,
        )

        s1 = build_apply_readings_snippet({"P01T": 72.5, "P01G": 14.2}, defects={"P01H": "glare"})
        ast.parse(s1)
        self.assertIn("apply_readings_live", s1)
        self.assertIn("P01T", s1)

        for action in ("start", "stop", "status"):
            s2 = build_worker_patrol_snippet(action, loop=True, hold_s=10.5, park=True)
            ast.parse(s2)
            self.assertIn("live_scene_controller", s2)

        with self.assertRaises(ValueError):
            build_worker_patrol_snippet("invalid_action")

    def test_live_scene_controller_readings_and_worker_offline(self):
        pxr_mods = _try_import_pxr()
        if pxr_mods is None:
            self.skipTest("OpenUSD pxr not available on current Python path")
        Usd, UsdGeom, _UsdLux, _UsdPhysics, UsdShade, UsdSkel = pxr_mods

        from tools.isaac.live_scene_controller import (
            WorkerPatrolController,
            apply_readings_to_stage,
            temperature_to_needle_rotate_x_deg,
        )

        stage = Usd.Stage.Open(str(ROOT / "scenes/factory_v2.usda"))
        self.assertIsNotNone(stage)

        # 1. Test apply_readings_to_stage across all 64 instruments + cache-busting nonce cleanup + defects
        sim = InstrumentSimulator(seed=77, mode="mixed", run_index=0)
        truth = TruthProvider(sim).get_all_truth()
        readings = {k: float(v["value"]) for k, v in truth.items()}
        readings["BAD99"] = 12.3

        with tempfile.TemporaryDirectory() as tmpdir:
            res1 = apply_readings_to_stage(stage, readings, defects={"R01G": "glare", "E02T": "missing"}, live_tex_dir=tmpdir)
            self.assertTrue(res1["ok"])
            self.assertEqual(res1["updated_analog"], 16)
            self.assertEqual(res1["updated_digital"], 48)
            self.assertEqual(res1["missing"], ["BAD99"])
            self.assertEqual(Path(res1["tex_dir"]).resolve(), Path(tmpdir).resolve())

            # Verify NeedlePivot rotation matches P01T reading
            pivot = UsdGeom.Xform(stage.GetPrimAtPath("/World/Stations/P01/P01T/NeedlePivot"))
            rot_ops = [op for op in pivot.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateX]
            self.assertTrue(rot_ops)
            self.assertAlmostEqual(
                float(rot_ops[0].Get()),
                temperature_to_needle_rotate_x_deg(readings["P01T"]),
                places=3,
            )

            # Verify missing defect hid E02T needle
            e02_needle = UsdGeom.Imageable(stage.GetPrimAtPath("/World/Stations/E02/E02T/NeedlePivot/Needle"))
            self.assertEqual(e02_needle.ComputeVisibility(), UsdGeom.Tokens.invisible)

            # Verify digital screen live material bound with cache-busted PNG on disk
            p01g_reading = stage.GetPrimAtPath("/World/Stations/P01/P01G/Reading")
            bound_mat = UsdShade.MaterialBindingAPI(p01g_reading).ComputeBoundMaterial()[0]
            self.assertEqual(str(bound_mat.GetPath()), "/World/Materials/Live_P01G")
            albedo = UsdShade.Shader(stage.GetPrimAtPath("/World/Materials/Live_P01G/AlbedoTex"))
            file1 = albedo.GetInput("file").Get().path
            self.assertTrue(Path(file1).is_file())
            self.assertIn("P01G_", Path(file1).name)

            # Second update must produce a NEW nonce filename and delete the old one, and restore E02T needle
            readings["P01G"] = 28.4
            res2 = apply_readings_to_stage(stage, {"P01G": 28.4, "E02T": 55.0}, defects=None, live_tex_dir=tmpdir)
            self.assertTrue(res2["ok"])
            self.assertEqual(res2["updated_analog"], 1)
            self.assertEqual(res2["updated_digital"], 1)
            file2 = albedo.GetInput("file").Get().path
            self.assertNotEqual(file1, file2)
            self.assertTrue(Path(file2).is_file())
            self.assertFalse(Path(file1).exists())
            self.assertEqual(e02_needle.ComputeVisibility(), UsdGeom.Tokens.inherited)

        # 2. Test WorkerPatrolController offline stepping through Walk -> Idle hold -> Walk -> return -> park
        ctrl = WorkerPatrolController()
        st0 = ctrl.start(stage=stage, loop=True, hold_s=10.5, speed_mps=0.85, attach_kit_stream=False)
        self.assertTrue(st0["ok"] and st0["running"])
        self.assertEqual(st0["phase"], "walk_in")
        self.assertEqual(st0["clip"], "Walk")
        self.assertAlmostEqual(st0["position"][1], 5.15, places=2)

        live_anim = UsdSkel.Animation(stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/Animations/LivePose"))
        self.assertTrue(live_anim.GetPrim().IsValid())
        skel_prim = stage.GetPrimAtPath(f"{WORKER_PRIM_PATH}/{SKELETON_REL_PATH}")
        self.assertEqual(
            [str(p) for p in UsdSkel.BindingAPI(skel_prim).GetAnimationSourceRel().GetTargets()],
            [f"{WORKER_PRIM_PATH}/Animations/LivePose"],
        )
        rots_t0 = list(live_anim.GetRotationsAttr().Get())

        # Step 0.5 s during Walk -> position advances south AND skeletal joint rotations genuinely animate!
        st_walk = ctrl.step_stage(stage, 0.25)
        st_walk = ctrl.step_stage(stage, 0.25)
        self.assertEqual(st_walk["phase"], "walk_in")
        self.assertEqual(st_walk["clip"], "Walk")
        self.assertLess(st_walk["position"][1], 5.0)
        rots_t1 = list(live_anim.GetRotationsAttr().Get())
        self.assertTrue(
            any(abs(a.GetReal() - b.GetReal()) > 1e-3 for a, b in zip(rots_t0, rots_t1)),
            "Walk SkelAnimation joints did not animate between frames",
        )

        # Advance into corridor hold (t_in ~ 1.61 s -> step +2.0 s)
        for _ in range(10):
            st_hold = ctrl.step_stage(stage, 0.20)
        self.assertEqual(st_hold["phase"], "hold")
        self.assertEqual(st_hold["clip"], "Idle")
        self.assertAlmostEqual(st_hold["position"][1], CROSSING_Y_BLOCK, places=2)

        # Advance past hold into walk_out, then walk_return
        for _ in range(55):
            st_out = ctrl.step_stage(stage, 0.20)
        self.assertIn(st_out["phase"], ("walk_out", "walk_return"))
        self.assertEqual(st_out["clip"], "Walk")

        # Stop & park cleanly
        st_stop = ctrl.stop(park=True, stage=stage)
        self.assertTrue(st_stop["ok"] and not st_stop["running"])
        self.assertEqual(st_stop["phase"], "parked")
        self.assertEqual(st_stop["clip"], "Idle")
        self.assertEqual(st_stop["position"], [5.0, 7.6, 0.0])
        # Session LivePose override removed and skeleton cleanly restored to Idle
        self.assertEqual(
            [str(p) for p in UsdSkel.BindingAPI(skel_prim).GetAnimationSourceRel().GetTargets()],
            [f"{WORKER_PRIM_PATH}/Animations/Idle"],
        )

    def test_raised_layout_and_zero_overlap_offline(self):
        pxr_mods = _try_import_pxr()
        if pxr_mods is None:
            self.skipTest("OpenUSD pxr not available on current Python path")
        import check_factory_v2 as cf

        stage, profile = cf.check_scene(ROOT, "factory_v2")
        cf.route_checks(stage, profile)
        cf.check_corner_and_markings(stage)
        cf.check_instruments(stage, profile, False)
        cf.check_humanoid_and_dock(stage, profile)
        cf.check_raised_layout_and_no_overlap(stage, profile)


class TestLiveCameraHttpAndWalkController(unittest.TestCase):
    def test_camera_http_server_endpoints_idempotency_and_clean_stop(self):
        from tools.isaac.live_scene_controller import (
            start_camera_http_server,
            stop_camera_http_server,
        )

        # Ensure clean slate on singleton attr
        stop_camera_http_server()
        try:
            res = start_camera_http_server(port=0, host="127.0.0.1", fps=8.0, quality=82, attach_kit_stream=False)
            self.assertTrue(res["ok"])
            self.assertTrue(res["running"])
            port = res["port"]
            self.assertGreater(port, 0)
            srv = getattr(sys, "_go2_camera_http_server", None)
            self.assertIsNotNone(srv)

            # Idempotent start on same port keeps same singleton
            res_again = start_camera_http_server(port=port, host="127.0.0.1", fps=8.0, quality=82, attach_kit_stream=False)
            self.assertTrue(res_again["ok"])
            self.assertTrue(res_again.get("already_running"))
            self.assertIs(getattr(sys, "_go2_camera_http_server", None), srv)

            # Before first frame: /latest.jpg returns 503, /status returns frames=0, age_s=None
            with self.assertRaises(urllib.error.HTTPError) as ctx_503:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/latest.jpg", timeout=2.0)
            self.assertEqual(ctx_503.exception.code, 503)

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/status", timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                st0 = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(st0["ok"])
                self.assertEqual(st0["port"], port)
                self.assertEqual(st0["frames"], 0)
                self.assertIsNone(st0["age_s"])
                self.assertEqual(st0["width"], 0)
                self.assertEqual(st0["height"], 0)

            # Update frame and verify /latest.jpg 200 image/jpeg + headers + decoded image
            rgb = np.zeros((240, 320, 3), dtype=np.uint8)
            rgb[:, :160] = (20, 110, 240)
            rgb[:, 160:] = (240, 170, 20)
            self.assertTrue(srv.update_frame(rgb))

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/latest.jpg?overlay=0", timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("Content-Type"), "image/jpeg")
                self.assertEqual(resp.headers.get("Cache-Control"), "no-store")
                body = resp.read()
                self.assertEqual(int(resp.headers.get("Content-Length", "0")), len(body))
                self.assertTrue(body.startswith(b"\xff\xd8"))
                dec = np.asarray(Image.open(io.BytesIO(body)).convert("RGB"))
                self.assertEqual(dec.shape, (240, 320, 3))
                self.assertGreater(float(dec[:, :120, 2].mean()), float(dec[:, :120, 0].mean()) + 100.0)
                self.assertGreater(float(dec[:, 200:, 0].mean()), float(dec[:, 200:, 2].mean()) + 100.0)

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/status", timeout=2.0) as resp:
                st1 = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(st1["ok"])
                self.assertEqual(st1["frames"], 1)
                self.assertIsNotNone(st1["age_s"])
                self.assertGreaterEqual(st1["age_s"], 0.0)
                self.assertEqual(st1["width"], 320)
                self.assertEqual(st1["height"], 240)
                self.assertIsInstance(st1["fps"], float)

            # Thread-safe concurrent updates + reads produce zero errors
            errors: list[Exception] = []

            def writer():
                try:
                    for k in range(10):
                        frame = np.full((120, 160, 3), (k * 20, 100, 200), dtype=np.uint8)
                        srv.update_frame(frame)
                        time.sleep(0.005)
                except Exception as exc:
                    errors.append(exc)

            def reader():
                try:
                    for _ in range(10):
                        with urllib.request.urlopen(f"http://127.0.0.1:{port}/latest.jpg", timeout=2.0) as r:
                            self.assertEqual(r.status, 200)
                            self.assertTrue(r.read().startswith(b"\xff\xd8"))
                except Exception as exc:
                    errors.append(exc)

            t_w = threading.Thread(target=writer)
            t_r = threading.Thread(target=reader)
            t_w.start()
            t_r.start()
            t_w.join(timeout=5.0)
            t_r.join(timeout=5.0)
            self.assertEqual(errors, [])

            # Clean stop releases singleton and closes port
            stopped = stop_camera_http_server()
            self.assertTrue(stopped["ok"])
            self.assertTrue(stopped["stopped"])
            self.assertIsNone(getattr(sys, "_go2_camera_http_server", None))
            with self.assertRaises(Exception):
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status", timeout=0.5)
        finally:
            stop_camera_http_server()

    def test_lidar_forward_obstacle_and_world_downsampling(self):
        from tools.isaac.live_scene_controller import (
            _quat_wxyz_to_rot,
            analyze_forward_lidar_obstacle,
            downsample_lidar_sample_world,
        )

        class _FakeLidar:
            def __init__(self):
                self.first = -math.pi
                self.increment = math.tau / 720.0
                self.yaw = 0.0
                self.quat = (1.0, 0.0, 0.0, 0.0)
                self.far = 18.0

        lidar = _FakeLidar()
        ranges = [4.0] * 720
        hits: list[str | None] = ["/World/Structure/Wall"] * 720

        # Ray at angle 0 (forward): index 360 -> put robot self-hit < 0.35 m
        ranges[360] = 0.22
        hits[360] = "/World/Robot/base"
        # Ray at +2 deg: NaN and inf should be ignored
        ranges[364] = math.nan
        ranges[365] = math.inf
        # Ray at +60 deg (index 480, outside ±32°): closer wall at 0.75 m MUST be ignored by forward sector
        ranges[480] = 0.75
        hits[480] = "/World/Structure/SideWall"
        # Ray at +10 deg (index 380, inside ±32°): Worker01 at 0.98 m MUST be detected!
        ranges[380] = 0.98
        hits[380] = "/World/Actors/Worker01/LidarCollider"

        # Robot facing +Y (yaw = +90 deg) at world (2.0, 3.0, 0.5)
        yaw = math.pi / 2.0
        basis = _quat_wxyz_to_rot((math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)))
        sample = (1_000_000_000, (2.0, 3.0, 0.5), ranges, hits, 0.001, basis)

        dist, hit_path = analyze_forward_lidar_obstacle(sample, lidar, half_angle_deg=32.0, min_range_m=0.35)
        self.assertIsNotNone(dist)
        self.assertAlmostEqual(dist, 0.98, places=4)
        self.assertEqual(hit_path, "/World/Actors/Worker01/LidarCollider")

        # Downsample 360° scan into <= 90 world [x, y] points
        pts = downsample_lidar_sample_world(sample, lidar, max_points=90)
        self.assertLessEqual(len(pts), 90)
        self.assertGreaterEqual(len(pts), 80)
        for px, py in pts:
            self.assertTrue(math.isfinite(px) and math.isfinite(py))
            # Radius from origin (2.0, 3.0) must be >= 0.70 m (self-hit at 0.22 m filtered out!)
            self.assertGreaterEqual(math.hypot(px - 2.0, py - 3.0), 0.70)

    def test_live_walk_controller_reach_obstacle_resume_timeout_and_cancel(self):
        from inspection.actions import Pose
        from tools.isaac.live_scene_controller import LiveWalkController, _quat_wxyz_to_rot

        class _SimClock:
            def __init__(self, t0: float = 100.0):
                self.t = t0

            def __call__(self) -> float:
                return self.t

        class _FakeControl:
            def __init__(self, sess):
                self.sess = sess
                self.owner = None
                self.source = "manual"
                self.cancel_requested = False
                self.stop_calls = 0

            def acquire(self, owner, source="route"):
                self.owner = owner
                self.source = source
                self.cancel_requested = False

            def release(self, owner):
                if self.owner is owner:
                    self.owner = None
                    self.source = "manual"

            def stop(self):
                self.stop_calls += 1
                self.sess.command[:] = 0.0

            def cancel(self):
                self.cancel_requested = True
                self.stop()

        class _FakeLidar:
            first = -math.pi
            increment = math.tau / 72.0
            yaw = 0.0
            quat = (1.0, 0.0, 0.0, 0.0)
            far = 18.0

        class _FakeArticulation:
            def __init__(self, state):
                self._st = state

            def is_physics_tensor_entity_valid(self):
                return True

            def get_world_poses(self):
                half = self._st["yaw"] * 0.5
                return (
                    np.array([[self._st["x"], self._st["y"], 0.35]], dtype=np.float64),
                    np.array([[math.cos(half), 0.0, 0.0, math.sin(half)]], dtype=np.float64),
                )

            def get_velocities(self):
                return (
                    np.array([self._st["vx"], self._st["vy"], 0.0], dtype=np.float64),
                    np.array([0.0, 0.0, self._st["wz"]], dtype=np.float64),
                )

        class _FakeSession:
            def __init__(self, state):
                self.state = state
                self.ready = True
                self.failed = False
                self.playing = True
                self.heading_hold = True
                self._heading_target = state["yaw"]
                self.command = np.zeros(3, dtype=np.float32)
                self.control = _FakeControl(self)
                self.runner = type("Runner", (), {"articulation": _FakeArticulation(state)})()
                self.navigation = type("Nav", (), {"lidar": _FakeLidar(), "sample": None, "timeline": None})()

        def set_forward_obstacle(sess, dist_m: float | None):
            ranges = [5.0] * 72
            hits = ["/World/Structure/Wall"] * 72
            if dist_m is not None:
                ranges[36] = float(dist_m)
                hits[36] = "/World/Actors/Worker01/LidarCollider"
            yaw = sess.state["yaw"]
            basis = _quat_wxyz_to_rot((math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)))
            sess.navigation.sample = (1, (sess.state["x"], sess.state["y"], 0.5), ranges, hits, 0.001, basis)

        class _KinematicIO:
            def __init__(self, sess, ctrl, cfg, clk: _SimClock, on_tick=None):
                self.sess = sess
                self.ctrl = ctrl
                self.cfg = cfg
                self.clk = clk
                self.on_tick = on_tick
                self.dt = 0.2

            def pose(self):
                s = self.sess.state
                return Pose(s["x"], s["y"], 0.35, s["yaw"], 0.0)

            def healthy(self):
                return self.sess.ready and not self.sess.failed

            def cancelled(self):
                return self.ctrl.cancel_requested

            def command(self, vx, vy, heading):
                self.sess.command[:] = (vx, vy, 0.0)
                self.sess.state["vx"] = vx
                self.sess.state["vy"] = vy
                # Step robot kinematics smoothly toward target heading & body velocity
                yaw = self.sess.state["yaw"]
                diff = (heading - yaw + math.pi) % (2.0 * math.pi) - math.pi
                step_yaw = max(-0.8, min(0.8, diff))
                new_yaw = (yaw + step_yaw + math.pi) % (2.0 * math.pi) - math.pi
                self.sess.state["yaw"] = new_yaw
                self.sess.state["wz"] = step_yaw / self.dt
                c, s = math.cos(new_yaw), math.sin(new_yaw)
                self.sess.state["x"] += (c * vx - s * vy) * self.dt
                self.sess.state["y"] += (s * vx + c * vy) * self.dt

            def stop(self):
                self.ctrl.stop()
                self.sess.state["vx"] = 0.0
                self.sess.state["vy"] = 0.0
                self.sess.state["wz"] = 0.0

            def acquire(self, owner):
                self.ctrl.acquire(owner)

            def release(self, owner):
                self.ctrl.release(owner)

            def close(self):
                pass

            async def update(self):
                self.clk.t += self.dt
                if self.on_tick is not None:
                    self.on_tick(self.sess, self.clk.t)
                await asyncio.sleep(0)

        async def _run_scenarios():
            # Scenario 1: Normal multi-waypoint walk reaches goal + get_live_state schema & speed (<5 ms)
            clk1 = _SimClock(100.0)
            sess1 = _FakeSession({"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0})
            set_forward_obstacle(sess1, None)
            ctrl1 = LiveWalkController(
                session_provider=lambda: sess1,
                io_factory=lambda s, c, cfg: _KinematicIO(s, c, cfg, clk1),
                clock=clk1,
            )
            t0 = time.perf_counter()
            st_pre = ctrl1.get_live_state()
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            self.assertLess(elapsed_ms, 50.0)  # comfortably sub-ms in steady state
            for key in (
                "ok", "playing", "ready", "x", "y", "yaw_deg", "vx", "vy", "wz",
                "walk_status", "walk_error", "obstacle_detected", "obstacle_distance_m",
                "obstacle_wait_elapsed_s", "camera_http_port", "camera_http_running", "lidar_points_world",
            ):
                self.assertIn(key, st_pre)
            self.assertEqual(st_pre["walk_status"], "idle")

            res1 = ctrl1.start_walk_to([[0.6, 0.0], [1.2, 0.0, 90.0]], max_speed_mps=0.48, pos_tol_m=0.22, yaw_tol_deg=6.0)
            self.assertTrue(res1["ok"])
            self.assertEqual(ctrl1.walk_status, "walking")
            assert ctrl1._task is not None
            await ctrl1._task
            self.assertEqual(ctrl1.walk_status, "reached")
            self.assertEqual(sess1.command.tolist(), [0.0, 0.0, 0.0])
            st_done = ctrl1.get_live_state()
            self.assertAlmostEqual(st_done["x"], 1.2, delta=0.25)
            self.assertAlmostEqual(st_done["yaw_deg"], 90.0, delta=6.0)
            self.assertGreater(len(st_done["lidar_points_world"]), 0)

            # Scenario 2: Obstacle < 1.15 m stops robot -> clears (>= 1.30 m for >= 0.5 s) before 10 s -> resumes & reaches!
            clk2 = _SimClock(200.0)
            sess2 = _FakeSession({"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0})
            set_forward_obstacle(sess2, None)
            saw_waiting = {"flag": False}

            def on_tick_clear(s, t_now):
                if 200.6 <= t_now < 203.0:
                    set_forward_obstacle(s, 0.95)
                else:
                    set_forward_obstacle(s, None)
                if ctrl2.walk_status == "obstacle_waiting":
                    saw_waiting["flag"] = True
                    self.assertEqual(s.command.tolist(), [0.0, 0.0, 0.0])

            ctrl2 = LiveWalkController(
                session_provider=lambda: sess2,
                io_factory=lambda s, c, cfg: _KinematicIO(s, c, cfg, clk2, on_tick=on_tick_clear),
                clock=clk2,
            )
            self.assertTrue(ctrl2.start_walk_to([[1.2, 0.0, 0.0]])["ok"])
            assert ctrl2._task is not None
            await ctrl2._task
            self.assertTrue(saw_waiting["flag"])
            self.assertEqual(ctrl2.walk_status, "reached")
            self.assertFalse(ctrl2.obstacle_detected)
            self.assertEqual(sess2.command.tolist(), [0.0, 0.0, 0.0])

            # Scenario 3: Obstacle < 1.15 m continuously for >= 10.0 s -> blocked_timeout + velocity zeroed!
            clk3 = _SimClock(300.0)
            sess3 = _FakeSession({"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0})
            set_forward_obstacle(sess3, 0.90)
            ctrl3 = LiveWalkController(
                session_provider=lambda: sess3,
                io_factory=lambda s, c, cfg: _KinematicIO(s, c, cfg, clk3),
                clock=clk3,
            )
            self.assertTrue(ctrl3.start_walk_to([[2.5, 0.0, 0.0]])["ok"])
            assert ctrl3._task is not None
            await ctrl3._task
            self.assertEqual(ctrl3.walk_status, "blocked_timeout")
            self.assertTrue(ctrl3.obstacle_detected)
            self.assertGreaterEqual(ctrl3.obstacle_wait_elapsed_s, 10.0)
            self.assertEqual(sess3.command.tolist(), [0.0, 0.0, 0.0])

            # Scenario 4: stop_walk cancels active walk cleanly and zeros velocity
            clk4 = _SimClock(400.0)
            sess4 = _FakeSession({"x": 0.0, "y": 0.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0})
            set_forward_obstacle(sess4, None)
            ctrl4 = LiveWalkController(
                session_provider=lambda: sess4,
                io_factory=lambda s, c, cfg: _KinematicIO(s, c, cfg, clk4),
                clock=clk4,
            )
            self.assertTrue(ctrl4.start_walk_to([[5.0, 0.0, 0.0]])["ok"])
            task4 = ctrl4._task
            assert task4 is not None
            await asyncio.sleep(0)
            stop_res = ctrl4.stop_walk(estop=False)
            self.assertTrue(stop_res["ok"])
            self.assertEqual(stop_res["walk_status"], "cancelled")
            try:
                await task4
            except asyncio.CancelledError:
                pass
            self.assertEqual(ctrl4.walk_status, "cancelled")
            self.assertEqual(sess4.command.tolist(), [0.0, 0.0, 0.0])
            # Calling stop_walk when not walking sets status to idle
            idle_res = ctrl4.stop_walk(estop=False)
            self.assertEqual(idle_res["walk_status"], "idle")

        asyncio.run(_run_scenarios())

    def test_new_kit_snippets_hot_reload_and_start_factory_v2_hook(self):
        from adapters.sim_go2 import TcpKitClient
        from tools.isaac.live_scene_controller import (
            build_camera_http_snippet,
            build_get_live_state_snippet,
            build_start_walk_snippet,
            build_stop_walk_snippet,
        )

        snippets = [
            build_camera_http_snippet("start", port=8765),
            build_camera_http_snippet("stop"),
            build_camera_http_snippet("status"),
            build_start_walk_snippet([[-12.0, -5.4], [-14.14, -5.4, 180.0]]),
            build_stop_walk_snippet(estop=True),
            build_get_live_state_snippet(),
            TcpKitClient.build_camera_http_snippet("start", port=8765),
            TcpKitClient.build_start_walk_snippet([[-14.14, -8.3, 180.0]]),
            TcpKitClient.build_stop_walk_snippet(estop=False),
            TcpKitClient.build_get_live_state_snippet(),
        ]
        for snip in snippets:
            ast.parse(snip)
            self.assertIn("importlib.reload", snip)
            self.assertIn("hasattr(_mod,", snip)

        # Verify start_factory_v2.py compiles with top-level await and auto-starts camera HTTP server 8765
        launcher_src = (ROOT / "tools/isaac/start_factory_v2.py").read_text(encoding="utf-8")
        compile(launcher_src, "start_factory_v2.py", "exec", flags=ast.PyCF_ALLOW_TOP_LEVEL_AWAIT)
        self.assertIn("start_camera_http_server(8765)", launcher_src)
        self.assertIn("carb.log_warn", launcher_src)


if __name__ == "__main__":
    unittest.main()
