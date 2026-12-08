"""Comprehensive verification tests for Factory V3 scene, PBR textures, AprilTags, humanoid, and InstrumentSimulator."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import unittest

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


if __name__ == "__main__":
    unittest.main()
