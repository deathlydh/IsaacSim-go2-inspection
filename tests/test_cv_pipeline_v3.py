"""Comprehensive test suite for CV Pipeline V3 (Contract 1).

Tests:
- Contract 1 JSON schema & JSON serializability
- Threshold evaluation (normal / warning / alarm / unreadable + custom DB thresholds)
- All 16 stations (R01..V04, tag IDs 1..16, including V03 shifted coordinates)
- Perspective tilts (±20° yaw, ±10° pitch), normal & challenging warm dim lighting
- Analog temperature accuracy & digital 7-segment exact match (incl. digit '1' & edge values)
- All 5 defect classes (glare, occluded, display_defect, missing, blur) & strict Quality Gate invariant
- AprilTag-occluded housing fallback alignment & blank frame panel_not_found handling
- Presentation-grade PNG overlay annotation output
- Held-out >=300-frame benchmark KPI verification
"""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
from PIL import Image

from cv.eval_v3 import render_benchmark_station_frame, run_v3_benchmark
from cv.pipeline import analyze_station_frame, evaluate_threshold
from cv.station_spec import STATION_ORDER, STATION_TO_TAG_ID, VALID_ERROR_CODES


class CvPipelineV3Test(unittest.TestCase):
    def _assert_contract_schema(self, result: dict) -> None:
        # Must be cleanly JSON-serializable (no raw numpy scalars)
        dumped = json.dumps(result, ensure_ascii=False)
        self.assertIsInstance(dumped, str)

        for key in (
            "station_id",
            "tag_id",
            "tag_detected",
            "homography_ok",
            "detection_method",
            "processing_ms",
            "frame_quality",
            "readings",
            "annotated_image_path",
        ):
            self.assertIn(key, result)

        fq = result["frame_quality"]
        for k in ("blur_laplacian", "overexposed_ratio", "mean_luma"):
            self.assertIn(k, fq)
            self.assertIsInstance(fq[k], (int, float))

        self.assertEqual(len(result["readings"]), 4)
        for r in result["readings"]:
            for k in (
                "station_id",
                "instrument_id",
                "instrument_type",
                "display_kind",
                "value",
                "unit",
                "bbox",
                "confidence",
                "read_status",
                "threshold_status",
                "error",
                "diagnostics",
            ):
                self.assertIn(k, r)
            # Strict Quality Gate invariant
            if r["read_status"] == "ok":
                self.assertIsNotNone(r["value"])
                self.assertIsNone(r["error"])
                self.assertIn(r["threshold_status"], ("normal", "warning", "alarm"))
                self.assertGreaterEqual(r["confidence"], 0.65)
            else:
                self.assertIn(r["read_status"], ("unreadable", "not_found"))
                self.assertIsNone(r["value"])
                self.assertEqual(r["threshold_status"], "unreadable")
                self.assertIn(r["error"], VALID_ERROR_CODES)

    def test_evaluate_threshold_defaults_and_custom(self) -> None:
        # Temperature
        self.assertEqual(evaluate_threshold("temperature", 4.9), "alarm")
        self.assertEqual(evaluate_threshold("temperature", 5.0), "warning")
        self.assertEqual(evaluate_threshold("temperature", 14.9), "warning")
        self.assertEqual(evaluate_threshold("temperature", 15.0), "normal")
        self.assertEqual(evaluate_threshold("temperature", 65.0), "normal")
        self.assertEqual(evaluate_threshold("temperature", 65.1), "warning")
        self.assertEqual(evaluate_threshold("temperature", 80.0), "warning")
        self.assertEqual(evaluate_threshold("temperature", 80.1), "alarm")
        # Gas
        self.assertEqual(evaluate_threshold("gas", 0.0), "normal")
        self.assertEqual(evaluate_threshold("gas", 10.0), "normal")
        self.assertEqual(evaluate_threshold("gas", 10.1), "warning")
        self.assertEqual(evaluate_threshold("gas", 20.0), "warning")
        self.assertEqual(evaluate_threshold("gas", 20.1), "alarm")
        # Humidity
        self.assertEqual(evaluate_threshold("humidity", 19.9), "alarm")
        self.assertEqual(evaluate_threshold("humidity", 25.0), "warning")
        self.assertEqual(evaluate_threshold("humidity", 48.2), "normal")
        self.assertEqual(evaluate_threshold("humidity", 70.0), "warning")
        self.assertEqual(evaluate_threshold("humidity", 75.5), "alarm")
        # CO2
        self.assertEqual(evaluate_threshold("carbon_dioxide", 510.0), "normal")
        self.assertEqual(evaluate_threshold("carbon_dioxide", 1000.0), "normal")
        self.assertEqual(evaluate_threshold("carbon_dioxide", 1250.0), "warning")
        self.assertEqual(evaluate_threshold("carbon_dioxide", 1500.0), "warning")
        self.assertEqual(evaluate_threshold("carbon_dioxide", 1800.0), "alarm")
        # Unreadable / invalid
        self.assertEqual(evaluate_threshold("gas", None), "unreadable")
        self.assertEqual(evaluate_threshold("gas", float("nan")), "unreadable")
        # Custom DB-style threshold override
        custom = {
            "gas": {"norm_min": 0.0, "norm_max": 5.0, "warn_min": 0.0, "warn_max": 12.0, "alarm_high": 12.0}
        }
        self.assertEqual(evaluate_threshold("gas", 7.0, thresholds=custom), "warning")
        self.assertEqual(evaluate_threshold("gas", 13.0, thresholds=custom), "alarm")

    def test_all_16_stations_including_v03_identified_from_pixels_only(self) -> None:
        for idx, station_id in enumerate(STATION_ORDER):
            values = {
                "T": 25.0 + idx * 5.0,
                "G": round(1.2 + idx * 1.8, 1),
                "H": round(34.5 + idx * 2.5, 1),
                "C": float(420 + idx * 115),
            }
            frame = render_benchmark_station_frame(
                station_id=station_id,
                values=values,
                yaw_deg=-12.0 if idx % 2 == 0 else 14.0,
                pitch_deg=6.0 if idx % 3 == 0 else -5.0,
                lighting="challenging" if idx % 4 == 3 else "normal",
                seed=700 + idx,
            )
            res = analyze_station_frame(frame, station_hint=None)
            self._assert_contract_schema(res)
            self.assertTrue(res["tag_detected"], f"Tag missed on {station_id}")
            self.assertEqual(res["tag_id"], STATION_TO_TAG_ID[station_id])
            self.assertEqual(res["station_id"], station_id)
            self.assertEqual(res["detection_method"], "apriltag_homography")

            by_suf = {r["instrument_id"][-1]: r for r in res["readings"]}
            self.assertEqual(by_suf["T"]["read_status"], "ok", f"{station_id}T failed: {by_suf['T']}")
            self.assertAlmostEqual(by_suf["T"]["value"], values["T"], delta=1.5)
            for suf in ("G", "H", "C"):
                self.assertEqual(by_suf[suf]["read_status"], "ok", f"{station_id}{suf} failed: {by_suf[suf]}")
                self.assertAlmostEqual(by_suf[suf]["value"], values[suf], delta=0.05 if suf != "C" else 0.5)

    def test_all_five_defect_classes_rejected_with_zero_substitution(self) -> None:
        values = {"T": 62.4, "G": 14.8, "H": 51.2, "C": 840.0}
        for d_idx, defect in enumerate(("glare", "occluded", "display_defect", "missing", "blur")):
            for t_idx, target_suf in enumerate(("T", "G", "H", "C")):
                with self.subTest(defect=defect, target=target_suf):
                    frame = render_benchmark_station_frame(
                        station_id="P01",
                        values=values,
                        defects={target_suf: defect},
                        yaw_deg=8.0,
                        pitch_deg=-4.0,
                        seed=900 + d_idx * 17 + t_idx * 3,
                    )
                    res = analyze_station_frame(frame)
                    self._assert_contract_schema(res)
                    by_suf = {r["instrument_id"][-1]: r for r in res["readings"]}

                    # Defective instrument MUST be refused with value=None
                    bad = by_suf[target_suf]
                    self.assertNotEqual(bad["read_status"], "ok", f"False numeric read on {defect} {target_suf}: {bad}")
                    self.assertIsNone(bad["value"])
                    self.assertEqual(bad["threshold_status"], "unreadable")
                    if defect == "missing":
                        self.assertEqual(bad["read_status"], "not_found")
                        self.assertEqual(bad["error"], "instrument_missing")

                    # Healthy sibling instruments on the same panel should still read accurately!
                    for other_suf in ("T", "G", "H", "C"):
                        if other_suf == target_suf:
                            continue
                        ok_r = by_suf[other_suf]
                        self.assertEqual(ok_r["read_status"], "ok", f"Sibling {other_suf} affected by {defect} on {target_suf}: {ok_r}")

    def test_apriltag_occluded_housing_fallback_and_blank_frame(self) -> None:
        values = {"T": 44.5, "G": 5.6, "H": 48.2, "C": 720.0}
        frame_occ_tag = render_benchmark_station_frame(
            station_id="E02",
            values=values,
            occlude_tag=True,
            yaw_deg=4.0,
            pitch_deg=-2.0,
            seed=321,
        )
        res = analyze_station_frame(frame_occ_tag, station_hint="E02")
        self._assert_contract_schema(res)
        self.assertFalse(res["tag_detected"])
        self.assertTrue(res["homography_ok"])
        self.assertEqual(res["detection_method"], "housing_fallback")
        by_suf = {r["instrument_id"][-1]: r for r in res["readings"]}
        self.assertEqual(by_suf["T"]["read_status"], "ok")
        self.assertAlmostEqual(by_suf["T"]["value"], values["T"], delta=2.0)
        self.assertEqual(by_suf["G"]["read_status"], "ok")
        self.assertAlmostEqual(by_suf["G"]["value"], values["G"], delta=0.05)

        # Completely blank / non-panel frame -> graceful panel_not_found
        wall = np.full((720, 1280, 3), (110, 114, 118), dtype=np.uint8)
        res_wall = analyze_station_frame(wall, station_hint="E02")
        self._assert_contract_schema(res_wall)
        self.assertFalse(res_wall["homography_ok"])
        self.assertEqual(res_wall["detection_method"], "none")
        for r in res_wall["readings"]:
            self.assertEqual(r["read_status"], "not_found")
            self.assertEqual(r["error"], "panel_not_found")

        # Invalid image inputs never crash
        res_bad = analyze_station_frame(None)  # type: ignore[arg-type]
        self._assert_contract_schema(res_bad)
        self.assertFalse(res_bad["homography_ok"])

    def test_annotator_saves_valid_overlay_png(self) -> None:
        values = {"T": 86.5, "G": 14.2, "H": 47.8, "C": 685.0}
        frame = render_benchmark_station_frame(
            station_id="P01",
            values=values,
            defects={"G": "glare"},
            yaw_deg=-10.0,
            pitch_deg=5.0,
            seed=555,
        )
        with tempfile.TemporaryDirectory() as tmp:
            out_png = Path(tmp) / "overlay_P01.png"
            res = analyze_station_frame(frame, save_annotated_path=str(out_png))
            self._assert_contract_schema(res)
            self.assertEqual(res["annotated_image_path"], str(out_png))
            self.assertTrue(out_png.is_file())
            img = Image.open(out_png)
            self.assertEqual(img.size, (1280, 720))
            arr = np.asarray(img)
            # Annotated overlay must visually differ from raw frame
            self.assertGreater(float(np.mean(np.abs(arr.astype(float) - frame.astype(float)))), 0.5)

    def test_held_out_320_frame_benchmark_passes_all_kpi_targets(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            metrics = run_v3_benchmark(
                output_dir=tmp,
                num_frames=320,
                seed=2026,
                save_samples=False,
            )
            ov = metrics["overall"]
            self.assertGreaterEqual(
                ov["readable_accuracy_pct"],
                97.0,
                f"Readable accuracy below 97%: {ov}; failures={metrics['failure_examples'][:8]}",
            )
            self.assertLessEqual(
                ov["analog_nmae_pct"],
                1.2,
                f"Analog nMAE above 1.2%: {ov}",
            )
            self.assertGreaterEqual(
                ov["digital_exact_match_pct"],
                98.0,
                f"Digital exact-match below 98%: {ov}; failures={metrics['failure_examples'][:8]}",
            )
            self.assertLess(
                ov["defective_false_confident_pct"],
                1.0,
                f"False confident reads on defects >= 1%: {ov}; failures={metrics['failure_examples'][:8]}",
            )
            self.assertLess(
                ov["avg_runtime_ms"],
                50.0,
                f"Average CPU runtime >= 50 ms: {ov}",
            )
            self.assertTrue(metrics["all_targets_passed"], f"Targets failed: {metrics['targets_met']}")


if __name__ == "__main__":
    unittest.main()
