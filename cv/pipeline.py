"""Zero-cheating industrial CV inspection pipeline for Factory V2/V3 stations.

Entrypoint:
    analyze_station_frame(image_rgb, station_hint=None, site_config=None,
                          thresholds=None, save_annotated_path=None) -> dict

Strictly accepts ONLY an RGB uint8 camera frame + static calibration/site config
and threshold configuration. Never imports simulator, USD, backend, mission, or
ground-truth providers.
"""

from __future__ import annotations

import time
from typing import Any

import cv2
import numpy as np

from .analog_reader import read_analog_temperature
from .annotator import save_annotated_frame
from .apriltag_align import PanelAlignment, align_station_panel
from .digital_reader import read_digital_instrument
from .quality_gate import compute_frame_quality, enforce_quality_gate, make_rejected_reading
from .station_spec import evaluate_threshold, get_station_instruments

__all__ = ["analyze_station_frame", "evaluate_threshold"]


def _panel_not_found_readings(
    station_id: str,
    site_config: dict[str, Any] | None,
) -> list[dict[str, Any]]:
    specs = get_station_instruments(station_id if station_id != "UNKNOWN" else None, site_config)
    return [
        make_rejected_reading(
            station_id=station_id,
            instrument_id=f"{station_id}{spec.suffix}",
            instrument_type=spec.instrument_type,
            display_kind=spec.display_kind,
            unit=spec.unit,
            read_status="not_found",
            error="panel_not_found",
            bbox=None,
            confidence=0.0,
        )
        for spec in specs
    ]


def analyze_station_frame(
    image_rgb: np.ndarray,
    station_hint: str | None = None,
    site_config: dict[str, Any] | None = None,
    thresholds: dict[str, Any] | None = None,
    save_annotated_path: str | None = None,
) -> dict[str, Any]:
    """Analyze a single RGB uint8 station camera frame and read all 4 instruments.

    Matches Contract 1 (`docs/contracts/SCENE_AND_CV_CONTRACT.md` §5) JSON schema verbatim.
    """
    t0 = time.perf_counter()

    # Strict input validation
    if (
        not isinstance(image_rgb, np.ndarray)
        or image_rgb.dtype != np.uint8
        or image_rgb.ndim != 3
        or image_rgb.shape[2] != 3
        or min(image_rgb.shape[:2]) < 32
    ):
        st_id = station_hint if station_hint else "UNKNOWN"
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return {
            "station_id": st_id,
            "tag_id": None,
            "tag_detected": False,
            "homography_ok": False,
            "detection_method": "none",
            "processing_ms": round(elapsed_ms, 2),
            "frame_quality": {
                "blur_laplacian": 0.0,
                "overexposed_ratio": 0.0,
                "mean_luma": 0.0,
            },
            "readings": _panel_not_found_readings(st_id, site_config),
            "annotated_image_path": None,
        }

    # 1. Shared grayscale conversion + frame-level quality assessment
    gray = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)
    frame_quality = compute_frame_quality(image_rgb, gray=gray)

    # 2. AprilTag 36h11 detection + projective homography (with housing fallback)
    alignment: PanelAlignment = align_station_panel(
        image_rgb,
        station_hint=station_hint,
        gray=gray,
        blur_laplacian=frame_quality["blur_laplacian"],
    )
    station_id = alignment.station_id or (station_hint if station_hint else "UNKNOWN")

    # 3. Read all 4 station instruments (T, G, H, C)
    readings: list[dict[str, Any]] = []
    if not alignment.homography_ok or alignment.rectified_panel is None:
        readings = _panel_not_found_readings(station_id, site_config)
    else:
        specs = get_station_instruments(station_id, site_config=site_config)
        for spec in specs:
            if spec.display_kind == "analog":
                reading = read_analog_temperature(
                    rectified_panel=alignment.rectified_panel,
                    orig_rgb=image_rgb,
                    H_panel_to_img=alignment.H_panel_to_img,
                    station_id=station_id,
                    spec=spec,
                    backboard_rgb=alignment.backboard_rgb,
                    thresholds=thresholds,
                )
            else:
                reading = read_digital_instrument(
                    rectified_panel=alignment.rectified_panel,
                    orig_rgb=image_rgb,
                    H_panel_to_img=alignment.H_panel_to_img,
                    station_id=station_id,
                    spec=spec,
                    backboard_rgb=alignment.backboard_rgb,
                    thresholds=thresholds,
                )
            readings.append(enforce_quality_gate(reading, thresholds=thresholds))

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    result: dict[str, Any] = {
        "station_id": station_id,
        "tag_id": alignment.tag_id,
        "tag_detected": bool(alignment.tag_detected),
        "homography_ok": bool(alignment.homography_ok),
        "detection_method": str(alignment.detection_method),
        "processing_ms": round(elapsed_ms, 2),
        "frame_quality": frame_quality,
        "readings": readings,
        "annotated_image_path": None,
    }

    if save_annotated_path is not None:
        saved = save_annotated_frame(save_annotated_path, image_rgb, result, alignment=alignment)
        result["annotated_image_path"] = saved

    return result
