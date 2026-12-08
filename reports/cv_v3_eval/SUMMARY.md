# CV Pipeline V3 — Held-Out Benchmark Summary

- **Generated (UTC):** `2026-12-08T11:03:32Z`
- **Benchmark size:** `320` frames (`1280` instrument evaluations across all 16 stations `R01..V04`, ±20° yaw, ±10° pitch, normal & challenging lighting, 5 defect classes + AprilTag-occluded fallback)
- **All KPI targets passed:** **YES**

## Headline Metrics vs Targets

| Metric | Result | Target | Status |
|---|---|---|---|
| Readable instrument accuracy | **99.45%** (1082/1088) | ≥ 97.0% | PASS |
| Analog temperature nMAE | **0.274%** (MAE 0.329 °C) | ≤ 1.2% | PASS |
| Digital 7-segment exact match | **99.24%** (786/792) | ≥ 98.0% | PASS |
| False confident reads on defects | **0.000%** (0/192) | < 1.0% | PASS |
| Average CPU runtime | **30.01 ms/frame** (P95 54.42 ms) | < 50.0 ms | PASS |
| AprilTag 36h11 station ID accuracy | **100.00%** (288/288) | — | INFO |
| Housing fallback alignment (tag occluded) | **100.00%** (16/16) | — | INFO |

## Per-Instrument Type Breakdown

| Type | Readable | Accurate | Accuracy | Defective | False Confident |
|---|---|---|---|---|---|
| `temperature` | 296 | 296 | 100.00% | 24 | 0 |
| `gas` | 248 | 248 | 100.00% | 72 | 0 |
| `humidity` | 296 | 295 | 99.66% | 24 | 0 |
| `carbon_dioxide` | 248 | 243 | 97.98% | 72 | 0 |

## Per-Defect Class Rejection Breakdown

| Defect | Total | Rejected | Rejection Rate | False Confident | Exact Error Code Match |
|---|---|---|---|---|---|
| `glare` | 27 | 27 | 100.00% | 0 | 27/27 |
| `occluded` | 22 | 22 | 100.00% | 0 | 13/22 |
| `display_defect` | 26 | 26 | 100.00% | 0 | 16/26 |
| `missing` | 22 | 22 | 100.00% | 0 | 21/22 |
| `blur` | 95 | 95 | 100.00% | 0 | 13/95 |

## Per-Lighting Breakdown

| Lighting | Readable | Accurate | Accuracy | Defective False Confident |
|---|---|---|---|---|
| `normal` | 728 | 725 | 99.59% | 0/128 |
| `challenging` | 360 | 357 | 99.17% | 0/64 |

## Sample Annotated Overlays

- `clean_normal_R01.png`
- `defect_occluded_R04.png`
- `defect_display_defect_E04.png`
- `defect_glare_P04.png`
- `defect_blur_V03.png`
- `tag_occluded_fallback_R03.png`
- `defect_missing_R04.png`
- `challenging_tilt_E01.png`
- `station_V03_V03.png`
