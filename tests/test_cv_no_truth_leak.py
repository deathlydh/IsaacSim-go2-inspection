"""Zero-cheating AST & runtime isolation audit for the cv/ package.

Permanently enforces Contract 1 §5:
- NO .py file under cv/ may import omni, pxr, sim, backend, mission (or Isaac/simulator modules).
- NO .py file under cv/ may read evaluation.json or reference TruthProvider.
- Runtime CV modules (pipeline, aligner, readers, quality_gate, annotator, gauge_reader)
  must never import benchmark/evaluation modules.
"""

from __future__ import annotations

import ast
from pathlib import Path
import unittest

import numpy as np

from cv.pipeline import analyze_station_frame

REPO_ROOT = Path(__file__).resolve().parent.parent
CV_DIR = REPO_ROOT / "cv"

FORBIDDEN_IMPORT_ROOTS: frozenset[str] = frozenset(
    {
        "omni",
        "pxr",
        "sim",
        "backend",
        "mission",
        "carb",
        "isaacsim",
        "adapters",
        "tools",
    }
)

FORBIDDEN_IDENTIFIERS: frozenset[str] = frozenset(
    {
        "TruthProvider",
        "truth_provider",
        "InstrumentSimulator",
    }
)

FORBIDDEN_STRING_SUBSTRINGS: tuple[str, ...] = (
    "evaluation.json",
    "TruthProvider",
    "truth_provider",
    "omni.",
    "pxr.",
)

RUNTIME_CV_FILES: frozenset[str] = frozenset(
    {
        "__init__.py",
        "pipeline.py",
        "apriltag_align.py",
        "analog_reader.py",
        "digital_reader.py",
        "quality_gate.py",
        "annotator.py",
        "station_spec.py",
        "gauge_reader.py",
        "read_image.py",
    }
)


def _iter_cv_py_files() -> list[Path]:
    return sorted(CV_DIR.rglob("*.py"))


class CvNoTruthLeakTest(unittest.TestCase):
    def test_cv_package_has_no_forbidden_imports(self) -> None:
        files = _iter_cv_py_files()
        self.assertGreaterEqual(len(files), 7, "Expected V3 CV modules under cv/")

        for path in files:
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        root = alias.name.split(".")[0]
                        self.assertNotIn(
                            root,
                            FORBIDDEN_IMPORT_ROOTS,
                            f"Forbidden import '{alias.name}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                        )
                elif isinstance(node, ast.ImportFrom):
                    if node.module:
                        root = node.module.split(".")[0]
                        self.assertNotIn(
                            root,
                            FORBIDDEN_IMPORT_ROOTS,
                            f"Forbidden from-import '{node.module}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                        )
                elif isinstance(node, ast.Call):
                    # Guard against dynamic __import__ / importlib.import_module of forbidden roots
                    func_name = ""
                    if isinstance(node.func, ast.Name):
                        func_name = node.func.id
                    elif isinstance(node.func, ast.Attribute):
                        func_name = node.func.attr
                    if func_name in ("__import__", "import_module") and node.args:
                        arg0 = node.args[0]
                        if isinstance(arg0, ast.Constant) and isinstance(arg0.value, str):
                            root = arg0.value.split(".")[0]
                            self.assertNotIn(
                                root,
                                FORBIDDEN_IMPORT_ROOTS,
                                f"Forbidden dynamic import '{arg0.value}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                            )

    def test_cv_package_never_references_truth_or_evaluation_json(self) -> None:
        for path in _iter_cv_py_files():
            source = path.read_text(encoding="utf-8")
            tree = ast.parse(source, filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Name):
                    self.assertNotIn(
                        node.id,
                        FORBIDDEN_IDENTIFIERS,
                        f"Forbidden identifier '{node.id}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                    )
                elif isinstance(node, ast.Attribute):
                    self.assertNotIn(
                        node.attr,
                        FORBIDDEN_IDENTIFIERS,
                        f"Forbidden attribute '{node.attr}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                    )
                elif isinstance(node, ast.Constant) and isinstance(node.value, str):
                    for bad in FORBIDDEN_STRING_SUBSTRINGS:
                        self.assertNotIn(
                            bad,
                            node.value,
                            f"Forbidden string literal '{bad}' in {path.relative_to(REPO_ROOT)}:{node.lineno}",
                        )

    def test_runtime_cv_modules_never_import_eval_or_benchmark(self) -> None:
        for fname in RUNTIME_CV_FILES:
            path = CV_DIR / fname
            if not path.exists():
                continue
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        parts = set(alias.name.split("."))
                        self.assertFalse(
                            parts & {"eval", "eval_v3", "tests"},
                            f"Runtime module {fname} must not import {alias.name}",
                        )
                elif isinstance(node, ast.ImportFrom):
                    mod = node.module or ""
                    parts = set(mod.split("."))
                    self.assertFalse(
                        parts & {"eval", "eval_v3", "tests"},
                        f"Runtime module {fname} must not import from {mod}",
                    )
                    for alias in node.names:
                        self.assertNotIn(
                            alias.name,
                            {"eval", "eval_v3"},
                            f"Runtime module {fname} must not import {alias.name}",
                        )

    def test_pipeline_accepts_only_rgb_array_without_truth_metadata(self) -> None:
        blank = np.full((720, 1280, 3), 120, dtype=np.uint8)
        res = analyze_station_frame(blank)
        self.assertFalse(res["tag_detected"])
        self.assertFalse(res["homography_ok"])
        self.assertEqual(len(res["readings"]), 4)
        for r in res["readings"]:
            self.assertIsNone(r["value"])
            self.assertEqual(r["threshold_status"], "unreadable")
            self.assertEqual(r["error"], "panel_not_found")


if __name__ == "__main__":
    unittest.main()
