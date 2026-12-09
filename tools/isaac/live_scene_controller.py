"""Live 3D scene controller for Factory V2/V3 inside Isaac Sim 6.1 (port 8227).

Provides non-destructive, zero-reload live USD stage updates without ever stopping
the timeline, reloading the stage, or touching camera render products:

1. Instrument readings sync (`apply_readings_to_stage`, `apply_readings_live`):
   - Rotates analog thermometer `NeedlePivot` prims (`*T`) directly on the session layer.
   - Renders fresh high-res OLED PNGs for digital screens (`*G`, `*H`, `*C`) into
     `scenes/textures/v2/live/<inst_id>_<nonce>.png` (cleaning stale nonce files) and
     binds per-instrument live materials so RTX Hydra reloads the updated digits on the
     very next frame.
   - Handles optional visual defects (`glare`, `blur`, `occluded`, `missing`, `display_defect`).

2. Live humanoid worker patrol (`start_worker_patrol`, `stop_worker_patrol`,
   `get_worker_patrol_status`):
   - Drives `/World/Actors/Worker01` along `NorthAisleCrossingAnimator`
     `(5.0, 5.15) -> (5.0, 3.78) -> hold_s in Idle -> (5.0, 2.05) -> back`.
   - Smoothly samples and SLERP-interpolates the retargeted 50-joint `Walk` and `Idle`
     `UsdSkel.Animation` clips cyclically onto a session-layer `LivePose` `SkelAnimation`
     bound to Worker01's `Skeleton`, so the worker visibly walks and idles indefinitely
     (never frozen at end-of-clip and never in T-pose) regardless of timeline time.
   - Automatically cleans up on `timeline.stop()` and `StageEventType.CLOSING`.

3. Pure-Python snippet builders (`build_apply_readings_snippet`,
   `build_worker_patrol_snippet`) and CLI supporting `isaacsim_send.py` and `TcpKitClient`
   on `127.0.0.1:8227`.
"""

from __future__ import annotations

import argparse
import asyncio
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable, Sequence
import urllib.parse
import uuid

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
ISAAC_DIR = Path(__file__).resolve().parent
for _p in (str(ROOT), str(ISAAC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from PIL import Image, ImageDraw, ImageFilter

from humanoid_actor import (
    CROSSING_X,
    CROSSING_Y_BLOCK,
    CROSSING_Y_END,
    CROSSING_Y_START,
    NorthAisleCrossingAnimator,
    PARKED_XY,
    PARKED_YAW_DEG,
    SKELETON_REL_PATH,
    WORKER_PRIM_PATH,
    _load_retargeted_anims,
)
from sim.instrument_simulator import (
    STATION_BY_ID,
    VALID_DEFECTS,
    render_co2_screen,
    render_gas_screen,
    render_humidity_screen,
    render_temperature_dial,
)

DEFAULT_LIVE_TEX_DIR = ROOT / "scenes/textures/v2/live"
DEFAULT_KIT_HOST = "127.0.0.1"
DEFAULT_KIT_PORT = 8227
DEFAULT_CAMERA_HTTP_HOST = "127.0.0.1"
DEFAULT_CAMERA_HTTP_PORT = 8765

_LIVE_CTRL_REV = 2
_PATROL_SYS_ATTR = "_go2_worker_patrol_controller"
_CAMERA_HTTP_SYS_ATTR = "_go2_camera_http_server"
_WALK_SYS_ATTR = "_go2_live_walk_controller"
_NONCE_COUNTER = 0

_DEFAULT_FALLBACK_VALUE = {
    "T": 42.0,
    "G": 2.0,
    "H": 48.0,
    "C": 600.0,
}

_KIND_BY_SUFFIX = {
    "T": "temperature",
    "G": "gas",
    "H": "humidity",
    "C": "carbon_dioxide",
}


def _next_nonce() -> str:
    global _NONCE_COUNTER
    _NONCE_COUNTER += 1
    return f"{int(time.time() * 1000)}_{_NONCE_COUNTER:04d}_{uuid.uuid4().hex[:6]}"


def _defect_seed(ident: str, defect: str) -> int:
    return int(hashlib.md5(f"{ident}:{defect}".encode("utf-8")).hexdigest()[:8], 16)


def _apply_texture_defect_overlay(img: Image.Image, defect: str, seed: int) -> Image.Image:
    """Apply realistic 2D visual defect effects onto an instrument screen or dial texture."""
    import numpy as np

    if defect == "blur":
        radius = max(8, min(img.width, img.height) // 28)
        return img.filter(ImageFilter.GaussianBlur(radius=radius))

    if defect == "glare":
        w, h = img.size
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        cx, cy = w * 0.52, h * 0.46
        sigma_x, sigma_y = w * 0.28, h * 0.34
        blob = np.exp(-0.5 * (((xx - cx) / sigma_x) ** 2 + ((yy - cy) / sigma_y) ** 2))
        arr = np.asarray(img, dtype=np.float32)
        blended = np.clip(arr + 255.0 * 0.96 * blob[:, :, None], 0.0, 255.0).astype(np.uint8)
        return Image.fromarray(blended, mode="RGB")

    if defect == "occluded":
        out = img.copy()
        draw = ImageDraw.Draw(out)
        w, h = out.size
        # Diagonal industrial hazard tape / mud patch across the display face
        draw.rectangle([int(w * 0.14), int(h * 0.14), int(w * 0.86), int(h * 0.86)], fill=(28, 30, 32))
        for k in range(-4, 12):
            x0 = int(k * w * 0.14)
            draw.polygon(
                [(x0, 0), (x0 + int(w * 0.06), 0), (x0 - int(w * 0.18), h), (x0 - int(w * 0.24), h)],
                fill=(228, 172, 22),
            )
        return out

    if defect == "missing":
        return Image.new("RGB", img.size, (10, 12, 14))

    return img


def _render_digital_image(ident: str, suffix: str, value: float, defect: str | None) -> Image.Image:
    seed = _defect_seed(ident, defect or "none")
    screen_defect = "display_defect" if defect == "display_defect" else None
    if suffix == "G":
        img = render_gas_screen(value, defect=screen_defect, defect_seed=seed)
    elif suffix == "H":
        img = render_humidity_screen(value, defect=screen_defect, defect_seed=seed)
    elif suffix == "C":
        img = render_co2_screen(value, defect=screen_defect, defect_seed=seed)
    else:
        raise ValueError(f"Unsupported digital suffix {suffix!r} for {ident}")
    if defect in ("glare", "blur", "occluded", "missing"):
        img = _apply_texture_defect_overlay(img, defect, seed)
    return img


def _render_defect_dial_image(ident: str, defect: str) -> Image.Image:
    seed = _defect_seed(ident, defect)
    if defect == "display_defect":
        return render_temperature_dial(size_px=1024, with_needle=True, value=0.0, defect="display_defect", defect_seed=seed)
    base = render_temperature_dial(size_px=1024, with_needle=False)
    return _apply_texture_defect_overlay(base, defect, seed)


def _write_cache_busted_png(live_dir: Path, prefix: str, img: Image.Image) -> Path:
    """Save `img` to `<live_dir>/<prefix>_<nonce>.png` and clean older nonce files for `prefix`."""
    live_dir.mkdir(parents=True, exist_ok=True)
    nonce = _next_nonce()
    target = live_dir / f"{prefix}_{nonce}.png"
    img.save(target, format="PNG")
    # Clean older cache-busted files for this instrument (ignore locked files still read by RTX)
    for old in live_dir.glob(f"{prefix}_*.png"):
        if old.name == target.name:
            continue
        try:
            old.unlink()
        except OSError:
            pass
    return target


def _upsert_live_screen_material(
    stage,
    mat_path: str,
    png_path: Path,
    *,
    emissive: bool = True,
    emissive_scale: float = 0.55,
    roughness: float = 0.38,
):
    """Create or update a per-instrument UsdPreviewSurface material pointing at `png_path`."""
    from pxr import Gf, Sdf, UsdShade

    asset = Sdf.AssetPath(png_path.resolve().as_posix())
    mat = UsdShade.Material.Define(stage, mat_path)
    surf = UsdShade.Shader.Define(stage, f"{mat_path}/Surface")
    surf.CreateIdAttr("UsdPreviewSurface")

    reader = UsdShade.Shader.Define(stage, f"{mat_path}/StReader")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    albedo = UsdShade.Shader.Define(stage, f"{mat_path}/AlbedoTex")
    albedo.CreateIdAttr("UsdUVTexture")
    albedo.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(asset)
    albedo.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    albedo.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    albedo.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    albedo.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    albedo.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)

    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(albedo.ConnectableAPI(), "rgb")
    surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)

    if emissive:
        s = float(emissive_scale)
        etex = UsdShade.Shader.Define(stage, f"{mat_path}/EmissiveTex")
        etex.CreateIdAttr("UsdUVTexture")
        etex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(asset)
        etex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        etex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
        etex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        etex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        etex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(s, s, s, 1.0))
        etex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        surf.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(etex.ConnectableAPI(), "rgb")

    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    return mat


def temperature_to_needle_rotate_x_deg(value: float) -> float:
    """Convert temperature in °C [0..120] to Contract 1 `NeedlePivot` `xformOp:rotateX` degrees."""
    val = max(0.0, min(120.0, float(value)))
    return -135.0 + 270.0 * (val / 120.0)


def apply_readings_to_stage(
    stage,
    readings_map: dict[str, float],
    defects: dict[str, str] | None = None,
    live_tex_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Update analog thermometer needles and digital OLED textures directly on an open USD stage.

    Writes overrides exclusively on the stage's session layer (stronger than root variants,
    never dirties `scenes/factory_v2.usda`, never reloads the stage, never touches timeline or
    camera render products).
    """
    from pxr import Usd, UsdGeom, UsdShade

    if stage is None:
        return {
            "ok": False,
            "error": "No USD stage is open",
            "updated_analog": 0,
            "updated_digital": 0,
            "missing": [],
            "tex_dir": str(Path(live_tex_dir) if live_tex_dir else DEFAULT_LIVE_TEX_DIR),
        }

    tex_dir = Path(live_tex_dir).resolve() if live_tex_dir is not None else DEFAULT_LIVE_TEX_DIR.resolve()
    norm_readings: dict[str, float | None] = {}
    for k, v in (readings_map or {}).items():
        ident = str(k).strip().upper()
        norm_readings[ident] = None if v is None else float(v)

    norm_defects: dict[str, str] = {}
    for k, d in (defects or {}).items():
        if d is None:
            continue
        ident = str(k).strip().upper()
        d_str = str(d).strip().lower()
        if d_str not in VALID_DEFECTS:
            raise ValueError(f"Unsupported defect {d!r} for {ident}; expected one of {VALID_DEFECTS}")
        norm_defects[ident] = d_str

    all_ids = sorted(set(norm_readings.keys()) | set(norm_defects.keys()))
    updated_analog = 0
    updated_digital = 0
    missing: list[str] = []

    target_layer = stage.GetSessionLayer() or stage.GetRootLayer()
    default_dial_mat_prim = stage.GetPrimAtPath("/World/Materials/tex_dial_temp_wika")
    default_dial_mat = UsdShade.Material(default_dial_mat_prim) if default_dial_mat_prim and default_dial_mat_prim.IsValid() else None

    with Usd.EditContext(stage, target_layer):
        for ident in all_ids:
            if len(ident) < 4:
                missing.append(ident)
                continue
            station_id = ident[:-1]
            suffix = ident[-1]
            if station_id not in STATION_BY_ID or suffix not in _KIND_BY_SUFFIX:
                missing.append(ident)
                continue

            inst_path = f"/World/Stations/{station_id}/{ident}"
            inst_prim = stage.GetPrimAtPath(inst_path)
            if not inst_prim or not inst_prim.IsValid():
                missing.append(ident)
                continue

            defect = norm_defects.get(ident)
            raw_val = norm_readings.get(ident)
            value = _DEFAULT_FALLBACK_VALUE[suffix] if raw_val is None else float(raw_val)

            if suffix == "T":
                pivot_prim = stage.GetPrimAtPath(f"{inst_path}/NeedlePivot")
                if not pivot_prim or not pivot_prim.IsValid():
                    missing.append(ident)
                    continue
                pivot = UsdGeom.Xform(pivot_prim)
                ops = [op for op in pivot.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateX]
                rot_op = ops[0] if ops else pivot.AddRotateXOp(UsdGeom.XformOp.PrecisionDouble)
                rot_op.Set(float(temperature_to_needle_rotate_x_deg(value)))

                needle_prim = stage.GetPrimAtPath(f"{inst_path}/NeedlePivot/Needle")
                dial_prim = stage.GetPrimAtPath(f"{inst_path}/Dial")
                if needle_prim and needle_prim.IsValid():
                    if defect in ("missing", "display_defect"):
                        UsdGeom.Imageable(needle_prim).MakeInvisible()
                    else:
                        UsdGeom.Imageable(needle_prim).MakeVisible()
                if dial_prim and dial_prim.IsValid():
                    if defect is not None:
                        dial_img = _render_defect_dial_image(ident, defect)
                        dial_png = _write_cache_busted_png(tex_dir, f"{ident}_dial", dial_img)
                        dial_mat = _upsert_live_screen_material(
                            stage,
                            f"/World/Materials/Live_{ident}_Dial",
                            dial_png,
                            emissive=False,
                            roughness=0.62,
                        )
                        UsdShade.MaterialBindingAPI.Apply(dial_prim).Bind(dial_mat)
                    elif default_dial_mat is not None:
                        # Clear any prior live defect dial override
                        UsdShade.MaterialBindingAPI.Apply(dial_prim).Bind(default_dial_mat)
                updated_analog += 1
            else:
                reading_prim = stage.GetPrimAtPath(f"{inst_path}/Reading")
                if not reading_prim or not reading_prim.IsValid():
                    missing.append(ident)
                    continue
                img = _render_digital_image(ident, suffix, value, defect)
                png_path = _write_cache_busted_png(tex_dir, ident, img)
                mat = _upsert_live_screen_material(
                    stage,
                    f"/World/Materials/Live_{ident}",
                    png_path,
                    emissive=(defect != "missing"),
                    emissive_scale=0.55,
                    roughness=0.38,
                )
                UsdShade.MaterialBindingAPI.Apply(reading_prim).Bind(mat)
                updated_digital += 1

    return {
        "ok": True,
        "updated_analog": updated_analog,
        "updated_digital": updated_digital,
        "missing": missing,
        "tex_dir": tex_dir.as_posix(),
    }


def apply_readings_live(
    readings_map: dict[str, float],
    defects: dict[str, str] | None = None,
    live_tex_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Apply instrument readings to the currently open Isaac Sim stage via `omni.usd`."""
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return {
            "ok": False,
            "error": "No USD stage is open in Isaac Sim",
            "updated_analog": 0,
            "updated_digital": 0,
            "missing": [],
            "tex_dir": str(Path(live_tex_dir) if live_tex_dir else DEFAULT_LIVE_TEX_DIR),
        }
    return apply_readings_to_stage(stage, readings_map, defects=defects, live_tex_dir=live_tex_dir)


# ---------------------------------------------------------------------------
# Live Worker01 Skeletal Animation + North Aisle Crossing Patrol Controller
# ---------------------------------------------------------------------------
class _SkelClipSampler:
    """Loads Worker01's retargeted Idle/Walk SkelAnimations and samples them cyclically with SLERP."""

    def __init__(self, stage, worker_path: str = WORKER_PRIM_PATH) -> None:
        from pxr import Gf, UsdSkel, Vt

        self.worker_path = worker_path
        self.fps = float(stage.GetTimeCodesPerSecond() or 24.0)
        self.joints: Any = None
        self.unit_scales: Any = None
        self.clips: dict[str, dict[str, Any]] = {}

        raw_embed = _load_retargeted_anims()
        expected_joints = len(raw_embed["joints"])

        for clip_name in ("Idle", "Walk"):
            prim = stage.GetPrimAtPath(f"{worker_path}/Animations/{clip_name}")
            if prim and prim.IsValid() and prim.GetTypeName() == "SkelAnimation":
                sa = UsdSkel.Animation(prim)
                joints = sa.GetJointsAttr().Get()
                trans_attr = sa.GetTranslationsAttr()
                rots_attr = sa.GetRotationsAttr()
                samples = sorted(set(rots_attr.GetTimeSamples()) | set(trans_attr.GetTimeSamples()))
                if joints and samples and len(joints) >= expected_joints:
                    if self.joints is None:
                        self.joints = Vt.TokenArray(list(joints))
                        self.unit_scales = Vt.Vec3hArray([Gf.Vec3h(1.0, 1.0, 1.0)] * len(joints))
                    frames_t = [float(t) for t in samples]
                    frames_tr = [trans_attr.Get(t) for t in samples]
                    frames_rq = [rots_attr.Get(t) for t in samples]
                    duration_tc = max(1.0, frames_t[-1] - frames_t[0])
                    self.clips[clip_name] = {
                        "t0": frames_t[0],
                        "duration_tc": duration_tc,
                        "times": frames_t,
                        "translations": frames_tr,
                        "rotations": frames_rq,
                    }

        # Fallback to embedded 101-joint retargeted clips from humanoid_actor.py if stage animations
        # lack samples or were built with a smaller legacy joint subset.
        if "Idle" not in self.clips or "Walk" not in self.clips:
            raw = raw_embed
            joints_list = raw["joints"]
            if self.joints is None:
                self.joints = Vt.TokenArray(joints_list)
                self.unit_scales = Vt.Vec3hArray([Gf.Vec3h(1.0, 1.0, 1.0)] * len(joints_list))
            for clip_name, key in (("Idle", "idle"), ("Walk", "walk")):
                if clip_name in self.clips:
                    continue
                cdata = raw[key]
                base_tr = [Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in cdata["base_trans"]]
                frames_t, frames_tr, frames_rq = [], [], []
                for fr in cdata["frames"]:
                    frames_t.append(float(fr["t"]))
                    tr = list(base_tr)
                    hip = fr["hip"]
                    tr[1] = Gf.Vec3f(float(hip[0]), float(hip[1]), float(hip[2]))
                    frames_tr.append(Vt.Vec3fArray(tr))
                    frames_rq.append(
                        Vt.QuatfArray(
                            [Gf.Quatf(float(q[0]), Gf.Vec3f(float(q[1]), float(q[2]), float(q[3]))) for q in fr["q"]]
                        )
                    )
                self.clips[clip_name] = {
                    "t0": frames_t[0],
                    "duration_tc": max(1.0, frames_t[-1] - frames_t[0]),
                    "times": frames_t,
                    "translations": frames_tr,
                    "rotations": frames_rq,
                }

    def sample(self, clip_name: str, clip_time_s: float):
        """Return `(Vt.Vec3fArray translations, Vt.QuatfArray rotations)` at cyclic time `clip_time_s`."""
        from pxr import Gf, Vt

        clip = self.clips.get(clip_name) or self.clips["Idle"]
        times = clip["times"]
        n = len(times)
        if n == 1:
            return clip["translations"][0], clip["rotations"][0]

        tc = clip["t0"] + ((max(0.0, float(clip_time_s)) * self.fps) % clip["duration_tc"])
        # Locate bracketing keyframes [i0, i1]
        i0 = 0
        for idx in range(n - 1):
            if times[idx] <= tc <= times[idx + 1]:
                i0 = idx
                break
            if tc > times[idx + 1]:
                i0 = idx + 1
        i1 = (i0 + 1) % n
        t_a = times[i0]
        t_b = times[i1] if i1 > i0 else (clip["t0"] + clip["duration_tc"])
        span = max(1e-6, t_b - t_a)
        alpha = max(0.0, min(1.0, (tc - t_a) / span))

        tr_a, tr_b = clip["translations"][i0], clip["translations"][i1]
        rq_a, rq_b = clip["rotations"][i0], clip["rotations"][i1]
        out_tr = []
        out_rq = []
        for a_t, b_t, a_q, b_q in zip(tr_a, tr_b, rq_a, rq_b):
            out_tr.append(a_t + (b_t - a_t) * alpha)
            # Shortest-arc hemisphere check before SLERP
            dot = (
                a_q.GetReal() * b_q.GetReal()
                + a_q.GetImaginary()[0] * b_q.GetImaginary()[0]
                + a_q.GetImaginary()[1] * b_q.GetImaginary()[1]
                + a_q.GetImaginary()[2] * b_q.GetImaginary()[2]
            )
            q_end = -b_q if dot < 0.0 else b_q
            out_rq.append(Gf.Slerp(alpha, a_q, q_end))
        return Vt.Vec3fArray(out_tr), Vt.QuatfArray(out_rq)


def _classify_patrol_phase(animator: NorthAisleCrossingAnimator, t_s: float) -> tuple[str, str]:
    """Return `(phase, clip)` for `animator` at elapsed time `t_s`."""
    t = max(0.0, float(t_s))
    if animator.loop and animator.t_return_end > 0.0:
        t = t % animator.t_return_end
    if t <= animator.t_in:
        return "walk_in", "Walk"
    if t <= animator.t_hold_end:
        return "hold", "Idle"
    if t <= animator.t_out_end:
        return "walk_out", "Walk"
    if animator.loop and t <= animator.t_return_end:
        return "walk_return", "Walk"
    return "done", "Idle"


class WorkerPatrolController:
    """Drives `/World/Actors/Worker01` with live cyclic Walk/Idle skeletal animation."""

    def __init__(self, worker_path: str = WORKER_PRIM_PATH) -> None:
        self.worker_path = worker_path
        self.live_anim_path = f"{worker_path}/Animations/LivePose"
        self.skel_path = f"{worker_path}/{SKELETON_REL_PATH}"
        self.running: bool = False
        self.loop: bool = True
        self.hold_s: float = 10.5
        self.speed_mps: float = 0.85
        self.phase: str = "parked"
        self.clip: str = "Idle"
        self.position: list[float] = [float(PARKED_XY[0]), float(PARKED_XY[1]), 0.0]
        self.yaw_deg: float = float(PARKED_YAW_DEG)
        self._animator: NorthAisleCrossingAnimator | None = None
        self._sampler: _SkelClipSampler | None = None
        self._elapsed_s: float = 0.0
        self._clip_time_s: float = 0.0
        self._last_wall_s: float | None = None
        self._update_sub = None
        self._timeline_sub = None
        self._stage_closing_sub = None

    def status(self) -> dict[str, Any]:
        return {
            "ok": True,
            "running": bool(self.running),
            "loop": bool(self.loop),
            "hold_s": float(self.hold_s),
            "phase": str(self.phase),
            "position": [round(float(v), 4) for v in self.position],
            "clip": str(self.clip),
        }

    def _ensure_live_pose_bound(self, stage) -> bool:
        from pxr import Sdf, Usd, UsdSkel

        if self._sampler is None:
            self._sampler = _SkelClipSampler(stage, self.worker_path)
        target_layer = stage.GetSessionLayer() or stage.GetRootLayer()
        with Usd.EditContext(stage, target_layer):
            live_anim = UsdSkel.Animation.Define(stage, self.live_anim_path)
            live_anim.CreateJointsAttr().Set(self._sampler.joints)
            live_anim.CreateScalesAttr().Set(self._sampler.unit_scales)
            skel_prim = stage.OverridePrim(self.skel_path)
            binding = UsdSkel.BindingAPI.Apply(skel_prim)
            binding.CreateAnimationSourceRel().SetTargets([Sdf.Path(self.live_anim_path)])
        return True

    def _release_live_pose_binding(self, stage) -> None:
        """Restore the stage's clean Idle animation variant and remove session LivePose override."""
        from pxr import Sdf, Usd

        if stage is None:
            return
        session_layer = stage.GetSessionLayer()
        worker = stage.GetPrimAtPath(self.worker_path)
        if session_layer is not None:
            with Usd.EditContext(stage, session_layer):
                if session_layer.GetPrimAtPath(self.live_anim_path):
                    stage.RemovePrim(self.live_anim_path)
                skel_spec = session_layer.GetPrimAtPath(self.skel_path)
                if skel_spec is not None:
                    rel_spec = skel_spec.properties.get("skel:animationSource")
                    if rel_spec is not None:
                        skel_spec.RemoveProperty(rel_spec)
        if worker and worker.IsValid() and worker.GetVariantSets().HasVariantSet("animation"):
            with Usd.EditContext(stage, session_layer or stage.GetRootLayer()):
                worker.GetVariantSet("animation").SetVariantSelection("idle")

    def step_stage(self, stage, dt_s: float) -> dict[str, Any]:
        """Advance patrol by `dt_s` seconds and write root pose + live skeletal pose to `stage`."""
        from pxr import Gf, Usd, UsdGeom, UsdSkel

        if stage is None or not self.running or self._animator is None:
            return self.status()

        worker = stage.GetPrimAtPath(self.worker_path)
        if not worker or not worker.IsValid():
            self.running = False
            self.phase = "missing"
            return self.status()

        dt = max(0.0, min(0.25, float(dt_s)))
        self._elapsed_s += dt
        prev_clip = self.clip
        sample = self._animator.sample_pose(self._elapsed_s)
        phase, clip = _classify_patrol_phase(self._animator, self._elapsed_s)
        if clip != prev_clip:
            self._clip_time_s = 0.0
        else:
            self._clip_time_s += dt

        self.phase = phase
        self.clip = clip
        self.position = [float(sample.x), float(sample.y), float(sample.z)]
        self.yaw_deg = float(sample.yaw_deg)

        self._ensure_live_pose_bound(stage)
        tr_arr, rq_arr = self._sampler.sample(clip, self._clip_time_s)

        target_layer = stage.GetSessionLayer() or stage.GetRootLayer()
        with Usd.EditContext(stage, target_layer):
            xf = UsdGeom.XformCommonAPI(worker)
            xf.SetTranslate(Gf.Vec3d(*self.position))
            xf.SetRotate(Gf.Vec3f(0.0, 0.0, self.yaw_deg))
            active_attr = worker.GetAttribute("inspection:active")
            if active_attr:
                active_attr.Set(True)
            anim_attr = worker.GetAttribute("inspection:animation")
            if anim_attr:
                anim_attr.Set("walk" if clip == "Walk" else "idle")

            live_anim = UsdSkel.Animation.Define(stage, self.live_anim_path)
            live_anim.GetTranslationsAttr().Set(tr_arr)
            live_anim.GetRotationsAttr().Set(rq_arr)

        if not self.loop and phase == "done":
            self.running = False
            self._unsubscribe()
        return self.status()

    def _unsubscribe(self) -> None:
        self._update_sub = None
        self._timeline_sub = None
        self._stage_closing_sub = None
        self._last_wall_s = None

    def start(
        self,
        *,
        stage=None,
        loop: bool = True,
        hold_s: float = 10.5,
        speed_mps: float | None = None,
        attach_kit_stream: bool = True,
    ) -> dict[str, Any]:
        self._unsubscribe()
        if stage is None and attach_kit_stream:
            import omni.usd

            stage = omni.usd.get_context().get_stage()
        if stage is None:
            return {
                "ok": False,
                "error": "No USD stage is open",
                "running": False,
                "loop": bool(loop),
                "hold_s": float(hold_s),
                "phase": "no_stage",
                "position": list(self.position),
                "clip": "Idle",
            }
        worker = stage.GetPrimAtPath(self.worker_path)
        if not worker or not worker.IsValid():
            return {
                "ok": False,
                "error": f"Worker prim not found: {self.worker_path}",
                "running": False,
                "loop": bool(loop),
                "hold_s": float(hold_s),
                "phase": "missing",
                "position": list(self.position),
                "clip": "Idle",
            }

        eff_speed = 0.85 if speed_mps is None else max(0.2, float(speed_mps))
        self.loop = bool(loop)
        self.hold_s = max(0.0, float(hold_s))
        self.speed_mps = eff_speed
        self._animator = NorthAisleCrossingAnimator(
            x=CROSSING_X,
            y_start=CROSSING_Y_START,
            y_block=CROSSING_Y_BLOCK,
            y_end=CROSSING_Y_END,
            walk_speed_mps=self.speed_mps,
            hold_duration_s=self.hold_s,
            loop=self.loop,
        )
        self._sampler = _SkelClipSampler(stage, self.worker_path)
        self._elapsed_s = 0.0
        self._clip_time_s = 0.0
        self._last_wall_s = time.monotonic()
        self.running = True
        # Apply initial pose immediately (t=0 -> walk_in at (5.0, 5.15, 0.0), clip="Walk")
        self.step_stage(stage, 0.0)

        if attach_kit_stream:
            self._attach_kit_hooks()
        return self.status()

    def _attach_kit_hooks(self) -> None:
        import carb.eventdispatcher
        import omni.kit.app
        import omni.timeline
        import omni.usd

        app = omni.kit.app.get_app()
        timeline = omni.timeline.get_timeline_interface()
        ctx = omni.usd.get_context()

        def on_update(event) -> None:
            if not self.running:
                return
            now = time.monotonic()
            dt = None
            try:
                payload = getattr(event, "payload", None)
                if payload is not None and "dt" in payload:
                    dt = float(payload["dt"])
            except Exception:
                dt = None
            if dt is None or not math.isfinite(dt) or dt <= 0.0:
                dt = 0.0 if self._last_wall_s is None else (now - self._last_wall_s)
            self._last_wall_s = now
            cur_stage = ctx.get_stage()
            if cur_stage is None:
                self.stop(park=False, stage=None)
                return
            self.step_stage(cur_stage, dt)

        def on_timeline_event(event) -> None:
            try:
                if event.type == int(omni.timeline.TimelineEventType.STOP):
                    self.stop(park=True)
            except Exception:
                pass

        def on_stage_closing(_event) -> None:
            # Stage is tearing down: release hooks without mutating closing stage prims
            self.running = False
            self._unsubscribe()
            self._sampler = None
            self.phase = "stopped"
            self.clip = "Idle"

        self._update_sub = app.get_update_event_stream().create_subscription_to_pop(
            on_update, name="go2.live_scene.worker_patrol"
        )
        self._timeline_sub = timeline.get_timeline_event_stream().create_subscription_to_pop(
            on_timeline_event, name="go2.live_scene.worker_patrol.timeline"
        )
        self._stage_closing_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=ctx.stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=on_stage_closing,
            observer_name="go2.live_scene.worker_patrol.stage_closing",
        )

    def stop(self, *, park: bool = True, stage=None) -> dict[str, Any]:
        from pxr import Gf, Usd, UsdGeom

        self.running = False
        self._unsubscribe()
        if stage is None:
            try:
                import omni.usd

                stage = omni.usd.get_context().get_stage()
            except Exception:
                stage = None

        self.clip = "Idle"
        if stage is not None:
            worker = stage.GetPrimAtPath(self.worker_path)
            if worker and worker.IsValid():
                target_layer = stage.GetSessionLayer() or stage.GetRootLayer()
                if park:
                    self.position = [float(PARKED_XY[0]), float(PARKED_XY[1]), 0.0]
                    self.yaw_deg = float(PARKED_YAW_DEG)
                    self.phase = "parked"
                else:
                    self.phase = "stopped"
                with Usd.EditContext(stage, target_layer):
                    if park:
                        xf = UsdGeom.XformCommonAPI(worker)
                        xf.SetTranslate(Gf.Vec3d(*self.position))
                        xf.SetRotate(Gf.Vec3f(0.0, 0.0, self.yaw_deg))
                        active_attr = worker.GetAttribute("inspection:active")
                        if active_attr:
                            active_attr.Set(False)
                    anim_attr = worker.GetAttribute("inspection:animation")
                    if anim_attr:
                        anim_attr.Set("idle")
                self._release_live_pose_binding(stage)
        else:
            self.phase = "parked" if park else "stopped"
        self._sampler = None
        return self.status()


def _get_patrol_controller() -> WorkerPatrolController:
    ctrl = getattr(sys, _PATROL_SYS_ATTR, None)
    if ctrl is None or not (
        callable(getattr(ctrl, "start", None))
        and callable(getattr(ctrl, "stop", None))
        and callable(getattr(ctrl, "status", None))
    ):
        ctrl = WorkerPatrolController()
        setattr(sys, _PATROL_SYS_ATTR, ctrl)
    return ctrl


def start_worker_patrol(
    loop: bool = True,
    hold_s: float = 10.5,
    speed_mps: float | None = None,
) -> dict[str, Any]:
    """Start (or restart) Worker01's live skeletal north-aisle patrol in Isaac Sim."""
    return _get_patrol_controller().start(loop=loop, hold_s=hold_s, speed_mps=speed_mps, attach_kit_stream=True)


def stop_worker_patrol(park: bool = True) -> dict[str, Any]:
    """Stop Worker01's live patrol and optionally return it to its parked alcove."""
    return _get_patrol_controller().stop(park=park)


def get_worker_patrol_status() -> dict[str, Any]:
    """Return current JSON-serializable Worker01 patrol status."""
    return _get_patrol_controller().status()


# ---------------------------------------------------------------------------
# Non-blocking Live PTZ Camera HTTP JPEG Server (port 8765)
# ---------------------------------------------------------------------------
def _encode_rgb_to_jpeg(rgb: np.ndarray, quality: int = 82) -> bytes:
    """Encode an HxWx3 (or RGBA) uint8 RGB array to JPEG bytes using Pillow or OpenCV."""
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] < 3:
        raise ValueError(f"Expected HxWx3 RGB array, got shape={arr.shape}")
    if arr.shape[2] > 3:
        arr = np.ascontiguousarray(arr[:, :, :3])
    q = max(10, min(98, int(quality)))
    try:
        buf = io.BytesIO()
        Image.fromarray(arr, mode="RGB").save(buf, format="JPEG", quality=q)
        return buf.getvalue()
    except Exception:
        import cv2

        ok, enc = cv2.imencode(".jpg", arr[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), q])
        if not ok:
            raise RuntimeError("cv2.imencode failed for RGB frame")
        return enc.tobytes()


def _resolve_live_camera() -> Any:
    """Locate the already-attached Go2 PTZ/front camera strictly read-only (never creates/touches render products)."""
    sess = getattr(sys, "_go2_inspection_session", None)
    if sess is not None:
        cam = getattr(sess, "camera", None)
        if cam is not None and callable(getattr(cam, "get_rgb", None)):
            return cam
        nav = getattr(sess, "navigation", None)
        cb = getattr(nav, "camera_bridge", None) if nav is not None else None
        cb_cam = getattr(cb, "camera", None) if cb is not None else None
        if cb_cam is not None and callable(getattr(cb_cam, "get_rgb", None)):
            return cb_cam
    reg = getattr(sys, "_go2_front_cameras", None)
    if isinstance(reg, dict) and reg:
        for key in ("/World/Robot/base/ptz_mast", "/World/Robot/base/front_camera"):
            cam = reg.get(key)
            if cam is not None and callable(getattr(cam, "get_rgb", None)):
                return cam
        for cam in reg.values():
            if cam is not None and callable(getattr(cam, "get_rgb", None)):
                return cam
    return None


class _ReuseThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class CameraHttpServer:
    """Lightweight daemon HTTP JPEG bridge for Go2's already-attached PTZ camera.

    CLAUDE.md invariant: strictly read-only on `camera.get_rgb()`. NEVER creates,
    pauses, disables, closes, or recreates camera render products or annotators.
    """

    def __init__(
        self,
        *,
        host: str = DEFAULT_CAMERA_HTTP_HOST,
        port: int = DEFAULT_CAMERA_HTTP_PORT,
        fps: float = 8.0,
        quality: int = 82,
        camera_provider: Callable[[], Any] | None = None,
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.target_fps = max(0.5, min(30.0, float(fps)))
        self.quality = max(10, min(98, int(quality)))
        self._camera_provider = camera_provider

        self._lock = threading.Lock()
        self._jpeg_bytes: bytes | None = None
        self._width: int = 0
        self._height: int = 0
        self._frames: int = 0
        self._last_frame_ts: float | None = None
        self._measured_fps: float = 0.0
        self._last_poll_ts: float = 0.0
        self._last_render_count: int | None = None

        self._running: bool = False
        self._httpd: _ReuseThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._update_sub = None
        self._stage_closing_sub = None

    @property
    def running(self) -> bool:
        return bool(self._running and self._httpd is not None)

    def status(self) -> dict[str, Any]:
        with self._lock:
            frames = int(self._frames)
            last_ts = self._last_frame_ts
            width = int(self._width)
            height = int(self._height)
            measured = float(self._measured_fps)
        age_s = round(max(0.0, time.monotonic() - last_ts), 3) if last_ts is not None else None
        fps_out = round(measured, 2) if frames >= 2 and measured > 0.0 else round(float(self.target_fps), 2)
        return {
            "ok": True,
            "running": self.running,
            "host": self.host,
            "port": int(self.port),
            "frames": frames,
            "age_s": age_s,
            "width": width,
            "height": height,
            "fps": fps_out,
        }

    def get_latest_jpeg(self) -> bytes | None:
        with self._lock:
            return self._jpeg_bytes

    def update_frame(self, rgb: np.ndarray) -> bool:
        """Encode an RGB uint8 frame to JPEG and store it in the thread-safe buffer."""
        if rgb is None:
            return False
        arr = np.asarray(rgb)
        if arr.ndim != 3 or arr.shape[2] < 3 or arr.shape[0] <= 0 or arr.shape[1] <= 0:
            return False
        jpeg = _encode_rgb_to_jpeg(arr, quality=self.quality)
        now = time.monotonic()
        h, w = int(arr.shape[0]), int(arr.shape[1])
        with self._lock:
            if self._last_frame_ts is not None:
                dt = now - self._last_frame_ts
                if dt > 1e-4:
                    inst_fps = 1.0 / dt
                    self._measured_fps = (
                        inst_fps if self._measured_fps <= 0.0 else (0.7 * self._measured_fps + 0.3 * inst_fps)
                    )
            self._jpeg_bytes = jpeg
            self._width = w
            self._height = h
            self._frames += 1
            self._last_frame_ts = now
        return True

    def poll_camera_once(self, *, now_s: float | None = None, force: bool = False) -> bool:
        """Read-only throttled grab from the live Go2 PTZ camera."""
        if not self._running:
            return False
        now = time.monotonic() if now_s is None else float(now_s)
        min_period = 1.0 / self.target_fps
        if not force and self._last_poll_ts > 0.0 and (now - self._last_poll_ts) < min_period:
            return False
        cam = self._camera_provider() if self._camera_provider is not None else _resolve_live_camera()
        if cam is None or not callable(getattr(cam, "get_rgb", None)):
            return False
        render_count = getattr(cam, "render_count", None)
        if (
            not force
            and render_count is not None
            and self._last_render_count is not None
            and render_count == self._last_render_count
            and self._frames > 0
            and self._last_frame_ts is not None
            and (now - self._last_frame_ts) < 0.5
        ):
            self._last_poll_ts = now
            return False
        try:
            rgb = cam.get_rgb()
        except Exception:
            self._last_poll_ts = now
            return False
        self._last_poll_ts = now
        if rgb is None:
            return False
        ok = self.update_frame(rgb)
        if ok and render_count is not None:
            self._last_render_count = int(render_count)
        return ok

    def _make_handler(self):
        owner = self

        class _CameraRequestHandler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                path = urllib.parse.urlsplit(self.path).path
                try:
                    if path == "/latest.jpg":
                        jpeg = owner.get_latest_jpeg()
                        if jpeg is None:
                            body = json.dumps({"ok": False, "error": "no_frame_yet"}).encode("utf-8")
                            self.send_response(503)
                            self.send_header("Content-Type", "application/json")
                            self.send_header("Cache-Control", "no-store")
                            self.send_header("Content-Length", str(len(body)))
                            self.send_header("Connection", "close")
                            self.end_headers()
                            self.wfile.write(body)
                            return
                        self.send_response(200)
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Cache-Control", "no-store")
                        self.send_header("Content-Length", str(len(jpeg)))
                        self.send_header("Access-Control-Allow-Origin", "*")
                        self.send_header("Connection", "close")
                        self.end_headers()
                        self.wfile.write(jpeg)
                        return

                    if path == "/status":
                        st = owner.status()
                        payload = {
                            "ok": True,
                            "port": st["port"],
                            "frames": st["frames"],
                            "age_s": st["age_s"],
                            "width": st["width"],
                            "height": st["height"],
                            "fps": st["fps"],
                        }
                        body = json.dumps(payload).encode("utf-8")
                        self.send_response(200)
                        self.send_header("Content-Type", "application/json")
                        self.send_header("Cache-Control", "no-store")
                        self.send_header("Content-Length", str(len(body)))
                        self.send_header("Access-Control-Allow-Origin", "*")
                        self.send_header("Connection", "close")
                        self.end_headers()
                        self.wfile.write(body)
                        return

                    body = json.dumps({"ok": False, "error": "not_found"}).encode("utf-8")
                    self.send_response(404)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Connection", "close")
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

        return _CameraRequestHandler

    def _attach_kit_hooks(self) -> None:
        import carb.eventdispatcher
        import omni.kit.app
        import omni.usd

        app = omni.kit.app.get_app()
        ctx = omni.usd.get_context()

        def _on_update(_event) -> None:
            if self._running:
                self.poll_camera_once()

        def _on_stage_closing(_event) -> None:
            # Stop HTTP server and release update subscription; NEVER touch camera render product!
            self.stop()

        self._update_sub = app.get_update_event_stream().create_subscription_to_pop(
            _on_update, name="go2.live_scene.camera_http.update"
        )
        self._stage_closing_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=ctx.stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=_on_stage_closing,
            observer_name="go2.live_scene.camera_http.stage_closing",
        )

    def start(self, *, attach_kit_stream: bool = True) -> dict[str, Any]:
        if self.running:
            st = self.status()
            st["already_running"] = True
            return st
        if attach_kit_stream:
            # Verify Kit runtime is available before binding port so offline tests don't leak sockets.
            try:
                import omni.kit.app  # noqa: F401
                import omni.usd  # noqa: F401
            except ImportError as exc:
                return {
                    "ok": False,
                    "running": False,
                    "port": int(self.port),
                    "error": f"Isaac Sim Kit runtime unavailable: {exc}",
                }
        try:
            httpd = _ReuseThreadingHTTPServer((self.host, self.port), self._make_handler())
        except OSError as exc:
            return {
                "ok": False,
                "running": False,
                "port": int(self.port),
                "error": f"Failed to bind camera HTTP server on {self.host}:{self.port}: {exc}",
            }
        self._httpd = httpd
        self.port = int(httpd.server_address[1])
        self._running = True
        self._thread = threading.Thread(
            target=httpd.serve_forever,
            kwargs={"poll_interval": 0.15},
            name=f"go2-camera-http-{self.port}",
            daemon=True,
        )
        self._thread.start()
        if attach_kit_stream:
            try:
                self._attach_kit_hooks()
            except Exception as exc:
                self.stop()
                return {
                    "ok": False,
                    "running": False,
                    "port": int(self.port),
                    "error": f"Failed to attach Kit update hooks: {exc}",
                }
        # Best-effort immediate first sample so /latest.jpg is warm immediately if camera already rendered
        self.poll_camera_once(force=True)
        st = self.status()
        st["already_running"] = False
        return st

    def stop(self) -> dict[str, Any]:
        was_running = self._running or self._httpd is not None
        self._running = False
        self._update_sub = None
        self._stage_closing_sub = None
        httpd = self._httpd
        self._httpd = None
        if httpd is not None:
            try:
                httpd.shutdown()
            except Exception:
                pass
            try:
                httpd.server_close()
            except Exception:
                pass
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        if getattr(sys, _CAMERA_HTTP_SYS_ATTR, None) is self:
            try:
                delattr(sys, _CAMERA_HTTP_SYS_ATTR)
            except Exception:
                setattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
        return {"ok": True, "running": False, "stopped": bool(was_running), "port": int(self.port)}


def start_camera_http_server(
    port: int = DEFAULT_CAMERA_HTTP_PORT,
    host: str = DEFAULT_CAMERA_HTTP_HOST,
    fps: float = 8.0,
    quality: int = 82,
    *,
    camera_provider: Callable[[], Any] | None = None,
    attach_kit_stream: bool = True,
) -> dict[str, Any]:
    """Start (idempotently) the non-blocking live PTZ camera HTTP JPEG server on `sys._go2_camera_http_server`."""
    existing = getattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
    target_port = int(port)
    if (
        existing is not None
        and getattr(existing, "running", False)
        and str(getattr(existing, "host", "")) == str(host)
        and (target_port == 0 or int(getattr(existing, "port", -1)) == target_port)
        and callable(getattr(existing, "status", None))
    ):
        st = existing.status()
        st["already_running"] = True
        return st

    if existing is not None and callable(getattr(existing, "stop", None)):
        try:
            existing.stop()
        except Exception:
            pass

    srv = CameraHttpServer(
        host=host,
        port=target_port,
        fps=fps,
        quality=quality,
        camera_provider=camera_provider,
    )
    res = srv.start(attach_kit_stream=attach_kit_stream)
    if res.get("ok") and srv.running:
        setattr(sys, _CAMERA_HTTP_SYS_ATTR, srv)
    return res


def stop_camera_http_server() -> dict[str, Any]:
    """Stop the singleton live PTZ camera HTTP server if running (never touches camera render product)."""
    existing = getattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
    if existing is None:
        return {"ok": True, "running": False, "stopped": False, "port": DEFAULT_CAMERA_HTTP_PORT}
    try:
        res = existing.stop() if callable(getattr(existing, "stop", None)) else {"ok": True, "running": False, "stopped": True}
    finally:
        if getattr(sys, _CAMERA_HTTP_SYS_ATTR, None) is existing:
            try:
                delattr(sys, _CAMERA_HTTP_SYS_ATTR)
            except Exception:
                setattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
    return res


def get_camera_http_status() -> dict[str, Any]:
    """Return status dict for the singleton live PTZ camera HTTP server."""
    existing = getattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
    if existing is not None and callable(getattr(existing, "status", None)):
        return existing.status()
    return {
        "ok": True,
        "running": False,
        "host": DEFAULT_CAMERA_HTTP_HOST,
        "port": DEFAULT_CAMERA_HTTP_PORT,
        "frames": 0,
        "age_s": None,
        "width": 0,
        "height": 0,
        "fps": 0.0,
    }


# ---------------------------------------------------------------------------
# PhysX LiDAR Helpers & Live Autonomous Go2 Walk Controller
# ---------------------------------------------------------------------------
def _wrap_rad(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _quat_wxyz_to_rot(wxyz: Sequence[float]) -> np.ndarray:
    w, x, y, z = (float(wxyz[0]), float(wxyz[1]), float(wxyz[2]), float(wxyz[3]))
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _lidar_yaw_rad(lidar: Any) -> float:
    yaw = getattr(lidar, "yaw", None)
    if yaw is not None and math.isfinite(float(yaw)):
        return float(yaw)
    quat = getattr(lidar, "quat", None)
    if quat is not None and len(quat) >= 4:
        w, x, y, z = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return 0.0


def analyze_forward_lidar_obstacle(
    sample: Any,
    lidar: Any,
    *,
    half_angle_deg: float = 32.0,
    min_range_m: float = 0.35,
    max_range_m: float = 6.0,
) -> tuple[float | None, str | None]:
    """Inspect PhysX PlanarLidar `sample` in robot forward sector (±half_angle_deg).

    Ignores robot self-hits (`/World/Robot*` or `< min_range_m`) and invalid/NaN/inf ranges.
    Returns `(closest_distance_m, hit_prim_path)` or `(None, None)`.
    """
    if sample is None or lidar is None:
        return None, None
    try:
        _stamp, _origin, ranges, hits, _cost, _basis = sample
    except (TypeError, ValueError):
        return None, None
    if ranges is None or len(ranges) == 0:
        return None, None

    first = float(getattr(lidar, "first", -math.pi))
    inc = float(getattr(lidar, "increment", math.tau / max(1, len(ranges))))
    yaw_off = _lidar_yaw_rad(lidar)
    half_rad = math.radians(abs(float(half_angle_deg)))
    r_min = float(min_range_m)
    r_max = float(max_range_m)

    best_dist: float | None = None
    best_hit: str | None = None
    n_hits = len(hits) if hits is not None else 0

    for idx, raw_r in enumerate(ranges):
        if raw_r is None:
            continue
        r = float(raw_r)
        if not math.isfinite(r) or r < r_min or r > r_max:
            continue
        bearing = _wrap_rad(first + idx * inc + yaw_off)
        if abs(bearing) > half_rad:
            continue
        hit_path = hits[idx] if idx < n_hits else None
        if isinstance(hit_path, str) and (hit_path == "/World/Robot" or hit_path.startswith("/World/Robot/")):
            continue
        if best_dist is None or r < best_dist:
            best_dist = r
            best_hit = str(hit_path) if hit_path is not None else None

    return best_dist, best_hit


def downsample_lidar_sample_world(
    sample: Any,
    lidar: Any,
    *,
    max_points: int = 90,
    min_range_m: float = 0.20,
    max_range_m: float = 18.0,
) -> list[list[float]]:
    """Project PhysX PlanarLidar `sample` into up to `max_points` `[world_x, world_y]` points (3 decimals)."""
    if sample is None or lidar is None:
        return []
    try:
        _stamp, origin, ranges, hits, _cost, basis = sample
    except (TypeError, ValueError):
        return []
    if ranges is None or len(ranges) == 0:
        return []

    r_arr = np.asarray(ranges, dtype=np.float64).reshape(-1)
    n = int(r_arr.shape[0])
    if n == 0:
        return []

    far = min(float(max_range_m), float(getattr(lidar, "far", max_range_m)))
    valid = np.isfinite(r_arr) & (r_arr >= float(min_range_m)) & (r_arr <= far)
    valid_idx = np.nonzero(valid)[0]
    if valid_idx.size == 0:
        return []

    # Filter out any robot self-hits if hit paths were populated
    if hits is not None and len(hits) >= n:
        keep_mask = np.array(
            [
                not (isinstance(hits[i], str) and (hits[i] == "/World/Robot" or hits[i].startswith("/World/Robot/")))
                for i in valid_idx
            ],
            dtype=bool,
        )
        valid_idx = valid_idx[keep_mask]
        if valid_idx.size == 0:
            return []

    cap = max(1, int(max_points))
    if valid_idx.size > cap:
        pick = np.linspace(0, valid_idx.size - 1, cap, dtype=int)
        valid_idx = valid_idx[pick]

    first = float(getattr(lidar, "first", -math.pi))
    inc = float(getattr(lidar, "increment", math.tau / n))
    quat = getattr(lidar, "quat", (1.0, 0.0, 0.0, 0.0))
    r_lidar = _quat_wxyz_to_rot(quat)
    r_world_lidar = np.asarray(basis, dtype=np.float64) @ r_lidar
    orig = np.asarray(origin, dtype=np.float64).reshape(-1)[:3]

    angles = first + valid_idx.astype(np.float64) * inc
    dirs_local = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    dirs_world = dirs_local @ r_world_lidar.T
    sel_r = r_arr[valid_idx]
    wx = orig[0] + sel_r * dirs_world[:, 0]
    wy = orig[1] + sel_r * dirs_world[:, 1]

    return [[round(float(x), 3), round(float(y), 3)] for x, y in zip(wx, wy)]


def _to_flat_array(value: Any) -> np.ndarray:
    arr = value.numpy() if hasattr(value, "numpy") else value
    return np.asarray(arr, dtype=np.float64).reshape(-1)


def _zero_session_velocity(session: Any, *, cancel_control: bool = False) -> None:
    """Safely zero `session.command` and call `session.control.stop()` / `cancel()`."""
    if session is None:
        return
    ctrl = getattr(session, "control", None)
    if ctrl is not None:
        try:
            if cancel_control and callable(getattr(ctrl, "cancel", None)):
                ctrl.cancel()
            elif callable(getattr(ctrl, "stop", None)):
                ctrl.stop()
        except Exception:
            pass
    cmd = getattr(session, "command", None)
    if cmd is not None:
        try:
            cmd[:] = 0.0
        except Exception:
            pass


def _read_session_pose_and_twist(
    session: Any,
) -> tuple[tuple[float, float, float], tuple[float, float, float], bool, bool]:
    """Read current `(x, y, yaw_deg)`, `(vx, vy, wz)`, `playing`, `ready` strictly read-only (<5 ms)."""
    x, y, yaw_deg = -12.0, -8.3, 90.0
    vx, vy, wz = 0.0, 0.0, 0.0
    playing = False
    ready = False

    # Playing status
    nav = getattr(session, "navigation", None) if session is not None else None
    timeline = getattr(nav, "timeline", None) if nav is not None else None
    if timeline is not None and callable(getattr(timeline, "is_playing", None)):
        try:
            playing = bool(timeline.is_playing())
        except Exception:
            playing = False
    else:
        try:
            import omni.timeline

            playing = bool(omni.timeline.get_timeline_interface().is_playing())
        except Exception:
            playing = bool(getattr(session, "playing", False)) if session is not None else False

    if session is not None:
        ready = bool(getattr(session, "ready", False)) and not bool(getattr(session, "failed", False))
        runner = getattr(session, "runner", None)
        art = getattr(runner, "articulation", None) if runner is not None else None
        art_valid = True
        if art is not None and callable(getattr(art, "is_physics_tensor_entity_valid", None)):
            try:
                art_valid = bool(art.is_physics_tensor_entity_valid())
            except Exception:
                art_valid = False
        if art is None or not art_valid:
            ready = False
        pose_found = False
        if art is not None and art_valid and callable(getattr(art, "get_world_poses", None)):
            try:
                pos_raw, quat_raw = art.get_world_poses()
                p = _to_flat_array(pos_raw)[:3]
                q = _to_flat_array(quat_raw)[:4]
                w, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])
                x, y = float(p[0]), float(p[1])
                yaw_deg = math.degrees(math.atan2(2.0 * (w * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
                pose_found = True

                # Body-frame linear/angular velocity
                basis = _quat_wxyz_to_rot((w, qx, qy, qz))
                if callable(getattr(art, "get_velocities", None)):
                    vels = art.get_velocities()
                    if isinstance(vels, (tuple, list)) and len(vels) == 2:
                        lin_b = basis.T @ _to_flat_array(vels[0])[:3]
                        ang_b = basis.T @ _to_flat_array(vels[1])[:3]
                        vx, vy, wz = float(lin_b[0]), float(lin_b[1]), float(ang_b[2])
                    else:
                        v6 = _to_flat_array(vels)
                        if v6.size >= 6:
                            lin_b = basis.T @ v6[:3]
                            ang_b = basis.T @ v6[3:6]
                            vx, vy, wz = float(lin_b[0]), float(lin_b[1]), float(ang_b[2])
                else:
                    cmd = getattr(session, "command", None)
                    if cmd is not None and len(cmd) >= 3:
                        vx, vy, wz = float(cmd[0]), float(cmd[1]), float(cmd[2])
            except Exception:
                pose_found = False

        if not pose_found:
            # Fallback to USD prim transform if physics tensors aren't active yet
            try:
                import omni.usd
                from pxr import Gf, Usd, UsdGeom

                stage = omni.usd.get_context().get_stage()
                if stage is not None:
                    for path in ("/World/Robot/base", "/World/Robot"):
                        prim = stage.GetPrimAtPath(path)
                        if prim and prim.IsValid():
                            mat = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                            tr = mat.ExtractTranslation()
                            fwd = mat.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0))
                            x, y = float(tr[0]), float(tr[1])
                            yaw_deg = math.degrees(math.atan2(float(fwd[1]), float(fwd[0])))
                            break
            except Exception:
                pass

    return (x, y, yaw_deg), (vx, vy, wz), playing, ready


class _ObstacleBlockedTimeoutError(Exception):
    """Raised internally when a forward obstacle blocks the path continuously for >= timeout."""

    def __init__(self, elapsed_s: float, distance_m: float | None) -> None:
        super().__init__(f"Path blocked for {elapsed_s:.1f}s (obstacle at {distance_m}m)")
        self.elapsed_s = float(elapsed_s)
        self.distance_m = distance_m


class _ObstacleAwareKitIO:
    """Wraps `KitIO` with real-time PhysX LiDAR forward-sector obstacle stop, hysteresis resume, and timeout."""

    def __init__(
        self,
        inner_io: Any,
        controller: "LiveWalkController",
        session: Any,
        *,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._io = inner_io
        self._ctrl = controller
        self._session = session
        self._raw_clock = clock
        self._paused_total_s: float = 0.0
        self._pause_started_at: float | None = None
        self._obstacle_waiting: bool = False
        self._wait_start_s: float | None = None
        self._clear_since_s: float | None = None
        self.blocked_timeout: bool = False

    def pausable_clock(self) -> float:
        now = float(self._raw_clock())
        paused = self._paused_total_s
        if self._pause_started_at is not None:
            paused += max(0.0, now - self._pause_started_at)
        return now - paused

    def _sample_forward_obstacle(self) -> tuple[float | None, str | None]:
        nav = getattr(self._session, "navigation", None)
        if nav is None:
            return None, None
        sample = getattr(nav, "sample", None)
        lidar = getattr(nav, "lidar", None)
        return analyze_forward_lidar_obstacle(
            sample,
            lidar,
            half_angle_deg=self._ctrl.obstacle_half_angle_deg,
            min_range_m=self._ctrl.obstacle_min_range_m,
            max_range_m=6.0,
        )

    def _zero(self) -> None:
        try:
            self._io.stop()
        except Exception:
            pass
        _zero_session_velocity(self._session, cancel_control=False)

    def pose(self):
        return self._io.pose()

    def healthy(self) -> bool:
        return bool(self._io.healthy())

    def cancelled(self) -> bool:
        return bool(self.blocked_timeout or self._ctrl._cancel_flag or self._io.cancelled())

    def stop(self) -> None:
        self._io.stop()

    def acquire(self, owner: Any) -> None:
        if callable(getattr(self._io, "acquire", None)):
            self._io.acquire(owner)

    def release(self, owner: Any) -> None:
        if callable(getattr(self._io, "release", None)):
            self._io.release(owner)

    def close(self) -> None:
        if callable(getattr(self._io, "close", None)):
            self._io.close()

    def control_time(self) -> float:
        if callable(getattr(self._io, "control_time", None)):
            return float(self._io.control_time())
        return self.pausable_clock()

    def command(self, vx: float, vy: float, heading: float) -> None:
        obs_dist, hit_path = self._sample_forward_obstacle()
        moving_forward = math.hypot(float(vx), float(vy)) > 0.02
        is_actor_hit = isinstance(hit_path, str) and "/World/Actors/" in hit_path
        if (
            obs_dist is not None
            and obs_dist < self._ctrl.obstacle_stop_dist_m
            and (moving_forward or is_actor_hit)
        ):
            now = float(self._raw_clock())
            self._zero()
            self._obstacle_waiting = True
            self._wait_start_s = now
            self._clear_since_s = None
            self._pause_started_at = now
            self._ctrl.walk_status = "obstacle_waiting"
            self._ctrl.obstacle_detected = True
            self._ctrl.obstacle_distance_m = round(float(obs_dist), 3)
            self._ctrl.obstacle_wait_elapsed_s = 0.0
            return

        if not self._obstacle_waiting:
            self._ctrl.obstacle_detected = False
            self._ctrl.obstacle_distance_m = None
            self._ctrl.obstacle_wait_elapsed_s = 0.0
        self._io.command(vx, vy, heading)

    async def update(self) -> None:
        if not self._obstacle_waiting:
            await self._io.update()
            return

        # Stay stopped in Kit update loop until path clears (>= 1.30 m for 0.5 s) or blocked >= 10.0 s
        while self._obstacle_waiting:
            self._zero()
            if self.cancelled() or not self.healthy():
                self._finish_pause()
                return

            await self._io.update()

            if self.cancelled() or not self.healthy():
                self._finish_pause()
                return

            now = float(self._raw_clock())
            wait_start = self._wait_start_s if self._wait_start_s is not None else now
            elapsed = max(0.0, now - wait_start)
            obs_dist, _hit = self._sample_forward_obstacle()
            self._ctrl.obstacle_wait_elapsed_s = round(elapsed, 2)

            if obs_dist is None or obs_dist >= self._ctrl.obstacle_clear_dist_m:
                if self._clear_since_s is None:
                    self._clear_since_s = now
                if (now - self._clear_since_s) >= self._ctrl.obstacle_clear_hold_s:
                    # Path cleared cleanly before timeout -> resume walking!
                    self._finish_pause()
                    self._ctrl.walk_status = "walking"
                    self._ctrl.obstacle_detected = False
                    self._ctrl.obstacle_distance_m = None
                    self._ctrl.obstacle_wait_elapsed_s = 0.0
                    return
            else:
                self._clear_since_s = None
                self._ctrl.obstacle_detected = True
                self._ctrl.obstacle_distance_m = round(float(obs_dist), 3)

            if elapsed >= self._ctrl.obstacle_wait_timeout_s:
                self._zero()
                self._finish_pause()
                self.blocked_timeout = True
                self._ctrl.walk_status = "blocked_timeout"
                self._ctrl.obstacle_detected = True
                self._ctrl.obstacle_wait_elapsed_s = round(elapsed, 2)
                if obs_dist is not None:
                    self._ctrl.obstacle_distance_m = round(float(obs_dist), 3)
                return

    def _finish_pause(self) -> None:
        if self._pause_started_at is not None:
            self._paused_total_s += max(0.0, float(self._raw_clock()) - self._pause_started_at)
            self._pause_started_at = None
        self._obstacle_waiting = False
        self._wait_start_s = None
        self._clear_since_s = None


class LiveWalkController:
    """Live autonomous Go2 walk controller running on Kit's asyncio loop using `KitIO` + `approach_pose`."""

    def __init__(
        self,
        *,
        obstacle_stop_dist_m: float = 1.15,
        obstacle_clear_dist_m: float = 1.30,
        obstacle_clear_hold_s: float = 0.5,
        obstacle_wait_timeout_s: float = 10.0,
        obstacle_half_angle_deg: float = 32.0,
        obstacle_min_range_m: float = 0.35,
        session_provider: Callable[[], Any] | None = None,
        io_factory: Callable[[Any, Any, Any], Any] | None = None,
        clock: Callable[[], float] | None = None,
    ) -> None:
        self.obstacle_stop_dist_m = float(obstacle_stop_dist_m)
        self.obstacle_clear_dist_m = float(obstacle_clear_dist_m)
        self.obstacle_clear_hold_s = float(obstacle_clear_hold_s)
        self.obstacle_wait_timeout_s = float(obstacle_wait_timeout_s)
        self.obstacle_half_angle_deg = float(obstacle_half_angle_deg)
        self.obstacle_min_range_m = float(obstacle_min_range_m)

        self._session_provider = session_provider
        self._io_factory = io_factory
        self._clock = clock or time.monotonic

        self.walk_status: str = "idle"
        self.walk_error: str | None = None
        self.obstacle_detected: bool = False
        self.obstacle_distance_m: float | None = None
        self.obstacle_wait_elapsed_s: float = 0.0

        self._task: asyncio.Task[Any] | None = None
        self._run_id: int = 0
        self._cancel_flag: bool = False
        self._active_owner: Any = None
        self._stage_closing_sub = None

    def _resolve_session(self) -> Any:
        if self._session_provider is not None:
            return self._session_provider()
        return getattr(sys, "_go2_inspection_session", None)

    def _ensure_stage_closing_hook(self) -> None:
        if self._stage_closing_sub is not None or self._session_provider is not None:
            return
        try:
            import carb.eventdispatcher
            import omni.usd

            ctx = omni.usd.get_context()

            def _on_stage_closing(_event) -> None:
                self.stop_walk(estop=False)
                self._stage_closing_sub = None

            self._stage_closing_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=ctx.stage_event_name(omni.usd.StageEventType.CLOSING),
                on_event=_on_stage_closing,
                observer_name="go2.live_scene.walk.stage_closing",
            )
        except Exception:
            pass

    @staticmethod
    def _normalize_waypoints(
        waypoints_xy_yaw: Sequence[Sequence[float]],
        start_xy: tuple[float, float],
    ) -> list[tuple[float, float, float]]:
        raw = [list(wp) for wp in waypoints_xy_yaw]
        if not raw:
            raise ValueError("waypoints_xy_yaw must be non-empty")
        pts: list[tuple[float, float, float | None]] = []
        for idx, wp in enumerate(raw):
            if len(wp) < 2:
                raise ValueError(f"Waypoint #{idx} must have at least [x, y]")
            wx, wy = float(wp[0]), float(wp[1])
            wyaw = float(wp[2]) if (len(wp) >= 3 and wp[2] is not None) else None
            if not (math.isfinite(wx) and math.isfinite(wy)) or (wyaw is not None and not math.isfinite(wyaw)):
                raise ValueError(f"Waypoint #{idx} contains non-finite values")
            pts.append((wx, wy, wyaw))

        resolved: list[tuple[float, float, float]] = []
        prev_x, prev_y = float(start_xy[0]), float(start_xy[1])
        for i, (wx, wy, wyaw) in enumerate(pts):
            if wyaw is not None:
                yaw_rad = math.radians(wyaw)
            elif i + 1 < len(pts):
                nx, ny, _ = pts[i + 1]
                dx, dy = nx - wx, ny - wy
                yaw_rad = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else math.atan2(wy - prev_y, wx - prev_x)
            else:
                dx, dy = wx - prev_x, wy - prev_y
                yaw_rad = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-4 else 0.0
            resolved.append((wx, wy, yaw_rad))
            prev_x, prev_y = wx, wy
        return resolved

    def start_walk_to(
        self,
        waypoints_xy_yaw: Sequence[Sequence[float]],
        *,
        max_speed_mps: float = 0.48,
        pos_tol_m: float = 0.22,
        yaw_tol_deg: float = 6.0,
    ) -> dict[str, Any]:
        """Cancel any prior walk and spawn an autonomous `robot_lab` walk task on Kit's asyncio loop."""
        prev_task = self._task
        self.stop_walk(estop=False)

        session = self._resolve_session()
        if session is None:
            self.walk_status = "failed"
            self.walk_error = "No active Go2 session in Isaac Sim"
            return {"ok": False, "walk_status": self.walk_status, "error": self.walk_error}

        (cur_x, cur_y, _cur_yaw), _twist, playing, ready = _read_session_pose_and_twist(session)
        if not playing or not ready:
            self.walk_status = "failed"
            self.walk_error = f"Go2 session not ready for walking (playing={playing}, ready={ready})"
            return {"ok": False, "walk_status": self.walk_status, "error": self.walk_error}

        try:
            resolved_wps = self._normalize_waypoints(waypoints_xy_yaw, (cur_x, cur_y))
        except (TypeError, ValueError) as exc:
            self.walk_status = "failed"
            self.walk_error = str(exc)
            return {"ok": False, "walk_status": self.walk_status, "error": self.walk_error}

        self._ensure_stage_closing_hook()
        self._run_id += 1
        my_run_id = self._run_id
        self._cancel_flag = False
        self.walk_status = "walking"
        self.walk_error = None
        self.obstacle_detected = False
        self.obstacle_distance_m = None
        self.obstacle_wait_elapsed_s = 0.0

        eff_speed = max(0.1, min(0.5, float(max_speed_mps)))
        eff_pos_tol = max(0.05, float(pos_tol_m))
        eff_yaw_tol = max(1.0, float(yaw_tol_deg))

        coro = self._walk_coro(
            my_run_id=my_run_id,
            prev_task=prev_task,
            session=session,
            waypoints=resolved_wps,
            max_speed_mps=eff_speed,
            pos_tol_m=eff_pos_tol,
            yaw_tol_deg=eff_yaw_tol,
        )
        try:
            self._task = asyncio.ensure_future(coro)
        except RuntimeError as exc:
            coro.close()
            self.walk_status = "failed"
            self.walk_error = f"No running asyncio event loop for live walk: {exc}"
            return {"ok": False, "walk_status": self.walk_status, "error": self.walk_error}

        return {
            "ok": True,
            "walk_status": self.walk_status,
            "waypoints_count": len(resolved_wps),
            "target": [round(resolved_wps[-1][0], 3), round(resolved_wps[-1][1], 3), round(math.degrees(resolved_wps[-1][2]), 1)],
        }

    async def _walk_coro(
        self,
        *,
        my_run_id: int,
        prev_task: asyncio.Task[Any] | None,
        session: Any,
        waypoints: list[tuple[float, float, float]],
        max_speed_mps: float,
        pos_tol_m: float,
        yaw_tol_deg: float,
    ) -> None:
        from inspection.actions import MotionConfig, approach_pose

        if prev_task is not None and not prev_task.done():
            try:
                await prev_task
            except (asyncio.CancelledError, Exception):
                pass

        if self._run_id != my_run_id or self._cancel_flag:
            return

        # Ensure CommandControl is installed and not occupied by idle ROS mode
        ctrl = getattr(session, "control", None)
        if ctrl is None and self._io_factory is None:
            import command_control

            ctrl = command_control.install_control(session)
        nav = getattr(session, "navigation", None)
        if ctrl is not None and getattr(ctrl, "owner", None) is not None:
            if nav is not None and getattr(ctrl, "owner", None) is nav and callable(getattr(nav, "set_mode", None)):
                try:
                    nav.set_mode("manual")
                except Exception:
                    pass
            elif getattr(ctrl, "owner", None) is self._active_owner:
                try:
                    ctrl.release(self._active_owner)
                except Exception:
                    pass

        final_cfg = MotionConfig(
            max_speed_mps=max_speed_mps,
            position_tolerance_m=pos_tol_m,
            yaw_tolerance_deg=yaw_tol_deg,
            timeout_s=240.0,
            no_progress_s=35.0,
        )
        transit_cfg = MotionConfig(
            max_speed_mps=max_speed_mps,
            position_tolerance_m=max(pos_tol_m, 0.25),
            yaw_tolerance_deg=max(yaw_tol_deg, 18.0),
            timeout_s=240.0,
            no_progress_s=35.0,
        )

        if self._io_factory is not None:
            inner_io = self._io_factory(session, ctrl, final_cfg)
        else:
            from inspection.adapters.isaac import KitIO

            inner_io = KitIO(session, ctrl, final_cfg)
            inner_io.frame_id = "world"

        wrapped_io = _ObstacleAwareKitIO(inner_io, self, session, clock=self._clock)
        owner = object()
        acquired = False
        try:
            wrapped_io.acquire(owner)
            self._active_owner = owner
            acquired = True

            last_idx = len(waypoints) - 1
            for idx, wp in enumerate(waypoints):
                if self._run_id != my_run_id or self._cancel_flag:
                    if self._run_id == my_run_id:
                        self.walk_status = "cancelled"
                    return
                leg_cfg = final_cfg if idx == last_idx else transit_cfg
                if hasattr(inner_io, "cfg"):
                    inner_io.cfg = leg_cfg
                leg = await approach_pose(wrapped_io, wp, leg_cfg, clock=wrapped_io.pausable_clock)
                if self._run_id != my_run_id:
                    return
                if wrapped_io.blocked_timeout:
                    self.walk_status = "blocked_timeout"
                    self.walk_error = None
                    return
                outcome = leg.get("outcome")
                if outcome == "cancelled" or self._cancel_flag:
                    self.walk_status = "cancelled"
                    self.walk_error = None
                    return
                if outcome != "reached":
                    self.walk_status = "failed"
                    self.walk_error = str(leg.get("error") or outcome or "walk_leg_failed")
                    return

            if self._run_id == my_run_id:
                self.walk_status = "reached"
                self.walk_error = None
                self.obstacle_detected = False
                self.obstacle_distance_m = None
                self.obstacle_wait_elapsed_s = 0.0
        except _ObstacleBlockedTimeoutError:
            if self._run_id == my_run_id:
                self.walk_status = "blocked_timeout"
                self.walk_error = None
        except asyncio.CancelledError:
            if self._run_id == my_run_id:
                self.walk_status = "cancelled"
                self.walk_error = None
        except Exception as exc:
            if self._run_id == my_run_id:
                self.walk_status = "failed"
                self.walk_error = f"{type(exc).__name__}: {exc}"
        finally:
            try:
                wrapped_io.stop()
            except Exception:
                pass
            _zero_session_velocity(session, cancel_control=False)
            if acquired and ctrl is not None and getattr(ctrl, "owner", None) is owner:
                try:
                    wrapped_io.release(owner)
                except Exception:
                    pass
            if self._active_owner is owner:
                self._active_owner = None
            try:
                wrapped_io.close()
            except Exception:
                pass
            if self._run_id == my_run_id:
                self._task = None

    def stop_walk(self, *, estop: bool = False) -> dict[str, Any]:
        """Immediately cancel any active walk task and zero robot velocity."""
        task = self._task
        was_walking = (
            (task is not None and not task.done())
            or self.walk_status in ("walking", "obstacle_waiting")
        )
        self._cancel_flag = True
        if task is not None and not task.done():
            task.cancel()
        self._task = None

        session = self._resolve_session()
        _zero_session_velocity(session, cancel_control=True)

        if was_walking or estop:
            self.walk_status = "cancelled"
        else:
            self.walk_status = "idle"
        self.walk_error = None
        self.obstacle_detected = False
        self.obstacle_distance_m = None
        self.obstacle_wait_elapsed_s = 0.0
        return {
            "ok": True,
            "walk_status": self.walk_status,
            "estop": bool(estop),
            "stopped": bool(was_walking),
        }

    def get_live_state(self) -> dict[str, Any]:
        """Return <5 ms strictly read-only live pose, velocity, walk status, camera status, and 360° LiDAR."""
        session = self._resolve_session()
        (x, y, yaw_deg), (vx, vy, wz), playing, ready = _read_session_pose_and_twist(session)

        lidar_points: list[list[float]] = []
        nav = getattr(session, "navigation", None) if session is not None else None
        if nav is not None:
            sample = getattr(nav, "sample", None)
            lidar = getattr(nav, "lidar", None)
            if sample is not None and lidar is not None:
                lidar_points = downsample_lidar_sample_world(sample, lidar, max_points=90)

        cam_srv = getattr(sys, _CAMERA_HTTP_SYS_ATTR, None)
        cam_running = bool(cam_srv is not None and getattr(cam_srv, "running", False))
        cam_port = int(getattr(cam_srv, "port", DEFAULT_CAMERA_HTTP_PORT)) if cam_srv is not None else DEFAULT_CAMERA_HTTP_PORT

        return {
            "ok": True,
            "playing": bool(playing),
            "ready": bool(ready),
            "x": round(float(x), 4),
            "y": round(float(y), 4),
            "yaw_deg": round(float(yaw_deg), 2),
            "vx": round(float(vx), 3),
            "vy": round(float(vy), 3),
            "wz": round(float(wz), 3),
            "walk_status": str(self.walk_status),
            "walk_error": self.walk_error,
            "obstacle_detected": bool(self.obstacle_detected),
            "obstacle_distance_m": (
                round(float(self.obstacle_distance_m), 3) if self.obstacle_distance_m is not None else None
            ),
            "obstacle_wait_elapsed_s": round(float(self.obstacle_wait_elapsed_s), 2),
            "camera_http_port": cam_port,
            "camera_http_running": cam_running,
            "lidar_points_world": lidar_points,
        }


def _get_walk_controller() -> LiveWalkController:
    ctrl = getattr(sys, _WALK_SYS_ATTR, None)
    if ctrl is None or not (
        callable(getattr(ctrl, "start_walk_to", None))
        and callable(getattr(ctrl, "stop_walk", None))
        and callable(getattr(ctrl, "get_live_state", None))
    ):
        ctrl = LiveWalkController()
        setattr(sys, _WALK_SYS_ATTR, ctrl)
    return ctrl


def start_walk_to(
    waypoints_xy_yaw: Sequence[Sequence[float]],
    max_speed_mps: float = 0.48,
    pos_tol_m: float = 0.22,
    yaw_tol_deg: float = 6.0,
) -> dict[str, Any]:
    """Start live autonomous Go2 walking through `waypoints_xy_yaw` in Isaac Sim."""
    return _get_walk_controller().start_walk_to(
        waypoints_xy_yaw,
        max_speed_mps=max_speed_mps,
        pos_tol_m=pos_tol_m,
        yaw_tol_deg=yaw_tol_deg,
    )


def stop_walk(estop: bool = False) -> dict[str, Any]:
    """Stop any active Go2 walk task and zero velocity immediately."""
    return _get_walk_controller().stop_walk(estop=estop)


def get_live_state() -> dict[str, Any]:
    """Read live Go2 pose, twist, walk status, obstacle state, camera HTTP status, and PhysX LiDAR (<5 ms)."""
    return _get_walk_controller().get_live_state()


# ---------------------------------------------------------------------------
# Pure-Python Kit snippet builders (hot-reload resilient for TcpKitClient / QA)
# ---------------------------------------------------------------------------
def _hot_reload_prelude(fn_name: str, repo_root: str | Path | None = None) -> str:
    root_str = Path(repo_root).as_posix() if repo_root is not None else ROOT.as_posix()
    return (
        "import importlib, json, sys\n"
        f"_root = {root_str!r}\n"
        "if _root not in sys.path:\n"
        "    sys.path.insert(0, _root)\n"
        "import tools.isaac.live_scene_controller as _mod\n"
        f"if not hasattr(_mod, {fn_name!r}) or getattr(_mod, '_LIVE_CTRL_REV', 0) < {_LIVE_CTRL_REV}:\n"
        "    try:\n"
        "        from omni.ext._impl import stat_cache as _sc\n"
        "        _sc._stat_cache.clear()\n"
        "    except Exception:\n"
        "        pass\n"
        "    _mod = importlib.reload(_mod)\n"
    )


def build_apply_readings_snippet(
    readings_map: dict[str, float],
    defects: dict[str, str] | None = None,
    *,
    live_tex_dir: str | Path | None = None,
    repo_root: str | Path | None = None,
) -> str:
    """Build a self-contained Python snippet for Kit `python_server` (port 8227) to apply live readings."""
    tex_arg = None if live_tex_dir is None else Path(live_tex_dir).as_posix()
    return (
        _hot_reload_prelude("apply_readings_live", repo_root=repo_root)
        + f"_readings = {dict(readings_map)!r}\n"
        + f"_defects = {None if defects is None else dict(defects)!r}\n"
        + f"_tex_dir = {tex_arg!r}\n"
        + "print(json.dumps(_mod.apply_readings_live(_readings, defects=_defects, live_tex_dir=_tex_dir), ensure_ascii=False))\n"
    )


def build_worker_patrol_snippet(
    action: str = "start",
    *,
    loop: bool = True,
    hold_s: float = 10.5,
    speed_mps: float | None = None,
    park: bool = True,
    repo_root: str | Path | None = None,
) -> str:
    """Build a self-contained Python snippet for Kit `python_server` (port 8227) to control Worker01."""
    act = str(action).strip().lower()
    if act not in ("start", "stop", "status"):
        raise ValueError(f"Unsupported worker action {action!r}; expected 'start', 'stop', or 'status'")
    if act == "start":
        fn = "start_worker_patrol"
        call = f"_mod.start_worker_patrol(loop={bool(loop)!r}, hold_s={float(hold_s)!r}, speed_mps={speed_mps!r})"
    elif act == "stop":
        fn = "stop_worker_patrol"
        call = f"_mod.stop_worker_patrol(park={bool(park)!r})"
    else:
        fn = "get_worker_patrol_status"
        call = "_mod.get_worker_patrol_status()"
    return _hot_reload_prelude(fn, repo_root=repo_root) + f"print(json.dumps({call}, ensure_ascii=False))\n"


def build_camera_http_snippet(
    action: str = "start",
    *,
    port: int = DEFAULT_CAMERA_HTTP_PORT,
    host: str = DEFAULT_CAMERA_HTTP_HOST,
    fps: float = 8.0,
    quality: int = 82,
    repo_root: str | Path | None = None,
) -> str:
    """Build a hot-reload-safe Kit snippet to start/stop/query the live PTZ HTTP JPEG server."""
    act = str(action).strip().lower()
    if act not in ("start", "stop", "status"):
        raise ValueError(f"Unsupported camera_http action {action!r}; expected 'start', 'stop', or 'status'")
    if act == "start":
        fn = "start_camera_http_server"
        call = (
            f"_mod.start_camera_http_server(port={int(port)!r}, host={str(host)!r}, "
            f"fps={float(fps)!r}, quality={int(quality)!r})"
        )
    elif act == "stop":
        fn = "stop_camera_http_server"
        call = "_mod.stop_camera_http_server()"
    else:
        fn = "get_camera_http_status"
        call = "_mod.get_camera_http_status()"
    return _hot_reload_prelude(fn, repo_root=repo_root) + f"print(json.dumps({call}, ensure_ascii=False))\n"


def build_start_walk_snippet(
    waypoints_xy_yaw: Sequence[Sequence[float]],
    *,
    max_speed_mps: float = 0.48,
    pos_tol_m: float = 0.22,
    yaw_tol_deg: float = 6.0,
    repo_root: str | Path | None = None,
) -> str:
    """Build a hot-reload-safe Kit snippet invoking `start_walk_to(...)`."""
    clean_wps = [[float(v) for v in wp] for wp in waypoints_xy_yaw]
    return (
        _hot_reload_prelude("start_walk_to", repo_root=repo_root)
        + f"_wps = {clean_wps!r}\n"
        + f"print(json.dumps(_mod.start_walk_to(_wps, max_speed_mps={float(max_speed_mps)!r}, "
        + f"pos_tol_m={float(pos_tol_m)!r}, yaw_tol_deg={float(yaw_tol_deg)!r}), ensure_ascii=False))\n"
    )


def build_stop_walk_snippet(
    *,
    estop: bool = False,
    repo_root: str | Path | None = None,
) -> str:
    """Build a hot-reload-safe Kit snippet invoking `stop_walk(estop=...)`."""
    return (
        _hot_reload_prelude("stop_walk", repo_root=repo_root)
        + f"print(json.dumps(_mod.stop_walk(estop={bool(estop)!r}), ensure_ascii=False))\n"
    )


def build_get_live_state_snippet(*, repo_root: str | Path | None = None) -> str:
    """Build a hot-reload-safe Kit snippet invoking `get_live_state()`."""
    return (
        _hot_reload_prelude("get_live_state", repo_root=repo_root)
        + "print(json.dumps(_mod.get_live_state(), ensure_ascii=False))\n"
    )


def _send_via_tcp_kit(snippet: str, *, host: str = DEFAULT_KIT_HOST, port: int = DEFAULT_KIT_PORT,
                      timeout_s: float = 10.0) -> dict[str, Any]:
    from adapters.sim_go2 import TcpKitClient

    client = TcpKitClient(host=host, port=port, timeout_s=timeout_s)
    resp = client.execute_python(snippet, timeout_s=timeout_s)
    parsed = client._parse_json_output(resp)
    if parsed is not None:
        return parsed
    return {"ok": False, "error": resp.get("error") or "No JSON output from Kit", "raw": resp}


def _main_cli() -> None:
    parser = argparse.ArgumentParser(description="Live 3D scene controller CLI (Isaac Sim Kit port 8227).")
    parser.add_argument("--host", default=DEFAULT_KIT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_KIT_PORT)
    parser.add_argument("--timeout", type=float, default=10.0)
    sub = parser.add_subparsers(dest="command", required=True)

    p_sync = sub.add_parser("sync", help="Push instrument readings/defects to live Isaac Sim stage")
    p_sync.add_argument("--readings-json", required=True, help="JSON object mapping instrument IDs to float values")
    p_sync.add_argument("--defects-json", default=None, help="Optional JSON object mapping instrument IDs to defects")

    p_worker = sub.add_parser("worker", help="Start, stop, or query Worker01 patrol in live Isaac Sim")
    p_worker.add_argument("--action", choices=("start", "stop", "status"), default="status")
    p_worker.add_argument("--loop", action="store_true", default=True)
    p_worker.add_argument("--no-loop", dest="loop", action="store_false")
    p_worker.add_argument("--hold-s", type=float, default=10.5)
    p_worker.add_argument("--speed-mps", type=float, default=None)
    p_worker.add_argument("--park", action="store_true", default=True)
    p_worker.add_argument("--no-park", dest="park", action="store_false")

    args = parser.parse_args()
    if args.command == "sync":
        readings = json.loads(args.readings_json)
        defects = json.loads(args.defects_json) if args.defects_json else None
        snippet = build_apply_readings_snippet(readings, defects=defects)
    else:
        snippet = build_worker_patrol_snippet(
            args.action,
            loop=args.loop,
            hold_s=args.hold_s,
            speed_mps=args.speed_mps,
            park=args.park,
        )
    result = _send_via_tcp_kit(snippet, host=args.host, port=args.port, timeout_s=args.timeout)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if not result.get("ok"):
        raise SystemExit(1)


# Support direct execution via `isaacsim_send.py --file tools/isaac/live_scene_controller.py --arg ...`
if __name__ == "__main__":
    if "action" in globals() or "readings_map" in globals():
        _act = globals().get("action")
        if "readings_map" in globals():
            _res = apply_readings_live(
                globals()["readings_map"],
                defects=globals().get("defects"),
                live_tex_dir=globals().get("live_tex_dir"),
            )
        elif _act == "start":
            _res = start_worker_patrol(
                loop=bool(globals().get("loop", True)),
                hold_s=float(globals().get("hold_s", 10.5)),
                speed_mps=globals().get("speed_mps"),
            )
        elif _act == "stop":
            _res = stop_worker_patrol(park=bool(globals().get("park", True)))
        else:
            _res = get_worker_patrol_status()
        print(json.dumps(_res, ensure_ascii=False))
    else:
        _main_cli()
