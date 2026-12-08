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
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from typing import Any
import uuid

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

_PATROL_SYS_ATTR = "_go2_worker_patrol_controller"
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

        for clip_name in ("Idle", "Walk"):
            prim = stage.GetPrimAtPath(f"{worker_path}/Animations/{clip_name}")
            if prim and prim.IsValid() and prim.GetTypeName() == "SkelAnimation":
                sa = UsdSkel.Animation(prim)
                joints = sa.GetJointsAttr().Get()
                trans_attr = sa.GetTranslationsAttr()
                rots_attr = sa.GetRotationsAttr()
                samples = sorted(set(rots_attr.GetTimeSamples()) | set(trans_attr.GetTimeSamples()))
                if joints and samples:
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

        # Fallback to embedded retargeted clips from humanoid_actor.py if stage animations lack samples
        if "Idle" not in self.clips or "Walk" not in self.clips:
            raw = _load_retargeted_anims()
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
    if ctrl is None or not isinstance(ctrl, WorkerPatrolController):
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
# Pure-Python Kit snippet builders (for TcpKitClient / backend / QA)
# ---------------------------------------------------------------------------
def build_apply_readings_snippet(
    readings_map: dict[str, float],
    defects: dict[str, str] | None = None,
    *,
    live_tex_dir: str | Path | None = None,
    repo_root: str | Path | None = None,
) -> str:
    """Build a self-contained Python snippet for Kit `python_server` (port 8227) to apply live readings."""
    root_str = Path(repo_root).as_posix() if repo_root is not None else ROOT.as_posix()
    tex_arg = None if live_tex_dir is None else Path(live_tex_dir).as_posix()
    return (
        "import json, sys\n"
        f"_root = {root_str!r}\n"
        "if _root not in sys.path:\n"
        "    sys.path.insert(0, _root)\n"
        "from tools.isaac.live_scene_controller import apply_readings_live\n"
        f"_readings = {dict(readings_map)!r}\n"
        f"_defects = {None if defects is None else dict(defects)!r}\n"
        f"_tex_dir = {tex_arg!r}\n"
        "print(json.dumps(apply_readings_live(_readings, defects=_defects, live_tex_dir=_tex_dir), ensure_ascii=False))\n"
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
    root_str = Path(repo_root).as_posix() if repo_root is not None else ROOT.as_posix()
    if act == "start":
        call = f"start_worker_patrol(loop={bool(loop)!r}, hold_s={float(hold_s)!r}, speed_mps={speed_mps!r})"
    elif act == "stop":
        call = f"stop_worker_patrol(park={bool(park)!r})"
    else:
        call = "get_worker_patrol_status()"
    return (
        "import json, sys\n"
        f"_root = {root_str!r}\n"
        "if _root not in sys.path:\n"
        "    sys.path.insert(0, _root)\n"
        "from tools.isaac.live_scene_controller import start_worker_patrol, stop_worker_patrol, get_worker_patrol_status\n"
        f"print(json.dumps({call}, ensure_ascii=False))\n"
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
