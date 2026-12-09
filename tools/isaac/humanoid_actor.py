"""Photorealistic NVIDIA Isaac Sim 6.1 industrial worker (~1.75 m) and crossing animator.

References the official NVIDIA Isaac Sim 6.1 photorealistic construction worker USD
(`male_adult_construction_01_new.usd` — hi-vis safety vest, hard hat, work trousers,
gloves, boots) under `/World/Actors/Worker01/Character` with:
  - Retargeted `UsdSkel.Animation` clips (`Idle` and `Walk`) derived from NVIDIA's
    `stand_idle_loop.skelanim.usd` and `stand_walk_loop.skelanim.usd` via NVIDIA
    `omni.anim.retarget`, bound via `UsdSkelBindingAPI` (`skel:animationSource`) on the
    character's `RL_BoneRoot` skeleton so the worker stands/walks naturally with arms
    relaxed at sides (never in T-pose, both at frame 0 and during Play).
  - Clean `animation` USD variant set (`idle` / `walk`) and `set_worker_animation()`
    helper for switching between standing idle and walking during aisle crossings.
  - Boots grounded flush on `z = 0.0` and character aligned to face local `+X`.
  - Invisible analytical box physics collider (`LidarCollider`, `z = 0.16..1.72 m`)
    so Go2's planar LiDAR detects the worker reliably across the full sensor plane.
  - Default parked placement `(5.0, 7.6, 0.0)`, `yaw=-90.0` behind `ProcessGuardWall`
    (`active=False`), clear of all default inspection corridors and camera sightlines.
  - Reproducible `NorthAisleCrossingAnimator` for dynamic obstacle scenarios at `x = 5.0`.
"""

from __future__ import annotations

import base64
from dataclasses import dataclass
from functools import lru_cache
import json
import math
from typing import Any
import zlib


WORKER_PRIM_PATH = "/World/Actors/Worker01"
WORKER_HEIGHT_M = 1.75
LIDAR_COLLIDER_Z_MIN = 0.16
LIDAR_COLLIDER_Z_MAX = 1.72
PARKED_XY = (5.0, 7.6)
PARKED_YAW_DEG = -90.0

# Official NVIDIA Isaac Sim 6.1 character and source skeletal animation USD URLs
NVIDIA_ISAAC_PEOPLE_ROOT = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.1/Isaac/People"
)
CHARACTER_USD_URL = (
    f"{NVIDIA_ISAAC_PEOPLE_ROOT}/Characters/male_adult_construction_01_new/"
    "male_adult_construction_01_new.usd"
)
IDLE_ANIM_USD_URL = f"{NVIDIA_ISAAC_PEOPLE_ROOT}/Animations/stand_idle_loop.skelanim.usd"
WALK_ANIM_USD_URL = f"{NVIDIA_ISAAC_PEOPLE_ROOT}/Animations/stand_walk_loop.skelanim.usd"

# Exact internal Skeleton prim path inside male_adult_construction_01_new.usd (verified in Isaac Sim 6.1)
CHARACTER_SUBPATH = "Character"
SKELETON_REL_PATH = (
    "Character/male_adult_construction_01/ManRoot/male_adult_construction_01/"
    "male_adult_construction_01/male_adult_construction_01"
)
# male_adult_construction_01_new.usd natively faces -Y (controlRig:forwardAxis = MINUS Y).
# Rotating +90 deg around +Z aligns the character's forward direction with local +X.
CHARACTER_FORWARD_YAW_OFFSET_DEG = 90.0
VALID_ANIMATIONS = ("idle", "walk")

# North pump aisle crossing corridor (matches site.json future_blockage around x=5.0, y=3.78)
CROSSING_X = 5.0
CROSSING_Y_START = 5.15
CROSSING_Y_BLOCK = 3.78
CROSSING_Y_END = 2.05

# Retargeted RL_BoneRoot SkelAnimation keyframes (50 active joints, boots grounded at z=0.000 m,
# 24 fps timeCodes) generated via NVIDIA Isaac Sim 6.1 `CreateRetargetAnimationsCommand`
# from `stand_idle_loop.skelanim.usd` and `stand_walk_loop_in_place.skelanim.usd`.
_RETARGETED_ANIMS_ZLIB_B64 = (
    "eNrtfduOZEd23b/0c5OM+46YRxkwRoBsCPQYfhCIASW2NK3hkDSHlmwM5t8dJ9ZacS6VlZeuyu5qTj00Mrsy85w4cdlrX9f+y5t/"
    "//H9D7/8+c1v/unN1//w+7/78Yd3X//44y9v3m7/99Vv3//08C9f/eO77//j/Z+/+off/+4P7//tDxe/0F//y7ff/+u13+sv//Xk"
    "SM5+ffnrj+/+7ts/v3v8h19fGjC/0F/PD3j/vf5yfsAnv7789dEB/69v3//5l8f+/tX/+On9D++cv/Q5X8O13/vqv7/7lz/+7j/7"
    "J/1v6/sn//6r37779rurL9JX9ftv/+P9v3z/7gN+0t/+z59+evfztz//6Wm/Hrvq53fPeJ3+7rff/vDdM1+uv/zj+x/++P/8va6r"
    "N+HuN9Cb+Px3+vr9D//m73RZvoY7X56vd5ic//b+O3+fq+Il3PXieLnDtPz9D9+9+7/+XtfVm3D3G+jNHabod3/4P3/6Z3+v6+rN"
    "9VP09e3Qsf6kv70ZOk7+euD7bdBx4Tr93U3Qcd3l+sttcvG2y/I13PnyfI3Pf5ub5OJNV8VLuOvF8XKHabnx0F993Rvl7Y3X1Ztw"
    "9xvozR2m/kZN78br6k24+w30Jr755u2b9991cf2bv7z5524J/f6Xn7/9YTFJ/8l96d7y3zdvl/85b/XtF/2Njyn3PzcLLuCjlmsa"
    "H4WQbLzp3079sy/8uy/c8uWUQvXjE10sjL+aNX6/4QOfSuyf+JQ9P4hxudByl1JwE9/f4B4eP+INqm4wfugT7lADL1QKP/LLcJd7"
    "JN086iPXr75cu2TXxj36d/jR8t/kcnu73mO5SKyprpO0vAsxbwey/CkuU7Y+ffFuecgQU8KY+9zGeYE+v2377eWblrMd/hRcn6Ex"
    "v5zSGpaL9mny+LU389sxOH8clq+57a/qWvUPRp+iP4zHhbaf7L6Qy8j7TRou3Mr2AtkdRu+iT213hRxwBcx/imO15gCWrbd51jGE"
    "GsN2R/W9N/7sxu50fcrqZggWQtjer/hxvxAjd9Xyw+2yptaOa1BCPUxN8C2mdWRfzEl06fC8fQ4fTH+fxN0TpJwwBQWT2JzfXGCZ"
    "oOO28jnsJxHbM7g8tkIo1XTthun11jijuwWKNZ+a4N1WcHUc2n7am/ZX2yyoW2dnbi9M7TddyPzrz9/+6d0iWP7y5pc3v1m+8OYP"
    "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"
)

# Exact 101-joint Skeleton topology & restTransforms from NVIDIA Isaac Sim 6.1
# `male_adult_construction_01_new.usd` so UsdSkel animations match jointCount=101
# with zero `[omni.anim.skelJoint.plugin] Buffer size mismatch` console errors.
_SKELETON_101_REST_ZLIB_B64 = (
    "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"
    "1b1xBrko74g//wLOpm6j"
)


@lru_cache(maxsize=1)
def _load_retargeted_anims() -> dict[str, Any]:
    raw50 = json.loads(zlib.decompress(base64.b64decode(_RETARGETED_ANIMS_ZLIB_B64)).decode("utf-8"))
    rest101 = json.loads(zlib.decompress(base64.b64decode(_SKELETON_101_REST_ZLIB_B64)).decode("utf-8"))

    j50_idx = {name: idx for idx, name in enumerate(raw50["joints"])}
    joints101: list[str] = rest101["joints"]
    rest_t: list[list[float]] = rest101["t"]
    rest_r: list[list[float]] = rest101["r"]

    def _expand_clip(clip50: dict[str, Any]) -> dict[str, Any]:
        bt50 = clip50["base_trans"]
        base_trans_101 = [
            bt50[j50_idx[name]] if name in j50_idx else rest_t[i]
            for i, name in enumerate(joints101)
        ]
        frames_101 = []
        for fr in clip50["frames"]:
            q50 = fr["q"]
            q101 = [
                q50[j50_idx[name]] if name in j50_idx else rest_r[i]
                for i, name in enumerate(joints101)
            ]
            frames_101.append({"t": fr["t"], "hip": fr["hip"], "q": q101})
        return {"base_trans": base_trans_101, "frames": frames_101}

    return {
        "joints": joints101,
        "idle": _expand_clip(raw50["idle"]),
        "walk": _expand_clip(raw50["walk"]),
    }


@dataclass(frozen=True)
class WorkerPoseSample:
    """Deterministic worker pose and limb joint angles at simulation time `t_s`."""

    t_s: float
    x: float
    y: float
    z: float
    yaw_deg: float
    left_hip_deg: float
    right_hip_deg: float
    left_shoulder_deg: float
    right_shoulder_deg: float
    in_corridor: bool
    speed_mps: float


class NorthAisleCrossingAnimator:
    """Deterministic north-aisle crossing trajectory (pure Python, works with or without pxr).

    Phases (repeating or single-pass):
      1. `walk_in`: walks south from `(5.0, 5.15)` into the aisle center `(5.0, 3.78)` at `walk_speed_mps`.
      2. `hold`: pauses in the aisle for `hold_duration_s` (e.g., 12.0 s to trigger 10 s reroute,
         or 4.0 s to test clear-path resume).
      3. `walk_out`: continues south to `(5.0, 2.05)` and returns safely north if `loop=True`.
    """

    def __init__(
        self,
        *,
        x: float = CROSSING_X,
        y_start: float = CROSSING_Y_START,
        y_block: float = CROSSING_Y_BLOCK,
        y_end: float = CROSSING_Y_END,
        walk_speed_mps: float = 0.85,
        hold_duration_s: float = 12.0,
        loop: bool = False,
    ) -> None:
        self.x = float(x)
        self.y_start = float(y_start)
        self.y_block = float(y_block)
        self.y_end = float(y_end)
        self.walk_speed_mps = max(0.2, float(walk_speed_mps))
        self.hold_duration_s = max(0.0, float(hold_duration_s))
        self.loop = bool(loop)

        self.t_in = abs(self.y_block - self.y_start) / self.walk_speed_mps
        self.t_hold_end = self.t_in + self.hold_duration_s
        self.t_out_end = self.t_hold_end + abs(self.y_end - self.y_block) / self.walk_speed_mps
        self.t_return_end = self.t_out_end + abs(self.y_start - self.y_end) / self.walk_speed_mps

    def sample_pose(self, t_s: float) -> WorkerPoseSample:
        t = max(0.0, float(t_s))
        if self.loop and self.t_return_end > 0.0:
            t = t % self.t_return_end

        yaw_south = -90.0
        yaw_north = 90.0
        moving = True

        if t <= self.t_in:
            u = t / max(1e-6, self.t_in)
            y = self.y_start + (self.y_block - self.y_start) * u
            yaw = yaw_south
        elif t <= self.t_hold_end:
            y = self.y_block
            yaw = yaw_south
            moving = False
        elif t <= self.t_out_end:
            u = (t - self.t_hold_end) / max(1e-6, self.t_out_end - self.t_hold_end)
            y = self.y_block + (self.y_end - self.y_block) * u
            yaw = yaw_south
        elif self.loop and t <= self.t_return_end:
            u = (t - self.t_out_end) / max(1e-6, self.t_return_end - self.t_out_end)
            y = self.y_end + (self.y_start - self.y_end) * u
            yaw = yaw_north
        else:
            y = self.y_end
            yaw = yaw_south
            moving = False

        if moving:
            phase = math.tau * 1.45 * t
            swing = 24.0 * math.sin(phase)
            left_hip, right_hip = swing, -swing
            left_sh, right_sh = -0.75 * swing, 0.75 * swing
            speed = self.walk_speed_mps
        else:
            left_hip = right_hip = left_sh = right_sh = 0.0
            speed = 0.0

        # North pump aisle corridor spans roughly y in [2.90, 4.65]
        in_corridor = 2.90 <= y <= 4.65
        return WorkerPoseSample(
            t_s=t,
            x=self.x,
            y=round(y, 4),
            z=0.0,
            yaw_deg=yaw,
            left_hip_deg=round(left_hip, 2),
            right_hip_deg=round(right_hip, 2),
            left_shoulder_deg=round(left_sh, 2),
            right_shoulder_deg=round(right_sh, 2),
            in_corridor=in_corridor,
            speed_mps=speed,
        )


def _author_skel_animation(
    stage,
    anim_path: str,
    joints: list[str],
    clip: dict[str, Any],
    source_url: str,
):
    """Author a grounded UsdSkel.Animation with both default (frame 0) and time-sampled keys."""
    from pxr import Gf, Sdf, Usd, UsdSkel, Vt

    anim = UsdSkel.Animation.Define(stage, anim_path)
    anim.CreateJointsAttr().Set(Vt.TokenArray(joints))

    base_trans = [Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in clip["base_trans"]]
    unit_scales = Vt.Vec3hArray([Gf.Vec3h(1.0, 1.0, 1.0)] * len(joints))

    trans_attr = anim.CreateTranslationsAttr()
    rots_attr = anim.CreateRotationsAttr()
    scales_attr = anim.CreateScalesAttr()
    scales_attr.Set(unit_scales)

    for idx, frame in enumerate(clip["frames"]):
        t_code = Usd.TimeCode(float(frame["t"]))
        tr = list(base_trans)
        hip = frame["hip"]
        tr[1] = Gf.Vec3f(float(hip[0]), float(hip[1]), float(hip[2]))
        tr_arr = Vt.Vec3fArray(tr)
        rq_arr = Vt.QuatfArray(
            [Gf.Quatf(float(q[0]), Gf.Vec3f(float(q[1]), float(q[2]), float(q[3]))) for q in frame["q"]]
        )
        if idx == 0:
            # Set default pose to frame 0 so the worker is NEVER in T-pose even at TimeCode.Default()
            trans_attr.Set(tr_arr)
            rots_attr.Set(rq_arr)
        trans_attr.Set(tr_arr, t_code)
        rots_attr.Set(rq_arr, t_code)

    anim.GetPrim().CreateAttribute(
        "inspection:sourceAnimationUrl", Sdf.ValueTypeNames.String, custom=True
    ).Set(source_url)
    return anim


def add_humanoid_worker(
    stage,
    prim_path: str = WORKER_PRIM_PATH,
    *,
    position: tuple[float, float, float] = (PARKED_XY[0], PARKED_XY[1], 0.0),
    yaw_deg: float = PARKED_YAW_DEG,
    active: bool = False,
    animation: str = "idle",
) -> Any:
    """Author the photorealistic NVIDIA Isaac Sim 6.1 industrial worker into `stage` at `prim_path`.

    Local frame:
      - Origin `(0, 0, 0)` on the floor between the worker's boots (`z = 0.000 m`)
      - `+X` forward (facing direction), `+Y` left, `+Z` up
    """
    from pxr import Gf, Sdf, UsdGeom, UsdSkel
    from instrument_models import uv_box_mesh

    if animation not in VALID_ANIMATIONS:
        raise ValueError(f"Unsupported worker animation {animation!r}; expected one of {VALID_ANIMATIONS}")

    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*[float(v) for v in position]))
    xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)))

    # 1. Reference official NVIDIA Isaac Sim 6.1 construction worker under `<prim_path>/Character`
    char_path = f"{prim_path}/{CHARACTER_SUBPATH}"
    char_xf = UsdGeom.Xform.Define(stage, char_path)
    char_xf.GetPrim().GetReferences().AddReference(CHARACTER_USD_URL)
    char_api = UsdGeom.XformCommonAPI(char_xf)
    char_api.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.0))
    char_api.SetRotate(Gf.Vec3f(0.0, 0.0, CHARACTER_FORWARD_YAW_OFFSET_DEG))

    # 2. Author retargeted Idle & Walk UsdSkel.Animation clips derived from NVIDIA S3 skelanim USDs
    anims_scope_path = f"{prim_path}/Animations"
    stage.DefinePrim(anims_scope_path, "Scope")
    anim_data = _load_retargeted_anims()
    idle_anim_path = f"{anims_scope_path}/Idle"
    walk_anim_path = f"{anims_scope_path}/Walk"
    _author_skel_animation(stage, idle_anim_path, anim_data["joints"], anim_data["idle"], IDLE_ANIM_USD_URL)
    _author_skel_animation(stage, walk_anim_path, anim_data["joints"], anim_data["walk"], WALK_ANIM_USD_URL)

    # 3. Bind UsdSkelBindingAPI (skel:animationSource) via a clean USD `animation` variant set (`idle`/`walk`)
    prim = root.GetPrim()
    skel_path = f"{prim_path}/{SKELETON_REL_PATH}"
    anim_attr = prim.CreateAttribute("inspection:animation", Sdf.ValueTypeNames.String, custom=True)
    vset = prim.GetVariantSets().AddVariantSet("animation")
    for mode, target_anim_path in (("idle", idle_anim_path), ("walk", walk_anim_path)):
        vset.AddVariant(mode)
        vset.SetVariantSelection(mode)
        with vset.GetVariantEditContext():
            skel_over = stage.OverridePrim(skel_path)
            binding = UsdSkel.BindingAPI.Apply(skel_over)
            binding.CreateAnimationSourceRel().SetTargets([Sdf.Path(target_anim_path)])
            anim_attr.Set(mode)
    vset.SetVariantSelection(animation)

    # 4. Invisible LiDAR-plane collider box spanning z = 0.16 .. 1.72 m (center z = 0.94, height = 1.56)
    collider_h = LIDAR_COLLIDER_Z_MAX - LIDAR_COLLIDER_Z_MIN
    collider_z = 0.5 * (LIDAR_COLLIDER_Z_MIN + LIDAR_COLLIDER_Z_MAX)
    collider = uv_box_mesh(
        stage,
        f"{prim_path}/LidarCollider",
        (0.0, 0.0, collider_z),
        (0.38, 0.48, collider_h),
        None,
        solid=True,
    )
    UsdGeom.Imageable(collider).MakeInvisible()

    # 5. Metadata custom attributes (preserving existing inspection:* contract)
    prim.CreateAttribute("inspection:actorType", Sdf.ValueTypeNames.String, custom=True).Set("humanoid_worker")
    prim.CreateAttribute("inspection:active", Sdf.ValueTypeNames.Bool, custom=True).Set(bool(active))
    prim.CreateAttribute("inspection:heightM", Sdf.ValueTypeNames.Double, custom=True).Set(WORKER_HEIGHT_M)
    prim.CreateAttribute("inspection:parkedXY", Sdf.ValueTypeNames.Double2, custom=True).Set(Gf.Vec2d(*PARKED_XY))
    prim.CreateAttribute("inspection:characterAssetUrl", Sdf.ValueTypeNames.String, custom=True).Set(
        CHARACTER_USD_URL
    )
    prim.CreateAttribute("inspection:idleAnimationUrl", Sdf.ValueTypeNames.String, custom=True).Set(
        IDLE_ANIM_USD_URL
    )
    prim.CreateAttribute("inspection:walkAnimationUrl", Sdf.ValueTypeNames.String, custom=True).Set(
        WALK_ANIM_USD_URL
    )
    return prim


def set_worker_animation(stage, mode: str, prim_path: str = WORKER_PRIM_PATH) -> None:
    """Switch the worker's skeletal animation between `'idle'` and `'walk'`."""
    from pxr import Sdf, UsdSkel

    if mode not in VALID_ANIMATIONS:
        raise ValueError(f"Unsupported worker animation {mode!r}; expected one of {VALID_ANIMATIONS}")
    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        raise ValueError(f"Worker prim not found: {prim_path}")
    if prim.GetVariantSets().HasVariantSet("animation"):
        prim.GetVariantSet("animation").SetVariantSelection(mode)
    else:
        skel = stage.GetPrimAtPath(f"{prim_path}/{SKELETON_REL_PATH}")
        if skel and skel.IsValid():
            target = f"{prim_path}/Animations/{'Idle' if mode == 'idle' else 'Walk'}"
            UsdSkel.BindingAPI.Apply(skel).CreateAnimationSourceRel().SetTargets([Sdf.Path(target)])
        attr = prim.GetAttribute("inspection:animation")
        if attr:
            attr.Set(mode)


def _set_joint_rotate_y(stage, prim_path: str, angle_deg: float) -> None:
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        return
    xf = UsdGeom.Xformable(prim)
    ops = [op for op in xf.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateY]
    op = ops[0] if ops else xf.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble)
    op.Set(float(angle_deg))


def apply_worker_sample(stage, sample: WorkerPoseSample, prim_path: str = WORKER_PRIM_PATH, active: bool = True) -> None:
    """Update worker root transform and skeletal animation state on an open USD stage."""
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        raise ValueError(f"Worker prim not found: {prim_path}")
    xf = UsdGeom.XformCommonAPI(prim)
    xf.SetTranslate(Gf.Vec3d(sample.x, sample.y, sample.z))
    xf.SetRotate(Gf.Vec3f(0.0, 0.0, sample.yaw_deg))
    set_worker_animation(stage, "walk" if sample.speed_mps > 0.05 else "idle", prim_path=prim_path)
    # Backward-compatible no-op for legacy articulated prims if present
    _set_joint_rotate_y(stage, f"{prim_path}/LeftHip", sample.left_hip_deg)
    _set_joint_rotate_y(stage, f"{prim_path}/RightHip", sample.right_hip_deg)
    _set_joint_rotate_y(stage, f"{prim_path}/LeftShoulder", sample.left_shoulder_deg)
    _set_joint_rotate_y(stage, f"{prim_path}/RightShoulder", sample.right_shoulder_deg)
    attr = prim.GetAttribute("inspection:active")
    if attr:
        attr.Set(bool(active))


def park_worker(stage, prim_path: str = WORKER_PRIM_PATH) -> None:
    """Return the humanoid worker to its parked alcove outside static routes (`active=False`)."""
    idle = WorkerPoseSample(
        t_s=0.0,
        x=PARKED_XY[0],
        y=PARKED_XY[1],
        z=0.0,
        yaw_deg=PARKED_YAW_DEG,
        left_hip_deg=0.0,
        right_hip_deg=0.0,
        left_shoulder_deg=0.0,
        right_shoulder_deg=0.0,
        in_corridor=False,
        speed_mps=0.0,
    )
    apply_worker_sample(stage, idle, prim_path=prim_path, active=False)
