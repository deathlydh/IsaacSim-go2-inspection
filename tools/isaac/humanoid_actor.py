"""Articulated industrial humanoid worker (~1.75 m) and north-aisle crossing animator.

Builds a realistic safety-vest industrial worker in OpenUSD with:
  - Boots, work trousers, hi-vis yellow/orange vest with reflective silver bands,
    articulated arms/legs (`LeftHip`, `RightHip`, `LeftShoulder`, `RightShoulder`),
    head, safety visor, and industrial hard hat (~1.75 m total height).
  - Invisible analytical box physics collider spanning z = 0.16..1.72 m so Go2's
    planar LiDAR detects the worker reliably across the full sensor plane.
  - Default parked placement `(5.0, 7.6, 0.0)` behind `ProcessGuardWall` (`active=False`),
    safely clear of all default inspection corridors and camera sightlines.
  - Reproducible `NorthAisleCrossingAnimator` for dynamic obstacle scenarios at `x = 5.0`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any


WORKER_PRIM_PATH = "/World/Actors/Worker01"
WORKER_HEIGHT_M = 1.75
LIDAR_COLLIDER_Z_MIN = 0.16
LIDAR_COLLIDER_Z_MAX = 1.72
PARKED_XY = (5.0, 7.6)
PARKED_YAW_DEG = -90.0

# North pump aisle crossing corridor (matches site.json future_blockage around x=5.0, y=3.78)
CROSSING_X = 5.0
CROSSING_Y_START = 5.15
CROSSING_Y_BLOCK = 3.78
CROSSING_Y_END = 2.05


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


def _worker_material(stage, path: str, rgb: tuple[float, float, float],
                     metallic: float = 0.0, roughness: float = 0.65,
                     emissive: tuple[float, float, float] | None = None):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    surf = UsdShade.Shader.Define(stage, f"{path}/Surface")
    surf.CreateIdAttr("UsdPreviewSurface")
    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    if emissive is not None:
        surf.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    return mat


def add_humanoid_worker(
    stage,
    prim_path: str = WORKER_PRIM_PATH,
    *,
    position: tuple[float, float, float] = (PARKED_XY[0], PARKED_XY[1], 0.0),
    yaw_deg: float = PARKED_YAW_DEG,
    active: bool = False,
) -> Any:
    """Author an articulated ~1.75 m industrial worker into `stage` at `prim_path`.

    Local frame:
      - Origin `(0, 0, 0)` on the floor between the worker's boots
      - `+X` forward (facing direction), `+Y` left, `+Z` up (height 1.75 m)
    """
    from pxr import Gf, Sdf, UsdGeom
    from instrument_models import smooth_cylinder_mesh, uv_box_mesh

    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.XformCommonAPI(root)
    xf.SetTranslate(Gf.Vec3d(*[float(v) for v in position]))
    xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)))

    looks = f"{prim_path}/Looks"
    m_vest = _worker_material(stage, f"{looks}/HiVisVest", (0.94, 0.72, 0.04), roughness=0.58, emissive=(0.14, 0.10, 0.01))
    m_orange = _worker_material(stage, f"{looks}/HiVisOrange", (0.94, 0.34, 0.04), roughness=0.56, emissive=(0.12, 0.04, 0.01))
    m_refl = _worker_material(stage, f"{looks}/ReflectiveBand", (0.86, 0.90, 0.94), metallic=0.75, roughness=0.22,
                              emissive=(0.24, 0.26, 0.28))
    m_pants = _worker_material(stage, f"{looks}/WorkTrousers", (0.10, 0.14, 0.21), roughness=0.82)
    m_shirt = _worker_material(stage, f"{looks}/WorkShirt", (0.14, 0.18, 0.24), roughness=0.78)
    m_boots = _worker_material(stage, f"{looks}/SafetyBoots", (0.07, 0.07, 0.08), roughness=0.75)
    m_skin = _worker_material(stage, f"{looks}/Skin", (0.72, 0.54, 0.43), roughness=0.68)
    m_hat = _worker_material(stage, f"{looks}/HardHat", (0.95, 0.76, 0.06), roughness=0.32)
    m_visor = _worker_material(stage, f"{looks}/SafetyVisor", (0.12, 0.16, 0.22), metallic=0.2, roughness=0.18)

    # Invisible LiDAR-plane collider box spanning z = 0.16 .. 1.72 m (center z = 0.94, height = 1.56)
    collider_h = LIDAR_COLLIDER_Z_MAX - LIDAR_COLLIDER_Z_MIN
    collider_z = 0.5 * (LIDAR_COLLIDER_Z_MIN + LIDAR_COLLIDER_Z_MAX)
    collider = uv_box_mesh(
        stage,
        f"{prim_path}/LidarCollider",
        (0.0, 0.0, collider_z),
        (0.38, 0.48, collider_h),
        m_boots,
        solid=True,
    )
    UsdGeom.Imageable(collider).MakeInvisible()

    # Pelvis / waist belt (z = 0.86 .. 0.96)
    uv_box_mesh(stage, f"{prim_path}/Pelvis", (0.0, 0.0, 0.91), (0.22, 0.34, 0.12), m_pants)
    uv_box_mesh(stage, f"{prim_path}/ToolBelt", (0.0, 0.0, 0.96), (0.24, 0.36, 0.045), m_boots)

    # Torso & hi-vis industrial safety vest (z = 0.97 .. 1.44)
    uv_box_mesh(stage, f"{prim_path}/TorsoCore", (0.0, 0.0, 1.21), (0.24, 0.38, 0.46), m_vest)
    uv_box_mesh(stage, f"{prim_path}/VestShoulders", (0.0, 0.0, 1.40), (0.25, 0.42, 0.09), m_orange)
    # Silver retro-reflective horizontal & vertical safety stripes around vest
    for k, z_band in enumerate((1.06, 1.21)):
        uv_box_mesh(stage, f"{prim_path}/ReflectiveHoriz{k}", (0.0, 0.0, z_band), (0.254, 0.394, 0.042), m_refl)
    for k, y_band in enumerate((-0.11, 0.11)):
        uv_box_mesh(stage, f"{prim_path}/ReflectiveVert{k}", (0.0, y_band, 1.24), (0.256, 0.040, 0.38), m_refl)

    # Articulated legs (pivoted at hip z = 0.88 m)
    for side, y_off in (("Left", 0.105), ("Right", -0.105)):
        hip_path = f"{prim_path}/{side}Hip"
        hip = UsdGeom.Xform.Define(stage, hip_path)
        UsdGeom.XformCommonAPI(hip).SetTranslate(Gf.Vec3d(0.0, y_off, 0.88))
        hip.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble).Set(0.0)
        # Thigh, knee, shin, reflective cuff, and safety boot (reaches z = -0.88 -> floor z = 0.00)
        smooth_cylinder_mesh(stage, f"{hip_path}/Thigh", (0.0, 0.0, -0.21), "Z", 0.074, 0.42, m_pants, segments=24)
        smooth_cylinder_mesh(stage, f"{hip_path}/Shin", (0.0, 0.0, -0.59), "Z", 0.060, 0.38, m_pants, segments=24)
        smooth_cylinder_mesh(stage, f"{hip_path}/AnkleReflector", (0.0, 0.0, -0.68), "Z", 0.064, 0.042, m_refl, segments=24)
        uv_box_mesh(stage, f"{hip_path}/Boot", (0.045, 0.0, -0.825), (0.24, 0.11, 0.11), m_boots)

    # Articulated arms (pivoted at shoulder z = 1.38 m)
    for side, y_off in (("Left", 0.255), ("Right", -0.255)):
        sh_path = f"{prim_path}/{side}Shoulder"
        sh = UsdGeom.Xform.Define(stage, sh_path)
        UsdGeom.XformCommonAPI(sh).SetTranslate(Gf.Vec3d(0.0, y_off, 1.38))
        sh.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble).Set(0.0)
        smooth_cylinder_mesh(stage, f"{sh_path}/UpperArm", (0.0, 0.0, -0.15), "Z", 0.054, 0.30, m_shirt, segments=24)
        smooth_cylinder_mesh(stage, f"{sh_path}/Forearm", (0.015, 0.0, -0.41), "Z", 0.044, 0.26, m_shirt, segments=24)
        smooth_cylinder_mesh(stage, f"{sh_path}/Glove", (0.02, 0.0, -0.57), "Z", 0.040, 0.09, m_orange, segments=20)

    # Neck, head, safety glasses, and industrial yellow hard hat reaching z = 1.75 m
    head_path = f"{prim_path}/Head"
    UsdGeom.Xform.Define(stage, head_path)
    smooth_cylinder_mesh(stage, f"{head_path}/Neck", (0.0, 0.0, 1.47), "Z", 0.052, 0.07, m_skin, segments=24)
    smooth_cylinder_mesh(stage, f"{head_path}/Skull", (0.0, 0.0, 1.585), "Z", 0.096, 0.185, m_skin, segments=32, bevel=0.035)
    uv_box_mesh(stage, f"{head_path}/SafetyGlasses", (0.088, 0.0, 1.60), (0.030, 0.155, 0.042), m_visor)
    # Hard hat dome + front sun brim + top ridge (top at z = 1.75 m)
    smooth_cylinder_mesh(stage, f"{head_path}/HardHatDome", (0.0, 0.0, 1.685), "Z", 0.118, 0.115, m_hat, segments=32, bevel=0.032)
    uv_box_mesh(stage, f"{head_path}/HardHatBrim", (0.068, 0.0, 1.640), (0.145, 0.215, 0.014), m_hat)
    uv_box_mesh(stage, f"{head_path}/HardHatRidge", (0.0, 0.0, 1.744), (0.185, 0.036, 0.014), m_hat)

    # Metadata custom attributes
    prim = root.GetPrim()
    prim.CreateAttribute("inspection:actorType", Sdf.ValueTypeNames.String, custom=True).Set("humanoid_worker")
    prim.CreateAttribute("inspection:active", Sdf.ValueTypeNames.Bool, custom=True).Set(bool(active))
    prim.CreateAttribute("inspection:heightM", Sdf.ValueTypeNames.Double, custom=True).Set(WORKER_HEIGHT_M)
    prim.CreateAttribute("inspection:parkedXY", Sdf.ValueTypeNames.Double2, custom=True).Set(Gf.Vec2d(*PARKED_XY))
    return prim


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
    """Update worker root transform and limb swing angles on an open USD stage."""
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    if not prim or not prim.IsValid():
        raise ValueError(f"Worker prim not found: {prim_path}")
    xf = UsdGeom.XformCommonAPI(prim)
    xf.SetTranslate(Gf.Vec3d(sample.x, sample.y, sample.z))
    xf.SetRotate(Gf.Vec3f(0.0, 0.0, sample.yaw_deg))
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
