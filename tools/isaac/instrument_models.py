"""Procedural 1K tileable PBR texture sets and smooth 48-segment USD instrument models.

Provides:
  - Deterministic 1024x1024 seamless PBR texture generation (Albedo, Normal, Roughness,
    Metallic) saved under `assets/textures/`.
  - Smooth polygonal `UsdGeom.Mesh` primitives (UV-mapped boxes, 48-segment smooth
    cylinders, chamfered bezels, bolted pipe flanges, textured front/floor planes & discs)
    replacing primitive 8-sided `UsdGeom.Cylinder` and 5x7 pixel fonts.
  - Realistic 3D industrial instrument assemblies matching Contract 1 (`T`, `G`, `H`, `C`)
    with instanceable hardware templates for lightweight RTX 4060 Ti 8GB performance.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Iterable

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim.instrument_simulator import (  # noqa: E402
    APRILTAG_CENTER_UV_M,
    APRILTAG_QUIET_SIZE_M,
    PLATE_LEFT_UV_M,
    PLATE_RIGHT_UV_M,
    PLATE_SIZE_M,
    STATION_TAG_IDS,
    render_apriltag_plate,
    render_co2_screen,
    render_gas_screen,
    render_humidity_screen,
    render_instrument_id_plate,
    render_station_plate,
    render_temperature_dial,
    render_zone_badge,
)


# ---------------------------------------------------------------------------
# Procedural 1K seamless PBR texture synthesis (NumPy vectorized, fast & deterministic)
# ---------------------------------------------------------------------------
def _tileable_fbm(size: int, seed: int, octaves: tuple[tuple[int, float], ...]) -> np.ndarray:
    """Generate a seamless periodic multi-octave noise field in [0, 1]."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    weight_sum = 0.0
    for grid, weight in octaves:
        base = rng.random((grid, grid), dtype=np.float32)
        # Periodic bilinear upsample via FFT-free exact fractional wrap indexing
        coords = np.linspace(0.0, float(grid), size, endpoint=False, dtype=np.float32)
        i0 = np.floor(coords).astype(np.int32) % grid
        i1 = (i0 + 1) % grid
        f = coords - np.floor(coords)
        # Smoothstep for organic seamless interpolation
        f = f * f * (3.0 - 2.0 * f)
        v00 = base[np.ix_(i0, i0)]
        v10 = base[np.ix_(i1, i0)]
        v01 = base[np.ix_(i0, i1)]
        v11 = base[np.ix_(i1, i1)]
        fy = f[:, None]
        fx = f[None, :]
        interp = (v00 * (1.0 - fx) + v01 * fx) * (1.0 - fy) + (v10 * (1.0 - fx) + v11 * fx) * fy
        acc += interp * weight
        weight_sum += weight
    acc /= max(1e-6, weight_sum)
    return np.clip(acc, 0.0, 1.0)


def _height_to_normal(height: np.ndarray, strength: float = 2.0) -> np.ndarray:
    """Convert periodic heightmap in [0, 1] to tangent-space RGB uint8 normal map."""
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    nx = -dx
    ny = -dy
    nz = np.ones_like(height, dtype=np.float32)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz) + 1e-6
    rgb = np.stack([nx / norm * 0.5 + 0.5, ny / norm * 0.5 + 0.5, nz / norm * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def _save_rgb(path: Path, arr: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr.astype(np.uint8), mode="RGB").save(path, format="PNG", optimize=True)


def _save_gray(path: Path, arr: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.clip(arr * 255.0, 0, 255).astype(np.uint8), mode="L").save(path, format="PNG", optimize=True)


PBR_TEXTURE_SPECS: dict[str, dict[str, str]] = {
    "concrete_floor": {"albedo": "concrete_floor_albedo.png", "normal": "concrete_floor_normal.png", "roughness": "concrete_floor_roughness.png"},
    "wall_panel": {"albedo": "wall_panel_albedo.png", "normal": "wall_panel_normal.png", "roughness": "wall_panel_roughness.png"},
    "brushed_steel": {"albedo": "brushed_steel_albedo.png", "normal": "brushed_steel_normal.png", "roughness": "brushed_steel_roughness.png", "metallic": "brushed_steel_metallic.png"},
    "switchgear": {"albedo": "switchgear_albedo.png", "normal": "switchgear_normal.png", "roughness": "switchgear_roughness.png", "metallic": "switchgear_metallic.png"},
    "safety_stripes": {"albedo": "safety_stripes_albedo.png", "normal": "safety_stripes_normal.png", "roughness": "safety_stripes_roughness.png"},
    "yellow_polymer": {"albedo": "yellow_polymer_albedo.png", "normal": "yellow_polymer_normal.png", "roughness": "yellow_polymer_roughness.png"},
    "dark_anodized": {"albedo": "dark_anodized_albedo.png", "normal": "dark_anodized_normal.png", "roughness": "dark_anodized_roughness.png", "metallic": "dark_anodized_metallic.png"},
    "rubber": {"albedo": "rubber_albedo.png", "normal": "rubber_normal.png", "roughness": "rubber_roughness.png"},
}


def ensure_pbr_textures(root: Path, size: int = 1024, force: bool = False) -> dict[str, dict[str, Path]]:
    """Generate deterministic 1K tileable PBR texture maps in `assets/textures/` if missing."""
    tex_dir = root / "assets/textures"
    tex_dir.mkdir(parents=True, exist_ok=True)
    resolved: dict[str, dict[str, Path]] = {
        name: {slot: tex_dir / fname for slot, fname in slots.items()}
        for name, slots in PBR_TEXTURE_SPECS.items()
    }
    if not force and all(p.is_file() for slots in resolved.values() for p in slots.values()):
        return resolved

    N = int(size)
    yy, xx = np.mgrid[0:N, 0:N].astype(np.float32) / float(N)

    # 1. Concrete floor: troweled concrete with expansion joints, aggregate speckles, and tire wear
    fbm_c = _tileable_fbm(N, 101, ((4, 0.40), (12, 0.28), (32, 0.18), (96, 0.10), (256, 0.04)))
    fine_c = _tileable_fbm(N, 102, ((128, 0.55), (256, 0.45)))
    # Expansion joint grooves at 0.0 and 0.5 along X and Y
    jx = np.minimum(np.abs(xx - 0.5), np.minimum(xx, 1.0 - xx))
    jy = np.minimum(np.abs(yy - 0.5), np.minimum(yy, 1.0 - yy))
    joint_mask = np.clip(1.0 - np.minimum(jx, jy) / 0.0055, 0.0, 1.0)
    wear = _tileable_fbm(N, 103, ((3, 0.65), (8, 0.35)))
    base_val = 0.32 + 0.10 * (fbm_c - 0.5) + 0.04 * (fine_c - 0.5) - 0.06 * (wear > 0.62) * (wear - 0.62)
    base_val = np.clip(base_val * (1.0 - 0.42 * joint_mask), 0.08, 0.58)
    concrete_alb = np.stack([base_val * 0.96, base_val * 1.01, base_val * 1.04], axis=-1) * 255.0
    concrete_h = np.clip(fbm_c * 0.45 + fine_c * 0.35 - joint_mask * 0.85, 0.0, 1.0)
    concrete_rough = np.clip(0.84 - 0.12 * (wear > 0.62) + 0.08 * (fine_c - 0.5) + 0.10 * joint_mask, 0.55, 0.96)
    _save_rgb(resolved["concrete_floor"]["albedo"], concrete_alb)
    _save_rgb(resolved["concrete_floor"]["normal"], _height_to_normal(concrete_h, 3.2))
    _save_gray(resolved["concrete_floor"]["roughness"], concrete_rough)

    # 2. Industrial wall panels: corrugated ribbed insulated steel cladding with vertical seams
    fbm_w = _tileable_fbm(N, 201, ((6, 0.45), (24, 0.35), (96, 0.20)))
    ribs = 0.5 + 0.5 * np.sin(xx * 8.0 * math.tau)
    rib_profile = np.clip((ribs - 0.18) / 0.64, 0.0, 1.0)
    seam_w = np.clip(1.0 - np.minimum(xx, 1.0 - xx) / 0.006, 0.0, 1.0)
    h_seam = np.clip(1.0 - np.abs(yy - 0.5) / 0.004, 0.0, 1.0)
    wall_shade = 0.62 + 0.055 * (rib_profile - 0.5) + 0.045 * (fbm_w - 0.5) - 0.16 * seam_w - 0.08 * h_seam
    wall_alb = np.stack([wall_shade * 0.95, wall_shade * 1.00, wall_shade * 1.02], axis=-1) * 255.0
    wall_h = np.clip(rib_profile * 0.55 + fbm_w * 0.12 - seam_w * 0.45 - h_seam * 0.25, 0.0, 1.0)
    wall_rough = np.clip(0.74 + 0.08 * (fbm_w - 0.5) + 0.10 * seam_w, 0.58, 0.90)
    _save_rgb(resolved["wall_panel"]["albedo"], wall_alb)
    _save_rgb(resolved["wall_panel"]["normal"], _height_to_normal(wall_h, 3.6))
    _save_gray(resolved["wall_panel"]["roughness"], wall_rough)

    # 3. Brushed stainless steel: fine directional anisotropic scratches
    rng_s = np.random.default_rng(301)
    row_streaks = rng_s.normal(0.0, 1.0, size=(N, 1)).astype(np.float32)
    row_streaks = 0.5 * row_streaks + 0.25 * np.roll(row_streaks, 1, axis=0) + 0.25 * np.roll(row_streaks, -1, axis=0)
    fine_s = _tileable_fbm(N, 302, ((16, 0.4), (64, 0.35), (256, 0.25)))
    stretch = np.clip(0.5 + 0.16 * row_streaks + 0.12 * (fine_s - 0.5), 0.0, 1.0)
    steel_v = 0.54 + 0.11 * (stretch - 0.5)
    steel_alb = np.stack([steel_v * 0.96, steel_v * 1.00, steel_v * 1.04], axis=-1) * 255.0
    steel_rough = np.clip(0.32 + 0.12 * (1.0 - stretch), 0.20, 0.52)
    steel_met = np.clip(0.84 + 0.06 * (stretch - 0.5), 0.72, 0.94)
    _save_rgb(resolved["brushed_steel"]["albedo"], steel_alb)
    _save_rgb(resolved["brushed_steel"]["normal"], _height_to_normal(stretch, 1.8))
    _save_gray(resolved["brushed_steel"]["roughness"], steel_rough)
    _save_gray(resolved["brushed_steel"]["metallic"], steel_met)

    # 4. Switchgear powder-coat: industrial grey-green enameled metal with subtle orange-peel
    peel = _tileable_fbm(N, 401, ((24, 0.35), (96, 0.40), (256, 0.25)))
    macro = _tileable_fbm(N, 402, ((4, 0.6), (12, 0.4)))
    sg_v = 0.36 + 0.045 * (macro - 0.5) + 0.025 * (peel - 0.5)
    sg_alb = np.stack([sg_v * 0.80, sg_v * 0.97, sg_v * 0.84], axis=-1) * 255.0
    sg_rough = np.clip(0.48 + 0.09 * (peel - 0.5), 0.36, 0.62)
    sg_met = np.full((N, N), 0.28, dtype=np.float32)
    _save_rgb(resolved["switchgear"]["albedo"], sg_alb)
    _save_rgb(resolved["switchgear"]["normal"], _height_to_normal(peel, 1.5))
    _save_gray(resolved["switchgear"]["roughness"], sg_rough)
    _save_gray(resolved["switchgear"]["metallic"], sg_met)

    # 5. Painted safety stripes: crisp tileable 45° diagonal yellow/black hazard bands with wear
    diag = (xx + yy) * 4.0
    stripe = ((diag - np.floor(diag)) < 0.5).astype(np.float32)
    scuff = _tileable_fbm(N, 501, ((12, 0.45), (48, 0.35), (160, 0.20)))
    edge_soft = np.clip(scuff * 0.14, 0.0, 0.14)
    y_col = np.array([232.0, 174.0, 20.0], dtype=np.float32)
    k_col = np.array([24.0, 26.0, 28.0], dtype=np.float32)
    haz_alb = stripe[:, :, None] * y_col + (1.0 - stripe[:, :, None]) * k_col
    haz_alb = np.clip(haz_alb * (0.93 + 0.14 * (scuff[:, :, None] - 0.5)), 0, 255)
    haz_h = np.clip(0.5 + 0.15 * stripe + 0.25 * (scuff - 0.5), 0.0, 1.0)
    haz_rough = np.clip(0.54 + 0.18 * edge_soft + 0.08 * (1.0 - stripe), 0.40, 0.82)
    _save_rgb(resolved["safety_stripes"]["albedo"], haz_alb)
    _save_rgb(resolved["safety_stripes"]["normal"], _height_to_normal(haz_h, 1.8))
    _save_gray(resolved["safety_stripes"]["roughness"], haz_rough)

    # 6. Yellow polymer: molded industrial Honeywell/Dräger safety yellow #E8A817
    grain_y = _tileable_fbm(N, 601, ((32, 0.35), (128, 0.45), (256, 0.20)))
    yp_base = np.array([232.0, 168.0, 23.0], dtype=np.float32)
    yp_alb = np.clip(yp_base[None, None, :] * (0.96 + 0.08 * (grain_y[:, :, None] - 0.5)), 0, 255)
    yp_rough = np.clip(0.42 + 0.10 * (grain_y - 0.5), 0.30, 0.58)
    _save_rgb(resolved["yellow_polymer"]["albedo"], yp_alb)
    _save_rgb(resolved["yellow_polymer"]["normal"], _height_to_normal(grain_y, 1.2))
    _save_gray(resolved["yellow_polymer"]["roughness"], yp_rough)

    # 7. Dark anodized aluminum/steel (#2A333C)
    grain_d = _tileable_fbm(N, 701, ((24, 0.30), (96, 0.45), (256, 0.25)))
    da_base = np.array([42.0, 51.0, 60.0], dtype=np.float32)
    da_alb = np.clip(da_base[None, None, :] * (0.92 + 0.16 * (grain_d[:, :, None] - 0.5)), 0, 255)
    da_rough = np.clip(0.40 + 0.10 * (grain_d - 0.5), 0.28, 0.55)
    da_met = np.full((N, N), 0.72, dtype=np.float32)
    _save_rgb(resolved["dark_anodized"]["albedo"], da_alb)
    _save_rgb(resolved["dark_anodized"]["normal"], _height_to_normal(grain_d, 1.4))
    _save_gray(resolved["dark_anodized"]["roughness"], da_rough)
    _save_gray(resolved["dark_anodized"]["metallic"], da_met)

    # 8. Ribbed industrial rubber
    rib_r = 0.5 + 0.5 * np.sin(yy * 48.0 * math.tau)
    noise_r = _tileable_fbm(N, 801, ((32, 0.5), (128, 0.5)))
    rub_v = 0.13 + 0.03 * rib_r + 0.025 * (noise_r - 0.5)
    rub_alb = np.stack([rub_v * 0.95, rub_v * 1.00, rub_v * 1.05], axis=-1) * 255.0
    rub_h = np.clip(0.5 * rib_r + 0.3 * noise_r, 0.0, 1.0)
    rub_rough = np.clip(0.86 + 0.08 * (noise_r - 0.5), 0.74, 0.96)
    _save_rgb(resolved["rubber"]["albedo"], rub_alb)
    _save_rgb(resolved["rubber"]["normal"], _height_to_normal(rub_h, 2.6))
    _save_gray(resolved["rubber"]["roughness"], rub_rough)

    return resolved


# ---------------------------------------------------------------------------
# USD Material authoring helpers (UsdPreviewSurface + UsdUVTexture + PrimvarReader)
# ---------------------------------------------------------------------------
def define_pbr_material(
    stage: Usd.Stage,
    mat_path: str,
    *,
    albedo_path: str | None = None,
    normal_path: str | None = None,
    roughness_path: str | None = None,
    metallic_path: str | None = None,
    diffuse_color: tuple[float, float, float] = (0.5, 0.5, 0.5),
    metallic: float = 0.0,
    roughness: float = 0.5,
    emissive_color: tuple[float, float, float] | None = None,
    emissive_texture_path: str | None = None,
    emissive_scale: float = 0.60,
    opacity: float = 1.0,
    use_alpha_opacity: bool = False,
    wrap: str = "repeat",
) -> UsdShade.Material:
    """Create a UsdPreviewSurface material wired with UsdUVTexture + UsdPrimvarReader_float2."""
    mat = UsdShade.Material.Define(stage, mat_path)
    surf = UsdShade.Shader.Define(stage, f"{mat_path}/Surface")
    surf.CreateIdAttr("UsdPreviewSurface")

    needs_uv = any(p is not None for p in (albedo_path, normal_path, roughness_path, metallic_path, emissive_texture_path))
    reader = None
    if needs_uv:
        reader = UsdShade.Shader.Define(stage, f"{mat_path}/StReader")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        # String per UsdPreviewSurface spec (RTX ignores Token varname!)
        reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    def make_tex(name: str, asset_path: str, colorspace: str, out_name: str, out_type,
                 scale=None, bias=None) -> UsdShade.Shader:
        tex = UsdShade.Shader.Define(stage, f"{mat_path}/{name}")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(asset_path))
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set(wrap)
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set(wrap)
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(colorspace)
        if scale is not None:
            tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale))
        if bias is not None:
            tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*bias))
        tex.CreateOutput(out_name, out_type)
        return tex

    if albedo_path is not None:
        albedo_tex = make_tex("AlbedoTex", albedo_path, "sRGB", "rgb", Sdf.ValueTypeNames.Float3)
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(albedo_tex.ConnectableAPI(), "rgb")
        if use_alpha_opacity:
            albedo_tex.CreateOutput("a", Sdf.ValueTypeNames.Float)
            surf.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(albedo_tex.ConnectableAPI(), "a")
            surf.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.15)
    else:
        surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*diffuse_color))

    if normal_path is not None:
        norm_tex = make_tex(
            "NormalTex", normal_path, "raw", "rgb", Sdf.ValueTypeNames.Float3,
            scale=(2.0, 2.0, 2.0, 1.0), bias=(-1.0, -1.0, -1.0, 0.0),
        )
        surf.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(norm_tex.ConnectableAPI(), "rgb")

    if roughness_path is not None:
        r_tex = make_tex("RoughnessTex", roughness_path, "raw", "r", Sdf.ValueTypeNames.Float)
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(r_tex.ConnectableAPI(), "r")
    else:
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))

    if metallic_path is not None:
        m_tex = make_tex("MetallicTex", metallic_path, "raw", "r", Sdf.ValueTypeNames.Float)
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).ConnectToSource(m_tex.ConnectableAPI(), "r")
    else:
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))

    if emissive_texture_path is not None:
        s = float(emissive_scale)
        e_tex = make_tex("EmissiveTex", emissive_texture_path, "sRGB", "rgb", Sdf.ValueTypeNames.Float3,
                         scale=(s, s, s, 1.0))
        surf.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(e_tex.ConnectableAPI(), "rgb")
    elif emissive_color is not None:
        surf.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive_color))

    if not use_alpha_opacity and opacity < 0.999:
        surf.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
        surf.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.48)

    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    return mat


def _bind_mat(prim: Usd.Prim, material: UsdShade.Material) -> None:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def _apply_box_collider(prim: Usd.Prim) -> None:
    """Apply lightweight analytical boundingCube PhysX collider."""
    UsdPhysics.CollisionAPI.Apply(prim)
    mc = UsdPhysics.MeshCollisionAPI.Apply(prim)
    mc.CreateApproximationAttr("boundingCube")


def _define_mesh(
    stage: Usd.Stage,
    path: str,
    points: list[tuple[float, float, float]],
    counts: list[int],
    indices: list[int],
    *,
    normals: list[tuple[float, float, float]] | None = None,
    st: list[tuple[float, float]] | None = None,
    material: UsdShade.Material | None = None,
    double_sided: bool = False,
    solid: bool = False,
    no_shadow: bool = False,
) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    pts = Vt.Vec3fArray([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in points])
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(indices))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(bool(double_sided))
    if normals is not None:
        mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(float(n[0]), float(n[1]), float(n[2])) for n in normals]))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if st is not None:
        pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec2fArray([Gf.Vec2f(float(u), float(v)) for u, v in st]))
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(pts))
    if material is not None:
        _bind_mat(mesh.GetPrim(), material)
    if solid:
        _apply_box_collider(mesh.GetPrim())
    if no_shadow:
        UsdGeom.PrimvarsAPI(mesh.GetPrim()).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    return mesh


# ---------------------------------------------------------------------------
# Smooth polygonal USD geometry builders (boxes with world-UVs, 48-seg cylinders, bezels)
# ---------------------------------------------------------------------------
def uv_box_mesh(
    stage: Usd.Stage,
    path: str,
    xyz: tuple[float, float, float],
    size: tuple[float, float, float],
    material: UsdShade.Material,
    *,
    tile_m: float = 1.0,
    solid: bool = False,
    no_shadow: bool = False,
) -> UsdGeom.Mesh:
    """Create a 24-vertex box UsdGeom.Mesh with crisp normals and world-scaled box-projected UVs."""
    sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    t = max(0.05, float(tile_m))

    # 6 faces (4 vertices each) with outward CCW winding and world-meter-scaled UVs
    faces = [
        # +X face
        ([(hx, -hy, -hz), (hx, hy, -hz), (hx, hy, hz), (hx, -hy, hz)],
         (1, 0, 0), [(0, 0), (sy / t, 0), (sy / t, sz / t), (0, sz / t)]),
        # -X face
        ([(-hx, hy, -hz), (-hx, -hy, -hz), (-hx, -hy, hz), (-hx, hy, hz)],
         (-1, 0, 0), [(0, 0), (sy / t, 0), (sy / t, sz / t), (0, sz / t)]),
        # +Y face
        ([(hx, hy, -hz), (-hx, hy, -hz), (-hx, hy, hz), (hx, hy, hz)],
         (0, 1, 0), [(0, 0), (sx / t, 0), (sx / t, sz / t), (0, sz / t)]),
        # -Y face
        ([(-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz)],
         (0, -1, 0), [(0, 0), (sx / t, 0), (sx / t, sz / t), (0, sz / t)]),
        # +Z face
        ([(-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)],
         (0, 0, 1), [(0, 0), (sx / t, 0), (sx / t, sy / t), (0, sy / t)]),
        # -Z face
        ([(-hx, hy, -hz), (hx, hy, -hz), (hx, -hy, -hz), (-hx, -hy, -hz)],
         (0, 0, -1), [(0, 0), (sx / t, 0), (sx / t, sy / t), (0, sy / t)]),
    ]
    pts: list[tuple[float, float, float]] = []
    nrms: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    counts: list[int] = []
    indices: list[int] = []
    for verts, nrm, face_uv in faces:
        base = len(pts)
        pts.extend(verts)
        nrms.extend([nrm] * 4)
        uvs.extend(face_uv)
        counts.append(4)
        indices.extend([base, base + 1, base + 2, base + 3])

    mesh = _define_mesh(stage, path, pts, counts, indices, normals=nrms, st=uvs,
                        material=material, solid=solid, no_shadow=no_shadow)
    UsdGeom.XformCommonAPI(mesh).SetTranslate(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
    return mesh


def smooth_cylinder_mesh(
    stage: Usd.Stage,
    path: str,
    xyz: tuple[float, float, float],
    axis: str,
    radius: float,
    length: float,
    material: UsdShade.Material,
    *,
    segments: int = 48,
    tile_m: float = 0.6,
    solid: bool = False,
    bevel: float = 0.0,
) -> UsdGeom.Mesh:
    """Create a smooth 48-segment cylinder UsdGeom.Mesh along X, Y, or Z with smooth side normals."""
    r = float(radius)
    hl = float(length) * 0.5
    seg = max(12, int(segments))
    t = max(0.05, float(tile_m))
    circ = math.tau * r
    bev = min(float(bevel), r * 0.25, hl * 0.35) if bevel > 0.0 else 0.0

    def to_axis(a_val: float, u_val: float, v_val: float) -> tuple[float, float, float]:
        if axis == "X":
            return (a_val, u_val, v_val)
        if axis == "Y":
            return (v_val, a_val, u_val)
        return (u_val, v_val, a_val)  # Z

    pts: list[tuple[float, float, float]] = []
    nrms: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    counts: list[int] = []
    indices: list[int] = []

    # Barrel profile rings (a_coord, ring_radius)
    if bev > 0.0:
        rings = [(-hl, r - bev), (-hl + bev, r), (hl - bev, r), (hl, r - bev)]
    else:
        rings = [(-hl, r), (hl, r)]

    ring_offsets = []
    for r_idx, (a_c, r_c) in enumerate(rings):
        ring_offsets.append(len(pts))
        v_uv = (a_c + hl) / t
        for i in range(seg + 1):
            phi = math.tau * (i / seg)
            cu, sv = math.cos(phi), math.sin(phi)
            pts.append(to_axis(a_c, r_c * cu, r_c * sv))
            if bev > 0.0 and r_idx == 0:
                na, nr = -0.7071, 0.7071
            elif bev > 0.0 and r_idx == len(rings) - 1:
                na, nr = 0.7071, 0.7071
            else:
                na, nr = 0.0, 1.0
            nrms.append(to_axis(na, nr * cu, nr * sv))
            uvs.append(((i / seg) * circ / t, v_uv))

    for r_idx in range(len(rings) - 1):
        off0 = ring_offsets[r_idx]
        off1 = ring_offsets[r_idx + 1]
        for i in range(seg):
            counts.append(4)
            # Outward CCW winding
            indices.extend([off0 + i, off1 + i, off1 + i + 1, off0 + i + 1])

    # End caps with crisp flat normals
    r_cap = r - bev
    for sign_a in (-1.0, 1.0):
        a_c = sign_a * hl
        c_idx = len(pts)
        pts.append(to_axis(a_c, 0.0, 0.0))
        nrms.append(to_axis(sign_a, 0.0, 0.0))
        uvs.append((0.5, 0.5))
        rim_start = len(pts)
        for i in range(seg):
            phi = math.tau * (i / seg)
            cu, sv = math.cos(phi), math.sin(phi)
            pts.append(to_axis(a_c, r_cap * cu, r_cap * sv))
            nrms.append(to_axis(sign_a, 0.0, 0.0))
            uvs.append((0.5 + 0.5 * cu, 0.5 + 0.5 * sv))
        for i in range(seg):
            nxt = (i + 1) % seg
            counts.append(3)
            if sign_a > 0:
                indices.extend([c_idx, rim_start + i, rim_start + nxt])
            else:
                indices.extend([c_idx, rim_start + nxt, rim_start + i])

    mesh = _define_mesh(stage, path, pts, counts, indices, normals=nrms, st=uvs,
                        material=material, solid=solid)
    UsdGeom.XformCommonAPI(mesh).SetTranslate(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
    return mesh


def beveled_bezel_x(
    stage: Usd.Stage,
    path: str,
    r_in: float,
    r_out: float,
    x_front: float,
    x_back: float,
    material: UsdShade.Material,
    *,
    segments: int = 48,
) -> UsdGeom.Mesh:
    """Create a smooth 48-segment chamfered circular bezel facing -X (outward from panel)."""
    seg = max(24, int(segments))
    r_mid_in = r_in + (r_out - r_in) * 0.24
    r_mid_out = r_out - (r_out - r_in) * 0.22
    x_chamf = x_front + (x_back - x_front) * 0.28

    # Profile cross-section around circumference (x, r) going from back-inner -> front-inner -> front-outer -> back-outer
    profile = [
        (x_back, r_in),
        (x_chamf, r_in),
        (x_front, r_mid_in),
        (x_front, r_mid_out),
        (x_chamf, r_out),
        (x_back, r_out),
    ]
    # Corresponding 2D outward normals (nx, nr) in (x, r) plane
    p_norms = [
        (0.0, -1.0),
        (-0.55, -0.83),
        (-0.92, -0.38),
        (-0.92, +0.38),
        (-0.55, +0.83),
        (0.0, +1.0),
    ]

    pts: list[tuple[float, float, float]] = []
    nrms: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    counts: list[int] = []
    indices: list[int] = []

    n_prof = len(profile)
    for i in range(seg + 1):
        phi = math.tau * (i / seg)
        cy, sz = math.cos(phi), math.sin(phi)
        u_coord = (i / seg) * 2.0
        for p_idx, ((px, pr), (nx, nr)) in enumerate(zip(profile, p_norms)):
            pts.append((px, pr * cy, pr * sz))
            nrms.append((nx, nr * cy, nr * sz))
            uvs.append((u_coord, p_idx / float(n_prof - 1)))

    for i in range(seg):
        a = i * n_prof
        b = (i + 1) * n_prof
        for k in range(n_prof - 1):
            counts.append(4)
            indices.extend([a + k, b + k, b + k + 1, a + k + 1])

    return _define_mesh(stage, path, pts, counts, indices, normals=nrms, st=uvs, material=material, double_sided=True)


def textured_plane_x(
    stage: Usd.Stage,
    path: str,
    center_xyz: tuple[float, float, float],
    width_y: float,
    height_z: float,
    material: UsdShade.Material,
    *,
    double_sided: bool = False,
    no_shadow: bool = False,
) -> UsdGeom.Mesh:
    """Create a front-facing (-X normal) UV-mapped plane.

    Viewing along +X (station camera): +u_m = -y_local (right), +v_m = +z_local (up).
    st=(0,0) maps to bottom-left (+y, -z); st=(1,1) maps to top-right (-y, +z).
    """
    cx, cy, cz = float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2])
    hw, hh = float(width_y) * 0.5, float(height_z) * 0.5
    pts = [
        (cx, cy + hw, cz - hh),  # bottom-left on camera
        (cx, cy - hw, cz - hh),  # bottom-right on camera
        (cx, cy - hw, cz + hh),  # top-right on camera
        (cx, cy + hw, cz + hh),  # top-left on camera
    ]
    nrms = [(-1.0, 0.0, 0.0)] * 4
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    return _define_mesh(stage, path, pts, [4], [0, 1, 2, 3], normals=nrms, st=uvs,
                        material=material, double_sided=double_sided, no_shadow=no_shadow)


def textured_disc_x(
    stage: Usd.Stage,
    path: str,
    center_xyz: tuple[float, float, float],
    radius: float,
    material: UsdShade.Material,
    *,
    segments: int = 48,
    no_shadow: bool = False,
) -> UsdGeom.Mesh:
    """Create a 48-segment circular disc facing -X with upright radial st UVs."""
    cx, cy, cz = float(center_xyz[0]), float(center_xyz[1]), float(center_xyz[2])
    r = float(radius)
    seg = max(24, int(segments))
    pts = [(cx, cy, cz)]
    uvs = [(0.5, 0.5)]
    for i in range(seg):
        phi = math.tau * (i / seg)
        u_m = r * math.cos(phi)  # right on camera = -y_local
        v_m = r * math.sin(phi)  # up on camera = +z_local
        pts.append((cx, cy - u_m, cz + v_m))
        uvs.append((0.5 + 0.5 * math.cos(phi), 0.5 + 0.5 * math.sin(phi)))
    counts = [3] * seg
    indices: list[int] = []
    for i in range(seg):
        indices.extend([0, 1 + i, 1 + (i + 1) % seg])
    nrms = [(-1.0, 0.0, 0.0)] * len(pts)
    return _define_mesh(stage, path, pts, counts, indices, normals=nrms, st=uvs,
                        material=material, double_sided=False, no_shadow=no_shadow)


def textured_floor_quad(
    stage: Usd.Stage,
    path: str,
    center_xy: tuple[float, float],
    size_xy: tuple[float, float],
    z: float,
    material: UsdShade.Material,
    *,
    yaw_deg: float = 0.0,
) -> UsdGeom.Mesh:
    """Create an upward-facing (+Z) UV-mapped floor decal quad (never casts shadows)."""
    cx, cy = float(center_xy[0]), float(center_xy[1])
    hx, hy = float(size_xy[0]) * 0.5, float(size_xy[1]) * 0.5
    ang = math.radians(float(yaw_deg))
    c, s = math.cos(ang), math.sin(ang)

    def rot(lx: float, ly: float) -> tuple[float, float, float]:
        return (cx + lx * c - ly * s, cy + lx * s + ly * c, float(z))

    pts = [rot(-hx, -hy), rot(hx, -hy), rot(hx, hy), rot(-hx, hy)]
    nrms = [(0.0, 0.0, 1.0)] * 4
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    return _define_mesh(stage, path, pts, [4], [0, 1, 2, 3], normals=nrms, st=uvs,
                        material=material, double_sided=False, no_shadow=True)


def bolted_flange(
    stage: Usd.Stage,
    path: str,
    xyz: tuple[float, float, float],
    axis: str,
    r_flange: float,
    thickness: float,
    steel_mat: UsdShade.Material,
    bolt_mat: UsdShade.Material,
    *,
    n_bolts: int = 8,
    segments: int = 48,
) -> None:
    """Author a realistic smooth circular bolted flange ring with hex bolt heads."""
    UsdGeom.Xform.Define(stage, path)
    smooth_cylinder_mesh(stage, f"{path}/Ring", xyz, axis, r_flange, thickness, steel_mat,
                         segments=segments, bevel=thickness * 0.14)
    r_bolt_ring = r_flange * 0.80
    r_bolt = max(0.008, r_flange * 0.065)
    bolt_len = thickness * 1.45
    cx, cy, cz = xyz
    for k in range(n_bolts):
        phi = math.tau * (k / n_bolts)
        du, dv = r_bolt_ring * math.cos(phi), r_bolt_ring * math.sin(phi)
        if axis == "X":
            b_xyz = (cx, cy + du, cz + dv)
        elif axis == "Y":
            b_xyz = (cx + dv, cy, cz + du)
        else:
            b_xyz = (cx + du, cy + dv, cz)
        smooth_cylinder_mesh(stage, f"{path}/Bolt{k}", b_xyz, axis, r_bolt, bolt_len, bolt_mat, segments=6)


# ---------------------------------------------------------------------------
# Realistic 4-instrument instanceable hardware classes & station mounting
# ---------------------------------------------------------------------------
def build_instrument_hardware_classes(scene) -> None:
    """Author instanceable 3D hardware templates under `/World/InstrumentMeshes/{T,G,H,C}_Hardware`.

    Keeping the static 48-seg housings, bezels, screws, probes, hoods, and cable glands in
    instanceable class prims keeps VRAM & `.usda` size minimal while allowing per-station
    dynamic overrides on `NeedlePivot`, `Reading`, `Dial`, and `ID`.
    """
    stage = scene.stage
    stage.CreateClassPrim("/World/InstrumentMeshes")
    mats = scene.materials

    # ---- T: Temperature WIKA/Ashcroft stainless analog housing ----
    t_root = "/World/InstrumentMeshes/T_Hardware"
    UsdGeom.Xform.Define(stage, t_root)
    # 48-seg brushed steel cylindrical case behind dial (x in [-0.004, +0.102])
    smooth_cylinder_mesh(stage, f"{t_root}/Housing", (0.049, 0.0, 0.0), "X", 0.176, 0.106,
                         mats["steel"], segments=48, tile_m=0.35, bevel=0.008)
    # Rear stainless mounting flange & clamp plate
    smooth_cylinder_mesh(stage, f"{t_root}/RearFlange", (0.103, 0.0, 0.0), "X", 0.184, 0.010,
                         mats["dark"], segments=48, tile_m=0.35)
    # Smooth 48-seg chamfered front stainless bezel (r_in=0.145, r_out=0.176, x_front=-0.014)
    beveled_bezel_x(stage, f"{t_root}/Bezel", 0.145, 0.176, -0.014, 0.002, mats["steel"], segments=48)
    # 4 bezel hex screws at 45/135/225/315 deg
    for k, ang_d in enumerate((45, 135, 225, 315)):
        ar = math.radians(ang_d)
        sy = -0.161 * math.cos(ar)
        sz = 0.161 * math.sin(ar)
        smooth_cylinder_mesh(stage, f"{t_root}/Screw{k}", (-0.015, sy, sz), "X", 0.0065, 0.005,
                             mats["dark"], segments=12)
    # Brass bottom process stem + hex nut (recessed at x=+0.055 so never collides with front ID plate)
    smooth_cylinder_mesh(stage, f"{t_root}/BrassNut", (0.055, 0.0, -0.188), "Z", 0.024, 0.026,
                         mats["brass"], segments=6)
    smooth_cylinder_mesh(stage, f"{t_root}/BrassStem", (0.055, 0.0, -0.220), "Z", 0.015, 0.052,
                         mats["brass"], segments=24)

    # ---- G: Gas CH4 Honeywell/Dräger industrial yellow housing ----
    g_root = "/World/InstrumentMeshes/G_Hardware"
    UsdGeom.Xform.Define(stage, g_root)
    # Main industrial yellow polymer enclosure (0.34 x 0.39 m, depth 0.104 m)
    uv_box_mesh(stage, f"{g_root}/Enclosure", (0.052, 0.0, 0.0), (0.104, 0.340, 0.390),
                mats["yellow"], tile_m=0.35)
    # Protective top weather hood overhanging above screen (clear of OLED view!)
    uv_box_mesh(stage, f"{g_root}/HoodTop", (0.032, 0.0, 0.198), (0.144, 0.352, 0.018),
                mats["yellow"], tile_m=0.35)
    for k, sy in enumerate((-0.172, 0.172)):
        uv_box_mesh(stage, f"{g_root}/HoodSide{k}", (0.008, sy, 0.168), (0.088, 0.012, 0.068),
                    mats["yellow"], tile_m=0.35)
    # Recessed dark screen bezel around active OLED (center z=+0.040, active 0.26 x 0.135)
    uv_box_mesh(stage, f"{g_root}/ScreenFrame", (-0.002, 0.0, 0.040), (0.008, 0.278, 0.153),
                mats["dark"], tile_m=0.3)
    # 4 corner stainless screws
    for k, (sy, sz) in enumerate(((-0.146, 0.170), (0.146, 0.170), (-0.146, -0.170), (0.146, -0.170))):
        smooth_cylinder_mesh(stage, f"{g_root}/Screw{k}", (-0.002, sy, sz), "X", 0.006, 0.005,
                             mats["steel"], segments=12)
    # 3 status LEDs (green / amber / red) below screen
    for k, (sy, lmat) in enumerate(((0.058, "led_green"), (0.0, "led_amber"), (-0.058, "led_red"))):
        smooth_cylinder_mesh(stage, f"{g_root}/LedBezel{k}", (-0.002, sy, -0.062), "X", 0.012, 0.006,
                             mats["dark"], segments=18)
        smooth_cylinder_mesh(stage, f"{g_root}/Led{k}", (-0.005, sy, -0.062), "X", 0.0085, 0.004,
                             mats[lmat], segments=18)
    # Bottom flame-arrestor sensor cartridge & sintered stainless grille + brass cable gland
    uv_box_mesh(stage, f"{g_root}/SensorHousing", (0.004, 0.0, -0.135), (0.026, 0.220, 0.082),
                mats["dark"], tile_m=0.25)
    for k in range(7):
        smooth_cylinder_mesh(stage, f"{g_root}/FlameGrille{k}", (-0.010, 0.028 * (k - 3), -0.135), "X",
                             0.0085, 0.006, mats["steel"], segments=18)
    smooth_cylinder_mesh(stage, f"{g_root}/CableGlandNut", (0.052, 0.0, -0.205), "Z", 0.020, 0.022,
                         mats["brass"], segments=6)
    smooth_cylinder_mesh(stage, f"{g_root}/CableGland", (0.052, 0.0, -0.228), "Z", 0.013, 0.032,
                         mats["rubber"], segments=24)

    # ---- H: Humidity Vaisala/Testo grey-teal IP65 housing ----
    h_root = "/World/InstrumentMeshes/H_Hardware"
    UsdGeom.Xform.Define(stage, h_root)
    uv_box_mesh(stage, f"{h_root}/Enclosure", (0.051, 0.0, 0.0), (0.102, 0.330, 0.370),
                mats["teal"], tile_m=0.35)
    uv_box_mesh(stage, f"{h_root}/ScreenFrame", (-0.002, 0.0, 0.035), (0.008, 0.268, 0.148),
                mats["dark"], tile_m=0.3)
    for k, (sy, sz) in enumerate(((-0.142, 0.162), (0.142, 0.162), (-0.142, -0.162), (0.142, -0.162))):
        smooth_cylinder_mesh(stage, f"{h_root}/Screw{k}", (-0.002, sy, sz), "X", 0.0065, 0.005,
                             mats["steel"], segments=12)
    # Vent slots in lower fascia
    for k in range(5):
        uv_box_mesh(stage, f"{h_root}/Vent{k}", (-0.002, 0.034 * (k - 2), -0.118), (0.010, 0.014, 0.062),
                    mats["dark"], tile_m=0.2)
    # External brushed stainless humidity probe with sintered tip on bottom-right (x=+0.050)
    smooth_cylinder_mesh(stage, f"{h_root}/ProbeCollar", (0.050, -0.095, -0.192), "Z", 0.018, 0.018,
                         mats["dark"], segments=24)
    smooth_cylinder_mesh(stage, f"{h_root}/ProbeShaft", (0.050, -0.095, -0.224), "Z", 0.012, 0.054,
                         mats["steel"], segments=32)
    smooth_cylinder_mesh(stage, f"{h_root}/ProbeFilter", (0.050, -0.095, -0.258), "Z", 0.010, 0.022,
                         mats["dark"], segments=32)
    smooth_cylinder_mesh(stage, f"{h_root}/CableGland", (0.050, 0.082, -0.205), "Z", 0.012, 0.042,
                         mats["rubber"], segments=24)

    # ---- C: CO2 NDIR dark anodized industrial monitor ----
    c_root = "/World/InstrumentMeshes/C_Hardware"
    UsdGeom.Xform.Define(stage, c_root)
    uv_box_mesh(stage, f"{c_root}/Enclosure", (0.052, 0.0, 0.0), (0.102, 0.340, 0.340),
                mats["dark"], tile_m=0.35)
    uv_box_mesh(stage, f"{c_root}/FrontBezel", (0.004, 0.0, 0.0), (0.008, 0.326, 0.326),
                mats["panel"], tile_m=0.35)
    uv_box_mesh(stage, f"{c_root}/ScreenFrame", (-0.0015, 0.0, 0.030), (0.007, 0.278, 0.148),
                mats["dark"], tile_m=0.3)
    # Side NDIR intake vents (left & right faces)
    for s_idx, sy in enumerate((-0.171, 0.171)):
        for k in range(5):
            uv_box_mesh(stage, f"{c_root}/SideVent{s_idx}_{k}", (0.048, sy, -0.060 + k * 0.032),
                        (0.052, 0.005, 0.012), mats["rubber"], tile_m=0.2)
    # Bottom 3-color status LED bar
    for k, (sy, lmat) in enumerate(((0.072, "led_green"), (0.0, "led_amber"), (-0.072, "led_red"))):
        uv_box_mesh(stage, f"{c_root}/LedBar{k}", (-0.005, sy, -0.102), (0.006, 0.054, 0.018),
                    mats[lmat], tile_m=0.2)
    smooth_cylinder_mesh(stage, f"{c_root}/CableGland", (0.051, 0.0, -0.188), "Z", 0.014, 0.038,
                         mats["rubber"], segments=24)


def mount_mandatory_instrument(
    scene,
    station_id: str,
    suffix: str,
    kind: str,
    y_side: float,
    dial_material: UsdShade.Material,
    id_material: UsdShade.Material,
) -> str:
    """Mount one realistic mandatory instrument under `/World/Stations/{station_id}/{ident}`."""
    stage = scene.stage
    ident = station_id + suffix
    inst_path = f"/World/Stations/{station_id}/{ident}"
    root = UsdGeom.Xform.Define(stage, inst_path)
    UsdGeom.XformCommonAPI(root).SetTranslate(Gf.Vec3d(0.0, float(y_side), 0.0))

    # Instanceable 3D hardware body (preserves `/Body` prim path for check_factory_v2.py)
    body = UsdGeom.Xform.Define(stage, f"{inst_path}/Body")
    body.GetPrim().GetReferences().AddInternalReference(f"/World/InstrumentMeshes/{suffix}_Hardware")
    body.GetPrim().SetInstanceable(True)

    # Rear steel DIN clamp connecting housing to panel backboard
    uv_box_mesh(stage, f"{inst_path}/Clamp", (0.114, 0.0, 0.0), (0.024, 0.28, 0.28),
                scene.materials["steel"], tile_m=0.4)

    # Instrument-specific static front face (for T: high-res 1024x1024 dial + subtle AR glass)
    if kind == "temperature":
        textured_disc_x(stage, f"{inst_path}/Dial", (-0.006, 0.0, 0.0), 0.145, dial_material, segments=48)
        # Subtle anti-reflective glass lens (does not cast shadow so dial stays bright & crisp)
        textured_disc_x(stage, f"{inst_path}/Glass", (-0.013, 0.0, 0.0), 0.145,
                        scene.materials["glass"], segments=48, no_shadow=True)

    # Crisp anodized metallic ID nameplate below housing (replaces pixel-font /ID!)
    uv_box_mesh(stage, f"{inst_path}/IDBacking", (0.001, 0.0, -0.235), (0.008, 0.136, 0.042),
                scene.materials["dark"], tile_m=0.2)
    textured_plane_x(stage, f"{inst_path}/ID", (-0.004, 0.0, -0.235), 0.130, 0.036, id_material)
    return inst_path


def author_temperature_needle(scene, inst_path: str, value: float) -> None:
    """Author 3D tapered red needle (#D91E18) on `NeedlePivot` Xform + dark center cap."""
    stage = scene.stage
    pivot_path = f"{inst_path}/NeedlePivot"
    pivot = UsdGeom.Xform.Define(stage, pivot_path)
    # Contract 1: angle_deg = 225 - 270*val/120; CW from 12 o'clock = -135 + 270*val/120
    # Positive rotateX moves +Z (12 o'clock) toward -Y (+u_m right = clockwise)!
    val = max(0.0, min(120.0, float(value)))
    cw_from_12 = -135.0 + 270.0 * (val / 120.0)
    ops = [op for op in pivot.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeRotateX]
    rot_op = ops[0] if ops else pivot.AddRotateXOp(UsdGeom.XformOp.PrecisionDouble)
    rot_op.Set(float(cw_from_12))

    # Tapered 3D needle pointing straight UP (+Z) in pivot local frame
    x_n = -0.009
    r_tip = 0.118
    r_tail = 0.026
    w_hub = 0.0058
    w_tip = 0.0016
    w_tail = 0.0046
    pts = [
        (x_n, -w_tip, r_tip),
        (x_n, -w_hub, 0.0),
        (x_n, -w_tail, -r_tail),
        (x_n, +w_tail, -r_tail),
        (x_n, +w_hub, 0.0),
        (x_n, +w_tip, r_tip),
    ]
    nrms = [(-1.0, 0.0, 0.0)] * 6
    _define_mesh(stage, f"{pivot_path}/Needle", pts, [6], [0, 1, 2, 3, 4, 5],
                 normals=nrms, material=scene.materials["needle_red"], double_sided=True, no_shadow=True)
    # Dark anodized center hub cap (r = 0.014 m, 32-seg smooth cylinder)
    smooth_cylinder_mesh(stage, f"{pivot_path}/CenterCap", (-0.0105, 0.0, 0.0), "X", 0.014, 0.006,
                         scene.materials["dark"], segments=32)


def author_digital_screen(
    scene,
    inst_path: str,
    kind: str,
    screen_material: UsdShade.Material,
) -> None:
    """Author textured 1024x512 OLED `Reading` plane at exact Contract 1 screen coordinates."""
    # Contract 1 §2.2:
    #   C: (u_c, +0.030), 0.26 x 0.13 m
    #   H: (u_h, +0.035), 0.25 x 0.13 m
    #   G: (u_g, +0.040), 0.26 x 0.135 m
    z_off, width_y, height_z = {
        "carbon_dioxide": (0.030, 0.260, 0.130),
        "humidity": (0.035, 0.250, 0.130),
        "gas": (0.040, 0.260, 0.135),
    }[kind]
    textured_plane_x(scene.stage, f"{inst_path}/Reading", (-0.0065, 0.0, z_off),
                     width_y, height_z, screen_material, no_shadow=True)


def build_station_lower_bar(
    scene,
    station_id: str,
    zone: str,
    plate_mat: UsdShade.Material,
    tag_mat: UsdShade.Material,
    badge_mat: UsdShade.Material,
) -> None:
    """Mount flush-plane AprilTag (center), Station Plate (left), and Zone Badge (right).

    Per Contract 1 §2.1:
      - AprilTag plane at x_local = -0.006 m (coplanar with instrument faces for zero parallax!)
      - Center (u_m = 0.000, v_m = -0.345), quiet zone 0.190 x 0.190 m, inner black square 0.150 x 0.150 m
      - Left plate `STATION <ID>` at u_m = -0.45 m (y_local = +0.45 m), 0.52 x 0.12 m
      - Right zone badge at u_m = +0.45 m (y_local = -0.45 m), 0.52 x 0.12 m
    """
    stage = scene.stage
    base = f"/World/Stations/{station_id}"
    dark = scene.materials["dark"]
    steel = scene.materials["steel"]

    # Flush mounting rail behind lower nameplate/tag row spanning full panel width
    uv_box_mesh(stage, f"{base}/LowerMountRail", (0.052, 0.0, -0.345), (0.102, 1.54, 0.055),
                steel, tile_m=0.4)

    # Center AprilTag standoff housing (recessed slightly behind x=-0.006) + exact 0.190x0.190 tag plane
    uv_box_mesh(stage, f"{base}/AprilTagBracket", (0.049, 0.0, -0.345), (0.106, 0.204, 0.204),
                dark, tile_m=0.25)
    textured_plane_x(
        stage,
        f"{base}/AprilTag",
        (-0.006, -APRILTAG_CENTER_UV_M[0], APRILTAG_CENTER_UV_M[1]),
        APRILTAG_QUIET_SIZE_M,
        APRILTAG_QUIET_SIZE_M,
        tag_mat,
        no_shadow=True,
    )

    # Left metallic station plate (`STATION <ID>`): u_m = -0.45 -> y_local = +0.45
    y_left = -PLATE_LEFT_UV_M[0]
    z_bar = PLATE_LEFT_UV_M[1]
    uv_box_mesh(stage, f"{base}/PlateBracket", (0.050, y_left, z_bar),
                (0.108, PLATE_SIZE_M[0] + 0.014, PLATE_SIZE_M[1] + 0.014), dark, tile_m=0.3)
    textured_plane_x(stage, f"{base}/Plate", (-0.006, y_left, z_bar),
                     PLATE_SIZE_M[0], PLATE_SIZE_M[1], plate_mat, no_shadow=True)

    # Right zone & safety badge: u_m = +0.45 -> y_local = -0.45
    y_right = -PLATE_RIGHT_UV_M[0]
    uv_box_mesh(stage, f"{base}/ZoneBadgeBracket", (0.050, y_right, z_bar),
                (0.108, PLATE_SIZE_M[0] + 0.014, PLATE_SIZE_M[1] + 0.014), dark, tile_m=0.3)
    textured_plane_x(stage, f"{base}/ZoneBadge", (-0.006, y_right, z_bar),
                     PLATE_SIZE_M[0], PLATE_SIZE_M[1], badge_mat, no_shadow=True)


# ---------------------------------------------------------------------------
# High-res dynamic texture caching helper for USD scene builder
# ---------------------------------------------------------------------------
def _save_pil_if_changed(path: Path, pil_image: Image.Image) -> None:
    import io
    path.parent.mkdir(parents=True, exist_ok=True)
    buf = io.BytesIO()
    pil_image.save(buf, format="PNG", optimize=True)
    data = buf.getvalue()
    if not path.is_file() or path.read_bytes() != data:
        path.write_bytes(data)


def generate_station_v2_textures(
    tex_root: Path,
    stations: Iterable,
    eval_values: dict[str, dict],
) -> dict[str, Path]:
    """Generate all crisp PNG textures in `scenes/textures/v2/` for stations & instruments.

    Returns a dictionary mapping logical texture keys to absolute file paths.
    """
    tex_root.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}

    # 1. Shared 1024x1024 WIKA Temperature dial (without needle — needle is 3D NeedlePivot!)
    dial_path = tex_root / "dial_temperature_wika.png"
    _save_pil_if_changed(dial_path, render_temperature_dial(size_px=1024, with_needle=False))
    paths["dial_temp"] = dial_path

    # 2. Per-station AprilTags (1..16), metallic station plates, zone badges, and instrument ID plates
    accent_by_suffix = {
        "T": (217, 30, 24),
        "G": (232, 168, 23),
        "H": (102, 240, 255),
        "C": (175, 205, 232),
    }
    for s in stations:
        tag_id = STATION_TAG_IDS[s.id]
        tag_p = tex_root / f"apriltag_36h11_{tag_id:02d}.png"
        _save_pil_if_changed(tag_p, render_apriltag_plate(tag_id, total_px=760))
        paths[f"tag_{s.id}"] = tag_p

        plate_p = tex_root / f"plate_{s.id}.png"
        _save_pil_if_changed(plate_p, render_station_plate(s.id))
        paths[f"plate_{s.id}"] = plate_p

        badge_p = tex_root / f"badge_{s.id}.png"
        _save_pil_if_changed(badge_p, render_zone_badge(s.zone, s.id))
        paths[f"badge_{s.id}"] = badge_p

        for suffix in ("T", "G", "H", "C"):
            ident = s.id + suffix
            id_p = tex_root / f"id_{ident}.png"
            _save_pil_if_changed(id_p, render_instrument_id_plate(ident, accent_by_suffix[suffix]))
            paths[f"id_{ident}"] = id_p

    # 3. Digital OLED reading textures deduplicated by (kind, formatted_value) for both variants!
    for variant_name in ("normal", "deviation"):
        vals = eval_values[variant_name]
        for s in stations:
            for suffix, kind in (("G", "gas"), ("H", "humidity"), ("C", "carbon_dioxide")):
                ident = s.id + suffix
                if ident not in vals:
                    continue
                v = float(vals[ident])
                if kind == "gas":
                    key_slug = f"oled_gas_{v:04.1f}".replace(".", "p")
                    img = render_gas_screen(v)
                elif kind == "humidity":
                    key_slug = f"oled_hum_{v:04.1f}".replace(".", "p")
                    img = render_humidity_screen(v)
                else:
                    key_slug = f"oled_co2_{int(round(v)):04d}"
                    img = render_co2_screen(v)
                p = tex_root / f"{key_slug}.png"
                if key_slug not in paths:
                    _save_pil_if_changed(p, img)
                    paths[key_slug] = p
                paths[f"reading_{variant_name}_{ident}"] = p

    return paths
