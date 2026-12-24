"""Unified Bones Sanctuary — Citadel Valley (single flagship world).

Combines the best of BOTH worlds seamlessly with ZERO clipping or angle-culling bugs:
- Strictly flat central fortress courtyard (r <= 32 m, z = 0.0) inside a dramatic
  360-degree alpine mountain cliff bowl (r > 36 m)
- Winding teal-slate valley river along the south-east flank outside the flat pads,
  spanned by a curved stone arch bridge and grounded timber piers
- Monumental Citadel Keep & hangar with curved upturned pagoda roofs, crimson portal,
  carved stone relief ramp, guardian busts, banners, and carved beacon obelisk
- Two side flight pavilions with curved pagoda roofs
- Crisp circular bronze-stone landing medallions (PAD-01 with crimson aura ring, PAD-02)
- Unobstructed Optical Checkpoint Board (BONES // S-01) on flat dry courtyard ground
- Watertight thick geometry on discs/roofs/terrain (prevents OGRE 1 disappearing angles!)
"""

from __future__ import annotations

import math
import random
from pathlib import Path

import numpy as np
from PIL import Image

from mesh_core import Mesh, Vec3

ROOT = Path(__file__).resolve().parent.parent / "assets"
TEX = ROOT / "textures"
MODEL = ROOT / "models" / "BaseEnvironment"
MESHES = MODEL / "meshes"
WORLDS = ROOT / "worlds"

PAD_01 = (0.0, 0.0)
PAD_02 = (14.5, -9.5)
OBS_BOARD = (18.5, 2.5)
MARKS = [(9.5, 8.5), (-9.0, 11.0), (7.5, -6.5), (-5.5, -13.0)]


def unified_terrain_height(x: float, y: float) -> float:
    """Strictly flat z=0 fortress courtyard (r <= 34m), scenic alpine valley river & 26m peaks outside."""
    r = math.hypot(x * 0.94, y * 1.02)
    # Winding valley river flowing smoothly along the SOUTH flank (y around -28)
    river_y = -28.0 + 4.4 * math.sin(x * 0.085 + 0.5)
    d_river = abs(y - river_y)

    # Smoothly capped outer alpine ridge (max ~26 m — dramatic, never monstrous!)
    rim = max(0.0, min(1.0, (r - 36.0) / 36.0))
    ridge = 22.0 * (rim ** 1.35)
    peaks = (
        3.8 * math.sin(x * 0.10 + 0.6) * math.cos(y * 0.09 - 0.4)
        + 2.0 * math.sin((x + y) * 0.16)
        + 1.3 * math.cos(x * 0.25 - y * 0.22)
    ) * min(1.0, rim * 1.6)
    h = min(28.0, ridge + peaks)

    # Carve river channel strictly south of y = -18
    if r < 64.0 and d_river < 7.8 and y < -17.5:
        t = d_river / 7.8
        bed = -2.6 * ((1.0 - t * t) ** 1.6)
        keep_fade = min(1.0, max(0.0, (-17.5 - y) / 4.0))
        h = min(h, bed * keep_fade)

    # Strictly flat dry courtyard around all buildings, pads, marks, and board
    if abs(x) < 33.5 and -18.0 < y < 31.0:
        return 0.0
    if abs(x) < 35.0 and -21.0 < y <= -18.0:
        return min(h, 0.0)
    return h


def fbm(size: int, octaves: int = 5, base: int = 4, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((size, size), dtype=np.float32)
    amp, total = 1.0, 0.0
    for o in range(octaves):
        grid = max(2, base * (2 ** o))
        small = rng.random((grid, grid), dtype=np.float32)
        img = Image.fromarray((small * 255).astype(np.uint8), "L").resize(
            (size, size), Image.Resampling.BICUBIC
        )
        out += (np.asarray(img, dtype=np.float32) / 255.0) * amp
        total += amp
        amp *= 0.5
    return out / total


def make_unified_terrain_texture(size: int = 1024) -> None:
    """HD 1024px height-and-biome blended terrain map for the unified Citadel Valley."""
    g1 = fbm(size, 5, 6, seed=401)
    g2 = fbm(size, 4, 24, seed=402)
    span = 76.0
    ys = np.linspace(span, -span, size)
    xs = np.linspace(-span, span, size)
    hmap = np.zeros((size, size), dtype=np.float32)
    for j in range(0, size, 2):
        y = float(ys[j])
        for i in range(0, size, 2):
            hmap[j:j + 2, i:i + 2] = unified_terrain_height(float(xs[i]), y)

    gy, gx = np.gradient(hmap)
    slope = np.clip(np.hypot(gx, gy) * 1.4, 0.0, 1.0)
    noise = 0.84 + 0.30 * g1 + 0.08 * g2

    yy, xx = np.meshgrid(ys, xs, indexing="ij")
    # Alpine meadow grass base
    grass = np.stack([0.27 * noise, 0.35 * noise, 0.16 * noise], axis=-1)
    # Warm sunlit golden high meadow
    gold_w = np.clip((hmap - 6.0) / 7.0, 0.0, 1.0) * (1.0 - slope)
    golden = np.stack([0.50 * noise, 0.43 * noise, 0.22 * noise], axis=-1)
    # Dark dramatic rocky cliffs on steep outer slopes
    rock_w = np.clip((slope - 0.25) * 3.2, 0.0, 1.0)
    rock_c = np.stack([0.20 * noise, 0.18 * noise, 0.16 * noise], axis=-1)
    # Warm packed-earth citadel courtyard inside the flat zone
    court_x = np.clip((31.5 - np.abs(xx)) / 5.5, 0.0, 1.0)
    court_y = np.clip((26.5 - np.abs(yy - 2.0)) / 5.5, 0.0, 1.0)
    court_w = court_x * court_y
    sand = np.stack([0.48 * noise, 0.41 * noise, 0.31 * noise], axis=-1)
    # Dark damp mud near river shoreline
    mud_w = np.clip((-0.4 - hmap) * 0.9, 0.0, 1.0)
    mud = np.stack([0.24 * noise, 0.21 * noise, 0.16 * noise], axis=-1)

    alb = grass * (1.0 - gold_w[..., None]) + golden * gold_w[..., None]
    alb = alb * (1.0 - court_w[..., None]) + sand * court_w[..., None]
    alb = alb * (1.0 - rock_w[..., None]) + rock_c * rock_w[..., None]
    alb = alb * (1.0 - mud_w[..., None]) + mud * mud_w[..., None]
    Image.fromarray((np.clip(alb, 0.0, 1.0) * 255).astype(np.uint8), "RGB").save(
        TEX / "unified_terrain_albedo.png", optimize=True
    )


def build_unified_terrain_mesh(n: int = 52) -> Path:
    m = Mesh("unified_terrain", uv_scale=1.0)
    span = 76.0

    def pt(i: int, j: int):
        u, v = i / n, j / n
        x = -span + 2.0 * span * u
        y = -span + 2.0 * span * v
        # Sink slightly so courtyard pads/marks/avenue never Z-fight
        z = unified_terrain_height(x, y) - 0.025
        return (x, y, z), (u, v)

    for j in range(n):
        for i in range(n):
            p00, uv00 = pt(i, j)
            p10, uv10 = pt(i + 1, j)
            p11, uv11 = pt(i + 1, j + 1)
            p01, uv01 = pt(i, j + 1)
            m.quad(p00, p10, p11, p01, [uv00, uv10, uv11, uv01])
    m.set_uniform_material("unified_terrain", (0.45, 0.42, 0.34))
    return m.export_dae(MESHES / "unified_terrain.dae", material_name="unified_terrain")


def build_thick_disc(filename: str, radius: float, thickness: float = 0.024, segs: int = 56) -> Path:
    """Watertight thick cylindrical disc with crisp upright top UV (never disappears from grazing angles!)."""
    m = Mesh(filename, uv_scale=1.0)
    zt, zb = thickness / 2.0, -thickness / 2.0
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)
        t0, t1 = (radius * c0, radius * s0, zt), (radius * c1, radius * s1, zt)
        b0, b1 = (radius * c0, radius * s0, zb), (radius * c1, radius * s1, zb)
        uv0 = (0.5 + 0.49 * c0, 0.5 + 0.49 * s0)
        uv1 = (0.5 + 0.49 * c1, 0.5 + 0.49 * s1)
        # Top cap (upright)
        m.tri((0.0, 0.0, zt), t0, t1, [(0.5, 0.5), uv0, uv1], n=(0.0, 0.0, 1.0))
        # Bottom cap (prevents culling from below)
        m.tri((0.0, 0.0, zb), b1, b0, [(0.5, 0.5), uv1, uv0], n=(0.0, 0.0, -1.0))
        # Solid side wall
        m.quad(b0, b1, t1, t0)
    m.set_uniform_material(filename, (0.55, 0.50, 0.42))
    return m.export_dae(MESHES / f"{filename}.dae", material_name=filename)


def build_pine_canopy() -> Path:
    m = Mesh("pine_canopy", uv_scale=1.0)
    for z0, r_bot, h in [(1.5, 2.3, 1.85), (2.7, 1.9, 1.75), (3.9, 1.5, 1.65), (5.0, 1.05, 1.55), (6.0, 0.60, 1.3)]:
        m.cylinder((0.0, 0.0, z0 + h / 2.0), r_bot, h, segments=10, radius_top=0.06)
    m.set_uniform_material("pine_canopy", (0.14, 0.24, 0.13))
    return m.export_dae(MESHES / "pine_canopy.dae", material_name="pine_canopy")


def build_arch_bridge() -> Path:
    m = Mesh("stone_bridge", uv_scale=1.0)
    segs, length, width = 14, 15.0, 3.0
    for i in range(segs):
        t0, t1 = i / segs, (i + 1) / segs
        x0, x1 = -length / 2 + length * t0, -length / 2 + length * t1
        z0 = -0.3 + 2.0 * math.sin(math.pi * t0)
        z1 = -0.3 + 2.0 * math.sin(math.pi * t1)
        xm, zm = (x0 + x1) / 2, (z0 + z1) / 2
        pitch = -math.atan2(z1 - z0, x1 - x0)
        seg_l = math.hypot(x1 - x0, z1 - z0) + 0.08
        m.box((xm, 0.0, zm), (seg_l, width, 0.45), euler=(0.0, pitch, 0.0))
        for sy in (-1, 1):
            m.box((xm, sy * (width / 2 - 0.18), zm + 0.54), (seg_l, 0.28, 0.72), euler=(0.0, pitch, 0.0))
    m.set_uniform_material("stone_bridge", (0.48, 0.44, 0.38))
    return m.export_dae(MESHES / "stone_bridge.dae", material_name="stone_bridge")


def _mat(amb: str, diff: str, spec: str = "0.08 0.07 0.06 1", emissive: str | None = None,
         tex: str | None = None, norm: str | None = None, rough: float = 0.85, metal: float = 0.04) -> str:
    em = f"\n        <emissive>{emissive}</emissive>" if emissive else ""
    pbr = ""
    if tex:
        nm = f"\n          <normal_map type='tangent'>../../textures/{norm}</normal_map>" if norm else ""
        pbr = f"""
        <pbr><metal>
          <albedo_map>../../textures/{tex}</albedo_map>{nm}
          <roughness>{rough}</roughness>
          <metalness>{metal}</metalness>
        </metal></pbr>"""
    return f"""      <material>
        <ambient>{amb}</ambient>
        <diffuse>{diff}</diffuse>
        <specular>{spec}</specular>{em}{pbr}
      </material>"""


def _box(name: str, pose: str, size: str, mat: str, shadow: bool = True) -> str:
    return f"""    <visual name="{name}">
      <pose>{pose}</pose>
      <geometry><box><size>{size}</size></box></geometry>
{mat}
      <cast_shadows>{'true' if shadow else 'false'}</cast_shadows>
    </visual>"""


def _cyl(name: str, pose: str, radius: float, length: float, mat: str, shadow: bool = True) -> str:
    return f"""    <visual name="{name}">
      <pose>{pose}</pose>
      <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
{mat}
      <cast_shadows>{'true' if shadow else 'false'}</cast_shadows>
    </visual>"""


def _mesh(name: str, uri: str, pose: str, mat: str, shadow: bool = True, scale: str = "1 1 1") -> str:
    return f"""    <visual name="{name}">
      <pose>{pose}</pose>
      <geometry><mesh><uri>meshes/{uri}</uri><scale>{scale}</scale></mesh></geometry>
{mat}
      <cast_shadows>{'true' if shadow else 'false'}</cast_shadows>
    </visual>"""


def _col_box(name: str, pose: str, size: str) -> str:
    return f"""    <collision name="{name}">
      <pose>{pose}</pose>
      <geometry><box><size>{size}</size></box></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>"""


def _col_cyl(name: str, pose: str, radius: float, length: float) -> str:
    return f"""    <collision name="{name}">
      <pose>{pose}</pose>
      <geometry><cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
      <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
    </collision>"""


def _add_guardian(v: list[str], prefix: str, x: float, y: float, z: float, yaw: float,
                  m_stone: str, m_dark: str, m_bronze: str) -> None:
    v.extend([
        _box(f"{prefix}_p0", f"{x:.2f} {y:.2f} {z+0.25:.2f} 0 0 {yaw:.2f}", "2.5 2.5 0.50", m_dark),
        _box(f"{prefix}_p1", f"{x:.2f} {y:.2f} {z+1.00:.2f} 0 0 {yaw:.2f}", "2.0 2.0 1.05", m_stone),
        _box(f"{prefix}_p2", f"{x:.2f} {y:.2f} {z+1.65:.2f} 0 0 {yaw:.2f}", "2.35 2.35 0.28", m_bronze),
        _box(f"{prefix}_torso", f"{x:.2f} {y:.2f} {z+2.58:.2f} 0 0 {yaw:.2f}", "1.35 1.15 1.55", m_stone),
        _box(f"{prefix}_pl", f"{x:.2f} {y-0.78:.2f} {z+3.02:.2f} 0.15 0 {yaw:.2f}", "0.82 0.52 0.62", m_bronze),
        _box(f"{prefix}_pr", f"{x:.2f} {y+0.78:.2f} {z+3.02:.2f} -0.15 0 {yaw:.2f}", "0.82 0.52 0.62", m_bronze),
        _box(f"{prefix}_head", f"{x:.2f} {y:.2f} {z+3.72:.2f} 0 0 {yaw:.2f}", "0.78 0.78 0.88", m_stone),
        _box(f"{prefix}_helm", f"{x:.2f} {y:.2f} {z+4.26:.2f} 0 0 {yaw:.2f}", "0.96 0.96 0.26", m_bronze),
        _box(f"{prefix}_crest", f"{x:.2f} {y:.2f} {z+4.58:.2f} 0 0 {yaw:.2f}", "0.24 0.78 0.42", m_bronze),
    ])


def _add_banner(v: list[str], prefix: str, x: float, y: float, z: float, yaw: float,
                m_ban: str, m_wood: str, m_bronze: str) -> None:
    v.append(_cyl(f"{prefix}_pole", f"{x:.2f} {y:.2f} {z+4.3:.2f} 0 0 0", 0.11, 8.6, m_wood))
    v.append(_cyl(f"{prefix}_base", f"{x:.2f} {y:.2f} {z+0.35:.2f} 0 0 0", 0.28, 0.70, m_bronze))
    v.append(_cyl(f"{prefix}_cap", f"{x:.2f} {y:.2f} {z+8.75:.2f} 0 0 0", 0.20, 0.36, m_bronze))
    ox, oy = 0.78 * math.cos(yaw), 0.78 * math.sin(yaw)
    v.append(_box(f"{prefix}_arm", f"{x+ox:.2f} {y+oy:.2f} {z+8.1:.2f} 0 0 {yaw:.2f}", "1.55 0.14 0.14", m_wood))
    v.append(_box(f"{prefix}_cloth", f"{x+ox:.2f} {y+oy:.2f} {z+5.7:.2f} 0 0 {yaw:.2f}", "1.32 0.08 4.6", m_ban, shadow=False))


def build_env_sdf() -> Path:
    # Note: unified terrain mesh uses clean solid diffuse shading (NO <pbr> map)
    # because Gazebo Sim 10 OGRE 1 corrupts depth/texture binding for neighboring
    # visuals when a huge custom COLLADA terrain mesh binds a PBR albedo_map.
    M_MOUNTAIN = _mat("0.28 0.34 0.17 1", "0.40 0.48 0.24 1", "0.04 0.04 0.03 1")
    M_GROUND = _mat("0.52 0.46 0.36 1", "0.74 0.65 0.51 1", "0.04 0.03 0.02 1",
                    tex="citadel_ground_albedo.png", rough=0.92, metal=0.0)
    M_WATER = _mat("0.15 0.32 0.37 1", "0.22 0.45 0.52 1", "0.75 0.85 0.90 1")
    M_STONE = _mat("0.52 0.47 0.40 1", "0.76 0.69 0.59 1", "0.06 0.05 0.04 1",
                   tex="citadel_stone_albedo.png", rough=0.86, metal=0.02)
    M_STONE_DARK = _mat("0.34 0.30 0.26 1", "0.49 0.44 0.37 1", "0.05 0.04 0.03 1")
    M_STONE_WARM = _mat("0.48 0.42 0.34 1", "0.66 0.58 0.48 1", "0.06 0.05 0.04 1")
    M_SLATE = _mat("0.20 0.22 0.26 1", "0.32 0.35 0.42 1", "0.24 0.26 0.32 1",
                   tex="citadel_slate_albedo.png", rough=0.60, metal=0.14)
    M_WOOD = _mat("0.36 0.25 0.17 1", "0.52 0.36 0.24 1", "0.08 0.06 0.04 1",
                  tex="citadel_wood_albedo.png", rough=0.82, metal=0.02)
    M_SHINGLE = _mat("0.28 0.22 0.16 1", "0.42 0.33 0.24 1", "0.08 0.06 0.05 1",
                     tex="valley_shingle_albedo.png", rough=0.80, metal=0.04)
    M_RELIEF = _mat("0.52 0.45 0.35 1", "0.76 0.67 0.52 1", "0.10 0.09 0.07 1",
                    tex="citadel_relief_albedo.png", rough=0.78, metal=0.06)
    M_BRONZE = _mat("0.54 0.41 0.18 1", "0.82 0.62 0.26 1", "0.68 0.55 0.26 1")
    M_CRIMSON = _mat("0.40 0.08 0.07 1", "0.62 0.12 0.11 1", "0.26 0.12 0.10 1")
    M_BANNER = _mat("0.58 0.15 0.13 1", "0.84 0.22 0.19 1", "0.12 0.08 0.06 1",
                    tex="citadel_banner_albedo.png", rough=0.80, metal=0.02)
    M_BOARD = _mat("0.88 0.86 0.82 1", "1.0 0.98 0.95 1", "0.08 0.08 0.08 1",
                   tex="obs_board_albedo.png", rough=0.74, metal=0.04)
    M_FOLIAGE = _mat("0.18 0.25 0.13 1", "0.30 0.40 0.21 1", "0.04 0.05 0.03 1")
    M_PINE = _mat("0.12 0.22 0.11 1", "0.18 0.34 0.16 1", "0.03 0.04 0.02 1")
    M_BARK = _mat("0.26 0.19 0.13 1", "0.38 0.28 0.19 1", "0.03 0.02 0.02 1")
    M_LANTERN = _mat("1.0 0.72 0.28 1", "1.0 0.80 0.40 1", "0.5 0.3 0.1 1", emissive="0.98 0.66 0.20 1")
    M_AURA_RED = _mat("0.65 0.04 0.04 1", "0.78 0.05 0.04 1", "0.5 0.05 0.05 1", emissive="0.92 0.04 0.03 1")
    M_BAY_DARK = _mat("0.10 0.09 0.08 1", "0.16 0.15 0.13 1", "0.04 0.04 0.04 1")
    M_PAD1 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.10 0.09 0.08 1", tex="citadel_pad_01.png", rough=0.74, metal=0.06)
    M_PAD2 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.10 0.09 0.08 1", tex="citadel_pad_02.png", rough=0.74, metal=0.06)
    M_MARK = _mat("0.82 0.78 0.70 1", "0.98 0.94 0.88 1", "0.10 0.09 0.07 1", tex="citadel_mark_albedo.png", rough=0.74, metal=0.08)

    c = [
        """    <collision name="ground_plane">
      <pose>0 0 0 0 0 0</pose>
      <geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>""",
    ]

    v = [
        # Textured warm packed-earth courtyard floor (strictly flat z = -0.025, crisp 1024px box UVs)
        _box("courtyard_floor_w", "-15.0 5.5 -0.075 0 0 0", "32.0 47.0 0.10", M_GROUND, shadow=False),
        _box("courtyard_floor_e", "17.0 5.5 -0.075 0 0 0", "32.0 47.0 0.10", M_GROUND, shadow=False),
        # Winding valley river surface strictly in the south channel (below z = -1.25)
        _box("river_water", "0 -29.0 -1.25 0 0 0", "124 22 0.10", M_WATER, shadow=False),
        # Curved stone arch bridge spanning the river south of PAD-02
        _mesh("bridge", "stone_bridge.dae", "6.0 -26.0 -0.15 0 0 1.48", M_STONE),
        # Grounded timber lakeside piers
        _box("pier_1", "16.5 -21.5 -0.75 0 0 0.18", "6.8 2.1 0.24", M_WOOD),
        _cyl("pp1_a", "13.8 -22.0 -1.55 0 0 0", 0.16, 1.5, M_BARK),
        _cyl("pp1_b", "19.2 -21.0 -1.55 0 0 0", 0.16, 1.5, M_BARK),
        _box("pier_2", "-4.5 -22.5 -0.75 0 0 -0.22", "6.8 2.1 0.24", M_WOOD),
        _cyl("pp2_a", "-7.2 -22.0 -1.55 0 0 0", 0.16, 1.5, M_BARK),
        _cyl("pp2_b", "-1.8 -23.0 -1.55 0 0 0", 0.16, 1.5, M_BARK),
        # Ceremonial stone avenue linking PAD-01 to the Keep portal
        _box("ave_main", "-10.5 0 0.014 0 0 0", "14.5 5.6 0.028", M_STONE_DARK, shadow=False),
        _box("ave_bdr_s", "-10.5 -2.95 0.022 0 0 0", "14.5 0.34 0.044", M_BRONZE, shadow=False),
        _box("ave_bdr_n", "-10.5 2.95 0.022 0 0 0", "14.5 0.34 0.044", M_BRONZE, shadow=False),
    ]

    # ------------------------------------------ True Circular Landing Medallions
    for idx, (cx, cy), top_mat in [(1, PAD_01, M_PAD1), (2, PAD_02, M_PAD2)]:
        c.append(_col_cyl(f"pad_{idx}_col", f"{cx} {cy} 0.05 0 0 0", 5.34, 0.10))
        v.extend([
            _cyl(f"pad_{idx}_base", f"{cx} {cy} 0.032 0 0 0", 5.62, 0.064, M_STONE_DARK, shadow=False),
            _mesh(f"pad_{idx}_ring", "pad_bronze_ring.dae", f"{cx} {cy} 0.080 0 0 0", M_BRONZE, shadow=False),
            _mesh(f"pad_{idx}_disc", "pad_disc.dae", f"{cx} {cy} 0.090 0 0 0", top_mat, shadow=False),
        ])
        for k in range(4):
            a = k * math.pi / 2 + math.pi / 4
            lx, ly = cx + 5.25 * math.cos(a), cy + 5.25 * math.sin(a)
            v.extend([
                _box(f"pad_{idx}_lb_{k}", f"{lx:.2f} {ly:.2f} 0.32 0 0 {a:.2f}", "0.32 0.32 0.64", M_STONE_DARK),
                _box(f"pad_{idx}_ll_{k}", f"{lx:.2f} {ly:.2f} 0.74 0 0 {a:.2f}", "0.24 0.24 0.24", M_LANTERN, shadow=False),
                _box(f"pad_{idx}_lc_{k}", f"{lx:.2f} {ly:.2f} 0.94 0 0 {a:.2f}", "0.42 0.42 0.14", M_SLATE),
            ])

    # Crisp smooth hollow crimson ground ring beneath Bones on PAD-01
    v.append(_mesh("pad1_aura_ring", "aura_ring.dae", "0 0 0.106 0 0 0", M_AURA_RED, shadow=False))

    # ------------------------- Unobstructed Optical Checkpoint Board (dry ground!)
    bx, by = OBS_BOARD
    c.append(_col_box("obs_col", f"{bx} {by} 2.7 0 0 0", "0.5 4.8 5.4"))
    v.extend([
        _box("obs_base", f"{bx} {by} 0.22 0 0 0", "1.4 5.4 0.44", M_STONE_DARK),
        _cyl("obs_post_l", f"{bx} {by - 2.25:.2f} 2.4 0 0 0", 0.16, 4.4, M_WOOD),
        _cyl("obs_post_r", f"{bx} {by + 2.25:.2f} 2.4 0 0 0", 0.16, 4.4, M_WOOD),
        _box("obs_frame", f"{bx} {by} 3.2 0 0 0", "0.28 4.45 4.3", M_WOOD),
        _box("obs_face", f"{bx - 0.18:.2f} {by} 3.2 0 0 0", "0.08 3.92 3.92", M_BOARD),
        _box("obs_cap", f"{bx} {by} 5.52 0 0 0", "0.95 5.1 0.38", M_SHINGLE),
    ])

    # ---------------------------------------------- Observation Mark Medallions
    for i, (cx, cy) in enumerate(MARKS):
        v.extend([
            _mesh(f"mark_{i}_disc", "mark_disc.dae", f"{cx} {cy} 0.014 0 0 0", M_MARK, shadow=False),
            _box(f"mark_{i}_post", f"{cx+1.88:.2f} {cy+1.88:.2f} 0.48 0 0 0", "0.24 0.24 0.96", M_STONE_DARK),
            _box(f"mark_{i}_lan", f"{cx+1.88:.2f} {cy+1.88:.2f} 1.08 0 0 0", "0.22 0.22 0.26", M_LANTERN, shadow=False),
            _box(f"mark_{i}_cap", f"{cx+1.88:.2f} {cy+1.88:.2f} 1.30 0 0 0", "0.42 0.42 0.14", M_SLATE),
        ])

    # -------------------------------------------- Main Citadel Keep & Grand Hangar
    hx, hy, hw, hd, hh = -26.0, 0.0, 20.0, 24.0, 11.2
    hx0, hx1 = hx - hw / 2, hx + hw / 2
    c.extend([
        _col_box("keep_rear", f"{hx0+0.6} {hy} {hh/2} 0 0 0", f"1.2 {hd} {hh}"),
        _col_box("keep_south", f"{hx} {hy-hd/2+0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}"),
        _col_box("keep_north", f"{hx} {hy+hd/2-0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}"),
        _col_box("keep_roof", f"{hx} {hy} {hh+0.5} 0 0 0", f"{hw+1.0} {hd+1.0} 1.0"),
        _col_box("keep_fs", f"{hx1-0.6} -8.5 {hh/2} 0 0 0", "1.2 7.0 11.2"),
        _col_box("keep_fn", f"{hx1-0.6} 8.5 {hh/2} 0 0 0", "1.2 7.0 11.2"),
    ])
    v.extend([
        _box("keep_rear_v", f"{hx0+0.6} {hy} {hh/2} 0 0 0", f"1.2 {hd} {hh}", M_STONE),
        _box("keep_south_v", f"{hx} {hy-hd/2+0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}", M_STONE),
        _box("keep_north_v", f"{hx} {hy+hd/2-0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}", M_STONE),
        _box("keep_fs_v", f"{hx1-0.6} -8.5 {hh/2} 0 0 0", "1.2 7.0 11.2", M_STONE),
        _box("keep_fn_v", f"{hx1-0.6} 8.5 {hh/2} 0 0 0", "1.2 7.0 11.2", M_STONE),
        _box("keep_lintel", f"{hx1-0.6} 0 9.4 0 0 0", "1.2 10.0 3.6", M_STONE),
        _box("keep_cornice", f"{hx1+0.15} 0 {hh-0.25:.2f} 0 0 0", f"0.9 {hd+0.8} 0.55", M_BRONZE),
        _box("keep_bay_flr", f"{hx} 0 0.025 0 0 0", f"{hw-1.5} 18.0 0.05", M_BAY_DARK, shadow=False),
        _cyl("keep_col_s", f"{hx1+0.35} -4.95 3.85 0 0 0", 0.44, 7.7, M_CRIMSON),
        _cyl("keep_col_n", f"{hx1+0.35} 4.95 3.85 0 0 0", 0.44, 7.7, M_CRIMSON),
        _box("keep_cbase_s", f"{hx1+0.35} -4.95 0.35 0 0 0", "1.15 1.15 0.70", M_STONE_DARK),
        _box("keep_cbase_n", f"{hx1+0.35} 4.95 0.35 0 0 0", "1.15 1.15 0.70", M_STONE_DARK),
        _box("keep_beam", f"{hx1+0.35} 0 7.75 0 0 0", "1.1 11.8 0.85", M_CRIMSON),
        _box("keep_plaque", f"{hx1+0.55} 0 8.65 0 0 0", "0.32 4.8 1.05", M_BRONZE),
        _box("terrace_s", "-13.5 -10.5 1.85 0 0 0", "5.2 9.2 3.7", M_STONE_DARK),
        _box("terrace_n", "-13.5 10.5 1.85 0 0 0", "5.2 9.2 3.7", M_STONE_DARK),
        _box("wood_wall_s", "-10.95 -10.5 1.85 0 -0.20 0", "0.55 9.2 3.8", M_WOOD),
        _box("wood_wall_n", "-10.95 10.5 1.85 0 -0.20 0", "0.55 9.2 3.8", M_WOOD),
        _box("relief_ramp_s", "-10.5 -7.5 1.78 0 0.72 0", "5.1 1.72 0.36", M_RELIEF),
        _box("relief_ramp_n", "-10.5 7.5 1.78 0 0.72 0", "5.1 1.72 0.36", M_RELIEF),
        _mesh("keep_r1", "roof_keep_l1.dae", f"{hx} {hy} {hh:.2f} 0 0 0", M_SLATE),
        _box("keep_r1_ridge", f"{hx} {hy} {hh+3.25:.2f} 0 0 0", "1.4 8.5 0.55", M_BRONZE),
        _box("keep_tier2", f"{hx} {hy} {hh+3.6:.2f} 0 0 0", "11.6 13.6 3.8", M_CRIMSON),
        _mesh("keep_r2", "roof_keep_l2.dae", f"{hx} {hy} {hh+5.5:.2f} 0 0 0", M_SLATE),
        _box("keep_r2_ridge", f"{hx} {hy} {hh+8.35:.2f} 0 0 0", "0.95 5.4 0.55", M_BRONZE),
    ])
    for k in range(8):
        v.append(_box(f"step_s_{k}", f"{-8.8-k*0.48:.2f} -10.5 {0.22+k*0.44:.2f} 0 0 0", "0.55 3.6 0.44", M_STONE_WARM))
        v.append(_box(f"step_n_{k}", f"{-8.8-k*0.48:.2f} 10.5 {0.22+k*0.44:.2f} 0 0 0", "0.55 3.6 0.44", M_STONE_WARM))

    _add_guardian(v, "guard_s", -12.6, -5.8, 0.0, 0.0, M_STONE, M_STONE_DARK, M_BRONZE)
    _add_guardian(v, "guard_n", -12.6, 5.8, 0.0, 0.0, M_STONE, M_STONE_DARK, M_BRONZE)
    _add_banner(v, "ban_kl", -15.4, -8.5, 3.6, 0.0, M_BANNER, M_WOOD, M_BRONZE)
    _add_banner(v, "ban_kr", -15.4, 8.5, 3.6, 0.0, M_BANNER, M_WOOD, M_BRONZE)
    _add_banner(v, "ban_e1", 19.5, 13.5, 0.0, -1.57, M_BANNER, M_WOOD, M_BRONZE)

    # ------------------------------------------ Carved Beacon Obelisk & Pavilions
    ox, oy = -15.5, 18.0
    c.append(_col_box("obelisk_c", f"{ox} {oy} 8.0 0 0 0", "4.4 4.4 16.0"))
    v.extend([
        _box("ob_b0", f"{ox} {oy} 0.70 0 0 0", "5.2 5.2 1.4", M_STONE_DARK),
        _box("ob_b1", f"{ox} {oy} 1.80 0 0 0", "4.4 4.4 0.90", M_BRONZE),
        _box("ob_s1", f"{ox} {oy} 6.90 0 0 0", "3.0 3.0 9.4", M_STONE),
        _box("ob_band", f"{ox} {oy} 11.85 0 0 0", "3.5 3.5 0.55", M_BRONZE),
        _box("ob_s2", f"{ox} {oy} 14.0 0 0 0", "2.1 2.1 3.8", M_RELIEF),
        _mesh("ob_cap", "roof_tower.dae", f"{ox} {oy} 15.9 0 0 0", M_SLATE, scale="0.46 0.46 0.55"),
        _cyl("ob_spire", f"{ox} {oy} 18.0 0 0 0", 0.30, 2.2, M_BRONZE),
        _box("ob_beacon", f"{ox} {oy} 19.3 0 0 0", "0.52 0.52 0.52", M_LANTERN, shadow=False),
    ])

    for name, wx, wy, sx, sy, sz, roof_dae in [
        ("pav_n", 10.0, 20.5, 16.0, 10.0, 5.8, "roof_pav_n.dae"),
        ("pav_e", 24.5, 13.5, 9.5, 11.5, 5.2, "roof_tower.dae"),
    ]:
        c.append(_col_box(f"{name}_c", f"{wx} {wy} {sz/2} 0 0 0", f"{sx} {sy} {sz}"))
        v.extend([
            _box(f"{name}_plinth", f"{wx} {wy} 0.40 0 0 0", f"{sx+1.4} {sy+1.4} 0.80", M_STONE_DARK),
            _box(f"{name}_body", f"{wx} {wy} {sz/2+0.40} 0 0 0", f"{sx} {sy} {sz-0.8}", M_STONE),
            _mesh(f"{name}_roof", roof_dae, f"{wx} {wy} {sz+0.15:.2f} 0 0 0", M_SLATE,
                  scale=("1.45 1.72 1.0" if roof_dae == "roof_tower.dae" else "0.90 0.92 0.92")),
        ])
        if name == "pav_n":
            v.append(_box(f"{name}_door", f"{wx} {wy - sy/2 - 0.14:.2f} 2.3 0 0 0", "4.8 0.28 4.0", M_WOOD))
            for px in (-6.5, 0.0, 6.5):
                v.append(_cyl(f"{name}_col_{px}", f"{wx+px:.2f} {wy - sy/2 - 0.20:.2f} {sz/2+0.3:.2f} 0 0 0", 0.30, sz - 0.4, M_CRIMSON))

    # Open Fortified North Battlement Wall (keeps East & South open to the river & mountain vista!)
    for wx in (-22.0, 0.0, 22.0):
        c.append(_col_box(f"wall_n_c_{wx}", f"{wx} 30.0 3.6 0 0 0", "22.0 2.0 7.2"))
        v.append(_box(f"wall_n_{wx}", f"{wx} 30.0 3.6 0 0 0", "22.0 2.0 7.2", M_STONE))
    for x in range(-30, 31, 4):
        v.append(_box(f"mn_{x}", f"{x} 30.0 7.9 0 0 0", "1.9 1.3 1.4", M_STONE_DARK))

    # Corner Watchtowers framing the north wall
    for i, (tx, ty) in enumerate([(-34, 30), (34, 30)]):
        v.extend([
            _box(f"wt_{i}_b", f"{tx} {ty} 5.8 0 0 0", "7.2 7.2 11.6", M_STONE),
            _box(f"wt_{i}_c", f"{tx} {ty} 11.8 0 0 0", "7.8 7.8 0.45", M_BRONZE),
            _box(f"wt_{i}_t", f"{tx} {ty} 13.0 0 0 0", "6.0 6.0 2.2", M_CRIMSON),
            _mesh(f"wt_{i}_r", "roof_tower.dae", f"{tx} {ty} 14.2 0 0 0", M_SLATE),
        ])

    # Courtyard Organic Broadleaf Trees
    for i, (tx, ty, yaw, sc) in enumerate([(-4.0, 22.0, 0.3, 1.0), (26.5, -3.5, 1.1, 1.05)]):
        v.extend([
            _cyl(f"tr_b_{i}", f"{tx} {ty} 0.32 0 0 0", 1.8, 0.64, M_STONE_DARK),
            _mesh(f"tr_t_{i}", "tree_trunk.dae", f"{tx} {ty} 0.50 0 0 {yaw:.2f}", M_BARK, scale=f"{sc} {sc} {sc}"),
            _mesh(f"tr_c_{i}", "tree_canopy.dae", f"{tx} {ty} {4.2*sc:.2f} 0 0 {yaw:.2f}", M_FOLIAGE, scale=f"{sc} {sc} {sc}"),
        ])

    # 52 Evergreen Alpine Pine Trees ringing the valley cliffs and riverbank
    rng = random.Random(99)
    placed = 0
    for _ in range(450):
        if placed >= 52:
            break
        ang = rng.uniform(0, 2 * math.pi)
        rad = rng.uniform(35.0, 62.0)
        tx, ty = rad * math.cos(ang), rad * math.sin(ang)
        tz = unified_terrain_height(tx, ty)
        if tz < -0.2:
            continue
        sc = rng.uniform(0.90, 1.55)
        v.extend([
            _cyl(f"ptrk_{placed}", f"{tx:.2f} {ty:.2f} {tz+1.2*sc:.2f} 0 0 0", 0.22 * sc, 2.4 * sc, M_BARK, shadow=False),
            _mesh(f"pcan_{placed}", "pine_canopy.dae", f"{tx:.2f} {ty:.2f} {tz+0.1:.2f} 0 0 {rng.uniform(0,6.28):.2f}",
                  M_PINE, shadow=False, scale=f"{sc:.2f} {sc:.2f} {sc:.2f}"),
        ])
        placed += 1

    # Stone courtyard lantern pillars
    for i, (lx, ly) in enumerate([(-7.5, -4.5), (-7.5, 4.5), (7.5, 11.5), (20.5, -13.5)]):
        v.extend([
            _box(f"braz_{i}_p", f"{lx} {ly} 1.4 0 0 0", "0.52 0.52 2.8", M_STONE_DARK),
            _box(f"braz_{i}_l", f"{lx} {ly} 3.05 0 0 0", "0.48 0.48 0.52", M_LANTERN, shadow=False),
            _box(f"braz_{i}_c", f"{lx} {ly} 3.52 0 0 0", "0.96 0.96 0.24", M_SLATE),
        ])

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="BaseEnvironment">
    <static>true</static>
    <link name="env_link">
{chr(10).join(c)}
{chr(10).join(v)}
    </link>
    <link name="terrain_link">
{_mesh("terrain", "unified_terrain.dae", "0 0 -0.05 0 0 0", M_MOUNTAIN, shadow=False)}
    </link>
  </model>
</sdf>
"""
    cfg = """<model>
  <name>BaseEnvironment</name>
  <version>5.0</version>
  <sdf version="1.11">env.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>Unified Bones Sanctuary — fortified stone citadel courtyard nestled inside a scenic mountain-ringed river valley</description>
</model>
"""
    (MODEL / "env.sdf").write_text(sdf, encoding="utf-8")
    (MODEL / "model.config").write_text(cfg, encoding="utf-8")
    return MODEL / "env.sdf"


def _camera(name: str, pose: str, fov: float, yaw: float, pitch: float, rate: int) -> str:
    return f"""  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <sensor name="camera" type="camera">
        <pose>0 0 0 0 {pitch} {yaw}</pose>
        <camera>
          <horizontal_fov>{fov}</horizontal_fov>
          <image><width>480</width><height>270</height><format>R8G8B8</format></image>
          <clip><near>0.12</near><far>320</far></clip>
        </camera>
        <always_on>0</always_on>
        <update_rate>{rate}</update_rate>
        <topic>/bones/{name}/image</topic>
      </sensor>
    </link>
  </model>"""


def build_world() -> Path:
    WORLDS.mkdir(parents=True, exist_ok=True)
    cams = "\n".join([
        _camera("cam_overview", "22 -18 11.5 0 0 0", fov=1.18, yaw=2.42, pitch=0.36, rate=10),
        _camera("cam_pad_closeup", "2.3 -2.4 1.38 0 0 0", fov=1.02, yaw=2.35, pitch=0.35, rate=10),
        _camera("cam_hangar", "4 -12 4.8 0 0 0", fov=1.15, yaw=2.70, pitch=0.05, rate=1),
        _camera("cam_pad2", "13.0 -17.5 6.8 0 0 0", fov=1.18, yaw=2.05, pitch=0.34, rate=1),
    ])
    world = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="bones_base">
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>16.5 -14.5 7.5 0 0.34 2.40</pose>
      </camera>
    </gui>

    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>39.9334</latitude_deg>
      <longitude_deg>32.8597</longitude_deg>
      <elevation>900</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <wind>
      <linear_velocity>1.3 -0.7 0.0</linear_velocity>
    </wind>

    <scene>
      <ambient>0.58 0.56 0.52 1</ambient>
      <background>0.50 0.54 0.60 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="golden_sun">
      <cast_shadows>true</cast_shadows>
      <diffuse>0.88 0.80 0.68 1</diffuse>
      <specular>0.30 0.26 0.20 1</specular>
      <direction>-0.40 0.36 -0.84</direction>
    </light>
    <light type="point" name="valley_sky_fill">
      <pose>0 0 32 0 0 0</pose>
      <diffuse>0.46 0.54 0.66 1</diffuse><specular>0.12 0.14 0.18 1</specular>
      <attenuation><range>110</range><constant>0.35</constant><linear>0.015</linear><quadratic>0.001</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="hero_key">
      <pose>2.5 -2.5 2.8 0 0 0</pose>
      <diffuse>0.78 0.72 0.62 1</diffuse><specular>0.44 0.38 0.30 1</specular>
      <attenuation><range>12</range><constant>0.40</constant><linear>0.08</linear><quadratic>0.018</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>0.35</force_approximation_scaling_factor>
      <horizontal>
        <magnitude>
          <time_for_rise>4.0</time_for_rise>
          <sin><amplitude_percent>0.45</amplitude_percent><period>14.0</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>0.12</stddev></noise>
        </magnitude>
        <direction>
          <time_for_rise>6.0</time_for_rise>
          <sin><amplitude>0.28</amplitude><period>18.0</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise>
        </direction>
      </horizontal>
    </plugin>

    <include><uri>model://BaseEnvironment</uri></include>
    <!-- Bones sits dead-center on PAD-01 (disc top 0.102 + skid offset 0.266 = 0.368) -->
    <include><uri>model://Bones</uri><pose>0 0 0.368 0 0 0.45</pose></include>

    <!-- Stylized armored soldiers placed around the courtyard for visual detection -->
    <include><name>soldier_01</name><uri>model://ArmoredSoldier</uri><pose>6.2 3.2 0.0 0 0 3.55</pose></include>
    <include><name>soldier_02</name><uri>model://ArmoredSoldier</uri><pose>-6.2 6.5 0.0 0 0 -0.85</pose></include>
    <include><name>soldier_03</name><uri>model://ArmoredSoldier</uri><pose>10.5 -3.5 0.0 0 0 2.65</pose></include>
    <include><name>soldier_04</name><uri>model://ArmoredSoldier</uri><pose>-4.8 -8.5 0.0 0 0 1.20</pose></include>

    <!-- Dynamic moving courtyard patrol obstacle (detectable by 360 deg Lidar) -->
    <model name="patrol_rover">
      <pose>-1.5 -12.5 0.55 0 0 0</pose>
      <link name="chassis">
        <inertial>
          <mass>35.0</mass>
          <inertia><ixx>4.2</ixx><iyy>6.0</iyy><izz>7.5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="col">
          <geometry><box><size>1.6 1.1 0.9</size></box></geometry>
        </collision>
        <visual name="body">
          <geometry><box><size>1.6 1.1 0.72</size></box></geometry>
          <material><ambient>0.22 0.24 0.27 1</ambient><diffuse>0.34 0.37 0.42 1</diffuse><specular>0.35 0.35 0.38 1</specular></material>
        </visual>
        <visual name="beacon">
          <pose>0 0 0.52 0 0 0</pose>
          <geometry><cylinder><radius>0.18</radius><length>0.32</length></cylinder></geometry>
          <material><ambient>0.95 0.62 0.12 1</ambient><diffuse>0.98 0.66 0.16 1</diffuse><emissive>0.75 0.46 0.08 1</emissive></material>
        </visual>
      </link>
      <plugin filename="gz-sim-trajectory-follower-system" name="gz::sim::systems::TrajectoryFollower">
        <link_name>chassis</link_name>
        <loop>true</loop>
        <force>220</force>
        <torque>120</torque>
        <range_tolerance>0.65</range_tolerance>
        <bearing_tolerance>0.35</bearing_tolerance>
        <zero_ang_vel_tolerance>0.1</zero_ang_vel_tolerance>
        <waypoints>
          <waypoint>6.5 -12.5</waypoint>
          <waypoint>6.5 -15.0</waypoint>
          <waypoint>-1.5 -15.0</waypoint>
          <waypoint>-1.5 -12.5</waypoint>
        </waypoints>
      </plugin>
    </model>

{cams}
  </world>
</sdf>
"""
    out = WORLDS / "bones_base.sdf"
    out.write_text(world, encoding="utf-8")
    return out


def main() -> None:
    MESHES.mkdir(parents=True, exist_ok=True)
    make_unified_terrain_texture()
    build_unified_terrain_mesh()
    build_thick_disc("pad_disc", 4.90, thickness=0.024, segs=56)
    build_thick_disc("mark_disc", 1.55, thickness=0.020, segs=36)
    build_pine_canopy()
    build_arch_bridge()
    env = build_env_sdf()
    world = build_world()
    print("Wrote", env)
    print("Wrote", world)


if __name__ == "__main__":
    main()
