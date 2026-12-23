"""HD 1024px textures + procedural terrain/pine/bridge/target-board meshes for the Bones Valley world.

Original scenic mountain-ringed valley village inspired by alpine fjord/valley geography:
- Sculpted crater-bowl rocky cliff terrain (smooth COLLADA .dae with height-blended vertex colors & real UVs)
- Winding teal-slate river & central sandy clearing
- Arched stone footbridge, wooden lakeside piers, mountain timber lodges
- Layered evergreen pine trees
- Non-combat concentric visual Observation Checkpoint Board (for optical survey & marking)
"""

from __future__ import annotations

import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from mesh_core import Mesh

ROOT = Path(__file__).resolve().parent.parent / "assets"
TEX = ROOT / "textures"
MODEL = ROOT / "models" / "ValleyEnvironment"
MESHES = MODEL / "meshes"
WORLDS = ROOT / "worlds"

FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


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


def height_to_normal(h: np.ndarray, strength: float = 2.6) -> np.ndarray:
    gy, gx = np.gradient(h.astype(np.float32))
    nx, ny = -gx * strength, -gy * strength
    nz = np.ones_like(nx)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    return np.stack([nx * inv * 0.5 + 0.5, ny * inv * 0.5 + 0.5, nz * inv * 0.5 + 0.5], axis=-1)


def save_rgb(arr: np.ndarray, path: Path) -> None:
    Image.fromarray((np.clip(arr, 0.0, 1.0) * 255).astype(np.uint8), "RGB").save(path, optimize=True)


def terrain_height(x: float, y: float) -> float:
    """Analytical mountain-ringed valley with central flat clearing & winding river channel."""
    r = math.hypot(x * 0.92, y * 1.04)
    # Central village clearing around (0,0) -> flat near z=0.0
    # Winding river curving around south-west -> north-east
    river_y = -18.0 + 13.0 * math.sin(x * 0.068 + 0.4)
    d_river = abs(y - river_y)
    # Outer cliff bowl rising sharply beyond radius 32m
    rim = max(0.0, (r - 30.0) / 28.0)
    ridge = 22.0 * (rim ** 1.72)
    # Secondary jagged alpine peaks
    peaks = (
        4.2 * math.sin(x * 0.11 + 0.7) * math.cos(y * 0.10 - 0.5)
        + 2.4 * math.sin((x + y) * 0.17)
        + 1.6 * math.cos(x * 0.27 - y * 0.23)
    ) * min(1.0, rim * 1.4)
    h = ridge + peaks
    # Carve river bed below water line (water z = -1.25)
    if r < 46.0 and d_river < 8.5:
        t = d_river / 8.5
        bed = -2.8 * (1.0 - t * t) ** 1.6
        # Blend gently away from the very center landing clearing so PAD-01 stays dry & level!
        pad_dist = math.hypot(x, y)
        if pad_dist < 10.0:
            bed *= max(0.0, (pad_dist - 6.8) / 3.2)
        h = min(h, bed) if bed < -0.1 else h
    # Flatten takeoff pad zone (PAD-01 at 0,0) and secondary meadow pad (PAD-02 at 16,10)
    if math.hypot(x, y) < 7.0:
        return 0.0
    d_p2 = math.hypot(x - 16.0, y - 10.0)
    if d_p2 < 6.0:
        return 0.0
    elif d_p2 < 10.0:
        f = (d_p2 - 6.0) / 4.0
        h = h * f
    return h


def make_textures() -> None:
    TEX.mkdir(parents=True, exist_ok=True)
    # 1. Baked terrain albedo map matching terrain_height(x,y) over [-68,68]^2 (1024px HD!)
    size = 1024
    g1 = fbm(size, 5, 6, seed=301)
    g2 = fbm(size, 4, 24, seed=302)
    alb = np.zeros((size, size, 3), dtype=np.float32)
    hmap = np.zeros((size, size), dtype=np.float32)
    ys = np.linspace(68.0, -68.0, size)
    xs = np.linspace(-68.0, 68.0, size)
    for j in range(0, size, 2):
        y = float(ys[j])
        for i in range(0, size, 2):
            x = float(xs[i])
            h = terrain_height(x, y)
            hmap[j:j+2, i:i+2] = h
    # Vectorized slope & biome shading
    gy, gx = np.gradient(hmap)
    slope = np.clip(np.hypot(gx, gy) * 1.4, 0.0, 1.0)
    noise = 0.84 + 0.30 * g1 + 0.08 * g2

    # Base meadow grass
    grass = np.stack([0.28 * noise, 0.36 * noise, 0.16 * noise], axis=-1)
    # Golden alpine dry meadow on higher sunlit shelves
    gold_w = np.clip((hmap - 5.5) / 6.5, 0.0, 1.0) * (1.0 - slope)
    golden = np.stack([0.52 * noise, 0.44 * noise, 0.21 * noise], axis=-1)
    # Dark weathered rocky cliffs on steep slopes
    rock_w = np.clip((slope - 0.28) * 3.0, 0.0, 1.0)
    rock_c = np.stack([0.20 * noise, 0.18 * noise, 0.16 * noise], axis=-1)
    # Central sandy village clearing & winding dirt path
    yy, xx = np.meshgrid(ys, xs, indexing="ij")
    d_clear = np.hypot(xx, yy)
    clear_w = np.clip((14.5 - d_clear) / 5.5, 0.0, 1.0)
    sand = np.stack([0.56 * noise, 0.50 * noise, 0.37 * noise], axis=-1)
    # Shoreline mud
    mud_w = np.clip((-0.6 - hmap) * 0.9, 0.0, 1.0)
    mud = np.stack([0.26 * noise, 0.24 * noise, 0.18 * noise], axis=-1)

    alb = grass * (1.0 - gold_w[..., None]) + golden * gold_w[..., None]
    alb = alb * (1.0 - clear_w[..., None]) + sand * clear_w[..., None]
    alb = alb * (1.0 - rock_w[..., None]) + rock_c * rock_w[..., None]
    alb = alb * (1.0 - mud_w[..., None]) + mud * mud_w[..., None]
    save_rgb(alb, TEX / "valley_terrain_albedo.png")
    save_rgb(height_to_normal(g1 * 0.65 + g2 * 0.35 + hmap * 0.06, 2.8), TEX / "valley_terrain_normal.png")

    # 2. Concentric high-contrast Observation Checkpoint Board (non-combat optical calibration target!)
    ts = 1024
    img = Image.new("RGB", (ts, ts), (222, 214, 196))
    d = ImageDraw.Draw(img)
    c = ts // 2
    rings = [
        (465, (38, 42, 48)),
        (420, (226, 218, 200)),
        (340, (176, 38, 32)),
        (260, (228, 222, 206)),
        (180, (38, 86, 76)),
        (105, (198, 152, 58)),
        (48, (176, 34, 28)),
    ]
    for rad, col in rings:
        d.ellipse((c - rad, c - rad, c + rad, c + rad), fill=col)
    d.line((c - 465, c, c + 465, c), fill=(26, 28, 32), width=5)
    d.line((c, c - 465, c, c + 465), fill=(26, 28, 32), width=5)
    font = ImageFont.truetype(FONT_BOLD, 34)
    d.text((c - 156, 24), "OPTICAL CHECKPOINT", font=font, fill=(24, 26, 30))
    d.text((c - 110, ts - 62), "BONES // S-01", font=font, fill=(24, 26, 30))
    save_rgb(np.asarray(img, dtype=np.float32) / 255.0, TEX / "obs_board_albedo.png")

    # 3. Alpine lodge timber & stone roof shingle
    t1 = fbm(512, 5, 10, seed=310)
    yy_w = np.mgrid[0:512, 0:512][0]
    shingle = ((yy_w % 32) < 3).astype(np.float32)
    v_r = 0.16 + 0.08 * t1 - 0.06 * shingle
    save_rgb(np.stack([v_r * 1.15, v_r * 0.90, v_r * 0.68], axis=-1), TEX / "valley_shingle_albedo.png")


def build_terrain_mesh(n: int = 84) -> Path:
    m = Mesh("valley_terrain", uv_scale=1.0)
    span = 68.0

    def pt(i: int, j: int):
        u, v = i / n, j / n
        x = -span + 2.0 * span * u
        y = -span + 2.0 * span * v
        z = terrain_height(x, y)
        return (x, y, z), (u, v)

    for j in range(n):
        for i in range(n):
            p00, uv00 = pt(i, j)
            p10, uv10 = pt(i + 1, j)
            p11, uv11 = pt(i + 1, j + 1)
            p01, uv01 = pt(i, j + 1)
            m.quad(p00, p10, p11, p01, [uv00, uv10, uv11, uv01])
    m.set_uniform_material("valley_terrain", (0.45, 0.42, 0.34))
    return m.export_dae(MESHES / "valley_terrain.dae", material_name="valley_terrain")


def build_pine_tree() -> Path:
    """Multi-tier drooping evergreen alpine pine tree."""
    m = Mesh("pine_canopy", uv_scale=1.0)
    tiers = [
        (1.6, 2.35, 1.85),
        (2.8, 1.95, 1.75),
        (4.0, 1.55, 1.65),
        (5.1, 1.12, 1.55),
        (6.1, 0.65, 1.35),
    ]
    for z0, r_bot, h in tiers:
        m.cylinder((0.0, 0.0, z0 + h / 2.0), r_bot, h, segments=10, radius_top=0.06)
    m.set_uniform_material("pine_canopy", (0.14, 0.24, 0.13))
    return m.export_dae(MESHES / "pine_canopy.dae", material_name="pine_canopy")


def build_arch_bridge() -> Path:
    """Curved stone footbridge spanning the valley river."""
    m = Mesh("stone_bridge", uv_scale=1.0)
    segs = 14
    length = 14.0
    width = 2.8
    for i in range(segs):
        t0, t1 = i / segs, (i + 1) / segs
        x0 = -length / 2 + length * t0
        x1 = -length / 2 + length * t1
        z0 = -0.35 + 1.85 * math.sin(math.pi * t0)
        z1 = -0.35 + 1.85 * math.sin(math.pi * t1)
        xm, zm = (x0 + x1) / 2, (z0 + z1) / 2
        pitch = -math.atan2(z1 - z0, x1 - x0)
        seg_l = math.hypot(x1 - x0, z1 - z0) + 0.08
        m.box((xm, 0.0, zm), (seg_l, width, 0.42), euler=(0.0, pitch, 0.0))
        # Low stone parapets on both sides
        for sy in (-1, 1):
            m.box((xm, sy * (width / 2 - 0.18), zm + 0.52), (seg_l, 0.28, 0.72), euler=(0.0, pitch, 0.0))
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
      <geometry><mesh><uri>{uri}</uri><scale>{scale}</scale></mesh></geometry>
{mat}
      <cast_shadows>{'true' if shadow else 'false'}</cast_shadows>
    </visual>"""


def build_env_sdf() -> Path:
    M_TERR = _mat("0.72 0.70 0.66 1", "0.94 0.92 0.88 1", "0.04 0.04 0.03 1",
                  tex="valley_terrain_albedo.png", norm="valley_terrain_normal.png", rough=0.92, metal=0.0)
    M_WATER = _mat("0.16 0.30 0.34 1", "0.22 0.42 0.46 1", "0.85 0.92 0.95 1")
    M_WOOD = _mat("0.34 0.24 0.16 1", "0.50 0.35 0.23 1", "0.06 0.05 0.04 1", tex="citadel_wood_albedo.png", rough=0.84, metal=0.02)
    M_SHINGLE = _mat("0.28 0.22 0.16 1", "0.42 0.33 0.24 1", "0.08 0.06 0.05 1", tex="valley_shingle_albedo.png", rough=0.80, metal=0.04)
    M_STONE = _mat("0.48 0.44 0.38 1", "0.68 0.62 0.54 1", "0.05 0.04 0.04 1")
    M_PINE = _mat("0.12 0.22 0.11 1", "0.18 0.34 0.16 1", "0.03 0.04 0.02 1")
    M_TRUNK = _mat("0.24 0.16 0.10 1", "0.34 0.23 0.15 1", "0.02 0.02 0.02 1")
    M_BOARD = _mat("0.88 0.86 0.82 1", "1.0 0.98 0.95 1", "0.10 0.10 0.10 1", tex="obs_board_albedo.png", rough=0.72, metal=0.05)
    M_BRONZE = _mat("0.56 0.42 0.18 1", "0.82 0.62 0.26 1", "0.68 0.55 0.26 1")
    M_AURA = _mat("0.65 0.04 0.04 1", "0.78 0.05 0.04 1", "0.5 0.05 0.05 1", emissive="0.92 0.04 0.03 1")
    M_PAD1 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.10 0.09 0.08 1", tex="citadel_pad_01.png", rough=0.74, metal=0.06)
    M_PAD2 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.10 0.09 0.08 1", tex="citadel_pad_02.png", rough=0.74, metal=0.06)
    M_LANTERN = _mat("1.0 0.74 0.30 1", "1.0 0.82 0.42 1", "0.5 0.3 0.1 1", emissive="0.98 0.68 0.22 1")

    v = [
        _mesh("terrain", "meshes/valley_terrain.dae", "0 0 0 0 0 0", M_TERR, shadow=False),
        _box("river_water", "0 -10 -1.25 0 0 0", "130 120 0.08", M_WATER, shadow=False),
        # Stone arch bridge spanning the river SW of PAD-01
        _mesh("bridge", "meshes/stone_bridge.dae", "-8.0 -18.0 -0.25 0 0 1.25", M_STONE),
        # Wooden lakeside piers with grounded timber pilings
        _box("pier_1", "-2.5 -14.8 -0.85 0 0 0.25", "7.5 2.0 0.22", M_WOOD),
        _cyl("pp1_a", "-5.6 -15.6 -1.55 0 0 0", 0.16, 1.4, M_TRUNK),
        _cyl("pp1_b", "0.6 -14.0 -1.55 0 0 0", 0.16, 1.4, M_TRUNK),
        _box("pier_2", "5.5 -16.5 -0.85 0 0 -0.35", "7.0 1.9 0.22", M_WOOD),
        _cyl("pp2_a", "2.6 -15.5 -1.55 0 0 0", 0.16, 1.4, M_TRUNK),
        _cyl("pp2_b", "8.4 -17.5 -1.55 0 0 0", 0.16, 1.4, M_TRUNK),
        # PAD-01 (Home) & PAD-02 (Meadow pad)
        _cyl("pad1_base", "0 0 0.03 0 0 0", 5.55, 0.06, M_STONE, shadow=False),
        _mesh("pad1_ring", "../BaseEnvironment/meshes/pad_bronze_ring.dae", "0 0 0.075 0 0 0", M_BRONZE, shadow=False),
        _mesh("pad1_disc", "../BaseEnvironment/meshes/pad_disc.dae", "0 0 0.082 0 0 0", M_PAD1, shadow=False),
        _mesh("pad1_aura", "../BaseEnvironment/meshes/aura_ring.dae", "0 0 0.098 0 0 0", M_AURA, shadow=False),
        _cyl("pad2_base", "16 10 0.03 0 0 0", 5.55, 0.06, M_STONE, shadow=False),
        _mesh("pad2_ring", "../BaseEnvironment/meshes/pad_bronze_ring.dae", "16 10 0.075 0 0 0", M_BRONZE, shadow=False),
        _mesh("pad2_disc", "../BaseEnvironment/meshes/pad_disc.dae", "16 10 0.082 0 0 0", M_PAD2, shadow=False),
        # Non-combat HD Observation Checkpoint Board (dry ground facing PAD-01)
        _cyl("obs_post_l", "12.0 0.45 2.2 0 0 0", 0.16, 4.4, M_WOOD),
        _cyl("obs_post_r", "12.0 4.75 2.2 0 0 0", 0.16, 4.4, M_WOOD),
        _box("obs_frame", "12.0 2.60 3.2 0 0 0", "0.26 4.45 4.3", M_WOOD),
        _box("obs_face", "11.82 2.60 3.2 0 0 0", "0.08 3.92 3.92", M_BOARD),
        _box("obs_cap", "12.0 2.60 5.50 0 0 0", "0.90 5.0 0.36", M_SHINGLE),
    ]

    # Timber mountain lodges clustered north-west of the clearing
    lodges = [
        (-13.0, 9.0, 8.5, 5.6, 4.4, 0.15),
        (-18.5, 2.5, 6.2, 4.6, 3.6, -0.35),
        (-9.5, 16.5, 6.8, 4.8, 3.8, 0.45),
        (10.5, 19.5, 9.8, 6.2, 4.8, -0.20),
        (22.5, 3.5, 6.4, 4.8, 3.6, 0.65),
    ]
    c = [
        """    <collision name="ground_plane">
      <pose>0 0 0 0 0 0</pose>
      <geometry><plane><normal>0 0 1</normal><size>160 160</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>""",
        """    <collision name="pad1_col"><pose>0 0 0.045 0 0 0</pose><geometry><cylinder><radius>5.3</radius><length>0.09</length></cylinder></geometry></collision>""",
        """    <collision name="pad2_col"><pose>16 10 0.045 0 0 0</pose><geometry><cylinder><radius>5.3</radius><length>0.09</length></cylinder></geometry></collision>""",
    ]
    for i, (lx, ly, sx, sy, sz, yaw) in enumerate(lodges):
        z0 = max(0.0, terrain_height(lx, ly))
        c.append(f"""    <collision name="ldg_c_{i}"><pose>{lx} {ly} {z0+sz/2:.2f} 0 0 {yaw}</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>""")
        v.extend([
            _box(f"ldg_b_{i}", f"{lx} {ly} {z0+sz/2:.2f} 0 0 {yaw}", f"{sx} {sy} {sz}", M_WOOD),
            _box(f"ldg_r0_{i}", f"{lx} {ly} {z0+sz+0.4:.2f} 0 0 {yaw}", f"{sx+1.4} {sy+1.4} 0.65", M_SHINGLE),
            _box(f"ldg_r1_{i}", f"{lx} {ly} {z0+sz+1.15:.2f} 0 0 {yaw}", f"{sx+0.2} {sy-1.2} 1.05", M_SHINGLE),
            _box(f"ldg_win_{i}", f"{lx} {ly - sy/2 - 0.06 if ly > 0 else ly + sy/2 + 0.06} {z0+sz*0.48:.2f} 0 0 {yaw}", "1.6 0.14 1.1", M_LANTERN, shadow=False),
        ])

    # Scatter 48 evergreen alpine pines along mountain slopes and ridges
    rng = random.Random(77)
    placed = 0
    attempts = 0
    while placed < 48 and attempts < 400:
        attempts += 1
        ang = rng.uniform(0, 2 * math.pi)
        rad = rng.uniform(19.0, 52.0)
        tx, ty = rad * math.cos(ang), rad * math.sin(ang)
        tz = terrain_height(tx, ty)
        if tz < 0.2:
            continue
        if any(math.hypot(tx - lx, ty - ly) < 7.5 for lx, ly, *_ in lodges):
            continue
        if math.hypot(tx - 16.0, ty - 10.0) < 9.0 or math.hypot(tx - 12.0, ty + 3.0) < 6.0:
            continue
        sc = rng.uniform(0.85, 1.48)
        v.extend([
            _cyl(f"ptrk_{placed}", f"{tx:.2f} {ty:.2f} {tz+1.2*sc:.2f} 0 0 0", 0.22 * sc, 2.4 * sc, M_TRUNK, shadow=False),
            _mesh(f"pcan_{placed}", "meshes/pine_canopy.dae", f"{tx:.2f} {ty:.2f} {tz+0.1:.2f} 0 0 {rng.uniform(0,6.28):.2f}",
                  M_PINE, shadow=False, scale=f"{sc:.2f} {sc:.2f} {sc:.2f}"),
        ])
        placed += 1

    MODEL.mkdir(parents=True, exist_ok=True)
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="ValleyEnvironment">
    <static>true</static>
    <link name="valley_link">
{chr(10).join(c)}
{chr(10).join(v)}
    </link>
  </model>
</sdf>
"""
    cfg = """<model>
  <name>ValleyEnvironment</name>
  <version>1.0</version>
  <sdf version="1.11">env.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>HD alpine mountain-ringed valley with winding river, arch bridge, timber lodges, pines, and observation checkpoint board</description>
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
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.25</near><far>240</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>{rate}</update_rate>
        <topic>/bones/{name}/image</topic>
      </sensor>
    </link>
  </model>"""


def build_world() -> Path:
    WORLDS.mkdir(parents=True, exist_ok=True)
    cams = "\n".join([
        _camera("cam_overview", "26 -24 18.0 0 0 0", fov=1.18, yaw=2.36, pitch=0.52, rate=4),
        _camera("cam_pad_closeup", "2.3 -2.4 1.38 0 0 0", fov=1.02, yaw=2.35, pitch=0.35, rate=3),
        _camera("cam_hangar", "5.5 -6.5 3.6 0 0 0", fov=1.12, yaw=0.52, pitch=0.10, rate=1),
        _camera("cam_pad2", "24 4 5.5 0 0 0", fov=1.10, yaw=2.45, pitch=0.36, rate=1),
    ])
    world = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="bones_base">
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>2.8 -3.0 1.65 0 0.34 2.34</pose>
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
      <linear_velocity>1.1 -0.5 0.0</linear_velocity>
    </wind>

    <scene>
      <ambient>0.58 0.60 0.62 1</ambient>
      <background>0.52 0.58 0.66 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="alpine_sun">
      <cast_shadows>true</cast_shadows>
      <diffuse>0.92 0.88 0.80 1</diffuse>
      <specular>0.30 0.28 0.24 1</specular>
      <direction>-0.38 0.36 -0.84</direction>
    </light>
    <light type="point" name="valley_fill">
      <pose>0 0 28 0 0 0</pose>
      <diffuse>0.46 0.54 0.66 1</diffuse><specular>0.12 0.14 0.18 1</specular>
      <attenuation><range>90</range><constant>0.35</constant><linear>0.015</linear><quadratic>0.001</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="hero_key">
      <pose>2.6 -2.6 2.8 0 0 0</pose>
      <diffuse>0.82 0.78 0.70 1</diffuse><specular>0.45 0.42 0.36 1</specular>
      <attenuation><range>14</range><constant>0.40</constant><linear>0.08</linear><quadratic>0.016</quadratic></attenuation>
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
      <force_approximation_scaling_factor>0.28</force_approximation_scaling_factor>
      <horizontal>
        <magnitude>
          <time_for_rise>8</time_for_rise>
          <sin><amplitude_percent>0.35</amplitude_percent><period>35</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>0.25</stddev></noise>
        </magnitude>
        <direction>
          <time_for_rise>12</time_for_rise>
          <sin><amplitude>0.25</amplitude><period>50</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>0.08</stddev></noise>
        </direction>
      </horizontal>
      <vertical>
        <noise type="gaussian"><mean>0</mean><stddev>0.05</stddev></noise>
      </vertical>
    </plugin>
    <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>

    <include><uri>model://ValleyEnvironment</uri></include>
    <include><uri>model://Bones</uri><pose>0 0 0.356 0 0 0.45</pose></include>

{cams}
  </world>
</sdf>
"""
    out = WORLDS / "bones_valley.sdf"
    out.write_text(world, encoding="utf-8")
    return out


def main() -> None:
    MESHES.mkdir(parents=True, exist_ok=True)
    make_textures()
    build_terrain_mesh()
    build_pine_tree()
    build_arch_bridge()
    env = build_env_sdf()
    world = build_world()
    print("Wrote", env)
    print("Wrote", world)


if __name__ == "__main__":
    main()
