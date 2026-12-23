"""Cinematic HD fortified stone citadel courtyard for Bones (OGRE 1 + smooth .dae + 1024px PBR).

Features:
- Sweeping concave upturned hipped pagoda roofs (smooth COLLADA .dae meshes)
- True circular flat-UV landing medallions (no square corners, no radial UV swirls)
- Smooth hollow glowing crimson aura ring under Bones on PAD-01
- Organic multi-branch courtyard trees with clustered irregular canopies
- 1024x1024 normal-mapped limestone masonry, carved stone relief ramp, slate tile, cedar wood
- Golden-hour warm key + cool slate sky fill + rim light for crisp 3D depth
"""

from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "assets"
MODEL = ROOT / "models" / "BaseEnvironment"
WORLDS = ROOT / "worlds"

PAD_01 = (0.0, 0.0)
PAD_02 = (14.0, -14.0)
MARKS = [(10.0, 7.0), (-9.0, 10.5), (8.0, -4.0), (-10.0, -8.0)]


def _mat(amb: str, diff: str, spec: str = "0.08 0.07 0.06 1", emissive: str | None = None,
         tex: str | None = None, norm: str | None = None, rough: float = 0.85, metal: float = 0.05) -> str:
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
      <surface><friction><ode><mu>1.1</mu><mu2>1.1</mu2></ode></friction></surface>
    </collision>"""


def _add_guardian(v: list[str], prefix: str, x: float, y: float, z: float, yaw: float,
                  mat_stone: str, mat_stone_dark: str, mat_bronze: str) -> None:
    """Monumental stepped stone pedestal + sculpted guardian bust."""
    v.extend([
        _box(f"{prefix}_p0", f"{x:.2f} {y:.2f} {z+0.25:.2f} 0 0 {yaw:.2f}", "2.5 2.5 0.50", mat_stone_dark),
        _box(f"{prefix}_p1", f"{x:.2f} {y:.2f} {z+1.00:.2f} 0 0 {yaw:.2f}", "2.0 2.0 1.05", mat_stone),
        _box(f"{prefix}_p2", f"{x:.2f} {y:.2f} {z+1.65:.2f} 0 0 {yaw:.2f}", "2.35 2.35 0.28", mat_bronze),
        _box(f"{prefix}_torso", f"{x:.2f} {y:.2f} {z+2.58:.2f} 0 0 {yaw:.2f}", "1.35 1.05 1.55", mat_stone),
        _box(f"{prefix}_pauld_l", f"{x:.2f} {y-0.85:.2f} {z+3.05:.2f} 0.2 0 {yaw:.2f}", "0.88 0.55 0.65", mat_bronze),
        _box(f"{prefix}_pauld_r", f"{x:.2f} {y+0.85:.2f} {z+3.05:.2f} -0.2 0 {yaw:.2f}", "0.88 0.55 0.65", mat_bronze),
        _box(f"{prefix}_head", f"{x:.2f} {y:.2f} {z+3.72:.2f} 0 0 {yaw:.2f}", "0.78 0.78 0.88", mat_stone),
        _box(f"{prefix}_helm", f"{x:.2f} {y:.2f} {z+4.26:.2f} 0 0 {yaw:.2f}", "0.96 0.96 0.26", mat_bronze),
        _box(f"{prefix}_crest", f"{x:.2f} {y:.2f} {z+4.58:.2f} 0 0 {yaw:.2f}", "0.24 0.78 0.42", mat_bronze),
    ])


def _add_banner(v: list[str], prefix: str, x: float, y: float, z: float, yaw: float,
                mat_banner: str, mat_wood: str, mat_bronze: str) -> None:
    v.append(_cyl(f"{prefix}_pole", f"{x:.2f} {y:.2f} {z+4.3:.2f} 0 0 0", 0.11, 8.6, mat_wood))
    v.append(_cyl(f"{prefix}_base", f"{x:.2f} {y:.2f} {z+0.35:.2f} 0 0 0", 0.28, 0.70, mat_bronze))
    v.append(_cyl(f"{prefix}_cap", f"{x:.2f} {y:.2f} {z+8.75:.2f} 0 0 0", 0.20, 0.36, mat_bronze))
    ox, oy = 0.78 * math.cos(yaw), 0.78 * math.sin(yaw)
    v.append(_box(f"{prefix}_arm", f"{x+ox:.2f} {y+oy:.2f} {z+8.1:.2f} 0 0 {yaw:.2f}", "1.55 0.14 0.14", mat_wood))
    v.append(_box(f"{prefix}_cloth", f"{x+ox:.2f} {y+oy:.2f} {z+5.7:.2f} 0 0 {yaw:.2f}", "1.32 0.06 4.6", mat_banner, shadow=False))


def build_env_sdf() -> Path:
    # HD 1024px Normal-Mapped PBR Materials
    M_GROUND = _mat("0.50 0.44 0.35 1", "0.72 0.63 0.50 1", "0.04 0.03 0.02 1",
                    tex="citadel_ground_albedo.png", norm="citadel_ground_normal.png", rough=0.92, metal=0.0)
    M_STONE = _mat("0.52 0.47 0.40 1", "0.76 0.69 0.59 1", "0.06 0.05 0.04 1",
                   tex="citadel_stone_albedo.png", norm="citadel_stone_normal.png", rough=0.86, metal=0.02)
    M_STONE_DARK = _mat("0.34 0.30 0.26 1", "0.49 0.44 0.37 1", "0.05 0.04 0.03 1")
    M_STONE_WARM = _mat("0.48 0.42 0.34 1", "0.66 0.58 0.48 1", "0.06 0.05 0.04 1")
    M_SLATE = _mat("0.20 0.22 0.26 1", "0.32 0.35 0.42 1", "0.24 0.26 0.32 1",
                   tex="citadel_slate_albedo.png", norm="citadel_slate_normal.png", rough=0.60, metal=0.14)
    M_WOOD = _mat("0.36 0.25 0.17 1", "0.52 0.36 0.24 1", "0.08 0.06 0.04 1",
                  tex="citadel_wood_albedo.png", norm="citadel_wood_normal.png", rough=0.82, metal=0.02)
    M_RELIEF = _mat("0.52 0.45 0.35 1", "0.76 0.67 0.52 1", "0.10 0.09 0.07 1",
                    tex="citadel_relief_albedo.png", rough=0.78, metal=0.06)
    M_BRONZE = _mat("0.54 0.41 0.18 1", "0.82 0.62 0.26 1", "0.70 0.56 0.28 1")
    M_CRIMSON = _mat("0.40 0.08 0.07 1", "0.62 0.12 0.11 1", "0.28 0.12 0.10 1")
    M_BANNER = _mat("0.58 0.15 0.13 1", "0.84 0.22 0.19 1", "0.12 0.08 0.06 1",
                    tex="citadel_banner_albedo.png", rough=0.80, metal=0.02)
    M_FOLIAGE = _mat("0.18 0.25 0.13 1", "0.30 0.40 0.21 1", "0.04 0.05 0.03 1")
    M_BARK = _mat("0.26 0.19 0.13 1", "0.38 0.28 0.19 1", "0.03 0.02 0.02 1")
    M_GRASS = _mat("0.24 0.28 0.14 1", "0.34 0.40 0.20 1", "0.02 0.02 0.01 1")
    M_LANTERN = _mat("1.0 0.72 0.28 1", "1.0 0.80 0.40 1", "0.5 0.3 0.1 1", emissive="0.98 0.66 0.20 1")
    M_AURA_RED = _mat("0.65 0.04 0.04 1", "0.78 0.05 0.04 1", "0.5 0.05 0.05 1", emissive="0.92 0.04 0.03 1")
    M_BAY_DARK = _mat("0.10 0.09 0.08 1", "0.16 0.15 0.13 1", "0.04 0.04 0.04 1")
    M_PAD1 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.12 0.10 0.08 1", tex="citadel_pad_01.png", rough=0.72, metal=0.08)
    M_PAD2 = _mat("0.82 0.78 0.72 1", "0.98 0.94 0.88 1", "0.12 0.10 0.08 1", tex="citadel_pad_02.png", rough=0.72, metal=0.08)
    M_MARK = _mat("0.82 0.78 0.70 1", "0.98 0.94 0.88 1", "0.10 0.09 0.07 1", tex="citadel_mark_albedo.png", rough=0.74, metal=0.08)

    v: list[str] = []
    c: list[str] = []

    # ------------------------------------------------- Ground Plane & Courtyard
    c.append("""    <collision name="ground_plane">
      <pose>0 0 0 0 0 0</pose>
      <geometry><plane><normal>0 0 1</normal><size>240 240</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>""")
    # Clean tiled 4x4 courtyard slabs (sharp 1024px ground texture scale!)
    for gx in (-40, 0, 40):
        for gy in (-40, 0, 40):
            v.append(_box(f"ground_{gx}_{gy}", f"{gx} {gy} -0.06 0 0 0", "40 40 0.12", M_GROUND, shadow=False))

    # Mossy garden beds flanking perimeter walls
    v.append(_box("moss_n", "0 31.5 0.015 0 0 0", "76 8.0 0.03", M_GRASS, shadow=False))
    v.append(_box("moss_w", "-37.5 0 0.015 0 0 0", "7.0 66 0.03", M_GRASS, shadow=False))
    # Ceremonial flagstone walkway leading west from PAD-01 toward the Keep portal
    v.append(_box("ave_main", "-10.5 0 0.016 0 0 0", "14.5 5.6 0.032", M_STONE_DARK, shadow=False))
    v.append(_box("ave_bdr_s", "-10.5 -2.95 0.024 0 0 0", "14.5 0.34 0.048", M_BRONZE, shadow=False))
    v.append(_box("ave_bdr_n", "-10.5 2.95 0.024 0 0 0", "14.5 0.34 0.048", M_BRONZE, shadow=False))

    # ------------------------------------------ True Circular Landing Medallions
    for idx, (cx, cy), top_mat in [(1, PAD_01, M_PAD1), (2, PAD_02, M_PAD2)]:
        c.append(_col_cyl(f"pad_{idx}_col", f"{cx} {cy} 0.05 0 0 0", 5.34, 0.10))
        v.append(_cyl(f"pad_{idx}_base", f"{cx} {cy} 0.034 0 0 0", 5.62, 0.068, M_STONE_DARK, shadow=False))
        v.append(_mesh(f"pad_{idx}_ring", "pad_bronze_ring.dae", f"{cx} {cy} 0.082 0 0 0", M_BRONZE, shadow=False))
        v.append(_mesh(f"pad_{idx}_disc", "pad_disc.dae", f"{cx} {cy} 0.088 0 0 0", top_mat, shadow=False))
        # Four traditional carved stone lantern bollards
        for k in range(4):
            a = k * math.pi / 2 + math.pi / 4
            lx, ly = cx + 5.25 * math.cos(a), cy + 5.25 * math.sin(a)
            v.append(_box(f"pad_{idx}_lb_{k}", f"{lx:.2f} {ly:.2f} 0.32 0 0 {a:.2f}", "0.32 0.32 0.64", M_STONE_DARK))
            v.append(_box(f"pad_{idx}_ll_{k}", f"{lx:.2f} {ly:.2f} 0.74 0 0 {a:.2f}", "0.24 0.24 0.24", M_LANTERN, shadow=False))
            v.append(_box(f"pad_{idx}_lc_{k}", f"{lx:.2f} {ly:.2f} 0.94 0 0 {a:.2f}", "0.42 0.42 0.14", M_SLATE))

    # Crisp smooth hollow crimson ground ring beneath Bones (zero transparency = zero depth bugs!)
    v.append(_mesh("pad1_aura_ring", "aura_ring.dae", "0 0 0.103 0 0 0", M_AURA_RED, shadow=False))

    # ---------------------------------------- True Circular Observation Mark Zones
    for i, (cx, cy) in enumerate(MARKS):
        v.append(_mesh(f"mark_{i}_disc", "mark_disc.dae", f"{cx} {cy} 0.014 0 0 0", M_MARK, shadow=False))
        bx, by = cx + 1.88, cy + 1.88
        v.append(_box(f"mark_{i}_post", f"{bx:.2f} {by:.2f} 0.48 0 0 0", "0.24 0.24 0.96", M_STONE_DARK))
        v.append(_box(f"mark_{i}_lan", f"{bx:.2f} {by:.2f} 1.08 0 0 0", "0.22 0.22 0.26", M_LANTERN, shadow=False))
        v.append(_box(f"mark_{i}_cap", f"{bx:.2f} {by:.2f} 1.30 0 0 0", "0.42 0.42 0.14", M_SLATE))

    # -------------------------------------------- Main Citadel Keep & Grand Hangar
    hx, hy, hw, hd, hh = -26.0, 0.0, 20.0, 24.0, 11.2
    hx0, hx1 = hx - hw / 2, hx + hw / 2
    c.extend([
        _col_box("keep_rear", f"{hx0 + 0.6} {hy} {hh/2} 0 0 0", f"1.2 {hd} {hh}"),
        _col_box("keep_south", f"{hx} {hy - hd/2 + 0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}"),
        _col_box("keep_north", f"{hx} {hy + hd/2 - 0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}"),
        _col_box("keep_roof", f"{hx} {hy} {hh + 0.5} 0 0 0", f"{hw + 1.0} {hd + 1.0} 1.0"),
        _col_box("keep_fs", f"{hx1 - 0.6} -8.5 {hh/2} 0 0 0", "1.2 7.0 11.2"),
        _col_box("keep_fn", f"{hx1 - 0.6} 8.5 {hh/2} 0 0 0", "1.2 7.0 11.2"),
    ])
    v.extend([
        _box("keep_rear_v", f"{hx0 + 0.6} {hy} {hh/2} 0 0 0", f"1.2 {hd} {hh}", M_STONE),
        _box("keep_south_v", f"{hx} {hy - hd/2 + 0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}", M_STONE),
        _box("keep_north_v", f"{hx} {hy + hd/2 - 0.6} {hh/2} 0 0 0", f"{hw} 1.2 {hh}", M_STONE),
        _box("keep_fs_v", f"{hx1 - 0.6} -8.5 {hh/2} 0 0 0", "1.2 7.0 11.2", M_STONE),
        _box("keep_fn_v", f"{hx1 - 0.6} 8.5 {hh/2} 0 0 0", "1.2 7.0 11.2", M_STONE),
        _box("keep_lintel", f"{hx1 - 0.6} 0 9.4 0 0 0", "1.2 10.0 3.6", M_STONE),
        _box("keep_cornice", f"{hx1 + 0.15} 0 {hh - 0.25:.2f} 0 0 0", f"0.9 {hd + 0.8} 0.55", M_BRONZE),
        _box("keep_bay_flr", f"{hx} 0 0.025 0 0 0", f"{hw - 1.5} 18.0 0.05", M_BAY_DARK, shadow=False),
        # Crimson portal columns + carved lintel beam + bronze crest plaque
        _cyl("keep_col_s", f"{hx1 + 0.35} -4.95 3.85 0 0 0", 0.44, 7.7, M_CRIMSON),
        _cyl("keep_col_n", f"{hx1 + 0.35} 4.95 3.85 0 0 0", 0.44, 7.7, M_CRIMSON),
        _box("keep_cbase_s", f"{hx1 + 0.35} -4.95 0.35 0 0 0", "1.15 1.15 0.70", M_STONE_DARK),
        _box("keep_cbase_n", f"{hx1 + 0.35} 4.95 0.35 0 0 0", "1.15 1.15 0.70", M_STONE_DARK),
        _box("keep_beam", f"{hx1 + 0.35} 0 7.75 0 0 0", "1.1 11.8 0.85", M_CRIMSON),
        _box("keep_plaque", f"{hx1 + 0.55} 0 8.65 0 0 0", "0.32 4.8 1.05", M_BRONZE),
        # Terraces with timber battered retaining walls
        _box("terrace_s", "-13.5 -10.5 1.85 0 0 0", "5.2 9.2 3.7", M_STONE_DARK),
        _box("terrace_n", "-13.5 10.5 1.85 0 0 0", "5.2 9.2 3.7", M_STONE_DARK),
        _box("wood_wall_s", "-10.95 -10.5 1.85 0 -0.20 0", "0.55 9.2 3.8", M_WOOD),
        _box("wood_wall_n", "-10.95 10.5 1.85 0 -0.20 0", "0.55 9.2 3.8", M_WOOD),
    ])
    for k in range(8):
        v.append(_box(f"step_s_{k}", f"{-8.8 - k*0.48:.2f} -10.5 {0.22 + k*0.44:.2f} 0 0 0", "0.55 3.6 0.44", M_STONE_WARM))
        v.append(_box(f"step_n_{k}", f"{-8.8 - k*0.48:.2f} 10.5 {0.22 + k*0.44:.2f} 0 0 0", "0.55 3.6 0.44", M_STONE_WARM))
    v.append(_box("relief_ramp_s", "-10.5 -7.5 1.78 0 0.72 0", "5.1 1.72 0.36", M_RELIEF))
    v.append(_box("relief_ramp_n", "-10.5 7.5 1.78 0 0.72 0", "5.1 1.72 0.36", M_RELIEF))

    # Sweeping TRUE curved upturned pagoda roofs crowning the Keep!
    v.append(_mesh("keep_r1", "roof_keep_l1.dae", f"{hx} {hy} {hh:.2f} 0 0 0", M_SLATE))
    v.append(_box("keep_r1_ridge", f"{hx} {hy} {hh + 3.25:.2f} 0 0 0", "1.4 8.5 0.55", M_BRONZE))
    v.append(_box("keep_tier2", f"{hx} {hy} {hh + 3.6:.2f} 0 0 0", "11.6 13.6 3.8", M_CRIMSON))
    v.append(_mesh("keep_r2", "roof_keep_l2.dae", f"{hx} {hy} {hh + 5.5:.2f} 0 0 0", M_SLATE))
    v.append(_box("keep_r2_ridge", f"{hx} {hy} {hh + 8.35:.2f} 0 0 0", "0.95 5.4 0.55", M_BRONZE))

    _add_guardian(v, "guard_s", -12.6, -5.8, 0.0, 0.0, M_STONE, M_STONE_DARK, M_BRONZE)
    _add_guardian(v, "guard_n", -12.6, 5.8, 0.0, 0.0, M_STONE, M_STONE_DARK, M_BRONZE)
    _add_guardian(v, "guard_e1", 21.5, -14.0, 0.0, 3.14, M_STONE, M_STONE_DARK, M_BRONZE)

    _add_banner(v, "ban_kl", -15.0, -9.2, 0.0, 0.0, M_BANNER, M_WOOD, M_BRONZE)
    _add_banner(v, "ban_kr", -15.0, 9.2, 0.0, 0.0, M_BANNER, M_WOOD, M_BRONZE)
    _add_banner(v, "ban_e1", 20.0, 15.0, 0.0, -1.57, M_BANNER, M_WOOD, M_BRONZE)
    _add_banner(v, "ban_e2", 20.0, -2.0, 0.0, 3.14, M_BANNER, M_WOOD, M_BRONZE)

    # ------------------------------------------ Monumental Carved Obelisk Pillar
    ox, oy = -15.0, 17.5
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

    # ----------------------------------------------------- Side Flight Pavilions
    for name, wx, wy, sx, sy, sz, roof_dae in [
        ("pav_n", 14.0, 22.0, 18.0, 11.0, 6.2, "roof_pav_n.dae"),
        ("pav_s", -14.0, -24.0, 16.0, 10.0, 5.8, "roof_pav_s.dae"),
    ]:
        c.append(_col_box(f"{name}_c", f"{wx} {wy} {sz/2} 0 0 0", f"{sx} {sy} {sz}"))
        side_y = wy - sy / 2 - 0.22 if wy > 0 else wy + sy / 2 + 0.22
        v.extend([
            _box(f"{name}_plinth", f"{wx} {wy} 0.45 0 0 0", f"{sx+1.6} {sy+1.6} 0.90", M_STONE_DARK),
            _box(f"{name}_body", f"{wx} {wy} {sz/2+0.45} 0 0 0", f"{sx} {sy} {sz-0.9}", M_STONE),
            _box(f"{name}_door", f"{wx} {side_y} 2.4 0 0 0", "4.8 0.28 4.2", M_WOOD),
            _box(f"{name}_trim", f"{wx} {side_y} 4.75 0 0 0", "5.8 0.36 0.48", M_BRONZE),
            _mesh(f"{name}_roof", roof_dae, f"{wx} {wy} {sz + 0.15:.2f} 0 0 0", M_SLATE),
            _box(f"{name}_ridge", f"{wx} {wy} {sz + 2.85:.2f} 0 0 0", f"{sx*0.62:.2f} 0.65 0.48", M_BRONZE),
        ])
        for px in (-sx / 2 + 0.65, 0.0, sx / 2 - 0.65):
            v.append(_cyl(f"{name}_col_{px}", f"{wx+px:.2f} {side_y:.2f} {sz/2+0.3:.2f} 0 0 0", 0.32, sz - 0.4, M_CRIMSON))

    # --------------------------------------- Fortified Perimeter Battlement Walls
    wall_h = 8.4
    c.extend([
        _col_box("wall_w", "-42.0 0 4.2 0 0 0", "2.4 82.0 8.4"),
        _col_box("wall_n", "0 38.0 4.2 0 0 0", "86.0 2.4 8.4"),
        _col_box("wall_e", "42.0 0 4.2 0 0 0", "2.4 82.0 8.4"),
        _col_box("wall_s", "0 -38.0 4.2 0 0 0", "86.0 2.4 8.4"),
    ])
    # Tiled perimeter stone walls so masonry blocks stay crisp & proportional (no stretching!)
    for wy in (-27, 0, 27):
        v.append(_box(f"wall_w_{wy}", f"-42.0 {wy} 4.2 0 0 0", "2.4 27.6 8.4", M_STONE))
        v.append(_box(f"wall_e_{wy}", f"42.0 {wy} 4.2 0 0 0", "2.4 27.6 8.4", M_STONE))
    for wx in (-28.5, 0, 28.5):
        v.append(_box(f"wall_n_{wx}", f"{wx} 38.0 4.2 0 0 0", "29.0 2.4 8.4", M_STONE))
        v.append(_box(f"wall_s_{wx}", f"{wx} -38.0 4.2 0 0 0", "29.0 2.4 8.4", M_STONE))
    for y in range(-36, 37, 4):
        v.append(_box(f"mw_{y}", f"-42.0 {y} {wall_h+0.75:.2f} 0 0 0", "1.4 2.0 1.5", M_STONE_DARK))
        v.append(_box(f"me_{y}", f"42.0 {y} {wall_h+0.75:.2f} 0 0 0", "1.4 2.0 1.5", M_STONE_DARK))
    for x in range(-38, 39, 4):
        v.append(_box(f"mn_{x}", f"{x} 38.0 {wall_h+0.75:.2f} 0 0 0", "2.0 1.4 1.5", M_STONE_DARK))
        v.append(_box(f"ms_{x}", f"{x} -38.0 {wall_h+0.75:.2f} 0 0 0", "2.0 1.4 1.5", M_STONE_DARK))

    # Corner Watchtowers with TRUE curved pagoda roofs
    for i, (tx, ty) in enumerate([(-42, 38), (42, 38), (42, -38), (-42, -38)]):
        v.extend([
            _box(f"wt_{i}_b", f"{tx} {ty} 6.2 0 0 0", "7.6 7.6 12.4", M_STONE),
            _box(f"wt_{i}_c", f"{tx} {ty} 12.5 0 0 0", "8.2 8.2 0.45", M_BRONZE),
            _box(f"wt_{i}_t", f"{tx} {ty} 13.8 0 0 0", "6.4 6.4 2.4", M_CRIMSON),
            _mesh(f"wt_{i}_r", "roof_tower.dae", f"{tx} {ty} 15.0 0 0 0", M_SLATE),
        ])

    # Organic Multi-Branch Courtyard Trees
    for i, (tx, ty, yaw, sc) in enumerate([
        (-4.0, 22.5, 0.3, 1.05),
        (24.5, 11.5, 1.2, 1.15),
        (28.0, -10.5, 2.1, 0.95),
        (-26.5, 22.5, 0.8, 1.10),
        (5.5, -24.5, 1.7, 1.0),
    ]):
        v.extend([
            _cyl(f"tr_b_{i}", f"{tx} {ty} 0.32 0 0 0", 1.9, 0.64, M_STONE_DARK),
            _mesh(f"tr_t_{i}", "tree_trunk.dae", f"{tx} {ty} 0.50 0 0 {yaw:.2f}", M_BARK, scale=f"{sc} {sc} {sc}"),
            _mesh(f"tr_c_{i}", "tree_canopy.dae", f"{tx} {ty} {4.2*sc:.2f} 0 0 {yaw:.2f}", M_FOLIAGE, scale=f"{sc} {sc} {sc}"),
        ])

    # Courtyard Stone Lantern Pillars
    for i, (lx, ly) in enumerate([(-7.5, -4.5), (-7.5, 4.5), (7.5, 11.5), (18.5, -6.5)]):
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
  </model>
</sdf>
"""
    cfg = """<model>
  <name>BaseEnvironment</name>
  <version>4.0</version>
  <sdf version="1.11">env.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>HD cinematic fortified stone citadel courtyard with curved pagoda roofs, organic trees, and circular bronze landing medallions</description>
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
          <clip><near>0.25</near><far>190</far></clip>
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
        _camera("cam_overview", "13 -14 7.8 0 0 0", fov=1.15, yaw=2.34, pitch=0.34, rate=4),
        _camera("cam_pad_closeup", "2.15 -2.25 1.32 0 0 0", fov=1.00, yaw=2.35, pitch=0.36, rate=3),
        _camera("cam_hangar", "5 -11 4.5 0 0 0", fov=1.12, yaw=2.76, pitch=0.02, rate=1),
        _camera("cam_pad2", "22 -24 4.8 0 0 0", fov=1.10, yaw=2.25, pitch=0.32, rate=1),
    ])
    world = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="bones_base">
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>2.35 -2.45 1.42 0 0.34 2.34</pose>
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
      <linear_velocity>0.9 -0.45 0.0</linear_velocity>
    </wind>

    <!-- Cinematic golden-hour overcast sky + dramatic 3-point lighting -->
    <scene>
      <ambient>0.58 0.50 0.41 1</ambient>
      <background>0.50 0.42 0.33 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="golden_sun">
      <cast_shadows>true</cast_shadows>
      <diffuse>0.82 0.74 0.60 1</diffuse>
      <specular>0.30 0.24 0.16 1</specular>
      <direction>-0.42 0.34 -0.84</direction>
    </light>
    <light type="point" name="cool_sky_rim">
      <pose>-14.0 -16.0 16.0 0 0 0</pose>
      <diffuse>0.40 0.50 0.66 1</diffuse><specular>0.18 0.22 0.30 1</specular>
      <attenuation><range>65</range><constant>0.35</constant><linear>0.02</linear><quadratic>0.002</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="lantern_warm_w">
      <pose>-8.5 3.5 5.5 0 0 0</pose>
      <diffuse>0.72 0.50 0.24 1</diffuse><specular>0.20 0.12 0.06 1</specular>
      <attenuation><range>32</range><constant>0.40</constant><linear>0.04</linear><quadratic>0.005</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="hero_key">
      <pose>2.5 -2.5 2.8 0 0 0</pose>
      <diffuse>0.74 0.66 0.56 1</diffuse><specular>0.46 0.40 0.30 1</specular>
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

    <include><uri>model://BaseEnvironment</uri></include>
    <!-- Bones rests cleanly on PAD-01 (disc top 0.096 + skid bottom offset 0.266 = 0.362) -->
    <include><uri>model://Bones</uri><pose>0 0 0.362 0 0 0.45</pose></include>

{cams}
  </world>
</sdf>
"""
    out = WORLDS / "bones_base.sdf"
    out.write_text(world, encoding="utf-8")
    return out


def main() -> None:
    env = build_env_sdf()
    world = build_world()
    print("Wrote", env)
    print("Wrote", world)


if __name__ == "__main__":
    main()
