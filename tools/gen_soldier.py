"""Modern tactical patrol soldier generator (MultiCam BDU, FAST helmet, MOLLE vest, headset).

Creates:
- assets/textures/multicam_albedo.png  (1024x1024 procedural MultiCam camouflage fabric)
- assets/textures/molle_vest_albedo.png (512x512 coyote tan MOLLE webbing plate carrier)
- assets/models/ArmoredSoldier/meshes/*.dae
- assets/models/ArmoredSoldier/model.sdf & model.config

Unarmed static observation target for Gazebo Sim 10 (OGRE 1-safe) & OpenCV detection.
Dimensions: ~1.92 m tall, grounded cleanly at z = 0.0, facing +X (ENU).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence

import numpy as np
from PIL import Image, ImageDraw

from mesh_core import Mesh, Vec3, _add, _cross, _dot, _norm, _sub

ROOT = Path(__file__).resolve().parent.parent / "assets"
TEX = ROOT / "textures"
MODEL = ROOT / "models" / "ArmoredSoldier"
MESHES = MODEL / "meshes"


def _fbm(size: int, octaves: int = 5, base: int = 6, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((size, size), dtype=np.float32)
    amp, total = 1.0, 0.0
    for o in range(octaves):
        g = max(2, base * (2 ** o))
        small = rng.random((g, g), dtype=np.float32)
        img = Image.fromarray((small * 255).astype(np.uint8), "L").resize((size, size), Image.Resampling.BICUBIC)
        out += (np.asarray(img, dtype=np.float32) / 255.0) * amp
        total += amp
        amp *= 0.52
    return out / total


def make_tactical_textures() -> None:
    """Generate crisp 1024x1024 MultiCam fabric & 512x512 coyote MOLLE webbing textures."""
    TEX.mkdir(parents=True, exist_ok=True)
    size = 1024

    # Base cream-tan woven gradient
    n_base = _fbm(size, 4, 5, seed=71)
    n_olive = _fbm(size, 5, 7, seed=72)
    n_brown = _fbm(size, 5, 9, seed=73)
    n_dark = _fbm(size, 5, 13, seed=74)
    n_light = _fbm(size, 5, 15, seed=75)

    # Authentic MultiCam palette (tan, khaki, olive-green, earth-brown, dark-umber, pale-cream)
    img = np.zeros((size, size, 3), dtype=np.float32)
    img[:, :] = np.array([0.62, 0.56, 0.42])  # warm khaki base
    tan_m = np.clip((n_base - 0.45) * 4.5, 0.0, 1.0)[..., None]
    img = img * (1.0 - tan_m) + np.array([0.50, 0.44, 0.30]) * tan_m

    olive_m = (n_olive > 0.53).astype(np.float32)[..., None]
    img = img * (1.0 - olive_m) + np.array([0.33, 0.36, 0.22]) * olive_m

    brown_m = (n_brown > 0.60).astype(np.float32)[..., None]
    img = img * (1.0 - brown_m) + np.array([0.36, 0.27, 0.17]) * brown_m

    light_m = (n_light > 0.68).astype(np.float32)[..., None]
    img = img * (1.0 - light_m) + np.array([0.74, 0.70, 0.56]) * light_m

    dark_m = (n_dark > 0.72).astype(np.float32)[..., None]
    img = img * (1.0 - dark_m) + np.array([0.20, 0.15, 0.10]) * dark_m

    # Subtle ripstop grid weave
    yy, xx = np.mgrid[0:size, 0:size]
    rip = (((xx % 12) == 0) | ((yy % 12) == 0)).astype(np.float32) * 0.055
    fine = (np.sin(xx * 0.9) * np.sin(yy * 0.9)) * 0.018
    img = np.clip(img - rip[..., None] + fine[..., None], 0.0, 1.0)
    Image.fromarray((img * 255).astype(np.uint8), "RGB").save(TEX / "multicam_albedo.png", optimize=True)

    # 512x512 Coyote Tan MOLLE plate carrier texture
    vs = 512
    vn = _fbm(vs, 4, 10, seed=88)
    vimg = np.clip(np.stack([0.48 + 0.08 * vn, 0.40 + 0.07 * vn, 0.28 + 0.05 * vn], axis=-1), 0.0, 1.0)
    pil_v = Image.fromarray((vimg * 255).astype(np.uint8), "RGB")
    dr = ImageDraw.Draw(pil_v)
    for y in range(28, vs, 56):
        dr.rectangle((0, y, vs, y + 22), fill=(104, 86, 60), outline=(66, 54, 38), width=2)
        for x in range(18, vs, 48):
            dr.line((x, y, x, y + 22), fill=(58, 46, 32), width=3)
    pil_v.save(TEX / "molle_vest_albedo.png", optimize=True)


def _loft_rings(mesh: Mesh, rings: Sequence[Sequence[Vec3]], caps: bool = True, uv_scale: float = 1.6) -> None:
    if len(rings) < 2:
        return
    n_seg = len(rings[0])
    for k in range(len(rings) - 1):
        r0, r1 = rings[k], rings[k + 1]
        for i in range(n_seg):
            j = (i + 1) % n_seg
            u0, u1 = (i / n_seg) * uv_scale, ((i + 1) / n_seg) * uv_scale
            t0, t1 = (k / (len(rings) - 1)) * uv_scale, ((k + 1) / (len(rings) - 1)) * uv_scale
            mesh.quad(r0[i], r0[j], r1[j], r1[i], [(u0, t0), (u1, t0), (u1, t1), (u0, t1)])
    if caps:
        c0 = tuple(sum(p[m] for p in rings[0]) / n_seg for m in range(3))
        c1 = tuple(sum(p[m] for p in rings[-1]) / n_seg for m in range(3))
        for i in range(n_seg):
            j = (i + 1) % n_seg
            mesh.tri(c0, rings[0][j], rings[0][i], [(0.5, 0.5), (0.0, 0.0), (1.0, 0.0)])
            mesh.tri(c1, rings[-1][i], rings[-1][j], [(0.5, 0.5), (0.0, 0.0), (1.0, 0.0)])


def _ellipse_ring(cx: float, cy: float, cz: float, rx: float, ry: float, n: int = 18) -> list[Vec3]:
    return [(cx + rx * math.cos(2 * math.pi * i / n), cy + ry * math.sin(2 * math.pi * i / n), cz) for i in range(n)]


def _organic_limb(mesh: Mesh, stations: Sequence[tuple[Vec3, float, float]], n_seg: int = 14) -> None:
    rings: list[list[Vec3]] = []
    for idx, (pt, rx, ry) in enumerate(stations):
        if idx == 0:
            tan = _norm(_sub(stations[1][0], pt))
        elif idx == len(stations) - 1:
            tan = _norm(_sub(pt, stations[idx - 1][0]))
        else:
            tan = _norm(_sub(stations[idx + 1][0], stations[idx - 1][0]))
        ref = (1.0, 0.0, 0.0) if abs(_dot(tan, (1.0, 0.0, 0.0))) < 0.85 else (0.0, 1.0, 0.0)
        u = _norm(_cross(tan, ref))
        v = _norm(_cross(u, tan))
        ring = []
        for i in range(n_seg):
            a = 2.0 * math.pi * i / n_seg
            off = _add(
                tuple(v[k] * math.cos(a) * rx for k in range(3)),
                tuple(u[k] * math.sin(a) * ry for k in range(3)),
            )
            ring.append(_add(pt, off))
        rings.append(ring)
    _loft_rings(mesh, rings, caps=True)


def build_meshes() -> dict[str, int]:
    MESHES.mkdir(parents=True, exist_ok=True)
    # Pelvis / waist
    bdu = Mesh("soldier_bdu", uv_scale=1.6)
    vest = Mesh("soldier_vest", uv_scale=2.0)
    molle = Mesh("soldier_molle", uv_scale=2.0)
    helmet = Mesh("soldier_helmet", uv_scale=1.4)
    gear = Mesh("soldier_gear", uv_scale=2.2)
    boots = Mesh("soldier_boots", uv_scale=2.0)
    skin = Mesh("soldier_skin", uv_scale=2.4)
    patch = Mesh("soldier_patch", uv_scale=2.0)

    # ===== 1. Athletic human torso (MultiCam combat shirt + collared neck + curved shoulders) =====
    _loft_rings(bdu, [
        _ellipse_ring(0.0, 0.0, 0.84, 0.118, 0.168, 18),
        _ellipse_ring(0.0, 0.0, 0.94, 0.124, 0.178, 18),
        _ellipse_ring(0.0, 0.0, 1.03, 0.122, 0.166, 18),
        _ellipse_ring(0.01, 0.0, 1.15, 0.136, 0.194, 18),
        _ellipse_ring(0.018, 0.0, 1.29, 0.150, 0.222, 18),
        _ellipse_ring(0.012, 0.0, 1.41, 0.134, 0.220, 18),
        _ellipse_ring(0.010, 0.0, 1.465, 0.080, 0.118, 18),
    ], uv_scale=1.5)
    # Smooth curved deltoid shoulder caps bridging torso to upper arms
    for side in (-1.0, 1.0):
        _organic_limb(bdu, [
            ((0.0, side * 0.165, 1.375), 0.078, 0.078),
            ((0.0, side * 0.225, 1.372), 0.082, 0.080),
            ((0.005, side * 0.278, 1.345), 0.074, 0.072),
            ((0.015, side * 0.305, 1.295), 0.068, 0.066),
        ], n_seg=14)

    # ===== 2. Coyote Tan Plate Carrier Vest + 3D MOLLE Webbing + Pouches + Tactical Belt =====
    _loft_rings(vest, [
        _ellipse_ring(0.014, 0.0, 1.06, 0.156, 0.208, 18),
        _ellipse_ring(0.020, 0.0, 1.22, 0.184, 0.238, 18),
        _ellipse_ring(0.020, 0.0, 1.365, 0.170, 0.222, 18),
    ], uv_scale=2.2)
    # Shoulder straps + dark webbing trim
    for side in (-1.0, 1.0):
        vest.beveled_box((0.005, side * 0.125, 1.425), (0.235, 0.068, 0.032), 0.010)
        molle.beveled_box((0.015, side * 0.125, 1.441), (0.185, 0.044, 0.010), 0.004)
    # Front horizontal 3D MOLLE webbing bands across chest plate
    for wz in (1.215, 1.255, 1.295, 1.335):
        molle.beveled_box((0.203, 0.0, wz), (0.014, 0.255, 0.018), 0.004)
    for wy in (-0.11, -0.055, 0.0, 0.055, 0.11):
        molle.beveled_box((0.206, wy, 1.275), (0.012, 0.012, 0.145), 0.003)
    # Front triple magazine-style utility pouches + dark flap straps
    for py in (-0.105, 0.0, 0.105):
        vest.beveled_box((0.210, py, 1.12), (0.058, 0.088, 0.142), 0.012)
        molle.beveled_box((0.236, py, 1.168), (0.014, 0.082, 0.038), 0.004)
        molle.beveled_box((0.238, py, 1.105), (0.010, 0.078, 0.016), 0.003)
    # Admin panel velcro patch frame on upper chest
    vest.beveled_box((0.202, 0.0, 1.308), (0.036, 0.175, 0.086), 0.008)
    molle.beveled_box((0.217, 0.0, 1.308), (0.012, 0.155, 0.068), 0.003)
    # Back hydration pack + MOLLE bands
    vest.beveled_box((-0.198, 0.0, 1.235), (0.084, 0.215, 0.295), 0.020)
    for wz in (1.14, 1.21, 1.28, 1.34):
        molle.beveled_box((-0.240, 0.0, wz), (0.012, 0.175, 0.020), 0.003)
    # Tactical waist belt + buckle + side utility pouches
    _loft_rings(vest, [
        _ellipse_ring(0.0, 0.0, 0.945, 0.148, 0.198, 18),
        _ellipse_ring(0.0, 0.0, 1.005, 0.148, 0.198, 18),
    ])
    molle.beveled_box((0.0, 0.0, 0.975), (0.302, 0.402, 0.022), 0.006)
    gear.beveled_box((0.158, 0.0, 0.975), (0.030, 0.076, 0.052), 0.008)
    for side in (-1.0, 1.0):
        vest.beveled_box((0.0, side * 0.208, 0.945), (0.092, 0.056, 0.112), 0.014)
        molle.beveled_box((0.0, side * 0.236, 0.972), (0.086, 0.010, 0.028), 0.003)
    # Drop-leg tactical utility pouch on right thigh (snug to leg)
    vest.beveled_box((0.01, -0.228, 0.72), (0.110, 0.062, 0.160), 0.014)
    gear.ring((0.015, -0.144, 0.74), 0.106, 0.090, 0.026, segments=14)
    # Crimson IFF identification patches (sleek chest tab + flush shoulder tabs + back)
    patch.beveled_box((0.225, 0.0, 1.308), (0.018, 0.105, 0.052), 0.005)
    for side in (-1.0, 1.0):
        patch.beveled_box((0.005, side * 0.312, 1.325), (0.076, 0.024, 0.064), 0.005)
    patch.beveled_box((-0.246, 0.0, 1.325), (0.014, 0.092, 0.048), 0.004)

    # ===== 3. Baggy MultiCam Tactical Cargo Trousers + Smooth Pelvis + Knee Pads + Boots =====
    _loft_rings(bdu, [
        _ellipse_ring(0.0, 0.0, 0.79, 0.116, 0.172, 18),
        _ellipse_ring(0.0, 0.0, 0.88, 0.128, 0.188, 18),
        _ellipse_ring(0.0, 0.0, 0.96, 0.126, 0.182, 18),
    ], uv_scale=1.5)
    for side in (-1.0, 1.0):
        hip = (0.0, side * 0.108, 0.94)
        knee = (0.035, side * 0.150, 0.52)
        calf = (0.010, side * 0.162, 0.34)
        ankle = (0.0, side * 0.172, 0.18)
        _organic_limb(bdu, [
            (hip, 0.106, 0.108),
            ((0.018, side * 0.138, 0.71), 0.104, 0.102),
            (knee, 0.088, 0.084),
            (calf, 0.090, 0.086),
            (ankle, 0.068, 0.066),
        ], n_seg=14)
        # Side cargo pockets
        bdu.beveled_box((0.01, side * 0.228, 0.67), (0.14, 0.044, 0.17), 0.012)
        # Matte-black tactical knee pad
        gear.beveled_box((0.105, side * 0.150, 0.52), (0.046, 0.102, 0.118), 0.018)
        # Rugged tan combat boot + thick black lug sole (grounded at z = 0.0)
        boots.cylinder((0.0, side * 0.172, 0.135), 0.066, 0.155, segments=14)
        boots.beveled_box((0.068, side * 0.172, 0.062), (0.275, 0.126, 0.096), 0.030)
        gear.beveled_box((0.068, side * 0.172, 0.018), (0.285, 0.132, 0.036), 0.010)

    # ===== 4. Muscular Sleeved Arms, Black Tactical Gloves & Wrist GPS =====
    for side in (-1.0, 1.0):
        sh = (0.0, side * 0.245, 1.38)
        bicep = (0.02, side * 0.315, 1.24)
        elbow = (0.06, side * 0.340, 1.12)
        fore = (0.16, side * 0.255, 1.14)
        wrist = (0.22, side * 0.165, 1.16)
        _organic_limb(bdu, [
            (sh, 0.072, 0.072),
            (bicep, 0.064, 0.062),
            (elbow, 0.056, 0.054),
            (fore, 0.052, 0.050),
        ], n_seg=14)
        # Exposed wrist skin between rolled cuff and glove
        _organic_limb(skin, [(fore, 0.045, 0.044), (wrist, 0.040, 0.038)], n_seg=12)
        # Black tactical gloves (relaxed folded-front stance matching photo!)
        hand = (0.25, side * 0.115 if side > 0 else side * 0.135, 1.165)
        gear.beveled_box(hand, (0.088, 0.076, 0.078), 0.024)
        # Knuckle accents
        skin.box((hand[0] + 0.035, hand[1], hand[2] + 0.012), (0.024, 0.058, 0.026))
    # Wrist tactical GPS device on left forearm (clearly visible in reference photo!)
    gear.beveled_box((0.185, 0.278, 1.165), (0.078, 0.062, 0.048), 0.010)
    patch.box((0.200, 0.296, 1.182), (0.046, 0.022, 0.026))

    # ===== 5. Sculpted Human Head, Neck, FAST Helmet, Sunglasses & Boom Headset =====
    _loft_rings(skin, [
        _ellipse_ring(0.014, 0.0, 1.445, 0.064, 0.068, 16),
        _ellipse_ring(0.020, 0.0, 1.505, 0.054, 0.056, 16),
        _ellipse_ring(0.024, 0.0, 1.545, 0.052, 0.054, 16),
    ])
    _loft_rings(skin, [
        _ellipse_ring(0.048, 0.0, 1.525, 0.044, 0.040, 18),  # chin
        _ellipse_ring(0.040, 0.0, 1.558, 0.076, 0.062, 18),  # jaw
        _ellipse_ring(0.034, 0.0, 1.598, 0.095, 0.078, 18),  # cheeks
        _ellipse_ring(0.028, 0.0, 1.640, 0.104, 0.088, 18),  # face mid
        _ellipse_ring(0.022, 0.0, 1.685, 0.102, 0.088, 18),  # brow
        _ellipse_ring(0.016, 0.0, 1.725, 0.084, 0.072, 18),  # skull top
    ])
    # Nose bridge & lips hint
    _organic_limb(skin, [
        ((0.118, 0.0, 1.655), 0.016, 0.015),
        ((0.142, 0.0, 1.618), 0.020, 0.016),
        ((0.128, 0.0, 1.602), 0.012, 0.018),
    ], n_seg=10)
    skin.box((0.122, 0.0, 1.568), (0.016, 0.044, 0.012))

    # Matte-black wraparound tactical sunglasses
    gear.beveled_box((0.122, 0.0, 1.648), (0.042, 0.142, 0.044), 0.012)
    for side in (-1.0, 1.0):
        gear.capsule_strut((0.118, side * 0.068, 1.652), (0.020, side * 0.092, 1.650), 0.008, segments=6)

    # Tactical FAST high-cut helmet with MultiCam cover feel, NVG mount, side rails
    _loft_rings(helmet, [
        _ellipse_ring(0.010, 0.0, 1.662, 0.124, 0.112, 20),
        _ellipse_ring(0.008, 0.0, 1.705, 0.132, 0.122, 20),
        _ellipse_ring(0.006, 0.0, 1.750, 0.124, 0.114, 20),
        _ellipse_ring(0.004, 0.0, 1.792, 0.096, 0.088, 20),
        _ellipse_ring(0.004, 0.0, 1.816, 0.048, 0.044, 20),
    ], uv_scale=1.2)
    # Front NVG shroud mount + side ARC rails
    gear.beveled_box((0.134, 0.0, 1.720), (0.028, 0.056, 0.062), 0.008)
    for side in (-1.0, 1.0):
        gear.beveled_box((0.028, side * 0.120, 1.682), (0.110, 0.018, 0.026), 0.005)
        # Tactical Comms Headset earcups
        gear.cylinder((0.016, side * 0.106, 1.622), 0.046, 0.042, segments=14, euler=(math.pi / 2, 0.0, 0.0))
        # Chin strap
        vest.capsule_strut((0.026, side * 0.095, 1.62), (0.072, side * 0.040, 1.52), 0.009, segments=6)
    # Boom microphone curling in front of mouth
    gear.capsule_strut((0.020, 0.108, 1.610), (0.132, 0.036, 1.572), 0.007, segments=6)
    gear.beveled_box((0.136, 0.020, 1.572), (0.026, 0.034, 0.022), 0.008)

    # Radio shoulder clip & antenna along left shoulder
    gear.beveled_box((0.10, 0.165, 1.32), (0.040, 0.044, 0.078), 0.008)
    gear.capsule_strut((-0.09, 0.165, 1.34), (-0.09, 0.165, 1.62), 0.006, segments=6)

    parts = [
        ("soldier_bdu", bdu, "SoldierBdu"),
        ("soldier_vest", vest, "SoldierVest"),
        ("soldier_molle", molle, "SoldierMolle"),
        ("soldier_helmet", helmet, "SoldierHelmet"),
        ("soldier_gear", gear, "SoldierGear"),
        ("soldier_boots", boots, "SoldierBoots"),
        ("soldier_skin", skin, "SoldierSkin"),
        ("soldier_patch", patch, "SoldierPatch"),
    ]
    counts: dict[str, int] = {}
    for fname, mesh, matname in parts:
        mesh.export_dae(MESHES / f"{fname}.dae", material_name=matname)
        counts[fname] = len(mesh.faces)
    return counts


def build_sdf() -> Path:
    def vis_pbr(name: str, mesh: str, tex: str, amb: str, diff: str, spec: str, rough: float = 0.86) -> str:
        return f"""      <visual name="{name}">
        <geometry><mesh><uri>meshes/{mesh}.dae</uri></mesh></geometry>
        <material>
          <ambient>{amb}</ambient>
          <diffuse>{diff}</diffuse>
          <specular>{spec}</specular>
          <pbr><metal>
            <albedo_map>../../textures/{tex}</albedo_map>
            <roughness>{rough}</roughness>
            <metalness>0.04</metalness>
          </metal></pbr>
        </material>
        <cast_shadows>true</cast_shadows>
      </visual>"""

    def vis(name: str, mesh: str, amb: str, diff: str, spec: str, emis: str = "0 0 0 1") -> str:
        return f"""      <visual name="{name}">
        <geometry><mesh><uri>meshes/{mesh}.dae</uri></mesh></geometry>
        <material>
          <ambient>{amb}</ambient>
          <diffuse>{diff}</diffuse>
          <specular>{spec}</specular>
          <emissive>{emis}</emissive>
        </material>
        <cast_shadows>true</cast_shadows>
      </visual>"""

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="ArmoredSoldier">
    <static>true</static>
    <link name="body_link">
      <collision name="body_collision">
        <pose>0 0 0.94 0 0 0</pose>
        <geometry><cylinder><radius>0.36</radius><length>1.88</length></cylinder></geometry>
      </collision>
{vis_pbr("bdu", "soldier_bdu", "multicam_albedo.png", "0.52 0.48 0.38 1", "0.86 0.82 0.72 1", "0.10 0.09 0.08 1", 0.92)}
{vis_pbr("helmet", "soldier_helmet", "multicam_albedo.png", "0.48 0.44 0.34 1", "0.80 0.76 0.66 1", "0.22 0.20 0.16 1", 0.72)}
{vis("vest", "soldier_vest", "0.34 0.28 0.19 1", "0.52 0.43 0.30 1", "0.14 0.12 0.09 1")}
{vis("molle", "soldier_molle", "0.20 0.17 0.12 1", "0.31 0.26 0.18 1", "0.10 0.09 0.07 1")}
{vis("gear", "soldier_gear", "0.08 0.08 0.09 1", "0.14 0.14 0.16 1", "0.42 0.42 0.46 1")}
{vis("boots", "soldier_boots", "0.34 0.26 0.17 1", "0.52 0.40 0.27 1", "0.18 0.15 0.12 1")}
{vis("skin", "soldier_skin", "0.56 0.39 0.28 1", "0.84 0.62 0.46 1", "0.20 0.15 0.12 1")}
{vis("patch", "soldier_patch", "0.62 0.10 0.09 1", "0.90 0.17 0.14 1", "0.26 0.12 0.10 1", "0.20 0.04 0.03 1")}
    </link>
  </model>
</sdf>
"""
    (MODEL / "model.sdf").write_text(sdf, encoding="utf-8")
    cfg = """<model>
  <name>ArmoredSoldier</name>
  <version>3.0</version>
  <sdf version="1.11">model.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>Modern unarmed tactical patrol figure with MultiCam BDU, FAST helmet, MOLLE vest, headset, gloves and boots</description>
</model>
"""
    (MODEL / "model.config").write_text(cfg, encoding="utf-8")
    return MODEL / "model.sdf"


def main() -> None:
    make_tactical_textures()
    counts = build_meshes()
    sdf = build_sdf()
    print(f"Tactical Soldier v3 built: {len(counts)} meshes, {sum(counts.values())} triangles")
    for k, v in counts.items():
        print(f"  {k:18s} {v:6d}")
    print("Wrote", sdf)


if __name__ == "__main__":
    main()
