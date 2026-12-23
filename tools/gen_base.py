"""Procedural brutalist military-base environment for the Bones visual showcase.

All surface textures are baked into COLLADA material groups (see mesh_core.py)
so the scene renders reliably on both GPU and software Ogre2 backends.
The original PBR PNG maps remain in assets/textures/ for GPU hosts.
"""

from __future__ import annotations

import math
from pathlib import Path

from PIL import Image

from mesh_core import Mesh, Vec3, rotate, transform

ROOT = Path(__file__).resolve().parent.parent / "assets"
TEX = ROOT / "textures"
MODEL = ROOT / "models" / "BaseEnvironment"
MESHES = MODEL / "meshes"
WORLDS = ROOT / "worlds"

PAD_01 = (0.0, 0.0)
PAD_02 = (14.0, -14.0)
MARKS = [(10.0, 7.0), (-9.0, 10.5), (8.0, -4.0), (-10.0, -8.0)]


def bake(mesh: Mesh, tex: str, prefix: str, levels: int = 8, boost: float = 2.5,
         wrap: bool = True, tint: tuple[float, float, float] = (1.0, 1.0, 1.0),
         rgb: bool = False, uv_scale: float = 1.0) -> Mesh:
    mesh.bake_from_image(Image.open(TEX / tex), prefix, levels=levels, wrap=wrap,
                         boost=boost, tint=tint, rgb=rgb, uv_scale=uv_scale)
    return mesh


def merge(dst: Mesh, src: Mesh, prefix: str) -> None:
    """Append another mesh while keeping baked material names unique."""
    off = len(dst.verts)
    dst.verts.extend(src.verts)
    dst.norms.extend(src.norms)
    dst.uvs.extend(src.uvs)
    dst.faces.extend(tuple(i + off for i in f) for f in src.faces)
    dst.mats.extend(prefix + m for m in src.mats)
    dst.palette.update({prefix + k: v for k, v in src.palette.items()})


def clip_disc(mesh: Mesh, cx: float, cy: float, radius: float) -> None:
    """Keep only faces whose centroid lies within a circle (circular ground decals)."""
    vf, vm = [], []
    for f, m in zip(mesh.faces, mesh.mats):
        x = sum(mesh.verts[i][0] for i in f) / 3 - cx
        y = sum(mesh.verts[i][1] for i in f) / 3 - cy
        if x * x + y * y <= radius * radius:
            vf.append(f)
            vm.append(m)
    mesh.faces, mesh.mats = vf, vm


def slab(name: str, surface: Mesh, center: Vec3, size: Vec3, tex: str,
         prefix: str, nx: int = 6, ny: int = 6, boost: float = 2.4,
         tile: tuple[float, float] | None = None, base: float = -0.12) -> Mesh:
    """Top-textured slab with concrete side walls (for roads / pads / plinths)."""
    cx, cy, cz = center
    sx, sy, sz = size
    top = Mesh(name + "_top", uv_scale=1.0)
    tu = tile if tile else (sx / 4.0, sy / 4.0)
    top.grid_quad([
        (cx - sx / 2, cy - sy / 2, cz), (cx + sx / 2, cy - sy / 2, cz),
        (cx + sx / 2, cy + sy / 2, cz), (cx - sx / 2, cy + sy / 2, cz),
    ], nx, ny, uv_tile=tu)
    bake(top, tex, prefix, levels=9, boost=boost)
    body = Mesh(name + "_body", uv_scale=1.0)
    body.box((cx, cy, (cz + base) / 2), (sx, sy, cz - base))
    bake(body, "brutalist_concrete_albedo.png", prefix + "side", levels=7, boost=1.9)
    out = Mesh(name, uv_scale=1.0)
    merge(out, body, "")
    merge(out, top, "")
    return out


# --------------------------------------------------------------------- Terrain
def build_terrain() -> Mesh:
    m = Mesh("terrain", uv_scale=1.0)
    m.grid_quad([(-110, -110, -0.09), (110, -110, -0.09),
                 (110, 110, -0.09), (-110, 110, -0.09)],
                22, 22, uv_tile=(18.0, 18.0))
    return bake(m, "terrain_gravel_albedo.png", "gravel", levels=8, boost=2.5)


def build_apron() -> Mesh:
    m = Mesh("apron", uv_scale=1.0)
    # Wet concrete apron, slightly raised above surrounding gravel
    m.grid_quad([(-42, -36, 0.0), (42, -36, 0.0),
                 (42, 36, 0.0), (-42, 36, 0.0)],
                42, 36, uv_tile=(10.5, 9.0))
    bake(m, "concrete_wet_albedo.png", "wetc", levels=10, boost=2.8)

    # Expansion-joint seams and drainage channels (dark recessed lines)
    joints = Mesh("joints", uv_scale=1.0)
    for x in range(-36, 40, 8):
        joints.box((x, 0.0, 0.002), (0.035, 68.0, 0.004))
    for y in range(-32, 36, 8):
        joints.box((0.0, y, 0.002), (80.0, 0.035, 0.004))
    joints.set_uniform_material("joint", (0.045, 0.050, 0.055))
    merge(m, joints, "")

    # Asphalt access roads
    roads = Mesh("roads", uv_scale=1.0)
    roads.grid_quad([(-70, -32, 0.008), (70, -32, 0.008),
                     (70, -26, 0.008), (-70, -26, 0.008)],
                    40, 2, uv_tile=(22.0, 1.0))
    roads.grid_quad([(32, -55, 0.008), (38, -55, 0.008),
                     (38, 55, 0.008), (32, 55, 0.008)],
                    2, 34, uv_tile=(1.0, 18.0))
    bake(roads, "asphalt_wet_albedo.png", "asph", levels=9, boost=2.6)
    merge(m, roads, "")

    # Faded road markings and puddle sheen
    lines = Mesh("lines", uv_scale=1.0)
    for x in range(-66, 68, 6):
        lines.box((x, -29.0, 0.011), (2.6, 0.11, 0.003))
    for y in range(-52, 54, 6):
        lines.box((35.0, y, 0.011), (0.11, 2.6, 0.003))
    lines.set_uniform_material("lane", (0.36, 0.36, 0.32))
    merge(m, lines, "")

    puddles = Mesh("puddles", uv_scale=1.0)
    for px, py, r in [(-6.5, 4.0, 2.2), (9.0, 1.5, 1.6), (-19.0, -4.0, 3.0),
                      (4.0, -9.0, 1.8), (22.0, 6.0, 2.4)]:
        puddles.cylinder((px, py, 0.005), r, 0.003, segments=16)
    puddles.set_uniform_material("puddle", (0.075, 0.090, 0.105))
    merge(m, puddles, "")
    return m


# ---------------------------------------------------------------- Landing pads
def build_pad(cx: float, cy: float, idx: int) -> Mesh:
    tex = f"pad_surface_pad-0{idx}.png"
    m = Mesh(f"pad_0{idx}", uv_scale=1.0)
    base = Mesh("base", uv_scale=1.0)
    base.cylinder((cx, cy, 0.045), 5.25, 0.09, segments=32)
    bake(base, "brutalist_concrete_albedo.png", f"pad{idx}rim", levels=7, boost=2.0)
    merge(m, base, "")

    top = Mesh("top", uv_scale=1.0)
    top.grid_quad([(cx - 4.25, cy - 4.25, 0.095), (cx + 4.25, cy - 4.25, 0.095),
                   (cx + 4.25, cy + 4.25, 0.095), (cx - 4.25, cy + 4.25, 0.095)],
                  48, 48, uv_tile=(1.0, 1.0))
    bake(top, tex, f"pad{idx}top", levels=8, boost=2.3, wrap=False, rgb=True)
    merge(m, top, "")

    hazard = Mesh("haz", uv_scale=3.0)
    hazard.ring((cx, cy, 0.096), 5.20, 4.74, 0.012, segments=48)
    bake(hazard, "hazard_stripe_albedo.png", f"pad{idx}haz", levels=5,
         boost=1.8, rgb=True, uv_scale=0.35)
    merge(m, hazard, "")

    # Tie-down bollards and flush perimeter lights
    fittings = Mesh("fittings", uv_scale=4.0)
    for k in range(8):
        a = k * math.pi / 4
        bx, by = cx + 4.95 * math.cos(a), cy + 4.95 * math.sin(a)
        fittings.cylinder((bx, by, 0.16), 0.065, 0.16, segments=10)
        fittings.cylinder((bx, by, 0.245), 0.075, 0.02, segments=10)
    fittings.set_uniform_material("bol", (0.20, 0.22, 0.24))
    merge(m, fittings, "")

    marks = Mesh("lights", uv_scale=1.0)
    for k in range(4):
        a = k * math.pi / 2 + math.pi / 4
        marks.box((cx + 4.5 * math.cos(a), cy + 4.5 * math.sin(a), 0.099),
                  (0.22, 0.07, 0.008), euler=(0, 0, a))
    marks.set_uniform_material("padled", (0.72, 0.78, 0.82))
    merge(m, marks, "")
    return m


# ----------------------------------------------------------------- MARK zones
def build_marks() -> Mesh:
    m = Mesh("mark_zones", uv_scale=1.0)
    for i, (cx, cy) in enumerate(MARKS):
        dec = Mesh("dec", uv_scale=1.0)
        dec.grid_quad([(cx - 1.6, cy - 1.6, 0.012), (cx + 1.6, cy - 1.6, 0.012),
                       (cx + 1.6, cy + 1.6, 0.012), (cx - 1.6, cy + 1.6, 0.012)],
                      28, 28, uv_tile=(1.0, 1.0))
        clip_disc(dec, cx, cy, 1.52)
        bake(dec, "mark_zone_decal.png", f"mark{i}", levels=6,
             boost=2.6, wrap=False, rgb=True)
        merge(m, dec, "")

        beacon = Mesh("beacon", uv_scale=4.0)
        bx, by = cx + 1.72, cy + 1.72
        beacon.cylinder((bx, by, 0.32), 0.055, 0.64, segments=12)
        beacon.cylinder((bx, by, 0.66), 0.08, 0.04, segments=12)
        bake(beacon, "dark_metal_albedo.png", f"bm{i}", levels=6, boost=3.0)
        merge(m, beacon, "")
        led = Mesh("bled", uv_scale=1.0)
        led.cylinder((bx, by, 0.69), 0.05, 0.02, segments=12)
        led.set_uniform_material("beacon_led", (0.78, 0.70, 0.42))
        merge(m, led, "")
    return m


# -------------------------------------------------------------------- Buildings
def build_hangar() -> Mesh:
    """Brutalist concrete maintenance hangar facing the pad (+X)."""
    cx, cy = -24.0, 0.0
    w, d, h = 28.0, 20.0, 10.5  # X depth, Y width, Z height
    x0, x1 = cx - w / 2, cx + w / 2
    y0, y1 = cy - d / 2, cy + d / 2
    m = Mesh("hangar", uv_scale=1.0)

    conc = Mesh("conc", uv_scale=1.0)
    # Rear and side walls
    conc.box((x0 + 0.4, cy, h / 2), (0.8, d, h))
    conc.box((cx, y0 + 0.4, h / 2), (w, 0.8, h))
    conc.box((cx, y1 - 0.4, h / 2), (w, 0.8, h))
    # Front wall around 11 m wide x 7.6 m high bay
    conc.box((x1 - 0.4, cy - 7.75, h / 2), (0.8, 4.5, h))
    conc.box((x1 - 0.4, cy + 7.75, h / 2), (0.8, 4.5, h))
    conc.box((x1 - 0.4, cy, 9.05), (0.8, 11.0, 2.9))
    # Roof slab + parapet
    conc.box((cx, cy, h + 0.3), (w + 0.6, d + 0.6, 0.6))
    conc.box((x1 - 0.2, cy, h + 0.95), (0.5, d + 0.6, 0.7))
    conc.box((cx, y0 + 0.2, h + 0.85), (w, 0.5, 0.5))
    conc.box((cx, y1 - 0.2, h + 0.85), (w, 0.5, 0.5))
    # Exterior vertical buttresses
    for sy in (-1, 1):
        for x in (x0 + 4, x0 + 10, x0 + 16, x1 - 3):
            conc.box((x, cy + sy * (d / 2 + 0.35), h * 0.5), (0.9, 0.7, h))
    # Side service annex
    conc.box((cx + 2.0, y1 + 3.2, 3.0), (12.0, 6.0, 6.0))
    conc.box((cx + 2.0, y1 + 3.2, 6.2), (12.6, 6.6, 0.4))
    bake(conc, "brutalist_concrete_albedo.png", "hangc", levels=9, boost=2.0)
    merge(m, conc, "")

    # Interior dark bay walls / floor / ceiling trusses
    interior = Mesh("interior", uv_scale=1.0)
    interior.box((cx, cy, 0.02), (w - 1.0, 10.8, 0.04))
    interior.box((x0 + 0.9, cy, 3.8), (0.12, 10.8, 7.6))
    for x in (x0 + 4, x0 + 9, x0 + 14, x0 + 19):
        interior.box((x, cy, 7.4), (0.35, 11.0, 0.5))
    interior.set_uniform_material("hangdark", (0.045, 0.050, 0.056))
    merge(m, interior, "")

    # Partially open corrugated roll-up door (top third closed)
    door = Mesh("door", uv_scale=1.0)
    for k in range(9):
        door.box((x1 - 0.55, cy, 7.45 - k * 0.24), (0.08, 10.9, 0.20))
    bake(door, "corrugated_metal_albedo.png", "hangdoor", levels=7, boost=2.6)
    merge(m, door, "")

    # Dark glass windows on annex + front facade
    glass = Mesh("glass", uv_scale=1.0)
    for x in (cx - 2.0, cx + 2.0, cx + 6.0):
        glass.box((x, y1 + 6.22, 3.8), (2.6, 0.06, 1.2))
    glass.box((x1 - 0.02, cy - 7.75, 5.0), (0.06, 2.2, 1.1))
    glass.box((x1 - 0.02, cy + 7.75, 5.0), (0.06, 2.2, 1.1))
    glass.set_uniform_material("hangglass", (0.035, 0.055, 0.070))
    merge(m, glass, "")

    # Hazard threshold strip and roof HVAC / exhaust stacks
    haz = Mesh("haz", uv_scale=2.0)
    haz.box((x1 + 0.25, cy, 0.015), (1.2, 11.0, 0.03))
    bake(haz, "hazard_stripe_albedo.png", "hanghaz", levels=5, boost=1.8, rgb=True)
    merge(m, haz, "")

    metal = Mesh("metal", uv_scale=3.0)
    for sx, sy in [(cx - 6, -5), (cx + 4, 5)]:
        metal.box((sx, sy, h + 1.1), (3.4, 2.4, 1.1))
        metal.cylinder((sx + 1.2, sy, h + 2.1), 0.28, 1.0, segments=14)
    bake(metal, "dark_metal_albedo.png", "hangmtl", levels=7, boost=2.8)
    merge(m, metal, "")
    return m


def build_warehouse(name: str, cx: float, cy: float, sx: float, sy: float,
                    sz: float, yaw: float = 0.0) -> Mesh:
    m = Mesh(name, uv_scale=1.0)
    rot = (0.0, 0.0, yaw)

    def place(local: Vec3) -> Vec3:
        return transform(local, (cx, cy, 0.0), rot)

    corr = Mesh("corr", uv_scale=1.0)
    corr.box(place((0, 0, sz / 2 + 0.4)), (sx, sy, sz - 0.8), euler=rot)
    # Corrugated vertical ribs
    for i in range(-int(sx // 2) + 1, int(sx // 2), 2):
        corr.box(place((i, sy / 2 + 0.05, sz / 2 + 0.4)), (0.12, 0.10, sz - 0.8), euler=rot)
    bake(corr, "corrugated_metal_albedo.png", name + "corr", levels=8, boost=2.5)

    conc = Mesh("conc", uv_scale=1.0)
    conc.box(place((0, 0, 0.25)), (sx + 0.6, sy + 0.6, 0.5), euler=rot)
    conc.box(place((0, 0, sz + 0.25)), (sx + 0.5, sy + 0.5, 0.5), euler=rot)
    for x in (-sx / 2 + 1.0, sx / 2 - 1.0):
        conc.box(place((x, sy / 2 + 0.3, sz / 2)), (0.7, 0.6, sz), euler=rot)
    bake(conc, "brutalist_concrete_albedo.png", name + "conc", levels=7, boost=1.9)

    door = Mesh("door", uv_scale=1.0)
    door.box(place((0, sy / 2 + 0.08, 2.1)), (max(4.0, sx * 0.32), 0.12, 4.2), euler=rot)
    bake(door, "corrugated_metal_albedo.png", name + "door", levels=6, boost=1.8)

    grit = Mesh("grit", uv_scale=2.0)
    for i in range(3):
        grit.box(place((-sx / 4 + i * sx / 4, sy / 2 + 0.10, sz - 1.2)),
                 (1.4, 0.10, 0.55), euler=rot)
    grit.set_uniform_material(name + "win", (0.04, 0.055, 0.065))

    merge(m, conc, "")
    merge(m, corr, "")
    merge(m, door, "")
    merge(m, grit, "")
    return m


def build_tower() -> Mesh:
    cx, cy = -17.0, 19.0
    m = Mesh("control_tower", uv_scale=1.0)
    conc = Mesh("conc", uv_scale=1.0)
    conc.beveled_box((cx, cy, 5.5), (5.4, 5.4, 11.0), 0.25)
    conc.box((cx, cy, 11.25), (7.6, 7.6, 0.5))
    conc.box((cx, cy, 14.6), (7.2, 7.2, 0.45))
    for sx in (-3.4, 3.4):
        for sy in (-3.4, 3.4):
            conc.cylinder((cx + sx, cy + sy, 13.0), 0.16, 3.0, segments=10)
    bake(conc, "brutalist_concrete_albedo.png", "twrc", levels=8, boost=2.0)
    merge(m, conc, "")

    glass = Mesh("glass", uv_scale=1.0)
    glass.box((cx, cy, 12.95), (6.8, 6.8, 2.9))
    glass.set_uniform_material("twrglass", (0.035, 0.060, 0.080))
    merge(m, glass, "")

    metal = Mesh("metal", uv_scale=3.0)
    metal.cylinder((cx, cy, 17.0), 0.07, 4.5, segments=10)
    metal.cylinder((cx, cy, 19.1), 0.45, 0.08, segments=16)
    metal.box((cx - 1.2, cy, 15.0), (1.8, 0.35, 0.4))
    bake(metal, "dark_metal_albedo.png", "twrm", levels=6, boost=3.0)
    merge(m, metal, "")

    led = Mesh("led", uv_scale=1.0)
    led.cylinder((cx, cy, 19.25), 0.07, 0.14, segments=10)
    led.set_uniform_material("twrled", (0.80, 0.10, 0.08))
    merge(m, led, "")
    return m


# ------------------------------------------------------- Perimeter & industrial
def build_perimeter() -> Mesh:
    m = Mesh("perimeter", uv_scale=1.0)
    conc = Mesh("conc", uv_scale=1.0)
    # Jersey blast barriers along the western and northern perimeter
    for y in range(-36, 37, 4):
        conc.beveled_box((-45.0, y, 1.3), (1.1, 3.8, 2.6), 0.16)
    for x in range(-44, 45, 4):
        conc.beveled_box((x, 40.0, 1.3), (3.8, 1.1, 2.6), 0.16)
    bake(conc, "brutalist_concrete_albedo.png", "perc", levels=7, boost=1.9)
    merge(m, conc, "")

    fence = Mesh("fence", uv_scale=4.0)
    # Perimeter fence posts + rails (south and east)
    for x in range(-45, 46, 5):
        fence.cylinder((x, -40.0, 1.4), 0.055, 2.8, segments=8)
    for y in range(-40, 41, 5):
        fence.cylinder((45.0, y, 1.4), 0.055, 2.8, segments=8)
    for z in (0.7, 1.4, 2.1, 2.7):
        fence.box((0.0, -40.0, z), (90.0, 0.04, 0.045))
        fence.box((45.0, 0.0, z), (0.04, 80.0, 0.045))
    # Vertical mesh pickets (sparse for software rendering)
    for x in range(-44, 45, 2):
        fence.box((x, -40.0, 1.35), (0.025, 0.025, 2.7))
    for y in range(-39, 40, 2):
        fence.box((45.0, y, 1.35), (0.025, 0.025, 2.7))
    bake(fence, "dark_metal_albedo.png", "perf", levels=6, boost=2.6)
    merge(m, fence, "")
    return m


def build_lights() -> Mesh:
    m = Mesh("light_poles", uv_scale=3.0)
    positions = [(-7.0, 12.0), (8.0, 12.0), (18.0, -6.0), (-16.0, -12.0),
                 (25.0, 9.0), (-30.0, -16.0), (24.0, -24.0)]
    poles = Mesh("poles", uv_scale=3.0)
    heads = Mesh("heads", uv_scale=1.0)
    for i, (x, y) in enumerate(positions):
        yaw = math.atan2(-y, -x)
        poles.cylinder((x, y, 4.5), 0.09, 9.0, segments=10)
        poles.cylinder((x, y, 0.22), 0.22, 0.44, segments=10)
        arm_end = (x + 1.3 * math.cos(yaw), y + 1.3 * math.sin(yaw), 9.0)
        poles.capsule_strut((x, y, 8.9), arm_end, 0.055, segments=8)
        heads.beveled_box((arm_end[0], arm_end[1], 8.92), (0.65, 0.35, 0.16), 0.03,
                          euler=(0, 0, yaw))
        heads.box((arm_end[0], arm_end[1], 8.83), (0.52, 0.24, 0.03), euler=(0, 0, yaw))
    bake(poles, "dark_metal_albedo.png", "pole", levels=6, boost=3.0)
    heads.set_uniform_material("cold_lamp", (0.88, 0.93, 1.00))
    merge(m, poles, "")
    merge(m, heads, "")
    return m


def build_vegetation() -> Mesh:
    """Sparse cold-climate scrub in planters and bare trees at the outer edge."""
    m = Mesh("vegetation", uv_scale=1.0)
    conc = Mesh("planters", uv_scale=1.0)
    for x, y in [(-12.0, 15.0), (22.0, 14.0), (-28.0, -14.0)]:
        conc.box((x, y, 0.28), (3.2, 3.2, 0.56))
    bake(conc, "brutalist_concrete_albedo.png", "vegc", levels=6, boost=1.8)
    merge(m, conc, "")

    scrub = Mesh("scrub", uv_scale=4.0)
    import random
    rng = random.Random(17)
    for cx, cy in [(-12.0, 15.0), (22.0, 14.0), (-28.0, -14.0)]:
        for _ in range(9):
            ox, oy = rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2)
            h = rng.uniform(0.35, 0.85)
            scrub.cylinder((cx + ox, cy + oy, 0.56 + h / 2), 0.06, h,
                           segments=6, radius_top=0.01)
    for tx, ty in [(-38.0, 26.0), (-36.0, -28.0), (39.0, 27.0), (12.0, 35.0)]:
        scrub.cylinder((tx, ty, 1.6), 0.14, 3.2, segments=8, radius_top=0.07)
        for k in range(5):
            a = k * 2 * math.pi / 5 + 0.3
            scrub.capsule_strut((tx, ty, 2.4),
                                (tx + 0.95 * math.cos(a), ty + 0.95 * math.sin(a), 3.5),
                                0.035, segments=6)
    scrub.set_uniform_material("dry_scrub", (0.085, 0.100, 0.075))
    merge(m, scrub, "")
    return m


def build_props() -> Mesh:
    m = Mesh("industrial_props", uv_scale=1.0)
    # Shipping containers
    cont = Mesh("cont", uv_scale=1.0)
    for cx, cy, yaw in [(-26.0, -20.0, 0.0), (-26.0, -16.4, 0.0), (23.0, 20.0, 0.3)]:
        cont.box((cx, cy, 1.3), (6.0, 2.5, 2.6), euler=(0, 0, yaw))
    bake(cont, "corrugated_metal_albedo.png", "cont", levels=8, boost=2.2)

    barrels = Mesh("barrels", uv_scale=4.0)
    for bx, by in [(-10.0, -14.0), (-10.7, -14.3), (-10.3, -15.0), (19.0, 3.0)]:
        barrels.cylinder((bx, by, 0.47), 0.29, 0.94, segments=14)
    bake(barrels, "dark_metal_albedo.png", "barl", levels=6, boost=2.7)

    crates = Mesh("crates", uv_scale=2.0)
    for cx, cy, h in [(-32.0, 8.0, 1.0), (-32.0, 9.6, 1.0), (-33.0, 8.8, 2.0)]:
        crates.box((cx, cy, h / 2), (1.4, 1.4, h))
    bake(crates, "brutalist_concrete_albedo.png", "crat", levels=6, boost=1.7)

    barriers = Mesh("barriers", uv_scale=1.0)
    for bx, by, yaw in [(-8.0, -18.0, 0.0), (-5.5, -18.0, 0.0),
                        (11.0, 13.0, math.pi / 2), (11.0, 16.0, math.pi / 2)]:
        barriers.beveled_box((bx, by, 0.5), (0.7, 2.2, 1.0), 0.10, euler=(0, 0, yaw))
    bake(barriers, "brutalist_concrete_albedo.png", "barr", levels=7, boost=2.0)

    merge(m, cont, "")
    merge(m, barrels, "")
    merge(m, crates, "")
    merge(m, barriers, "")
    return m


def build_environment() -> dict[str, int]:
    groups = {
        "terrain": build_terrain(),
        "apron": build_apron(),
        "pad_01": build_pad(*PAD_01, 1),
        "pad_02": build_pad(*PAD_02, 2),
        "mark_zones": build_marks(),
        "hangar": build_hangar(),
        "warehouse_a": build_warehouse("wh_a", 15.0, 25.0, 20.0, 13.0, 7.0, 0.0),
        "warehouse_b": build_warehouse("wh_b", -16.0, -25.0, 17.0, 11.0, 6.2, 0.04),
        "control_tower": build_tower(),
        "perimeter": build_perimeter(),
        "light_poles": build_lights(),
        "vegetation": build_vegetation(),
        "industrial_props": build_props(),
    }
    MESHES.mkdir(parents=True, exist_ok=True)
    counts: dict[str, int] = {}
    for name, mesh in groups.items():
        mesh.export_dae(MESHES / f"{name}.dae", material_name="EnvPBR")
        counts[name] = len(mesh.faces)
    return counts


def _box_col(name: str, pose: str, size: str) -> str:
    return f"""    <collision name="{name}">
      <pose>{pose}</pose>
      <geometry><box><size>{size}</size></box></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>"""


def _cyl_col(name: str, pose: str, radius: float, length: float) -> str:
    return f"""    <collision name="{name}">
      <pose>{pose}</pose>
      <geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>
      <surface><friction><ode><mu>1.1</mu><mu2>1.1</mu2></ode></friction></surface>
    </collision>"""


def build_env_sdf() -> Path:
    names = ["terrain", "apron", "pad_01", "pad_02", "mark_zones", "hangar",
             "warehouse_a", "warehouse_b", "control_tower", "perimeter",
             "light_poles", "vegetation", "industrial_props"]
    visuals = "\n".join(
        f"""    <visual name="{n}">
      <geometry><mesh><uri>meshes/{n}.dae</uri></mesh></geometry>
      <cast_shadows>{'false' if n in ('terrain', 'mark_zones') else 'true'}</cast_shadows>
    </visual>"""
        for n in names
    )
    collisions = "\n".join([
        # Ground plane + apron + raised landing pads
        """    <collision name="ground_plane">
      <pose>0 0 0 0 0 0</pose>
      <geometry><plane><normal>0 0 1</normal><size>240 240</size></plane></geometry>
      <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
    </collision>""",
        _cyl_col("pad_01_col", f"{PAD_01[0]} {PAD_01[1]} 0.0475 0 0 0", 5.25, 0.095),
        _cyl_col("pad_02_col", f"{PAD_02[0]} {PAD_02[1]} 0.0475 0 0 0", 5.25, 0.095),
        # Hangar outer walls & roof (open bay on +X face)
        _box_col("hangar_rear", "-37.6 0 5.25 0 0 0", "0.8 20.0 10.5"),
        _box_col("hangar_south", "-24.0 -9.6 5.25 0 0 0", "28.0 0.8 10.5"),
        _box_col("hangar_north", "-24.0 9.6 5.25 0 0 0", "28.0 0.8 10.5"),
        _box_col("hangar_roof", "-24.0 0 10.8 0 0 0", "28.6 20.6 0.6"),
        _box_col("hangar_front_s", "-10.4 -7.75 5.25 0 0 0", "0.8 4.5 10.5"),
        _box_col("hangar_front_n", "-10.4 7.75 5.25 0 0 0", "0.8 4.5 10.5"),
        _box_col("hangar_front_top", "-10.4 0 9.05 0 0 0", "0.8 11.0 2.9"),
        _box_col("hangar_annex", "-22.0 13.2 3.0 0 0 0", "12.0 6.0 6.0"),
        # Warehouses
        _box_col("warehouse_a_col", "15.0 25.0 3.5 0 0 0", "20.0 13.0 7.0"),
        _box_col("warehouse_b_col", "-16.0 -25.0 3.1 0 0 0.04", "17.0 11.0 6.2"),
        # Control tower
        _box_col("tower_shaft", "-17.0 19.0 5.5 0 0 0", "5.4 5.4 11.0"),
        _box_col("tower_cab", "-17.0 19.0 12.95 0 0 0", "7.6 7.6 3.8"),
        # Perimeter walls
        _box_col("perim_west", "-45.0 0 1.3 0 0 0", "1.1 76.0 2.6"),
        _box_col("perim_north", "0 40.0 1.3 0 0 0", "90.0 1.1 2.6"),
        # Major shipping containers
        _box_col("container_1", "-26.0 -20.0 1.3 0 0 0", "6.0 2.5 2.6"),
        _box_col("container_2", "-26.0 -16.4 1.3 0 0 0", "6.0 2.5 2.6"),
        _box_col("container_3", "23.0 20.0 1.3 0 0 0.3", "6.0 2.5 2.6"),
    ])
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="BaseEnvironment">
    <static>true</static>
    <link name="env_link">
{collisions}
{visuals}
    </link>
  </model>
</sdf>
"""
    cfg = """<model>
  <name>BaseEnvironment</name>
  <version>1.1</version>
  <sdf version="1.11">env.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>Brutalist overcast military base with collision geometry</description>
</model>
"""
    (MODEL / "env.sdf").write_text(sdf, encoding="utf-8")
    (MODEL / "model.config").write_text(cfg, encoding="utf-8")
    return MODEL / "env.sdf"


def camera(name: str, pose: str, fov: float = 1.05, w: int = 640, h: int = 360,
           yaw: float = 0.0, pitch: float = 0.0, rate: int = 5) -> str:
    return f"""  <model name="{name}">
    <static>true</static>
    <pose>{pose}</pose>
    <link name="link">
      <sensor name="camera" type="camera">
        <pose>0 0 0 0 {pitch} {yaw}</pose>
        <camera>
          <horizontal_fov>{fov}</horizontal_fov>
          <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>260</far></clip>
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
        # Overview: elevated 3/4 shot of PAD-01, Bones, hangar and tower
        camera("cam_overview", "14 -16 8.5 0 0 0", fov=1.15,
               yaw=2.29, pitch=0.38, rate=8),
        # Pad close-up: front-quarter inspection of Bones on PAD-01
        camera("cam_pad_closeup", "3.1 -3.2 2.0 0 0 0", fov=1.05,
               yaw=2.34, pitch=0.30, rate=6),
        # Hangar & perimeter establishing shot
        camera("cam_hangar", "4 -12 4.5 0 0 0", fov=1.1,
               yaw=2.73, pitch=0.015, rate=4),
        # Second landing pad and warehouses
        camera("cam_pad2", "22 -25 5.0 0 0 0", fov=1.1,
               yaw=2.20, pitch=0.32, rate=4),
    ])
    world = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="bones_base">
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

    <scene>
      <ambient>0.42 0.46 0.52 1</ambient>
      <background>0.49 0.53 0.58 1</background>
      <sky>
        <time>10.5</time><sunrise>6.0</sunrise><sunset>19.0</sunset>
        <clouds>
          <speed>0.35</speed><direction>1.2</direction>
          <humidity>0.95</humidity><mean_size>0.88</mean_size>
          <ambient>0.54 0.58 0.63 1</ambient>
        </clouds>
      </sky>
      <fog>
        <color>0.49 0.53 0.58 1</color>
        <type>linear</type><start>16</start><end>115</end>
      </fog>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="overcast_sun">
      <cast_shadows>true</cast_shadows>
      <diffuse>0.46 0.50 0.57 1</diffuse>
      <specular>0.10 0.12 0.15 1</specular>
      <direction>-0.32 0.42 -0.85</direction>
    </light>
    <light type="point" name="pad_light_n">
      <pose>-7.0 12.0 8.8 0 0 0</pose>
      <diffuse>0.78 0.85 0.95 1</diffuse><specular>0.2 0.25 0.3 1</specular>
      <attenuation><range>24</range><constant>1.0</constant><linear>0.15</linear><quadratic>0.02</quadratic></attenuation>
      <intensity>2.4</intensity><cast_shadows>false</cast_shadows>
    </light>
    <light type="point" name="pad_light_s">
      <pose>18.0 -6.0 8.8 0 0 0</pose>
      <diffuse>0.78 0.85 0.95 1</diffuse><specular>0.2 0.25 0.3 1</specular>
      <attenuation><range>24</range><constant>1.0</constant><linear>0.15</linear><quadratic>0.02</quadratic></attenuation>
      <intensity>2.4</intensity><cast_shadows>false</cast_shadows>
    </light>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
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
    <!-- Bones spawns resting cleanly on PAD-01 (pad top 0.095 + foot offset 0.265 = 0.360) -->
    <include><uri>model://Bones</uri><pose>0 0 0.360 0 0 0.40</pose></include>

{cams}
  </world>
</sdf>
"""
    out = WORLDS / "bones_base.sdf"
    out.write_text(world, encoding="utf-8")
    return out


def main() -> None:
    import os
    if os.environ.get("BONES_SDF_ONLY") != "1":
        counts = build_environment()
        print(f"Base environment: {len(counts)} meshes, {sum(counts.values())} triangles")
        for k, v in counts.items():
            print(f"  {k:20s} {v:6d}")
    build_env_sdf()
    world = build_world()
    print("World:", world)


if __name__ == "__main__":
    main()
