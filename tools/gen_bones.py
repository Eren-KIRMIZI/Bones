"""Procedural high-detail industrial UAV 'BONES' geometry + SDF assembly.

Design brief: matte anthracite shell, carbon-fibre arms, four protected motor
pods, front dark-glass optical eye, underside gimbal camera, restrained LEDs,
ventilation louvres, service panels, exposed fasteners, BONES deck stencil.
Real-world manufacturable industrial UAV aesthetic (no toy/sci-fi shapes).
"""

from __future__ import annotations

import math
import os
from pathlib import Path

from PIL import Image

from mesh_core import Mesh, Vec3, rotate, transform, _add, _sub, _norm, _cross, _dot

# Motor centres (X-configuration), metres.
MOTORS: list[tuple[float, float]] = [
    (0.48, 0.44),   # front-left
    (0.48, -0.44),  # front-right
    (-0.48, 0.44),  # rear-left
    (-0.48, -0.44), # rear-right
]


def tapered_beam(
    mesh: Mesh,
    p0: Vec3,
    p1: Vec3,
    w0: float,
    w1: float,
    h0: float,
    h1: float,
    chamfer: float = 0.005,
) -> None:
    """Chamfered tapered box beam aligned from p0 to p1 (local X axis)."""
    d = _sub(p1, p0)
    length = math.sqrt(_dot(d, d))
    yaw = math.atan2(d[1], d[0])
    pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    euler = (0.0, pitch, yaw)

    def oct(w: float, h: float, c: float) -> list[tuple[float, float, float]]:
        hw, hh = w / 2, h / 2
        return [
            (-hw + c, -hh, 0), (hw - c, -hh, 0), (hw, -hh + c, 0), (hw, hh - c, 0),
            (hw - c, hh, 0), (-hw + c, hh, 0), (-hw, hh - c, 0), (-hw, -hh + c, 0),
        ]

    # Cross-section in local YZ (profile passed as (y, z)) -> use extrude-like construction
    def sec(x: float, w: float, h: float) -> list[Vec3]:
        hw, hh, c = w / 2, h / 2, min(chamfer, w * 0.25, h * 0.25)
        pts = [
            (x, -hw + c, -hh), (x, hw - c, -hh), (x, hw, -hh + c), (x, hw, hh - c),
            (x, hw - c, hh), (x, -hw + c, hh), (x, -hw, hh - c), (x, -hw, -hh + c),
        ]
        return [transform(p, p0, euler) for p in pts]

    a = sec(0.0, w0, h0)
    b = sec(length, w1, h1)
    for i in range(8):
        j = (i + 1) % 8
        mesh.quad(a[i], a[j], b[j], b[i])
    mid = transform((length / 2, 0, 0), p0, euler)
    mesh._convex_poly(b, mid)
    mesh._convex_poly(list(reversed(a)), mid)


def textured_quad(mesh: Mesh, corners: list[Vec3]) -> None:
    mesh.quad(corners[0], corners[1], corners[2], corners[3],
              [(0.0, 1.0), (1.0, 1.0), (1.0, 0.0), (0.0, 0.0)])


def subdivided_quad(mesh: Mesh, corners: list[Vec3], nx: int = 64, ny: int = 32) -> None:
    """Grid tessellation of a planar quad with continuous [0,1] UVs (for baked decals)."""
    p00, p10, p11, p01 = corners

    def lerp(a: Vec3, b: Vec3, t: float) -> Vec3:
        return tuple(a[k] * (1 - t) + b[k] * t for k in range(3))

    def point(u: float, v: float) -> Vec3:
        return lerp(lerp(p00, p10, u), lerp(p01, p11, u), v)

    for j in range(ny):
        v0, v1 = j / ny, (j + 1) / ny
        for i in range(nx):
            u0, u1 = i / nx, (i + 1) / nx
            mesh.quad(
                point(u0, v0), point(u1, v0), point(u1, v1), point(u0, v1),
                [(u0, 1.0 - v0), (u1, 1.0 - v0), (u1, 1.0 - v1), (u0, 1.0 - v1)],
            )


def bake_materials(groups: dict[str, Mesh], tex_dir: Path) -> None:
    """Bake procedural PBR albedo variation into COLLADA material groups."""
    def img(name: str):
        return Image.open(tex_dir / name)

    groups["bones_shell"].subdivide(0.075, max_depth=3)
    groups["bones_shell"].bake_from_image(img("antrasite_albedo.png"), "anth",
                                          levels=10, boost=1.6, floor=0.02)
    groups["bones_carbon"].subdivide(0.11, max_depth=2)
    groups["bones_carbon"].bake_from_image(img("carbon_fiber_albedo.png"), "cfib",
                                           levels=8, boost=1.2, floor=0.015)
    groups["bones_metal"].bake_from_image(img("dark_metal_albedo.png"), "mtl",
                                          levels=8, boost=1.9, floor=0.03)
    groups["bones_black"].bake_from_image(img("matte_black_albedo.png"), "blk",
                                          levels=6, boost=1.4, floor=0.015)
    groups["bones_glass"].set_uniform_material("glass", (0.02, 0.035, 0.05))
    groups["bones_decal"].bake_from_image(img("bones_decal.png"), "stencil",
                                          levels=6, wrap=False, boost=1.5, rgb=True)
    groups["bones_led_white"].set_uniform_material("led_w", (0.78, 0.86, 0.94))
    groups["bones_led_red"].set_uniform_material("led_r", (0.85, 0.12, 0.08))
    for i in range(4):
        groups[f"bones_rotor_{i}"].bake_from_image(img("matte_black_albedo.png"),
                                                   f"prop{i}", levels=6, boost=1.8, floor=0.015)


def build_meshes(mesh_dir: Path) -> dict[str, int]:
    shell = Mesh("bones_shell", uv_scale=3.0)
    carbon = Mesh("bones_carbon", uv_scale=6.0)
    metal = Mesh("bones_metal", uv_scale=8.0)
    black = Mesh("bones_black", uv_scale=4.0)
    glass = Mesh("bones_glass", uv_scale=4.0)
    decal = Mesh("bones_decal", uv_scale=1.0)
    led_w = Mesh("bones_led_white", uv_scale=1.0)
    led_r = Mesh("bones_led_red", uv_scale=1.0)
    props = [Mesh(f"bones_rotor_{i}", uv_scale=5.0) for i in range(4)]

    # ------------------------------------------------------------------ Fuselage
    hull_profile = [
        (-0.300, -0.135), (-0.245, -0.190), (0.110, -0.190), (0.275, -0.130),
        (0.340, -0.068), (0.340, 0.068), (0.275, 0.130), (0.110, 0.190),
        (-0.245, 0.190), (-0.300, 0.135),
    ]
    shell.extrude(hull_profile, -0.055, 0.080, top_inset=0.042, bottom_inset=0.028)
    # Upper avionics cowl / spine
    shell.beveled_box((-0.015, 0.0, 0.093), (0.380, 0.205, 0.032), 0.011)
    # Sloped nose brow above optical eye
    shell.beveled_box((0.270, 0.0, 0.052), (0.115, 0.155, 0.028), 0.009,
                      euler=(0.0, math.radians(11), 0.0))
    # Rear equipment hump
    shell.beveled_box((-0.245, 0.0, 0.072), (0.075, 0.175, 0.026), 0.008)
    # Side cheek fairings (stealth faceted plates)
    for sy in (-1, 1):
        shell.beveled_box((0.045, sy * 0.183, 0.015), (0.255, 0.024, 0.072), 0.006,
                          euler=(0.0, 0.0, sy * math.radians(4)))
        # Ventilation backing recess + 6 angled louvre slats
        black.box((-0.065, sy * 0.194, 0.045), (0.125, 0.006, 0.052))
        for k in range(6):
            x = -0.116 + k * 0.020
            metal.box((x, sy * 0.198, 0.045), (0.008, 0.010, 0.050),
                      euler=(math.radians(22), 0.0, 0.0))
        # Service panel seam line and bolts
        metal.box((0.105, sy * 0.196, -0.020), (0.065, 0.003, 0.003))
        for bx in (0.080, 0.130):
            metal.hex_bolt((bx, sy * 0.196, -0.038), radius=0.004, height=0.003,
                           euler=(math.pi / 2, 0, 0))

    # Underbody battery bay + latches
    shell.beveled_box((-0.025, 0.0, -0.070), (0.310, 0.220, 0.044), 0.008)
    black.box((-0.025, 0.0, -0.093), (0.245, 0.170, 0.004))  # panel gap / gasket
    shell.beveled_box((-0.025, 0.0, -0.097), (0.235, 0.160, 0.008), 0.003)
    for bx in (-0.125, 0.075):
        for by in (-0.072, 0.072):
            metal.hex_bolt((bx, by, -0.102), radius=0.005, height=0.004,
                           euler=(math.pi, 0, 0))
    for by in (-0.105, 0.105):
        metal.beveled_box((-0.025, by, -0.076), (0.045, 0.012, 0.026), 0.003)

    # Top maintenance panel + BONES stencil plate
    decal_z = 0.110
    subdivided_quad(decal, [
        (-0.145, -0.072, decal_z), (0.125, -0.072, decal_z),
        (0.125, 0.072, decal_z), (-0.145, 0.072, decal_z),
    ], nx=64, ny=32)
    for bx in (-0.165, 0.145):
        for by in (-0.095, 0.095):
            metal.hex_bolt((bx, by, 0.109), radius=0.0045, height=0.003)
    # Rear cooling grille on top
    black.box((-0.245, 0.0, 0.086), (0.048, 0.130, 0.004))
    for k in range(5):
        metal.box((-0.263 + k * 0.009, 0.0, 0.089), (0.004, 0.122, 0.003))

    # -------------------------------------------------------- Front optical "eye"
    # Central dark-glass sensor module with machined bezel
    metal.ring((0.338, 0.0, 0.005), 0.048, 0.036, 0.022, segments=28,
               euler=(0.0, math.pi / 2, 0.0))
    metal.cylinder((0.326, 0.0, 0.005), 0.036, 0.018, segments=28,
                   euler=(0.0, math.pi / 2, 0.0))
    glass.cylinder((0.347, 0.0, 0.005), 0.034, 0.006, segments=28,
                   euler=(0.0, math.pi / 2, 0.0))
    metal.ring((0.351, 0.0, 0.005), 0.037, 0.032, 0.003, segments=28,
               euler=(0.0, math.pi / 2, 0.0))
    # Two smaller forward optical / rangefinder sensors
    for sy in (-1, 1):
        metal.ring((0.298, sy * 0.095, 0.040), 0.018, 0.012, 0.012, segments=20,
                   euler=(0.0, math.pi / 2, 0.0))
        glass.cylinder((0.305, sy * 0.095, 0.040), 0.011, 0.004, segments=20,
                       euler=(0.0, math.pi / 2, 0.0))
    # Subtle white forward status LED slit
    led_w.box((0.343, 0.0, -0.040), (0.004, 0.046, 0.005))
    led_r.box((-0.302, 0.0, 0.042), (0.004, 0.038, 0.005))

    # ------------------------------------------------------- Underside 2-axis gimbal
    # Vibration-isolated mount plate
    metal.beveled_box((0.175, 0.0, -0.084), (0.105, 0.105, 0.014), 0.004)
    for bx in (0.135, 0.215):
        for by in (-0.038, 0.038):
            black.cylinder((bx, by, -0.094), 0.007, 0.008, segments=12)
    # Yoke arms
    for sy in (-1, 1):
        metal.beveled_box((0.180, sy * 0.056, -0.130), (0.016, 0.010, 0.078), 0.003)
        metal.hex_bolt((0.180, sy * 0.062, -0.162), radius=0.008, height=0.006,
                       euler=(math.pi / 2, 0, 0))
    # Camera body
    black.beveled_box((0.180, 0.0, -0.165), (0.082, 0.090, 0.062), 0.008)
    shell.beveled_box((0.180, 0.0, -0.137), (0.076, 0.084, 0.010), 0.003)
    # Lens barrel pointing forward + dark glass
    metal.ring((0.224, 0.0, -0.165), 0.027, 0.019, 0.016, segments=24,
               euler=(0.0, math.pi / 2, 0.0))
    metal.ring((0.233, 0.0, -0.165), 0.024, 0.018, 0.004, segments=24,
               euler=(0.0, math.pi / 2, 0.0))
    glass.cylinder((0.234, 0.0, -0.165), 0.018, 0.003, segments=24,
                   euler=(0.0, math.pi / 2, 0.0))
    led_w.box((0.221, 0.030, -0.165), (0.003, 0.006, 0.006))

    # ---------------------------------------------------------------- Arms & motors
    for idx, (mx, my) in enumerate(MOTORS):
        sx = 1 if mx > 0 else -1
        sy = 1 if my > 0 else -1
        root = (sx * 0.135, sy * 0.105, 0.008)
        tip = (mx, my, 0.038)
        yaw = math.atan2(tip[1] - root[1], tip[0] - root[0])
        length = math.hypot(tip[0] - root[0], tip[1] - root[1])

        # Carbon-fibre tapered arm beam
        tapered_beam(carbon, root, tip, 0.068, 0.050, 0.040, 0.030, chamfer=0.007)
        # Exposed root clamp collar + bolts
        clamp_p = transform((0.030, 0, 0), root, (0, 0, yaw))
        metal.beveled_box(clamp_p, (0.058, 0.080, 0.052), 0.005, euler=(0, 0, yaw))
        for yy in (-0.030, 0.030):
            for zz in (-0.015, 0.015):
                p = transform((0.030, yy, zz), root, (0, 0, yaw))
                metal.hex_bolt(transform((0.032, 0, 0), p, (0, 0, yaw)),
                               radius=0.004, height=0.003, euler=(0, math.pi / 2, yaw))
        # Cable conduit along arm + two retaining bands
        cable_p0 = transform((0.06, 0.0, -0.024), root, (0, 0, yaw))
        cable_p1 = transform((length - 0.055, 0.0, -0.019), root, (0, 0, yaw))
        black.capsule_strut(cable_p0, cable_p1, 0.0045, segments=8)
        for t in (0.35, 0.70):
            bp = transform((length * t, 0, -0.004), root, (0, 0, yaw))
            metal.beveled_box(bp, (0.010, 0.062, 0.038), 0.002, euler=(0, 0, yaw))

        # Motor mount plate (at tip, local z)
        metal.cylinder((mx, my, 0.032), 0.060, 0.010, segments=24)
        # Stator housing + cooling fins
        metal.cylinder((mx, my, 0.060), 0.045, 0.048, segments=24)
        for k in range(6):
            metal.ring((mx, my, 0.041 + k * 0.007), 0.049, 0.0445, 0.0025, segments=24)
        metal.cylinder((mx, my, 0.087), 0.040, 0.008, segments=24, radius_top=0.034)
        # Protective guard ring around motor bay with 4 struts
        metal.ring((mx, my, 0.066), 0.078, 0.068, 0.026, segments=32)
        for k in range(4):
            a = k * math.pi / 2 + math.pi / 4
            s0 = (mx + 0.044 * math.cos(a), my + 0.044 * math.sin(a), 0.062)
            s1 = (mx + 0.070 * math.cos(a), my + 0.070 * math.sin(a), 0.066)
            metal.capsule_strut(s0, s1, 0.004, segments=8)
        # Mounting bolts on flange
        for k in range(4):
            a = k * math.pi / 2
            metal.hex_bolt((mx + 0.053 * math.cos(a), my + 0.053 * math.sin(a), 0.039),
                           radius=0.004, height=0.004)
        # Arm-tip subdued nav LED
        if sx > 0:
            led_w.box((mx + sx * 0.072, my, 0.066), (0.004, 0.010, 0.007))
        else:
            led_r.box((mx + sx * 0.072, my, 0.066), (0.004, 0.010, 0.007))

        # Propeller (separate link for future motor-model animation)
        pm = props[idx]
        pm.cylinder((0, 0, 0.0), 0.022, 0.014, segments=18)
        pm.cylinder((0, 0, -0.010), 0.012, 0.010, segments=6)
        for k in range(3):
            pm.prop_blade((0, 0, 0.002), radius=0.215, root=0.020,
                          chord=0.044, pitch_deg=15.0, angle=k * 2 * math.pi / 3)

    # -------------------------------------------------------------- Landing gear
    for sx in (-1, 1):
        for sy in (-1, 1):
            top = (sx * 0.165, sy * 0.125, -0.055)
            foot = (sx * 0.270, sy * 0.225, -0.248)
            mid = (sx * 0.235, sy * 0.185, -0.160)
            # Upper carbon strut + lower metal damper piston
            carbon.capsule_strut(top, mid, 0.012, segments=12)
            metal.capsule_strut(mid, foot, 0.0085, segments=12)
            # Damper collar + mounting bracket
            metal.cylinder(mid, 0.014, 0.026, segments=12)
            metal.beveled_box(top, (0.038, 0.038, 0.022), 0.004)
            metal.hex_bolt((top[0], top[1], -0.068), radius=0.005, height=0.004,
                           euler=(math.pi, 0, 0))
            # Rubber foot pad
            black.cylinder((foot[0], foot[1], foot[2] - 0.008), 0.020, 0.018, segments=16)
        # Cross brace between front/rear feet on each side
        carbon.capsule_strut((sx * 0.242, -0.195, -0.205),
                             (sx * 0.242, 0.195, -0.205), 0.006, segments=10)

    counts: dict[str, int] = {}
    groups = {
        "bones_shell": shell, "bones_carbon": carbon, "bones_metal": metal,
        "bones_black": black, "bones_glass": glass, "bones_decal": decal,
        "bones_led_white": led_w, "bones_led_red": led_r,
        **{f"bones_rotor_{i}": p for i, p in enumerate(props)},
    }
    bake_materials(groups, mesh_dir.parents[2] / "textures")
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for name, m in groups.items():
        m.export_dae(mesh_dir / f"{name}.dae", material_name="BonesPBR")
        counts[name] = len(m.faces)
    return counts


def pbr_block(tex_prefix: str, roughness: float, metalness: float,
              albedo: str | None = None, emissive: str | None = None,
              normal: bool = True, rough_map: bool = True) -> str:
    lines = [
        "          <pbr><metal>",
        f"            <albedo_map>{albedo or (tex_prefix + '_albedo.png')}</albedo_map>",
    ]
    if normal:
        lines.append(f"            <normal_map type='tangent'>{tex_prefix}_normal.png</normal_map>")
    lines.append(f"            <roughness>{roughness}</roughness>")
    if rough_map:
        lines.append(f"            <roughness_map>{tex_prefix}_roughness.png</roughness_map>")
    lines.append(f"            <metalness>{metalness}</metalness>")
    if emissive:
        lines.append(f"            <emissive_map>{emissive}</emissive_map>")
    lines.extend(["          </metal></pbr>"])
    return "\n".join(lines)


def visual(name: str, mesh: str, material_xml: str = "", pose: str = "0 0 0 0 0 0",
           cast_shadows: bool = True) -> str:
    mat_block = f"        <material>\n{material_xml}\n        </material>" if material_xml else ""
    return f"""      <visual name="{name}">
        <pose>{pose}</pose>
        <geometry><mesh><uri>meshes/{mesh}.dae</uri></mesh></geometry>
{mat_block}
        <cast_shadows>{'true' if cast_shadows else 'false'}</cast_shadows>
      </visual>"""


def build_sdf(model_dir: Path, pbr: bool = False, static: bool = False) -> Path:
    T = "../../textures/"
    mats = {
        "shell": pbr_block(T + "antrasite", 0.68, 0.18),
        "carbon": pbr_block(T + "carbon_fiber", 0.40, 0.22),
        "metal": pbr_block(T + "dark_metal", 0.38, 0.86),
        "black": pbr_block(T + "matte_black", 0.80, 0.05, normal=False, rough_map=True),
        "glass": """          <pbr><metal>
            <albedo_map>../../textures/optical_glass_albedo.png</albedo_map>
            <roughness>0.06</roughness>
            <metalness>0.15</metalness>
          </metal></pbr>""",
        "decal": """          <pbr><metal>
            <albedo_map>../../textures/bones_decal.png</albedo_map>
            <roughness>0.62</roughness>
            <metalness>0.10</metalness>
          </metal></pbr>""",
        "led_w": """          <emissive>0.62 0.68 0.74 1</emissive>
          <pbr><metal>
            <albedo_map>../../textures/matte_black_albedo.png</albedo_map>
            <roughness>0.25</roughness><metalness>0.0</metalness>
          </metal></pbr>""",
        "led_r": """          <emissive>0.55 0.08 0.06 1</emissive>
          <pbr><metal>
            <albedo_map>../../textures/matte_black_albedo.png</albedo_map>
            <roughness>0.25</roughness><metalness>0.0</metalness>
          </metal></pbr>""",
    }
    if not pbr:
        # Baked COLLADA material groups drive appearance; SDF <material>
        # overrides would replace them with black on software renderers.
        mats = {k: "" for k in mats}

    visuals = "\n".join([
        visual("shell", "bones_shell", mats["shell"]),
        visual("carbon_structure", "bones_carbon", mats["carbon"]),
        visual("machined_details", "bones_metal", mats["metal"]),
        visual("polymer_parts", "bones_black", mats["black"]),
        visual("optical_glass", "bones_glass", mats["glass"], cast_shadows=False),
        visual("bones_stencil", "bones_decal", mats["decal"], cast_shadows=False),
        visual("led_white", "bones_led_white", mats["led_w"], cast_shadows=False),
        visual("led_red", "bones_led_red", mats["led_r"], cast_shadows=False),
    ])

    # Collision primitives aligned with hull + 4 rubber landing feet (bottom z = -0.265)
    collisions = """      <collision name="hull_collision">
        <pose>0.0 0.0 0.015 0 0 0</pose>
        <geometry><box><size>0.64 0.39 0.16</size></box></geometry>
      </collision>
      <collision name="battery_collision">
        <pose>-0.025 0.0 -0.075 0 0 0</pose>
        <geometry><box><size>0.30 0.22 0.05</size></box></geometry>
      </collision>
      <collision name="foot_fl">
        <pose>0.270 0.225 -0.256 0 0 0</pose>
        <geometry><cylinder><radius>0.028</radius><length>0.018</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>
      <collision name="foot_fr">
        <pose>0.270 -0.225 -0.256 0 0 0</pose>
        <geometry><cylinder><radius>0.028</radius><length>0.018</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>
      <collision name="foot_rl">
        <pose>-0.270 0.225 -0.256 0 0 0</pose>
        <geometry><cylinder><radius>0.028</radius><length>0.018</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>
      <collision name="foot_rr">
        <pose>-0.270 -0.225 -0.256 0 0 0</pose>
        <geometry><cylinder><radius>0.028</radius><length>0.018</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>"""

    # Onboard sensors: IMU, GPS/NavSat, front optical camera, underside gimbal camera
    sensors = """      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>50</update_rate>
        <visualize>false</visualize>
        <topic>/bones/imu</topic>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.0005</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.0005</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.0005</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.01</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.01</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.01</stddev></noise></z>
          </linear_acceleration>
        </imu>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <topic>/bones/navsat</topic>
      </sensor>
      <sensor name="front_camera" type="camera">
        <pose>0.365 0.0 0.005 0 0.05 0</pose>
        <camera>
          <horizontal_fov>1.22</horizontal_fov>
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>260</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <topic>/bones/front_camera/image</topic>
      </sensor>
      <sensor name="gimbal_camera" type="camera">
        <pose>0.242 0.0 -0.165 0 0.52 0</pose>
        <camera>
          <horizontal_fov>1.08</horizontal_fov>
          <image><width>640</width><height>360</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>260</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>10</update_rate>
        <topic>/bones/gimbal_camera/image</topic>
      </sensor>"""

    # Balanced X-quadcopter rotor spin directions:
    # 0 FL (+,+): ccw (+1) | 1 FR (+,-): cw (-1) | 2 RL (-,+): cw (-1) | 3 RR (-,-): ccw (+1)
    turning_dirs = ["ccw", "cw", "cw", "ccw"]
    dir_signs = [1, -1, -1, 1]
    motor_constant = 7.03e-5
    moment_constant = 0.018
    max_rot_vel = 1200.0

    rotor_links = []
    joints = []
    motor_plugins = []
    rotor_cfg_entries = []
    for i, (mx, my) in enumerate(MOTORS):
        rotor_links.append(f"""    <link name="rotor_{i}_link">
      <pose>{mx:.3f} {my:.3f} 0.105 0 0 0</pose>
      <inertial><mass>0.09</mass>
        <inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.004</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
{visual('propeller', f'bones_rotor_{i}', mats['black'], cast_shadows=True)}
    </link>""")
        joints.append(f"""    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent>
      <child>rotor_{i}_link</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.001</damping></dynamics>
      </axis>
    </joint>""")
        motor_plugins.append(f"""    <plugin filename="gz-sim-multicopter-motor-model-system"
            name="gz::sim::systems::MulticopterMotorModel">
      <robotNamespace>bones</robotNamespace>
      <jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}_link</linkName>
      <turningDirection>{turning_dirs[i]}</turningDirection>
      <timeConstantUp>0.016</timeConstantUp>
      <timeConstantDown>0.030</timeConstantDown>
      <maxRotVelocity>{max_rot_vel}</maxRotVelocity>
      <motorConstant>{motor_constant}</motorConstant>
      <momentConstant>{moment_constant}</momentConstant>
      <commandSubTopic>gazebo/command/motor_speed</commandSubTopic>
      <actuator_number>{i}</actuator_number>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>""")
        rotor_cfg_entries.append(f"""        <rotor>
          <jointName>rotor_{i}_joint</jointName>
          <forceConstant>{motor_constant}</forceConstant>
          <momentConstant>{moment_constant}</momentConstant>
          <direction>{dir_signs[i]}</direction>
        </rotor>""")

    plugins_xml = ""
    if not static:
        plugins_xml = f"""
{chr(10).join(motor_plugins)}
    <plugin filename="gz-sim-multicopter-control-system"
            name="gz::sim::systems::MulticopterVelocityControl">
      <robotNamespace>bones</robotNamespace>
      <commandSubTopic>gazebo/command/twist</commandSubTopic>
      <enableSubTopic>enable</enableSubTopic>
      <comLinkName>base_link</comLinkName>
      <velocityGain>26.0 26.0 34.0</velocityGain>
      <attitudeGain>12.0 14.0 2.0</attitudeGain>
      <angularRateGain>3.2 3.8 1.2</angularRateGain>
      <maximumLinearAcceleration>4.0 4.0 4.0</maximumLinearAcceleration>
      <maximumLinearVelocity>10.0 10.0 5.0</maximumLinearVelocity>
      <maximumAngularVelocity>2.5 2.5 1.8</maximumAngularVelocity>
      <rotorConfiguration>
{chr(10).join(rotor_cfg_entries)}
      </rotorConfiguration>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>25</odom_publish_frequency>
      <odom_topic>/bones/odometry</odom_topic>
      <dimensions>3</dimensions>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher">
      <topic>/bones/joint_states</topic>
    </plugin>"""

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="Bones">
    <static>{'true' if static else 'false'}</static>
    <enable_wind>true</enable_wind>
    <link name="base_link">
      <enable_wind>true</enable_wind>
      <inertial>
        <mass>14.5</mass>
        <inertia>
          <ixx>0.62</ixx><iyy>0.74</iyy><izz>1.28</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
{collisions}
{visuals}
{sensors}
    </link>
{chr(10).join(rotor_links)}
{chr(10).join(joints)}{plugins_xml}
  </model>
</sdf>
"""
    cfg = """<model>
  <name>Bones</name>
  <version>1.1</version>
  <sdf version="1.11">bones.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>Matte anthracite industrial autonomous survey UAV with physics, motors, and onboard sensors</description>
</model>
"""
    (model_dir / "bones.sdf").write_text(sdf, encoding="utf-8")
    (model_dir / "model.config").write_text(cfg, encoding="utf-8")
    return model_dir / "bones.sdf"


def main() -> None:
    root = Path(__file__).resolve().parent.parent / "assets" / "models" / "Bones"
    if os.environ.get("BONES_SDF_ONLY") != "1":
        counts = build_meshes(root / "meshes")
        total = sum(counts.values())
        print(f"Bones model: {len(counts)} meshes, {total} triangles")
        for k, v in counts.items():
            print(f"  {k:20s} {v:6d}")
    build_sdf(root, pbr=os.environ.get("BONES_PBR") == "1",
              static=os.environ.get("BONES_STATIC") == "1")
    print(f"Wrote {root / 'bones.sdf'} (static={os.environ.get('BONES_STATIC') == '1'})")


if __name__ == "__main__":
    main()
