"""High-detail industrial UAV 'BONES' (BN-01) — smooth COLLADA geometry + real PBR maps.

Designed for Gazebo Sim 10 OGRE 1 (fast hardware rendering, zero quantized mosaic faces):
- Matte anthracite faceted composite fuselage & avionics spine
- 2x2 twill carbon-fiber tapered arms with machined aluminum root clamps
- Shrouded cooled motor pods + balanced 3-blade matte-black rotors
- Front dark-glass optical eye + dual stereo sensors + underside 2-axis EO/IR gimbal
- Twin-skid shock-damped carbon landing gear with rubber end-caps
- Razor-sharp real-textured top-deck BONES stencil decal
- Full physics, motors, IMU, NavSat GPS, front & gimbal cameras
"""

from __future__ import annotations

import math
import os
from pathlib import Path

from mesh_core import Mesh, Vec3, transform, _sub, _dot

# Motor centres (X-configuration), metres.
MOTORS: list[tuple[float, float]] = [
    (0.48, 0.44),   # 0: front-left  (CCW)
    (0.48, -0.44),  # 1: front-right (CW)
    (-0.48, 0.44),  # 2: rear-left   (CW)
    (-0.48, -0.44), # 3: rear-right  (CCW)
]


def tapered_beam(
    mesh: Mesh,
    p0: Vec3,
    p1: Vec3,
    w0: float,
    w1: float,
    h0: float,
    h1: float,
    chamfer: float = 0.006,
) -> None:
    """Chamfered octagonal tapered arm beam from p0 to p1."""
    d = _sub(p1, p0)
    length = math.sqrt(_dot(d, d))
    yaw = math.atan2(d[1], d[0])
    pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    euler = (0.0, pitch, yaw)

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


def build_meshes(mesh_dir: Path) -> dict[str, int]:
    shell = Mesh("bones_shell", uv_scale=2.2)
    carbon = Mesh("bones_carbon", uv_scale=5.5)
    metal = Mesh("bones_metal", uv_scale=6.0)
    black = Mesh("bones_black", uv_scale=4.0)
    glass = Mesh("bones_glass", uv_scale=4.0)
    decal = Mesh("bones_decal", uv_scale=1.0)
    led_w = Mesh("bones_led_white", uv_scale=1.0)
    led_r = Mesh("bones_led_red", uv_scale=1.0)
    props = [Mesh(f"bones_rotor_{i}", uv_scale=5.0) for i in range(4)]

    # ------------------------------------------------------------ Main Fuselage
    hull_profile = [
        (-0.320, -0.130), (-0.255, -0.195), (0.115, -0.195), (0.285, -0.135),
        (0.355, -0.068), (0.355, 0.068), (0.285, 0.135), (0.115, 0.195),
        (-0.255, 0.195), (-0.320, 0.130),
    ]
    shell.extrude(hull_profile, -0.056, 0.082, top_inset=0.045, bottom_inset=0.026)
    # Top avionics spine cowl
    shell.beveled_box((-0.015, 0.0, 0.096), (0.390, 0.210, 0.030), 0.012)
    # Aggressive sloped nose brow over optical eye
    shell.beveled_box((0.280, 0.0, 0.056), (0.125, 0.160, 0.028), 0.009,
                      euler=(0.0, math.radians(12), 0.0))
    # Rear electronics deck + twin stub antennas (GNSS / datalink)
    shell.beveled_box((-0.255, 0.0, 0.074), (0.080, 0.180, 0.028), 0.008)
    for sy in (-1, 1):
        black.cylinder((-0.255, sy * 0.068, 0.125), 0.006, 0.085, segments=10)
        metal.cylinder((-0.255, sy * 0.068, 0.090), 0.012, 0.016, segments=10)
    # Top GNSS puck on raised mast
    metal.cylinder((-0.185, 0.0, 0.118), 0.010, 0.030, segments=10)
    black.cylinder((-0.185, 0.0, 0.136), 0.028, 0.014, segments=18)
    metal.ring((-0.185, 0.0, 0.136), 0.030, 0.026, 0.008, segments=18)

    # Side cheek armour plates + cooling louvres + service bolts
    for sy in (-1, 1):
        shell.beveled_box((0.045, sy * 0.188, 0.016), (0.265, 0.026, 0.076), 0.006,
                          euler=(0.0, 0.0, sy * math.radians(3.5)))
        black.box((-0.070, sy * 0.200, 0.044), (0.125, 0.008, 0.052))
        for k in range(6):
            metal.box((-0.120 + k * 0.020, sy * 0.205, 0.044), (0.008, 0.010, 0.048),
                      euler=(math.radians(22), 0.0, 0.0))
        metal.box((0.105, sy * 0.202, -0.020), (0.072, 0.004, 0.004))
        for bx in (0.078, 0.132):
            metal.hex_bolt((bx, sy * 0.202, -0.038), radius=0.0045, height=0.004,
                           euler=(math.pi / 2, 0, 0))

    # Underbody battery bay & quick-release latches
    shell.beveled_box((-0.030, 0.0, -0.072), (0.315, 0.222, 0.044), 0.009)
    black.box((-0.030, 0.0, -0.095), (0.250, 0.174, 0.005))
    shell.beveled_box((-0.030, 0.0, -0.099), (0.240, 0.164, 0.008), 0.003)
    for bx in (-0.130, 0.070):
        for by in (-0.074, 0.074):
            metal.hex_bolt((bx, by, -0.104), radius=0.005, height=0.004, euler=(math.pi, 0, 0))
    for by in (-0.108, 0.108):
        metal.beveled_box((-0.030, by, -0.076), (0.048, 0.013, 0.028), 0.003)

    # Top maintenance stencil plate (1 crisp UV-mapped quad — raised cleanly above spine!)
    decal.quad(
        (-0.148, -0.076, 0.1145), (0.138, -0.076, 0.1145),
        (0.138, 0.076, 0.1145), (-0.148, 0.076, 0.1145),
        [(0.0, 1.0), (1.0, 1.0), (1.0, 0.0), (0.0, 0.0)],
    )
    for bx in (-0.165, 0.155):
        for by in (-0.095, 0.095):
            metal.hex_bolt((bx, by, 0.111), radius=0.0048, height=0.003)
    # Rear cooling exhaust grille
    black.box((-0.255, 0.0, 0.089), (0.050, 0.132, 0.004))
    for k in range(5):
        metal.box((-0.273 + k * 0.009, 0.0, 0.092), (0.004, 0.124, 0.003))

    # ------------------------------------------------------- Front Optical "Eye"
    metal.ring((0.352, 0.0, 0.005), 0.052, 0.038, 0.024, segments=28,
               euler=(0.0, math.pi / 2, 0.0))
    metal.cylinder((0.340, 0.0, 0.005), 0.038, 0.018, segments=28,
                   euler=(0.0, math.pi / 2, 0.0))
    glass.cylinder((0.362, 0.0, 0.005), 0.036, 0.006, segments=28,
                   euler=(0.0, math.pi / 2, 0.0))
    metal.ring((0.366, 0.0, 0.005), 0.039, 0.034, 0.004, segments=28,
               euler=(0.0, math.pi / 2, 0.0))
    # Dual stereo forward sensors
    for sy in (-1, 1):
        metal.ring((0.308, sy * 0.098, 0.042), 0.020, 0.013, 0.014, segments=20,
                   euler=(0.0, math.pi / 2, 0.0))
        glass.cylinder((0.316, sy * 0.098, 0.042), 0.012, 0.004, segments=20,
                       euler=(0.0, math.pi / 2, 0.0))
    # Crisp restrained LED strips
    led_w.box((0.358, 0.0, -0.040), (0.005, 0.056, 0.006))
    led_r.box((-0.322, 0.0, 0.042), (0.005, 0.048, 0.006))

    # ---------------------------------------------------- Underside EO/IR Gimbal
    metal.beveled_box((0.180, 0.0, -0.086), (0.110, 0.110, 0.014), 0.004)
    for bx in (0.138, 0.222):
        for by in (-0.040, 0.040):
            black.cylinder((bx, by, -0.096), 0.008, 0.010, segments=12)
    for sy in (-1, 1):
        metal.beveled_box((0.185, sy * 0.058, -0.132), (0.018, 0.011, 0.080), 0.003)
        metal.hex_bolt((0.185, sy * 0.065, -0.165), radius=0.009, height=0.006,
                       euler=(math.pi / 2, 0, 0))
    black.beveled_box((0.185, 0.0, -0.167), (0.086, 0.094, 0.066), 0.009)
    shell.beveled_box((0.185, 0.0, -0.137), (0.080, 0.088, 0.011), 0.003)
    # Main optical barrel + secondary thermal barrel
    metal.ring((0.230, -0.014, -0.167), 0.026, 0.019, 0.018, segments=24,
               euler=(0.0, math.pi / 2, 0.0))
    glass.cylinder((0.240, -0.014, -0.167), 0.018, 0.004, segments=24,
                   euler=(0.0, math.pi / 2, 0.0))
    metal.ring((0.230, 0.025, -0.167), 0.014, 0.010, 0.014, segments=18,
               euler=(0.0, math.pi / 2, 0.0))
    glass.cylinder((0.238, 0.025, -0.167), 0.009, 0.003, segments=18,
                   euler=(0.0, math.pi / 2, 0.0))
    led_w.box((0.229, 0.036, -0.145), (0.004, 0.007, 0.005))

    # ------------------------------------------------- Arms, Shrouds & Propellers
    for idx, (mx, my) in enumerate(MOTORS):
        sx = 1 if mx > 0 else -1
        sy = 1 if my > 0 else -1
        root = (sx * 0.140, sy * 0.110, 0.008)
        tip = (mx, my, 0.040)
        yaw = math.atan2(tip[1] - root[1], tip[0] - root[0])
        length = math.hypot(tip[0] - root[0], tip[1] - root[1])

        tapered_beam(carbon, root, tip, 0.072, 0.052, 0.042, 0.032, chamfer=0.008)
        # Machined root clamp collar + bolts
        clamp_p = transform((0.032, 0, 0), root, (0, 0, yaw))
        metal.beveled_box(clamp_p, (0.064, 0.086, 0.054), 0.006, euler=(0, 0, yaw))
        # Conduit + retaining clamps
        cable_p0 = transform((0.065, 0.0, -0.025), root, (0, 0, yaw))
        cable_p1 = transform((length - 0.055, 0.0, -0.019), root, (0, 0, yaw))
        black.capsule_strut(cable_p0, cable_p1, 0.005, segments=8)
        for t in (0.35, 0.70):
            bp = transform((length * t, 0, -0.003), root, (0, 0, yaw))
            metal.beveled_box(bp, (0.012, 0.064, 0.040), 0.003, euler=(0, 0, yaw))

        # Motor base, heatsink fins, bell housing
        metal.cylinder((mx, my, 0.034), 0.064, 0.012, segments=24)
        metal.cylinder((mx, my, 0.062), 0.047, 0.048, segments=24)
        for k in range(5):
            black.ring((mx, my, 0.044 + k * 0.008), 0.051, 0.046, 0.003, segments=24)
        metal.cylinder((mx, my, 0.090), 0.042, 0.009, segments=24, radius_top=0.036)
        # Protective outer motor shroud ring + 4 radial struts
        carbon.ring((mx, my, 0.068), 0.082, 0.071, 0.028, segments=32)
        for k in range(4):
            a = k * math.pi / 2 + math.pi / 4
            s0 = (mx + 0.046 * math.cos(a), my + 0.046 * math.sin(a), 0.064)
            s1 = (mx + 0.073 * math.cos(a), my + 0.073 * math.sin(a), 0.068)
            metal.capsule_strut(s0, s1, 0.0045, segments=8)
        # Subtle nav LED
        if sx > 0:
            led_w.box((mx + sx * 0.078, my, 0.068), (0.005, 0.018, 0.008))
        else:
            led_r.box((mx + sx * 0.078, my, 0.068), (0.005, 0.018, 0.008))

        # Twisted 3-blade rotor
        pm = props[idx]
        pm.cylinder((0, 0, 0.0), 0.024, 0.015, segments=18)
        pm.cylinder((0, 0, 0.010), 0.014, 0.008, segments=6)
        for k in range(3):
            pm.prop_blade((0, 0, 0.002), radius=0.225, root=0.022,
                          chord=0.046, pitch_deg=15.0, angle=k * 2 * math.pi / 3)

    # ---------------------------------------------------- Twin-Skid Landing Gear
    for sy in (-1, 1):
        skid_y = sy * 0.255
        skid_z = -0.250
        # Horizontal tubular carbon skid rail with rubber end caps
        carbon.capsule_strut((-0.265, skid_y, skid_z), (0.265, skid_y, skid_z), 0.013, segments=14)
        for sx in (-1, 1):
            black.cylinder((sx * 0.268, skid_y, skid_z), 0.016, 0.036, segments=12,
                           euler=(0.0, math.pi / 2, 0.0))
            # Angled carbon strut from chassis clamp down to skid collar
            top = (sx * 0.165, sy * 0.130, -0.056)
            bot = (sx * 0.175, skid_y, skid_z)
            carbon.capsule_strut(top, bot, 0.0115, segments=12)
            # Machined top & bottom T-clamps
            metal.beveled_box(top, (0.042, 0.040, 0.024), 0.005)
            metal.cylinder(bot, 0.019, 0.038, segments=12, euler=(0.0, math.pi / 2, 0.0))
            # Rubber contact grip pads beneath skid
            black.beveled_box((sx * 0.165, skid_y, skid_z - 0.010), (0.095, 0.032, 0.012), 0.003)

    # Set clean single uniform material names per mesh (SDF PBR handles textures/finish!)
    groups: dict[str, Mesh] = {
        "bones_shell": shell, "bones_carbon": carbon, "bones_metal": metal,
        "bones_black": black, "bones_glass": glass, "bones_decal": decal,
        "bones_led_white": led_w, "bones_led_red": led_r,
        **{f"bones_rotor_{i}": p for i, p in enumerate(props)},
    }
    mesh_dir.mkdir(parents=True, exist_ok=True)
    counts: dict[str, int] = {}
    for name, m in groups.items():
        m.set_uniform_material(name, (0.18, 0.19, 0.21))
        m.export_dae(mesh_dir / f"{name}.dae", material_name=name)
        counts[name] = len(m.faces)
    return counts


def _tex_mat(albedo_file: str, amb: str, diff: str, spec: str, rough: float, metal: float,
             emissive: str | None = None, normal_file: str | None = None) -> str:
    em = f"\n          <emissive>{emissive}</emissive>" if emissive else ""
    nm = f"\n            <normal_map type='tangent'>../../textures/{normal_file}</normal_map>" if normal_file else ""
    return f"""        <material>
          <ambient>{amb}</ambient>
          <diffuse>{diff}</diffuse>
          <specular>{spec}</specular>{em}
          <pbr><metal>
            <albedo_map>../../textures/{albedo_file}</albedo_map>{nm}
            <roughness>{rough}</roughness>
            <metalness>{metal}</metalness>
          </metal></pbr>
        </material>"""


def _solid_mat(amb: str, diff: str, spec: str, emissive: str | None = None) -> str:
    em = f"\n          <emissive>{emissive}</emissive>" if emissive else ""
    return f"""        <material>
          <ambient>{amb}</ambient>
          <diffuse>{diff}</diffuse>
          <specular>{spec}</specular>{em}
        </material>"""


def visual(name: str, mesh: str, material_xml: str, cast_shadows: bool = True) -> str:
    return f"""      <visual name="{name}">
        <geometry><mesh><uri>meshes/{mesh}.dae</uri></mesh></geometry>
{material_xml}
        <cast_shadows>{'true' if cast_shadows else 'false'}</cast_shadows>
      </visual>"""


def build_sdf(model_dir: Path) -> Path:
    # Colorway inspired by user's 2nd reference:
    # Crimson lacquer hull, jade-teal/gold armored arms, antique bronze metal,
    # pearl-silver deck stencil, glowing crimson optical/status ring accent.
    mats = {
        "shell": _tex_mat("bones_crimson_albedo.png", "0.38 0.07 0.06 1", "0.62 0.10 0.09 1", "0.48 0.24 0.18 1", 0.34, 0.36, normal_file="bones_crimson_normal.png"),
        "carbon": _tex_mat("bones_jade_albedo.png", "0.20 0.38 0.34 1", "0.36 0.60 0.52 1", "0.42 0.38 0.24 1", 0.40, 0.38),
        "metal": _solid_mat("0.56 0.42 0.18 1", "0.82 0.63 0.26 1", "0.78 0.65 0.34 1"),
        "black": _solid_mat("0.42 0.42 0.46 1", "0.68 0.68 0.74 1", "0.48 0.49 0.54 1"),
        "glass": _solid_mat("0.08 0.02 0.02 1", "0.14 0.03 0.03 1", "0.95 0.60 0.55 1", "0.22 0.04 0.03 1"),
        "decal": _tex_mat("bones_decal.png", "0.88 0.86 0.84 1", "1.0 1.0 1.0 1", "0.18 0.16 0.14 1", 0.48, 0.18, "0.12 0.08 0.06 1"),
        "led_w": _solid_mat("1.0 0.88 0.55 1", "1.0 0.90 0.60 1", "0.8 0.7 0.4 1", "0.95 0.78 0.36 1"),
        "led_r": _solid_mat("1.0 0.16 0.10 1", "1.0 0.22 0.12 1", "0.6 0.1 0.1 1", "1.0 0.18 0.08 1"),
        "prop": _solid_mat("0.18 0.09 0.07 1", "0.28 0.13 0.09 1", "0.48 0.36 0.22 1"),
    }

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

    collisions = """      <collision name="hull_collision">
        <pose>0.0 0.0 0.015 0 0 0</pose>
        <geometry><box><size>0.68 0.40 0.16</size></box></geometry>
      </collision>
      <collision name="skid_left">
        <pose>0.0 0.255 -0.250 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.016</radius><length>0.55</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>
      <collision name="skid_right">
        <pose>0.0 -0.255 -0.250 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.016</radius><length>0.55</length></cylinder></geometry>
        <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface>
      </collision>"""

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
      <sensor name="lidar_360" type="gpu_lidar">
        <pose>0.0 0.0 0.24 0 0 0</pose>
        <topic>/bones/scan</topic>
        <update_rate>4</update_rate>
        <always_on>1</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>72</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159</min_angle>
              <max_angle>3.14159</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.85</min>
            <max>28.0</max>
            <resolution>0.05</resolution>
          </range>
        </lidar>
      </sensor>
      <sensor name="front_camera" type="camera">
        <pose>0.380 0.0 0.005 0 0.05 0</pose>
        <camera>
          <horizontal_fov>1.22</horizontal_fov>
          <image><width>480</width><height>270</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>240</far></clip>
        </camera>
        <always_on>0</always_on>
        <update_rate>15</update_rate>
        <topic>/bones/front_camera/image</topic>
      </sensor>"""

    gimbal_xml = """    <link name="gimbal_link">
      <pose>0.252 0.0 -0.167 0 0 0</pose>
      <inertial><mass>0.05</mass>
        <inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <sensor name="gimbal_camera" type="camera">
        <pose>0 0 0 0 0.52 0</pose>
        <camera>
          <horizontal_fov>1.08</horizontal_fov>
          <image><width>480</width><height>270</height><format>R8G8B8</format></image>
          <clip><near>0.08</near><far>240</far></clip>
        </camera>
        <always_on>0</always_on>
        <update_rate>12</update_rate>
        <topic>/bones/gimbal_camera/image</topic>
      </sensor>
    </link>
    <joint name="gimbal_pitch_joint" type="revolute">
      <parent>base_link</parent>
      <child>gimbal_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.52</lower><upper>1.05</upper><effort>2.0</effort><velocity>1.5</velocity></limit>
        <dynamics><damping>0.08</damping></dynamics>
      </axis>
    </joint>"""

    turning_dirs = ["ccw", "cw", "cw", "ccw"]
    dir_signs = [1, -1, -1, 1]
    motor_constant = 7.03e-5
    moment_constant = 0.018
    max_rot_vel = 1200.0

    rotor_links, joints, motor_plugins, rotor_cfg = [], [], [], []
    for i, (mx, my) in enumerate(MOTORS):
        rotor_links.append(f"""    <link name="rotor_{i}_link">
      <pose>{mx:.3f} {my:.3f} 0.108 0 0 0</pose>
      <inertial><mass>0.09</mass>
        <inertia><ixx>0.002</ixx><iyy>0.002</iyy><izz>0.004</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
{visual('propeller', f'bones_rotor_{i}', mats['prop'], cast_shadows=True)}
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
        rotor_cfg.append(f"""        <rotor>
          <jointName>rotor_{i}_joint</jointName>
          <forceConstant>{motor_constant}</forceConstant>
          <momentConstant>{moment_constant}</momentConstant>
          <direction>{dir_signs[i]}</direction>
        </rotor>""")

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="Bones">
    <static>false</static>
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
{gimbal_xml}
{chr(10).join(rotor_links)}
{chr(10).join(joints)}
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
{chr(10).join(rotor_cfg)}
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
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system"
            name="gz::sim::systems::JointPositionController">
      <joint_name>gimbal_pitch_joint</joint_name>
      <topic>/bones/gimbal_pitch/cmd</topic>
      <p_gain>2.0</p_gain>
      <i_gain>0.05</i_gain>
      <d_gain>0.12</d_gain>
      <initial_position>0.0</initial_position>
    </plugin>
  </model>
</sdf>
"""
    cfg = """<model>
  <name>Bones</name>
  <version>2.0</version>
  <sdf version="1.11">bones.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>Dark anthracite industrial autonomous UAV with crisp PBR textures, twin skids, EO/IR gimbal, motors, and sensors</description>
</model>
"""
    (model_dir / "bones.sdf").write_text(sdf, encoding="utf-8")
    (model_dir / "model.config").write_text(cfg, encoding="utf-8")
    return model_dir / "bones.sdf"


def main() -> None:
    root = Path(__file__).resolve().parent.parent / "assets" / "models" / "Bones"
    if os.environ.get("BONES_SDF_ONLY") != "1":
        counts = build_meshes(root / "meshes")
        print(f"Bones v2 model: {len(counts)} meshes, {sum(counts.values())} triangles")
        for k, v in counts.items():
            print(f"  {k:20s} {v:6d}")
    build_sdf(root)
    print("Wrote", root / "bones.sdf")


if __name__ == "__main__":
    main()
