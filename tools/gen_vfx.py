"""Generate standalone cinematic visual-only VFX models for Gazebo Sim 10.

These models are independent visual simulation events (light trail, flash
flare, layered smoke/flame burst, survey marker pulse) with zero connection to
weapons, ammunition, explosives, or combat mechanics.
"""

from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "assets" / "models"


def _write_model(name: str, description: str, body_xml: str) -> Path:
    d = ROOT / name
    d.mkdir(parents=True, exist_ok=True)
    cfg = f"""<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.11">model.sdf</sdf>
  <author><name>Bones Systems</name></author>
  <description>{description}</description>
</model>
"""
    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <model name="{name}">
    <static>true</static>
{body_xml}
  </model>
</sdf>
"""
    (d / "model.config").write_text(cfg, encoding="utf-8")
    p = d / "model.sdf"
    p.write_text(sdf, encoding="utf-8")
    return p


def build_light_trail() -> Path:
    """Luminous tapered light-streak visual with spark trail particles and light."""
    body = """    <link name="vfx_link">
      <visual name="core_beam">
        <pose>0 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.035</radius><length>5.2</length></cylinder></geometry>
        <material>
          <ambient>1.0 0.85 0.55 1</ambient>
          <diffuse>1.0 0.90 0.65 1</diffuse>
          <emissive>1.0 0.82 0.42 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="outer_glow">
        <pose>0 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.11</radius><length>5.8</length></cylinder></geometry>
        <transparency>0.68</transparency>
        <material>
          <ambient>1.0 0.55 0.15 1</ambient>
          <diffuse>1.0 0.62 0.22 1</diffuse>
          <emissive>1.0 0.52 0.12 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="lead_head">
        <pose>2.65 0 0 0 0 0</pose>
        <geometry><sphere><radius>0.14</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.97 0.85 1</ambient>
          <diffuse>1.0 0.97 0.85 1</diffuse>
          <emissive>1.0 0.95 0.78 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <light name="trail_light" type="point">
        <pose>1.8 0 0 0 0 0</pose>
        <diffuse>1.0 0.78 0.42 1</diffuse>
        <specular>1.0 0.85 0.55 1</specular>
        <intensity>6.0</intensity>
        <attenuation><range>18</range><constant>0.4</constant><linear>0.12</linear><quadratic>0.03</quadratic></attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
      <particle_emitter name="trail_sparks" type="box">
        <pose>-0.4 0 0 0 0 0</pose>
        <emitting>true</emitting>
        <size>4.6 0.16 0.16</size>
        <particle_size>0.12 0.12 0.12</particle_size>
        <lifetime>0.65</lifetime>
        <min_velocity>0.4</min_velocity>
        <max_velocity>1.8</max_velocity>
        <scale_rate>0.06</scale_rate>
        <rate>95</rate>
        <color_start>1.0 0.82 0.35 1.0</color_start>
        <color_end>1.0 0.35 0.08 0.0</color_end>
        <material>
          <diffuse>1.0 0.75 0.30 1</diffuse>
          <emissive>1.0 0.68 0.20 1</emissive>
        </material>
      </particle_emitter>
    </link>"""
    return _write_model(
        "VfxLightTrail",
        "Standalone cinematic luminous trail visual effect (no weapon mechanics).",
        body,
    )


def build_impact_flare() -> Path:
    """Bright flash starburst, expanding ring, scorch decal, embers, and point light."""
    rays = []
    for k in range(8):
        yaw = k * math.pi / 4
        pitch = 0.35 if k % 2 == 0 else 0.78
        rays.append(f"""      <visual name="ray_{k}">
        <pose>{0.65 * math.cos(yaw):.3f} {0.65 * math.sin(yaw):.3f} 0.42 0 {pitch:.2f} {yaw:.2f}</pose>
        <geometry><box><size>1.45 0.045 0.045</size></box></geometry>
        <transparency>0.25</transparency>
        <material>
          <diffuse>1.0 0.86 0.48 1</diffuse>
          <emissive>1.0 0.78 0.32 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>""")
    body = f"""    <link name="vfx_link">
      <visual name="flash_core">
        <pose>0 0 0.32 0 0 0</pose>
        <geometry><sphere><radius>0.46</radius></sphere></geometry>
        <transparency>0.18</transparency>
        <material>
          <diffuse>1.0 0.94 0.78 1</diffuse>
          <emissive>1.0 0.88 0.62 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="ground_ring">
        <pose>0 0 0.04 0 0 0</pose>
        <geometry><cylinder><radius>1.65</radius><length>0.03</length></cylinder></geometry>
        <transparency>0.55</transparency>
        <material>
          <ambient>0.12 0.11 0.10 1</ambient>
          <diffuse>0.18 0.14 0.10 1</diffuse>
          <emissive>0.55 0.25 0.06 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="shock_halo">
        <pose>0 0 0.12 0 0 0</pose>
        <geometry><cylinder><radius>2.45</radius><length>0.05</length></cylinder></geometry>
        <transparency>0.78</transparency>
        <material>
          <diffuse>0.95 0.70 0.35 1</diffuse>
          <emissive>0.95 0.62 0.22 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
{chr(10).join(rays)}
      <light name="flare_light" type="point">
        <pose>0 0 1.2 0 0 0</pose>
        <diffuse>1.0 0.74 0.34 1</diffuse>
        <specular>1.0 0.85 0.55 1</specular>
        <intensity>14.0</intensity>
        <attenuation><range>28</range><constant>0.3</constant><linear>0.09</linear><quadratic>0.02</quadratic></attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
      <particle_emitter name="flare_sparks" type="point">
        <pose>0 0 0.22 0 0 0</pose>
        <emitting>true</emitting>
        <particle_size>0.14 0.14 0.14</particle_size>
        <lifetime>0.9</lifetime>
        <min_velocity>2.2</min_velocity>
        <max_velocity>6.2</max_velocity>
        <rate>120</rate>
        <color_start>1.0 0.88 0.45 1.0</color_start>
        <color_end>0.85 0.25 0.05 0.0</color_end>
        <material>
          <diffuse>1.0 0.78 0.28 1</diffuse>
          <emissive>1.0 0.65 0.18 1</emissive>
        </material>
      </particle_emitter>
    </link>"""
    return _write_model(
        "VfxImpactFlare",
        "Standalone cinematic flash and spark visual effect (no weapon mechanics).",
        body,
    )


def build_cinematic_burst() -> Path:
    """Multi-layered translucent smoke plume, warm orange/amber flame tongues, and embers."""
    puffs = [
        # (name, x, y, z, r, transparency, r, g, b, er, eg, eb)
        ("flame_core", 0.0, 0.0, 1.35, 1.15, 0.22, 1.0, 0.82, 0.36, 1.0, 0.72, 0.20),
        ("flame_mid_a", 0.65, 0.35, 1.85, 0.95, 0.36, 1.0, 0.52, 0.14, 1.0, 0.45, 0.08),
        ("flame_mid_b", -0.58, -0.42, 2.05, 0.88, 0.38, 1.0, 0.48, 0.10, 0.95, 0.38, 0.06),
        ("smoke_low_a", 0.85, -0.60, 2.5, 1.65, 0.46, 0.22, 0.19, 0.17, 0.18, 0.09, 0.03),
        ("smoke_low_b", -0.95, 0.55, 2.8, 1.75, 0.48, 0.20, 0.18, 0.17, 0.15, 0.07, 0.02),
        ("smoke_mid_a", 0.45, 0.75, 4.1, 2.15, 0.55, 0.24, 0.23, 0.23, 0.06, 0.04, 0.02),
        ("smoke_mid_b", -0.65, -0.50, 4.6, 2.30, 0.58, 0.22, 0.22, 0.23, 0.04, 0.03, 0.02),
        ("smoke_top_a", 0.25, -0.25, 6.2, 2.65, 0.66, 0.28, 0.29, 0.31, 0.0, 0.0, 0.0),
        ("smoke_top_b", -0.30, 0.40, 7.6, 2.95, 0.76, 0.32, 0.34, 0.36, 0.0, 0.0, 0.0),
    ]
    puff_xml = "\n".join(
        f"""      <visual name="{name}">
        <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>
        <geometry><sphere><radius>{rad:.2f}</radius></sphere></geometry>
        <transparency>{tr:.2f}</transparency>
        <material>
          <ambient>{cr*0.7:.2f} {cg*0.7:.2f} {cb*0.7:.2f} 1</ambient>
          <diffuse>{cr:.2f} {cg:.2f} {cb:.2f} 1</diffuse>
          <emissive>{er:.2f} {eg:.2f} {eb:.2f} 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>"""
        for name, x, y, z, rad, tr, cr, cg, cb, er, eg, eb in puffs
    )
    body = f"""    <link name="vfx_link">
      <visual name="ground_scorch">
        <pose>0 0 0.04 0 0 0</pose>
        <geometry><cylinder><radius>3.4</radius><length>0.04</length></cylinder></geometry>
        <transparency>0.42</transparency>
        <material>
          <ambient>0.08 0.07 0.06 1</ambient>
          <diffuse>0.12 0.10 0.08 1</diffuse>
          <emissive>0.35 0.14 0.03 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
{puff_xml}
      <light name="burst_light" type="point">
        <pose>0 0 2.6 0 0 0</pose>
        <diffuse>1.0 0.62 0.24 1</diffuse>
        <specular>1.0 0.72 0.35 1</specular>
        <intensity>22.0</intensity>
        <attenuation><range>42</range><constant>0.25</constant><linear>0.06</linear><quadratic>0.012</quadratic></attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
      <particle_emitter name="smoke_plume" type="box">
        <pose>0 0 0.8 0 0 0</pose>
        <emitting>true</emitting>
        <size>2.6 2.6 0.6</size>
        <particle_size>2.1 2.1 2.1</particle_size>
        <lifetime>6.5</lifetime>
        <min_velocity>1.0</min_velocity>
        <max_velocity>2.8</max_velocity>
        <scale_rate>0.85</scale_rate>
        <rate>26</rate>
        <color_start>0.22 0.20 0.19 0.72</color_start>
        <color_end>0.42 0.44 0.48 0.0</color_end>
        <material>
          <diffuse>0.28 0.27 0.26 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </particle_emitter>
      <particle_emitter name="ember_burst" type="box">
        <pose>0 0 1.2 0 0 0</pose>
        <emitting>true</emitting>
        <size>1.8 1.8 0.8</size>
        <particle_size>0.18 0.18 0.18</particle_size>
        <lifetime>1.6</lifetime>
        <min_velocity>2.0</min_velocity>
        <max_velocity>7.5</max_velocity>
        <rate>85</rate>
        <color_start>1.0 0.78 0.28 1.0</color_start>
        <color_end>0.9 0.22 0.04 0.0</color_end>
        <material>
          <diffuse>1.0 0.65 0.20 1</diffuse>
          <emissive>1.0 0.58 0.12 1</emissive>
        </material>
      </particle_emitter>
    </link>"""
    return _write_model(
        "VfxCinematicBurst",
        "Standalone cinematic layered flame/smoke plume visual effect (no explosive mechanics).",
        body,
    )


def build_marker_pulse() -> Path:
    """Subtle cyan/white visual beacon for autonomous zone marking."""
    body = """    <link name="vfx_link">
      <visual name="ring_inner">
        <pose>0 0 0.06 0 0 0</pose>
        <geometry><cylinder><radius>0.75</radius><length>0.04</length></cylinder></geometry>
        <transparency>0.35</transparency>
        <material>
          <diffuse>0.35 0.82 0.98 1</diffuse>
          <emissive>0.25 0.78 0.96 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="ring_outer">
        <pose>0 0 0.04 0 0 0</pose>
        <geometry><cylinder><radius>1.55</radius><length>0.03</length></cylinder></geometry>
        <transparency>0.70</transparency>
        <material>
          <diffuse>0.40 0.85 1.0 1</diffuse>
          <emissive>0.30 0.76 0.95 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <visual name="beacon_column">
        <pose>0 0 3.0 0 0 0</pose>
        <geometry><cylinder><radius>0.09</radius><length>6.0</length></cylinder></geometry>
        <transparency>0.62</transparency>
        <material>
          <diffuse>0.55 0.90 1.0 1</diffuse>
          <emissive>0.45 0.88 1.0 1</emissive>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>
      <light name="marker_light" type="point">
        <pose>0 0 1.4 0 0 0</pose>
        <diffuse>0.40 0.84 1.0 1</diffuse>
        <specular>0.60 0.92 1.0 1</specular>
        <intensity>5.0</intensity>
        <attenuation><range>14</range><constant>0.5</constant><linear>0.18</linear><quadratic>0.04</quadratic></attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
      <particle_emitter name="marker_motes" type="box">
        <pose>0 0 0.25 0 0 0</pose>
        <emitting>true</emitting>
        <size>1.6 1.6 0.1</size>
        <particle_size>0.11 0.11 0.11</particle_size>
        <lifetime>2.2</lifetime>
        <min_velocity>0.6</min_velocity>
        <max_velocity>1.5</max_velocity>
        <rate>22</rate>
        <color_start>0.45 0.88 1.0 0.9</color_start>
        <color_end>0.75 0.95 1.0 0.0</color_end>
        <material>
          <diffuse>0.45 0.88 1.0 1</diffuse>
          <emissive>0.38 0.84 1.0 1</emissive>
        </material>
      </particle_emitter>
    </link>"""
    return _write_model(
        "VfxMarkerPulse",
        "Visual-only autonomous observation zone marker beacon.",
        body,
    )


def build_mist_plume() -> Path:
    """Rolling atmospheric volumetric mist / smoke bank (standalone visual event)."""
    clouds = [
        ("mist_a", 0.0, 0.0, 1.2, 2.2, 0.56, 0.62, 0.65, 0.68),
        ("mist_b", 1.9, 1.1, 1.6, 2.4, 0.60, 0.66, 0.69, 0.72),
        ("mist_c", -1.8, -0.9, 1.4, 2.1, 0.58, 0.60, 0.63, 0.66),
        ("mist_d", 0.7, -1.6, 2.6, 2.7, 0.68, 0.70, 0.72, 0.75),
        ("mist_e", -0.8, 1.5, 3.1, 2.9, 0.72, 0.72, 0.74, 0.76),
        ("mist_f", 0.2, 0.1, 4.4, 3.3, 0.78, 0.76, 0.78, 0.80),
    ]
    xml = "\n".join(
        f"""      <visual name="{name}">
        <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>
        <geometry><sphere><radius>{r:.2f}</radius></sphere></geometry>
        <transparency>{tr:.2f}</transparency>
        <material>
          <ambient>{cr:.2f} {cg:.2f} {cb:.2f} 1</ambient>
          <diffuse>{cr:.2f} {cg:.2f} {cb:.2f} 1</diffuse>
        </material>
        <cast_shadows>false</cast_shadows>
      </visual>"""
        for name, x, y, z, r, tr, cr, cg, cb in clouds
    )
    body = f"""    <link name="vfx_link">
{xml}
      <particle_emitter name="rolling_mist" type="box">
        <pose>0 0 0.5 0 0 0</pose>
        <emitting>true</emitting>
        <size>5.2 5.2 0.8</size>
        <particle_size>2.6 2.6 2.6</particle_size>
        <lifetime>8.0</lifetime>
        <min_velocity>0.4</min_velocity>
        <max_velocity>1.4</max_velocity>
        <scale_rate>0.55</scale_rate>
        <rate>28</rate>
        <color_start>0.68 0.71 0.75 0.62</color_start>
        <color_end>0.82 0.85 0.88 0.0</color_end>
        <material>
          <diffuse>0.72 0.75 0.78 1</diffuse>
        </material>
      </particle_emitter>
    </link>"""
    return _write_model(
        "VfxMistPlume",
        "Standalone atmospheric rolling mist and layered smoke visual effect.",
        body,
    )


def main() -> None:
    models = [
        build_light_trail(),
        build_impact_flare(),
        build_cinematic_burst(),
        build_marker_pulse(),
        build_mist_plume(),
    ]
    for p in models:
        print("Wrote", p)


if __name__ == "__main__":
    main()
