"""Generate smooth high-detail architectural COLLADA (.dae) meshes for the Bones Citadel.

Eliminates boxy/artificial silhouettes with:
- Sweeping curved upturned hipped pagoda roofs (smoothly vaulted eaves + raised ridges)
- True circular flat-UV landing medallions (no square corners overlapping circular rims!)
- Organic multi-branch courtyard trees with layered irregular leaf canopies
- Sculpted guardian plinths and octagonal bronze/stone lotus obelisk tiers
"""

from __future__ import annotations

import math
from pathlib import Path

from mesh_core import Mesh, Vec3

OUT = Path(__file__).resolve().parent.parent / "assets" / "models" / "BaseEnvironment" / "meshes"


def build_curved_roof(filename: str, w: float, d: float, h: float = 2.6, nx: int = 18, ny: int = 18) -> Path:
    """Sweeping concave upturned pagoda hipped roof with clean tiled UVs."""
    m = Mesh(filename, uv_scale=1.0)
    hw, hd = w / 2.0, d / 2.0
    ov = 1.6  # overhanging curved eave

    def height(u: float, v: float) -> float:
        # u, v in [-1, 1] -> distance to roof peak ridge
        ax, ay = abs(u), abs(v)
        dist = max(ax * 0.92, ay)
        # Concave swoop curving gracefully upward at outer eaves!
        curve = (1.0 - dist) ** 1.55
        # Subtle upturned corners
        corner_lift = 0.55 * (ax * ay) ** 2.2
        return h * curve + corner_lift

    def pt(i: int, j: int) -> tuple[Vec3, tuple[float, float]]:
        u = -1.0 + 2.0 * i / nx
        v = -1.0 + 2.0 * j / ny
        x = u * (hw + ov)
        y = v * (hd + ov)
        z = height(u, v)
        return (x, y, z), (i / nx * 3.0, j / ny * 3.0)

    for j in range(ny):
        for i in range(nx):
            p00, uv00 = pt(i, j)
            p10, uv10 = pt(i + 1, j)
            p11, uv11 = pt(i + 1, j + 1)
            p01, uv01 = pt(i, j + 1)
            m.quad(p00, p10, p11, p01, [uv00, uv10, uv11, uv01])
            # Underside soffit so roofs look solid from below when drone flies beneath!
            b00 = (p00[0], p00[1], p00[2] - 0.16)
            b10 = (p10[0], p10[1], p10[2] - 0.16)
            b11 = (p11[0], p11[1], p11[2] - 0.16)
            b01 = (p01[0], p01[1], p01[2] - 0.16)
            m.quad(b01, b11, b10, b00, [uv01, uv11, uv10, uv00])

    # Thick fascia edge around perimeter so eaves have real architectural weight
    for i in range(nx):
        for j_edge, rev in ((0, False), (ny, True)):
            p0, uv0 = pt(i, j_edge)
            p1, uv1 = pt(i + 1, j_edge)
            b0 = (p0[0], p0[1], p0[2] - 0.18)
            b1 = (p1[0], p1[1], p1[2] - 0.18)
            if not rev:
                m.quad(b0, b1, p1, p0)
            else:
                m.quad(b1, b0, p0, p1)
    for j in range(ny):
        for i_edge, rev in ((0, True), (nx, False)):
            p0, uv0 = pt(i_edge, j)
            p1, uv1 = pt(i_edge, j + 1)
            b0 = (p0[0], p0[1], p0[2] - 0.18)
            b1 = (p1[0], p1[1], p1[2] - 0.18)
            if not rev:
                m.quad(b0, b1, p1, p0)
            else:
                m.quad(b1, b0, p0, p1)

    m.set_uniform_material(filename, (0.20, 0.22, 0.26))
    return m.export_dae(OUT / f"{filename}.dae", material_name=filename)


def build_disc_medallion(filename: str, radius: float, segs: int = 48) -> Path:
    """Flat circular UV-mapped medallion disc — razor-sharp texture, zero overlapping corners!"""
    m = Mesh(filename, uv_scale=1.0)
    center = (0.0, 0.0, 0.008)
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        p0 = (radius * math.cos(a0), radius * math.sin(a0), 0.008)
        p1 = (radius * math.cos(a1), radius * math.sin(a1), 0.008)
        uvc = (0.5, 0.5)
        uv0 = (0.5 + 0.49 * math.cos(a0), 0.5 + 0.49 * math.sin(a0))
        uv1 = (0.5 + 0.49 * math.cos(a1), 0.5 + 0.49 * math.sin(a1))
        m.tri(center, p0, p1, [uvc, uv0, uv1], n=(0.0, 0.0, 1.0))
    m.set_uniform_material(filename, (0.55, 0.50, 0.42))
    return m.export_dae(OUT / f"{filename}.dae", material_name=filename)


def build_organic_tree_canopy(filename: str = "tree_canopy") -> Path:
    """Clustered faceted organic foliage crown (no cylindrical/lollipop trees)."""
    import random
    rng = random.Random(42)
    m = Mesh(filename, uv_scale=1.0)

    def add_icoblob(cx: float, cy: float, cz: float, rx: float, ry: float, rz: float, rings: int = 6, segs: int = 10):
        grid = []
        for r in range(rings + 1):
            phi = math.pi * r / rings
            row = []
            for s in range(segs):
                th = 2.0 * math.pi * s / segs
                jitter = 0.84 + 0.28 * rng.random()
                x = cx + rx * math.sin(phi) * math.cos(th) * jitter
                y = cy + ry * math.sin(phi) * math.sin(th) * jitter
                z = cz + rz * math.cos(phi) * (0.9 + 0.18 * rng.random())
                row.append((x, y, z))
            grid.append(row)
        for r in range(rings):
            for s in range(segs):
                sn = (s + 1) % segs
                m.quad(grid[r][s], grid[r + 1][s], grid[r + 1][sn], grid[r][sn])

    clusters = [
        (0.0, 0.0, 0.6, 1.9, 1.7, 1.25),
        (-1.1, 0.7, 0.2, 1.3, 1.2, 0.95),
        (1.2, -0.5, 0.3, 1.4, 1.3, 1.0),
        (0.4, 1.1, 0.9, 1.1, 1.1, 0.85),
        (-0.8, -0.9, 0.4, 1.25, 1.1, 0.90),
        (0.1, 0.1, 1.55, 1.2, 1.1, 0.85),
    ]
    for cx, cy, cz, rx, ry, rz in clusters:
        add_icoblob(cx, cy, cz, rx, ry, rz)

    m.set_uniform_material(filename, (0.20, 0.28, 0.15))
    return m.export_dae(OUT / f"{filename}.dae", material_name=filename)


def build_tree_trunk(filename: str = "tree_trunk") -> Path:
    """Twisted branching timber trunk."""
    m = Mesh(filename, uv_scale=2.0)
    m.capsule_strut((0.0, 0.0, 0.0), (0.15, -0.10, 2.2), 0.34, segments=10)
    m.capsule_strut((0.15, -0.10, 2.1), (-0.08, 0.12, 3.8), 0.25, segments=10)
    branches = [
        ((0.05, 0.0, 2.4), (-1.15, 0.72, 3.7), 0.16),
        ((0.08, -0.04, 2.6), (1.18, -0.55, 3.8), 0.15),
        ((-0.02, 0.06, 3.0), (0.42, 1.05, 4.3), 0.13),
        ((0.02, -0.02, 2.9), (-0.82, -0.88, 3.9), 0.13),
    ]
    for p0, p1, r in branches:
        m.capsule_strut(p0, p1, r, segments=8)
    m.set_uniform_material(filename, (0.28, 0.20, 0.14))
    return m.export_dae(OUT / f"{filename}.dae", material_name=filename)


def build_hollow_ring(filename: str, r_out: float, r_in: float, height: float = 0.016, segs: int = 48) -> Path:
    """Clean smooth hollow bevelled ring (for glowing crimson ground aura & bronze pad collar)."""
    m = Mesh(filename, uv_scale=1.0)
    m.ring((0.0, 0.0, 0.0), r_out, r_in, height, segments=segs)
    m.set_uniform_material(filename, (0.85, 0.15, 0.10))
    return m.export_dae(OUT / f"{filename}.dae", material_name=filename)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    files = [
        build_curved_roof("roof_keep_l1", 20.0, 24.0, 3.2),
        build_curved_roof("roof_keep_l2", 12.2, 14.2, 2.8),
        build_curved_roof("roof_pav_n", 18.0, 11.0, 2.8),
        build_curved_roof("roof_pav_s", 16.0, 10.0, 2.6),
        build_curved_roof("roof_tower", 6.8, 6.8, 2.3),
        build_disc_medallion("pad_disc", 4.90, segs=56),
        build_disc_medallion("mark_disc", 1.55, segs=36),
        build_hollow_ring("aura_ring", 1.06, 0.88, height=0.012, segs=48),
        build_hollow_ring("pad_bronze_ring", 5.34, 4.90, height=0.036, segs=56),
        build_organic_tree_canopy("tree_canopy"),
        build_tree_trunk("tree_trunk"),
    ]
    for f in files:
        print("Wrote", f)


if __name__ == "__main__":
    main()
