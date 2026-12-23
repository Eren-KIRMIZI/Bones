"""Procedural mesh primitives and COLLADA (DAE) exporter for Bones assets.

All geometry is authored in metres, Z-up, X-forward (Gazebo / ROS convention).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable, Sequence

Vec3 = tuple[float, float, float]


def _add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a: Vec3) -> Vec3:
    l = math.sqrt(_dot(a, a))
    if l < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / l, a[1] / l, a[2] / l)


def rotate(v: Vec3, euler: Sequence[float]) -> Vec3:
    """Rotate vector by XYZ Euler angles (radians)."""
    rx, ry, rz = euler
    x, y, z = v
    if rx:
        c, s = math.cos(rx), math.sin(rx)
        y, z = y * c - z * s, y * s + z * c
    if ry:
        c, s = math.cos(ry), math.sin(ry)
        x, z = x * c + z * s, -x * s + z * c
    if rz:
        c, s = math.cos(rz), math.sin(rz)
        x, y = x * c - y * s, x * s + y * c
    return (x, y, z)


def transform(v: Vec3, center: Vec3, euler: Sequence[float] = (0.0, 0.0, 0.0)) -> Vec3:
    return _add(rotate(v, euler), center)


def _planar_uv(p: Vec3, n: Vec3, scale: float) -> tuple[float, float]:
    ax, ay, az = abs(n[0]), abs(n[1]), abs(n[2])
    if az >= ax and az >= ay:
        return (p[0] * scale, p[1] * scale)
    if ax >= ay:
        return (p[1] * scale, p[2] * scale)
    return (p[0] * scale, p[2] * scale)


class Mesh:
    """Triangle soup with flat/smooth normals, tiled UVs and material groups."""

    def __init__(self, name: str, uv_scale: float = 2.0):
        self.name = name
        self.uv_scale = uv_scale
        self.verts: list[Vec3] = []
        self.norms: list[Vec3] = []
        self.uvs: list[tuple[float, float]] = []
        self.faces: list[tuple[int, int, int]] = []
        self.mats: list[str] = []
        self.palette: dict[str, tuple[float, float, float]] = {}

    def _push(self, p: Vec3, n: Vec3, uv: tuple[float, float]) -> int:
        i = len(self.verts)
        self.verts.append(p)
        self.norms.append(n)
        self.uvs.append(uv)
        return i

    def tri(
        self,
        p0: Vec3,
        p1: Vec3,
        p2: Vec3,
        uvs: Sequence[tuple[float, float]] | None = None,
        n: Vec3 | None = None,
        mat: str = "base",
    ) -> None:
        if n is None:
            n = _norm(_cross(_sub(p1, p0), _sub(p2, p0)))
        if uvs is None:
            uvs = [_planar_uv(p, n, self.uv_scale) for p in (p0, p1, p2)]
        i0 = self._push(p0, n, uvs[0])
        i1 = self._push(p1, n, uvs[1])
        i2 = self._push(p2, n, uvs[2])
        self.faces.append((i0, i1, i2))
        self.mats.append(mat)

    def quad(
        self,
        p0: Vec3,
        p1: Vec3,
        p2: Vec3,
        p3: Vec3,
        uvs: Sequence[tuple[float, float]] | None = None,
        mat: str = "base",
    ) -> None:
        if uvs is None:
            n = _norm(_cross(_sub(p1, p0), _sub(p2, p0)))
            uvs = [_planar_uv(p, n, self.uv_scale) for p in (p0, p1, p2, p3)]
        self.tri(p0, p1, p2, (uvs[0], uvs[1], uvs[2]), mat=mat)
        self.tri(p0, p2, p3, (uvs[0], uvs[2], uvs[3]), mat=mat)

    def grid_quad(self, corners: Sequence[Vec3], nx: int, ny: int,
                  uv_tile: tuple[float, float] = (1.0, 1.0), mat: str = "base") -> None:
        """Tessellated planar quad with UVs in [0, uv_tile] (for baked decals/slabs)."""
        p00, p10, p11, p01 = corners

        def lerp(a: Vec3, b: Vec3, t: float) -> Vec3:
            return tuple(a[k] * (1 - t) + b[k] * t for k in range(3))

        def point(u: float, v: float) -> Vec3:
            return lerp(lerp(p00, p10, u), lerp(p01, p11, u), v)

        su, sv = uv_tile
        for j in range(ny):
            v0, v1 = j / ny, (j + 1) / ny
            for i in range(nx):
                u0, u1 = i / nx, (i + 1) / nx
                self.quad(
                    point(u0, v0), point(u1, v0), point(u1, v1), point(u0, v1),
                    [(u0 * su, (1 - v0) * sv), (u1 * su, (1 - v0) * sv),
                     (u1 * su, (1 - v1) * sv), (u0 * su, (1 - v1) * sv)],
                    mat=mat,
                )

    def subdivide(self, max_edge: float, max_depth: int = 4) -> None:
        """Split long triangles to allow baked per-face shading detail."""
        for _ in range(max_depth):
            verts, norms, uvs, faces, mats = self.verts, self.norms, self.uvs, self.faces, self.mats
            nv, nn, nu = len(verts), len(norms), len(uvs)
            new_v, new_n, new_u = list(verts), list(norms), list(uvs)
            new_f, new_m = [], []
            split = False
            def mid(i: int, j: int) -> int:
                idx = len(new_v)
                a, b = verts[i], verts[j]
                new_v.append(((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5))
                na, nb = norms[i], norms[j]
                new_n.append(_norm(((na[0] + nb[0]) * 0.5, (na[1] + nb[1]) * 0.5, (na[2] + nb[2]) * 0.5)))
                ua, ub = uvs[i], uvs[j]
                new_u.append(((ua[0] + ub[0]) * 0.5, (ua[1] + ub[1]) * 0.5))
                return idx
            for (i0, i1, i2), mat in zip(faces, mats):
                p0, p1, p2 = verts[i0], verts[i1], verts[i2]
                le = max(math.dist(p0, p1), math.dist(p1, p2), math.dist(p2, p0))
                if le > max_edge:
                    split = True
                    a, b, c = mid(i0, i1), mid(i1, i2), mid(i2, i0)
                    new_f.extend([(i0, a, c), (a, i1, b), (c, b, i2), (a, b, c)])
                    new_m.extend([mat] * 4)
                else:
                    new_f.append((i0, i1, i2))
                    new_m.append(mat)
            self.verts, self.norms, self.uvs = new_v, new_n, new_u
            self.faces, self.mats = new_f, new_m
            if not split:
                break

    def bake_from_image(
        self,
        image,
        prefix: str,
        levels: int = 10,
        wrap: bool = True,
        uv_scale: float = 1.0,
        boost: float = 1.0,
        floor: float = 0.04,
        tint: tuple[float, float, float] = (1.0, 1.0, 1.0),
        rgb: bool = False,
    ) -> None:
        """Quantise sampled PBR albedo into per-face COLLADA material groups.

        Software Ogre2 / VMware SVGA rendering cannot reliably allocate the
        texture pool for SDF `albedo_map` materials, so visual detail is baked
        into discrete Lambert material groups while keeping the same UV layout.
        """
        import numpy as np
        arr = np.asarray(image.convert("RGB"), dtype=np.float32) / 255.0
        h, w, _ = arr.shape
        for fi, (i0, i1, i2) in enumerate(self.faces):
            u = (self.uvs[i0][0] + self.uvs[i1][0] + self.uvs[i2][0]) / 3.0 * uv_scale
            v = (self.uvs[i0][1] + self.uvs[i1][1] + self.uvs[i2][1]) / 3.0 * uv_scale
            if wrap:
                u, v = u % 1.0, v % 1.0
            else:
                u, v = min(max(u, 0.0), 0.9999), min(max(v, 0.0), 0.9999)
            px = min(w - 1, max(0, int(u * w)))
            py = min(h - 1, max(0, int((1.0 - v) * h)))
            sample = np.clip(arr[py, px] * boost, 0.0, 1.0)
            if rgb:
                q = [min(levels - 1, int(c * levels)) for c in sample]
                name = f"{prefix}_{q[0]:02d}{q[1]:02d}{q[2]:02d}"
                color = tuple(
                    min(1.0, floor + (1.0 - floor) * (qi + 0.5) / levels) for qi in q
                )
            else:
                lum = float(0.299 * sample[0] + 0.587 * sample[1] + 0.114 * sample[2])
                qi = min(levels - 1, int(lum * levels))
                name = f"{prefix}_{qi:02d}"
                shade = floor + (1.0 - floor) * (qi + 0.5) / levels
                color = tuple(min(1.0, shade * tint[k]) for k in range(3))
            self.mats[fi] = name
            self.palette[name] = color

    def set_uniform_material(self, mat: str, color: tuple[float, float, float]) -> None:
        """Assign a single material name/colour to every face."""
        self.mats = [mat] * len(self.faces)
        self.palette[mat] = color

    def box(
        self,
        center: Vec3,
        size: Vec3,
        euler: Sequence[float] = (0.0, 0.0, 0.0),
        uv_scale: float | None = None,
    ) -> None:
        s = self.uv_scale if uv_scale is None else uv_scale
        hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
        c = [
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
            (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
        ]
        v = [transform(p, center, euler) for p in c]
        faces = [
            (0, 3, 2, 1), (4, 5, 6, 7),
            (0, 1, 5, 4), (2, 3, 7, 6),
            (1, 2, 6, 5), (3, 0, 4, 7),
        ]
        for a, b, d, e in faces:
            n = rotate(_norm(_cross(_sub(v[b], v[a]), _sub(v[d], v[a]))), (0, 0, 0))
            # Use face-local coordinates for consistent texture scale
            pa, pb, pd, pe = [rotate(_sub(p, center), euler) for p in (v[a], v[b], v[d], v[e])]
            uvs = [_planar_uv(p, n, s) for p in (pa, pb, pd, pe)]
            self.quad(v[a], v[b], v[d], v[e], uvs)

    def beveled_box(
        self,
        center: Vec3,
        size: Vec3,
        bevel: float,
        euler: Sequence[float] = (0.0, 0.0, 0.0),
    ) -> None:
        """Watertight chamfered solid built from 4 octagonal cross-section rings."""
        hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
        b = min(bevel, hx * 0.35, hy * 0.35, hz * 0.35)

        def octagon(x: float, y: float, c: float) -> list[tuple[float, float]]:
            return [
                (-x + c, -y), (x - c, -y), (x, -y + c), (x, y - c),
                (x - c, y), (-x + c, y), (-x, y - c), (-x, -y + c),
            ]

        full = octagon(hx, hy, b)
        inset = octagon(hx - b, hy - b, b * 0.6)
        rings_xy = [inset, full, full, inset]
        zs = [-hz, -hz + b, hz - b, hz]
        rings = [
            [transform((x, y, z), center, euler) for x, y in ring]
            for ring, z in zip(rings_xy, zs)
        ]
        for k in range(3):
            lo, hi = rings[k], rings[k + 1]
            for i in range(8):
                j = (i + 1) % 8
                self.quad(lo[i], lo[j], hi[j], hi[i])
        mid = transform((0, 0, 0), center, euler)
        self._convex_poly(rings[-1], mid)
        self._convex_poly(list(reversed(rings[0])), mid)

    def _convex_poly(self, pts: Sequence[Vec3], center: Vec3) -> None:
        n = _norm(_cross(_sub(pts[1], pts[0]), _sub(pts[2], pts[0])))
        mid = tuple(sum(p[k] for p in pts) / len(pts) for k in range(3))
        if _dot(n, _sub(mid, center)) < 0:
            pts = list(reversed(pts))
        for i in range(1, len(pts) - 1):
            self.tri(pts[0], pts[i], pts[i + 1])

    def _orient_tri(self, pts: Sequence[Vec3], center: Vec3) -> None:
        n = _norm(_cross(_sub(pts[1], pts[0]), _sub(pts[2], pts[0])))
        mid = tuple(sum(p[k] for p in pts) / 3 for k in range(3))
        if _dot(n, _sub(mid, center)) < 0:
            pts = list(reversed(pts))
        self.tri(*pts)

    def _orient_quad(self, pts: Sequence[Vec3], center: Vec3) -> None:
        n = _norm(_cross(_sub(pts[1], pts[0]), _sub(pts[2], pts[0])))
        mid = tuple(sum(p[k] for p in pts) / 4 for k in range(3))
        if _dot(n, _sub(mid, center)) < 0:
            pts = list(reversed(pts))
        self.quad(*pts)

    def extrude(
        self,
        profile: Sequence[tuple[float, float]],
        z0: float,
        z1: float,
        center: Vec3 = (0.0, 0.0, 0.0),
        euler: Sequence[float] = (0.0, 0.0, 0.0),
        top_inset: float = 0.0,
        bottom_inset: float = 0.0,
    ) -> None:
        """Extrude a 2D XY polygon between z0 and z1 with optional taper/inset."""
        npts = len(profile)
        cx = sum(p[0] for p in profile) / npts
        cy = sum(p[1] for p in profile) / npts

        def shrink(inset: float):
            out = []
            for x, y in profile:
                dx, dy = x - cx, y - cy
                d = math.hypot(dx, dy)
                f = max(0.0, (d - inset) / d) if d > 1e-9 else 1.0
                out.append((cx + dx * f, cy + dy * f))
            return out

        bot = shrink(bottom_inset)
        top = shrink(top_inset)
        vb = [transform((x, y, z0), center, euler) for x, y in bot]
        vt = [transform((x, y, z1), center, euler) for x, y in top]
        # Ensure CCW profile (top faces +Z)
        area = sum(profile[i][0] * profile[(i + 1) % npts][1] -
                   profile[(i + 1) % npts][0] * profile[i][1] for i in range(npts))
        if area < 0:
            vb.reverse()
            vt.reverse()
        for i in range(npts):
            j = (i + 1) % npts
            self.quad(vb[i], vb[j], vt[j], vt[i])
        self._convex_poly(vt, transform((cx, cy, (z0 + z1) / 2), center, euler))
        self._convex_poly(list(reversed(vb)), transform((cx, cy, (z0 + z1) / 2), center, euler))

    def cylinder(
        self,
        center: Vec3,
        radius: float,
        height: float,
        segments: int = 24,
        euler: Sequence[float] = (0.0, 0.0, 0.0),
        radius_top: float | None = None,
        caps: bool = True,
        uv_scale: float | None = None,
    ) -> None:
        rt = radius if radius_top is None else radius_top
        s = self.uv_scale if uv_scale is None else uv_scale
        hz = height / 2
        vb, vt = [], []
        for i in range(segments):
            a = 2 * math.pi * i / segments
            ca, sa = math.cos(a), math.sin(a)
            vb.append(transform((radius * ca, radius * sa, -hz), center, euler))
            vt.append(transform((rt * ca, rt * sa, hz), center, euler))
        for i in range(segments):
            j = (i + 1) % segments
            u0 = (2 * math.pi * i / segments) * max(radius, rt) * s
            u1 = (2 * math.pi * (i + 1) / segments) * max(radius, rt) * s
            self.quad(vb[i], vb[j], vt[j], vt[i],
                      [(u0, -hz * s), (u1, -hz * s), (u1, hz * s), (u0, hz * s)])
        if caps:
            cb = transform((0, 0, -hz), center, euler)
            ct = transform((0, 0, hz), center, euler)
            for i in range(segments):
                j = (i + 1) % segments
                self.tri(ct, vt[i], vt[j],
                         [(0, 0), (vt[i][0] * s, vt[i][1] * s), (vt[j][0] * s, vt[j][1] * s)])
                self.tri(cb, vb[j], vb[i],
                         [(0, 0), (vb[j][0] * s, vb[j][1] * s), (vb[i][0] * s, vb[i][1] * s)])

    def ring(
        self,
        center: Vec3,
        r_out: float,
        r_in: float,
        height: float,
        segments: int = 32,
        euler: Sequence[float] = (0.0, 0.0, 0.0),
    ) -> None:
        """Hollow cylinder (annular tube) with wall thickness and top/bottom annuli."""
        hz = height / 2
        s = self.uv_scale
        ob, ot, ib, it = [], [], [], []
        for i in range(segments):
            a = 2 * math.pi * i / segments
            ca, sa = math.cos(a), math.sin(a)
            ob.append(transform((r_out * ca, r_out * sa, -hz), center, euler))
            ot.append(transform((r_out * ca, r_out * sa, hz), center, euler))
            ib.append(transform((r_in * ca, r_in * sa, -hz), center, euler))
            it.append(transform((r_in * ca, r_in * sa, hz), center, euler))
        for i in range(segments):
            j = (i + 1) % segments
            u0 = (2 * math.pi * i / segments) * r_out * s
            u1 = (2 * math.pi * (i + 1) / segments) * r_out * s
            self.quad(ob[i], ob[j], ot[j], ot[i],
                      [(u0, -hz * s), (u1, -hz * s), (u1, hz * s), (u0, hz * s)])
            self.quad(ib[j], ib[i], it[i], it[j])
            self.quad(ot[i], ot[j], it[j], it[i])
            self.quad(ib[i], ib[j], ob[j], ob[i])

    def capsule_strut(
        self,
        p0: Vec3,
        p1: Vec3,
        radius: float,
        segments: int = 10,
    ) -> None:
        """Cylinder between two arbitrary 3D points."""
        d = _sub(p1, p0)
        length = math.sqrt(_dot(d, d))
        if length < 1e-9:
            return
        axis = _norm(d)
        # Build orthonormal basis
        ref = (0.0, 0.0, 1.0) if abs(axis[2]) < 0.9 else (1.0, 0.0, 0.0)
        u = _norm(_cross(ref, axis))
        v = _cross(axis, u)
        ring0, ring1 = [], []
        for i in range(segments):
            a = 2 * math.pi * i / segments
            off = _add(tuple(u[k] * math.cos(a) * radius for k in range(3)),
                       tuple(v[k] * math.sin(a) * radius for k in range(3)))
            ring0.append(_add(p0, off))
            ring1.append(_add(p1, off))
        for i in range(segments):
            j = (i + 1) % segments
            self.quad(ring0[i], ring0[j], ring1[j], ring1[i])

    def hex_bolt(self, center: Vec3, radius: float = 0.005, height: float = 0.004,
                 euler: Sequence[float] = (0.0, 0.0, 0.0)) -> None:
        self.cylinder(center, radius, height, segments=6, euler=euler, caps=True)

    def prop_blade(
        self,
        center: Vec3,
        radius: float,
        root: float,
        chord: float,
        pitch_deg: float,
        angle: float,
        thickness: float = 0.0035,
    ) -> None:
        """Twisted tapered airfoil blade lying along local +X, rotated by `angle` about Z."""
        n_stations = 8
        twist0 = math.radians(pitch_deg)
        twist1 = math.radians(max(4.0, pitch_deg * 0.35))
        upper, lower = [], []
        for i in range(n_stations + 1):
            t = i / n_stations
            r = root + (radius - root) * t
            c = chord * (0.72 + 0.35 * math.sin(math.pi * t) - 0.45 * t * t)
            pitch = twist0 * (1 - t) + twist1 * t
            cp, sp = math.cos(pitch), math.sin(pitch)
            th = thickness * (1.0 - 0.55 * t)
            # Airfoil-ish 4-point section: leading edge, upper camber, trailing, lower
            local_sec = [
                (c * 0.5, 0.0),
                (c * 0.1, th),
                (-c * 0.5, th * 0.25),
                (-c * 0.5, -th * 0.25),
                (c * 0.1, -th * 0.65),
            ]
            up, lo = [], []
            for y_l, z_l in local_sec:
                # rotate chord line by pitch around radial axis (X)
                yy = y_l * cp - z_l * sp
                zz = y_l * sp + z_l * cp
                # rotate station by blade azimuth `angle` about Z
                xr = r * math.cos(angle) - yy * math.sin(angle)
                yr = r * math.sin(angle) + yy * math.cos(angle)
                up.append(transform((xr, yr, zz), center))
                lo.append((xr, yr, zz))
            upper.append(up)
            lower.append(lo)
        m = len(upper[0])
        for i in range(n_stations):
            for k in range(m):
                kn = (k + 1) % m
                self.quad(upper[i][k], upper[i + 1][k], upper[i + 1][kn], upper[i][kn])
                self.quad(lower[i][kn], lower[i + 1][kn], lower[i + 1][k], lower[i][k])
        # caps
        self._convex_poly(upper[0], center)
        self._convex_poly(upper[-1], center)

    def export_dae(self, path: str | Path, material_name: str = "BonesMaterial",
                   default_color: tuple[float, float, float] = (0.5, 0.5, 0.5)) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        name = self.name

        def fmt(vals: Iterable[float]) -> str:
            return " ".join(f"{v:.6f}" for v in vals)

        pos = fmt(c for p in self.verts for c in p)
        nor = fmt(c for n in self.norms for c in n)
        tex = fmt(c for uv in self.uvs for c in uv)

        # Group faces by material; COLLADA <p> lists one index per semantic per
        # corner (VERTEX, NORMAL, TEXCOORD) sharing the same index space.
        groups: dict[str, list[tuple[int, int, int]]] = {}
        for fi, face in enumerate(self.faces):
            mat = self.mats[fi] if fi < len(self.mats) else material_name
            groups.setdefault(mat, []).append(face)
        if not groups:
            groups[material_name] = []

        effects, materials, triangles, bindings = [], [], [], []
        for mat, faces in groups.items():
            color = self.palette.get(mat, default_color if mat == material_name else (0.5, 0.5, 0.5))
            cr, cg, cb = color
            effects.append(f"""    <effect id="{mat}-effect">
      <profile_COMMON><technique sid="common">
        <lambert><diffuse><color>{cr:.4f} {cg:.4f} {cb:.4f} 1</color></diffuse></lambert>
      </technique></profile_COMMON>
    </effect>""")
            materials.append(f"""    <material id="{mat}" name="{mat}">
      <instance_effect url="#{mat}-effect"/>
    </material>""")
            idx = " ".join(str(i) for f in faces for i in f for _ in range(3))
            triangles.append(f"""        <triangles material="{mat}" count="{len(faces)}">
          <input semantic="VERTEX" source="#{name}-vertices" offset="0"/>
          <input semantic="NORMAL" source="#{name}-normals" offset="1"/>
          <input semantic="TEXCOORD" source="#{name}-uvs" offset="2" set="0"/>
          <p>{idx}</p>
        </triangles>""")
            bindings.append(f'              <instance_material symbol="{mat}" target="#{mat}"/>')

        nv, nn, nt = len(self.verts), len(self.norms), len(self.uvs)
        doc = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <contributor><authoring_tool>Bones procedural asset generator</authoring_tool></contributor>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_effects>
{chr(10).join(effects)}
  </library_effects>
  <library_materials>
{chr(10).join(materials)}
  </library_materials>
  <library_geometries>
    <geometry id="{name}-geom" name="{name}">
      <mesh>
        <source id="{name}-positions">
          <float_array id="{name}-positions-array" count="{nv * 3}">{pos}</float_array>
          <technique_common>
            <accessor source="#{name}-positions-array" count="{nv}" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="{name}-normals">
          <float_array id="{name}-normals-array" count="{nn * 3}">{nor}</float_array>
          <technique_common>
            <accessor source="#{name}-normals-array" count="{nn}" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="{name}-uvs">
          <float_array id="{name}-uvs-array" count="{nt * 2}">{tex}</float_array>
          <technique_common>
            <accessor source="#{name}-uvs-array" count="{nt}" stride="2">
              <param name="S" type="float"/><param name="T" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="{name}-vertices">
          <input semantic="POSITION" source="#{name}-positions"/>
        </vertices>
{chr(10).join(triangles)}
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="{name}" name="{name}" type="NODE">
        <instance_geometry url="#{name}-geom">
          <bind_material>
            <technique_common>
{chr(10).join(bindings)}
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
        path.write_text(doc, encoding="utf-8")
        return path
