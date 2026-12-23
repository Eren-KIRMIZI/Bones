"""Procedural PBR texture synthesis for Bones (palette: matte black, anthracite,
dark metal, pale grey, dirty white; overcast cold daylight)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_REG = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def _font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REG, size)


def fbm(size: int, octaves: int = 5, base: int = 4, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((size, size), dtype=np.float32)
    amp = 1.0
    total = 0.0
    for o in range(octaves):
        grid = max(2, base * (2 ** o))
        small = rng.random((grid, grid), dtype=np.float32)
        img = Image.fromarray((small * 255).astype(np.uint8), "L")
        img = img.resize((size, size), Image.Resampling.BICUBIC)
        out += (np.asarray(img, dtype=np.float32) / 255.0) * amp
        total += amp
        amp *= 0.5
    return out / total


def height_to_normal(height: np.ndarray, strength: float = 2.0) -> np.ndarray:
    gy, gx = np.gradient(height.astype(np.float32))
    nx = -gx * strength
    ny = -gy * strength
    nz = np.ones_like(nx)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    return np.stack([(nx * inv * 0.5 + 0.5), (ny * inv * 0.5 + 0.5), (nz * inv * 0.5 + 0.5)], axis=-1)


def save_rgb(arr: np.ndarray, path: Path) -> None:
    arr = np.clip(arr, 0.0, 1.0)
    Image.fromarray((arr * 255).astype(np.uint8), "RGB").save(path, optimize=True)


def save_gray(arr: np.ndarray, path: Path) -> None:
    arr = np.clip(arr, 0.0, 1.0)
    Image.fromarray((arr * 255).astype(np.uint8), "L").save(path, optimize=True)


def tinted(base: np.ndarray, tint: tuple[float, float, float]) -> np.ndarray:
    return np.clip(base[..., None] * np.array(tint, dtype=np.float32), 0, 1)


def make_carbon_fiber(out: Path, size: int = 512) -> None:
    """2x2 twill weave carbon fibre with anisotropic sheen and subtle normal."""
    yy, xx = np.mgrid[0:size, 0:size]
    tile = 16
    u = (xx // tile) % 4
    v = (yy // tile) % 4
    # 2x2 twill: warp on top when (u - v) mod 4 in {0,1}
    warp = ((u - v) % 4) < 2
    fu = (xx % tile) / tile
    fv = (yy % tile) / tile
    yarn_u = np.sin(np.pi * fu) ** 0.6
    yarn_v = np.sin(np.pi * fv) ** 0.6
    threads = np.where(warp, yarn_u, yarn_v)
    micro = fbm(size, 4, 16, seed=11)
    albedo = 0.030 + 0.055 * threads + 0.012 * micro
    albedo = tinted(albedo, (0.94, 0.97, 1.03))
    # Fine strand lines along yarn direction
    strand = np.where(warp, np.sin(2 * np.pi * fv * 4), np.sin(2 * np.pi * fu * 4))
    height = 0.55 * threads + 0.12 * strand + 0.08 * micro
    rough = 0.30 + 0.16 * (1 - threads) + 0.06 * micro
    save_rgb(albedo, out / "carbon_fiber_albedo.png")
    save_rgb(height_to_normal(height, 2.6), out / "carbon_fiber_normal.png")
    save_gray(rough, out / "carbon_fiber_roughness.png")


def make_antrasite(out: Path, size: int = 512) -> None:
    """Matte anthracite composite shell: fine grain, micro-scratches, light wear."""
    rng = np.random.default_rng(23)
    grain = fbm(size, 5, 8, seed=23)
    fine = rng.normal(0, 0.008, (size, size)).astype(np.float32)
    albedo = 0.055 + 0.032 * grain + fine
    tint = np.ones((size, size, 3), dtype=np.float32)
    tint[..., 0] *= 0.95
    tint[..., 1] *= 0.98
    tint[..., 2] *= 1.04
    albedo = np.clip(albedo[..., None] * tint, 0, 1)

    # Subtle scratches drawn with PIL
    scratch = Image.new("L", (size, size), 0)
    d = ImageDraw.Draw(scratch)
    for _ in range(110):
        x0, y0 = rng.integers(0, size, 2)
        length = rng.integers(14, 110)
        angle = rng.uniform(-0.35, 0.35) + (0.0 if rng.random() < 0.7 else math.pi / 2)
        x1 = int(x0 + math.cos(angle) * length)
        y1 = int(y0 + math.sin(angle) * length)
        d.line((x0, y0, x1, y1), fill=int(rng.integers(18, 70)), width=1)
    sc = np.asarray(scratch.filter(ImageFilter.GaussianBlur(0.5)), dtype=np.float32) / 255.0
    albedo = np.clip(albedo + sc[..., None] * 0.045, 0, 1)
    height = 0.5 * grain + 0.08 * fine * 20 - 0.35 * sc
    rough = 0.60 + 0.18 * grain + 0.08 * sc
    save_rgb(albedo, out / "antrasite_albedo.png")
    save_rgb(height_to_normal(height, 1.1), out / "antrasite_normal.png")
    save_gray(rough, out / "antrasite_roughness.png")


def make_dark_metal(out: Path, size: int = 512) -> None:
    rng = np.random.default_rng(31)
    yy = np.arange(size, dtype=np.float32)[:, None]
    brush = np.sin(yy * 1.7 + rng.uniform(0, 6, (size, 1))) * 0.008
    brush = brush + rng.normal(0, 0.004, (size, size)).astype(np.float32)
    mottle = fbm(size, 4, 6, seed=31)
    v = 0.105 + 0.045 * mottle + brush
    albedo = tinted(v, (0.94, 0.96, 1.02))
    height = 0.5 * mottle + brush * 18
    rough = 0.30 + 0.20 * mottle
    save_rgb(albedo, out / "dark_metal_albedo.png")
    save_rgb(height_to_normal(height, 0.9), out / "dark_metal_normal.png")
    save_gray(rough, out / "dark_metal_roughness.png")


def make_matte_black(out: Path, size: int = 256) -> None:
    rng = np.random.default_rng(41)
    grain = fbm(size, 4, 16, seed=41) + rng.normal(0, 0.006, (size, size))
    albedo = tinted(np.clip(0.022 + 0.018 * grain, 0, 1), (0.98, 0.99, 1.02))
    save_rgb(albedo, out / "matte_black_albedo.png")
    save_gray(np.clip(0.72 + 0.16 * grain, 0, 1), out / "matte_black_roughness.png")


def make_wet_concrete(out: Path, size: int = 1024) -> None:
    rng = np.random.default_rng(51)
    macro = fbm(size, 5, 4, seed=51)
    fine = rng.normal(0, 0.012, (size, size)).astype(np.float32)
    # Slab expansion joints
    yy, xx = np.mgrid[0:size, 0:size]
    joint = ((xx % 256) < 3) | ((yy % 256) < 3)
    # Wet patches
    wet = np.clip((fbm(size, 4, 3, seed=52) - 0.46) * 3.2, 0, 1)
    # Oil / grime stains
    oil = np.clip((fbm(size, 4, 6, seed=53) - 0.66) * 4.0, 0, 1)
    v = 0.115 + 0.065 * macro + fine - oil * 0.055 - wet * 0.030 - joint * 0.055
    albedo = tinted(v, (0.94, 0.97, 1.03))
    height = 0.5 * macro + fine * 8 - joint * 0.55
    rough = np.clip(0.80 - wet * 0.66 - oil * 0.25 + fine * 2, 0.09, 0.92)
    save_rgb(albedo, out / "concrete_wet_albedo.png")
    save_rgb(height_to_normal(height, 1.6), out / "concrete_wet_normal.png")
    save_gray(rough, out / "concrete_wet_roughness.png")


def make_wet_asphalt(out: Path, size: int = 512) -> None:
    rng = np.random.default_rng(61)
    agg = fbm(size, 4, 24, seed=61) + rng.normal(0, 0.02, (size, size))
    wet = np.clip((fbm(size, 4, 3, seed=62) - 0.5) * 3.0, 0, 1)
    v = 0.065 + 0.035 * agg - wet * 0.022
    save_rgb(tinted(v, (0.95, 0.98, 1.04)), out / "asphalt_wet_albedo.png")
    save_gray(np.clip(0.78 - wet * 0.58, 0.12, 0.90), out / "asphalt_wet_roughness.png")


def make_brutalist_concrete(out: Path, size: int = 512) -> None:
    rng = np.random.default_rng(71)
    macro = fbm(size, 5, 4, seed=71)
    fine = rng.normal(0, 0.012, (size, size))
    yy, xx = np.mgrid[0:size, 0:size]
    # Vertical formwork panels and horizontal pour seams
    seam_v = ((xx % 128) < 3) | ((xx % 128) > 125)
    seam_h = ((yy % 256) < 3)
    # Tie-rod holes
    holes = (((xx + 64) % 128 - 64) ** 2 + ((yy + 128) % 256 - 128) ** 2) < 25
    streaks = np.clip((fbm(size, 3, 10, seed=72) - 0.55) * 2.5, 0, 1) * (1 - yy / size)
    v = 0.17 + 0.07 * macro + fine - seam_v * 0.045 - seam_h * 0.04 - holes * 0.09 - streaks * 0.03
    albedo = tinted(v, (0.96, 0.98, 1.02))
    height = 0.5 * macro + fine * 5 - seam_v * 0.35 - seam_h * 0.3 - holes * 0.8
    save_rgb(albedo, out / "brutalist_concrete_albedo.png")
    save_rgb(height_to_normal(height, 1.5), out / "brutalist_concrete_normal.png")


def make_corrugated_metal(out: Path, size: int = 512) -> None:
    rng = np.random.default_rng(81)
    xx = np.arange(size, dtype=np.float32)[None, :]
    ribs = 0.5 + 0.5 * np.cos(2 * np.pi * xx / 32.0)
    mottle = fbm(size, 4, 6, seed=81)
    rust = np.clip((fbm(size, 4, 8, seed=82) - 0.68) * 4.0, 0, 1)
    v = 0.070 + 0.040 * ribs + 0.025 * mottle
    albedo = tinted(v, (0.95, 0.98, 1.03))
    albedo[..., 0] += rust * 0.06
    albedo[..., 1] += rust * 0.022
    save_rgb(albedo, out / "corrugated_metal_albedo.png")
    save_rgb(height_to_normal(0.8 * ribs + 0.15 * mottle, 3.0), out / "corrugated_metal_normal.png")
    save_gray(np.clip(0.40 + 0.18 * mottle + 0.3 * rust, 0, 1), out / "corrugated_metal_roughness.png")


def make_terrain(out: Path, size: int = 512) -> None:
    rng = np.random.default_rng(91)
    gravel = fbm(size, 5, 12, seed=91) + rng.normal(0, 0.02, (size, size))
    dry = np.clip((fbm(size, 4, 5, seed=92) - 0.52) * 3.0, 0, 1)
    base = tinted(0.085 + 0.05 * gravel, (0.95, 0.97, 0.94))
    grass = np.array([0.095, 0.105, 0.075], dtype=np.float32)
    albedo = base * (1 - 0.45 * dry[..., None]) + grass * (0.45 * dry[..., None])
    save_rgb(albedo, out / "terrain_gravel_albedo.png")
    save_gray(np.clip(0.82 + 0.08 * gravel, 0, 1), out / "terrain_gravel_roughness.png")


def make_hazard(out: Path, size: int = 256) -> None:
    yy, xx = np.mgrid[0:size, 0:size]
    stripe = (((xx + yy) // 32) % 2) == 0
    grime = fbm(size, 4, 8, seed=101)
    a = np.where(stripe, 0.48, 0.055) + (grime - 0.5) * 0.08
    save_rgb(tinted(a, (0.98, 0.98, 0.96)), out / "hazard_stripe_albedo.png")


def make_bones_decal(out: Path) -> None:
    """Top-deck plate with small crisp white BONES marking and serial stencil."""
    w, h = 1024, 512
    img = Image.new("RGB", (w, h), (15, 17, 20))
    d = ImageDraw.Draw(img)
    # Subtle panel border
    d.rectangle((18, 18, w - 18, h - 18), outline=(38, 42, 47), width=2)
    # Signature geometric mark (angular B / wing symbol)
    d.polygon([(88, 118), (132, 92), (178, 92), (150, 136), (188, 158),
               (150, 190), (178, 234), (132, 234), (88, 208), (112, 170)],
              outline=(208, 214, 220), width=4)
    d.line((108, 163, 148, 163), fill=(208, 214, 220), width=4)
    # BONES lettering (restrained, small)
    d.text((228, 104), "BONES", font=_font(86, True), fill=(218, 224, 230))
    d.text((232, 214), "BN-01  //  TACTICAL SURVEY UAV", font=_font(26, False), fill=(128, 138, 148))
    d.text((232, 258), "SN 26-0173   •   MTOW 14.5 KG", font=_font(22, False), fill=(105, 114, 124))
    d.line((232, 312, 900, 312), fill=(52, 57, 63), width=2)
    d.text((232, 334), "PROPERTY OF BONES SYSTEMS  /  AUTONOMOUS OBSERVATION",
           font=_font(18, False), fill=(88, 96, 105))
    # Small warning/caution stencil
    d.rectangle((790, 92, 946, 134), outline=(130, 138, 146), width=2)
    d.text((804, 102), "CAUTION  ROTOR", font=_font(15, True), fill=(130, 138, 146))
    # Micro scratches
    rng = np.random.default_rng(7)
    for _ in range(90):
        x0, y0 = rng.integers(0, w, 2)
        d.line((x0, y0, x0 + rng.integers(10, 70), y0 + rng.integers(-4, 5)),
               fill=(34, 37, 41), width=1)
    img.save(out / "bones_decal.png", optimize=True)


def make_pad_surface(out: Path, label: str = "PAD-01") -> None:
    size = 1024
    rng = np.random.default_rng(111)
    macro = fbm(size, 5, 6, seed=111)
    fine = rng.normal(0, 0.015, (size, size))
    yy, xx = np.mgrid[0:size, 0:size]
    r = np.sqrt((xx - size / 2) ** 2 + (yy - size / 2) ** 2) / (size / 2)
    base = tinted(0.10 + 0.05 * macro + fine, (0.93, 0.96, 1.02))
    # Concentric rings / hazard perimeter
    ring_outer = (r > 0.84) & (r < 0.90)
    ring_inner = (r > 0.62) & (r < 0.64)
    base = np.where(ring_outer[..., None],
                    np.array([0.38, 0.40, 0.42], dtype=np.float32), base)
    base = np.where(ring_inner[..., None],
                    np.array([0.26, 0.28, 0.30], dtype=np.float32), base)
    img = Image.fromarray((np.clip(base, 0, 1) * 255).astype(np.uint8), "RGB")
    d = ImageDraw.Draw(img)
    c = size // 2
    # Brutalist "H" landing mark with thin lines
    d.rectangle((c - 150, c - 190, c - 110, c + 190), fill=(168, 174, 180))
    d.rectangle((c + 110, c - 190, c + 150, c + 190), fill=(168, 174, 180))
    d.rectangle((c - 110, c - 20, c + 110, c + 20), fill=(168, 174, 180))
    d.text((c - 170, c + 225), label, font=_font(38, True), fill=(140, 148, 156))
    d.text((c - 120, c - 285), "BONES", font=_font(30, True), fill=(115, 124, 132))
    # Grime over paint
    arr = np.asarray(img, dtype=np.float32) / 255.0
    arr *= (0.82 + 0.25 * macro[..., None])
    Image.fromarray((np.clip(arr, 0, 1) * 255).astype(np.uint8), "RGB").save(
        out / f"pad_surface_{label.lower()}.png", optimize=True)


def make_mark_decal(out: Path) -> None:
    size = 512
    img = Image.new("RGB", (size, size), (26, 29, 33))
    d = ImageDraw.Draw(img)
    c = size // 2
    d.ellipse((44, 44, size - 44, size - 44), outline=(150, 158, 166), width=5)
    d.ellipse((76, 76, size - 76, size - 76), outline=(70, 76, 82), width=2)
    for a in range(0, 360, 45):
        rad = math.radians(a)
        x0, y0 = c + 110 * math.cos(rad), c + 110 * math.sin(rad)
        x1, y1 = c + 135 * math.cos(rad), c + 135 * math.sin(rad)
        d.line((x0, y0, x1, y1), fill=(130, 138, 146), width=3)
    d.line((c - 30, c, c + 30, c), fill=(155, 162, 170), width=3)
    d.line((c, c - 30, c, c + 30), fill=(155, 162, 170), width=3)
    d.text((c - 66, c + 158), "MARK ZONE", font=_font(22, True), fill=(128, 136, 144))
    arr = np.asarray(img, dtype=np.float32) / 255.0
    arr *= (0.82 + 0.3 * fbm(size, 4, 8, seed=121)[..., None])
    Image.fromarray((np.clip(arr, 0, 1) * 255).astype(np.uint8), "RGB").save(
        out / "mark_zone_decal.png", optimize=True)


def make_glass(out: Path) -> None:
    size = 256
    v = np.zeros((size, size, 3), dtype=np.float32)
    v[..., 0] = 0.012
    v[..., 1] = 0.016
    v[..., 2] = 0.023
    save_rgb(v, out / "optical_glass_albedo.png")


def generate_all(out: Path) -> list[str]:
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    make_carbon_fiber(out)
    make_antrasite(out)
    make_dark_metal(out)
    make_matte_black(out)
    make_wet_concrete(out)
    make_wet_asphalt(out)
    make_brutalist_concrete(out)
    make_corrugated_metal(out)
    make_terrain(out)
    make_hazard(out)
    make_bones_decal(out)
    make_pad_surface(out, "PAD-01")
    make_pad_surface(out, "PAD-02")
    make_mark_decal(out)
    make_glass(out)
    return sorted(p.name for p in out.glob("*.png"))


if __name__ == "__main__":
    files = generate_all(Path(__file__).resolve().parent.parent / "assets" / "textures")
    print(f"Generated {len(files)} textures")
