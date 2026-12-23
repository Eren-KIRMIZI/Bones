"""HD 1024x1024 procedural PBR texture suite (albedo + normal + roughness)
for the Bones Citadel Courtyard & Imperial UAV.

Designed for cinematic depth and natural weathering under OGRE 1 / OGRE 2.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

OUT = Path(__file__).resolve().parent.parent / "assets" / "textures"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_REG = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def _font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REG, size)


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


def height_to_normal(h: np.ndarray, strength: float = 2.4) -> np.ndarray:
    gy, gx = np.gradient(h.astype(np.float32))
    nx, ny = -gx * strength, -gy * strength
    nz = np.ones_like(nx)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    return np.stack([nx * inv * 0.5 + 0.5, ny * inv * 0.5 + 0.5, nz * inv * 0.5 + 0.5], axis=-1)


def save_rgb(arr: np.ndarray, name: str) -> None:
    Image.fromarray((np.clip(arr, 0.0, 1.0) * 255).astype(np.uint8), "RGB").save(OUT / name, optimize=True)


def save_gray(arr: np.ndarray, name: str) -> None:
    Image.fromarray((np.clip(arr, 0.0, 1.0) * 255).astype(np.uint8), "L").save(OUT / name, optimize=True)


def make_citadel_stone(size: int = 1024) -> None:
    """HD weathered limestone ashlar masonry with bevelled block relief, cracks, and grime."""
    rng = np.random.default_rng(101)
    yy, xx = np.mgrid[0:size, 0:size]
    bh, bw = 64, 128
    row = yy // bh
    offset = (row % 2) * (bw // 2)
    bx = (xx + offset) % bw
    by = yy % bh
    mortar_d = np.minimum(np.minimum(bx, bw - bx), np.minimum(by, bh - by)).astype(np.float32)
    bevel = np.clip(mortar_d / 8.0, 0.0, 1.0)
    mortar = mortar_d < 3.0

    col_id = (xx + offset) // bw
    block_hash = ((row * 73 + col_id * 151) % 37) / 37.0
    macro = fbm(size, 5, 6, seed=102)
    micro = fbm(size, 4, 32, seed=104)
    streaks = np.clip(fbm(size, 3, 8, seed=103) - 0.50, 0, 1) * (1.0 - yy / size * 0.5)
    moss = np.clip((fbm(size, 4, 6, seed=105) - 0.68) * 3.2, 0, 1) * (yy / size)

    # Richer cinematic contrast between dark mortar crevices & warm weathered stone faces
    base = 0.34 + 0.16 * block_hash + 0.15 * macro + 0.07 * micro - 0.15 * streaks
    base *= 0.68 + 0.32 * bevel
    base = np.where(mortar, 0.13 + 0.04 * micro, base)

    r = base * 1.08 - moss * 0.10
    g = base * 0.99 - moss * 0.02
    b = base * 0.84 - moss * 0.08
    rgb = np.stack([r, g, b], axis=-1) + rng.normal(0, 0.012, (size, size, 3)).astype(np.float32)
    save_rgb(rgb, "citadel_stone_albedo.png")

    h = 0.55 * bevel + 0.25 * macro + 0.20 * micro - np.where(mortar, 0.5, 0.0)
    save_rgb(height_to_normal(h, 3.2), "citadel_stone_normal.png")
    save_gray(np.clip(0.84 - 0.12 * block_hash + 0.10 * mortar, 0.55, 0.96), "citadel_stone_roughness.png")


def make_citadel_ground(size: int = 1024) -> None:
    """HD packed courtyard stone/sand earth with inlaid faint flagstone variation."""
    rng = np.random.default_rng(111)
    macro = fbm(size, 5, 5, seed=111)
    mid = fbm(size, 4, 14, seed=114)
    fine = fbm(size, 4, 40, seed=112)
    moss = np.clip((fbm(size, 4, 5, seed=113) - 0.62) * 3.0, 0, 1)
    pebble = rng.normal(0, 0.016, (size, size)).astype(np.float32)

    r = 0.38 + 0.16 * macro + 0.06 * mid + 0.04 * fine - 0.12 * moss + pebble
    g = 0.32 + 0.13 * macro + 0.05 * mid + 0.04 * fine - 0.04 * moss + pebble
    b = 0.24 + 0.10 * macro + 0.04 * mid + 0.03 * fine - 0.07 * moss + pebble
    save_rgb(np.stack([r, g, b], axis=-1), "citadel_ground_albedo.png")
    save_rgb(height_to_normal(0.45 * macro + 0.30 * mid + 0.25 * fine, 2.0), "citadel_ground_normal.png")


def make_citadel_slate(size: int = 1024) -> None:
    """HD dark charcoal-indigo curved barrel roof tiles."""
    yy, xx = np.mgrid[0:size, 0:size]
    ridge = 0.5 + 0.5 * np.cos(2 * np.pi * xx / 32.0)
    overlap = (yy % 48) / 48.0
    course = ((yy % 48) < 5).astype(np.float32)
    noise = fbm(size, 4, 10, seed=121)
    v = 0.13 + 0.10 * (ridge ** 0.75) + 0.04 * overlap + 0.04 * noise - 0.07 * course
    save_rgb(np.stack([v * 0.92, v * 0.98, v * 1.18], axis=-1), "citadel_slate_albedo.png")
    h = 0.70 * ridge + 0.20 * overlap + 0.10 * noise - 0.35 * course
    save_rgb(height_to_normal(h, 3.8), "citadel_slate_normal.png")


def make_citadel_wood(size: int = 1024) -> None:
    """HD weathered dark cedar timber planks with deep wood grain."""
    yy, xx = np.mgrid[0:size, 0:size]
    grain = fbm(size, 5, 10, seed=131)
    plank = ((xx % 96) < 4).astype(np.float32)
    ring = 0.5 + 0.5 * np.sin(xx * 0.26 + grain * 7.0)
    fine = fbm(size, 4, 32, seed=132)
    v = 0.22 + 0.12 * grain + 0.06 * ring + 0.04 * fine - 0.11 * plank
    save_rgb(np.stack([v * 1.24, v * 0.88, v * 0.60], axis=-1), "citadel_wood_albedo.png")
    save_rgb(height_to_normal(0.45 * ring + 0.35 * grain - 0.45 * plank, 2.5), "citadel_wood_normal.png")


def make_citadel_relief(size: int = 1024) -> None:
    """HD carved stone imperial ramp relief with beveled key borders and medallions."""
    img = Image.new("RGB", (size, size), (118, 104, 84))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, size - 1, size - 1), outline=(58, 50, 38), width=32)
    d.rectangle((54, 16, size - 54, size - 16), outline=(196, 174, 128), width=14)
    d.rectangle((80, 36, size - 80, size - 36), outline=(82, 70, 52), width=6)
    for y in range(128, size, 256):
        cx = size // 2
        d.polygon([(cx, y - 96), (cx + 235, y), (cx, y + 96), (cx - 235, y)],
                  outline=(206, 182, 132), width=14, fill=(92, 80, 62))
        d.polygon([(cx, y - 56), (cx + 135, y), (cx, y + 56), (cx - 135, y)],
                  outline=(176, 152, 104), width=8, fill=(134, 118, 92))
        d.ellipse((cx - 28, y - 28, cx + 28, y + 28), fill=(208, 182, 126), outline=(72, 60, 44), width=5)
    arr = np.asarray(img, dtype=np.float32) / 255.0
    g = fbm(size, 4, 18, seed=141)[..., None]
    save_rgb(arr * (0.82 + 0.30 * g), "citadel_relief_albedo.png")


def make_citadel_banner(size: int = 512) -> None:
    """HD deep crimson silk banner with ornate gold crest and woven grain."""
    img = Image.new("RGB", (size, size * 2), (108, 18, 18))
    d = ImageDraw.Draw(img)
    w, h = img.size
    d.rectangle((24, 24, w - 24, h - 24), outline=(214, 172, 82), width=12)
    d.rectangle((48, 48, w - 48, h - 48), outline=(156, 116, 48), width=4)
    cx, cy = w // 2, h // 2 - 75
    d.ellipse((cx - 118, cy - 118, cx + 118, cy + 118), outline=(224, 184, 92), width=12)
    d.ellipse((cx - 92, cy - 92, cx + 92, cy + 92), outline=(176, 134, 54), width=5)
    d.polygon([(cx, cy - 72), (cx + 62, cy), (cx, cy + 72), (cx - 62, cy)],
              outline=(236, 198, 108), width=10, fill=(84, 14, 14))
    d.line((cx - 46, cy, cx + 46, cy), fill=(236, 198, 108), width=8)
    d.text((w // 2 - 96, h - 188), "BONES", font=_font(52, True), fill=(234, 194, 102))
    arr = np.asarray(img, dtype=np.float32) / 255.0
    g = fbm(size, 4, 16, seed=151)
    g2 = np.concatenate([g, g], axis=0)[..., None]
    save_rgb(arr * (0.84 + 0.24 * g2), "citadel_banner_albedo.png")


def make_citadel_pad(label: str, filename: str, size: int = 1024) -> None:
    """HD carved circular stone landing medallion with bronze rings & crisp typography."""
    img = Image.new("RGB", (size, size), (84, 74, 60))
    d = ImageDraw.Draw(img)
    c = size // 2
    d.ellipse((14, 14, size - 14, size - 14), fill=(98, 86, 70), outline=(198, 158, 78), width=22)
    d.ellipse((62, 62, size - 62, size - 62), fill=(76, 66, 54), outline=(168, 34, 28), width=12)
    d.ellipse((104, 104, size - 104, size - 104), outline=(212, 174, 96), width=8)
    d.ellipse((142, 142, size - 142, size - 142), outline=(128, 112, 88), width=4)
    # Compass ticks & inlaid stone diagonals
    for k in range(16):
        a = k * math.pi / 8
        r0 = 370 if k % 2 == 0 else 395
        x0, y0 = c + int(r0 * math.cos(a)), c + int(r0 * math.sin(a))
        x1, y1 = c + int(450 * math.cos(a)), c + int(450 * math.sin(a))
        d.line((x0, y0, x1, y1), fill=(214, 178, 98), width=(10 if k % 2 == 0 else 5))
    # Crisp ivory-gold 'H' marking
    d.rectangle((c - 156, c - 178, c - 104, c + 178), fill=(228, 214, 184))
    d.rectangle((c + 104, c - 178, c + 156, c + 178), fill=(228, 214, 184))
    d.rectangle((c - 156, c - 26, c + 156, c + 26), fill=(228, 214, 184))
    d.text((c - 84, c + 225), label, font=_font(48, True), fill=(222, 186, 106))
    d.text((c - 70, c - 285), "BONES", font=_font(42, True), fill=(228, 214, 184))
    arr = np.asarray(img, dtype=np.float32) / 255.0
    g = fbm(size, 4, 14, seed=161)[..., None]
    save_rgb(arr * (0.82 + 0.28 * g), filename)


def make_citadel_mark(size: int = 512) -> None:
    """HD circular carved bronze-and-stone mark medallion."""
    img = Image.new("RGB", (size, size), (94, 82, 64))
    d = ImageDraw.Draw(img)
    c = size // 2
    d.ellipse((14, 14, size - 14, size - 14), fill=(76, 66, 54), outline=(212, 172, 88), width=16)
    d.ellipse((62, 62, size - 62, size - 62), outline=(182, 42, 34), width=10)
    for k in range(8):
        a = k * math.pi / 4
        x0, y0 = c + int(118 * math.cos(a)), c + int(118 * math.sin(a))
        x1, y1 = c + int(168 * math.cos(a)), c + int(168 * math.sin(a))
        d.line((x0, y0, x1, y1), fill=(224, 188, 108), width=7)
    d.line((c - 34, c, c + 34, c), fill=(232, 216, 184), width=6)
    d.line((c, c - 34, c, c + 34), fill=(232, 216, 184), width=6)
    arr = np.asarray(img, dtype=np.float32) / 255.0
    g = fbm(size, 3, 14, seed=165)[..., None]
    save_rgb(arr * (0.85 + 0.25 * g), "citadel_mark_albedo.png")


def make_bones_imperial_textures(size: int = 1024) -> None:
    """HD brushed lacquer crimson, jade/gold filigree, antique bronze, pearl silver."""
    rng = np.random.default_rng(201)
    # 1. Crimson lacquer with subtle brushed grain & light wear scratches
    g = fbm(size, 5, 10, seed=201)
    yy = np.arange(size, dtype=np.float32)[:, None]
    brush = np.sin(yy * 1.1) * 0.012
    fine = rng.normal(0, 0.010, (size, size)).astype(np.float32)
    r = 0.48 + 0.16 * g + brush + fine
    gr = 0.07 + 0.025 * g + fine * 0.4
    b = 0.06 + 0.020 * g + fine * 0.4
    scratch = Image.new("L", (size, size), 0)
    sd = ImageDraw.Draw(scratch)
    for _ in range(140):
        x0, y0 = rng.integers(0, size, 2)
        ln = int(rng.integers(24, 140))
        ang = float(rng.uniform(-0.3, 0.3))
        sd.line((x0, y0, int(x0 + math.cos(ang) * ln), int(y0 + math.sin(ang) * ln)),
                fill=int(rng.integers(20, 75)), width=1)
    sc = np.asarray(scratch.filter(ImageFilter.GaussianBlur(0.4)), dtype=np.float32) / 255.0
    rgb = np.stack([r + sc * 0.12, gr + sc * 0.06, b + sc * 0.05], axis=-1)
    save_rgb(rgb, "bones_crimson_albedo.png")
    save_rgb(height_to_normal(0.4 * g + brush * 12 - 0.5 * sc, 1.4), "bones_crimson_normal.png")

    # 2. Jade-teal & gold filigree armor texture
    img = Image.new("RGB", (size, size), (34, 82, 74))
    d = ImageDraw.Draw(img)
    for y in range(0, size, 256):
        for x in range(0, size, 256):
            d.rectangle((x + 14, y + 14, x + 242, y + 242), outline=(218, 194, 122), width=14)
            d.rectangle((x + 48, y + 48, x + 208, y + 208), outline=(182, 144, 68), width=8)
            d.line((x + 128, y + 14, x + 128, y + 72), fill=(218, 194, 122), width=10)
            d.line((x + 128, y + 184, x + 128, y + 242), fill=(218, 194, 122), width=10)
            d.ellipse((x + 98, y + 98, x + 158, y + 158), outline=(228, 206, 142), width=8)
    arr = np.asarray(img, dtype=np.float32) / 255.0
    gn = fbm(size, 4, 10, seed=202)[..., None]
    save_rgb(arr * (0.82 + 0.28 * gn), "bones_jade_albedo.png")

    # 3. Updated crisp top-deck BONES crest decal
    dw, dh = 1024, 512
    dec = Image.new("RGB", (dw, dh), (186, 182, 190))
    dd = ImageDraw.Draw(dec)
    dd.rectangle((0, 0, dw, dh), outline=(194, 150, 62), width=28)
    dd.rectangle((28, 28, dw - 28, dh - 28), fill=(108, 18, 16), outline=(222, 190, 108), width=8)
    dd.rectangle((58, 72, dw - 58, dh - 72), fill=(192, 188, 196), outline=(198, 158, 74), width=6)
    dd.polygon([(108, 146), (156, 114), (210, 114), (178, 168), (222, 194),
                (178, 234), (210, 288), (156, 288), (108, 254), (138, 200)],
               fill=(118, 20, 18), outline=(196, 152, 60), width=7)
    dd.text((262, 130), "BONES", font=_font(98, True), fill=(104, 16, 16))
    dd.text((266, 248), "BN-01  //  IMPERIAL SURVEY UAV", font=_font(28, True), fill=(42, 82, 72))
    dd.text((266, 296), "SN 26-0173   •   CITADEL DIVISION", font=_font(22, False), fill=(86, 62, 32))
    dd.rectangle((768, 112, 938, 158), fill=(108, 18, 16), outline=(196, 158, 74), width=4)
    dd.text((786, 124), "CAUTION  ROTOR", font=_font(15, True), fill=(238, 212, 142))
    save_rgb(np.asarray(dec, dtype=np.float32) / 255.0, "bones_decal.png")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    make_citadel_stone()
    make_citadel_ground()
    make_citadel_slate()
    make_citadel_wood()
    make_citadel_relief()
    make_citadel_banner()
    make_citadel_pad("PAD-01", "citadel_pad_01.png")
    make_citadel_pad("PAD-02", "citadel_pad_02.png")
    make_citadel_mark()
    make_bones_imperial_textures()
    print("Generated HD 1024x1024 PBR textures in", OUT)


if __name__ == "__main__":
    main()
