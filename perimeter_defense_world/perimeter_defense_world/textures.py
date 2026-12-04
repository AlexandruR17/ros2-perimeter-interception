"""Procedural textures for the FOB-3 world.

Textures are generated with a fixed seed so the output is reproducible. The
base ground and the surrounding countryside are drawn from zones.yaml (slab
roads, building pads, farmland, county road, canal), which makes the top-down
render look like an aerial photo of the same layout.
"""

from __future__ import annotations

import os
from typing import Optional, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from perimeter_defense_world.geometry import BaseLayout

RGB = Tuple[int, int, int]


def _noise(h: int, w: int, rng: np.random.Generator, scales=(64, 16, 4)) -> np.ndarray:
    """Multi-octave value noise in [0, 1]."""
    out = np.zeros((h, w), dtype=np.float32)
    total = 0.0
    for i, s in enumerate(scales):
        gh, gw = max(2, h // s + 2), max(2, w // s + 2)
        coarse = rng.random((gh, gw)).astype(np.float32)
        img = Image.fromarray((coarse * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC)
        weight = 1.0 / (i + 1)
        out += np.asarray(img, dtype=np.float32) / 255.0 * weight
        total += weight
    return out / total


def _tint(base: RGB, noise: np.ndarray, amount: float) -> np.ndarray:
    arr = np.empty(noise.shape + (3,), dtype=np.float32)
    for c in range(3):
        arr[..., c] = base[c] * (1.0 - amount + 2.0 * amount * noise)
    return np.clip(arr, 0, 255).astype(np.uint8)


def _slab_texture(w: int, h: int, px_per_m: float, rng: np.random.Generator,
                  slab_m: float = 3.0) -> Image.Image:
    """Grey concrete slabs with dark joints on a world-aligned grid."""
    arr = _tint((158, 156, 148), _noise(h, w, rng, (24, 6, 2)), 0.12)
    img = Image.fromarray(arr, 'RGB')
    d = ImageDraw.Draw(img)
    step = slab_m * px_per_m
    x = 0.0
    while x < w:
        d.line([(x, 0), (x, h)], fill=(96, 94, 88), width=2)
        x += step
    y = float(h % step)
    while y < h:
        d.line([(0, y), (w, y)], fill=(96, 94, 88), width=2)
        y += step
    return img


# Crop colours (RGB) and row stripe strength for the fields around the base.
CROPS = (
    ((92, 122, 54), 0.10),    # young wheat
    ((190, 170, 98), 0.08),   # ripe wheat
    ((68, 98, 42), 0.18),     # maize
    ((118, 124, 48), 0.20),   # sunflower
    ((112, 88, 64), 0.22),    # ploughed soil
    ((176, 158, 108), 0.12),  # stubble
    ((182, 178, 72), 0.06),   # rapeseed
)


def terrain_texture(layout: BaseLayout, px_per_m: float, seed: Optional[int] = None) -> Image.Image:
    """Countryside around the base: farmland strips, roads, canal, field tracks."""
    sur = layout.surroundings
    (x0, y0) = tuple(sur['bounds']['min'])
    (x1, y1) = tuple(sur['bounds']['max'])
    rng = np.random.default_rng(sur.get('farmland_seed', 21) if seed is None else seed)
    w, h = int((x1 - x0) * px_per_m), int((y1 - y0) * px_per_m)

    def to_px(x: float, y: float) -> Tuple[float, float]:
        return ((x - x0) * px_per_m, (y1 - y) * px_per_m)

    img = Image.fromarray(_tint((104, 112, 70), _noise(h, w, rng, (64, 16, 4)), 0.2), 'RGB')

    # Long north-south strips split into parcels, each with its own crop.
    xx = np.arange(w, dtype=np.float32)[None, :] / px_per_m
    x = x0
    while x < x1:
        width = float(rng.uniform(9.0, 20.0))
        y = y0
        while y < y1:
            length = float(rng.uniform(25.0, 60.0))
            color, stripes = CROPS[int(rng.integers(len(CROPS)))]
            c0, c1 = int((x - x0) * px_per_m), int((min(x + width, x1) - x0) * px_per_m)
            r0, r1 = int((y1 - min(y + length, y1)) * px_per_m), int((y1 - y) * px_per_m)
            if c1 > c0 and r1 > r0:
                patch = _tint(color, _noise(r1 - r0, c1 - c0, rng, (32, 8, 2)), 0.12)
                period = 0.75
                rows = 1.0 + stripes * np.sin(2 * np.pi * xx[:, c0:c1] / period)
                patch = np.clip(patch.astype(np.float32) * rows[..., None], 0, 255).astype(np.uint8)
                img.paste(Image.fromarray(patch, 'RGB'), (c0, r0))
            y += length + 1.5   # field track between parcels
        x += width + 0.8        # narrow boundary between strips

    # Mown grass strip around the base (the base ground box covers the inside).
    gx0, gy1 = to_px(-4.0, layout.height + 4.0)
    gx1, gy0 = to_px(layout.width + 4.0, -2.0)
    gw, gh = int(gx1 - gx0), int(gy0 - gy1)
    grass = _tint((106, 112, 72), _noise(gh, gw, rng, (48, 12, 3)), 0.2)
    img.paste(Image.fromarray(grass, 'RGB'), (int(gx0), int(gy1)))

    d = ImageDraw.Draw(img)
    # Irrigation canal with grassy banks.
    canal = sur.get('canal')
    if canal:
        cx, cw = canal['x'], canal['width']
        d.rectangle([to_px(cx - cw / 2 - 1.5, y1), to_px(cx + cw / 2 + 1.5, y0)], fill=(96, 110, 66))
        d.rectangle([to_px(cx - cw / 2, y1), to_px(cx + cw / 2, y0)], fill=(52, 72, 66))
    # County road: asphalt, white edge lines and a dashed centre line.
    road = sur.get('county_road')
    if road:
        ry, rw = road['y'], road['width']
        d.rectangle([to_px(x0, ry + rw / 2 + 1.0), to_px(x1, ry - rw / 2 - 1.0)], fill=(128, 120, 96))
        d.rectangle([to_px(x0, ry + rw / 2), to_px(x1, ry - rw / 2)], fill=(64, 66, 68))
        lw = max(1, int(0.15 * px_per_m))
        for edge in (ry + rw / 2 - 0.3, ry - rw / 2 + 0.3):
            d.line([to_px(x0, edge), to_px(x1, edge)], fill=(220, 220, 214), width=lw)
        xd = x0
        while xd < x1:
            d.line([to_px(xd, ry), to_px(xd + 3.0, ry)], fill=(220, 220, 214), width=lw)
            xd += 9.0
    # Access road from the county road to the main gate.
    access = sur.get('access_road')
    if access and road:
        ax, aw = access['x'], access['width']
        d.rectangle([to_px(ax - aw / 2, layout.fence_min[1]), to_px(ax + aw / 2, road['y'] + road['width'] / 2)],
                    fill=(70, 72, 72))
    return img.filter(ImageFilter.SMOOTH)


def ground_texture(layout: BaseLayout, px_per_m: float, seed: int = 7) -> Image.Image:
    rng = np.random.default_rng(seed)
    w = int(layout.width * px_per_m)
    h = int(layout.height * px_per_m)
    grass = _tint((112, 110, 74), _noise(h, w, rng, (96, 24, 6)), 0.24)
    img = Image.fromarray(grass, 'RGB')

    def to_px(x: float, y: float) -> Tuple[float, float]:
        return (x * px_per_m, (layout.height - y) * px_per_m)

    # Mown grass and bare patches inside the fence.
    dirt = Image.fromarray(_tint((118, 116, 78), _noise(h, w, rng, (80, 20, 5)), 0.22), 'RGB')
    mask = Image.new('L', (w, h), 0)
    md = ImageDraw.Draw(mask)
    (fx0, fy0), (fx1, fy1) = layout.fence_min, layout.fence_max
    md.rectangle([to_px(fx0 + 0.3, fy1 - 0.3), to_px(fx1 - 0.3, fy0 + 0.3)], fill=200)
    mask = mask.filter(ImageFilter.GaussianBlur(px_per_m * 0.6))
    img = Image.composite(dirt, img, mask)

    # Concrete slab roads (typical of Romanian military sites), plus the access
    # road from the county road to the main gate on the south fence.
    slabs = _slab_texture(w, h, px_per_m, rng)
    road_mask = Image.new('L', (w, h), 0)
    rd = ImageDraw.Draw(road_mask)
    road_px = int(layout.road_width * px_per_m)
    for line in layout.roads:
        pts = [to_px(*p) for p in line]
        rd.line(pts, fill=255, width=road_px)
        for p in pts:
            r = road_px / 2
            rd.rectangle([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=255)
    access = layout.surroundings.get('access_road')
    if access:
        half = access['width'] / 2.0
        rd.rectangle([to_px(access['x'] - half, layout.fence_min[1]),
                      to_px(access['x'] + half, 0.0)], fill=255)
    img = Image.composite(slabs, img, road_mask)

    # Concrete pads around buildings.
    pad = Image.fromarray(_tint((160, 158, 150), _noise(h, w, rng, (32, 8, 2)), 0.1), 'RGB')
    pad_mask = Image.new('L', (w, h), 0)
    pd = ImageDraw.Draw(pad_mask)
    for b in layout.buildings:
        pd.rectangle([to_px(b.min[0] - 0.6, b.max[1] + 0.6), to_px(b.max[0] + 0.6, b.min[1] - 0.6)],
                     fill=230)
    img = Image.composite(pad, img, pad_mask)

    # Helipad: concrete disc, painted circle and H.
    if layout.helipad:
        (hx, hy), r = layout.helipad
        d = ImageDraw.Draw(img)
        cx, cy = to_px(hx, hy)
        rp = r * px_per_m
        d.ellipse([cx - rp, cy - rp, cx + rp, cy + rp], fill=(150, 148, 140))
        ring = rp * 0.85
        d.ellipse([cx - ring, cy - ring, cx + ring, cy + ring], outline=(230, 226, 210),
                  width=max(2, int(px_per_m * 0.12)))
        hw, hh, t = rp * 0.32, rp * 0.45, max(2, int(px_per_m * 0.16))
        for x in (cx - hw, cx + hw - t):
            d.rectangle([x, cy - hh, x + t, cy + hh], fill=(230, 226, 210))
        d.rectangle([cx - hw, cy - t / 2, cx + hw, cy + t / 2], fill=(230, 226, 210))
    return img.filter(ImageFilter.SMOOTH)


# -- wall and prop textures --------------------------------------------------
#
# Each kind is an albedo image plus a height map in [0, 1]; the height map is
# turned into a tangent space normal map (<kind>_n.png), so the relief
# (corrugation, joints, tiles, bags) catches the light in Gazebo. Weathering
# (rain streaks from the top, splash dirt at the bottom, rust) is baked into
# the albedo. A texture covers a whole face of a box, whatever its size.

WALL_SIZE = 768
NORMAL_SIZE = 384


def _streaks(h: int, w: int, rng: np.random.Generator, density: float = 0.5) -> np.ndarray:
    """Vertical rain streaks, strongest at the top, in [0, 1]."""
    cols = rng.random((3, w // 3 + 1)).astype(np.float32)
    cols = np.where(cols > 1.0 - density * 0.5, cols, 0.0)
    img = Image.fromarray((cols * 255).astype(np.uint8)).resize((w, h), Image.BILINEAR)
    img = img.filter(ImageFilter.GaussianBlur(2))
    fade = np.linspace(1.0, 0.15, h, dtype=np.float32)[:, None]
    return np.asarray(img, dtype=np.float32) / 255.0 * fade


def _weather(arr: np.ndarray, rng: np.random.Generator, streaks: float = 0.25, dirt: float = 0.35,
             dirt_height: float = 0.14) -> np.ndarray:
    """Rain streaks and splash dirt at the bottom (arr: float RGB)."""
    h, w = arr.shape[:2]
    out = arr * (1.0 - streaks * _streaks(h, w, rng))[..., None]
    y = np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None]
    band = np.clip((y - (1.0 - dirt_height)) / dirt_height, 0.0, 1.0) ** 1.5
    band = band * (0.6 + 0.8 * _noise(h, w, rng, (32, 8, 2)))
    mud = np.array((92, 80, 62), dtype=np.float32)
    k = np.clip(band * dirt, 0.0, 1.0)[..., None]
    return out * (1.0 - k) + mud * k


def _rust(arr: np.ndarray, rng: np.random.Generator, amount: float, bottom: bool = True) -> np.ndarray:
    """Rust patches (more at the bottom) and rust runs under them."""
    h, w = arr.shape[:2]
    n = _noise(h, w, rng, (48, 12, 3))
    mask = np.clip((n - (1.0 - amount)) * 6.0, 0.0, 1.0)
    if bottom:
        mask = mask * (0.35 + 0.65 * np.linspace(0.0, 1.0, h, dtype=np.float32)[:, None])
    runs = _streaks(h, w, rng, 0.25)[::-1] * amount * 1.2
    k = np.clip(mask + runs, 0.0, 0.85)[..., None]
    rust = np.array((128, 66, 34), dtype=np.float32) * (0.75 + 0.5 * n[..., None])
    return arr * (1.0 - k) + rust * k


def _corrugation(w: int, waves: float, trapezoid: bool) -> np.ndarray:
    """Height profile across the sheet (columns): sine or trapezoidal ribs."""
    t = np.linspace(0.0, waves * 2.0 * np.pi, w, dtype=np.float32)
    if trapezoid:
        return np.clip(np.sin(t) * 1.8, -1.0, 1.0) * 0.5 + 0.5
    return np.sin(t) * 0.5 + 0.5


def _shade(arr: np.ndarray, height: np.ndarray, amount: float) -> np.ndarray:
    """Bake a little light from the top left into the albedo (reads well on low settings)."""
    gy, gx = np.gradient(height)
    light = 1.0 - amount * (gx + gy) * 40.0
    return arr * np.clip(light, 0.6, 1.4)[..., None]


def normal_map(height: np.ndarray, strength: float = 4.0) -> Image.Image:
    """Tangent space normal map (OpenGL convention, +Y up) from a height map."""
    gy, gx = np.gradient(height.astype(np.float32))
    nx, ny, nz = -gx * strength * 12.0, gy * strength * 12.0, np.ones_like(gx)
    n = np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack([nx / n, ny / n, nz / n], axis=-1) * 0.5 + 0.5
    return Image.fromarray((rgb * 255).astype(np.uint8), 'RGB')


def _img(arr: np.ndarray) -> Image.Image:
    return Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8), 'RGB')


def _panels(size: int, rng: np.random.Generator, base: RGB, cols: int, rows: int,
            joint: int, var: float) -> Tuple[np.ndarray, np.ndarray]:
    """Concrete panels of slightly different tone, with recessed joints."""
    arr = _tint(base, _noise(size, size, rng, (64, 16, 3)), 0.10).astype(np.float32)
    height = 0.6 + 0.08 * _noise(size, size, rng, (8, 3, 1))
    pw, ph = size / cols, size / rows
    for i in range(cols):
        for j in range(rows):
            x0, y0 = int(i * pw), int(j * ph)
            arr[y0:int(y0 + ph), x0:int(x0 + pw)] *= 1.0 + rng.uniform(-var, var)
    for i in range(cols + 1):
        x = int(i * pw)
        arr[:, max(0, x - joint):x + joint] *= 0.62
        height[:, max(0, x - joint):x + joint] = 0.2
    for j in range(rows + 1):
        y = int(j * ph)
        arr[max(0, y - joint):y + joint, :] *= 0.62
        height[max(0, y - joint):y + joint, :] = 0.2
    return arr, height


def _wall(kind: str, size: int, rng: np.random.Generator) -> Tuple[np.ndarray, np.ndarray]:
    """Albedo (float RGB) and height map of one kind."""
    flat = np.full((size, size), 0.5, dtype=np.float32)
    if kind == 'concrete':
        # Precast panels with formwork tie holes and water stains.
        arr, height = _panels(size, rng, (172, 166, 150), 4, 3, 3, 0.05)
        img = _img(arr)
        d = ImageDraw.Draw(img)
        hd = Image.fromarray((height * 255).astype(np.uint8))
        dh = ImageDraw.Draw(hd)
        for i in range(4):
            for j in range(3):
                for a in (0.25, 0.75):
                    for b in (0.3, 0.7):
                        x, y = (i + a) * size / 4, (j + b) * size / 3
                        d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(104, 100, 92))
                        dh.ellipse([x - 5, y - 5, x + 5, y + 5], fill=40)
        arr = _weather(np.asarray(img, dtype=np.float32), rng, 0.3, 0.4)
        return arr, np.asarray(hd, dtype=np.float32) / 255.0
    if kind == 'bunker':
        # Cast in place concrete: horizontal formwork boards, moss at the foot.
        n = _noise(size, size, rng, (32, 8, 2))
        arr = _tint((126, 124, 112), n, 0.22).astype(np.float32)
        boards = size // 10
        height = 0.5 + 0.2 * _noise(size, size, rng, (4, 2, 1))
        for j in range(0, size, boards):
            arr[j:j + 3, :] *= 0.7
            height[j:j + 3, :] -= 0.25
            arr[j + 3:j + boards, :] *= 1.0 + rng.uniform(-0.05, 0.05)
        y = np.linspace(0.0, 1.0, size, dtype=np.float32)[:, None]
        moss = np.clip((y - 0.7) / 0.3, 0.0, 1.0) * np.clip(_noise(size, size, rng, (24, 6, 2)) * 1.6 - 0.5, 0, 1)
        arr = arr * (1.0 - moss[..., None] * 0.6) + np.array((70, 92, 46), np.float32) * moss[..., None] * 0.6
        return _weather(arr, rng, 0.35, 0.3), height
    if kind in ('metal', 'container_green', 'container_tan', 'hangar_metal', 'roof_tin_green', 'gate'):
        base = {'metal': (112, 118, 100), 'container_green': (74, 92, 62), 'container_tan': (170, 146, 102),
                'hangar_metal': (128, 134, 120), 'roof_tin_green': (70, 102, 72), 'gate': (58, 76, 56)}[kind]
        waves = {'metal': 30, 'container_green': 22, 'container_tan': 22, 'hangar_metal': 44,
                 'roof_tin_green': 36, 'gate': 16}[kind]
        trap = kind in ('container_green', 'container_tan', 'metal', 'gate')
        prof = np.broadcast_to(_corrugation(size, waves, trap)[None, :], (size, size)).copy()
        arr = _tint(base, _noise(size, size, rng, (48, 12, 3)), 0.07).astype(np.float32)
        arr = _shade(arr, prof, 0.18)
        if kind.startswith('container'):
            # Top and bottom rails, corner posts, stencilled owner code.
            rail = size // 18
            for sl in (slice(0, rail), slice(size - rail, size)):
                arr[sl, :] *= 0.72
                prof[sl, :] = 0.9
            for sl in (slice(0, rail // 2), slice(size - rail // 2, size)):
                arr[:, sl] *= 0.7
                prof[:, sl] = 0.95
            img = _img(arr)
            ImageDraw.Draw(img).text((size * 0.07, size * 0.1), 'FBXU 304172 2', fill=(232, 228, 214))
            arr = np.asarray(img, dtype=np.float32)
        arr = _rust(arr, rng, {'container_tan': 0.18, 'gate': 0.2}.get(kind, 0.12))
        return _weather(arr, rng, 0.2, 0.3), prof
    if kind == 'sandbags':
        # Staggered rows of filled bags, each rounded and slightly different.
        arr = np.full((size, size, 3), (84, 74, 56), np.float32)
        height = np.zeros((size, size), np.float32)
        rows, per_row = 7, 4
        bh, bw = size / rows, size / per_row
        yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
        fabric = _noise(size, size, rng, (6, 3, 1))
        for r in range(rows):
            off = (bw / 2) * (r % 2)
            for c in range(-1, per_row + 1):
                cx, cy = c * bw + off + bw / 2, r * bh + bh / 2
                dx, dy = (xx - cx) / (bw * 0.52), (yy - cy) / (bh * 0.56)
                bump = np.clip(1.0 - dx * dx * dx * dx - dy * dy, 0.0, 1.0) ** 0.5
                height = np.maximum(height, bump)
                tone = np.array((178, 160, 118), np.float32) * (1.0 + rng.uniform(-0.08, 0.08))
                arr = np.where((bump > 0)[..., None] & (bump >= height)[..., None], tone, arr)
        arr = arr * (0.55 + 0.45 * height)[..., None] * (0.9 + 0.2 * fabric)[..., None]
        return _weather(arr, rng, 0.1, 0.4, 0.2), height
    if kind == 'hesco':
        # Geotextile bulging out between the steel mesh wires.
        cells = 6
        yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
        u, v = (xx / size * cells) % 1.0, (yy / size * cells) % 1.0
        bulge = np.sin(u * np.pi) * np.sin(v * np.pi)
        arr = _tint((176, 160, 120), _noise(size, size, rng, (16, 6, 2)), 0.14).astype(np.float32)
        arr = arr * (0.75 + 0.25 * bulge)[..., None]
        wire = (np.minimum(u, 1 - u) < 0.025) | (np.minimum(v, 1 - v) < 0.025)
        arr[wire] = (96, 98, 92)
        height = np.where(wire, 1.0, bulge * 0.8)
        return _weather(arr, rng, 0.15, 0.45, 0.25), height.astype(np.float32)
    if kind in ('plaster_cream', 'plaster_ochre'):
        # Plain rendered wall: the windows, sills and doors are separate visuals.
        base = {'plaster_cream': (218, 208, 178), 'plaster_ochre': (206, 174, 116)}[kind]
        n = _noise(size, size, rng, (64, 16, 3))
        arr = _tint(base, n, 0.06).astype(np.float32)
        height = 0.5 + 0.25 * _noise(size, size, rng, (4, 2, 1))
        plinth = int(size * 0.88)
        arr[plinth:, :] = _tint((128, 124, 114), n[plinth:], 0.15)
        arr[plinth - 4:plinth, :] *= 0.75
        height[plinth:, :] += 0.15
        return _weather(arr, rng, 0.12, 0.3, 0.2), height
    if kind == 'roof_tile':
        rows, cols = 16, 12
        yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
        th, tw = size / rows, size / cols
        r = np.floor(yy / th)
        u = ((xx + (r % 2) * tw / 2) / tw) % 1.0
        v = (yy / th) % 1.0
        height = (np.sin(u * np.pi) ** 0.7) * (0.4 + 0.6 * v)
        tone = rng.uniform(0.85, 1.12, (rows + 1, cols + 2))
        idx_c = np.floor((xx + (r % 2) * tw / 2) / tw).astype(int)
        t = tone[r.astype(int), np.clip(idx_c, 0, cols + 1)]
        arr = np.array((150, 70, 46), np.float32) * (t * (0.6 + 0.45 * height))[..., None]
        moss = np.clip(_noise(size, size, rng, (40, 10, 3)) * 1.8 - 1.05, 0, 1)
        arr = arr * (1 - moss[..., None] * 0.5) + np.array((84, 94, 58), np.float32) * moss[..., None] * 0.5
        return arr, height.astype(np.float32)
    if kind == 'bunker_roof':
        # Earth cover with grass and bare patches.
        n = _noise(size, size, rng, (32, 8, 2))
        grass = _tint((92, 112, 60), _noise(size, size, rng, (4, 2, 1)), 0.25).astype(np.float32)
        soil = _tint((116, 96, 70), n, 0.2).astype(np.float32)
        k = np.clip((n - 0.55) * 5.0, 0, 1)[..., None]
        return grass * (1 - k) + soil * k, 0.5 + 0.5 * _noise(size, size, rng, (6, 3, 1))
    if kind == 'tower':
        # Weathered horizontal planks with grain and nail heads.
        planks = 12
        ph = size / planks
        yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
        grain = _noise(size, size, rng, (2, 1, 1))
        grain = np.asarray(Image.fromarray((grain * 255).astype(np.uint8)).resize((size, size // 16))
                           .resize((size, size)), np.float32) / 255.0
        v = (yy / ph) % 1.0
        tone = rng.uniform(0.85, 1.1, planks + 1)[np.floor(yy / ph).astype(int)]
        arr = np.array((112, 92, 66), np.float32) * (tone * (0.8 + 0.35 * grain))[..., None]
        gap = (v < 0.05)
        arr[gap] *= 0.45
        height = np.where(gap, 0.1, 0.6 + 0.1 * grain)
        for j in range(planks):
            for x in (0.06, 0.94):
                cy = int((j + 0.5) * ph)
                arr[cy - 3:cy + 3, int(x * size) - 3:int(x * size) + 3] = (60, 58, 56)
        return _weather(arr, rng, 0.3, 0.3), height.astype(np.float32)
    if kind == 'vehicle':
        arr = _tint((86, 92, 66), _noise(size, size, rng, (64, 16, 4)), 0.08).astype(np.float32)
        return _weather(arr, rng, 0.15, 0.7, 0.3), flat
    if kind == 'flag_ro':
        img = Image.new('RGB', (size, size))
        d = ImageDraw.Draw(img)
        for k, col in enumerate(((0, 43, 127), (252, 209, 22), (206, 17, 38))):
            d.rectangle([k * size // 3, 0, (k + 1) * size // 3, size], fill=col)
        folds = (np.sin(np.linspace(0, 5 * np.pi, size)) * 0.5 + 0.5)[None, :].repeat(size, 0)
        return _shade(np.asarray(img, np.float32), folds.astype(np.float32), 0.1), folds.astype(np.float32)
    if kind == 'camo_net':
        # Woodland pattern: blobs of three colours over olive.
        img = Image.new('RGB', (size, size), (86, 96, 62))
        d = ImageDraw.Draw(img)
        for color in ((60, 70, 44), (120, 110, 76), (40, 44, 34)):
            for _ in range(60):
                x, y = rng.integers(0, size, 2)
                rx, ry = rng.integers(size // 40, size // 12, 2)
                d.ellipse([x - rx, y - ry, x + rx, y + ry], fill=color)
        return np.asarray(img.filter(ImageFilter.GaussianBlur(1.5)), np.float32), flat
    raise ValueError(f'unknown texture kind {kind}')


def wall_texture(kind: str, size: int = WALL_SIZE, seed: int = 11) -> Image.Image:
    return wall_textures(kind, size, seed)[0]


def wall_textures(kind: str, size: int = WALL_SIZE, seed: int = 11) -> Tuple[Image.Image, Image.Image]:
    """(albedo, normal map) of one kind."""
    rng = np.random.default_rng(seed + sum(ord(c) for c in kind))
    arr, height = _wall(kind, size, rng)
    # The normal map is half the size: the fine grain stays in the albedo.
    small = Image.fromarray(np.clip(height, 0, 1).astype(np.float32), 'F')
    small = np.asarray(small.resize((NORMAL_SIZE, NORMAL_SIZE), Image.BILINEAR), np.float32)
    return _img(arr), normal_map(small, NORMAL_STRENGTH.get(kind, 3.0) * NORMAL_SIZE / size)


NORMAL_STRENGTH = {'sandbags': 6.0, 'hesco': 5.0, 'roof_tile': 5.0, 'concrete': 1.5, 'bunker': 1.5,
                   'container_green': 3.0, 'container_tan': 3.0, 'metal': 3.0, 'tower': 3.0,
                   'plaster_cream': 0.25, 'plaster_ochre': 0.25, 'bunker_roof': 1.5}
TEXTURE_KINDS = ('concrete', 'metal', 'container_green', 'container_tan', 'bunker',
                 'sandbags', 'vehicle', 'tower', 'hesco', 'camo_net', 'plaster_cream',
                 'plaster_ochre', 'roof_tile', 'roof_tin_green', 'hangar_metal', 'bunker_roof',
                 'flag_ro', 'gate')


def write_textures(layout: BaseLayout, out_dir: str, ground_px_per_m: float = 40.0) -> None:
    os.makedirs(out_dir, exist_ok=True)
    # Gazebo maps the texture onto the top face of the ground box rotated 90 deg
    # clockwise (checked with a quadrant calibration image), so store it rotated
    # 90 deg counter-clockwise to appear north-up in the simulation.
    ground = ground_texture(layout, ground_px_per_m)
    ground.transpose(Image.Transpose.ROTATE_90).save(os.path.join(out_dir, 'ground.png'),
                                                     optimize=True)
    if layout.surroundings:
        terrain = terrain_texture(layout, 10.0)
        terrain.transpose(Image.Transpose.ROTATE_90).save(os.path.join(out_dir, 'terrain.png'),
                                                          optimize=True)
    for kind in TEXTURE_KINDS:
        albedo, normal = wall_textures(kind)
        albedo.save(os.path.join(out_dir, f'{kind}.png'), optimize=True)
        normal.save(os.path.join(out_dir, f'{kind}_n.png'), optimize=True)
