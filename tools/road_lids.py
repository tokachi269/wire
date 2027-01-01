"""Lay the pictures of the iron lids in roads, and of the marks left beside them, out on one sheet each for colour and relief.

  python tools/road_lids.py

Prints how much of its cell each fills, which web/src/render/weathering.ts needs.
"""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
FROM = ROOT / "assets/road/lids"
TO = ROOT / "web/src/assets/road"
CELL, ROOM = 320, 16
# Picture, and which part of it from left to right where there are several.
LIDS = (("01", None), ("05", None), ("07", None), ("04", None), ("06", None), ("03", None), ("02", 1), ("02", 2))


def opened(name):
    return np.asarray(Image.open(FROM / name).convert("RGB")).astype(float) / 255


def cut(number, part):
    """Where the lid is, as a mask."""
    if not (FROM / f"manhole{number}_a.png").exists():
        y, x = np.mgrid[0:512, 0:512]
        relief = np.abs(opened(f"manhole{number}_n.png") - [0.5, 0.5, 1]).sum(-1) > 0.12
        rows, columns = np.where(relief)
        middle = (rows.min() + rows.max()) / 2, (columns.min() + columns.max()) / 2
        return np.clip((rows.max() - rows.min()) / 2 + 0.5 - np.hypot(y - middle[0], x - middle[1]), 0, 1)
    mask = opened(f"manhole{number}_a.png").mean(-1)
    if number == "06":
        # Only the lid: the frame painted round it is left out.
        y, x = np.mgrid[0:512, 0:512]
        return mask * (np.abs(x - 253) < 92) * (np.abs(y - 255) < 62)
    if part is None:
        return mask
    columns = (mask > 0.5).any(0)
    starts = np.where(columns & ~np.roll(columns, 1))[0]
    stops = np.where(columns & ~np.roll(columns, -1))[0]
    only = np.zeros_like(mask)
    only[:, starts[part] - 2:stops[part] + 3] = 1
    return mask * only


def spread(picture, mask):
    """Carries the colour past the edge, so that none of the ground comes in from afar."""
    held, known = picture * mask[..., None], mask.copy()
    for size in (2, 4, 8, 16, 32, 64, 128):
        small = lambda a: np.asarray(Image.fromarray(a.astype(np.float32)).resize((512 // size, 512 // size), Image.BOX).resize((512, 512), Image.BILINEAR))
        share = small(mask)
        tones = np.stack([small(picture[..., n] * mask) for n in range(3)], -1) / np.maximum(share, 1e-4)[..., None]
        new = (known < 0.5) & (share > 0.02)
        held[new], known[new] = tones[new], 1
    return np.where(mask[..., None] > 0.5, picture, held)


LARGE = CELL * 4


def lettering(size, name="arialbd.ttf"):
    return ImageFont.truetype(f"C:/Windows/Fonts/{name}", size)


def sticker(words):
    """What a gas works sticks over its pipes: the arrow points along them."""
    sheet = Image.new("RGBA", (LARGE, LARGE), (238, 196, 22, 0))
    draw = ImageDraw.Draw(sheet)
    left, top, right, bottom = LARGE * 0.235, LARGE * 0.05, LARGE * 0.765, LARGE * 0.95
    draw.rounded_rectangle((left, top, right, bottom), LARGE * 0.02, (238, 196, 22, 255))
    red, middle = (190, 42, 34, 255), LARGE / 2
    at = lambda x, y: (middle + x * LARGE, top + y * LARGE)
    draw.polygon([at(0, 0.05), at(0.17, 0.22), at(0.07, 0.22), at(0.07, 0.38), at(-0.07, 0.38), at(-0.07, 0.22), at(-0.17, 0.22)], red)
    draw.text(at(0, 0.60 if words else 0.64), "G", red, lettering(int(LARGE * (0.34 if words else 0.44))), "mm")
    if words:
        draw.text(at(0, 0.81), words, red, lettering(int(LARGE * 0.17), "YuGothB.ttc"), "mm")
    return sheet


def stencil(letter):
    """Sprayed through a plate, which needs bridges to hold the middle."""
    sheet = Image.new("L", (LARGE, LARGE), 0)
    draw = ImageDraw.Draw(sheet)
    draw.ellipse((LARGE * 0.06, LARGE * 0.06, LARGE * 0.94, LARGE * 0.94), 255)
    draw.ellipse((LARGE * 0.135, LARGE * 0.135, LARGE * 0.865, LARGE * 0.865), 0)
    for turn in (40, 140, 220, 320):
        angle = np.radians(turn)
        draw.line([(LARGE * (0.5 + r * np.cos(angle)), LARGE * (0.5 + r * np.sin(angle))) for r in (0.34, 0.47)], 0, int(LARGE * 0.035))
    draw.text((LARGE / 2, LARGE * 0.505), letter, 255, lettering(int(LARGE * 0.52), "arialbd.ttf" if letter.isascii() else "YuGothB.ttc"), "mm")
    white = Image.new("RGBA", (LARGE, LARGE), (224, 224, 216, 0))
    white.putalpha(sheet)
    return white


def pin():
    """A survey point: a steel nail through a yellow washer."""
    y, x = (np.mgrid[0:LARGE, 0:LARGE] + 0.5) / LARGE - 0.5
    r = np.hypot(x, y)
    light = 0.5 - 0.5 * (x + y) / np.maximum(r, 1e-3) * 0.7
    yellow = np.array([0.90, 0.66, 0.07]) * (0.72 + 0.45 * light * np.clip((r - 0.26) * 8, 0, 1))[..., None]
    steel = np.array([0.50, 0.50, 0.49]) * (0.75 + 0.4 * light * np.clip((r - 0.10) * 9, 0, 1))[..., None]
    tone = np.where((r < 0.19)[..., None], steel, yellow)
    tone[(np.abs(r - 0.19) < 0.012) | ((np.abs(x) < 0.014) | (np.abs(y) < 0.014)) & (r < 0.08)] = 0.08
    return Image.fromarray((np.dstack([np.clip(tone, 0, 1), r < 0.44]) * 255).astype(np.uint8), "RGBA")


def raised(picture, deep):
    """Relief out of how light and how solid a drawing is."""
    solid = np.asarray(picture.resize((CELL, CELL), Image.LANCZOS)).astype(float) / 255
    height = solid[..., 3] * deep
    way = np.stack([-(np.roll(height, -1, 1) - np.roll(height, 1, 1)), np.roll(height, -1, 0) - np.roll(height, 1, 0), np.ones_like(height)], -1)
    return way / np.linalg.norm(way, axis=-1, keepdims=True) * 0.5 + 0.5


def drawn():
    return ((sticker(""), 0.3), (sticker("中圧"), 0.3), (stencil("W"), 0.0), (stencil("G"), 0.0),
            (stencil("E"), 0.0), (stencil("圧"), 0.0), (pin(), 2.0))


def main():
    colours = np.zeros((CELL * 4, CELL * 4, 4))
    reliefs = np.full((CELL * 4, CELL * 4, 3), (0.5, 0.5, 1.0))
    for index, (picture, deep) in enumerate(drawn(), len(LIDS)):
        place = np.s_[(index // 4) * CELL:(index // 4 + 1) * CELL, (index % 4) * CELL:(index % 4 + 1) * CELL]
        colours[place] = np.asarray(picture.resize((CELL, CELL), Image.LANCZOS)) / 255
        reliefs[place] = raised(picture, deep)
    for index, (number, part) in enumerate(LIDS):
        mask = cut(number, part)
        rows, columns = np.where(mask > 0.5)
        size = max(np.ptp(rows), np.ptp(columns)) + 1
        side = size * CELL / (CELL - 2 * ROOM)
        middle = (rows.min() + rows.max() + 1) / 2, (columns.min() + columns.max() + 1) / 2
        box = (middle[1] - side / 2, middle[0] - side / 2, middle[1] + side / 2, middle[0] + side / 2)
        fit = lambda a: np.asarray(Image.fromarray(a.astype(np.float32)).resize((CELL, CELL), Image.BICUBIC, box=box))
        place = np.s_[(index // 4) * CELL:(index // 4 + 1) * CELL, (index % 4) * CELL:(index % 4 + 1) * CELL]
        tone = spread(opened(f"manhole{number}_d.png"), mask)
        colours[place] = np.stack([fit(tone[..., n]) for n in range(3)] + [fit(mask)], -1)
        relief = opened(f"manhole{number}_n.png") * mask[..., None] + np.array([0.5, 0.5, 1]) * (1 - mask[..., None])
        reliefs[place] = np.stack([fit(relief[..., n]) for n in range(3)], -1)
        print(index, number, f"{np.ptp(columns) + 1}x{np.ptp(rows) + 1} px, side {side:.0f}")
    save = lambda a, name: Image.fromarray((np.clip(a, 0, 1) * 255 + 0.5).astype(np.uint8)).save(TO / name, quality=88, method=6, exact=True)
    save(colours, "lids.webp")
    save(reliefs, "lids_normal.webp")


if __name__ == "__main__":
    main()
