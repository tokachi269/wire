"""Draw the picture of the steel plates laid against kerbs.

  python tools/steel_plate.py
"""

from pathlib import Path

import numpy as np
from PIL import Image

PLACE = Path(__file__).resolve().parents[1] / "assets/road/slopes"
SIZE = 256


def noise(rng, *octaves):
    """Repeats at its edges. Each octave is (cells along v, cells along u, share)."""
    total = np.zeros((SIZE, SIZE))
    for down, over, share in octaves:
        grid = rng.random((down, over))
        y, x = np.mgrid[0:SIZE, 0:SIZE] / SIZE
        y, x = y * down, x * over
        y0, x0 = y.astype(int), x.astype(int)
        fy, fx = (part * part * (3 - 2 * part) for part in (y - y0, x - x0))
        y1, x1 = (y0 + 1) % down, (x0 + 1) % over
        total += share * ((grid[y0, x0] * (1 - fx) + grid[y0, x1] * fx) * (1 - fy) + (grid[y1, x0] * (1 - fx) + grid[y1, x1] * fx) * fy)
    return total / sum(share for *_, share in octaves)


def colour(name, tone):
    Image.fromarray((np.clip(tone, 0, 1) * 255).astype(np.uint8)).save(PLACE / f"{name}.png")


def normal(name, height, deep):
    across = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) * deep
    down = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) * deep
    way = np.stack([-across, down, np.ones_like(height)], -1)
    way /= np.linalg.norm(way, axis=-1, keepdims=True)
    colour(f"{name}_normal", way * 0.5 + 0.5)


def mixed(a, b, share):
    return np.asarray(a) * (1 - share[..., None]) + np.asarray(b) * share[..., None]


def step(low, high, value):
    part = np.clip((value - low) / (high - low), 0, 1)
    return part * part * (3 - 2 * part)


def plate():
    """Steel with raised lozenges, half a metre of it."""
    rng = np.random.default_rng(8)
    v, u = np.mgrid[0:SIZE, 0:SIZE] / SIZE
    height = np.zeros((SIZE, SIZE))
    count = 14
    for turn, offset in ((1, 0.0), (-1, 0.5)):
        x, y = (u * count + offset) % 1 - 0.5, (v * count + offset) % 1 - 0.5
        long, wide = (x + turn * y) * 0.7071, (x - turn * y) * 0.7071
        height = np.maximum(height, step(1.0, 0.7, np.abs(long) / 0.42 + np.abs(wide) / 0.12))
    rust = noise(rng, (4, 4, 1), (13, 13, 0.7), (50, 50, 0.6), (110, 110, 0.4))
    steel = np.array([0.34, 0.335, 0.325]) * (0.85 + 0.3 * noise(rng, (60, 60, 1)))[..., None]
    brown = mixed([0.245, 0.155, 0.10], [0.37, 0.25, 0.165], noise(rng, (30, 30, 1), (90, 90, 1)))
    tone = mixed(steel, brown, step(0.40, 0.56, rust) * (1 - 0.75 * height))
    colour("plate", mixed(tone, [0.50, 0.49, 0.47], 0.45 * height))
    normal("plate", height, 1.6)


if __name__ == "__main__":
    plate()
