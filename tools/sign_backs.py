"""Lay out the back of a board, its rails and the coat of a post: python tools/sign_backs.py

Reads assets/road/signs/backs_source.png and writes backs.png beside it.
tools/blender/road_signs.py knows where each of them lies.
"""
from pathlib import Path

import numpy as np
from PIL import Image

SIGNS = Path(__file__).resolve().parents[1] / "assets/road/signs"
SIZE = 512
SHEET, RAIL, POST = (0, 0, 256, 256), (0, 272, 448, 320), (272, 0, 320, 256)


def tinted(pixels, colour, strength, light):
    """Less of the scan's tint, and as light as weathered metal is in the sun."""
    grey = pixels.mean(axis=2, keepdims=True)
    return np.clip((pixels + (grey - pixels) * strength) * light * colour, 0, 255)


def part(source, box, size):
    return np.asarray(source.crop(box).resize(size, Image.LANCZOS), dtype=float)


def main():
    source = Image.open(SIGNS / "backs_source.png").convert("RGBA")
    source = Image.alpha_composite(Image.new("RGBA", source.size, (255, 255, 255, 255)), source).convert("RGB")
    out = np.full((SIZE, SIZE, 3), 190.0)

    def put(box, pixels):
        out[box[1]:box[3], box[0]:box[2]] = pixels

    sheet = part(source, (23, 13, 521, 512), (256, 256))
    down, across = np.mgrid[0:256, 0:256] - 127.5
    away = np.hypot(down, across)
    # What is beside the round sheet would show as a bright edge from afar.
    near = np.clip(122.0 / np.maximum(away, 1e-6), 0, 1)
    rows, columns = (127.5 + down * near).round().astype(int), (127.5 + across * near).round().astype(int)
    put(SHEET, tinted(sheet[rows, columns], np.array((0.98, 1.0, 1.0)), 0.5, 0.84))

    # The seam in the middle lies behind the post.
    half = (224, 48)
    turned = source.crop((917, 20, 974, 648)).rotate(90, expand=True)
    rail = np.concatenate([part(turned, (0, 0, 307, 57), half), part(turned, (321, 0, 628, 57), half)], axis=1)
    put(RAIL, tinted(rail, np.array((0.98, 1.0, 1.0)), 0.75, 0.8))

    coat = part(source, (978, 474, 1022, 1020), (48, 256)) * 1.22
    splashed = tinted(part(source, (530, 802, 714, 1006), (48, 72)), 1.0, 0.7, 1.0) / 231.0
    coat[-72:] *= np.clip(splashed, 0.35, 1.0) ** 0.8
    put(POST, np.clip(coat, 0, 255))

    Image.fromarray(out.round().astype(np.uint8)).save(SIGNS / "backs.png", optimize=True)


if __name__ == "__main__":
    main()
