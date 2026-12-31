"""Rewrite the PNG and JPEG pictures inside GLB files as WebP: python tools/webp_glb.py <file.glb>..."""
import io
import json
import struct
import sys
from pathlib import Path

from PIL import Image

JSON_CHUNK, BIN_CHUNK = 0x4E4F534A, 0x004E4942
QUALITY = 90
WEBP = "EXT_texture_webp"


def as_webp(picture: bytes) -> bytes:
    image = Image.open(io.BytesIO(picture))
    image = image.convert("RGBA" if "A" in image.getbands() or "transparency" in image.info else "RGB")
    out = io.BytesIO()
    image.save(out, "WEBP", quality=QUALITY, method=6)
    return out.getvalue()


def shrink(glb: bytes) -> bytes:
    size = struct.unpack_from("<I", glb, 12)[0]
    document = json.loads(glb[20:20 + size])
    binary = glb[28 + size:]
    pictures = {}
    for number, image in enumerate(document.get("images", [])):
        if image.get("mimeType") in ("image/png", "image/jpeg"):
            pictures[image["bufferView"]] = image
            for texture in document["textures"]:
                if texture.get("source") == number:
                    del texture["source"]
                    texture.setdefault("extensions", {})[WEBP] = {"source": number}
    if not pictures:
        return glb
    packed = bytearray()
    for number, view in enumerate(document["bufferViews"]):
        start = view.get("byteOffset", 0)
        data = binary[start:start + view["byteLength"]]
        if number in pictures:
            data = as_webp(data)
            pictures[number]["mimeType"] = "image/webp"
        packed += bytes(-len(packed) % 4)
        view["byteOffset"], view["byteLength"] = len(packed), len(data)
        packed += data
    document["buffers"][0]["byteLength"] = len(packed)
    for key in ("extensionsUsed", "extensionsRequired"):
        document[key] = sorted({*document.get(key, []), WEBP})
    text = json.dumps(document, separators=(",", ":"), ensure_ascii=False).encode()
    text += b" " * (-len(text) % 4)
    packed += bytes(-len(packed) % 4)
    chunks = struct.pack("<II", len(text), JSON_CHUNK) + text + struct.pack("<II", len(packed), BIN_CHUNK) + packed
    return struct.pack("<4sII", b"glTF", 2, 12 + len(chunks)) + chunks


if __name__ == "__main__":
    for path in map(Path, sys.argv[1:]):
        before = path.read_bytes()
        after = shrink(before)
        path.write_bytes(after)
        print(f"{path.name}: {len(before) >> 10} -> {len(after) >> 10} KB")
