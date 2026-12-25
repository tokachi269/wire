"""Append polylines to a finished GLB as glTF LINES primitives.

The fittings exporter writes the visible solids first. This pass adds the
evaluated wire centerlines and their radius to the same file.
"""

import json
import struct
from pathlib import Path

MAGIC = 0x46546C67
JSON_KIND = b"JSON"
BIN_KIND = b"BIN\x00"
FLOAT = 5126
UINT = 5125
USHORT = 5123
LINES = 1
TRIANGLES = 4


def _split(data):
    magic, _, total = struct.unpack("<III", data[:12])
    if magic != MAGIC:
        raise ValueError("not a GLB file")
    chunks = {}
    offset = 12
    while offset < total:
        length, kind = struct.unpack("<I4s", data[offset:offset + 8])
        chunks[kind] = data[offset + 8:offset + 8 + length]
        offset += 8 + length
    return chunks


def _pad(buffer, alignment=4):
    while len(buffer) % alignment:
        buffer += b"\x00"
    return buffer


def _assemble(document, binary):
    text = json.dumps(document, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    while len(text) % 4:
        text += b" "
    binary = _pad(binary)
    total = 12 + 8 + len(text) + (8 + len(binary) if binary else 0)
    out = struct.pack("<III", MAGIC, 2, total)
    out += struct.pack("<I4s", len(text), JSON_KIND) + text
    if binary:
        out += struct.pack("<I4s", len(binary), BIN_KIND) + binary
    return out


def keep_extras(path, names):
    """Drop every extra the authored data did not put there.

    Blender writes ID properties left behind by add-ons as glTF extras, and a
    reader cannot tell them from ours.
    """
    data = Path(path).read_bytes()
    chunks = _split(data)
    document = json.loads(chunks[JSON_KIND].decode("utf-8"))
    for section in ("nodes", "meshes", "materials", "scenes"):
        for item in document.get(section, []):
            extras = item.get("extras")
            if not isinstance(extras, dict):
                continue
            kept = {k: v for k, v in extras.items() if k in names}
            if kept:
                item["extras"] = kept
            else:
                item.pop("extras")
    Path(path).write_bytes(_assemble(document, chunks.get(BIN_KIND, b"")))


def _runs(count, edges):
    """Split a wire into stretches between its ends and branches."""
    links = [[] for _ in range(count)]
    for index, (a, b) in enumerate(edges):
        links[a].append((b, index))
        links[b].append((a, index))
    seen = set()
    joints = [i for i, near in enumerate(links) if near and len(near) != 2]
    for start in joints + [i for i, near in enumerate(links) if len(near) == 2]:
        for step, index in links[start]:
            if index in seen:
                continue
            seen.add(index)
            run = [start, step]
            while len(links[run[-1]]) == 2 and run[-1] != start:
                onward = next((link for link in links[run[-1]] if link[1] not in seen), None)
                if onward is None:
                    break
                seen.add(onward[1])
                run.append(onward[0])
            yield run


def _off_chord(p, a, b):
    chord = [y - x for x, y in zip(a, b)]
    reach = [y - x for x, y in zip(a, p)]
    length = sum(c * c for c in chord)
    t = 0.0 if length == 0 else min(1.0, max(0.0, sum(c * r for c, r in zip(chord, reach)) / length))
    return sum((r - t * c) ** 2 for c, r in zip(chord, reach)) ** 0.5


def straighten(points, edges, tolerance):
    """Drop points closer than `tolerance` to the line their neighbours draw."""
    kept, joined, order = {}, [], []

    def keep(i):
        if i not in kept:
            kept[i] = len(order)
            order.append(tuple(points[i]))
        return kept[i]

    for run in _runs(len(points), edges):
        corners, spans = {0, len(run) - 1}, [(0, len(run) - 1)]
        while spans:
            first, last = spans.pop()
            if last - first < 2:
                continue
            far = max(range(first + 1, last), key=lambda i: _off_chord(points[run[i]], points[run[first]], points[run[last]]))
            if _off_chord(points[run[far]], points[run[first]], points[run[last]]) > tolerance:
                corners.add(far)
                spans += [(first, far), (far, last)]
        line = [keep(run[i]) for i in sorted(corners)]
        joined += list(zip(line, line[1:]))
    return order, joined


def append_lines(path, lines, mode=LINES):
    """Add one mesh per entry of `lines` to the GLB at `path`.

    Each entry is {"name", "points", "edges", "parent", "extras"}, where
    "edges" holds index tuples: pairs for LINES, triples for TRIANGLES. Points
    are glTF-space coordinates; this function does no axis conversion.
    """
    path = Path(path)
    chunks = _split(path.read_bytes())
    document = json.loads(chunks[JSON_KIND].decode("utf-8"))
    binary = bytearray(chunks.get(BIN_KIND, b""))

    document.setdefault("accessors", [])
    document.setdefault("bufferViews", [])
    document.setdefault("meshes", [])
    document.setdefault("nodes", [])
    buffers = document.setdefault("buffers", [{"byteLength": 0}])
    index_of = {node.get("name"): i for i, node in enumerate(document["nodes"])}

    def add_view(payload, alignment=4):
        while len(binary) % alignment:
            binary.append(0)
        offset = len(binary)
        binary.extend(payload)
        document["bufferViews"].append(
            {"buffer": 0, "byteOffset": offset, "byteLength": len(payload)})
        return len(document["bufferViews"]) - 1

    added = 0
    for line in lines:
        points = line["points"]
        edges = line["edges"]
        if len(points) < 2 or not edges:
            continue
        flat = b"".join(struct.pack("<3f", *p) for p in points)
        position = add_view(flat)
        document["accessors"].append({
            "bufferView": position, "componentType": FLOAT, "count": len(points),
            "type": "VEC3",
            "min": [min(p[i] for p in points) for i in range(3)],
            "max": [max(p[i] for p in points) for i in range(3)],
        })
        position_accessor = len(document["accessors"]) - 1

        small = len(points) <= 0xFFFF
        fmt = "<H" if small else "<I"
        payload = b"".join(struct.pack(fmt, i) for face in edges for i in face)
        indices = add_view(payload, 2 if small else 4)
        document["accessors"].append({
            "bufferView": indices, "componentType": USHORT if small else UINT,
            "count": sum(len(face) for face in edges), "type": "SCALAR",
        })
        index_accessor = len(document["accessors"]) - 1

        document["meshes"].append({
            "name": line["name"],
            "primitives": [{"attributes": {"POSITION": position_accessor},
                            "indices": index_accessor, "mode": mode}],
        })
        node = {"name": line["name"], "mesh": len(document["meshes"]) - 1}
        if line.get("extras"):
            node["extras"] = line["extras"]
        document["nodes"].append(node)
        child = len(document["nodes"]) - 1

        parent = line.get("parent")
        if parent is None:
            scene = document["scenes"][document.get("scene", 0)]
            scene.setdefault("nodes", []).append(child)
        else:
            document["nodes"][index_of[parent]].setdefault("children", []).append(child)
        added += 1

    buffers[0]["byteLength"] = len(_pad(bytes(binary)))
    path.write_bytes(_assemble(document, bytes(binary)))
    return added
