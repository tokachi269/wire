"""Export the shapes that repeat along a road, or start the scene they live in.

Run with Blender, from the repository root:
  blender --background assets/road/road_shapes.blend --python tools/blender/road_shapes.py
Without a scene yet, --background --factory-startup --python tools/blender/road_shapes.py -- --create
writes a new one.

x runs along the road, y across it and z up. `contour` holds the corners of the
profile the shape replaces, and has to match web/src/road_templates.ts.
"""

import json
from math import atan2, cos, hypot, sin, tan
from pathlib import Path
import sys

import bpy

ROOT = Path(__file__).resolve().parents[2]
BLEND = ROOT / "assets/road/road_shapes.blend"
OUTPUT = ROOT / "web/src/assets/road/road_shapes.glb"

LENGTH_M = 6.0
ARC_PARTS = 3
# Name, corners across and up from the walkway side, radius by corner, and how far
# the rounding reaches from a corner. A kerb lowered to 0.05 m has room for 0.025.
SHAPES = (
    ("walkway_gutter", ((-0.15, 0.0), (0.0, 0.0), (0.015, -0.15), (0.515, -0.12)), {1: 0.025, 2: 0.015}, 0.025),
    ("street_gutter", ((-0.1, 0.0), (0.0, 0.0), (0.0, -0.1), (0.25, -0.075), (0.35, -0.07)), {1: 0.025, 2: 0.015}, 0.025),
    ("island_kerb", ((-0.2, 0.12), (-0.02, 0.12), (0.0, 0.0)), {1: 0.03}, 0.03),
)


def outline(corners, radii):
    """Each face or arc part as two (across, up, along the profile, normal) ends."""
    directions = []
    reached = [0.0]
    for a, b in zip(corners, corners[1:]):
        length = hypot(b[0] - a[0], b[1] - a[1])
        directions.append(((b[0] - a[0]) / length, (b[1] - a[1]) / length))
        reached.append(reached[-1] + length)
    ends = []
    arcs = []
    for index in range(len(corners)):
        if index not in radii:
            ends.append((0.0, None))
            continue
        before, after = directions[index - 1], directions[index]
        turn = atan2(before[0] * after[1] - before[1] * after[0], before[0] * after[0] + before[1] * after[1])
        cut = radii[index] * tan(abs(turn) / 2.0)
        ends.append((cut, turn))
    for index, direction in enumerate(directions):
        normal = (-direction[1], direction[0])
        first, last = ends[index][0], ends[index + 1][0]
        a, b = corners[index], corners[index + 1]
        arcs.append((
            (a[0] + direction[0] * first, a[1] + direction[1] * first, reached[index] + first, normal),
            (b[0] - direction[0] * last, b[1] - direction[1] * last, reached[index + 1] - last, normal)))
        cut, turn = ends[index + 1]
        if turn is None:
            continue
        start = arcs[-1][1]
        side = 1.0 if turn > 0.0 else -1.0
        radius = radii[index + 1]
        centre = (start[0] + normal[0] * radius * side, start[1] + normal[1] * radius * side)
        heading = atan2(normal[1], normal[0])
        previous = start
        for part in range(1, ARC_PARTS + 1):
            angle = heading + turn * part / ARC_PARTS
            facing = (cos(angle), sin(angle))
            at = (centre[0] - facing[0] * radius * side, centre[1] - facing[1] * radius * side,
                  start[2] + 2.0 * cut * part / ARC_PARTS, facing)
            arcs.append((previous, at))
            previous = at
    return arcs


def add_shape(name, corners, radii, rounding, place):
    vertices, faces, normals, uvs = [], [], [], []
    for a, b in outline(corners, radii):
        base = len(vertices)
        for x, end in ((0.0, a), (LENGTH_M, a), (LENGTH_M, b), (0.0, b)):
            vertices.append((x, end[0], end[1]))
            normals.append((0.0, end[3][0], end[3][1]))
            uvs.append((x, end[2]))
        faces.append((base, base + 1, base + 2, base + 3))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.uv_layers.new(name="UVMap")
    for loop in mesh.loops:
        mesh.uv_layers[0].data[loop.index].uv = uvs[loop.vertex_index]
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    if hasattr(mesh, "use_auto_smooth"):
        mesh.use_auto_smooth = True
    mesh.normals_split_custom_set([normals[loop.vertex_index] for loop in mesh.loops])
    item = bpy.data.objects.new(name, mesh)
    item.location.y = place
    item["road_surface"] = "curb"
    item["length_m"] = LENGTH_M
    item["rounding_m"] = rounding
    item["contour"] = json.dumps(corners)
    bpy.context.scene.collection.objects.link(item)


def create():
    if BLEND.exists():
        raise ValueError(f"{BLEND} already exists")
    for item in list(bpy.data.objects):
        bpy.data.objects.remove(item, do_unlink=True)
    for index, (name, corners, radii, rounding) in enumerate(SHAPES):
        add_shape(name, corners, radii, rounding, index * 1.0)
    BLEND.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND))


def export():
    shapes = [item for item in bpy.data.objects if "road_surface" in item]
    if not shapes:
        raise ValueError("the scene holds no road shape")
    for item in bpy.data.objects:
        item.select_set(item in shapes)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    options = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    selected = "use_selection" if "use_selection" in options else "export_selected"
    # With export_apply the exporter of Blender 2.8 works on a copy that has lost the smooth normals.
    bpy.ops.export_scene.gltf(filepath=str(OUTPUT), export_format="GLB", export_yup=True, export_extras=True,
                              export_apply=False, **{selected: True})


if "--create" in sys.argv:
    create()
else:
    export()
