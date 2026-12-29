"""Build the stop sign and what carries it, and export them.

Run with Blender, from the repository root:
  blender --background --factory-startup --python tools/blender/road_signs.py

Sizes come from docs/road/street_design.md. Each model stands on the ground at
the axis of its post: x runs towards the traffic, z up. The band is made for a pole of radius 1 m, to be scaled across.
"""

from math import cos, pi, sin
from pathlib import Path
import sys

import bpy

ROOT = Path(__file__).resolve().parents[2]
FACES = {"stop_board": "stop_330a.png", "stop_board_old": "stop_old.png"}
BLEND = ROOT / "assets/road/road_signs.blend"
OUTPUT = ROOT / "web/src/assets/road/road_signs.glb"

BOARD_WIDTH_M = 0.8
BOARD_BOTTOM_M = 1.9
CORNER = 68.0 / 1300.0 * BOARD_WIDTH_M
RIM_M = 0.012
RIB_M = 0.022
POST_RADIUS_M = 0.03025
POST_TOP_M = 2.6
SIDES = 12


def material(name, colour, roughness, metallic=0.0, image=None):
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    shader = made.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*colour, 1.0)
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    if image is not None:
        texture = made.node_tree.nodes.new("ShaderNodeTexImage")
        texture.image = image
        made.node_tree.links.new(texture.outputs["Color"], shader.inputs["Base Color"])
    return made


def add(name, vertices, faces, materials, slots=None, uvs=None, smooth=None):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    for item in materials:
        mesh.materials.append(item)
    for index, polygon in enumerate(mesh.polygons):
        polygon.material_index = 0 if slots is None else slots[index]
        polygon.use_smooth = smooth is not None and smooth[index]
    if uvs is not None:
        layer = mesh.uv_layers.new(name="UVMap")
        for loop in mesh.loops:
            layer.data[loop.index].uv = uvs[loop.vertex_index]
    mesh.validate()
    mesh.update()
    thing = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(thing)
    return thing


def tube(points, radius):
    vertices, faces, smooth = [], [], []
    for x, z in points:
        vertices += [(x + radius * cos(2 * pi * i / SIDES), radius * sin(2 * pi * i / SIDES), z) for i in range(SIDES)]
    for ring in range(len(points) - 1):
        for i in range(SIDES):
            j = (i + 1) % SIDES
            faces.append((ring * SIDES + i, ring * SIDES + j, (ring + 1) * SIDES + j, (ring + 1) * SIDES + i))
            smooth.append(True)
    faces.append(tuple((len(points) - 1) * SIDES + i for i in range(SIDES)))
    smooth.append(False)
    return vertices, faces, smooth


def box(low, high):
    x0, y0, z0 = low
    x1, y1, z1 = high
    corners = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    return corners, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]


def join(parts):
    vertices, faces = [], []
    for more, sides in parts:
        faces += [tuple(len(vertices) + i for i in face) for face in sides]
        vertices += more
    return vertices, faces


def board(name, face, metal):
    height = BOARD_WIDTH_M * 1144.0 / 1300.0
    top = BOARD_BOTTOM_M + height
    half = BOARD_WIDTH_M / 2.0
    # Seen from the front with y to the reader's right, clockwise from the top left.
    centres = ((-half + CORNER, top - CORNER, 180.0), (half - CORNER, top - CORNER, 90.0), (0.0, BOARD_BOTTOM_M + CORNER, -30.0))
    outline = []
    for y, z, start in centres:
        for part in range(7):
            angle = (start + 0.0 - 120.0 * part / 6.0 + (30.0 if start == 180.0 else 0.0)) * pi / 180.0
            outline.append((y + CORNER * cos(angle), z + CORNER * sin(angle)))
    count = len(outline)
    middle_z = top - height * 0.38
    front = POST_RADIUS_M + RIB_M
    ring = lambda x, scale: [(x, y * scale, middle_z + (z - middle_z) * scale) for y, z in outline]
    vertices = ring(front, 1.0) + ring(front - RIM_M, 0.985) + ring(front - 0.0012, 1.0)
    uvs = [((y + half) / BOARD_WIDTH_M, (z - BOARD_BOTTOM_M) / height) for y, z in outline] * 3
    faces = [tuple(reversed(range(count))), tuple(range(2 * count, 3 * count))]
    slots = [0, 1]
    for i in range(count):
        j = (i + 1) % count
        faces.append((i, j, count + j, count + i))
        slots.append(1)
    ribs = join([box((POST_RADIUS_M, -length / 2.0, z - 0.011), (front - 0.0012, length / 2.0, z + 0.011))
                 for length, z in ((0.55, top - 0.1), (0.24, top - 0.42))] +
                [box((-POST_RADIUS_M - 0.004, -0.045, z - 0.014), (POST_RADIUS_M + 0.004, 0.045, z + 0.014))
                 for z in (top - 0.1, top - 0.42)])
    faces += [tuple(len(vertices) + i for i in side) for side in ribs[1]]
    slots += [1] * len(ribs[1])
    vertices += ribs[0]
    uvs += [(0.0, 0.0)] * len(ribs[0])
    return add(name, vertices, faces, [face, metal], slots, uvs)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    metal = material("sign_back", (0.4, 0.41, 0.41), 0.6)
    paint = material("sign_post", (0.55, 0.55, 0.52), 0.5)
    for name, file in FACES.items():
        image = bpy.data.images.load(str(ROOT / "assets/road/signs" / file))
        image.pack()
        board(name, material("sign_face", (1.0, 1.0, 1.0), 0.42, image=image), metal)
    vertices, faces, smooth = tube(((0.0, 0.0), (0.0, POST_TOP_M)), POST_RADIUS_M)
    add("sign_post", vertices, faces, [paint], smooth=smooth)
    ring = [(cos(2 * pi * i / 24), sin(2 * pi * i / 24)) for i in range(24)]
    vertices = [(x, y, z) for z in (-0.02, 0.02) for x, y in ring]
    add("sign_band", vertices, [(i, (i + 1) % 24, 24 + (i + 1) % 24, 24 + i) for i in range(24)], [metal], smooth=[True] * 24)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND), compress=True)
    bpy.ops.export_scene.gltf(filepath=str(OUTPUT), export_format="GLB", export_yup=True, export_apply=True)
    for thing in bpy.context.scene.objects:
        size = thing.dimensions
        print("MODEL", thing.name, len(thing.data.polygons), [round(v, 3) for v in size])


try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
    sys.exit(1)
