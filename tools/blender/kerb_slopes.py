"""Build the slopes people lay against a kerb, piece by piece, and export them.

Run with Blender, from the repository root:
  blender --background --factory-startup --python tools/blender/kerb_slopes.py

x runs from the kerb into the road, y along the kerb and z up from the road.
Every piece is 0.1 m high, to be scaled to the step it is laid against.
"""

from functools import lru_cache
from math import cos, pi, sin
from pathlib import Path
from random import Random
import sys

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
PICTURES = ROOT / "assets/road/slopes"
BLEND = ROOT / "assets/road/kerb_slopes.blend"
OUTPUT = ROOT / "web/src/assets/road/kerb_slopes.glb"

HIGH_M = 0.1
# The channel beside the kerb lies lower than the road the slope ends on.
DEEP_M = 0.045
# Where each picture is crossed: x, z and how far across the picture.
CONCRETE = ((0.0, 0.1, 0.01), (0.346, 0.056, 0.374), (0.385, 0.032, 0.434), (0.396, 0.0, 0.508))
RUBBER = ((0.0, 0.1, 0.048), (0.118, 0.087, 0.206), (0.236, 0.055, 0.37), (0.354, 0.0, 0.547))
IRON = ((0.0, 0.1, 0.048), (0.396, 0.0, 0.547))
RESIN = ((0.0, 0.1, 0.01), (0.03, 0.098, 0.1), (0.27, 0.006, 0.93), (0.275, 0.0, 0.99))
ROUND = 7
# What is laid by hand is made this long, and stretched to the opening.
BY_HAND_M = 3.0
PLATE_M = (0.43, 0.91)
BOARD_M = (0.3, 2.0)


@lru_cache
def picture(name, colour=True):
    image = bpy.data.images.load(str(PICTURES / name))
    image.pack()
    if not colour:
        image.colorspace_settings.name = "Non-Color"
    return image


def material(name, roughness, metallic=0.0, normal=False):
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    nodes, links = made.node_tree.nodes, made.node_tree.links
    shader = nodes["Principled BSDF"]
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    texture = nodes.new("ShaderNodeTexImage")
    texture.image = picture(f"{name.removeprefix('slope_')}.png")
    links.new(texture.outputs["Color"], shader.inputs["Base Color"])
    if normal:
        relief, turned = nodes.new("ShaderNodeTexImage"), nodes.new("ShaderNodeNormalMap")
        relief.image = picture(f"{normal if isinstance(normal, str) else name.removeprefix('slope_')}_normal.png", False)
        links.new(relief.outputs["Color"], turned.inputs["Color"])
        links.new(turned.outputs["Normal"], shader.inputs["Normal"])
    return made


def make(name, faces, coat, smooth=False):
    vertices, uvs, polygons = [], [], []
    for face in faces:
        polygons.append(tuple(range(len(vertices), len(vertices) + len(face))))
        for place, uv in face:
            vertices.append(place)
            uvs.append(uv)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], polygons)
    mesh.materials.append(coat)
    layer = mesh.uv_layers.new(name="UVMap")
    for loop in mesh.loops:
        layer.data[loop.index].uv = uvs[loop.vertex_index]
    mesh.validate()
    if smooth:
        mesh.shade_smooth()
        shape = bmesh.new()
        shape.from_mesh(mesh)
        bmesh.ops.remove_doubles(shape, verts=shape.verts, dist=1e-5)
        shape.to_mesh(mesh)
        shape.free()
    bpy.context.scene.collection.objects.link(bpy.data.objects.new(name, mesh))


def strip(section, half, low, high):
    return [[((x0, -half, z0), (u0, low)), ((x1, -half, z1), (u1, low)), ((x1, half, z1), (u1, high)), ((x0, half, z0), (u0, high))]
            for (x0, z0, u0), (x1, z1, u1) in zip(section, section[1:])]


def ends(section, half):
    """The cut face at either end, and down into the channel."""
    deepest = section[-1][0]
    line = [(0.0, -DEEP_M)] + [(x, z) for x, z, _ in section] + [(deepest * 0.5, -DEEP_M * 0.5)]
    uv = lambda x, z: (0.973 - 0.185 * max(z, 0.0) / HIGH_M, 0.385 - 0.349 * x / deepest)
    near = [((x, -half, z), uv(x, z)) for x, z in line]
    far = [((x, half, z), uv(x, z)) for x, z in line]
    return [list(reversed(near)), far]


def sheet(size_m, thick_m, rise_m, picture_m, bent_m=0.0):
    """A flat thing with its upper edge on the kerb, its lower one on the road."""
    deep, long = size_m
    half, steps = long / 2, 6 if bent_m else 1
    at = lambda y: bent_m * (1 - (2 * y / long) ** 2)
    top = lambda x, y: (x, y, rise_m + (thick_m - rise_m) * x / deep - at(y) * 4 * x / deep * (1 - x / deep))
    under = lambda x, y: (x, y, top(x, y)[2] - thick_m)
    uv = lambda x, y: (x / picture_m[0], (y + half) / picture_m[1])
    faces = []
    for index in range(steps):
        y0, y1 = -half + long * index / steps, -half + long * (index + 1) / steps
        rows = ((0.0, deep / 2), (deep / 2, deep)) if bent_m else ((0.0, deep),)
        for x0, x1 in rows:
            faces.append([(top(*p), uv(*p)) for p in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])
        faces.append([(under(deep, y0), uv(deep, y0)), (under(deep, y1), uv(deep, y1)), (top(deep, y1), uv(deep - thick_m, y1)), (top(deep, y0), uv(deep - thick_m, y0))])
    for y, way in ((-half, 1), (half, -1)):
        face = [(under(0, y), uv(0, y)), (under(deep, y), uv(deep, y)), (top(deep, y), uv(deep, y + way * thick_m)), (top(0, y), uv(0, y + way * thick_m))]
        faces.append(face if way > 0 else list(reversed(face)))
    return faces


def heaped(seed, reach_m, hollow):
    """Put down wet or hot and drawn off with a trowel, so no line in it is straight."""
    random = Random(seed)
    waves = [(random.uniform(0.9, 2.2) * (n + 1), random.uniform(0, 2 * pi), 1 / (n + 1.3)) for n in range(5)]
    wavy = lambda y, turn: sum(share * sin(y * pace + phase * (turn + 1)) for pace, phase, share in waves) / 2.2
    along, across = 26, 6
    half = BY_HAND_M / 2
    def place(i, j):
        y, part = -half + BY_HAND_M * i / along, j / across
        end = min(1.0, (half - abs(y)) / (0.22 + 0.08 * wavy(y, 3)))
        end = (max(end, 0.0) * (2 - max(end, 0.0))) ** 0.5
        x = part * (reach_m * (1 + 0.16 * wavy(y * 2.3, 0)) * (0.45 + 0.55 * end))
        high = HIGH_M * (0.97 + 0.05 * wavy(y * 1.7, 1)) * (1 - part) ** hollow + 0.005 * wavy(y * 5 + part * 7, 2) * sin(pi * part)
        return (x, y, (high + DEEP_M) * end - DEEP_M if part < 1 else min(0.0, (0.0 + DEEP_M) * end - DEEP_M) - 0.004)
    uv = lambda p: (p[0] / 1.2, p[1] / 1.2)
    return [[(p, uv(p)) for p in (place(i, j), place(i, j + 1), place(i + 1, j + 1), place(i + 1, j))] for i in range(along) for j in range(across)]


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    concrete = material("slope_concrete", 0.92, normal=True)
    rubber = material("slope_rubber", 0.72, normal=True)
    iron = material("slope_iron", 0.6, 0.35)
    for index in range(3):
        make(f"concrete_{index}", strip(CONCRETE, 0.2205, index / 3 + 0.004, (index + 1) / 3 - 0.004) + ends(CONCRETE, 0.2205), concrete)
    for index in range(2):
        make(f"rubber_{index}", strip(RUBBER, 0.498, index / 2 + 0.003, (index + 1) / 2 - 0.003) + ends(RUBBER, 0.498), rubber)
    for index in range(4):
        make(f"iron_{index}", strip(IRON, 0.186, index / 4 + 0.003, (index + 1) / 4 - 0.003), iron)
    for index in range(2):
        make(f"striped_{index}", strip(RUBBER, 0.498, index / 2 + 0.003, (index + 1) / 2 - 0.003) + ends(RUBBER, 0.498), material("slope_striped", 0.72, normal="rubber") if index == 0 else bpy.data.materials["slope_striped"])
    for kind in ("resin", "black"):
        make(f"{kind}_0", strip(RESIN, 0.298, 0.004, 0.996) + ends(RESIN, 0.298), material(f"slope_{kind}", 0.55, normal="resin"))
    plate = material("slope_plate", 0.62, 0.45, normal=True)
    for index, bent in enumerate((0.0, 0.012)):
        make(f"plate_{index}", sheet(PLATE_M, 0.0045, HIGH_M + 0.0045, (0.5, 0.5), bent), plate)
    board = material("slope_board", 0.9, normal=True)
    make("board_0", sheet(BOARD_M, 0.035, HIGH_M + 0.02, (0.3, 1.0)), board)
    mortar, asphalt = material("slope_mortar", 0.95, normal=True), material("slope_asphalt", 0.95, normal=True)
    for index in range(3):
        make(f"mortar_{index}", heaped(40 + index, 0.34 + 0.05 * index, 1.15), mortar, True)
        make(f"asphalt_{index}", heaped(70 + index, 0.42 + 0.06 * index, 1.45), asphalt, True)
    reach = IRON[-1][0]
    for name, way in (("ironleft_0", 1), ("ironright_0", -1)):
        place = lambda part: ((reach * cos(pi / 2 * part), way * reach * sin(pi / 2 * part), 0.0),
                              (0.558 + 0.425 * cos(pi / 2 * part), 0.018 + 0.212 * sin(pi / 2 * part)))
        top = ((0.0, 0.0, HIGH_M), (0.558, 0.018))
        fan = [[top, place(i / ROUND), place((i + 1) / ROUND)] for i in range(ROUND)]
        make(name, fan if way > 0 else [list(reversed(face)) for face in fan], iron)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND), compress=True)
    bpy.ops.export_scene.gltf(filepath=str(OUTPUT), export_format="GLB", export_yup=True, export_apply=True)
    for thing in bpy.context.scene.objects:
        print("MODEL", thing.name, len(thing.data.polygons), [round(v, 3) for v in thing.dimensions])


try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
    sys.exit(1)
