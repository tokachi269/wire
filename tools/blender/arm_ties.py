"""Export what holds a high voltage arm beside the pole.

Run from the repository root:
  blender --background --factory-startup --python tools/blender/arm_ties.py

x runs along the route, y along the arm and z up, from the pole's axis at the
arm's height. Drawn for a pole RADIUS_M thick; the row scales it to the pole.
"""

from math import cos, pi, sin
from pathlib import Path

import bpy
from mathutils import Vector

OUTPUT = Path(__file__).resolve().parents[2] / "web/src/assets/arm_ties.glb"

RADIUS_M = 0.1
# The arm's middle and half its thickness, as web/src/render/modelAssets.ts places it.
ARM_OUT_M = 0.14
ARM_HALF_M = 0.04
TIE_SPREAD_M = 0.42
TIE_DROP_M = 0.52
BAND_PARTS = 18

vertices, faces = [], []


def add(points, polygons):
    start = len(vertices)
    vertices.extend(points)
    faces.extend(tuple(start + index for index in polygon) for polygon in polygons)


def tube(path, radius, sides=6):
    rings = []
    for index, at in enumerate(path):
        along = (path[min(index + 1, len(path) - 1)] - path[max(index - 1, 0)]).normalized()
        side = along.cross(Vector((0, 0, 1))).normalized()
        up = side.cross(along)
        rings.extend(at + side * radius * cos(2 * pi * turn / sides) + up * radius * sin(2 * pi * turn / sides)
                     for turn in range(sides))
    add(rings, [(ring * sides + turn, ring * sides + (turn + 1) % sides, (ring + 1) * sides + (turn + 1) % sides,
                 (ring + 1) * sides + turn) for ring in range(len(path) - 1) for turn in range(sides)]
        + [tuple(reversed(range(sides))), tuple((len(path) - 1) * sides + turn for turn in range(sides))])


def bar(start, end, width, thickness, face):
    """A flat bar whose wide side looks along `face`."""
    along = (end - start).normalized()
    out = (face - along * face.dot(along)).normalized() * thickness / 2
    side = along.cross(out).normalized() * width / 2
    corners = [end_at + out * a + side * b for end_at in (start, end) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    add(corners, [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)])


def band(height, tall, thick):
    """A strap round the pole, closed by a lug on the arm's side."""
    ring = []
    for turn in range(BAND_PARTS):
        angle = 2 * pi * turn / BAND_PARTS
        for radius, z in ((RADIUS_M + 0.001, -1), (RADIUS_M + 0.001 + thick, -1),
                          (RADIUS_M + 0.001 + thick, 1), (RADIUS_M + 0.001, 1)):
            ring.append(Vector((radius * cos(angle), radius * sin(angle), height + z * tall / 2)))
    polygons = []
    for turn in range(BAND_PARTS):
        here, there = turn * 4, (turn + 1) % BAND_PARTS * 4
        polygons += [(here + i, there + i, there + (i + 1) % 4, here + (i + 1) % 4) for i in range(3)]
    add(ring, polygons)


def nut(at, radius=0.013, length=0.012):
    tube([at, at + Vector((length, 0, 0))], radius)


def build():
    # The bolt that goes round the pole and through the arm.
    reach = RADIUS_M + 0.008
    front = ARM_OUT_M + ARM_HALF_M
    bend = [Vector((-reach * sin(pi * step / 10), reach * cos(pi * step / 10), 0)) for step in range(11)]
    tube([Vector((front + 0.028, reach, 0)), *bend, Vector((front + 0.028, -reach, 0))], 0.0075)
    for side in (-1, 1):
        nut(Vector((front, side * reach, 0)))
    band(-TIE_DROP_M, 0.045, 0.005)
    foot = Vector((RADIUS_M + 0.012, 0, -TIE_DROP_M))
    for side in (-1, 1):
        head = Vector((ARM_OUT_M - ARM_HALF_M - 0.004, side * TIE_SPREAD_M, -0.005))
        bar(foot + Vector((0.004 * side, side * 0.012, 0)), head, 0.034, 0.006, Vector((1, 0, 0)))
        tube([head + Vector((-0.016, 0, 0)), head + Vector((0.004, 0, 0))], 0.012)
    nut(Vector((RADIUS_M + 0.004, 0, -TIE_DROP_M)), 0.014, 0.024)


bpy.ops.wm.read_factory_settings(use_empty=True)
build()
mesh = bpy.data.meshes.new("arm_ties")
mesh.from_pydata([tuple(at) for at in vertices], [], faces)
mesh.validate()
material = bpy.data.materials.new("galv")
material.use_nodes = True
shader = material.node_tree.nodes["Principled BSDF"]
shader.inputs["Base Color"].default_value = (0.36, 0.37, 0.37, 1)
shader.inputs["Metallic"].default_value = 0.25
shader.inputs["Roughness"].default_value = 0.45
mesh.materials.append(material)
for polygon in mesh.polygons:
    polygon.use_smooth = len(polygon.vertices) == 4 and polygon.area < 0.002
item = bpy.data.objects.new("arm_ties", mesh)
bpy.context.scene.collection.objects.link(item)
bpy.context.view_layer.objects.active = item
item.select_set(True)
bpy.ops.object.mode_set(mode="EDIT")
bpy.ops.mesh.select_all(action="SELECT")
bpy.ops.mesh.normals_make_consistent(inside=False)
bpy.ops.object.mode_set(mode="OBJECT")
bpy.ops.export_scene.gltf(filepath=str(OUTPUT), export_format="GLB", export_yup=True, export_texcoords=False)
print("arm ties:", len(mesh.polygons), "faces")
