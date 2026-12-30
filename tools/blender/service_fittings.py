"""Export what holds the lines to the houses, or start the scene they live in.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/wiring/service_fittings.blend --python tools/blender/service_fittings.py
Without a scene yet, --background --factory-startup --python tools/blender/service_fittings.py -- --create
writes a new one.

Every part has its origin where docs/wire/service_lines.md puts it, x along the way the
part faces, y to its left and z up. Names end in a number: what goes before it is the
kind of the part, and parts of one kind take turns.
"""

from math import cos, pi, sin
from pathlib import Path
import sys

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
BLEND = ROOT / "assets/wiring/service_fittings.blend"
OUTPUT = ROOT / "web/src/assets/service_fittings.glb"

STEEL = (0.34, 0.35, 0.36)
WORN_STEEL = (0.23, 0.21, 0.19)
RUBBER = (0.018, 0.019, 0.02)
PORCELAIN = (0.74, 0.73, 0.68)
BROWN = (0.2, 0.12, 0.06)
WHITE = (0.72, 0.72, 0.69)
IVORY = (0.62, 0.57, 0.45)
GREY = (0.4, 0.41, 0.41)
SMOKE = (0.05, 0.055, 0.06)


class Part:
    def __init__(self):
        self.vertices, self.faces, self.colours, self.smooth = [], [], [], []

    def face(self, corners, colour, smooth=False):
        self.faces.append(corners)
        self.colours.append(colour)
        self.smooth.append(smooth)

    def box(self, low, high, colour, chamfer=0.0):
        """Chamfered along the edges that face x."""
        (x0, y0, z0), (x1, y1, z1) = low, high
        c = chamfer
        rings = [(x0, y0, y1, z0, z1), (x1 - c, y0, y1, z0, z1)]
        if c > 0.0:
            rings.append((x1, y0 + c, y1 - c, z0 + c, z1 - c))
        base = len(self.vertices)
        for x, a, b, d, e in rings:
            self.vertices += [(x, a, d), (x, b, d), (x, b, e), (x, a, e)]
        for ring in range(len(rings) - 1):
            for i in range(4):
                j = (i + 1) % 4
                at = base + ring * 4
                self.face((at + i, at + 4 + i, at + 4 + j, at + j), colour)
        last = base + (len(rings) - 1) * 4
        self.face((last, last + 1, last + 2, last + 3), colour)
        self.face((base + 3, base + 2, base + 1, base), colour)

    def turned(self, profile, colour, axis="x", at=(0.0, 0.0, 0.0), sides=10):
        """A profile of (along, radius) turned about an axis through `at`."""
        base = len(self.vertices)
        for along, radius in profile:
            for i in range(sides):
                a, b = radius * cos(2 * pi * i / sides), radius * sin(2 * pi * i / sides)
                x, y, z = (along, a, b) if axis == "x" else (a, b, along) if axis == "z" else (b, along, a)
                self.vertices.append((at[0] + x, at[1] + y, at[2] + z))
        for ring in range(len(profile) - 1):
            for i in range(sides):
                j = (i + 1) % sides
                a = base + ring * sides
                self.face((a + i, a + j, a + sides + j, a + sides + i)[::-1], colour, True)
        last = base + (len(profile) - 1) * sides
        self.face(tuple(base + i for i in range(sides))[::-1], colour)
        self.face(tuple(last + i for i in range(sides)), colour)

    def rod(self, points, radius, colour, sides=6):
        """A bent rod through points that lie in a plane y = constant or z = constant."""
        base = len(self.vertices)
        flat = max(p[2] for p in points) - min(p[2] for p in points) < 1e-9
        for index, p in enumerate(points):
            a, b = points[max(index - 1, 0)], points[min(index + 1, len(points) - 1)]
            d = [b[k] - a[k] for k in range(3)]
            size = sum(v * v for v in d) ** 0.5
            d = [v / size for v in d]
            up = (0.0, 0.0, 1.0) if flat else (0.0, 1.0, 0.0)
            side = (d[1] * up[2] - d[2] * up[1], d[2] * up[0] - d[0] * up[2], d[0] * up[1] - d[1] * up[0])
            for i in range(sides):
                c, s = radius * cos(2 * pi * i / sides), radius * sin(2 * pi * i / sides)
                self.vertices.append(tuple(p[k] + c * side[k] + s * up[k] for k in range(3)))
        for ring in range(len(points) - 1):
            for i in range(sides):
                j = (i + 1) % sides
                a = base + ring * sides
                self.face((a + i, a + sides + i, a + sides + j, a + j), colour, True)

    def ring(self, middle, radius, thickness, colour, plane="xz", parts=10):
        points = []
        for i in range(parts + 1):
            a, b = radius * cos(2 * pi * i / parts), radius * sin(2 * pi * i / parts)
            points.append((middle[0] + a, middle[1] + (b if plane == "xy" else 0.0), middle[2] + (b if plane == "xz" else 0.0)))
        self.rod(points, thickness, colour)


def line_hook(insulator):
    """The line is tied at the origin; the wall or pole is behind."""
    part = Part()
    part.box((-0.065, -0.016, -0.075), (-0.06, 0.016, 0.075), STEEL)
    for z in (-0.042, 0.038):
        part.box((-0.062, -0.011, z), (0.018, 0.011, z + 0.004), STEEL)
    part.turned([(-0.05, 0.004), (0.054, 0.004)], STEEL, "z", sides=6)
    part.turned([(-0.036, 0.016), (-0.034, 0.024), (-0.022, 0.026), (-0.01, 0.017), (0.01, 0.017), (0.022, 0.026),
                 (0.034, 0.024), (0.036, 0.016)], insulator, "z", sides=12)
    for z in (-0.06, 0.06):
        part.turned([(-0.06, 0.006), (-0.054, 0.006)], WORN_STEEL, "x", (0.0, 0.0, z), 6)
    return part


def sleeve():
    part = Part()
    part.turned([(-0.08, 0.006), (-0.055, 0.013), (0.055, 0.013), (0.08, 0.006)], RUBBER, sides=8)
    return part


def tap_grip():
    """Clamped on the line at the origin, which runs across, and pulled along x."""
    part = Part()
    part.box((-0.02, -0.03, -0.02), (0.018, 0.03, 0.022), WORN_STEEL, 0.004)
    part.turned([(-0.035, 0.005), (0.04, 0.005)], STEEL, "z", (0.004, 0.018, 0.0), 6)
    part.ring((0.045, 0.0, 0.0), 0.024, 0.0045, STEEL, "xz")
    part.ring((0.092, 0.0, 0.0), 0.025, 0.007, BROWN, "xy")
    part.turned([(0.11, 0.0125), (0.13, 0.0105), (0.36, 0.0098), (0.42, 0.0075)], GREY, sides=8)
    return part


def line_clamp():
    """On a cable that runs along x."""
    part = Part()
    part.box((-0.024, -0.017, -0.03), (0.024, 0.017, 0.022), STEEL, 0.004)
    part.turned([(-0.03, 0.005), (0.03, 0.005)], WORN_STEEL, "y", (0.0, 0.0, -0.018), 6)
    part.ring((0.0, 0.0, -0.038), 0.012, 0.0035, STEEL, "xz")
    return part


def cable_anchor(body):
    """Hooked at the origin and pulled along x."""
    part = Part()
    for y in (-0.008, 0.008):
        part.rod([(0.0, 0.0, 0.0), (0.012, y, 0.0), (0.085, y, 0.0)], 0.0022, STEEL, 5)
    part.box((0.075, -0.013, -0.016), (0.19, 0.013, 0.016), body, 0.006)
    for x in (0.1, 0.125, 0.15):
        part.box((x, -0.0155, -0.0185), (x + 0.008, 0.0155, 0.0185), body)
    return part


def wall_eye():
    part = Part()
    part.box((-0.05, -0.013, -0.028), (-0.046, 0.013, 0.028), STEEL)
    part.rod([(-0.048, 0.0, 0.0), (-0.015, 0.0, 0.0), (-0.004, 0.0, 0.006), (0.004, 0.0, 0.0), (0.0, 0.0, -0.007)],
             0.0035, STEEL)
    return part


def cabinet(wide, high, deep, colour, seam):
    """The cable goes in above the origin, which is on the wall."""
    part = Part()
    part.box((0.0, -wide / 2, 0.016), (deep, wide / 2, high + 0.016), colour, 0.008)
    seam = 0.016 + (0.5 + seam) * high
    part.box((0.0, -wide / 2 - 0.0015, seam), (deep * 0.8, wide / 2 + 0.0015, seam + 0.003), SMOKE)
    for y in (0.0, 0.3 * wide):
        part.turned([(0.0, 0.008), (0.018, 0.008)], RUBBER, "z", (0.03, y, 0.0), 8)
    return part


def protector():
    """The cable goes in above the origin, which is on the wall."""
    part = Part()
    part.box((0.0, -0.038, 0.035), (0.03, 0.038, 0.12), IVORY, 0.004)
    part.turned([(0.0, 0.012), (0.005, 0.021), (0.115, 0.021)], SMOKE, "z", (0.042, 0.0, 0.0), 10)
    part.turned([(0.115, 0.025), (0.135, 0.025), (0.147, 0.014)], WHITE, "z", (0.042, 0.0, 0.0), 10)
    return part


def conduit_cap():
    """The mouth of the pipe, which goes on along x."""
    part = Part()
    part.turned([(-0.05, 0.012), (-0.045, 0.021), (0.0, 0.021), (0.03, 0.017)], RUBBER, sides=10)
    return part


def saddle():
    """Round a pipe along x with the wall under it, towards -z."""
    part = Part()
    base = len(part.vertices)
    turns = 6
    for x in (-0.01, 0.01):
        part.vertices += [(x, -0.03, -0.012), (x, -0.0155, -0.012)]
        part.vertices += [(x, -0.0155 * cos(pi * i / turns), 0.0155 * sin(pi * i / turns)) for i in range(turns + 1)]
        part.vertices += [(x, 0.0155, -0.012), (x, 0.03, -0.012)]
    each = turns + 5
    for i in range(each - 1):
        part.face((base + i, base + each + i, base + each + i + 1, base + i + 1), STEEL, True)
    return part


PARTS = {
    "line_hook_1": lambda: line_hook(RUBBER),
    "line_hook_2": lambda: line_hook(PORCELAIN),
    "line_hook_3": lambda: line_hook(RUBBER),
    "sleeve_1": sleeve,
    "tap_grip_1": tap_grip,
    "line_clamp_1": line_clamp,
    "cable_anchor_1": lambda: cable_anchor(RUBBER),
    "cable_anchor_2": lambda: cable_anchor(GREY),
    "wall_eye_1": wall_eye,
    "cabinet_1": lambda: cabinet(0.13, 0.21, 0.05, WHITE, -0.12),
    "cabinet_2": lambda: cabinet(0.105, 0.15, 0.045, IVORY, 0.18),
    "cabinet_3": lambda: cabinet(0.12, 0.18, 0.06, GREY, 0.0),
    "protector_1": protector,
    "conduit_cap_1": conduit_cap,
    "saddle_1": saddle,
}


def add(name, part, place):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(part.vertices, [], part.faces)
    colours = mesh.color_attributes.new(name="Color", type="FLOAT_COLOR", domain="CORNER")
    for polygon, colour, smooth in zip(mesh.polygons, part.colours, part.smooth):
        polygon.use_smooth = smooth
        for loop in polygon.loop_indices:
            colours.data[loop].color = (*colour, 1.0)
    outward = bmesh.new()
    outward.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(outward, faces=outward.faces)
    outward.to_mesh(mesh)
    outward.free()
    mesh.materials.append(bpy.data.materials["service_fitting"])
    item = bpy.data.objects.new(name, mesh)
    item.location.y = place
    bpy.context.scene.collection.objects.link(item)


def create():
    if BLEND.exists():
        raise ValueError(f"{BLEND} already exists")
    for item in list(bpy.data.objects):
        bpy.data.objects.remove(item, do_unlink=True)
    material = bpy.data.materials.new("service_fitting")
    material.use_nodes = True
    nodes = material.node_tree
    colour = nodes.nodes.new("ShaderNodeAttribute")
    colour.attribute_name = "Color"
    nodes.links.new(colour.outputs[0], nodes.nodes["Principled BSDF"].inputs["Base Color"])
    for index, (name, make) in enumerate(PARTS.items()):
        add(name, make(), index * 0.3)
    BLEND.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(BLEND))


def export():
    parts = [item for item in bpy.data.objects if item.type == "MESH"]
    if not parts:
        raise ValueError("the scene holds no part")
    for item in bpy.data.objects:
        item.select_set(item in parts)
        item.location = (0.0, 0.0, 0.0)
    options = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    wanted = {"use_selection": True, "export_selected": True, "export_colors": True, "export_vertex_color": "ACTIVE",
              "export_all_vertex_colors": False}
    bpy.ops.export_scene.gltf(filepath=str(OUTPUT), export_format="GLB", export_yup=True, export_apply=True,
                              **{key: value for key, value in wanted.items() if key in options})


if "--create" in sys.argv:
    create()
else:
    export()
