"""Build the boards, posts and mirrors that stand along a road, and export them.

Run with Blender, from the repository root:
  blender --background --factory-startup --python tools/blender/road_signs.py

Sizes come from docs/road/street_design.md. x runs towards the traffic, y to
the reader's right and z up, from the axis of the post. A board and a mirror are
drawn about their own middle, a post from the ground. The band is made for a
pole of radius 1 m, to be scaled across.
"""

from math import cos, pi, radians, sin
from pathlib import Path
import sys

import bpy

ROOT = Path(__file__).resolve().parents[2]
FACES = ROOT / "assets/road/signs/faces.png"
BACKS = ROOT / "assets/road/signs/backs.png"
BLEND = ROOT / "assets/road/road_signs.blend"
OUTPUT = ROOT / "web/src/assets/road/road_signs.glb"

FACES_PX = 1024
BACKS_PX = 512
# Where tools/sign_backs.py puts them: left, top, right, bottom.
SHEET, RAIL, COAT = (0, 0, 256, 256), (0, 272, 448, 320), (272, 0, 320, 256)
PLAIN = (120 / BACKS_PX, 1.0 - 90 / BACKS_PX)
RAIL_M = 0.036
STOP_M = (0.8, 0.8 * 1144.0 / 1300.0)
STOP_CORNER_M = 68.0 / 1300.0 * STOP_M[0]
RIM_M = 0.012
RIB_M = 0.022
POST_RADIUS_M = 0.03025
POST_TOP_M = 2.6
MIRROR_RADIUS_M = 0.4
MIRROR_POST_RADIUS_M = 0.03815
MIRROR_POST_TOP_M = 2.75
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


class Shape:
    def __init__(self):
        self.vertices, self.uvs, self.faces, self.slots, self.smooth = [], [], [], [], []

    def add(self, vertices, faces, slot=0, smooth=False, uvs=None):
        start = len(self.vertices)
        self.vertices += vertices
        self.uvs += uvs if uvs is not None else [PLAIN] * len(vertices)
        for face in faces:
            self.faces.append(tuple(start + index for index in face))
            self.slots.append(slot)
            self.smooth.append(smooth)

    def make(self, name, materials):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.vertices, [], self.faces)
        for item in materials:
            mesh.materials.append(item)
        for index, polygon in enumerate(mesh.polygons):
            polygon.material_index = self.slots[index]
            polygon.use_smooth = self.smooth[index]
        layer = mesh.uv_layers.new(name="UVMap")
        for loop in mesh.loops:
            layer.data[loop.index].uv = self.uvs[loop.vertex_index]
        mesh.validate()
        mesh.update()
        thing = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(thing)


def tube(points, radius):
    """Its picture goes round to the far side and back, so that it meets itself."""
    row = SIDES + 1
    angles = [2 * pi * i / SIDES for i in range(row)]
    vertices = [(x + radius * cos(a), radius * sin(a), z) for x, z in points for a in angles]
    uvs = [backs(COAT, 0.03 + 0.94 * abs(1 - 2 * i / SIDES), 0.01 + 0.98 * z / points[-1][1]) for _, z in points for i in range(row)]
    faces = [(ring * row + i, ring * row + i + 1, (ring + 1) * row + i + 1, (ring + 1) * row + i)
             for ring in range(len(points) - 1) for i in range(SIDES)]
    return vertices, faces, [tuple((len(points) - 1) * row + i for i in range(SIDES))], uvs


def clamp():
    """Half a ring round the back of the post, whose ears are bolted to the rail."""
    shape = Shape()
    high, thick, ear = 0.013, 0.003, 0.064
    inner, outer = POST_RADIUS_M + 0.0008, POST_RADIUS_M + 0.0008 + thick
    steps = 10
    rail = POST_RADIUS_M - 0.0005
    bend = [(radius * cos(a), radius * sin(a)) for a in [pi / 2 + pi * i / steps for i in range(steps + 1)] for radius in (outer,)]
    line = [(rail - thick, ear), (rail - thick, outer)] + bend[1:-1] + [(rail - thick, -outer), (rail - thick, -ear)]
    strip = [(x, y, z) for x, y in line for z in (-high, high)]
    shape.add(strip, [(2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1) for i in range(len(line) - 1)], 0)
    for side in (high, -high):
        ring = [(x, y, side) for x, y in line]
        inside = [(x * inner / outer if 2 <= i < len(line) - 2 else rail, y * inner / outer if 2 <= i < len(line) - 2 else y, side)
                  for i, (x, y) in enumerate(line)]
        count = len(ring)
        quads = [(i, i + 1, count + i + 1, count + i) for i in range(count - 1)]
        shape.add(ring + inside, quads if side > 0 else [tuple(reversed(quad)) for quad in quads], 0)
    for y in (-0.049, 0.049):
        for radius, x0, x1, sides in ((0.0105, rail - thick, rail - thick - 0.008, 6), (0.005, rail - thick - 0.008, rail - thick - 0.016, 6)):
            around = [(y + radius * cos(2 * pi * i / sides), radius * sin(2 * pi * i / sides)) for i in range(sides)]
            shape.add([(x0, *at) for at in around] + [(x1, *at) for at in around],
                      [(i, sides + i, sides + (i + 1) % sides, (i + 1) % sides) for i in range(sides)] + [tuple(reversed(range(sides, 2 * sides)))], 0,
                      uvs=[backs(RAIL, 0.46, 0.5)] * (2 * sides))
    return shape


def box(low, high):
    corners = [(x, y, z) for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])]
    return corners, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]


def rounded(corners, radius, parts=4):
    """The outline through convex corners, given clockwise as the reader sees them."""
    out = []
    count = len(corners)
    for index, (y, z) in enumerate(corners):
        def way(other):
            dy, dz = other[0] - y, other[1] - z
            length = (dy * dy + dz * dz) ** 0.5
            return dy / length, dz / length
        before, after = way(corners[index - 1]), way(corners[(index + 1) % count])
        half_cos = ((1 + before[0] * after[0] + before[1] * after[1]) / 2) ** 0.5
        half_sin = (1 - half_cos * half_cos) ** 0.5
        cut = radius * half_cos / half_sin
        start = (y + before[0] * cut, z + before[1] * cut)
        end = (y + after[0] * cut, z + after[1] * cut)
        for part in range(parts + 1):
            t = part / parts
            a, b, c = (1 - t) ** 2, 2 * t * (1 - t), t * t
            out.append((a * start[0] + b * y + c * end[0], a * start[1] + b * z + c * end[1]))
    return out


def cell(column, row, size, shown=1.0, turned=False):
    """Where a face lies in the picture, as (0..1, 0..1) from its lower left."""
    def place(u, v):
        u = 1.0 - u if turned else u
        u, v = 0.5 + (u - 0.5) * shown, 0.5 + (v - 0.5) * shown
        return (column + u * size) / FACES_PX, 1.0 - (row + (1.0 - v) * size) / FACES_PX
    return place


def backs(box, u, v):
    """Into a part of the picture of backs, from its lower left."""
    return (box[0] + u * (box[2] - box[0])) / BACKS_PX, 1.0 - (box[3] - v * (box[3] - box[1])) / BACKS_PX


def split(outline, at, along):
    """Both sides of a line across the outline, and the outline with the points where it is crossed."""
    away = lambda point: (point[0] - at[0]) * along[1] - (point[1] - at[1]) * along[0]
    sides, whole = ([], []), []
    for index, point in enumerate(outline):
        after = outline[(index + 1) % len(outline)]
        here, there = away(point), away(after)
        sides[here > 0].append(point)
        whole.append(point)
        if (here > 0) != (there > 0):
            t = here / (here - there)
            crossing = (point[0] + (after[0] - point[0]) * t, point[1] + (after[1] - point[1]) * t)
            for side in sides:
                side.append(crossing)
            whole.append(crossing)
    return sides, whole, away


def board(name, outline, size, place, ribs, materials, fold=None):
    width, height = size
    front = POST_RADIUS_M + RIB_M
    pieces, whole, stand = [outline], outline, lambda x, y, z: (x, y, z)
    if fold is not None:
        at, turn_deg, angle_deg = fold
        along = (cos(radians(turn_deg)), sin(radians(turn_deg)))
        pieces, whole, away = split(outline, at, along)

        def stand(x, y, z):
            far = away((y, z))
            if far <= 0:
                return x, y, z
            shift = far * (1 - cos(radians(angle_deg)))
            return x - far * sin(radians(angle_deg)), y - along[1] * shift, z + along[0] * shift
    shape = Shape()
    reach = max((y * y + z * z) ** 0.5 for y, z in outline)
    # Only a round board has the rim that is in the picture.
    inside = 0.5 / reach * (0.985 if len(outline) == 32 else 0.9)
    back_uv = lambda points: [backs(SHEET, 0.5 - y * inside, 0.5 + z * inside) for y, z in points]
    face_uv = lambda points: [place(y / width + 0.5, z / height + 0.5) for y, z in points]
    for piece in pieces:
        shape.add([stand(front, y, z) for y, z in piece], [tuple(reversed(range(len(piece))))], 0, uvs=face_uv(piece))
        shape.add([stand(front - 0.0012, y, z) for y, z in piece], [tuple(range(len(piece)))], 1, uvs=back_uv(piece))
    count = len(whole)
    shape.add([stand(front, y, z) for y, z in whole] + [stand(front - RIM_M, y * 0.985, z * 0.985) for y, z in whole],
              [(i, (i + 1) % count, count + (i + 1) % count, count + i) for i in range(count)], 1)
    for length, z in ribs:
        ends = [-length / 2, length / 2]
        if fold is not None:
            crossed = at[0] + (z - at[1]) * along[0] / along[1]
            ends[1:1] = [crossed] if ends[0] < crossed < ends[1] else []
        for start, end in zip(ends, ends[1:]):
            corners, sides = box((POST_RADIUS_M, start, z - RAIL_M / 2), (front - 0.0014, end, z + RAIL_M / 2))
            shape.add([stand(*corner) for corner in corners], sides[1:], 1)
            shape.add([stand(*corner) for corner in corners[:4]], sides[:1], 1,
                      uvs=[backs(RAIL, 0.5 - y / length, 0.5 + (at_z - z) / RAIL_M) for _, y, at_z in corners[:4]])
    shape.make(name, materials)


def boards(materials):
    width, height = STOP_M
    # What the corners take off the point is not in the picture.
    centres = ((-width / 2 + STOP_CORNER_M, height / 2 - STOP_CORNER_M, 210.0), (width / 2 - STOP_CORNER_M, height / 2 - STOP_CORNER_M, 90.0),
               (0.0, -height / 2 + STOP_CORNER_M, -30.0))
    stop = [(y + STOP_CORNER_M * cos(radians(start - 20.0 * part)), z + STOP_CORNER_M * sin(radians(start - 20.0 * part)))
            for y, z, start in centres for part in range(7)]
    ribs = ((0.55, height / 2 - 0.1), (0.24, height / 2 - 0.42))
    for name, column in (("stop_board", 0), ("stop_board_old", 512)):
        board(name, stop, STOP_M, cell(column, 0, 512), ribs, materials)
        board(name + "_bent", stop, STOP_M, cell(column, 0, 512), ribs, materials, ((0.09, 0.0), 82.0, 24.0))
    disc = [(0.3 * sin(2 * pi * i / 32), 0.3 * cos(2 * pi * i / 32)) for i in range(32)]
    for index, name in enumerate(("speed_30", "no_parking", "no_entry")):
        place = cell(256 * index, 512, 256, 0.965)
        board(name, disc, (0.6, 0.6), place, ((0.36, 0.13), (0.36, -0.13)), materials)
        board(name + "_bent", disc, (0.6, 0.6), place, ((0.36, 0.13), (0.36, -0.13)), materials, ((0.1, -0.1), 52.0 + 30.0 * index, 30.0))
    half = lambda w, h: [(-w / 2, h / 2), (w / 2, h / 2), (w / 2, -h / 2), (-w / 2, -h / 2)]
    flat = (0.6, 0.6 / 1.713)
    board("one_way", rounded(half(*flat), 0.03), flat, cell(768, 512, 256), ((0.4, 0.1), (0.4, -0.1)), materials)
    board("one_way_right", rounded(half(*flat), 0.03), flat, cell(768, 512, 256, turned=True), ((0.4, 0.1), (0.4, -0.1)), materials)
    walk = (0.6, 0.6 / 0.891)
    y, z = walk[0] / 2, walk[1] / 2
    board("crossing", rounded([(0.0, z), (y, -z + 0.27 * walk[1]), (y, -z), (-y, -z), (-y, -z + 0.27 * walk[1])], 0.03), walk,
          cell(0, 768, 256), ((0.3, 0.06), (0.44, -0.2)), materials)
    side = 0.45 * 2 ** 0.5
    board("school", rounded([(0.0, side / 2), (side / 2, 0.0), (0.0, -side / 2), (-side / 2, 0.0)], 0.02), (side, side),
          cell(256, 768, 256), ((0.36, 0.09), (0.36, -0.09)), materials)
    both = (0.4, 0.4 / 3.095)
    board("both_ways", rounded(half(*both), 0.012), both, cell(512, 768, 256), ((0.2, 0.0),), materials)
    care = (0.15, 0.45)
    board("care", rounded(half(*care), 0.008), care, cell(768, 768, 256), ((0.08, 0.14), (0.08, -0.14)), materials)


def mirror(materials):
    """A round mirror with its rim and hood. Slots: the glass, the orange shell."""
    around, rings = 40, 5
    curve_m = 3.0
    shape = Shape()
    front = MIRROR_POST_RADIUS_M + 0.12
    rise = lambda r: (curve_m * curve_m - r * r) ** 0.5 - (curve_m * curve_m - MIRROR_RADIUS_M ** 2) ** 0.5
    at = lambda r, i: (r * sin(2 * pi * i / around), r * cos(2 * pi * i / around))
    glass = [(front + rise(0.0), 0.0, 0.0)]
    for ring in range(1, rings + 1):
        r = MIRROR_RADIUS_M * ring / rings
        glass += [(front + rise(r), *at(r, i)) for i in range(around)]
    faces = [(0, 1 + (i + 1) % around, 1 + i) for i in range(around)]
    for ring in range(rings - 1):
        a, b = 1 + ring * around, 1 + (ring + 1) * around
        faces += [(a + i, a + (i + 1) % around, b + (i + 1) % around, b + i) for i in range(around)]
    shape.add(glass, faces, 0, True)
    lip = MIRROR_RADIUS_M + 0.022
    section = [(front - 0.004, MIRROR_RADIUS_M - 0.004), (front + 0.016, MIRROR_RADIUS_M + 0.004), (front + 0.016, lip),
               (front - 0.03, lip), (front - 0.075, MIRROR_RADIUS_M * 0.62), (front - 0.09, 0.0)]
    shell = [(x, *at(r, i)) for x, r in section for i in range(around)]
    shape.add(shell, [(ring * around + i, ring * around + (i + 1) % around, (ring + 1) * around + (i + 1) % around, (ring + 1) * around + i)
                      for ring in range(len(section) - 1) for i in range(around)], 1, True)
    # The hood keeps rain off the upper half. It is seen from below as much as from above.
    steps = 20
    for gap, turned in ((0.004, False), (0.0065, True)):
        hood = []
        for step in range(steps + 1):
            angle = radians(-78.0 + 156.0 * step / steps)
            reach = 0.17 * cos(angle * 0.95) ** 0.5
            hood += [(front - 0.02, (lip + gap) * sin(angle), (lip + gap) * cos(angle)),
                     (front + reach, (lip + gap) * sin(angle), (lip + gap) * cos(angle))]
        quads = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(steps)]
        shape.add(hood, [tuple(reversed(quad)) for quad in quads] if turned else quads, 1, True)
    shape.add(*box((0.0, -0.025, -0.16), (front - 0.07, 0.025, -0.12)), 1)
    shape.add(*box((0.0, -0.025, 0.12), (front - 0.07, 0.025, 0.16)), 1)
    shape.make("mirror", materials)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    backs_image = bpy.data.images.load(str(BACKS))
    backs_image.pack()
    metal = material("sign_back", (1.0, 1.0, 1.0), 0.55, image=backs_image)
    paint = material("sign_post", (1.0, 1.0, 1.0), 0.55, image=backs_image)
    mortar = material("mortar", (0.30, 0.29, 0.265), 0.95)
    orange = material("mirror_shell", (0.78, 0.17, 0.02), 0.45)
    glass = material("mirror_glass", (0.82, 0.84, 0.84), 0.03, 1.0)
    image = bpy.data.images.load(str(FACES))
    image.pack()
    boards([material("sign_face", (1.0, 1.0, 1.0), 0.42, image=image), metal])
    mirror([glass, orange])
    bend = lambda top: ((0.0, 0.0), (0.0, 0.2), (0.02, 0.28), (0.28, 0.76), (0.3, 0.84), (0.3, top))
    for name, points, radius, coat in (("sign_post", ((0.0, 0.0), (0.0, POST_TOP_M)), POST_RADIUS_M, paint),
                                       ("sign_post_offset", bend(POST_TOP_M), POST_RADIUS_M, paint),
                                       ("mirror_post", ((0.0, 0.0), (0.0, MIRROR_POST_TOP_M)), MIRROR_POST_RADIUS_M, orange),
                                       ("mirror_post_offset", bend(MIRROR_POST_TOP_M), MIRROR_POST_RADIUS_M, orange)):
        vertices, faces, cap, uvs = tube(points, radius)
        shape = Shape()
        shape.add(vertices, faces, 0, True, uvs)
        shape.add(vertices, cap, 0)
        shape.make(name, [coat])
    ring = [(cos(2 * pi * i / 24), sin(2 * pi * i / 24)) for i in range(24)]
    shape = Shape()
    shape.add([(x, y, z) for z in (-0.02, 0.02) for x, y in ring],
              [(i, (i + 1) % 24, 24 + (i + 1) % 24, 24 + i) for i in range(24)], 0, True)
    shape.make("sign_band", [metal])
    clamp().make("sign_clamp", [metal])
    # Poured into the hole, trowelled off a little above the ground.
    shape = Shape()
    low, high = 0.18, 0.16
    ring = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    corners = [(x * half, y * half, z) for half, z in ((low, -0.3), (low, 0.012), (high, 0.03)) for x, y in ring]
    shape.add(corners, [(8, 9, 10, 11)] + [(4 * row + i, 4 * row + (i + 1) % 4, 4 * row + 4 + (i + 1) % 4, 4 * row + 4 + i)
                                           for row in range(2) for i in range(4)])
    shape.make("footing", [mortar])
    shape = Shape()
    shape.add(*box((-0.02, -0.5, -0.02), (0.02, 0.5, 0.02)))
    shape.make("mirror_bar", [orange])
    for thing in bpy.context.scene.objects:
        bpy.context.view_layer.objects.active = thing
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.mesh.delete_loose()
        bpy.ops.object.mode_set(mode="OBJECT")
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
