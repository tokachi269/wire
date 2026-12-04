"""Draw the short unidentified wires that surround a pole fitting pattern.

Endpoints are not authored. They are read off the parts already present, so
adding a pattern costs no endpoint design. Run with
-- --output FILE.blend [--render DIR] [--seed N] [--count N].
"""

import argparse
import math
import random
import sys
from pathlib import Path

import bpy
from mathutils import Vector

PATTERN = "transformer_m_01"
POLE = "pole_body_tapered_12m_visible10m"
CLUTTER = "clutter"

# A wire may only end where something physically holds or hides it. These are
# the five kinds of place that exist on a pole, and every one of them is a
# fitting, never a circuit decision.
TERMINAL, BUNDLE, CLAMP, BODY, BEHIND, OFFSCREEN = (
    "terminal", "bundle", "clamp", "body", "behind", "offscreen")

# Pairs a wire is allowed to span, with the weight that sets how much of the
# visible mass each kind contributes.
ROUTES = [
    (TERMINAL, BUNDLE, 3),
    (TERMINAL, CLAMP, 2),
    (TERMINAL, BEHIND, 1),
    (BUNDLE, BUNDLE, 3),
    (BUNDLE, BEHIND, 3),
    (BUNDLE, OFFSCREEN, 2),
    (CLAMP, BUNDLE, 3),
    (CLAMP, CLAMP, 2),
    (CLAMP, BEHIND, 2),
    (CLAMP, OFFSCREEN, 2),
    (BODY, BUNDLE, 1),
    (BEHIND, OFFSCREEN, 1),
]

TANK_CENTER = Vector((0.429, 0.0))
TANK_RADIUS = 0.30
TANK_TOP = 0.95


class Anchor:
    def __init__(self, kind, position, direction, owner):
        self.kind = kind
        self.position = Vector(position)
        # Direction the wire leaves by, so a wire never starts sideways out of
        # the thing that holds it.
        self.direction = Vector(direction).normalized()
        self.owner = owner


def evaluated_mesh(obj, depsgraph):
    target = obj.evaluated_get(depsgraph)
    return target, target.to_mesh()


def surface_anchors(obj, depsgraph, kind, rng, count, keep):
    """Let a part donate anchors from its own surface and normals."""
    target, mesh = evaluated_mesh(obj, depsgraph)
    matrix = obj.matrix_world
    normal_matrix = matrix.to_3x3().inverted_safe().transposed()
    candidates = []
    for index, vertex in enumerate(mesh.vertices):
        position = matrix @ vertex.co
        normal = (normal_matrix @ Vector(mesh.vertex_normals[index].vector)).normalized()
        if normal.length < 1e-6:
            continue
        if keep(position, normal):
            candidates.append((position, normal))
    target.to_mesh_clear()
    if not candidates:
        return []
    rng.shuffle(candidates)
    return [Anchor(kind, p, n, obj.name) for p, n in candidates[:count]]


def pole_radius(depsgraph):
    """Sample the real taper so clearance follows the pole, not a guess."""
    obj = bpy.data.objects.get(POLE)
    if obj is None:
        return lambda z: 0.18
    target, mesh = evaluated_mesh(obj, depsgraph)
    matrix = obj.matrix_world
    bands = {}
    for vertex in mesh.vertices:
        p = matrix @ vertex.co
        key = round(p.z * 2) / 2
        bands[key] = max(bands.get(key, 0.0), math.hypot(p.x, p.y))
    target.to_mesh_clear()
    keys = sorted(bands)

    def radius(z):
        if not keys:
            return 0.18
        key = min(keys, key=lambda k: abs(k - z))
        return bands[key]

    return radius


def collect_anchors(rng, depsgraph):
    anchors = []
    objects = bpy.data.objects

    for obj in objects:
        if obj.type == "EMPTY" and "wire_socket" in obj.keys():
            direction = (obj.matrix_world.to_3x3() @ Vector((1.0, 0.0, 0.0)))
            anchors.append(Anchor(TERMINAL, obj.matrix_world.translation, direction, obj.name))

    band = objects.get("band_1")
    if band is not None:
        # Wires enter a band from outside and are not seen again.
        anchors += surface_anchors(
            band, depsgraph, BUNDLE, rng, 26,
            lambda p, n: abs(n.z) < 0.6)

    for obj in objects:
        if not obj.name.startswith("arm_insulator"):
            continue
        anchors += surface_anchors(
            obj, depsgraph, CLAMP, rng, 6,
            lambda p, n: n.z > -0.2)

    tank = objects.get("tank")
    if tank is not None:
        anchors += surface_anchors(
            tank, depsgraph, BODY, rng, 10,
            lambda p, n: abs(n.z) < 0.5 and p.z > 0.15)

    pole = objects.get(POLE)
    if pole is not None:
        # The far side of the pole hides an end as completely as a terminal.
        anchors += surface_anchors(
            pole, depsgraph, BEHIND, rng, 18,
            lambda p, n: n.x < -0.25 and -0.6 < p.z < 1.1)

    return anchors


def boundary_anchor(origin, rng, side=None):
    """The pattern boundary is a direction, not a place.

    Placing it as a fixed point made every departing wire aim at the same few
    spots, which reads as a starburst instead of a line route.
    """
    side = rng.choice((-1.0, 1.0)) if side is None else side
    offset = Vector((rng.uniform(-0.35, 0.35), side * 3.0, rng.uniform(-0.7, 0.25)))
    return Anchor(OFFSCREEN, origin + offset,
                  (offset.x * 0.25, side, offset.z * 0.3), "boundary")


def rounded(points, radius, per_corner=6):
    """Keep a wire straight and put the curvature only at its corners.

    Smoothing the whole path is what made every run look like a dropped
    noodle. Real clutter is straight runs meeting at bends.
    """
    if len(points) < 3:
        return [p.copy() for p in points]
    out = [points[0].copy()]
    for index in range(1, len(points) - 1):
        before, corner, after = points[index - 1], points[index], points[index + 1]
        into, away = before - corner, after - corner
        if into.length < 1e-5 or away.length < 1e-5:
            continue
        reach = min(radius, into.length * 0.45, away.length * 0.45)
        enter = corner + into.normalized() * reach
        leave = corner + away.normalized() * reach
        out.append(enter)
        for step in range(1, per_corner):
            t = step / per_corner
            out.append(enter * (1 - t) ** 2 + corner * (2 * (1 - t) * t) + leave * (t * t))
        out.append(leave)
    out.append(points[-1].copy())
    return out


def densify(points, step=0.035):
    out = []
    for a, b in zip(points, points[1:]):
        pieces = max(1, int((b - a).length / step))
        for index in range(pieces):
            out.append(a.lerp(b, index / pieces))
    out.append(points[-1].copy())
    return out


def apply_sag(points, drop):
    if drop <= 0.0 or len(points) < 3:
        return points
    travelled = [0.0]
    for a, b in zip(points, points[1:]):
        travelled.append(travelled[-1] + (b - a).length)
    total = max(travelled[-1], 1e-6)
    for point, distance in zip(points, travelled):
        u = distance / total
        point.z -= drop * 4.0 * u * (1.0 - u)
    return points


def clearance(points, radius_at):
    """Push a wire out of the pole and the tank, holding its ends in place."""
    obstacles = ((Vector((0.0, 0.0)), None), (Vector((0.429, 0.0)), 0.30))
    count = len(points)
    for index in range(1, count - 1):
        p = points[index]
        # Fade the correction out at both ends; anchors sit on these surfaces.
        weight = min(index, count - 1 - index) / max(1.0, count * 0.18)
        weight = min(1.0, weight)
        for center, fixed in obstacles:
            if fixed is None:
                limit = radius_at(p.z) + 0.035
            else:
                limit = fixed + 0.03
                if not (-0.05 < p.z < 1.0):
                    continue
            offset = Vector((p.x, p.y)) - center
            distance = offset.length
            if distance < 1e-5 or distance >= limit:
                continue
            push = (offset / distance) * (limit - distance) * weight
            p.x += push.x
            p.y += push.y
    return points


def route(start, end, rng, radius_at):
    span = (end.position - start.position).length
    exit_length = min(0.18, max(0.04, span * 0.16))
    # Straight out of the fitting first, so the grip reads before the wire
    # does anything else.
    head = start.position + start.direction * exit_length
    tail = end.position + end.direction * exit_length

    control = [start.position, head]
    axis = (tail - head)
    length = max(axis.length, 1e-5)
    axis = axis / length
    side = axis.cross(Vector((0.0, 0.0, 1.0)))
    if side.length < 1e-4:
        side = Vector((1.0, 0.0, 0.0))
    side.normalize()
    up = side.cross(axis).normalized()

    # A run leaving the pattern is a line on its way somewhere, not clutter.
    leaving = OFFSCREEN in (start.kind, end.kind)
    loop = start.kind == end.kind and start.kind in (BUNDLE, CLAMP) and span < 0.9
    # Deviation is bounded in metres. Scaling it with the span is what turned
    # the long runs into noodles.
    reach = min(length, 1.1) * (0.06 if leaving else 0.30)
    middle = 1 if (leaving or length < 0.5) else 2

    # Left to the clearance pass alone, anything crossing the tank ended up
    # wrapped around it, which caged the transformer. Commit to one detour.
    detour = None
    for t in (0.25, 0.5, 0.75):
        probe = head.lerp(tail, t)
        if -0.05 < probe.z < TANK_TOP and (Vector((probe.x, probe.y)) - TANK_CENTER).length < TANK_RADIUS + 0.02:
            detour = rng.choice(("under", "past", "past"))
            break
    flank = 1.0 if (head.y + tail.y) >= 0 else -1.0

    for i in range(middle):
        t = (i + 1) / (middle + 1)
        amplitude = math.sin(math.pi * t)
        lateral = rng.uniform(-1.0, 1.0) * amplitude * reach
        vertical = rng.uniform(-0.4, 0.8) * amplitude * reach
        sag = -min(0.10, 0.055 * length) * amplitude
        if loop:
            # Slack kept at one fitting reads as a loop, not as a mistake.
            lateral += rng.choice((-1.0, 1.0)) * amplitude * reach * 1.6
            vertical -= amplitude * reach * 1.9
        point = head + axis * (length * t) + side * lateral + up * vertical
        point.z += sag
        if detour == "under":
            point.z = min(point.z, -0.12)
        elif detour == "past":
            point.y = flank * max(abs(point.y), TANK_RADIUS + 0.07)
        control.append(point)
    control += [tail, end.position]

    samples = catmull_rom(control, 9)
    for _ in range(3):
        samples = clearance(samples, radius_at)
    return samples


def pick(anchors, kind, rng, used, origin=None):
    pool = [a for a in anchors if a.kind == kind and id(a) not in used]
    if not pool:
        pool = [a for a in anchors if a.kind == kind]
    if not pool:
        return None
    if origin is not None:
        # Clutter hugs the hardware. Letting any pair match produced wires that
        # crossed the whole pattern.
        pool.sort(key=lambda a: (a.position - origin).length)
        pool = pool[:6]
    choice = rng.choice(pool)
    used.add(id(choice))
    return choice


def build(seed, count):
    rng = random.Random(seed)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    anchors = collect_anchors(rng, depsgraph)
    radius_at = pole_radius(depsgraph)

    pattern = bpy.data.collections.get(PATTERN)
    existing = bpy.data.collections.get(CLUTTER)
    if existing is not None:
        for obj in list(existing.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.collections.remove(existing)
    group = bpy.data.collections.new(CLUTTER)
    (pattern or bpy.context.scene.collection).children.link(group)

    made = 0

    def emit(name, a, b, radius):
        nonlocal made
        if a is None or b is None or (a.position - b.position).length < 0.06:
            return
        points = route(a, b, rng, radius_at)
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata([tuple(p) for p in points],
                         [(i, i + 1) for i in range(len(points) - 1)], [])
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        obj["wire_radius"] = radius
        obj["wire_ends"] = f"{a.kind}:{a.owner} -> {b.kind}:{b.owner}"
        group.objects.link(obj)
        made += 1

    # The runs you already know are drawn first and deterministically. The
    # generator only fills in the ones nobody can identify from a photo.
    terminals = {a.owner: a for a in anchors if a.kind == TERMINAL}
    side = rng.choice((-1.0, 1.0))
    for name, anchor in sorted(terminals.items()):
        if name.startswith("connect_lv"):
            emit(f"known_{name}", anchor,
                 boundary_anchor(anchor.position, rng, side), 0.009)
        elif name in ("connect_hv_0", "connect_hv_1"):
            clamp = pick(anchors, CLAMP, rng, set(), anchor.position)
            emit(f"known_{name}", anchor, clamp, 0.007)

    weights = [w for _, _, w in ROUTES]
    used = set()
    for index in range(count):
        a_kind, b_kind, _ = rng.choices(ROUTES, weights=weights, k=1)[0]
        a = pick(anchors, a_kind, rng, used)
        if a is None:
            continue
        b = (boundary_anchor(a.position, rng) if b_kind == OFFSCREEN
             else pick(anchors, b_kind, rng, used, a.position))
        emit(f"clutter_{index:02d}_{a_kind}_{b_kind}", a, b,
             round(rng.uniform(0.0025, 0.008), 4))

    print(f"anchors: " + ", ".join(
        f"{kind}={sum(1 for a in anchors if a.kind == kind)}"
        for kind in (TERMINAL, BUNDLE, CLAMP, BODY, BEHIND, OFFSCREEN)))
    print(f"wires drawn: {made}")
    return group


def render(group, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.render.resolution_x = 1100
    scene.render.resolution_y = 1400
    scene.render.film_transparent = False
    scene.display.shading.light = "STUDIO"
    scene.display.shading.show_shadows = True

    preview = bpy.data.collections.new("clutter_preview")
    scene.collection.children.link(preview)
    for obj in group.objects:
        curve = bpy.data.curves.new(obj.name + "_c", "CURVE")
        curve.dimensions = "3D"
        spline = curve.splines.new("POLY")
        points = [v.co for v in obj.data.vertices]
        spline.points.add(len(points) - 1)
        for point, co in zip(spline.points, points):
            point.co = (co.x, co.y, co.z, 1.0)
        curve.bevel_depth = obj.get("wire_radius", 0.008)
        curve.bevel_resolution = 1
        preview.objects.link(bpy.data.objects.new(obj.name + "_preview", curve))

    reference = bpy.data.collections.get("Reference")
    hidden = []
    if reference is not None:
        for layer in bpy.context.view_layer.layer_collection.children:
            if layer.collection is reference:
                hidden.append(layer)
                layer.exclude = False

    camera_data = bpy.data.cameras.new("preview_cam")
    camera_data.lens = 120
    camera = bpy.data.objects.new("preview_cam", camera_data)
    scene.collection.objects.link(camera)
    scene.camera = camera

    target = Vector((0.45, 0.0, 0.35))
    views = {
        "front": Vector((0.6, -6.5, 0.9)),
        "side": Vector((7.0, 0.2, 0.9)),
        "top": Vector((0.5, 0.01, 6.5)),
        "angled": Vector((-3.6, -4.8, 2.6)),
    }
    for name, position in views.items():
        camera.location = position
        direction = target - position
        camera.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = str(directory / f"{name}.png")
        bpy.ops.render.render(write_still=True)
        print("rendered", scene.render.filepath)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--render")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--count", type=int, default=34)
    args = parser.parse_args(argv)

    group = build(args.seed, args.count)
    if args.render:
        render(group, args.render)
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
