"""Export the edited Fittings collection without generating or placing parts.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/wiring/pole_wiring.blend --python tools/blender/export_fittings.py
Use -- --output path/to/file.glb for a separate verification export.
"""

import argparse
from contextlib import contextmanager
from math import isfinite
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
from mathutils import Matrix

try:
    from . import glb_lines
except ImportError:
    # Run as a plain script by Blender, so there is no package to import from.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import glb_lines

WIRING = "配線案"
EDITING_SCENE = "配線編集例"
FITTING_KEY = "wire_fitting_asset"
PATTERN_KEY = "wire_pattern_asset"
EDGE_ONLY = "辺だけ出力"
PARTS_ONLY = "部品だけ出力"
RADIUS = "線の半径 (m)"
SIDES = "断面の角数"
AUTHORED_EXTRAS = frozenset({"wire_socket", "wire_radius_m", "wire_sides", "wire_fitting_asset", "pole_space", "pole_share"})
# Blender is Z-up and the export runs with export_yup, which converts every
# node transform. Appended geometry has to be converted the same way.
TO_YUP = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))


def export_fittings(output):
    collection = bpy.data.collections.get("Fittings")
    if collection is None or not collection.all_objects:
        raise ValueError("Fittings collection is missing or empty")
    objects = set(collection.all_objects)
    roots = [obj for obj in objects if obj.parent not in objects]
    if not roots or any(obj.type != "EMPTY" or not obj.name.endswith("_ROOT") for obj in roots):
        raise ValueError("Each pattern must have one top-level *_ROOT Empty")
    wiring = bpy.data.collections.get(WIRING)
    export_fixed_model(output, objects, roots[0], roots=roots, drafts=wiring.all_objects if wiring else ())


def export_selection(output, objects, active, *, edges=False):
    # bpy.ops.object.select_all has no valid context in background mode. Every
    # view layer has to be cleared: a flag left set in another scene still
    # reaches use_selection and lands in the GLB as a node outside the ROOT.
    view_layer = bpy.context.view_layer
    for scene in bpy.data.scenes:
        for layer in scene.view_layers:
            for obj in layer.objects:
                obj.select_set(False, view_layer=layer)
    for obj in objects:
        if obj.name in view_layer.objects:
            obj.select_set(True)
    view_layer.objects.active = active
    bpy.ops.export_scene.gltf(
        filepath=str(output),
        export_format="GLB",
        use_selection=True,
        export_yup=True,
        export_extras=True,
        # Evaluate solid modifiers on the export copy. Fixed wiring is
        # excluded from the selection and evaluated as edges in append_wiring.
        export_apply=True,
        use_mesh_edges=edges,
        export_cameras=False,
        export_lights=False,
    )


def owning_root(obj, roots):
    """Find the pattern each wiring draft belongs to by following its parent."""
    node = obj
    while node is not None:
        if node in roots:
            return node
        node = node.parent
    return None


def socket_value(modifier, name, value=None):
    item = next((i for i in modifier.node_group.interface.items_tree
                 if getattr(i, "in_out", "") == "INPUT" and i.name == name), None)
    if item is None:
        return None
    entry = modifier.properties.inputs[item.identifier]
    if value is not None:
        entry["value"] = value
    return entry["value"]


def wiring_modifier(obj):
    return next((m for m in obj.modifiers if m.type == "NODES" and m.node_group
                 and socket_value(m, EDGE_ONLY) is not None), None)


def export_fixed_model(output, objects, active=None, *, roots=(), drafts=()):
    wiring = set(drafts)
    wiring.update(obj for obj in objects if obj.type in {"MESH", "CURVE"} and
                  ("wire_radius_m" in obj or wiring_modifier(obj) is not None or
                   (obj.type == "MESH" and obj.data.edges and not obj.data.polygons)))
    solids = objects.difference(wiring)
    guides = {}
    for obj in wiring:
        if obj.visible_get():
            if obj.type != "MESH" or obj.data.polygons:
                raise ValueError(f"{obj.name}: author fixed wiring with mesh edges only")
            parent = owning_root(obj.parent, roots or solids)
            if roots and parent is None:
                raise ValueError(f"{obj.name} hangs under no pattern root")
            guides[obj] = parent
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as staging:
        glb = Path(staging) / output.name
        export_selection(glb, solids, active or next(iter(solids)))
        append_wiring(glb, guides)
        glb_lines.keep_extras(glb, AUTHORED_EXTRAS)
        glb.replace(output)


@contextmanager
def wiring_output(obj, modifier, parts):
    restore = {}
    try:
        if modifier:
            for name, value in ((EDGE_ONLY, not parts), (PARTS_ONLY, parts)):
                before = socket_value(modifier, name)
                if before is not None and before != value:
                    restore[name] = before
                    socket_value(modifier, name, value)
            obj.update_tag()
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        try:
            yield evaluated.to_mesh()
        finally:
            evaluated.to_mesh_clear()
    finally:
        for name, value in restore.items():
            socket_value(modifier, name, value)
        if restore:
            obj.update_tag()


def append_wiring(output, guides):
    lines, parts = [], []
    for obj, parent in sorted(guides.items(), key=lambda pair: pair[0].name):
        modifier = wiring_modifier(obj)
        radius = socket_value(modifier, RADIUS) if modifier else obj.get("wire_radius_m")
        sides = socket_value(modifier, SIDES) if modifier else None
        matrix = obj.matrix_world
        if parent is not None:
            matrix = parent.matrix_world.inverted() @ matrix
        matrix = TO_YUP @ matrix
        with wiring_output(obj, modifier, parts=False) as mesh:
            if mesh.polygons:
                raise ValueError(f"{obj.name}: fixed wiring must export edges without faces")
            if mesh.edges:
                if not isinstance(radius, (float, int)) or not isfinite(radius) or radius <= 0:
                    raise ValueError(f"{obj.name}: fixed wiring requires a positive wire_radius_m")
                lines.append({
                    "name": obj.name,
                    "parent": parent.name if parent else None,
                    "points": [tuple(matrix @ v.co) for v in mesh.vertices],
                    "edges": [tuple(e.vertices) for e in mesh.edges],
                    "extras": {"wire_radius_m": radius} | ({} if sides is None else {"wire_sides": sides}),
                })
        if modifier and socket_value(modifier, PARTS_ONLY) is not None:
            with wiring_output(obj, modifier, parts=True) as mesh:
                if mesh.polygons:
                    mesh.calc_loop_triangles()
                    parts.append({
                        "name": f"{obj.name} 部品",
                        "parent": parent.name if parent else None,
                        "points": [tuple(matrix @ v.co) for v in mesh.vertices],
                        "edges": [tuple(t.vertices) for t in mesh.loop_triangles],
                    })
    if lines:
        glb_lines.append_lines(output, lines)
    if parts:
        glb_lines.append_lines(output, parts, glb_lines.TRIANGLES)


def fitting_scene(collection):
    """Scenes no longer divide the products, so the export follows whichever
    scene the group is linked into instead of owning that choice."""
    return next((scene for scene in bpy.data.scenes
                 if collection in set(scene.collection.children_recursive)), None)


def fitting_root(collection):
    roots = [obj for obj in collection.all_objects
             if obj.type == "EMPTY" and obj.name.endswith("_ROOT")]
    if len(roots) > 1:
        raise ValueError(f"{collection.name}: a group carries at most one *_ROOT Empty")
    return roots[0] if roots else None


@contextmanager
def group_at_origin(root):
    """The ROOT holds wherever the author moved the group to keep the groups
    apart in one scene, so the product is written without that offset."""
    if root is None:
        yield
        return
    before = root.matrix_basis.copy()
    root.matrix_basis = Matrix.Identity(4)
    bpy.context.view_layer.update()
    try:
        yield
    finally:
        root.matrix_basis = before
        bpy.context.view_layer.update()


def export_line_fitting(collection, output):
    scene = fitting_scene(collection)
    if scene is None:
        raise ValueError(f"{collection.name}: link the group into a scene to export it")
    bpy.context.window.scene = scene
    root = fitting_root(collection)
    objects = {obj for obj in collection.all_objects if obj is not root}
    markers = []
    try:
        with group_at_origin(root):
            for guide in list(objects):
                if not guide.get("wire_branch_curve"):
                    continue
                objects.remove(guide)
                splines = guide.data.splines
                if len(splines) != 1 or splines[0].type != "BEZIER" or len(splines[0].bezier_points) != 2:
                    raise ValueError(f"{guide.name}: the branch bend needs two Bézier points")
                start, end = splines[0].bezier_points
                for name, point in (("route_start", start.co), ("route_start_handle", start.handle_right),
                                    ("route_end_handle", end.handle_left), ("route_end", end.co)):
                    obj = bpy.data.objects.new(name, None)
                    scene.collection.objects.link(obj)
                    obj["wire_socket"] = name
                    obj.location = guide.matrix_world @ point
                    markers.append(obj)
                    objects.add(obj)
            export_fixed_model(output, objects)
    finally:
        for obj in markers:
            bpy.data.objects.remove(obj, do_unlink=True)


def export_wire_patterns(collection, output):
    """The chains lie apart in the scene to be told from each other, but each
    one is written along its own X axis."""
    objects = set(collection.all_objects)
    if any(obj.type != "MESH" or obj.data.polygons for obj in objects):
        raise ValueError(f"{collection.name}: draw every pattern as one chain of edges")
    before = {obj: obj.location.copy() for obj in objects}
    bpy.context.window.scene = fitting_scene(collection)
    try:
        for obj in objects:
            obj.location = (0, 0, 0)
        export_selection(output, objects, next(iter(objects)), edges=True)
        glb_lines.keep_extras(output, AUTHORED_EXTRAS)
    finally:
        for obj, location in before.items():
            obj.location = location


@contextmanager
def editing_view():
    """The export switches scenes and rewrites the selection of every view
    layer, so a run from the add-on has to put the session back where it was.
    The editing view layer owns which fixed wires are used on the transformer.
    """
    window = bpy.context.window
    scene = window.scene
    layer = bpy.context.view_layer
    selected = [obj for obj in layer.objects if obj.select_get()]
    active = layer.objects.active
    window.scene = bpy.data.scenes[EDITING_SCENE]
    try:
        yield
    finally:
        window.scene = scene
        for obj in layer.objects:
            obj.select_set(obj in selected, view_layer=layer)
        layer.objects.active = active


def export_products(repo):
    destination = repo / "web/src/assets"
    product = destination / "pole_fittings.glb"
    with editing_view():
        # Finish all modifier evaluations before replacing any products.
        with TemporaryDirectory(dir=destination) as staging:
            pending = Path(staging)
            export_fittings(pending / product.name)
            stale = sorted(scene.name for scene in bpy.data.scenes if scene.get(FITTING_KEY))
            if stale:
                raise ValueError(f"{', '.join(stale)}: move {FITTING_KEY} from the scene "
                                 "to the collection that holds the parts")
            for collection in bpy.data.collections:
                key = collection.get(FITTING_KEY)
                if key:
                    export_line_fitting(collection, pending / (key + ".glb"))
                patterns = collection.get(PATTERN_KEY)
                if patterns:
                    export_wire_patterns(collection, pending / (patterns + ".glb"))
            (repo / "assets/wiring/pole_wiring.glb").write_bytes((pending / product.name).read_bytes())
            for glb in pending.glob("*.glb"):
                glb.replace(destination / glb.name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="Export the M01 asset alone to this path")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    if args.output is not None:
        with editing_view():
            export_fittings(args.output)
    else:
        export_products(Path(__file__).resolve().parents[2])
