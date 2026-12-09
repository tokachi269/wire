"""Export the edited Fittings collection without generating or placing parts.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend --python tools/blender/export_fittings.py
Use -- --output path/to/file.glb for a separate verification export.
"""

import argparse
import sys
from pathlib import Path

import bpy
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
import glb_lines

WIRING = "配線案"
EDGE_ONLY = "辺だけ出力"
PARTS_ONLY = "部品だけ出力"
RADIUS = "線の半径 (m)"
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
    view_layer.objects.active = roots[0]
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=str(output),
        export_format="GLB",
        use_selection=True,
        export_yup=True,
        export_extras=True,
        export_apply=False,
        export_cameras=False,
        export_lights=False,
    )
    count = glb_lines.append_lines(output, collect_wiring(roots))
    print(f"appended {count} wire polylines as LINES")
    made = glb_lines.append_lines(output, collect_parts(roots), glb_lines.TRIANGLES)
    print(f"appended {made} faced part meshes as TRIANGLES")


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


def collect_wiring(roots):
    """Read the wiring drafts as polylines in their own pattern root's frame."""
    collection = bpy.data.collections.get(WIRING)
    if collection is None:
        return []
    restore = []
    for obj in collection.all_objects:
        for modifier in obj.modifiers:
            if modifier.type == "NODES" and modifier.node_group:
                before = socket_value(modifier, EDGE_ONLY)
                if before is False:
                    socket_value(modifier, EDGE_ONLY, True)
                    restore.append((modifier, before))
        obj.update_tag()

    lines = []
    depsgraph = bpy.context.evaluated_depsgraph_get()
    depsgraph.update()
    for obj in sorted(collection.all_objects, key=lambda o: o.name):
        root = owning_root(obj, roots)
        if root is None:
            raise ValueError(f"{obj.name} hangs under no pattern root")
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        matrix = TO_YUP @ root.matrix_world.inverted() @ obj.matrix_world
        if mesh.polygons:
            raise ValueError(f"{obj.name} still exports faces; {EDGE_ONLY} did not apply")
        radius = next((socket_value(m, RADIUS) for m in obj.modifiers
                       if m.type == "NODES" and m.node_group), None)
        lines.append({
            "name": obj.name,
            "points": [tuple(matrix @ v.co) for v in mesh.vertices],
            "edges": [tuple(e.vertices) for e in mesh.edges],
            "parent": root.name,
            "extras": {"wire_radius_m": radius} if radius is not None else None,
        })
        evaluated.to_mesh_clear()

    for modifier, before in restore:
        socket_value(modifier, EDGE_ONLY, before)
    return lines


def collect_parts(roots):
    """Read the faced parts of the wiring: sheath tubes, clips and covers."""
    collection = bpy.data.collections.get(WIRING)
    if collection is None:
        return []
    touched = []
    for obj in collection.all_objects:
        for modifier in obj.modifiers:
            if modifier.type != "NODES" or not modifier.node_group:
                continue
            if socket_value(modifier, PARTS_ONLY) is None:
                continue
            socket_value(modifier, PARTS_ONLY, True)
            socket_value(modifier, EDGE_ONLY, False)
            touched.append(modifier)
        obj.update_tag()

    meshes = []
    depsgraph = bpy.context.evaluated_depsgraph_get()
    depsgraph.update()
    for obj in sorted(collection.all_objects, key=lambda o: o.name):
        root = owning_root(obj, roots)
        if root is None:
            raise ValueError(f"{obj.name} hangs under no pattern root")
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        # A wire with no clip and no sheath evaluates to nothing in this mode.
        if mesh is not None and mesh.polygons:
            mesh.calc_loop_triangles()
            matrix = TO_YUP @ root.matrix_world.inverted() @ obj.matrix_world
            meshes.append({
                "name": f"{obj.name} 部品",
                "points": [tuple(matrix @ v.co) for v in mesh.vertices],
                "edges": [tuple(t.vertices) for t in mesh.loop_triangles],
                "parent": root.name,
                "extras": None,
            })
        evaluated.to_mesh_clear()

    for modifier in touched:
        socket_value(modifier, PARTS_ONLY, False)
    return meshes


if __name__ == "__main__":
    repo = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=repo / "web/src/assets/pole_fittings.glb")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    export_fittings(args.output)
