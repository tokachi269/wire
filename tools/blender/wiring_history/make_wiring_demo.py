"""Add one object that exercises the new wiring features, to look at in Blender.

Nothing in the file used the outer group, so opening Blender showed no change.
This builds a single mesh whose edges carry different wire_kind values, plus a
branch and a loose marker vertex, and drives it with 柱上の配線. It sits
outside 配線案 so the export ignores it.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/make_wiring_demo.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy
from mathutils import Vector

COLLECTION = "新機能の確認"
NAME = "確認用 単線・被覆・束・分岐・マーカー"
OUTER = "柱上の配線"


def build():
    for existing in list(bpy.data.objects):
        if existing.name == NAME:
            bpy.data.objects.remove(existing, do_unlink=True)
    group = bpy.data.collections.get(COLLECTION)
    if group is None:
        group = bpy.data.collections.new(COLLECTION)
        bpy.context.scene.collection.children.link(group)

    # Runs out from the transformer's low voltage side, away from the fittings
    # so each section is easy to see on its own.
    start = Vector((0.33, -0.10, 0.0))
    points = [start,
              start + Vector((0.00, -0.45, -0.18)),
              start + Vector((0.20, -0.85, -0.30)),
              start + Vector((0.55, -1.25, -0.38)),
              start + Vector((0.95, -1.05, -0.60))]
    branch_tip = points[2] + Vector((-0.35, -0.25, -0.35))
    marker = (points[0] + points[1]) * 0.5 + Vector((0.07, 0.0, 0.0))

    mesh = bpy.data.meshes.new(NAME)
    mesh.from_pydata([tuple(p) for p in points + [branch_tip, marker]],
                     [(0, 1), (1, 2), (2, 3), (3, 4), (2, 5)], [])
    mesh.update()
    kind = mesh.attributes.new("wire_kind", "INT", "EDGE")
    for index, value in enumerate((0, 4, 1, 1, 2)):   # 単線 / 被覆 / 束 / 束 / 細線
        kind.data[index].value = value
    part = mesh.attributes.new("part", "INT", "POINT")
    part.data[6].value = 1

    obj = bpy.data.objects.new(NAME, mesh)
    group.objects.link(obj)
    obj.parent = bpy.data.objects["transformer_m_01_ROOT"]

    modifier = obj.modifiers.new("配線", "NODES")
    modifier.node_group = bpy.data.node_groups[OUTER]
    values = {
        "接続面の候補": bpy.data.collections.get("配線案の接続面候補"),
        "面を探す距離 (m)": 0.025,
        "線の半径 (m)": 0.009,
        "大きな揺らぎ (m)": 0.009,
        "細かな揺らぎ (m)": 0.00315,
        "揺らぎの種": 404,
        "間引きの許容誤差 (m)": 0.0005,
        "結束具": bpy.data.objects.get("結束具［置き換え可］"),
        "マーカーの部品": bpy.data.objects.get("結束具［置き換え可］"),
        "被覆の半径 (m)": 0.016,
        "被覆の角数": 8,
    }
    for item in modifier.node_group.interface.items_tree:
        if getattr(item, "in_out", "") != "INPUT" or item.name not in values:
            continue
        modifier.properties.inputs[item.identifier]["value"] = values[item.name]
    obj.update_tag()
    return obj


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    obj = build()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    depsgraph.update()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    parts = len([i for i in depsgraph.object_instances
                 if i.is_instance and i.parent and i.parent.original == obj])
    print(f"{obj.name}: {len(mesh.vertices)} verts, {len(mesh.polygons)} polys, {parts} instances")
    evaluated.to_mesh_clear()
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
