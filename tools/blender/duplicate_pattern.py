"""Duplicate a pole pattern and repoint its wiring at its own parts.

Blender copies a modifier's Collection and Object inputs by reference, so a
duplicated pattern keeps pointing at the original's candidate faces and clip
prototype. Measured effect: with the duplicate displaced, its wire ends stop
taking their direction from any face and five of fourteen wires change shape.
This duplicates the parts, the wiring and the candidate faces together, then
rewrites those pointers to the copies.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/duplicate_pattern.py -- --name transformer_m_02 \
      --output exports/pole_fittings_two_patterns.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

PATTERN = "transformer_m_01"
WIRING = ("01 既存経路を分けた線", "02 写真を参考に足した線")
FACES = "配線案の接続面候補"
CLIPS = "配線案の結束具原型"
SOURCES = (FACES, CLIPS)


def duplicate(source_pattern, new_name):
    pattern = bpy.data.collections[source_pattern]
    wiring = {name: bpy.data.collections[name] for name in WIRING
              if name in bpy.data.collections}
    extras = {name: bpy.data.collections[name] for name in SOURCES
              if name in bpy.data.collections}

    originals = list(pattern.all_objects)
    for collection in list(wiring.values()) + list(extras.values()):
        for obj in collection.all_objects:
            if obj not in originals:
                originals.append(obj)

    copies = {}
    for obj in originals:
        clone = obj.copy()
        if obj.data is not None:
            clone.data = obj.data.copy()
        copies[obj.name] = clone
    for obj in originals:
        parent = obj.parent
        if parent is not None and parent.name in copies:
            copies[obj.name].parent = copies[parent.name]
            copies[obj.name].matrix_parent_inverse = obj.matrix_parent_inverse.copy()

    def mirror(collection, label):
        made = bpy.data.collections.new(label)
        bpy.context.scene.collection.children.link(made)
        for obj in collection.objects:
            if obj.name in copies:
                made.objects.link(copies[obj.name])
        return made

    suffix = new_name.rsplit("_", 1)[-1]
    new_pattern = mirror(pattern, new_name)
    new_wiring = {name: mirror(coll, f"{name} {suffix}") for name, coll in wiring.items()}
    new_extras = {name: mirror(coll, f"{name} {suffix}") for name, coll in extras.items()}

    # The point of the duplicate is to be changed, not to match. What must not
    # change is which parts its wiring looks at.
    repointed = 0
    for name, collection in new_wiring.items():
        for obj in collection.objects:
            for modifier in obj.modifiers:
                if modifier.type != "NODES" or not modifier.node_group:
                    continue
                for item in modifier.node_group.interface.items_tree:
                    if getattr(item, "in_out", "") != "INPUT":
                        continue
                    entry = modifier.properties.inputs.get(item.identifier)
                    if entry is None:
                        continue
                    value = entry.get("value")
                    if isinstance(value, bpy.types.Collection) and value.name in new_extras:
                        entry["value"] = new_extras[value.name]
                        repointed += 1
                    elif isinstance(value, bpy.types.Object) and value.name in copies:
                        entry["value"] = copies[value.name]
                        repointed += 1
    print(f"copied {len(copies)} objects into {new_pattern.name}")
    print(f"repointed {repointed} modifier references")
    print("new collections:", ", ".join(
        [new_pattern.name] + [c.name for c in new_wiring.values()]
        + [c.name for c in new_extras.values()]))
    return new_pattern


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--source", default=PATTERN)
    args = parser.parse_args(argv)

    duplicate(args.source, args.name)
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
