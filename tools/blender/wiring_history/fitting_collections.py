"""Gather the line fitting scenes into one scene as movable groups.

Every fitting lived in its own scene, which made a variation hard to author:
the parts could not be seen next to each other and a copy had to become yet
another scene. This turns each scene into a collection under the editing
scene, parents its parts to a ROOT Empty, and spreads the groups along +X.
The export writes each group without its ROOT offset, so moving a group or
copying it to a new place does not change the product.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/wiring/pole_wiring.blend \
      --python tools/blender/wiring_history/fitting_collections.py -- \
      --output assets/wiring/pole_wiring_collections.blend
"""

import argparse
import sys
from pathlib import Path

import bpy
from mathutils import Vector

EDITING_SCENE = "配線編集例"
FITTING_KEY = "wire_fitting_asset"
MARGIN = 0.4


def group_for(scene):
    held = [child for child in scene.collection.children if child.all_objects]
    if len(held) == 1:
        group = held[0]
    else:
        group = bpy.data.collections.new(scene.name)
        scene.collection.children.link(group)
    for child in list(scene.collection.children):
        if child is not group:
            scene.collection.children.unlink(child)
            group.children.link(child)
    for obj in list(scene.collection.objects):
        scene.collection.objects.unlink(obj)
        group.objects.link(obj)
    return group


def add_root(group, key):
    root = bpy.data.objects.new(f"{key}_ROOT", None)
    root.empty_display_size = 0.15
    group.objects.link(root)
    for obj in [obj for obj in group.all_objects if obj is not root and obj.parent is None]:
        obj.parent = root
    return root


def width_of(group, root):
    corners = [root.matrix_world.inverted() @ obj.matrix_world @ Vector(corner)
               for obj in group.all_objects if obj.type == "MESH"
               for corner in obj.bound_box]
    if not corners:
        return 0.0
    return max(c.x for c in corners) - min(c.x for c in corners)


def main(output):
    editing = bpy.data.scenes[EDITING_SCENE]
    moved = []
    for scene in [s for s in bpy.data.scenes if s.get(FITTING_KEY)]:
        key = scene[FITTING_KEY]
        group = group_for(scene)
        group[FITTING_KEY] = key
        del scene[FITTING_KEY]
        scene.collection.children.unlink(group)
        editing.collection.children.link(group)
        moved.append((key, group, add_root(group, key)))
        bpy.data.scenes.remove(scene)
    cursor = 0.0
    for key, group, root in sorted(moved, key=lambda item: item[0]):
        width = width_of(group, root)
        cursor += width / 2
        root.location = (cursor, -3.0, 0.0)
        print(f"{key}: {group.name} 幅 {width:.3f} m を x={cursor:.3f} へ")
        cursor += width / 2 + MARGIN
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(output).resolve()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="Where to save the edited file")
    main(parser.parse_args(sys.argv[sys.argv.index("--") + 1:]).output)
