"""Emit nothing from a section that has no centerline.

The outer group hands the loose marker vertices to every kind section, and a
section with no edges has no curve to sample. Sample Curve then returns the
pattern origin, so a marker produced four parts instead of one and the clip
branch fired at the origin as well. Both branches are gated on the centerline
having points.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/skip_empty_sections.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

GROUPS = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
GATE = "中心線がある区間だけ"
PLACERS = ("マーカーへ部品を置く", "結束具を配置")


def add_gate(group):
    if any(node.label == GATE for node in group.nodes):
        return False
    centerline = next((n for n in group.nodes if n.label == "中心線"), None)
    if centerline is None:
        print(f"{group.name}: no centerline")
        return False

    size = group.nodes.new("GeometryNodeAttributeDomainSize")
    size.label = GATE
    size.component = "CURVE"
    group.links.new(centerline.outputs["Geometry"], size.inputs["Geometry"])
    has = group.nodes.new("ShaderNodeMath")
    has.label = "点がある"
    has.operation = "GREATER_THAN"
    group.links.new(size.outputs["Point Count"], has.inputs[0])
    has.inputs[1].default_value = 0.5

    gated = 0
    for label in PLACERS:
        placer = next((n for n in group.nodes if n.label == label), None)
        if placer is None:
            continue
        existing = placer.inputs["Selection"].links
        if existing:
            keep = group.nodes.new("FunctionNodeBooleanMath")
            keep.label = f"{label}の条件と合わせる"
            keep.operation = "AND"
            group.links.new(existing[0].from_socket, keep.inputs[0])
            group.links.new(has.outputs[0], keep.inputs[1])
            group.links.new(keep.outputs["Boolean"], placer.inputs["Selection"])
            keep.location = (placer.location.x - 220, placer.location.y - 300)
        else:
            group.links.new(has.outputs[0], placer.inputs["Selection"])
        gated += 1

    size.location = (centerline.location.x, centerline.location.y - 600)
    has.location = (centerline.location.x + 220, centerline.location.y - 600)
    print(f"{group.name}: gated {gated} placers")
    return True


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    for name in GROUPS:
        group = bpy.data.node_groups.get(name)
        if group is None:
            print(f"missing node group: {name}")
            continue
        if not add_gate(group):
            print(f"{name}: already gated")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
