"""Add a parts-only output mode to the wiring groups.

The repository splits the output by kind: wires are face-less edges, while
tubes, clips and covers are faced meshes. Edge-only mode already drops the
parts, so there was no way to get the parts without the wires. This adds that
mode, which the export uses for its second pass.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/parts_only_output.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

INNER = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
OUTER = "柱上の配線"
MODE = "部品だけ出力"
BRANCH = "部品だけを集める"
EDGE_ONLY = "辺だけ出力"


def node(group, kind, label):
    made = group.nodes.new(kind)
    made.label = label
    return made


def add_mode(group, sources):
    """Route the faced parts around the wire, selected by a new input."""
    if any(item.name == MODE for item in group.interface.items_tree):
        return False
    socket = group.interface.new_socket(name=MODE, in_out="INPUT",
                                        socket_type="NodeSocketBool")
    socket.description = "電線を出さず、チューブ・結束具・部品だけを出します。"
    entry = next(n for n in group.nodes if n.type == "GROUP_INPUT")
    exit_node = next(n for n in group.nodes if n.type == "GROUP_OUTPUT")
    current = exit_node.inputs["Geometry"].links[0].from_socket

    collect = node(group, "GeometryNodeJoinGeometry", BRANCH)
    for source in sources:
        group.links.new(source, collect.inputs["Geometry"])

    # The parts are instances; the export reads a mesh, which needs them real.
    solid = node(group, "GeometryNodeRealizeInstances", "部品を実体にする")
    group.links.new(collect.outputs["Geometry"], solid.inputs["Geometry"])

    pick = node(group, "GeometryNodeSwitch", "部品だけか、通常の出力か")
    pick.input_type = "GEOMETRY"
    group.links.new(entry.outputs[MODE], pick.inputs["Switch"])
    group.links.new(current, pick.inputs["False"])
    group.links.new(solid.outputs["Geometry"], pick.inputs["True"])
    group.links.new(pick.outputs["Output"], exit_node.inputs["Geometry"])

    collect.location = (exit_node.location.x - 440, exit_node.location.y - 320)
    pick.location = (exit_node.location.x - 200, exit_node.location.y - 200)
    return True


def patch_inner(group):
    sources = []
    for label in ("結束具を配置", "マーカーへ部品を置く"):
        found = next((n for n in group.nodes if n.label == label), None)
        if found is not None:
            sources.append(found.outputs["Instances"])
    if not sources:
        print(f"{group.name}: no part instances to collect")
        return False
    return add_mode(group, sources)


def patch_outer(group):
    if any(item.name == MODE for item in group.interface.items_tree):
        return False
    entry = next(n for n in group.nodes if n.type == "GROUP_INPUT")
    socket = group.interface.new_socket(name=MODE, in_out="INPUT",
                                        socket_type="NodeSocketBool")
    socket.description = "電線を出さず、チューブ・結束具・部品だけを出します。"
    for call in [n for n in group.nodes if n.bl_idname == "GeometryNodeGroup"]:
        target = call.inputs.get(MODE)
        if target is not None:
            group.links.new(entry.outputs[MODE], target)
    # The sheath is itself a part, so in parts-only mode it must still appear
    # and in edge-only mode it must not.
    for pick in [n for n in group.nodes if n.label == "辺のみなら芯線を出す"]:
        edge_link = pick.inputs["Switch"].links[0].from_socket
        gate = node(group, "FunctionNodeBooleanMath", "部品だけなら芯線を出さない")
        gate.operation = "AND"
        invert = node(group, "FunctionNodeBooleanMath", "部品だけではない")
        invert.operation = "NOT"
        group.links.new(entry.outputs[MODE], invert.inputs[0])
        group.links.new(edge_link, gate.inputs[0])
        group.links.new(invert.outputs["Boolean"], gate.inputs[1])
        group.links.new(gate.outputs["Boolean"], pick.inputs["Switch"])
        gate.location = (pick.location.x - 200, pick.location.y - 200)
        invert.location = (pick.location.x - 400, pick.location.y - 200)
    return True


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    for name in INNER:
        group = bpy.data.node_groups.get(name)
        if group is None:
            print(f"missing node group: {name}")
            continue
        print(f"{name}: {'patched' if patch_inner(group) else 'already has the mode'}")
    outer = bpy.data.node_groups.get(OUTER)
    if outer is None:
        print(f"missing node group: {OUTER}")
    else:
        print(f"{OUTER}: {'patched' if patch_outer(outer) else 'already has the mode'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
