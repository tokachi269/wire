"""Let the caller stop the group from recomputing every handle as AUTO.

When the outer group builds one curve for the whole mesh and then splits it by
kind, each piece already carries the tangents it had as part of the whole. The
group's first node sets every handle to AUTO, which throws those away and
leaves a single-edge section straight. This gates that node so the outer group
can keep what it inherited.

The ends are overwritten again from the nearby candidate face. In a two-point
section both points are ends, so that alone replaces every handle the section
inherited, including the one aimed along the run a branch leaves. Both are
gated here.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/keep_inherited_handles.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

GROUPS = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
SOCKET = "ハンドルを引き継ぐ"
NODE = "全制御点の向きを自動にする"
ENDS = ("始点から面の外へ向ける", "終点から面の外へ向ける")


def gate(group):
    entry = next(n for n in group.nodes if n.type == "GROUP_INPUT")
    if not any(item.name == SOCKET for item in group.interface.items_tree):
        socket = group.interface.new_socket(name=SOCKET, in_out="INPUT",
                                            socket_type="NodeSocketBool")
        socket.description = "入力が既に向きを持つカーブのとき、ハンドルを作り直しません。"

    inverted = next((n for n in group.nodes
                     if n.label == "引き継がないときだけ自動にする"), None)
    if inverted is None:
        inverted = group.nodes.new("FunctionNodeBooleanMath")
        inverted.label = "引き継がないときだけ自動にする"
        inverted.operation = "NOT"
        group.links.new(entry.outputs[SOCKET], inverted.inputs[0])

    done = []
    auto = next((n for n in group.nodes if n.label == NODE), None)
    if auto is not None and not auto.inputs["Selection"].links:
        group.links.new(inverted.outputs["Boolean"], auto.inputs["Selection"])
        inverted.location = (auto.location.x - 220, auto.location.y - 180)
        done.append(NODE)

    for label in ENDS:
        end = next((n for n in group.nodes if n.label == label), None)
        if end is None:
            continue
        gated_label = f"{label}も引き継ぐとき外す"
        if any(n.label == gated_label for n in group.nodes):
            continue
        combine = group.nodes.new("FunctionNodeBooleanMath")
        combine.label = gated_label
        combine.operation = "AND"
        existing = end.inputs["Selection"].links
        if existing:
            group.links.new(existing[0].from_socket, combine.inputs[0])
        else:
            combine.inputs[0].default_value = True
        group.links.new(inverted.outputs["Boolean"], combine.inputs[1])
        group.links.new(combine.outputs["Boolean"], end.inputs["Selection"])
        combine.location = (end.location.x - 220, end.location.y - 220)
        done.append(label)
    return done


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
        done = gate(group)
        print(f"{name}: {'gated ' + ', '.join(done) if done else 'already gated'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
