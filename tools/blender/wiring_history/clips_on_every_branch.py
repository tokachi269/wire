"""Put the periodic clips on every spline, not only the first one.

The existing branch samples the centerline with Curve Index fixed at 0, so a
branched route gets all of its clips on one chain. This selects the centerline
points that cross a multiple of the spacing, measured per spline, and instances
there directly. An earlier attempt moved the points onto the exact multiple
first, which made the selection field evaluate against the moved arc lengths
and doubled the number of clips.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/clips_on_every_branch.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

GROUPS = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
BRANCH = "分岐でも結束具を置く"
# Matches 間引き用に細かく補間: one dense sample of the centerline.
SAMPLE_SPACING = 0.0125


def spread_clips(group):
    if any(node.label == BRANCH for node in group.nodes):
        return False

    def find(label):
        return next(node for node in group.nodes if node.label == label)

    centerline = find("中心線")
    spacing = find("実際の結束間隔")
    periodic = find("一定間隔の結束")
    existing = find("結束具を配置")
    join = find("線と結束具")
    clip_object = find("指定した結束具")

    def node(kind, label):
        made = group.nodes.new(kind)
        made.label = label
        return made

    def math(operation, a, b=None, label=""):
        made = node("ShaderNodeMath", label)
        made.operation = operation
        for socket, value in ((made.inputs[0], a), (made.inputs[1], b)):
            if value is None:
                continue
            if isinstance(value, bpy.types.NodeSocket):
                group.links.new(value, socket)
            else:
                socket.default_value = value
        return made.outputs[0]

    along = node("GeometryNodeSplineParameter", "スプライン内の弧長")
    step = spacing.outputs[0]
    counted = math("FLOOR", math("DIVIDE", along.outputs["Length"], step),
                   label="何個目の結束か")
    # Comparing the remainder against an assumed sample spacing caught two
    # points per interval and doubled the clips. Take the point where the
    # interval number changes instead, which needs no assumption.
    index = node("GeometryNodeInputIndex", "点の番号")
    previous = node("GeometryNodeSampleIndex", "ひとつ前の点の結束番号")
    previous.data_type = "FLOAT"
    previous.domain = "POINT"
    group.links.new(centerline.outputs["Geometry"], previous.inputs["Geometry"])
    group.links.new(counted, previous.inputs["Value"])
    group.links.new(math("SUBTRACT", index.outputs["Index"], 1.0, label="ひとつ前"),
                    previous.inputs["Index"])
    crossed = math("COMPARE", math("SUBTRACT", counted, previous.outputs["Value"]),
                   0.0, label="結束位置を跨いだ点")
    crossed = math("SUBTRACT", 1.0, crossed, label="番号が変わった点")
    # Clip zero would sit on the spline start, which the existing branch skips.
    not_start = math("GREATER_THAN", counted, 0.5, label="始点の分は除く")
    keep = node("FunctionNodeBooleanMath", "結束具を置く点")
    keep.operation = "AND"
    group.links.new(crossed, keep.inputs[0])
    group.links.new(not_start, keep.inputs[1])

    tangent = node("GeometryNodeInputTangent", "中心線の接線")
    normal = node("GeometryNodeInputNormal", "中心線の法線")
    turn = node("FunctionNodeAxesToRotation", "分岐先の結束具の向き")
    group.links.new(tangent.outputs["Tangent"], turn.inputs["Primary Axis"])
    group.links.new(normal.outputs["Normal"], turn.inputs["Secondary Axis"])

    instance = node("GeometryNodeInstanceOnPoints", BRANCH)
    group.links.new(centerline.outputs["Geometry"], instance.inputs["Points"])
    group.links.new(keep.outputs["Boolean"], instance.inputs["Selection"])
    group.links.new(clip_object.outputs["Geometry"], instance.inputs["Instance"])
    group.links.new(turn.outputs["Rotation"], instance.inputs["Rotation"])

    pick = node("GeometryNodeSwitch", "間隔指定なら分岐対応の方")
    pick.input_type = "GEOMETRY"
    group.links.new(periodic.outputs[0], pick.inputs["Switch"])
    group.links.new(existing.outputs["Instances"], pick.inputs["False"])
    group.links.new(instance.outputs["Instances"], pick.inputs["True"])

    # Removing a link taken from a multi-input socket's own list does not
    # stick; both branches then reach the join and the clips come out doubled.
    # bpy hands out a fresh wrapper per access, so `is` never matches a node
    # fetched separately. Comparing by name is what actually removes the link,
    # and without it both branches reach the join and the clips come out
    # doubled.
    for link in [l for l in group.links
                 if l.from_node.name == existing.name and l.to_node.name == join.name]:
        group.links.remove(link)
    group.links.new(pick.outputs["Output"], join.inputs["Geometry"])

    column = min(n.location.x for n in group.nodes) - 200
    made = [along, index, previous, tangent, normal, turn, keep, instance, pick]
    for index, item in enumerate(made):
        item.location = (column + (index % 4) * 220, -2600 - (index // 4) * 240)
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
        print(f"{name}: {'patched' if spread_clips(group) else 'already handles branches'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
