"""Place a single part on a wire from a loose vertex marker.

Mesh to Curve drops loose vertices, so a marker never becomes a control point
and never changes the route, while still being an ordinary vertex to select and
move. The part lands on the generated centerline nearest the marker, turned by
the centerline's tangent.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/place_marker_parts.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

GROUPS = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
ATTRIBUTE = "part"
ALONG = "wire_marker_t"
PART_SOCKET = "マーカーの部品"
BRANCH = "マーカーの部品を配置"


def place_markers(group):
    if any(node.label == BRANCH for node in group.nodes):
        return False
    entry = next(node for node in group.nodes if node.type == "GROUP_INPUT")
    split = next(node for node in group.nodes if node.label == "辺からカーブにする")
    centerline = next(node for node in group.nodes if node.label == "中心線")
    join = next(node for node in group.nodes if node.label == "線と結束具")

    socket = group.interface.new_socket(
        name=PART_SOCKET, in_out="INPUT", socket_type="NodeSocketObject")
    socket.description = "孤立頂点の part 属性が0でないところへ置く部品。"

    def node(kind, label):
        made = group.nodes.new(kind)
        made.label = label
        return made

    attribute = node("GeometryNodeInputNamedAttribute", "頂点の part")
    attribute.data_type = "INT"
    attribute.inputs["Name"].default_value = ATTRIBUTE
    marked = node("FunctionNodeCompare", "part が0でない頂点")
    marked.data_type = "INT"
    marked.operation = "NOT_EQUAL"
    # Compare keeps a socket per data type and only enables the matching pair.
    left, right = [socket for socket in marked.inputs if socket.enabled][:2]
    group.links.new(attribute.outputs["Attribute"], left)
    right.default_value = 0

    points = node("GeometryNodeMeshToPoints", BRANCH)
    points.mode = "VERTICES"
    group.links.new(split.outputs["Mesh"], points.inputs["Mesh"])
    group.links.new(marked.outputs["Result"], points.inputs["Selection"])

    # Sample Nearest returns index 0 for a curve, which dropped every part on
    # the start of the wire. It needs a point cloud, so the centerline is
    # converted on this branch only, carrying its own position along it.
    parameter = node("GeometryNodeSplineParameter", "中心線上の位置")
    carry = node("GeometryNodeStoreNamedAttribute", "最寄り探索用の位置")
    carry.domain = "POINT"
    carry.data_type = "FLOAT"
    carry.inputs["Name"].default_value = ALONG
    group.links.new(centerline.outputs["Geometry"], carry.inputs["Geometry"])
    group.links.new(parameter.outputs["Factor"], carry.inputs["Value"])

    cloud = node("GeometryNodeCurveToPoints", "最寄り探索用の点")
    cloud.mode = "EVALUATED"
    group.links.new(carry.outputs["Geometry"], cloud.inputs["Curve"])

    position = node("GeometryNodeInputPosition", "マーカーの位置")
    nearest = node("GeometryNodeSampleNearest", "中心線の最寄り点")
    nearest.domain = "POINT"
    group.links.new(cloud.outputs["Points"], nearest.inputs["Geometry"])
    group.links.new(position.outputs["Position"], nearest.inputs["Sample Position"])

    stored = node("GeometryNodeInputNamedAttribute", "最寄り点の位置")
    stored.data_type = "FLOAT"
    stored.inputs["Name"].default_value = ALONG
    along = node("GeometryNodeSampleIndex", "最寄り点までの割合")
    along.data_type = "FLOAT"
    along.domain = "POINT"
    group.links.new(cloud.outputs["Points"], along.inputs["Geometry"])
    group.links.new(stored.outputs["Attribute"], along.inputs["Value"])
    group.links.new(nearest.outputs["Index"], along.inputs["Index"])

    sample = node("GeometryNodeSampleCurve", "部品の位置と向き")
    sample.mode = "FACTOR"
    group.links.new(centerline.outputs["Geometry"], sample.inputs["Curves"])
    group.links.new(along.outputs["Value"], sample.inputs["Factor"])

    # The marker only says where along the wire, so the part sits on the
    # centerline rather than at the vertex the author happened to drop.
    snapped = node("GeometryNodeSetPosition", "部品を中心線に乗せる")
    group.links.new(points.outputs["Points"], snapped.inputs["Geometry"])
    group.links.new(sample.outputs["Position"], snapped.inputs["Position"])

    source = node("GeometryNodeObjectInfo", "指定したマーカーの部品")
    group.links.new(entry.outputs[PART_SOCKET], source.inputs["Object"])
    turn = node("FunctionNodeAxesToRotation", "部品の向きを線から決める")
    group.links.new(sample.outputs["Tangent"], turn.inputs["Primary Axis"])
    group.links.new(sample.outputs["Normal"], turn.inputs["Secondary Axis"])

    instance = node("GeometryNodeInstanceOnPoints", "マーカーへ部品を置く")
    group.links.new(snapped.outputs["Geometry"], instance.inputs["Points"])
    group.links.new(source.outputs["Geometry"], instance.inputs["Instance"])
    group.links.new(turn.outputs["Rotation"], instance.inputs["Rotation"])
    group.links.new(instance.outputs["Instances"], join.inputs["Geometry"])

    column = min(n.location.x for n in group.nodes) - 200
    made = (attribute, marked, points, parameter, carry, cloud, position,
            nearest, stored, along, sample, snapped, source, turn, instance)
    for index, item in enumerate(made):
        item.location = (column + (index % 4) * 220, -1400 - (index // 4) * 240)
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
        print(f"{name}: {'patched' if place_markers(group) else 'already places markers'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
