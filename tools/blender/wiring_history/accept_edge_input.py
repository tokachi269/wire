"""Let the pole wiring node groups take a face-less Mesh as well as a Curve.

The guides are Bezier with every handle set to AUTO, and the groups already
force AUTO on the first node, so only the control point positions are used.
Edges carrying the same positions therefore produce the same shape.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/accept_edge_input.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

GROUPS = ("柱上の短い配線", "柱上の短い配線・束", "柱上の短い配線・細線")
FRONT = "辺からカーブにする"


def accept_edges(group):
    if any(node.label == FRONT for node in group.nodes):
        return False
    entry = next(node for node in group.nodes if node.type == "GROUP_INPUT")
    geometry = entry.outputs["Geometry"]
    consumers = [(link.to_node, link.to_socket) for link in geometry.links]

    split = group.nodes.new("GeometryNodeSeparateComponents")
    split.label = FRONT
    to_curve = group.nodes.new("GeometryNodeMeshToCurve")
    # Mesh to Curve yields poly splines, and the handle work downstream needs
    # Bezier control points.
    as_bezier = group.nodes.new("GeometryNodeCurveSplineType")
    as_bezier.spline_type = "BEZIER"
    join = group.nodes.new("GeometryNodeJoinGeometry")
    join.label = "辺由来とカーブ由来を合わせる"

    group.links.new(geometry, split.inputs["Geometry"])
    group.links.new(split.outputs["Mesh"], to_curve.inputs["Mesh"])
    group.links.new(to_curve.outputs["Curve"], as_bezier.inputs["Curve"])
    group.links.new(as_bezier.outputs["Curve"], join.inputs["Geometry"])
    group.links.new(split.outputs["Curve"], join.inputs["Geometry"])
    for node, socket in consumers:
        group.links.new(join.outputs["Geometry"], socket)

    base = min(node.location.x for node in group.nodes if node != entry)
    for offset, node in enumerate((split, to_curve, as_bezier, join)):
        node.location = (base + offset * 200 - 820, entry.location.y - 260)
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
        print(f"{name}: {'patched' if accept_edges(group) else 'already accepts edges'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
