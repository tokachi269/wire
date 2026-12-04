"""Sweep the 被覆 sections of the outer group into a faced tube.

The sheath follows the same centerline the wire would, so the two meet exactly
at the boundary vertex: the inner group is asked for its edge-only output and
that polyline is swept with a larger circle. No wire is emitted inside, which
is what the requirement asks for. In edge-only mode the centerline passes
through unswept so the export keeps working.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/sheath_tube.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

OUTER = "柱上の配線"
SHEATH = "被覆"
RADIUS = "被覆の半径 (m)"
SIDES = "被覆の角数"
BRANCH = "被覆チューブ"


def drop_direct_links(group, collect):
    """Remove a sheath call that still reaches the join beside its switch."""
    switched = {l.from_node.name for n in group.nodes if n.label == "辺のみなら芯線を出す"
                for l in n.inputs["True"].links}
    stale = [l for l in group.links if l.to_node.name == collect.name
             and l.from_node.name in switched]
    for link in stale:
        group.links.remove(link)
    return len(stale)


def add_sheath(group):
    collect = next(node for node in group.nodes if node.label == "区間をまとめる")
    if any(node.label == BRANCH for node in group.nodes):
        dropped = drop_direct_links(group, collect)
        if dropped:
            print(f"{group.name}: removed {dropped} stale direct link(s)")
            return True
        return False
    entry = next(node for node in group.nodes if node.type == "GROUP_INPUT")
    calls = [node for node in group.nodes
             if node.bl_idname == "GeometryNodeGroup" and SHEATH in (node.label or "")]
    if not calls:
        print(f"no {SHEATH} section in {group.name}")
        return False

    radius = group.interface.new_socket(name=RADIUS, in_out="INPUT",
                                        socket_type="NodeSocketFloat")
    radius.default_value = 0.018
    radius.min_value = 0.0
    radius.description = "被覆チューブの外半径。中の電線は出力しません。"
    sides = group.interface.new_socket(name=SIDES, in_out="INPUT",
                                       socket_type="NodeSocketInt")
    sides.default_value = 6
    sides.min_value = 3

    def node(kind, label):
        made = group.nodes.new(kind)
        made.label = label
        return made

    profile = node("GeometryNodeCurvePrimitiveCircle", "被覆の断面")
    group.links.new(entry.outputs[RADIUS], profile.inputs["Radius"])
    group.links.new(entry.outputs[SIDES], profile.inputs["Resolution"])

    for index, call in enumerate(calls):
        # The inner group must hand over the centerline, not a thin wire.
        for link in list(call.inputs["辺だけ出力"].links):
            group.links.remove(link)
        call.inputs["辺だけ出力"].default_value = True
        for link in [l for l in group.links
                     if l.from_node.name == call.name and l.to_node.name == collect.name]:
            group.links.remove(link)

        spine = node("GeometryNodeMeshToCurve", f"{BRANCH} の芯線")
        group.links.new(call.outputs["Geometry"], spine.inputs["Mesh"])
        tube = node("GeometryNodeCurveToMesh", BRANCH)
        group.links.new(spine.outputs["Curve"], tube.inputs["Curve"])
        group.links.new(profile.outputs["Curve"], tube.inputs["Profile Curve"])
        tube.inputs["Fill Caps"].default_value = True

        pick = node("GeometryNodeSwitch", "辺のみなら芯線を出す")
        pick.input_type = "GEOMETRY"
        group.links.new(entry.outputs["辺だけ出力"], pick.inputs["Switch"])
        group.links.new(tube.outputs["Mesh"], pick.inputs["False"])
        group.links.new(call.outputs["Geometry"], pick.inputs["True"])
        group.links.new(pick.outputs["Output"], collect.inputs["Geometry"])

        base = call.location
        for offset, item in enumerate((spine, tube, pick)):
            item.location = (base.x + 220 + offset * 200, base.y - 200)
    profile.location = (entry.location.x, entry.location.y - 900)
    return True


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    group = bpy.data.node_groups.get(OUTER)
    if group is None:
        print(f"missing node group: {OUTER}")
    else:
        print(f"{OUTER}: {'patched' if add_sheath(group) else 'already sweeps the sheath'}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
