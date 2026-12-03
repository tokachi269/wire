"""Build the outer group that splits a wiring mesh by wire_kind.

A kind boundary is a break in the run, not a parameter change: the wire count
decides how many splines a run produces, so it cannot vary along one spline.
The outer group therefore separates the edges per kind, sends each set through
the existing generator with that kind's constants, and joins the results. The
inner groups are untouched.

Loose marker vertices are dropped by Separate Geometry, so they are joined
back into every section; the marker branch picks the section it sits next to.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/wire_kind_sections.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

OUTER = "柱上の配線"
KIND = "wire_kind"
PART = "part"

# Rows 0 and 1 are measured from the authored wires: the thirteen single runs
# and the one three-wire bundle. Rows 2 to 4 are placeholders with the same
# values as the rows they copy, for the author to tune.
TABLE = (
    ("単線", "柱上の短い配線",
     {"本数": 1, "広がった幅 (m)": 0.09, "束ねた幅 (m)": 0.0,
      "線ごとのばらつき (m)": 0.012, "結束間隔 (m)": 0.0, "断面の角数": 3,
      "終端で広げる長さ (m)": 0.0}),
    ("密集した束", "柱上の短い配線・束",
     {"本数": 3, "広がった幅 (m)": 0.06, "結束時の基準幅 (m)": 0.0,
      "線ごとのばらつき (m)": 0.013, "結束間隔 (m)": 0.27, "断面の角数": 5,
      "終端で広げる長さ (m)": 0.18, "始端で広げる長さ (m)": 0.0}),
    ("細線", "柱上の短い配線・細線",
     {"本数": 1, "広がった幅 (m)": 0.09, "束ねた幅 (m)": 0.0,
      "線ごとのばらつき (m)": 0.012, "結束間隔 (m)": 0.0, "断面の角数": 3,
      "終端で広げる長さ (m)": 0.0}),
    ("ばらけた複数線 (仮)", "柱上の短い配線・束",
     {"本数": 3, "広がった幅 (m)": 0.06, "結束時の基準幅 (m)": 0.0,
      "線ごとのばらつき (m)": 0.013, "結束間隔 (m)": 0.0, "断面の角数": 5,
      "終端で広げる長さ (m)": 0.18, "始端で広げる長さ (m)": 0.0}),
    ("被覆チューブ (未実装)", "柱上の短い配線",
     {"本数": 1, "広がった幅 (m)": 0.09, "束ねた幅 (m)": 0.0,
      "線ごとのばらつき (m)": 0.0, "結束間隔 (m)": 0.0, "断面の角数": 6,
      "終端で広げる長さ (m)": 0.0}),
)

SHARED = ("接続面の候補", "面を探す距離 (m)", "線の半径 (m)", "大きな揺らぎ (m)",
          "細かな揺らぎ (m)", "揺らぎの種", "間引きの許容誤差 (m)", "結束具",
          "マーカーの部品", "辺だけ出力")

TYPES = {
    "接続面の候補": "NodeSocketCollection",
    "結束具": "NodeSocketObject",
    "マーカーの部品": "NodeSocketObject",
    "揺らぎの種": "NodeSocketInt",
    "辺だけ出力": "NodeSocketBool",
}


def build(name=OUTER):
    if name in bpy.data.node_groups:
        return None
    group = bpy.data.node_groups.new(name, "GeometryNodeTree")
    # Nothing uses the group yet, and an unused datablock is dropped on save.
    group.use_fake_user = True
    group.interface.new_socket(name="Geometry", in_out="INPUT",
                               socket_type="NodeSocketGeometry")
    for shared in SHARED:
        group.interface.new_socket(
            name=shared, in_out="INPUT",
            socket_type=TYPES.get(shared, "NodeSocketFloat"))
    group.interface.new_socket(name="Geometry", in_out="OUTPUT",
                               socket_type="NodeSocketGeometry")

    entry = group.nodes.new("NodeGroupInput")
    exit_node = group.nodes.new("NodeGroupOutput")

    def node(kind, label):
        made = group.nodes.new(kind)
        made.label = label
        return made

    def equals(attribute, data_type, value, label):
        read = node("GeometryNodeInputNamedAttribute", label)
        read.data_type = data_type
        read.inputs["Name"].default_value = attribute
        test = node("FunctionNodeCompare", label)
        test.data_type = "INT"
        test.operation = "NOT_EQUAL" if value is None else "EQUAL"
        left, right = [socket for socket in test.inputs if socket.enabled][:2]
        group.links.new(read.outputs["Attribute"], left)
        right.default_value = 0 if value is None else value
        return test.outputs["Result"]

    # Markers carry no edge, so they would vanish from every section.
    markers = node("GeometryNodeSeparateGeometry", "マーカーの頂点")
    markers.domain = "POINT"
    group.links.new(entry.outputs["Geometry"], markers.inputs["Geometry"])
    group.links.new(equals(PART, "INT", None, "部品のある頂点"),
                    markers.inputs["Selection"])

    collect = node("GeometryNodeJoinGeometry", "区間をまとめる")
    group.links.new(collect.outputs["Geometry"], exit_node.inputs["Geometry"])

    for index, (label, inner_name, values) in enumerate(TABLE):
        inner = bpy.data.node_groups.get(inner_name)
        if inner is None:
            print(f"missing inner group: {inner_name}")
            continue
        section = node("GeometryNodeSeparateGeometry", f"{index} {label}")
        section.domain = "EDGE"
        group.links.new(entry.outputs["Geometry"], section.inputs["Geometry"])
        group.links.new(equals(KIND, "INT", index, f"{index} {label}"),
                        section.inputs["Selection"])

        merged = node("GeometryNodeJoinGeometry", f"{index} {label} とマーカー")
        group.links.new(section.outputs["Selection"], merged.inputs["Geometry"])
        group.links.new(markers.outputs["Selection"], merged.inputs["Geometry"])

        call = node("GeometryNodeGroup", f"{index} {label} を生成")
        call.node_tree = inner
        group.links.new(merged.outputs["Geometry"], call.inputs["Geometry"])
        for socket in call.inputs:
            if socket.name in SHARED:
                group.links.new(entry.outputs[socket.name], socket)
            elif socket.name in values:
                socket.default_value = values[socket.name]
        group.links.new(call.outputs["Geometry"], collect.inputs["Geometry"])

    column = 0
    for depth, items in enumerate((
            [entry], [markers], [n for n in group.nodes if n.bl_idname == "GeometryNodeSeparateGeometry"],
            [n for n in group.nodes if n.bl_idname == "GeometryNodeGroup"],
            [collect, exit_node])):
        for row, item in enumerate(items):
            item.location = (column, -row * 260)
        column += 320
    return group


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    group = build()
    if group is None:
        print(f"{OUTER}: already exists")
    else:
        print(f"{OUTER}: built with {len(TABLE)} kinds")
        for index, (label, inner, _) in enumerate(TABLE):
            print(f"   {index} {label} -> {inner}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
