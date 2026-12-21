"""Build the outer group that splits a wiring mesh by wire_kind.

A kind boundary is a break in the run, not a parameter change: the wire count
decides how many splines a run produces, so it cannot vary along one spline.

The curve is built once for the whole mesh and only then split by kind. Cutting
the mesh first gave every section its own curve, so a section made of one edge
had two control points and came out straight, and no tangent was shared across
a boundary. The auto handles are baked into explicit positions before the cut,
because an AUTO handle is recomputed from whatever points its own piece has.
Each boundary point stays in both neighbouring sections, so they meet.

Loose marker vertices are dropped by Separate Geometry, so they are joined
back into every section; the marker branch picks the section it sits next to.

Run with Blender, from the repository root:
  blender --background --factory-startup assets/pole_fittings.blend \
      --python tools/blender/wiring_history/wire_kind_sections.py -- --output assets/pole_fittings.blend
"""

import argparse
import sys
from pathlib import Path

import bpy

OUTER = "柱上の配線"
KIND = "wire_kind"
PART = "part"
ROOT = "branch_root"
AIM = "branch_aim"
FLAG = "branch_edge"
KEEP_HANDLES = "ハンドルを引き継ぐ"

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



def branch_edges(group, mesh):
    """Mark the edge that leaves a junction, so the run through it stays whole.

    Mesh to Curve cuts every spline at a vertex of degree three, so the trunk
    was split there too and each half took its own auto handles. Measured: the
    trunk bent 55 degrees at a junction. The two most opposite edges are the
    run; whatever else meets there is a branch.
    """
    def node(kind):
        return group.nodes.new(kind)

    def vmath(op, a, b=None):
        made = node("ShaderNodeVectorMath")
        made.operation = op
        group.links.new(a, made.inputs[0])
        if b is not None:
            group.links.new(b, made.inputs[1])
        return made

    def math(op, a, b=None):
        made = node("ShaderNodeMath")
        made.operation = op
        for socket, value in ((made.inputs[0], a), (made.inputs[1], b)):
            if value is None:
                continue
            if isinstance(value, bpy.types.NodeSocket):
                group.links.new(value, socket)
            else:
                socket.default_value = value
        return made.outputs[0]

    edge_verts = node("GeometryNodeInputMeshEdgeVertices")

    def sample(value, index, data_type):
        made = node("GeometryNodeSampleIndex")
        made.data_type = data_type
        made.domain = "EDGE"
        group.links.new(mesh, made.inputs["Geometry"])
        group.links.new(value, made.inputs["Value"])
        group.links.new(index, made.inputs["Index"])
        return made.outputs["Value"]

    def outgoing(vertex_index, vertex_pos, edge_index):
        first = sample(edge_verts.outputs["Position 1"], edge_index, "FLOAT_VECTOR")
        second = sample(edge_verts.outputs["Position 2"], edge_index, "FLOAT_VECTOR")
        owner = sample(edge_verts.outputs["Vertex Index 1"], edge_index, "INT")
        same = node("FunctionNodeCompare")
        same.data_type = "INT"
        same.operation = "EQUAL"
        left, right = [s for s in same.inputs if s.enabled][:2]
        group.links.new(owner, left)
        group.links.new(vertex_index, right)
        pick = node("GeometryNodeSwitch")
        pick.input_type = "VECTOR"
        group.links.new(same.outputs["Result"], pick.inputs["Switch"])
        group.links.new(first, pick.inputs["False"])
        group.links.new(second, pick.inputs["True"])
        away = vmath("SUBTRACT", pick.outputs["Output"], vertex_pos)
        return vmath("NORMALIZE", away.outputs["Vector"]).outputs["Vector"]

    def at_vertex(vertex_index, vertex_pos, own_edge):
        directions, total = [], None
        for sort_index in range(3):
            incident = node("GeometryNodeEdgesOfVertex")
            group.links.new(vertex_index, incident.inputs["Vertex Index"])
            incident.inputs["Sort Index"].default_value = sort_index
            total = incident.outputs["Total"]
            present = math("GREATER_THAN", incident.outputs["Total"], sort_index + 0.5)
            way = outgoing(vertex_index, vertex_pos, incident.outputs["Edge Index"])
            gate = node("GeometryNodeSwitch")
            gate.input_type = "VECTOR"
            group.links.new(present, gate.inputs["Switch"])
            gate.inputs["False"].default_value = (0.0, 0.0, 0.0)
            group.links.new(way, gate.inputs["True"])
            directions.append(gate.outputs["Output"])
        # Two opposite edges cancel, so the sum points along whatever is left.
        summed = vmath("ADD", directions[0], directions[1]).outputs["Vector"]
        summed = vmath("ADD", summed, directions[2]).outputs["Vector"]
        dots = [vmath("DOT_PRODUCT", way, summed).outputs["Value"] for way in directions]
        best = math("MAXIMUM", math("MAXIMUM", dots[0], dots[1]), dots[2])
        mine = vmath("DOT_PRODUCT", outgoing(vertex_index, vertex_pos, own_edge),
                     summed).outputs["Value"]
        leaves = math("GREATER_THAN", mine, math("SUBTRACT", best, 1e-4))
        junction = math("GREATER_THAN", total, 2.5)
        both = node("FunctionNodeBooleanMath")
        both.operation = "AND"
        group.links.new(leaves, both.inputs[0])
        group.links.new(junction, both.inputs[1])
        return both.outputs["Boolean"]

    index = node("GeometryNodeInputIndex")
    start = at_vertex(edge_verts.outputs["Vertex Index 1"],
                      edge_verts.outputs["Position 1"], index.outputs["Index"])
    end = at_vertex(edge_verts.outputs["Vertex Index 2"],
                    edge_verts.outputs["Position 2"], index.outputs["Index"])
    either = node("FunctionNodeBooleanMath")
    either.operation = "OR"
    group.links.new(start, either.inputs[0])
    group.links.new(end, either.inputs[1])
    return either.outputs["Boolean"]



def value_socket(store):
    """Pick the Value socket that matches the node's data type.

    Measured on Blender 5.2.2: only one socket named Value is ever present and
    it is always enabled, so inputs["Value"] already returns the right one.
    This is kept because it stays correct if that ever changes."""
    return next(socket for socket in store.inputs
                if socket.name == "Value" and socket.enabled)


def branch_root_handles(group, mesh):
    """Aim a branch away from the junction along the run it leaves.

    A branch becomes its own two-point spline, so its auto handles have nothing
    to work from and it comes out straight. Blend the two trunk directions
    before pulling the branch handle toward them. Picking the better aligned
    direction would flip the handle as the tip moves across the bisector.
    """
    def node(kind):
        return group.nodes.new(kind)

    def vmath(op, a, b=None):
        made = node("ShaderNodeVectorMath")
        made.operation = op
        group.links.new(a, made.inputs[0])
        if b is not None:
            group.links.new(b, made.inputs[1])
        return made

    def math(op, a, b=None):
        made = node("ShaderNodeMath")
        made.operation = op
        for socket, value in ((made.inputs[0], a), (made.inputs[1], b)):
            if value is None:
                continue
            if isinstance(value, bpy.types.NodeSocket):
                group.links.new(value, socket)
            else:
                socket.default_value = value
        return made.outputs[0]

    def switch(kind, condition, false_value, true_value):
        made = node("GeometryNodeSwitch")
        made.input_type = kind
        group.links.new(condition, made.inputs["Switch"])
        for socket, value in ((made.inputs["False"], false_value),
                              (made.inputs["True"], true_value)):
            if isinstance(value, bpy.types.NodeSocket):
                group.links.new(value, socket)
            else:
                socket.default_value = value
        return made.outputs["Output"]

    edge_verts = node("GeometryNodeInputMeshEdgeVertices")
    index = node("GeometryNodeInputIndex")

    def sample(value, idx, data_type):
        made = node("GeometryNodeSampleIndex")
        made.data_type = data_type
        made.domain = "EDGE"
        group.links.new(mesh, made.inputs["Geometry"])
        group.links.new(value, made.inputs["Value"])
        group.links.new(idx, made.inputs["Index"])
        return made.outputs["Value"]

    def outgoing(vertex_index, vertex_pos, edge_index):
        first = sample(edge_verts.outputs["Position 1"], edge_index, "FLOAT_VECTOR")
        second = sample(edge_verts.outputs["Position 2"], edge_index, "FLOAT_VECTOR")
        owner = sample(edge_verts.outputs["Vertex Index 1"], edge_index, "INT")
        same = node("FunctionNodeCompare")
        same.data_type = "INT"
        same.operation = "EQUAL"
        left, right = [s for s in same.inputs if s.enabled][:2]
        group.links.new(owner, left)
        group.links.new(vertex_index, right)
        other = switch("VECTOR", same.outputs["Result"], first, second)
        return vmath("NORMALIZE", vmath("SUBTRACT", other, vertex_pos).outputs["Vector"]).outputs["Vector"]

    def run_influence(vertex_index, vertex_pos, toward):
        weighted_run = weight_total = None
        degree = None
        for sort_index in range(3):
            incident = node("GeometryNodeEdgesOfVertex")
            group.links.new(vertex_index, incident.inputs["Vertex Index"])
            incident.inputs["Sort Index"].default_value = sort_index
            degree = incident.outputs["Total"]
            present = math("GREATER_THAN", incident.outputs["Total"], sort_index + 0.5)
            mine = node("FunctionNodeCompare")
            mine.data_type = "INT"
            mine.operation = "NOT_EQUAL"
            left, right = [s for s in mine.inputs if s.enabled][:2]
            group.links.new(incident.outputs["Edge Index"], left)
            group.links.new(index.outputs["Index"], right)
            usable = node("FunctionNodeBooleanMath")
            usable.operation = "AND"
            group.links.new(present, usable.inputs[0])
            group.links.new(mine.outputs["Result"], usable.inputs[1])
            way = outgoing(vertex_index, vertex_pos, incident.outputs["Edge Index"])
            alignment = vmath("DOT_PRODUCT", way, toward).outputs["Value"]
            # Exponential weights favor the aligned side and agree at a tie.
            # Keep the magnitude of the average so opposing directions can cancel.
            weight = switch("FLOAT", usable.outputs["Boolean"], 0.0,
                            math("EXPONENT", math("MULTIPLY", alignment, 4.0)))
            weighted = vmath("SCALE", way)
            group.links.new(weight, weighted.inputs["Scale"])
            if weighted_run is None:
                weighted_run = weighted.outputs["Vector"]
                weight_total = weight
            else:
                weighted_run = vmath("ADD", weighted_run, weighted.outputs["Vector"]).outputs["Vector"]
                weight_total = math("ADD", weight_total, weight)
        average = vmath("SCALE", weighted_run)
        average.label = "幹の両方向をなめらかに混ぜる"
        group.links.new(math("DIVIDE", 1.0, weight_total), average.inputs["Scale"])
        return average.outputs["Vector"], degree

    chord = vmath("SUBTRACT", edge_verts.outputs["Position 2"],
                  edge_verts.outputs["Position 1"])
    length = vmath("LENGTH", chord.outputs["Vector"]).outputs["Value"]
    forward_chord = vmath("NORMALIZE", chord.outputs["Vector"]).outputs["Vector"]
    backward_chord = vmath("SCALE", forward_chord)
    backward_chord.inputs["Scale"].default_value = -1.0
    backward_chord = backward_chord.outputs["Vector"]

    def handle_at(vertex_index, vertex_pos, toward):
        run, degree = run_influence(vertex_index, vertex_pos, toward)
        aim = vmath("NORMALIZE", vmath("ADD", run, toward).outputs["Vector"]).outputs["Vector"]
        step = vmath("SCALE", aim)
        group.links.new(math("MULTIPLY", length, 1.0 / 3.0), step.inputs["Scale"])
        return (vmath("ADD", vertex_pos, step.outputs["Vector"]).outputs["Vector"],
                math("GREATER_THAN", degree, 2.5))

    handle_a, junction_a = handle_at(edge_verts.outputs["Vertex Index 1"],
                                     edge_verts.outputs["Position 1"], forward_chord)
    handle_b, junction_b = handle_at(edge_verts.outputs["Vertex Index 2"],
                                     edge_verts.outputs["Position 2"], backward_chord)
    # A branch that starts at a junction uses that end; otherwise the far end.
    root = switch("VECTOR", junction_a, edge_verts.outputs["Position 2"],
                  edge_verts.outputs["Position 1"])
    handle = switch("VECTOR", junction_a, handle_b, handle_a)
    valid = node("FunctionNodeBooleanMath")
    valid.operation = "OR"
    group.links.new(junction_a, valid.inputs[0])
    group.links.new(junction_b, valid.inputs[1])
    return root, handle, valid.outputs["Boolean"]


def build(name=OUTER, rebuild=False):
    if name in bpy.data.node_groups:
        if not rebuild:
            return None
        bpy.data.node_groups.remove(bpy.data.node_groups[name])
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

    split = node("GeometryNodeSeparateComponents", "辺と頂点に分ける")
    group.links.new(entry.outputs["Geometry"], split.inputs["Geometry"])

    # One curve for the whole mesh, so every control point sees its neighbours.
    leaves = branch_edges(group, split.outputs["Mesh"])
    stays = node("FunctionNodeBooleanMath", "幹の辺")
    stays.operation = "NOT"
    group.links.new(leaves, stays.inputs[0])
    # Degrees have to be read on the whole mesh: on the branch-only mesh the
    # junction has one edge and stops being a junction.
    root, aim, valid = branch_root_handles(group, split.outputs["Mesh"])
    only_branch = node("FunctionNodeBooleanMath", "枝でかつ分岐点")
    only_branch.operation = "AND"
    group.links.new(valid, only_branch.inputs[0])
    group.links.new(leaves, only_branch.inputs[1])
    keep_root = node("GeometryNodeStoreNamedAttribute", "枝の付け根")
    keep_root.domain = "EDGE"
    keep_root.data_type = "FLOAT_VECTOR"
    keep_root.inputs["Name"].default_value = ROOT
    group.links.new(split.outputs["Mesh"], keep_root.inputs["Geometry"])
    group.links.new(root, value_socket(keep_root))
    keep_aim = node("GeometryNodeStoreNamedAttribute", "枝の付け根のハンドル")
    keep_aim.domain = "EDGE"
    keep_aim.data_type = "FLOAT_VECTOR"
    keep_aim.inputs["Name"].default_value = AIM
    group.links.new(keep_root.outputs["Geometry"], keep_aim.inputs["Geometry"])
    group.links.new(aim, value_socket(keep_aim))
    keep_flag = node("GeometryNodeStoreNamedAttribute", "枝であること")
    keep_flag.domain = "EDGE"
    keep_flag.data_type = "BOOLEAN"
    keep_flag.inputs["Name"].default_value = FLAG
    group.links.new(keep_aim.outputs["Geometry"], keep_flag.inputs["Geometry"])
    group.links.new(only_branch.outputs["Boolean"], value_socket(keep_flag))

    trunk = node("GeometryNodeSeparateGeometry", "幹だけ")
    trunk.domain = "EDGE"
    group.links.new(keep_flag.outputs["Geometry"], trunk.inputs["Geometry"])
    group.links.new(stays.outputs["Boolean"], trunk.inputs["Selection"])
    branch = node("GeometryNodeSeparateGeometry", "枝だけ")
    branch.domain = "EDGE"
    group.links.new(keep_flag.outputs["Geometry"], branch.inputs["Geometry"])
    group.links.new(leaves, branch.inputs["Selection"])

    to_curve = node("GeometryNodeMeshToCurve", "幹を1本のカーブにする")
    group.links.new(trunk.outputs["Selection"], to_curve.inputs["Mesh"])
    branch_curve = node("GeometryNodeMeshToCurve", "枝をカーブにする")
    group.links.new(branch.outputs["Selection"], branch_curve.inputs["Mesh"])
    both_curves = node("GeometryNodeJoinGeometry", "幹と枝を合わせる")
    group.links.new(to_curve.outputs["Curve"], both_curves.inputs["Geometry"])
    group.links.new(branch_curve.outputs["Curve"], both_curves.inputs["Geometry"])

    as_bezier = node("GeometryNodeCurveSplineType", "ベジェにする")
    as_bezier.spline_type = "BEZIER"
    group.links.new(both_curves.outputs["Geometry"], as_bezier.inputs["Curve"])
    auto = node("GeometryNodeCurveSetHandles", "全体で向きを自動にする")
    auto.handle_type = "AUTO"
    auto.mode = {"LEFT", "RIGHT"}
    group.links.new(as_bezier.outputs["Curve"], auto.inputs["Curve"])

    # An AUTO handle is recomputed from its own piece, so bake the positions
    # the whole curve produced before cutting it up.
    read = node("GeometryNodeInputCurveHandlePositions", "全体でのハンドル位置")
    capture = node("GeometryNodeCaptureAttribute", "ハンドル位置を取っておく")
    capture.domain = "POINT"
    capture.capture_items.new("VECTOR", "left")
    capture.capture_items.new("VECTOR", "right")
    group.links.new(auto.outputs["Curve"], capture.inputs["Geometry"])
    group.links.new(read.outputs["Left"], capture.inputs["left"])
    group.links.new(read.outputs["Right"], capture.inputs["right"])
    free = node("GeometryNodeCurveSetHandles", "ハンドルを固定する")
    free.handle_type = "FREE"
    free.mode = {"LEFT", "RIGHT"}
    group.links.new(capture.outputs["Geometry"], free.inputs["Curve"])
    put_left = node("GeometryNodeSetCurveHandlePositions", "左ハンドルを戻す")
    put_left.mode = "LEFT"
    group.links.new(free.outputs["Curve"], put_left.inputs["Curve"])
    group.links.new(capture.outputs["left"], put_left.inputs["Position"])
    put_right = node("GeometryNodeSetCurveHandlePositions", "右ハンドルを戻す")
    put_right.mode = "RIGHT"
    group.links.new(put_left.outputs["Curve"], put_right.inputs["Curve"])
    group.links.new(capture.outputs["right"], put_right.inputs["Position"])
    # The bake above would have been overwritten by the auto pass, so the
    # branch handles go on afterwards.
    read_root = node("GeometryNodeInputNamedAttribute", "枝の付け根を読む")
    read_root.data_type = "FLOAT_VECTOR"
    read_root.inputs["Name"].default_value = ROOT
    read_aim = node("GeometryNodeInputNamedAttribute", "枝のハンドルを読む")
    read_aim.data_type = "FLOAT_VECTOR"
    read_aim.inputs["Name"].default_value = AIM
    read_flag = node("GeometryNodeInputNamedAttribute", "枝かどうかを読む")
    read_flag.data_type = "BOOLEAN"
    read_flag.inputs["Name"].default_value = FLAG
    here = node("GeometryNodeInputPosition", "点の位置")
    gap = node("ShaderNodeVectorMath", "付け根との距離")
    gap.operation = "DISTANCE"
    group.links.new(read_root.outputs["Attribute"], gap.inputs[0])
    group.links.new(here.outputs["Position"], gap.inputs[1])
    close = node("ShaderNodeMath", "付け根の点")
    close.operation = "LESS_THAN"
    group.links.new(gap.outputs["Value"], close.inputs[0])
    close.inputs[1].default_value = 1e-4
    at_root = node("FunctionNodeBooleanMath", "枝の付け根だけ")
    at_root.operation = "AND"
    group.links.new(read_flag.outputs["Attribute"], at_root.inputs[0])
    group.links.new(close.outputs[0], at_root.inputs[1])

    loosen = node("GeometryNodeCurveSetHandles", "付け根のハンドルを外す")
    loosen.handle_type = "FREE"
    loosen.mode = {"LEFT", "RIGHT"}
    group.links.new(put_right.outputs["Curve"], loosen.inputs["Curve"])
    group.links.new(at_root.outputs["Boolean"], loosen.inputs["Selection"])
    aimed = loosen.outputs["Curve"]
    for side in ("LEFT", "RIGHT"):
        place = node("GeometryNodeSetCurveHandlePositions", f"付け根の{side}")
        place.mode = side
        group.links.new(aimed, place.inputs["Curve"])
        group.links.new(at_root.outputs["Boolean"], place.inputs["Selection"])
        group.links.new(read_aim.outputs["Attribute"], place.inputs["Position"])
        aimed = place.outputs["Curve"]
    whole = aimed

    # Markers carry no edge, so they would vanish from every section.
    markers = node("GeometryNodeSeparateGeometry", "マーカーの頂点")
    markers.domain = "POINT"
    group.links.new(split.outputs["Mesh"], markers.inputs["Geometry"])
    part_attr = node("GeometryNodeInputNamedAttribute", "部品のある頂点")
    part_attr.data_type = "INT"
    part_attr.inputs["Name"].default_value = PART
    part_test = node("FunctionNodeCompare", "部品のある頂点")
    part_test.data_type = "INT"
    part_test.operation = "NOT_EQUAL"
    left, right = [s for s in part_test.inputs if s.enabled][:2]
    group.links.new(part_attr.outputs["Attribute"], left)
    right.default_value = 0
    group.links.new(part_test.outputs["Result"], markers.inputs["Selection"])

    # A point carries the kind of the edge after it, so a boundary point has to
    # be claimed by the section before it as well or that section loses an end.
    kind_attr = node("GeometryNodeInputNamedAttribute", "この点の区間")
    kind_attr.data_type = "INT"
    kind_attr.inputs["Name"].default_value = KIND
    index = node("GeometryNodeInputIndex", "点の番号")
    # A plain Index - 1 reads across a spline boundary and claims points for
    # the wrong section, which left stray zero-length pieces behind.
    before = node("GeometryNodeOffsetPointInCurve", "同じスプライン内のひとつ前")
    group.links.new(index.outputs["Index"], before.inputs["Point Index"])
    before.inputs["Offset"].default_value = -1
    previous = node("GeometryNodeSampleIndex", "ひとつ前の点の区間")
    previous.data_type = "INT"
    previous.domain = "POINT"
    group.links.new(whole, previous.inputs["Geometry"])
    group.links.new(kind_attr.outputs["Attribute"], previous.inputs["Value"])
    group.links.new(before.outputs["Point Index"], previous.inputs["Index"])

    collect = node("GeometryNodeJoinGeometry", "区間をまとめる")
    group.links.new(collect.outputs["Geometry"], exit_node.inputs["Geometry"])

    for position, (label, inner_name, values) in enumerate(TABLE):
        inner = bpy.data.node_groups.get(inner_name)
        if inner is None:
            print(f"missing inner group: {inner_name}")
            continue

        def equals(source, label_text):
            test = node("FunctionNodeCompare", label_text)
            test.data_type = "INT"
            test.operation = "EQUAL"
            a, b = [s for s in test.inputs if s.enabled][:2]
            group.links.new(source, a)
            b.default_value = position
            return test.outputs["Result"]

        here = equals(kind_attr.outputs["Attribute"], f"{position} {label}")
        prior = equals(previous.outputs["Value"], f"{position} {label} の手前")
        both = node("FunctionNodeBooleanMath", f"{position} {label} の点")
        both.operation = "OR"
        group.links.new(here, both.inputs[0])
        group.links.new(prior, both.inputs[1])

        section = node("GeometryNodeSeparateGeometry", f"{position} {label}")
        section.domain = "POINT"
        group.links.new(whole, section.inputs["Geometry"])
        group.links.new(both.outputs["Boolean"], section.inputs["Selection"])

        merged = node("GeometryNodeJoinGeometry", f"{position} {label} とマーカー")
        group.links.new(section.outputs["Selection"], merged.inputs["Geometry"])
        group.links.new(markers.outputs["Selection"], merged.inputs["Geometry"])

        call = node("GeometryNodeGroup", f"{position} {label} を生成")
        call.node_tree = inner
        group.links.new(merged.outputs["Geometry"], call.inputs["Geometry"])
        for socket in call.inputs:
            if socket.name in SHARED:
                group.links.new(entry.outputs[socket.name], socket)
            elif socket.name == KEEP_HANDLES:
                socket.default_value = True
            elif socket.name in values:
                socket.default_value = values[socket.name]
        group.links.new(call.outputs["Geometry"], collect.inputs["Geometry"])

    column = 0
    for depth, items in enumerate((
            [entry], [split, to_curve, as_bezier, auto, capture, free, put_left, put_right],
            [n for n in group.nodes if n.bl_idname == "GeometryNodeSeparateGeometry"],
            [n for n in group.nodes if n.bl_idname == "GeometryNodeGroup"],
            [collect, exit_node])):
        for row, item in enumerate(items):
            item.location = (column, -row * 260)
        column += 340
    return group


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--rebuild", action="store_true")
    args = parser.parse_args(argv)

    group = build(rebuild=args.rebuild)
    if group is None:
        print(f"{OUTER}: already exists")
    else:
        print(f"{OUTER}: built with {len(TABLE)} kinds")
        for index, (label, inner, _) in enumerate(TABLE):
            print(f"   {index} {label} -> {inner}")
    bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.output).resolve()))


if __name__ == "__main__":
    main()
