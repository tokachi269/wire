"""Update the shape and binding of the editable fittings bundle draft.

Open the saved Blender draft and run this script with -- --output FILE.blend.
The new node group is stored in the output file. Blender evaluates it directly.
"""

import argparse
import math
from pathlib import Path
import sys

import bpy


PACK_CLEARANCE = 1.075


def free_sections():
    group = bpy.data.node_groups.new("結束間の各線の曲がり", "GeometryNodeTree")
    socket_types = {
        "断面": "NodeSocketVector",
        "距離": "NodeSocketFloat",
        "結束間隔": "NodeSocketFloat",
        "束の長さ": "NodeSocketFloat",
        "線番号": "NodeSocketInt",
        "本数": "NodeSocketInt",
        "種": "NodeSocketInt",
        "線径": "NodeSocketFloat",
        "幅": "NodeSocketFloat",
        "ばらつき": "NodeSocketFloat",
        "帯の半幅": "NodeSocketFloat",
        "サンプル間隔": "NodeSocketFloat",
        "束の半径": "NodeSocketFloat",
        "端での広がり": "NodeSocketVector",
        "端で開く割合": "NodeSocketFloat",
    }
    for name, kind in socket_types.items():
        group.interface.new_socket(name=name, in_out="INPUT", socket_type=kind)
    group.interface.new_socket(name="断面", in_out="OUTPUT", socket_type="NodeSocketVector")

    def node(kind, label):
        n = group.nodes.new(kind)
        n.label = label
        return n

    def connect(value, target):
        if isinstance(value, bpy.types.NodeSocket):
            group.links.new(value, target)
        else:
            target.default_value = value

    def math_op(op, a, b=None, *, label=""):
        n = node("ShaderNodeMath", label)
        n.operation = op
        connect(a, n.inputs[0])
        if b is not None:
            connect(b, n.inputs[1])
        return n.outputs[0]

    def vector_op(op, a, b, label):
        n = node("ShaderNodeVectorMath", label)
        n.operation = op
        connect(a, n.inputs[0])
        connect(b, n.inputs["Scale"] if op == "SCALE" else n.inputs[1])
        return n.outputs["Vector"]

    def rotate_offset(offset, angle):
        rotate = node("ShaderNodeVectorRotate", "断面の中で各線を動かす")
        rotate.rotation_type = "Z_AXIS"
        connect(offset, rotate.inputs["Vector"])
        connect(angle, rotate.inputs["Angle"])
        return rotate.outputs["Vector"]

    def random_value(key, salt, lower, upper, label):
        seed = math_op("ADD", source["種"], salt)
        n = node("FunctionNodeRandomValue", label)
        n.data_type = "FLOAT"
        connect(key, n.inputs["ID"])
        connect(seed, n.inputs["Seed"])
        sockets = {s.name: s for s in n.inputs if s.enabled}
        sockets["Min"].default_value = lower
        sockets["Max"].default_value = upper
        return next(s for s in n.outputs if s.enabled)

    def lobe(t, rise_end, label, *, fall_start=None):
        # Cubic Hermite pieces with zero slopes at the transition stations.
        rise = node("ShaderNodeMapRange", label)
        rise.interpolation_type = "SMOOTHSTEP"
        connect(t, rise.inputs["Value"])
        connect(rise_end, rise.inputs["From Max"])
        fall = node("ShaderNodeMapRange", label)
        fall.interpolation_type = "SMOOTHSTEP"
        connect(t, fall.inputs["Value"])
        connect(rise_end if fall_start is None else fall_start, fall.inputs["From Min"])
        fall.inputs["To Min"].default_value = 1.0
        fall.inputs["To Max"].default_value = 0.0
        return math_op("MULTIPLY", rise.outputs["Result"], fall.outputs["Result"], label=label)

    def transition(t, a, b, label):
        n = node("ShaderNodeMapRange", label)
        n.interpolation_type = "SMOOTHSTEP"
        connect(t, n.inputs["Value"])
        connect(a, n.inputs["From Min"])
        connect(b, n.inputs["From Max"])
        return n.outputs["Result"]

    def mix_position(a, b, factor, label):
        n = node("ShaderNodeMix", label)
        n.data_type = "VECTOR"
        inputs = [s for s in n.inputs if s.enabled]
        connect(factor, next(s for s in inputs if s.name == "Factor"))
        connect(a, next(s for s in inputs if s.name == "A"))
        connect(b, next(s for s in inputs if s.name == "B"))
        return next(s for s in n.outputs if s.enabled)

    entry = node("NodeGroupInput", "")
    source = entry.outputs
    interval = math_op("FLOOR", math_op("DIVIDE", source["距離"], source["結束間隔"]),
                       label="結束間の区間番号")
    start = math_op("MULTIPLY", interval, source["結束間隔"])
    remaining = math_op("SUBTRACT", source["束の長さ"], start)
    length = math_op("MINIMUM", remaining, source["結束間隔"], label="結束間の実長")
    half_step = math_op("MULTIPLY", source["サンプル間隔"], 0.5)
    clip_zone = math_op("ADD", source["帯の半幅"], half_step, label="帯の両縁とサンプル間隔")
    active_length = math_op("SUBTRACT", length, math_op("MULTIPLY", 2, clip_zone))
    from_start = math_op("SUBTRACT", source["距離"], start)
    t = math_op("DIVIDE", math_op("SUBTRACT", from_start, clip_zone),
                math_op("MAXIMUM", active_length, 1e-6), label="帯を除いた区間内の位置")
    fraction = math_op("DIVIDE", math_op("MAXIMUM", active_length, 0), source["結束間隔"])
    # For the short remainder after the last clip, reduce displacement with
    # the square of the interval length so it does not introduce a sharp bend.
    short_interval = math_op("POWER", fraction, 2)
    strength = math_op("MINIMUM", 1.0, math_op("DIVIDE", source["ばらつき"], source["線径"]))
    active = math_op("GREATER_THAN", source["距離"], 0)
    scale = math_op("MULTIPLY", math_op("MULTIPLY", short_interval, strength), active)
    key = math_op("ADD", math_op("MULTIPLY", interval, source["本数"]), source["線番号"],
                  label="区間内の線を識別")
    peak = random_value(key, 211, 0.23, 0.77, "線ごとの膨らみの頂点")
    free = math_op("MULTIPLY", lobe(t, peak, "線ごとの膨らみ"), scale)
    roll_peak = random_value(interval, 417, 0.32, 0.69, "断面が最も回る位置")
    roll_envelope = math_op("MULTIPLY", lobe(t, roll_peak, "断面の回り込み"), scale)
    roll = math_op("MULTIPLY", random_value(interval, 503, -1.85, 1.85, "区間ごとの回転角"), roll_envelope)
    angular_limit = math_op("MULTIPLY", 0.20, scale)
    angular = math_op("MULTIPLY", random_value(key, 809, -0.20, 0.20, "線ごとの角度"), free)
    angle = math_op("ADD", roll, angular)

    # Relative movement is asymmetric even for a fixed seed. The leading
    # bend changes strand in each interval.
    primary = math_op("FLOOR", random_value(interval, 307, 0, 3, "大きく曲がる線"))
    rank = math_op("FLOORED_MODULO", math_op("ADD", source["線番号"], primary), 3)
    gain = math_op("ADD", 0.10, math_op("MULTIPLY", rank, 0.45))
    excess = math_op("MAXIMUM", 0, math_op("SUBTRACT", source["幅"], source["線径"]))
    slack = random_value(interval, 541, 0.50, 1.0, "区間ごとの膨らみの差")
    span = math_op("MULTIPLY", excess, slack)
    bulge = math_op("MULTIPLY", math_op("MULTIPLY", span, gain), free, label="線ごとの張り出し")

    # Each strand's angular deviation is bounded. The wider envelope covers
    # any lobe with its peak in [0.23, 0.77].
    guard_peak = lobe(t, 0.23, "線径を保つための余裕", fall_start=0.77)
    guard_angle = math_op("SUBTRACT", math.pi / 3, math_op("MULTIPLY", angular_limit, guard_peak))
    # Cross-sections only check the offset at the same distance along the
    # guide. Reserve a small gap for the swept, sampled curves between sections.
    guard = math_op("DIVIDE", math.sin(math.pi / 3) * PACK_CLEARANCE, math_op("SINE", guard_angle),
                    label="断面で線径を保つ半径")
    base_length = node("ShaderNodeVectorMath", "束の断面半径")
    base_length.operation = "LENGTH"
    connect(source["断面"], base_length.inputs[0])
    radius = math_op("ADD", guard, math_op("DIVIDE", bulge, base_length.outputs["Value"]))
    triangle = vector_op("SCALE", rotate_offset(source["断面"], angle), radius, "3本の立体配置")

    # Larger packs may contain strands on the same radial line. First
    # expand the whole section, then vary each strand inside the added gap.
    spread = math_op("MULTIPLY", span, roll_envelope)
    dilation = math_op("DIVIDE", spread, math_op("ADD", source["線径"], source["束の半径"]))
    section_scale = math_op("ADD", PACK_CLEARANCE, dilation)
    expanded = vector_op("SCALE", rotate_offset(source["断面"], roll), section_scale, "広げた束の断面")
    wander_cap = math_op("MULTIPLY", math_op("MULTIPLY", dilation, source["線径"]), 0.42)
    wander = math_op("MULTIPLY", wander_cap, lobe(t, peak, "各線がずれる位置"))
    heading = random_value(key, 727, -math.pi, math.pi, "各線がずれる向き")
    offset = vector_op("SCALE", rotate_offset((1, 0, 0), heading), wander, "広がった中で各線をずらす")
    packed = vector_op("ADD", expanded, offset, "任意本数の立体配置")
    is_triangle = math_op("COMPARE", source["本数"], 3)
    section = node("GeometryNodeSwitch", "線の本数に合う断面")
    section.input_type = "VECTOR"
    connect(is_triangle, section.inputs["Switch"])
    connect(triangle, section.inputs["True"])
    connect(packed, section.inputs["False"])
    compact = vector_op("SCALE", source["断面"], PACK_CLEARANCE, "帯の中の位置")
    flat = source["端での広がり"]
    compact_axes = node("ShaderNodeSeparateXYZ", "束の中の奥行き")
    connect(compact, compact_axes.inputs[0])
    flat_axes = node("ShaderNodeSeparateXYZ", "横並びの間隔")
    connect(flat, flat_axes.inputs[0])
    halfway = node("ShaderNodeCombineXYZ", "最初に横へ広げる")
    connect(flat_axes.outputs["X"], halfway.inputs["X"])
    connect(compact_axes.outputs["Y"], halfway.inputs["Y"])
    progress = source["端で開く割合"]
    slide_x = transition(progress, 0.0, 0.55, "横の間隔を確保")
    slide_y = transition(progress, 0.55, 1.0, "横幅を保って奥行きを整える")
    expanded_start = mix_position(compact, halfway.outputs[0], slide_x, "束の断面から横へ")
    row = mix_position(expanded_start, flat, slide_y, "端の横並びに揃える")
    # Blending the packed triangle into a row can shorten the closest
    # distance temporarily. Give the transition room while leaving its
    # endpoints and the last clip fixed.
    exit_phase = math_op("MULTIPLY", math.pi, progress)
    exit_sine = math_op("SINE", exit_phase)
    exit_clearance = math_op("ADD", 1.0, math_op("MULTIPLY", 0.08, math_op("MULTIPLY", exit_sine, exit_sine)))
    safe_row = vector_op("SCALE", row, exit_clearance, "端でほどけるときの離隔")
    opening = math_op("GREATER_THAN", progress, 0.0)
    result = node("GeometryNodeSwitch", "束と端での広がり")
    result.input_type = "VECTOR"
    connect(opening, result.inputs["Switch"])
    connect(safe_row, result.inputs["True"])
    connect(section.outputs["Output"], result.inputs["False"])
    output = node("NodeGroupOutput", "")
    connect(result.outputs["Output"], output.inputs["断面"])

    # Arrange nodes by dependency depth, leaving editing space between columns.
    depths = {}
    rows = {}
    for n in group.nodes:
        dependencies = [link.from_node for socket in n.inputs for link in socket.links]
        depth = max((depths[d] for d in dependencies), default=-1) + 1
        row = rows.get(depth, 0)
        n.location = (depth * 230, -row * 245)
        depths[n] = depth
        rows[depth] = row + 1
    return group


def update_bundle(obj):
    mod = next(mod for mod in obj.modifiers if mod.type == "NODES")
    original = mod.node_group
    if any(n.label == "結束間の各線の曲がり" for n in original.nodes):
        raise ValueError("The draft already contains the updated bundle shape")
    group = original.copy()
    group.name = "柱上の短い配線・束"
    existing_nodes = set(group.nodes)

    def labeled(label):
        return next(item for item in group.nodes if item.label == label)

    def plug(value, socket):
        if isinstance(value, bpy.types.NodeSocket):
            group.links.new(value, socket)
        else:
            socket.default_value = value

    def math_op(operation, a, b=None, label=""):
        n = group.nodes.new("ShaderNodeMath")
        n.operation = operation
        n.label = label
        plug(a, n.inputs[0])
        if b is not None:
            plug(b, n.inputs[1])
        return n.outputs[0]

    def axis(vector, name):
        n = group.nodes.new("ShaderNodeSeparateXYZ")
        group.links.new(vector, n.inputs[0])
        return n.outputs[name]

    def vector_op(op, a, b):
        n = group.nodes.new("ShaderNodeVectorMath")
        n.operation = op
        plug(a, n.inputs[0])
        plug(b, n.inputs["Scale"] if op == "SCALE" else n.inputs[1])
        return n.outputs["Vector"]

    source = next(item for item in group.nodes if item.type == "GROUP_INPUT")
    plane_local = labeled("断面の横と奥行き")
    previous_shape = next((n for n in group.nodes if n.label == "結束間の3本の曲がり"), None)
    if previous_shape:
        previous_switch = plane_local.inputs["Vector"].links[0].from_node
        previous_enable = previous_switch.inputs["Switch"].links[0].from_node
        previous_count = previous_enable.inputs[0].links[0].from_node
        for old_node in (previous_switch, previous_enable, previous_count, previous_shape):
            group.nodes.remove(old_node)

    seed_socket = source.outputs["揺らぎの種"]
    seed_input = next(item for item in original.interface.items_tree if item.name == seed_socket.name)
    guide_seed = mod.properties.inputs[seed_input.identifier]["value"]
    # The guide and pre-existing terminal fan keep their shape as the free
    # intervals are varied. This also fixes the band's world position.
    for link in list(seed_socket.links):
        socket = link.to_socket
        group.links.remove(link)
        socket.default_value = guide_seed

    start_socket = group.interface.new_socket(name="始端で広げる長さ (m)", in_out="INPUT",
                                               socket_type="NodeSocketFloat")
    start_socket.default_value = 0.0
    start_socket.min_value = 0.0
    start_socket.max_value = 2.0
    start_socket.description = "周期的に結束する場合、始端から束に戻るまでの長さ。0で始端から束。"
    width_name = "束ねた幅 (m)"
    width_socket = next(item for item in group.interface.items_tree if item.name == width_name)
    width_socket.name = "結束時の基準幅 (m)"
    width_socket.description = "結束時の線の中心配置の基準幅。0では線径に合わせて自動で詰めます。"

    # Read the same packed section table used by the existing wire offsets.
    # This gives a count-dependent width and bounding radius without sampling
    # per-strand fields in the separate clip instancing branch.
    dimensions = group.nodes.new("GeometryNodeIndexSwitch")
    dimensions.label = "本数ごとの基準幅と外半径"
    dimensions.data_type = "VECTOR"
    table = labeled("断面内に詰めた線の中心")
    max_count = next(item.max_value for item in group.interface.items_tree if item.name == "本数")
    for _ in range(len(dimensions.index_switch_items), max_count + 1):
        dimensions.index_switch_items.new()
    for count in range(1, max_count + 1):
        start_index = count * (count - 1) // 2 + 1
        packed = [tuple(s.default_value) for s in list(table.inputs)[start_index:start_index + count]]
        dimensions.inputs[str(count)].default_value = (packed[0][2], max(math.hypot(x, y) for x, y, _ in packed), 0)
    plug(source.outputs["本数"], dimensions.inputs["Index"])
    diameter = labeled("線径").outputs[0]
    packed_width = axis(dimensions.outputs["Output"], "X")
    packed_radius = axis(dimensions.outputs["Output"], "Y")
    final_width = math_op("MULTIPLY", packed_width, PACK_CLEARANCE)
    configured_pitch = math_op("DIVIDE", source.outputs[width_socket.name], final_width)
    packed_pitch = math_op("MAXIMUM", diameter, configured_pitch)
    bundle_radius = math_op("MULTIPLY", packed_radius, packed_pitch, "結束時に線が収まる半径")
    cross_section = vector_op("SCALE", labeled("束の中の位置").outputs["Vector"], packed_pitch)
    row_width = labeled("広がった線の中心間隔")
    row_spaces = row_width.inputs[1].links[0].from_socket
    limit = math_op("MULTIPLY", math_op("MULTIPLY", row_spaces, diameter), PACK_CLEARANCE)
    plug(math_op("MAXIMUM", limit, source.outputs["広がった幅 (m)"]), row_width.inputs[0])

    clip_source = labeled("指定した結束具")
    clip_scale = group.nodes.new("GeometryNodeTransform")
    clip_scale.label = "結束具オブジェクトの拡大縮小"
    plug(clip_source.outputs["Geometry"], clip_scale.inputs["Geometry"])
    plug(clip_source.outputs["Scale"], clip_scale.inputs["Scale"])
    realized = group.nodes.new("GeometryNodeRealizeInstances")
    plug(clip_scale.outputs["Geometry"], realized.inputs["Geometry"])
    bounds = group.nodes.new("GeometryNodeBoundBox")
    bounds.label = "評価済みの結束具の高さ"
    plug(realized.outputs["Geometry"], bounds.inputs["Geometry"])
    half_width = math_op("MAXIMUM", math_op("ABSOLUTE", axis(bounds.outputs["Min"], "Z")),
                         math_op("ABSOLUTE", axis(bounds.outputs["Max"], "Z")), "帯の軸方向の半幅")

    position = group.nodes.new("GeometryNodeInputPosition")
    radial = group.nodes.new("ShaderNodeVectorMath")
    radial.operation = "MULTIPLY"
    plug(position.outputs[0], radial.inputs[0])
    plug((1, 1, 0), radial.inputs[1])
    norm = group.nodes.new("ShaderNodeVectorMath")
    norm.operation = "LENGTH"
    plug(radial.outputs["Vector"], norm.inputs[0])
    aperture = group.nodes.new("GeometryNodeAttributeStatistic")
    aperture.label = "結束帯メッシュの内半径"
    plug(realized.outputs["Geometry"], aperture.inputs["Geometry"])
    plug(norm.outputs["Value"], aperture.inputs["Attribute"])
    outer_wire = math_op("ADD", math_op("MULTIPLY", bundle_radius, PACK_CLEARANCE), source.outputs["線の半径 (m)"])
    path_length = labeled("元の経路の長さ").outputs["Length"]
    clip_center = labeled("結束具の位置と方向")
    clip_path = clip_center.inputs["Curves"].links[0].from_socket
    clip_factor = clip_center.inputs["Factor"].links[0].from_socket
    extent_ratio = math_op("DIVIDE", half_width, path_length)

    def clearance_at(fraction):
        location = math_op("ADD", clip_factor, math_op("MULTIPLY", extent_ratio, fraction))
        curve_sample = group.nodes.new("GeometryNodeSampleCurve")
        curve_sample.mode = "FACTOR"
        plug(clip_path, curve_sample.inputs["Curves"])
        plug(location, curve_sample.inputs["Factor"])
        delta = vector_op("SUBTRACT", curve_sample.outputs["Position"], clip_center.outputs["Position"])
        radial_offset = vector_op("CROSS_PRODUCT", delta, clip_center.outputs["Tangent"])
        distance = group.nodes.new("ShaderNodeVectorMath")
        distance.operation = "LENGTH"
        plug(radial_offset, distance.inputs[0])
        return distance.outputs["Value"]

    left_clearance = clearance_at(-1.05)
    right_clearance = clearance_at(1.05)
    bend_space = math_op("MAXIMUM", left_clearance, right_clearance, "帯の両端での経路の曲がり")
    # The supplied band is a 16-sided annulus. Keep a small clearance
    # inside the polygon's inscribed circle, including the wire radius.
    required = math_op("ADD", math_op("ADD", outer_wire, bend_space), 0.00038)
    circle_radius = math_op("DIVIDE", required, math.cos(math.pi / 16))
    inner_radius = aperture.outputs["Min"]
    ratio = math_op("DIVIDE", circle_radius, inner_radius)
    can_resize = math_op("GREATER_THAN", inner_radius, 1e-6)
    ratio = math_op("MULTIPLY", ratio, can_resize)
    fit = math_op("MAXIMUM", 1.0, ratio, "断面の方向だけ帯を拡大")
    band_axes = group.nodes.new("ShaderNodeCombineXYZ")
    plug(fit, band_axes.inputs["X"])
    plug(fit, band_axes.inputs["Y"])
    plug(1.0, band_axes.inputs["Z"])
    instance = labeled("結束具を配置")
    plug(band_axes.outputs[0], instance.inputs["Scale"])
    plug(clip_scale.outputs["Geometry"], instance.inputs["Instance"])

    distance = labeled("曲線上の距離").outputs["Length"]
    start_open_length = math_op("MINIMUM", source.outputs[start_socket.name], math_op("MULTIPLY", path_length, 0.5),
                                "始端の広がりの長さ")
    start_fan = group.nodes.new("ShaderNodeMapRange")
    start_fan.label = "始端から束ねる"
    start_fan.interpolation_type = "SMOOTHSTEP"
    plug(distance, start_fan.inputs["Value"])
    plug(start_open_length, start_fan.inputs["From Max"])
    plug(1.0, start_fan.inputs["To Min"])
    plug(0.0, start_fan.inputs["To Max"])
    start_opening = math_op("MULTIPLY", start_fan.outputs["Result"], math_op("GREATER_THAN", start_open_length, 0.0))
    end_opening = labeled("終端でだけ広げる").outputs["Result"]
    opening = math_op("MAXIMUM", start_opening, end_opening, "始端と終端の広がり")
    opening_switch = labeled("結束区間の幅を保つ")
    plug(opening, opening_switch.inputs["True"])

    end_of_bundle = labeled("束の長さ").outputs[0]
    bound_length = math_op("SUBTRACT", end_of_bundle, start_open_length, "始端と終端を除いた束の長さ")
    band_thickness = math_op("MULTIPLY", half_width, 2.0)
    sample_step = labeled("間引き用に細かく補間").inputs["Length"].default_value
    min_pitch = math_op("MAXIMUM", 0.04, math_op("ADD", band_thickness, sample_step))
    spacing = labeled("実際の結束間隔")
    plug(min_pitch, spacing.inputs[1])
    fit_length = math_op("MAXIMUM", 0.0, math_op("SUBTRACT", bound_length, half_width))
    plug(fit_length, labeled("束に収まる結束の回数").inputs[0])
    original_position = labeled("結束位置の弧長").outputs[0]
    place = math_op("ADD", original_position, start_open_length, "始端の広がりを避けた結束位置")
    plug(place, labeled("結束位置の割合").inputs[0])

    section_sum = labeled("断面内の位置")
    cable_shape = group.nodes.new("GeometryNodeGroup")
    cable_shape.label = "結束間の各線の曲がり"
    cable_shape.node_tree = free_sections()
    cable_shape.location = (1880, -1550)
    for name, socket in {
        "断面": cross_section,
        "距離": math_op("SUBTRACT", distance, start_open_length),
        "結束間隔": spacing.outputs[0],
        "束の長さ": bound_length,
        "線番号": labeled("1経路から指定本数を出す").outputs["Duplicate Index"],
        "本数": source.outputs["本数"],
        "種": seed_socket,
        "線径": diameter,
        "幅": source.outputs["広がった幅 (m)"],
        "ばらつき": source.outputs["線ごとのばらつき (m)"],
        "帯の半幅": half_width,
        "サンプル間隔": sample_step,
        "束の半径": bundle_radius,
        "端での広がり": labeled("広がった先の位置").outputs["Vector"],
        "端で開く割合": opening_switch.outputs["Output"],
    }.items():
        plug(socket, cable_shape.inputs[name])

    multiple = math_op("GREATER_THAN", source.outputs["本数"], 1)
    enabled = group.nodes.new("FunctionNodeBooleanMath")
    enabled.operation = "AND"
    group.links.new(multiple, enabled.inputs[0])
    group.links.new(labeled("一定間隔の結束").outputs[0], enabled.inputs[1])
    variant = group.nodes.new("GeometryNodeSwitch")
    variant.input_type = "VECTOR"
    variant.location = (2235, -1575)
    group.links.new(enabled.outputs[0], variant.inputs["Switch"])
    group.links.new(section_sum.outputs["Vector"], variant.inputs["False"])
    group.links.new(cable_shape.outputs["断面"], variant.inputs["True"])
    group.links.new(variant.outputs["Output"], plane_local.inputs["Vector"])
    for index, new_node in enumerate(n for n in group.nodes if n not in existing_nodes):
        new_node.location = (220 * (index // 6), -3500 - 230 * (index % 6))
    mod.node_group = group


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    output = args.output.resolve()
    if output == Path(bpy.data.filepath).resolve():
        raise ValueError("Choose a separate output file for the revised draft")
    collection = bpy.data.collections["配線案"]
    bundle, = (obj for obj in collection.all_objects
               if obj.type == "CURVE" and "下側の折返し・3本束" in obj.name)
    update_bundle(bundle)
    notes = bpy.data.texts["配線案の使い方"]
    previous = notes.as_string().split("\n")
    outdated = (
        "『下側の折返し・3本束』は",
        "結束する区間は束ねた幅を",
        "3本束では結束間ごとに",
        "一本ずつ仕上げる場合は",
    )
    notes.clear()
    notes.write("\n".join(line for line in previous if not line.startswith(outdated)).rstrip() + "\n")
    notes.write(
        "\n『下側の折返し・3本束』では、本数を変えても結束間で線がばらける。揺らぎの種で形を変えられる。\n"
        "『結束時の基準幅』は帯の中での線の中心配置。0なら線径に合わせて自動で詰める。\n"
        "周期的な結束では『始端で広げる長さ』『終端で広げる長さ』を別々に指定できる。\n"
        "帯の実際の厚みの範囲では線を束ねたままにする。\n"
        "一本ずつ仕上げる場合は元のガイドを複製して『辺だけ出力』を有効にし、"
        "オブジェクトをメッシュへ変換し、編集モードで全選択して P → Loose Parts で分ける。\n"
    )
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(output))


if __name__ == "__main__":
    main()
