"""Replace the free intervals of the editable three-wire fittings draft.

Open the saved Blender draft and run this script with -- --output FILE.blend.
The new node group is stored in the output file. Blender evaluates it directly.
"""

import argparse
import math
from pathlib import Path
import sys

import bpy


def free_sections():
    group = bpy.data.node_groups.new("結束間の3本の曲がり", "GeometryNodeTree")
    socket_types = {
        "断面": "NodeSocketVector",
        "距離": "NodeSocketFloat",
        "結束間隔": "NodeSocketFloat",
        "束の長さ": "NodeSocketFloat",
        "線番号": "NodeSocketInt",
        "種": "NodeSocketInt",
        "線径": "NodeSocketFloat",
        "幅": "NodeSocketFloat",
        "ばらつき": "NodeSocketFloat",
        "帯の半幅": "NodeSocketFloat",
        "終端の広がり": "NodeSocketVector",
        "終端で開く割合": "NodeSocketFloat",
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

    entry = node("NodeGroupInput", "")
    source = entry.outputs
    interval = math_op("FLOOR", math_op("DIVIDE", source["距離"], source["結束間隔"]),
                       label="結束間の区間番号")
    start = math_op("MULTIPLY", interval, source["結束間隔"])
    remaining = math_op("SUBTRACT", source["束の長さ"], start)
    length = math_op("MINIMUM", remaining, source["結束間隔"], label="結束間の実長")
    clip_zone = math_op("ADD", source["帯の半幅"], 0.00625, label="帯の両縁とサンプル間隔")
    active_length = math_op("SUBTRACT", length, math_op("MULTIPLY", 2, clip_zone))
    from_start = math_op("SUBTRACT", source["距離"], start)
    t = math_op("DIVIDE", math_op("SUBTRACT", from_start, clip_zone),
                math_op("MAXIMUM", active_length, 1e-6), label="帯を除いた区間内の位置")
    fraction = math_op("DIVIDE", math_op("MAXIMUM", active_length, 0), source["結束間隔"])
    # For the short remainder after the last clip, reduce displacement with
    # the square of the interval length so it does not introduce a sharp bend.
    short_interval = math_op("POWER", fraction, 2)
    strength = math_op("MINIMUM", 1.0, math_op("DIVIDE", source["ばらつき"], source["線径"]))
    scale = math_op("MULTIPLY", short_interval, strength)
    key = math_op("ADD", math_op("MULTIPLY", interval, 3), source["線番号"], label="区間内の線を識別")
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
    guard = math_op("DIVIDE", math.sin(math.pi / 3) * 1.075, math_op("SINE", guard_angle),
                    label="断面で線径を保つ半径")
    base_length = node("ShaderNodeVectorMath", "束の断面半径")
    base_length.operation = "LENGTH"
    connect(source["断面"], base_length.inputs[0])
    radius = math_op("ADD", guard, math_op("DIVIDE", bulge, base_length.outputs["Value"]))
    rotate = node("ShaderNodeVectorRotate", "断面の中で各線を動かす")
    rotate.rotation_type = "Z_AXIS"
    connect(source["断面"], rotate.inputs["Vector"])
    connect(angle, rotate.inputs["Angle"])
    shape = node("ShaderNodeVectorMath", "広がった断面")
    shape.operation = "SCALE"
    connect(rotate.outputs["Vector"], shape.inputs[0])
    connect(radius, shape.inputs["Scale"])
    combined = node("ShaderNodeVectorMath", "束と終端の横並びを合わせる")
    combined.operation = "ADD"
    connect(shape.outputs["Vector"], combined.inputs[0])
    connect(source["終端の広がり"], combined.inputs[1])
    # Blending the packed triangle into a row can shorten the closest
    # distance temporarily. Give the transition room while leaving its
    # endpoints and the last clip fixed.
    exit_phase = math_op("MULTIPLY", math.pi, source["終端で開く割合"])
    exit_sine = math_op("SINE", exit_phase)
    exit_clearance = math_op("ADD", 1.0, math_op("MULTIPLY", 0.08, math_op("MULTIPLY", exit_sine, exit_sine)))
    result = node("ShaderNodeVectorMath", "終端でほどけるときの離隔")
    result.operation = "SCALE"
    connect(combined.outputs["Vector"], result.inputs[0])
    connect(exit_clearance, result.inputs["Scale"])
    output = node("NodeGroupOutput", "")
    connect(result.outputs["Vector"], output.inputs["断面"])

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
    if any(n.label == "結束間の3本の曲がり" for n in original.nodes):
        raise ValueError("The draft already contains the new bundle shape")
    group = original.copy()
    group.name = "柱上の短い配線・3本束"

    def labeled(label):
        return next(item for item in group.nodes if item.label == label)

    source = next(item for item in group.nodes if item.type == "GROUP_INPUT")
    seed_socket = source.outputs["揺らぎの種"]
    seed_input = next(item for item in original.interface.items_tree if item.name == seed_socket.name)
    guide_seed = mod.properties.inputs[seed_input.identifier]["value"]
    # The guide and pre-existing terminal fan keep their shape as the free
    # intervals are varied. This also fixes the band's world position.
    for link in list(seed_socket.links):
        socket = link.to_socket
        group.links.remove(link)
        socket.default_value = guide_seed
    section_sum = labeled("断面内の位置")
    section = section_sum.inputs[0].links[0].from_socket
    cable_shape = group.nodes.new("GeometryNodeGroup")
    cable_shape.label = "結束間の3本の曲がり"
    cable_shape.node_tree = free_sections()
    cable_shape.location = (1880, -1550)
    for name, socket in {
        "断面": section,
        "距離": labeled("曲線上の距離").outputs["Length"],
        "結束間隔": labeled("実際の結束間隔").outputs[0],
        "束の長さ": labeled("束の長さ").outputs[0],
        "線番号": labeled("1経路から指定本数を出す").outputs["Duplicate Index"],
        "種": seed_socket,
        "線径": labeled("線径").outputs[0],
        "幅": labeled("広がった幅").outputs[0],
        "ばらつき": source.outputs["線ごとのばらつき (m)"],
        "終端の広がり": section_sum.inputs[1].links[0].from_socket,
        "終端で開く割合": labeled("結束区間の幅を保つ").outputs["Output"],
    }.items():
        group.links.new(socket, cable_shape.inputs[name])

    values = mod.properties.inputs
    band_socket = next(item for item in original.interface.items_tree if item.name == "結束具")
    band = values[band_socket.identifier]["value"]
    cable_shape.inputs["帯の半幅"].default_value = band.dimensions.z * 0.5 if band else 0.0

    is_three = group.nodes.new("ShaderNodeMath")
    is_three.operation = "COMPARE"
    is_three.inputs[1].default_value = 3
    is_three.inputs[2].default_value = 0.01
    group.links.new(source.outputs["本数"], is_three.inputs[0])
    enabled = group.nodes.new("FunctionNodeBooleanMath")
    enabled.operation = "AND"
    group.links.new(is_three.outputs[0], enabled.inputs[0])
    group.links.new(labeled("一定間隔の結束").outputs[0], enabled.inputs[1])
    variant = group.nodes.new("GeometryNodeSwitch")
    variant.input_type = "VECTOR"
    variant.location = (2235, -1575)
    group.links.new(enabled.outputs[0], variant.inputs["Switch"])
    group.links.new(section_sum.outputs["Vector"], variant.inputs["False"])
    group.links.new(cable_shape.outputs["断面"], variant.inputs["True"])
    group.links.new(variant.outputs["Output"], labeled("断面の横と奥行き").inputs["Vector"])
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
    notes.write(
        "\n3本束では結束間ごとに線の膨らみ方が変わる。揺らぎの種で形を変えられる。\n"
        "一本ずつ仕上げる場合は元のガイドを複製して『辺だけ出力』を有効にし、"
        "オブジェクトをメッシュへ変換し、編集モードで全選択して P → Loose Parts で分ける。\n"
    )
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(output))


if __name__ == "__main__":
    main()
