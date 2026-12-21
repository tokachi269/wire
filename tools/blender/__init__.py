from pathlib import Path

import bmesh
import bpy
from bpy.props import FloatProperty, IntProperty


KINDS = ("単線", "密集束", "細線", "ばらけた束", "被覆", "撚り線", "結線")
BUNDLES = {1, 3, 5, 6}


def guide_node(obj):
    if obj and obj.type == "MESH":
        for mod in obj.modifiers:
            if mod.type == "NODES" and mod.node_group:
                for node in mod.node_group.nodes:
                    if node.type == "GROUP" and node.label == "辺から区間と分岐断面を取る":
                        return node
    return None


def selected_edges(bm):
    edges = [edge for edge in bm.edges if edge.select and not edge.hide]
    if not edges:
        verts = [v for v in bm.verts if v.select and not v.hide]
        if len(verts) == 1 and len(verts[0].link_edges) == 1:
            return list(verts[0].link_edges)
    return edges


def int_layer(elements, name):
    layers = elements.layers.int
    return layers.get(name) or layers.new(name)


class WIRE_OT_section(bpy.types.Operator):
    bl_idname = "mesh.wire_sidebar_section"
    bl_label = "選択区間に適用"
    bl_options = {"REGISTER", "UNDO"}
    kind: IntProperty(default=-1, min=-1, max=len(KINDS) - 1)
    count: IntProperty(default=3, min=1, max=12)

    def execute(self, ctx):
        obj = ctx.edit_object
        if not guide_node(obj):
            return {"CANCELLED"}
        bm = bmesh.from_edit_mesh(obj.data)
        if not selected_edges(bm):
            self.report({"WARNING"}, "配線の辺を選択してください")
            return {"CANCELLED"}
        prepare_topology(ctx, obj, bm)
        kind = int_layer(bm.edges, "wire_kind")
        count = int_layer(bm.edges, "wire_count")
        for edge in selected_edges(bm):
            if self.kind >= 0:
                edge[kind] = self.kind
            if edge[kind] in BUNDLES:
                edge[count] = self.count
            elif self.kind >= 0:
                edge[count] = 0
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        return {"FINISHED"}


def junctions(bm, edges):
    if len(edges) == 1:
        return [v for v in edges[0].verts if len(v.link_edges) >= 3]
    if not edges:
        verts = [v for v in bm.verts if v.select and not v.hide]
        if len(verts) == 1 and len(verts[0].link_edges) >= 3:
            return verts
    return []


def enable_edit_fields(node):
    old = node.node_tree
    if old.get("wire_main_edge_version", 0) >= 2 and node.id_data.get("wire_edit_fields"):
        return
    from .update_wiring_study import arrange, edit_fields, guides
    current = guides()
    arrange(current)
    name = old.name
    old.user_remap(current)
    bpy.data.node_groups.remove(old)
    current.name = name
    edit_fields(node.id_data)


def prepare_topology(ctx, obj, bm):
    """Keep the exact existing noise seeds before an edit can renumber splines."""
    node = guide_node(obj)
    enable_edit_fields(node)
    if bm.edges.layers.int.get("wire_noise_key") is not None or not bm.edges:
        return
    mesh = bpy.data.meshes.new("配線の区間番号")
    probe = bpy.data.objects.new(mesh.name, mesh)
    tree = bpy.data.node_groups.new(mesh.name, "GeometryNodeTree")
    try:
        snapshot = bm.copy()
        snapshot.to_mesh(mesh)
        snapshot.free()
        ctx.scene.collection.objects.link(probe)
        for direction in ("INPUT", "OUTPUT"):
            tree.interface.new_socket(name="Geometry", in_out=direction, socket_type="NodeSocketGeometry")
        source = tree.nodes.new("NodeGroupInput")
        guide = tree.nodes.new("GeometryNodeGroup")
        guide.node_tree = node.node_tree
        lines = tree.nodes.new("GeometryNodeCurveToMesh")
        end = tree.nodes.new("NodeGroupOutput")
        tree.links.new(source.outputs[0],guide.inputs[0])
        tree.links.new(guide.outputs["区間設定"],lines.inputs[0])
        tree.links.new(lines.outputs[0],end.inputs[0])
        probe.modifiers.new("区間", "NODES").node_group = tree
        evaluated = probe.evaluated_get(ctx.evaluated_depsgraph_get()).data
        ids = evaluated.attributes.get("wg_id")
        sections = evaluated.attributes.get("wp_section")
        if not ids or not sections:
            return
        keys = {}
        heads = set()
        seen_sections = set()
        for e in evaluated.edges:
            a,b = e.vertices
            pair = tuple(sorted((ids.data[a].value, ids.data[b].value)))
            i = e.index if sections.domain == "EDGE" else a
            keys[pair] = sections.data[i].value + 1
            if keys[pair] not in seen_sections:
                seen_sections.add(keys[pair])
                heads.add(ids.data[a].value)
        head = int_layer(bm.verts, "wire_run_start")
        layer = int_layer(bm.edges, "wire_noise_key")
        bm.verts.index_update()
        for v in bm.verts:
            if len(v.link_edges)==1 and v.index in heads:
                v[head] = 1
        for e in bm.edges:
            pair = tuple(sorted(v.index for v in e.verts))
            e[layer] = keys.get(pair, 0)
    finally:
        bpy.data.objects.remove(probe, do_unlink=True)
        bpy.data.meshes.remove(mesh)
        bpy.data.node_groups.remove(tree)


def extrusion_source(v, bm, distances, history):
    incident = list(v.link_edges)
    if not incident:
        return None
    for e in reversed(history):
        if isinstance(e, bmesh.types.BMEdge) and e in incident:
            return e
    main = bm.verts.layers.int.get("wire_main_edge")
    ids = bm.edges.layers.int.get("wire_edge_id")
    if main and ids and v[main]:
        marked = [e for e in incident if e[ids] == v[main]]
        if len(marked) == 1:
            return marked[0]
    kinds = bm.edges.layers.int.get("wire_kind")
    sheaths = [e for e in incident if kinds and e[kinds] == 4]
    if len(sheaths) == 1:
        return sheaths[0]
    return min(incident, key=lambda e: (distances.get(e.other_vert(v), float("inf")), e.index))


def root_distances(bm, selected):
    # Match Shortest Edge Paths, whose default cost is one per edge.
    from collections import deque
    result = {}
    for start in selected:
        if start in result:
            continue
        island = {start}
        queue = [start]
        while queue:
            v = queue.pop()
            for e in v.link_edges:
                w = e.other_vert(v)
                if w not in island:
                    island.add(w)
                    queue.append(w)
        root = min(island, key=lambda v: v.index)
        result[root] = 0
        queue = deque([root])
        while queue:
            v = queue.popleft()
            for e in v.link_edges:
                w = e.other_vert(v)
                if w not in result:
                    result[w] = result[v] + 1
                    queue.append(w)
    return result


def extrude_guides(ctx, obj):
    bm = bmesh.from_edit_mesh(obj.data)
    prepare_topology(ctx, obj, bm)
    ids = int_layer(bm.edges, "wire_edge_id")
    pair_a = int_layer(bm.verts, "wire_through_a")
    pair_b = int_layer(bm.verts, "wire_through_b")
    head = int_layer(bm.verts, "wire_run_start")
    prefix = int_layer(bm.verts, "wire_prefix")
    bm.verts.index_update()
    bm.edges.index_update()
    selected = [v for v in bm.verts if v.select and not v.hide]
    edges = [e for e in bm.edges if e.select and not e.hide]
    history = list(bm.select_history)
    distances = root_distances(bm, selected)
    next_id = max((e[ids] for e in bm.edges), default=0)
    sources = {}
    for v in selected:
        sources[v] = extrusion_source(v, bm, distances, history)
        if len(v.link_edges) == 2:
            for layer,e in zip((pair_a,pair_b),v.link_edges):
                if not e[ids]:
                    next_id += 1
                    e[ids] = next_id
                v[layer] = e[ids]
    inherited = [bm.edges.layers.int.get(name) for name in ("wire_kind","wire_count","wire_noise_key")]
    inherited.append(bm.edges.layers.float.get("wire_wobble"))
    def copy_settings(edge, source):
        if source is not None:
            for layer in inherited:
                if layer is not None:
                    edge[layer] = source[layer]
    tips = {v: bm.verts.new(v.co) for v in selected}
    for v,tip in tips.items():
        if len(v.link_edges) == 1 and (v[head] or v[prefix]):
            tip[prefix] = 1
        link = bm.edges.new((v,tip))
        copy_settings(link,sources[v])
        link.select_set(False)
    rim = []
    for e in edges:
        a,b = e.verts
        other = bm.edges.new((tips[a],tips[b]))
        copy_settings(other,e)
        rim.append(other)
    for e in edges:
        e.select_set(False)
    for v,tip in tips.items():
        v.select_set(False)
        tip.select_set(True)
    for e in rim:
        e.select_set(True)
    bm.select_history.clear()
    if tips:
        active = next((tips[v] for v in reversed(history) if v in tips), next(iter(tips.values())))
        bm.select_history.add(active)
    bmesh.update_edit_mesh(obj.data)


class WIRE_OT_extrude_guides(bpy.types.Operator):
    bl_idname = "mesh.wire_extrude_guides"
    bl_label = "配線を押し出す"
    bl_options = {"UNDO"}

    @classmethod
    def poll(cls, ctx):
        return ctx.mode == "EDIT_MESH" and all(guide_node(o) for o in ctx.objects_in_mode_unique_data)

    def execute(self, ctx):
        for obj in ctx.objects_in_mode_unique_data:
            if any(v.select for v in bmesh.from_edit_mesh(obj.data).verts):
                extrude_guides(ctx, obj)
        return {"FINISHED"}


class WIRE_OT_extrude_move(bpy.types.Macro):
    bl_idname = "mesh.wire_extrude_move"
    bl_label = "配線を押し出して移動"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, ctx):
        return WIRE_OT_extrude_guides.poll(ctx)


class WIRE_OT_wobble(bpy.types.Operator):
    bl_idname = "mesh.wire_local_wobble"
    bl_label = "選択区間の揺らぎを設定"
    bl_options = {"REGISTER", "UNDO"}
    offset: FloatProperty(name="全体値からの増減", subtype="DISTANCE")

    def execute(self, ctx):
        obj = ctx.edit_object
        node = guide_node(obj)
        if not node:
            return {"CANCELLED"}
        bm = bmesh.from_edit_mesh(obj.data)
        if not selected_edges(bm):
            return {"CANCELLED"}
        enable_edit_fields(node)
        layer = bm.edges.layers.float.get("wire_wobble") or bm.edges.layers.float.new("wire_wobble")
        for edge in selected_edges(bm):
            edge[layer] = self.offset
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        return {"FINISHED"}


class WIRE_OT_main_edge(bpy.types.Operator):
    bl_idname = "mesh.wire_main_edge"
    bl_label = "この線を幹にする"
    bl_options = {"REGISTER", "UNDO"}
    vertex: IntProperty(default=-1)
    clear: bpy.props.BoolProperty(default=False)

    def execute(self, ctx):
        obj = ctx.edit_object
        node = guide_node(obj)
        if not node:
            return {"CANCELLED"}
        bm = bmesh.from_edit_mesh(obj.data)
        bm.verts.index_update()
        edges = selected_edges(bm)
        forks = junctions(bm, edges)
        wanted = self.vertex if self.vertex >= 0 else forks[0].index if len(forks) == 1 else -1
        if not any(v.index == wanted for v in forks) or (not self.clear and len(edges) != 1):
            self.report({"WARNING"}, "分岐に接する辺か、押し出した直後の先端を選択してください")
            return {"CANCELLED"}
        if not self.clear:
            prepare_topology(ctx, obj, bm)
        main = int_layer(bm.verts, "wire_main_edge")
        bm.verts.ensure_lookup_table()
        if self.clear:
            bm.verts[wanted][main] = 0
        else:
            ids = int_layer(bm.edges, "wire_edge_id")
            edge = selected_edges(bm)[0]
            fork = bm.verts[wanted]
            tag = edge[ids]
            if tag <= 0 or sum(e[ids] == tag for e in fork.link_edges) != 1:
                tag = 1 + max((e[ids] for e in bm.edges), default=0)
                edge[ids] = tag
            fork[main] = tag
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        return {"FINISHED"}


class WIRE_OT_select_wobble(bpy.types.Operator):
    bl_idname = "mesh.wire_select_wobble"
    bl_label = "補正のある辺を選択"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, ctx):
        obj = ctx.edit_object
        if not guide_node(obj):
            return {"CANCELLED"}
        bm = bmesh.from_edit_mesh(obj.data)
        layer = bm.edges.layers.float.get("wire_wobble")
        corrected = [edge for edge in bm.edges if layer and edge[layer]]
        if not corrected:
            self.report({"INFO"}, "補正のある辺はありません")
            return {"CANCELLED"}
        # Vertex mode cannot show two corrected edges without the uncorrected
        # one between them, and flushing selection upward brings it back.
        ctx.tool_settings.mesh_select_mode = (False, True, False)
        for vert in bm.verts:
            vert.select = False
        for edge in bm.edges:
            edge.select = False
        for edge in corrected:
            edge.select = True
            for vert in edge.verts:
                vert.select = True
        bm.select_history.clear()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        return {"FINISHED"}


def repository():
    """The add-on is installed outside the repository, so the open file is what
    says where the products belong."""
    path = Path(bpy.data.filepath)
    if path.name != "pole_wiring.blend":
        return None
    repo = path.resolve().parents[2]
    return repo if (repo / "web/src/assets").is_dir() else None


def export_blocker(ctx):
    if repository() is None:
        return "リポジトリ内の pole_wiring.blend を開いてください"
    if ctx.mode != "OBJECT":
        return "オブジェクトモードで実行してください"
    return ""


class WIRE_OT_export(bpy.types.Operator):
    bl_idname = "wm.wire_export_fittings"
    bl_label = "製品モデルを書き出す"
    bl_description = "Fittings と固定配線、各金具シーンを web/src/assets へ出力する"

    def execute(self, ctx):
        blocked = export_blocker(ctx)
        if blocked:
            self.report({"ERROR"}, blocked)
            return {"CANCELLED"}
        from .export_fittings import export_products
        repo = repository()
        try:
            export_products(repo)
        except ValueError as error:
            self.report({"ERROR"}, str(error))
            return {"CANCELLED"}
        self.report({"INFO"}, f"{repo / 'web/src/assets'} へ書き出しました")
        return {"FINISHED"}


class WIRE_PT_export(bpy.types.Panel):
    bl_idname = "WIRE_PT_export"
    bl_label = "書き出し"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "配線"

    @classmethod
    def poll(cls, ctx):
        return bpy.data.collections.get("Fittings") is not None

    def draw(self, ctx):
        layout = self.layout
        blocked = export_blocker(ctx)
        if blocked:
            layout.label(text=blocked, icon="ERROR")
        row = layout.row()
        row.enabled = not blocked
        row.operator(WIRE_OT_export.bl_idname, text="製品モデルを書き出す", icon="EXPORT")


class WIRE_PT_edit(bpy.types.Panel):
    bl_idname = "WIRE_PT_edit"
    bl_label = "配線編集"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "配線"

    @classmethod
    def poll(cls, ctx):
        return guide_node(ctx.active_object) is not None

    def draw(self, ctx):
        layout = self.layout
        if ctx.mode != "EDIT_MESH":
            layout.operator("object.editmode_toggle", text="編集モードに入る")
            return
        bm = bmesh.from_edit_mesh(ctx.edit_object.data)
        edges = selected_edges(bm)
        kinds = bm.edges.layers.int.get("wire_kind")
        counts = bm.edges.layers.int.get("wire_count")
        current = {e[kinds] if kinds else 0 for e in edges}
        bundle_counts = {(e[counts] if counts else 0) or 3 for e in edges if kinds and e[kinds] in BUNDLES}
        if not edges:
            layout.label(text="辺または押し出した先端を選択")
        elif len(current) == 1:
            k = next(iter(current))
            label = KINDS[k] if k in range(len(KINDS)) else "不明"
            if bundle_counts:
                label += f"・{next(iter(bundle_counts))}本" if len(bundle_counts) == 1 else "・本数混在"
            layout.label(text=f"選択中　{label}（{len(edges)}辺）")
        else:
            layout.label(text=f"選択中　複数のタイプ（{len(edges)}辺）")
        wm = ctx.window_manager
        row = layout.row(align=True)
        row.prop(wm, "wire_bundle_count", text="本数")
        apply_count = row.row(align=True)
        apply_count.enabled = bool(bundle_counts)
        apply_count.operator(WIRE_OT_section.bl_idname, text="本数を適用").count = wm.wire_bundle_count
        grid = layout.grid_flow(columns=2, align=True)
        grid.enabled = bool(edges)
        for i, name in enumerate(KINDS):
            op = grid.operator(WIRE_OT_section.bl_idname, text=name, depress=current == {i})
            op.kind = i
            op.count = wm.wire_bundle_count
        layout.separator()
        forks = junctions(bm, edges)
        if not forks:
            layout.label(text="幹の指定は分岐に接する辺を選択")
        main = bm.verts.layers.int.get("wire_main_edge")
        ids = bm.edges.layers.int.get("wire_edge_id")
        for fork in forks:
            if len(forks) > 1:
                layout.label(text=f"頂点 {fork.index} 側")
            tag = fork[main] if main else 0
            if len(edges) == 1:
                chosen = bool(tag and ids and edges[0][ids] == tag)
                op = layout.operator(WIRE_OT_main_edge.bl_idname, text="この線を幹にする", depress=chosen)
                op.vertex = fork.index
            if tag:
                op = layout.operator(WIRE_OT_main_edge.bl_idname, text="幹を自動に戻す")
                op.vertex = fork.index
                op.clear = True
        header, body = layout.panel("wire_local_wobble", default_closed=True)
        # A local correction looks the same as the global setting until the
        # edge is selected, so the count says where the exceptions are.
        corrected = bm.edges.layers.float.get("wire_wobble")
        exceptions = sum(1 for e in bm.edges if corrected and e[corrected]) if corrected else 0
        header.label(text=f"区間の揺らぎ（補正 {exceptions} 辺）" if exceptions else "区間の揺らぎ")
        if body:
            layer = bm.edges.layers.float.get("wire_wobble")
            values = {round(e[layer],6) if layer else 0 for e in edges}
            if values == {0}:
                body.label(text="選択中：全体設定")
            elif values:
                body.label(text=f"選択中：{next(iter(values)):+g} m" if len(values)==1 else "選択中：複数の値")
            if exceptions:
                body.operator(WIRE_OT_select_wobble.bl_idname, text=f"補正のある{exceptions}辺を選択")
            body.prop(wm, "wire_wobble_offset", text="大きな揺らぎの増減")
            row = body.row(align=True)
            row.enabled = bool(edges)
            row.operator(WIRE_OT_wobble.bl_idname, text="適用").offset = wm.wire_wobble_offset
            row.operator(WIRE_OT_wobble.bl_idname, text="全体に戻す").offset = 0


classes = (WIRE_OT_section, WIRE_OT_main_edge, WIRE_OT_wobble, WIRE_OT_select_wobble, WIRE_OT_extrude_guides, WIRE_OT_extrude_move, WIRE_OT_export, WIRE_PT_edit, WIRE_PT_export)
keymaps = []


def register():
    # Blender reloads the extension entry point when enabling an update in
    # an open session. Refresh the graph builder if the old version used it.
    import importlib
    import sys
    for name in ("glb_lines", "export_fittings", "update_wiring_study"):
        module = sys.modules.get(__package__ + "." + name)
        if module is not None:
            importlib.reload(module)
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.WindowManager.wire_bundle_count = IntProperty(name="束の本数", default=3, min=1, max=12)
    bpy.types.WindowManager.wire_wobble_offset = FloatProperty(name="揺らぎの増減", subtype="DISTANCE", default=.01, precision=3)
    WIRE_OT_extrude_move.define("MESH_OT_wire_extrude_guides")
    WIRE_OT_extrude_move.define("TRANSFORM_OT_translate")
    config = bpy.context.window_manager.keyconfigs.addon
    if config:
        km = config.keymaps.new(name="Mesh", space_type="EMPTY")
        keymaps.append((km, km.keymap_items.new(WIRE_OT_extrude_move.bl_idname, "E", "PRESS", head=True)))


def unregister():
    for km,item in keymaps:
        km.keymap_items.remove(item)
    keymaps.clear()
    del bpy.types.WindowManager.wire_wobble_offset
    del bpy.types.WindowManager.wire_bundle_count
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
