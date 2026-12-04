import bmesh
import bpy
from bpy.props import IntProperty


KINDS = ("単線", "密集束", "細線", "ばらけた束", "被覆", "撚り線")
BUNDLES = {1, 3, 5}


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
    kind: IntProperty(default=-1, min=-1, max=5)
    count: IntProperty(default=3, min=1, max=12)

    def execute(self, ctx):
        obj = ctx.edit_object
        if not guide_node(obj):
            return {"CANCELLED"}
        bm = bmesh.from_edit_mesh(obj.data)
        if not selected_edges(bm):
            self.report({"WARNING"}, "配線の辺を選択してください")
            return {"CANCELLED"}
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


def enable_main_edge(node):
    old = node.node_tree
    if old.get("wire_main_edge_version", 0) >= 1:
        return
    from .update_wiring_study import arrange, guides
    current = guides()
    arrange(current)
    name = old.name
    old.user_remap(current)
    bpy.data.node_groups.remove(old)
    current.name = name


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
            enable_main_edge(node)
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


classes = (WIRE_OT_section, WIRE_OT_main_edge, WIRE_PT_edit)


def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.WindowManager.wire_bundle_count = IntProperty(name="束の本数", default=3, min=1, max=12)


def unregister():
    del bpy.types.WindowManager.wire_bundle_count
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
