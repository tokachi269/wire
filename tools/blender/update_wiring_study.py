"""Build the next editable wiring study from the preceding Blender study."""
import math
from pathlib import Path
import bpy
from mathutils import Vector

OUTER = "柱上の配線"
COUNT = "wire_count"
KIND = "wire_kind"
BAND_WIDTH = "バンドの幅 (m)"
BAND_LENGTH = "バンドの長さ (m)"
BAND_THICK = "バンドの厚み (m)"
PITCH = "撚りピッチ (m)"


class GN:
    def __init__(self, g):
        self.g=g
        self.entry=next(n for n in g.nodes if n.type=="GROUP_INPUT")
    def node(self,k,label=""):
        n=self.g.nodes.new(k); n.label=label; return n
    def label(self,s):
        return next(n for n in self.g.nodes if n.label==s)
    def put(self,v,s):
        if isinstance(v,bpy.types.NodeSocket): self.g.links.new(v,s)
        else:
            for l in list(s.links): self.g.links.remove(l)
            s.default_value=v
    def set(self,n,**values):
        for k,v in values.items():self.put(v,n.inputs[k])
        return n
    def calc(self,op,*vs):
        n=self.node("ShaderNodeMath");n.operation=op
        for i,v in enumerate(vs):self.put(v,n.inputs[i])
        return n.outputs[0]
    def vec(self,op,a,b=None):
        n=self.node("ShaderNodeVectorMath");n.operation=op;self.put(a,n.inputs[0])
        if b is not None:self.put(b,n.inputs["Scale"] if op=="SCALE" else n.inputs[1])
        return n.outputs["Value" if op in ("LENGTH","DOT_PRODUCT","DISTANCE") else "Vector"]
    def xyz(self,x=0,y=0,z=0):
        n=self.node("ShaderNodeCombineXYZ")
        for i,v in enumerate([x,y,z]):self.put(v,n.inputs[i])
        return n.outputs[0]
    def axes(self,v):
        n=self.node("ShaderNodeSeparateXYZ");self.put(v,n.inputs[0]);return list(n.outputs)
    def pick(self,typ,test,yes,no):
        n=self.node("GeometryNodeSwitch");n.input_type=typ
        for k,v in (("Switch",test),("True",yes),("False",no)):self.put(v,n.inputs[k])
        return n.outputs[0]
    def eq(self,a,b):return self.calc("COMPARE",a,b,.1)
    def attr(self,name,typ="INT"):
        n=self.node("GeometryNodeInputNamedAttribute");n.data_type=typ;n.inputs["Name"].default_value=name;return n.outputs["Attribute"]
    def store(self,geo,fields,domain="POINT"):
        for name,typ,val in fields:
            n=self.node("GeometryNodeStoreNamedAttribute",name);n.data_type=typ;n.domain=domain
            self.set(n,Geometry=geo,Name=name,Value=val);geo=n.outputs[0]
        return geo
    def acc(self,v,key,typ="INT",out="Total"):
        n=self.node("GeometryNodeAccumulateField");n.data_type=typ;n.domain="POINT"
        self.set(n,Value=v,**{"Group ID":key});return n.outputs[out]
    def sample(self,geo,v,i,typ="FLOAT_VECTOR",domain="POINT"):
        n=self.node("GeometryNodeSampleIndex");n.data_type=typ;n.domain=domain
        self.set(n,Geometry=geo,Index=i,Value=v);return n.outputs["Value"]
    def at(self,v,i,typ):
        n=self.node("GeometryNodeFieldAtIndex");n.data_type=typ;n.domain="POINT";self.set(n,Index=i,Value=v);return n.outputs["Value"]
    def pos(self,geo,p):
        n=self.node("GeometryNodeSetPosition");self.set(n,Geometry=geo,Position=p);return n.outputs[0]
    def sel(self,geo,selection,domain):
        n=self.node("GeometryNodeSeparateGeometry");n.domain=domain;self.set(n,Geometry=geo,Selection=selection);return n.outputs[0]
    def mix(self,a,b,factor):
        return self.vec("ADD",a,self.vec("SCALE",self.vec("SUBTRACT",b,a),factor))
    def smooth(self,v,lo,hi):
        n=self.node("ShaderNodeMapRange");n.interpolation_type="SMOOTHSTEP"
        self.set(n,Value=v,**{"From Min":lo,"From Max":hi});return n.outputs[0]
    def rot(self,axis):
        n=self.node("FunctionNodeAxesToRotation");n.primary_axis="Z";n.secondary_axis="X"
        self.put(axis,n.inputs[0]);self.put((1,0,0),n.inputs[1]);return n.outputs[0]
    def rotate(self,v,r):
        n=self.node("FunctionNodeRotateVector");self.set(n,Vector=v,Rotation=r);return n.outputs[0]
    def socket(self,name,default,desc,typ="NodeSocketFloat"):
        s=self.g.interface.new_socket(name=name,in_out="INPUT",socket_type=typ)
        if typ=="NodeSocketFloat":s.subtype="DISTANCE";s.min_value=0
        if default is not None:s.default_value=default
        s.description=desc;return self.entry.outputs[name]
    def redirect(self,old,new):
        dest=[l.to_socket for l in old.links]
        for l in list(old.links):self.g.links.remove(l)
        for s in dest:self.put(new,s)


def group(name,inputs):
    g=bpy.data.node_groups.new(name,"GeometryNodeTree")
    for n,k in inputs:g.interface.new_socket(name=n,in_out="INPUT",socket_type=k)
    g.interface.new_socket(name="Geometry",in_out="OUTPUT",socket_type="NodeSocketGeometry")
    g.nodes.new("NodeGroupInput");g.nodes.new("NodeGroupOutput")
    return GN(g)


def port_radius(t,count,r):
    return t.pick("FLOAT",t.calc("GREATER_THAN",count,1.5),
                  t.calc("DIVIDE",t.calc("MULTIPLY",r,1.03),t.calc("SINE",t.calc("DIVIDE",math.pi,t.calc("MAXIMUM",2,count)))),0)


def round_returns(t, curve):
    """Give a returning branch room for a quarter turn before it heads back."""
    index=t.node("GeometryNodeInputIndex").outputs[0]
    p=t.node("GeometryNodeInputPosition").outputs[0]
    weight=t.attr("wp_turn","FLOAT")
    end=t.node("GeometryNodeCurveEndpointSelection")
    end.inputs["Start Size"].default_value=0
    at_end=end.outputs[0]
    following=t.node("GeometryNodeOffsetPointInCurve")
    t.put(1,following.inputs["Offset"])
    next_end=t.at(t.calc("MULTIPLY",at_end,weight),following.outputs["Point Index"],"FLOAT")
    cut=t.calc("MAXIMUM",t.pick("FLOAT",at_end,0,weight),
               t.calc("MULTIPLY",following.outputs["Is Valid Offset"],next_end))
    # Keep neighboring AUTO handles at their authored-curve positions when
    # Blender inserts a knot. Otherwise crossing 90 degrees shifts the curve.
    preceding=t.node("GeometryNodeOffsetPointInCurve")
    t.put(-1,preceding.inputs["Offset"])
    prev_cut=t.at(cut,preceding.outputs["Point Index"],"FLOAT")
    hold=t.node("GeometryNodeCurveSetHandles");hold.handle_type="FREE";hold.mode={"LEFT","RIGHT"}
    t.set(hold,Curve=curve,Selection=t.calc("MAXIMUM",cut,t.calc("MULTIPLY",preceding.outputs["Is Valid Offset"],prev_cut)))
    marked=t.store(hold.outputs[0],[("wp_knot","FLOAT",index)])
    split=t.node("GeometryNodeSubdivideCurve","折り返す区間にだけ中間点を置く")
    t.set(split,Curve=marked,Cuts=t.calc("GREATER_THAN",cut,0))
    knot=t.attr("wp_knot","FLOAT")
    middle=t.calc("GREATER_THAN",t.calc("FRACT",knot),.25)
    lo=t.calc("FLOOR",knot);hi=t.calc("CEIL",knot)
    def original(field,i,typ="FLOAT_VECTOR"):
        return t.sample(curve,field,i,typ)
    left_weight=original(t.pick("FLOAT",at_end,0,weight),lo,"FLOAT")
    right_weight=original(t.pick("FLOAT",at_end,weight,0),hi,"FLOAT")
    total=t.calc("ADD",left_weight,right_weight)
    blend=t.calc("DIVIDE",right_weight,total)
    influence=t.calc("MINIMUM",1,total)
    direction=t.attr("wp_dir","FLOAT_VECTOR")
    side=t.attr("wp_turn_side","FLOAT_VECTOR")
    radius=t.calc("MULTIPLY",t.attr("wp_len","FLOAT"),1.05)
    advance=t.vec("SCALE",direction,radius)
    lateral=t.vec("SCALE",side,radius)
    apex=t.vec("ADD",p,t.vec("ADD",advance,lateral))
    # A quarter circle's cubic handles are 4/3*tan(pi/8) times its radius.
    handle_ratio=4/3*math.tan(math.pi/8)
    radial_handle=t.vec("ADD",p,t.vec("SCALE",advance,handle_ratio))
    middle_pos=t.mix(original(apex,lo),original(apex,hi),blend)
    handles=t.node("GeometryNodeInputCurveHandlePositions")
    positions=[("wp_turn_pos","FLOAT_VECTOR",t.pick("VECTOR",middle,t.mix(p,middle_pos,influence),p))]
    # The return leg spans the distance back to the authored point. Give it
    # a longer tangent so curvature does not spike just beyond the apex.
    for mode in ("Left","Right"):
        target0=t.vec("ADD",apex,t.vec("SCALE",lateral,-handle_ratio if mode=="Left" else 1.5))
        target1=t.vec("ADD",apex,t.vec("SCALE",lateral,1.5 if mode=="Left" else -handle_ratio))
        target=t.mix(original(target0,lo),original(target1,hi),blend)
        old=handles.outputs[mode]
        # Subdivision halves the original root handle. Keep that exact baseline
        # as the bend weight goes to zero, including at a reversed spline end.
        handle=t.pick("VECTOR",middle,t.mix(old,target,influence),t.mix(old,radial_handle,weight))
        positions.append(("wp_turn_"+mode,"FLOAT_VECTOR",handle))
    geo=t.store(split.outputs[0],positions)
    selected=t.calc("MAXIMUM",middle,weight)
    free=t.node("GeometryNodeCurveSetHandles");free.handle_type="FREE";free.mode={"LEFT","RIGHT"}
    t.set(free,Curve=geo,Selection=selected)
    geo=t.pos(free.outputs[0],t.attr("wp_turn_pos","FLOAT_VECTOR"))
    for mode in ("Left","Right"):
        endpoint=t.pick("FLOAT",at_end,int(mode=="Left"),int(mode=="Right"))
        handle=t.node("GeometryNodeSetCurveHandlePositions");handle.mode=mode.upper()
        t.set(handle,Curve=geo,Selection=t.calc("MAXIMUM",middle,t.calc("MULTIPLY",endpoint,weight)),
              Position=t.attr("wp_turn_"+mode,"FLOAT_VECTOR"))
        geo=handle.outputs[0]
    for name in ("wp_knot","wp_turn","wp_turn_side","wp_turn_pos","wp_turn_Left","wp_turn_Right"):
        remove=t.node("GeometryNodeRemoveAttribute");t.set(remove,Geometry=geo,Name=name);geo=remove.outputs[0]
    return geo


def guides():
    t=group("配線ガイドの区間",[("Geometry","NodeSocketGeometry"),("線半径","NodeSocketFloat")])
    t.g.interface.new_socket(name="区間設定",in_out="OUTPUT",socket_type="NodeSocketGeometry")
    geo=t.entry.outputs["Geometry"];r=t.entry.outputs["線半径"]
    idx=t.node("GeometryNodeInputIndex").outputs[0];p=t.node("GeometryNodeInputPosition").outputs[0]
    deg=t.node("GeometryNodeInputMeshVertexNeighbors").outputs["Vertex Count"]
    island=t.node("GeometryNodeInputMeshIsland").outputs["Island Index"]
    root=t.eq(t.acc(1,island,"INT","Trailing"),0)
    path=t.node("GeometryNodeInputShortestEdgePaths","最初の頂点からの接続");t.put(root,path.inputs["End Vertex"])
    gs=t.store(geo,[("wg_id","INT",idx),("wg_parent","INT",path.outputs["Next Vertex Index"]),("wg_degree","INT",deg),("wg_pos","FLOAT_VECTOR",p)])
    kind=t.attr(KIND);n=t.attr(COUNT)
    bundle=t.calc("MAXIMUM",t.eq(kind,1),t.calc("MAXIMUM",t.eq(kind,3),t.eq(kind,5)))
    count=t.pick("INT",bundle,t.pick("INT",t.calc("GREATER_THAN",n,.5),t.calc("MINIMUM",12,n),3),1)
    ends=t.node("GeometryNodeInputMeshEdgeVertices")
    gs=t.store(gs,[("wg_edge","INT",idx),("wg_a","INT",ends.outputs["Vertex Index 1"]),("wg_b","INT",ends.outputs["Vertex Index 2"]),("wg_count","INT",count),("wg_kind","INT",kind)],"EDGE")
    dup=t.node("GeometryNodeDuplicateElements","辺の両端を別々に扱う");dup.domain="EDGE";t.set(dup,Geometry=gs,Amount=1)
    vid=t.attr("wg_id");a=t.attr("wg_a");b=t.attr("wg_b");other=t.pick("INT",t.eq(vid,a),b,a)
    order=t.node("GeometryNodeSortElements");order.domain="POINT";t.set(order,Geometry=dup.outputs[0],**{"Sort Weight":other,"Group ID":vid})
    q=t.sample(geo,p,other);way=t.vec("NORMALIZE",t.vec("SUBTRACT",q,p))
    parent=t.eq(other,t.attr("wg_parent"));is_tube=t.eq(t.attr("wg_kind"),4)
    chosen=t.attr("wire_main_edge")
    match=t.calc("MULTIPLY",t.calc("GREATER_THAN",chosen,0),t.eq(t.attr("wire_edge_id"),chosen))
    explicit=t.calc("MULTIPLY",t.calc("GREATER_THAN",t.attr("wg_degree"),2.5),t.eq(t.acc(match,vid),1))
    parent=t.pick("BOOLEAN",explicit,match,parent)
    edge_id=t.attr("wire_edge_id")
    first=t.attr("wire_through_a");second=t.attr("wire_through_b")
    keep=t.calc("MAXIMUM",t.eq(edge_id,first),t.eq(edge_id,second))
    pair=t.calc("MULTIPLY",t.calc("GREATER_THAN",t.calc("MINIMUM",first,second),0),t.eq(t.acc(keep,vid),2))
    pair=t.calc("MULTIPLY",pair,t.calc("SUBTRACT",1,explicit))
    # Base tangents, slot counts and sheath fit on the pre-existing path.
    # A new side tap may use its port, but cannot enlarge or rotate that port.
    original=t.pick("BOOLEAN",pair,keep,True)
    tube_entry=t.calc("MULTIPLY",is_tube,original)
    one_tube=t.eq(t.acc(tube_entry,vid),1)
    # An explicit non-sheath entry also takes precedence over the sheath tangent.
    shell_entry=t.calc("MULTIPLY",one_tube,t.pick("BOOLEAN",explicit,t.acc(t.calc("MULTIPLY",match,is_tube),vid),True))
    eligible=t.pick("BOOLEAN",shell_entry,t.calc("SUBTRACT",1,tube_entry),t.calc("SUBTRACT",1,parent))
    cnt=t.attr("wg_count");eligible_count=t.calc("MULTIPLY",eligible,cnt)
    outgoing=t.acc(t.calc("MULTIPLY",eligible_count,original),vid)
    incoming=t.acc(t.calc("MULTIPLY",cnt,parent),vid)
    slots=t.pick("INT",shell_entry,outgoing,t.pick("INT",t.calc("GREATER_THAN",incoming,.5),incoming,outgoing))
    base=t.pick("INT",eligible,t.acc(t.calc("MULTIPLY",eligible_count,original),vid,"INT","Trailing"),0)
    d=t.attr("wg_degree")
    tangent=t.acc(t.vec("SCALE",way,t.calc("MULTIPLY",original,t.pick("FLOAT",parent,-1,1))),vid,"FLOAT_VECTOR")
    into=t.acc(t.vec("SCALE",way,t.calc("MULTIPLY",parent,-1)),vid,"FLOAT_VECTOR")
    shell_axis=t.acc(t.vec("SCALE",way,t.calc("MULTIPLY",tube_entry,-1)),vid,"FLOAT_VECTOR")
    effective_degree=t.pick("INT",pair,2,d)
    generic=t.pick("VECTOR",t.calc("MULTIPLY",t.calc("GREATER_THAN",effective_degree,2.5),t.calc("GREATER_THAN",incoming,.5)),into,tangent)
    axis=t.vec("NORMALIZE",t.pick("VECTOR",shell_entry,shell_axis,generic))
    sign=t.pick("FLOAT",shell_entry,t.pick("FLOAT",tube_entry,-1,1),t.pick("FLOAT",parent,-1,1))
    away=t.vec("SCALE",axis,sign)
    code=t.calc("MULTIPLY_ADD",t.attr("wg_kind"),16,cnt)
    same=t.eq(t.acc(code,vid),t.calc("MULTIPLY",code,2))
    through=t.calc("MULTIPLY",t.eq(d,2),same)
    same_pair=t.eq(t.acc(t.calc("MULTIPLY",code,keep),vid),t.calc("MULTIPLY",code,2))
    keep=t.calc("MULTIPLY",keep,pair)
    through=t.calc("MAXIMUM",through,t.calc("MULTIPLY",keep,same_pair))
    boundary=t.calc("MULTIPLY",t.calc("SUBTRACT",1,through),t.calc("GREATER_THAN",d,1.5))
    alignment=t.vec("DOT_PRODUCT",away,way)
    branch=t.calc("MULTIPLY",t.calc("MULTIPLY",boundary,eligible),t.calc("SUBTRACT",1,is_tube))
    turn=t.calc("MULTIPLY",branch,
                t.smooth(t.calc("MULTIPLY",alignment,-1),0,.9))
    across=t.vec("SUBTRACT",way,t.vec("SCALE",away,alignment))
    # An axially aligned return has no authored bend plane. Ease it into the
    # port frame, keeping small edits on either side of the axis continuous.
    frame=t.rot(away)
    bias=t.calc("MULTIPLY",.26,t.smooth(t.calc("MULTIPLY",-1,alignment),.88,1))
    across=t.vec("ADD",across,t.vec("SCALE",t.rotate((0,1,0),frame),bias))
    escape=t.calc("SUBTRACT",1,t.smooth(t.vec("LENGTH",across),0,.2))
    across=t.vec("ADD",across,t.vec("SCALE",t.rotate((1,0,0),frame),t.calc("MULTIPLY",.2,escape)))
    side=t.vec("SCALE",across,t.calc("DIVIDE",1,t.calc("MAXIMUM",.12,t.vec("LENGTH",across))))
    ring=t.calc("ADD",port_radius(t,slots,r),t.calc("MULTIPLY",r,1.08))
    rec=t.store(order.outputs[0],[("wp_active","BOOLEAN",boundary),("wp_axis","FLOAT_VECTOR",axis),
        ("wp_dir","FLOAT_VECTOR",away),("wp_len","FLOAT",t.calc("DIVIDE",t.vec("DISTANCE",q,p),3)),
        ("wp_turn","FLOAT",turn),("wp_turn_side","FLOAT_VECTOR",side),
        ("wp_first","INT",base),("wp_total","INT",t.calc("MAXIMUM",1,slots)),("wp_shell","FLOAT",t.pick("FLOAT",one_tube,ring,0)),
        ("wp_key","FLOAT_VECTOR",t.xyz(vid,t.pick("INT",through,-1,t.attr("wg_edge")))),
        ("wp_kind","INT",t.attr("wg_kind")),("wp_count","INT",cnt),("wp_noise_key","INT",t.attr("wire_noise_key"))])
    rec=t.pos(rec,t.attr("wp_key","FLOAT_VECTOR"))
    weld=t.node("GeometryNodeMergeByDistance");t.set(weld,Geometry=rec,Distance=.001)
    rec=t.pos(weld.outputs[0],t.attr("wg_pos","FLOAT_VECTOR"))
    curve=t.node("GeometryNodeMeshToCurve");t.set(curve,Mesh=rec)
    # If the original first tip is extended, mesh-to-curve can reverse the
    # entire spline. Keep its original winding and the original phase origin.
    curve_of=t.node("GeometryNodeCurveOfPoint");t.put(idx,curve_of.inputs[0])
    group_id=curve_of.outputs[0]
    ends_at=t.node("GeometryNodeCurveEndpointSelection");t.set(ends_at,**{"Start Size":0,"End Size":1})
    prefix=t.attr("wire_prefix")
    last_prefix=t.acc(t.calc("MULTIPLY",ends_at.outputs[0],prefix),group_id)
    first_at=t.node("GeometryNodeCurveEndpointSelection");t.set(first_at,**{"Start Size":1,"End Size":0})
    first_prefix=t.acc(t.calc("MULTIPLY",first_at.outputs[0],prefix),group_id)
    reverse=t.node("GeometryNodeReverseCurve")
    t.set(reverse,Curve=curve.outputs[0],Selection=t.calc("GREATER_THAN",last_prefix,first_prefix))
    # Identify an authored span by its two vertex IDs. Crossings in physical
    # space therefore never pick up another cable's local settings.
    def edge_key(a,b):
        return t.xyz(t.calc("MINIMUM",a,b),t.calc("MAXIMUM",a,b))
    table=t.node("GeometryNodeMeshToPoints");table.mode="EDGES"
    t.set(table,Mesh=geo,Position=edge_key(ends.outputs["Vertex Index 1"],ends.outputs["Vertex Index 2"]))
    def neighbor(delta):
        offset=t.node("GeometryNodeOffsetPointInCurve");t.put(delta,offset.inputs["Offset"])
        query=edge_key(vid,t.at(vid,offset.outputs["Point Index"],"INT"))
        nearest=t.node("GeometryNodeSampleNearest");nearest.domain="POINT"
        t.set(nearest,Geometry=table.outputs[0],**{"Sample Position":query})
        value=t.sample(table.outputs[0],t.attr("wire_wobble","FLOAT"),nearest.outputs[0],"FLOAT")
        return offset.outputs["Is Valid Offset"],value
    has_prev,prev=neighbor(-1);has_next,nxt=neighbor(1)
    equal=t.calc("COMPARE",prev,nxt,.000001)
    joint=t.pick("FLOAT",has_prev,t.pick("FLOAT",has_next,t.pick("FLOAT",equal,nxt,0),prev),nxt)
    settings=t.store(reverse.outputs[0],[("wp_cursor","FLOAT",idx),("wp_after","FLOAT",nxt),("wp_joint","FLOAT",joint)])
    bez=t.node("GeometryNodeCurveSplineType");bez.spline_type="BEZIER";t.put(settings,bez.inputs[0])
    auto=t.node("GeometryNodeCurveSetHandles");auto.handle_type="AUTO";auto.mode={"LEFT","RIGHT"};t.put(bez.outputs[0],auto.inputs[0])
    geom=auto.outputs[0]
    # A sheath end keeps its tangent even when a new edge turns a leaf into a fork.
    active=t.calc("MAXIMUM",t.attr("wp_active","BOOLEAN"),t.eq(t.attr("wp_kind"),4))
    ep=t.node("GeometryNodeCurveEndpointSelection");sel=t.calc("MULTIPLY",active,ep.outputs[0])
    free=t.node("GeometryNodeCurveSetHandles");free.handle_type="FREE";free.mode={"LEFT","RIGHT"};t.set(free,Curve=geom,Selection=sel);geom=free.outputs[0]
    for side in ["RIGHT","LEFT"]:
        ep=t.node("GeometryNodeCurveEndpointSelection");ep.inputs["Start Size"].default_value=int(side=="RIGHT");ep.inputs["End Size"].default_value=int(side=="LEFT")
        at=t.node("GeometryNodeSetCurveHandlePositions");at.mode=side
        handle=t.vec("ADD",p,t.vec("SCALE",t.attr("wp_dir","FLOAT_VECTOR"),t.attr("wp_len","FLOAT")))
        t.set(at,Curve=geom,Selection=t.calc("MULTIPLY",active,ep.outputs[0]),Position=handle);geom=at.outputs[0]
    origin=t.calc("MULTIPLY",t.attr("wire_run_start"),t.node("GeometryNodeSplineParameter").outputs["Length"])
    phase=t.calc("MULTIPLY",first_prefix,t.acc(origin,group_id,"FLOAT"))
    geom=t.store(round_returns(t,geom),[("wp_phase","FLOAT",phase)])
    geom=t.store(geom,[("wp_section","INT",idx)],"CURVE")
    t.g["wire_main_edge_version"]=2
    end=next(n for n in t.g.nodes if n.type=="GROUP_OUTPUT")
    t.put(geom,end.inputs[0]);t.put(t.store(settings,[("wp_section","INT",idx)],"CURVE"),end.inputs["区間設定"])
    return t.g


def edit_fields(outer):
    """Use authored spans for local wobble and persistent procedural seeds."""
    if outer.get("wire_edit_fields",0)>=2:return
    t=GN(outer);guide=t.label("辺から区間と分岐断面を取る")
    section=t.attr("wp_section")
    # Only the random seed used a scaled section index. Marker lookup still
    # needs the unique current spline index for its own geometry.
    for node in list(outer.nodes):
        if node.type!="MATH" or node.operation!="MULTIPLY":continue
        x,y=node.inputs[:2]
        if not (x.is_linked and not y.is_linked and y.default_value==13):continue
        source=x.links[0].from_node
        if source.bl_idname!="GeometryNodeInputNamedAttribute" or source.inputs["Name"].default_value!="wp_section":continue
        key=t.attr("wp_noise_key")
        t.put(t.pick("INT",t.calc("GREATER_THAN",key,0),t.calc("SUBTRACT",key,1),section),x)
    cursor=t.attr("wp_cursor","FLOAT");lo=t.calc("FLOOR",cursor);hi=t.calc("CEIL",cursor)
    frac=t.calc("FRACT",cursor);table=guide.outputs["区間設定"]
    def read(name,i):return t.sample(table,t.attr(name,"FLOAT"),i,"FLOAT")
    middle=read("wp_after",lo)
    # Interpolate only within this edge. An untouched neighbor stays at zero.
    def blend(a,b,w):return t.calc("MULTIPLY_ADD",t.calc("SUBTRACT",b,a),w,a)
    delta=blend(read("wp_joint",lo),middle,t.smooth(frac,0,.2))
    delta=blend(delta,read("wp_joint",hi),t.smooth(frac,.8,1))
    coarse="大きな揺らぎ (m)"
    t.put(t.calc("MAXIMUM",0,t.calc("ADD",t.entry.outputs[coarse],delta)),t.label("共通の中心線").inputs[coarse])
    # Only the repeating features use the old start as their origin. Distance
    # to an endpoint or a manually placed part stays in actual arc length.
    def input_of(node,socket):
        return node.inputs[socket].links[0].from_socket
    phase=t.attr("wp_phase","FLOAT")
    arc=input_of(t.label("guide_arc"),"Value")
    station=input_of(t.label("tie_distance"),"Value")
    step=input_of(station.node,1)
    bias=t.calc("FLOORED_MODULO",phase,step)
    local_arc=t.calc("SUBTRACT",arc,bias)
    rotations=t.calc("SUBTRACT",arc,phase)
    for link in list(arc.links):
        op=link.to_node
        if op.type!="MATH":continue
        if op.operation=="MULTIPLY" and not op.inputs[1].is_linked:
            t.put(rotations,link.to_socket)
        elif op.operation=="DIVIDE" and input_of(op,1)==step:
            t.put(local_arc,link.to_socket)
        elif op.operation=="SUBTRACT" and op.inputs[1].is_linked:
            other=input_of(op,1).node
            if other.type=="MATH" and other.operation=="MULTIPLY" and other.inputs[0].is_linked and input_of(other,0)==step:
                t.put(local_arc,link.to_socket)
    total=t.label("guide_length").inputs["Value"].links[0].from_socket
    for link in list(total.links):
        n=link.to_node
        if n.type=="MATH" and n.operation=="SUBTRACT" and n.inputs[1].is_linked:
            if any(l.to_node.type=="MATH" and l.to_node.operation=="DIVIDE" and input_of(l.to_node,1)==step for l in n.outputs[0].links):
                t.put(t.calc("SUBTRACT",total,bias),link.to_socket)
    t.put(t.calc("ADD",station,bias),t.label("tie_distance").inputs["Value"])
    outer["wire_edit_fields"]=2

def strap_template():
    mesh=bpy.data.meshes.new("バンドの展開寸法")
    rings=[];faces=[];param=[];angle=[]
    def section(radial,tangent,progress,wide=1,thick=1):
        indexes=[]
        for depth,z in [(0,-.5),(thick,-.5),(thick,.5),(0,.5)]:
            indexes.append(len(param));param.append((depth,z*wide,progress));angle.append((*radial,tangent))
        return indexes
    def bridge(a,b):
        for i in range(4):faces.append((a[i],a[(i+1)%4],b[(i+1)%4],b[i]))
    for i in range(64):
        a=2*math.pi*i/64;rings.append(section((math.cos(a),math.sin(a)),0,0))
    for i in range(64):bridge(rings[i],rings[(i+1)%64])
    tail=section((1,0),0,1)
    bridge(rings[0],tail);faces.append(tuple(tail))
    # Radial and tangential dimensions of the buckle stay tied to strap thickness.
    head=[]
    for side in [-1,1]:
        head.append(section((1,0),side*1.8,0,1.3,2.6))
    bridge(*head);faces.extend([tuple(reversed(head[0])),tuple(head[1])])
    mesh.from_pydata([(v[0],v[1],z[1]) for v,z in zip(angle,param)],[],faces);mesh.update()
    for name,values in [("strap_profile",param),("strap_angle",angle)]:
        attr=mesh.attributes.new(name,"FLOAT_VECTOR","POINT")
        for p,v in zip(attr.data,values):p.vector=v
    o=bpy.data.objects.new("結束バンド・寸法原型",mesh);o.use_fake_user=True
    return o


def draw_bands(t,points,frame,inside,width,thick,length,prototype):
    coord=t.node("GeometryNodeInputPosition").outputs[0]
    points=t.store(points,[("strap_origin","FLOAT_VECTOR",coord),("strap_frame","QUATERNION",frame),("strap_inside","FLOAT",inside)])
    info=t.node("GeometryNodeObjectInfo");t.put(prototype,info.inputs["Object"])
    inst=t.node("GeometryNodeInstanceOnPoints");t.set(inst,Points=points,Instance=info.outputs["Geometry"])
    realize=t.node("GeometryNodeRealizeInstances");t.put(inst.outputs[0],realize.inputs[0])
    wall,z,tail=t.axes(t.attr("strap_profile","FLOAT_VECTOR"))
    x,y,head=t.axes(t.attr("strap_angle","FLOAT_VECTOR"))
    rad=t.attr("strap_inside","FLOAT");radius=t.calc("MULTIPLY_ADD",wall,thick,rad)
    rest=t.calc("MAXIMUM",0,t.calc("SUBTRACT",length,t.calc("MULTIPLY",2*math.pi,t.calc("MULTIPLY_ADD",thick,.5,rad))))
    tangent=t.calc("MULTIPLY_ADD",tail,rest,t.calc("MULTIPLY",head,thick))
    local=t.xyz(t.calc("MULTIPLY",x,radius),t.calc("MULTIPLY_ADD",y,radius,tangent),t.calc("MULTIPLY",z,width))
    return t.pos(realize.outputs[0],t.vec("ADD",t.attr("strap_origin","FLOAT_VECTOR"),t.rotate(local,t.attr("strap_frame","QUATERNION"))))


def material(t,geo,name,color):
    mat=bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.diffuse_color=(*color,1)
    mat.node_tree.nodes.get("Principled BSDF").inputs["Base Color"].default_value=(*color,1)
    n=t.node("GeometryNodeSetMaterial");t.set(n,Geometry=geo,Material=mat);return n.outputs[0]


def build():
    g=bpy.data.node_groups[OUTER];t=GN(g);inp=t.entry.outputs
    if BAND_WIDTH in inp:raise ValueError("更新済みです")
    old=next(n for n in g.nodes if n.type=="GROUP" and n.label.startswith("0 単線")).node_tree
    # Keep the existing length setting as the width it previously controlled.
    next(s for s in g.interface.items_tree if s.name==BAND_LENGTH).name=BAND_WIDTH
    L=t.socket(BAND_LENGTH,.16,"巻き付ける帯の全長。周長を超えた部分が先端に出る")
    spread=t.socket("端で開く幅 (m)",0.0,"束の自由端で両端の線の中心を離す距離。0で束を保つ")
    T=t.socket(BAND_THICK,.002,"帯の肉厚")
    pitch=t.socket(PITCH,.16,"撚り線が一周する距離")
    cover=t.socket("接続カバー",None,"part=3 の部品原型","NodeSocketObject")
    width=inp[BAND_WIDTH];r=inp["線の半径 (m)"];geo=inp["Geometry"];idx=t.node("GeometryNodeInputIndex").outputs[0]
    p=t.node("GeometryNodeInputPosition").outputs[0]
    guide=t.node("GeometryNodeGroup","辺から区間と分岐断面を取る");guide.node_tree=guides();t.put(geo,guide.inputs[0]);t.put(r,guide.inputs[1])
    curve=guide.outputs[0]
    # One intermediate evaluated center per guide, with the original coarse noise and guides.
    call=t.node("GeometryNodeGroup","共通の中心線");call.node_tree=old
    t.put(curve,call.inputs["Geometry"])
    for name in ["大きな揺らぎ (m)","揺らぎの種","接続面の候補","面を探す距離 (m)"]:t.put(inp[name],call.inputs[name])
    t.put(True,call.inputs["ハンドルを引き継ぐ"]);t.put(0,call.inputs["細かな揺らぎ (m)"])
    center=call.outputs["部品の経路"]
    def packed(n):return port_radius(t,n,r)
    def add(a,b):return t.calc("ADD",a,b)
    def mul(a,b):return t.calc("MULTIPLY",a,b)
    def sub(a,b):return t.calc("SUBTRACT",a,b)
    def mx(a,b):return t.calc("MAXIMUM",a,b)
    def mn(a,b):return t.calc("MINIMUM",a,b)
    def join(*geos):
        n=t.node("GeometryNodeJoinGeometry")
        for src in geos:t.put(src,n.inputs[0])
        return n.outputs[0]
    def mesh(c,rad=None,sides=8):
        n=t.node("GeometryNodeCurveToMesh");t.put(c,n.inputs[0])
        if rad is not None:
            profile=t.node("GeometryNodeCurvePrimitiveCircle");t.set(profile,Resolution=sides,Radius=1)
            t.put(profile.outputs[0],n.inputs["Profile Curve"]);t.put(rad,n.inputs["Scale"]);t.put(True,n.inputs["Fill Caps"])
        return n.outputs[0]
    spline=t.node("GeometryNodeSplineLength")
    param=t.node("GeometryNodeSplineParameter")
    arc=param.outputs["Length"];total=spline.outputs["Length"];kind=t.attr("wp_kind");cnt=t.attr("wp_count")
    # Read the authored endpoint attributes, before resampling interpolates the interior.
    off=param.outputs["Index"]
    start=sub(idx,off);last=add(start,sub(spline.outputs["Point Count"],1))
    at_ends=[]
    for nm,i in [("start",start),("end",last)]:
        for field,typ in [("wp_active","BOOLEAN"),("wp_axis","FLOAT_VECTOR"),("wp_first","INT"),("wp_total","INT")]:
            at_ends.append((nm+field,typ,t.at(t.attr(field,typ),i,typ)))
    srad=mx(t.at(t.attr("wp_shell","FLOAT"),start,"FLOAT"),t.at(t.attr("wp_shell","FLOAT"),last,"FLOAT"))
    center=t.store(center,at_ends+[("section_radius","FLOAT",mx(inp["被覆の半径 (m)"],srad)),("guide_arc","FLOAT",arc),("guide_length","FLOAT",total)])
    tube=t.sel(center,t.eq(kind,4),"CURVE")
    tube_mesh=material(t,mesh(tube,t.attr("section_radius","FLOAT"),inp["被覆の角数"]),"配線・保護チューブ",(.085,.095,.105))
    points=t.node("GeometryNodeCurveToPoints");points.mode="EVALUATED";t.put(center,points.inputs[0]);lookup=points.outputs["Points"]
    def nearest(cloud,query):
        n=t.node("GeometryNodeSampleNearest");n.domain="POINT";t.set(n,Geometry=cloud,**{"Sample Position":query});return n.outputs[0]
    j=nearest(lookup,p);part=t.attr("part")
    markers=t.sel(geo,mul(t.calc("GREATER_THAN",part,0),t.eq(t.node("GeometryNodeInputMeshVertexNeighbors").outputs[0],0)),"POINT")
    pointify=t.node("GeometryNodeMeshToPoints");pointify.mode="VERTICES";t.put(markers,pointify.inputs[0]);markers=pointify.outputs[0]
    fields=[("mark_pos","FLOAT_VECTOR",t.sample(lookup,p,j)),("mark_section","INT",t.sample(lookup,t.attr("wp_section"),j,"INT")),
            ("mark_arc","FLOAT",t.sample(lookup,t.attr("guide_arc","FLOAT"),j,"FLOAT")),("mark_count","INT",t.sample(lookup,cnt,j,"INT")),
            ("mark_frame","QUATERNION",t.sample(lookup,t.rot(points.outputs["Tangent"]),j,"QUATERNION"))]
    size=t.node("GeometryNodeAttributeDomainSize");size.component="POINTCLOUD";t.put(lookup,size.inputs[0])
    markers=t.sel(t.store(markers,fields),size.outputs["Point Count"],"POINT")
    marks=t.pos(markers,t.attr("mark_pos","FLOAT_VECTOR"));ties=t.sel(marks,t.eq(part,1),"POINT")
    # Match the nearest hand tie on the same guide section using local arc coordinates.
    # Arc lengths occupy disjoint ranges separated by more than the total guide length.
    all_len=t.node("GeometryNodeCurveLength");t.put(center,all_len.inputs[0]);stride=add(all_len.outputs[0],1)
    marker_arc=t.attr("mark_arc","FLOAT");section=t.attr("wp_section")
    tag=t.xyz(marker_arc,mul(t.attr("mark_section"),stride))
    table=t.pos(ties,tag)
    query=t.xyz(arc,mul(section,stride));k=nearest(table,query)
    size=t.node("GeometryNodeAttributeDomainSize");size.component="POINTCLOUD";t.put(table,size.inputs[0])
    match=mul(t.calc("GREATER_THAN",size.outputs[0],.5),t.eq(t.sample(table,t.attr("mark_section"),k,"INT"),section))
    hand=t.pick("FLOAT",match,t.calc("ABSOLUTE",sub(arc,t.sample(table,marker_arc,k,"FLOAT"))),1e5)
    half=mul(width,.5);step=mx(inp["結束間隔 (m)"],add(width,.0125))
    enabled=mul(mx(t.eq(kind,1),t.eq(kind,3)),t.calc("GREATER_THAN",inp["結束間隔 (m)"],0))
    num=t.calc("FLOOR",t.calc("DIVIDE",sub(total,half),step))
    site=mul(step,mn(mx(1,t.calc("ROUND",t.calc("DIVIDE",arc,step))),num))
    gap=mn(hand,t.pick("FLOAT",mul(enabled,t.calc("GREATER_THAN",num,.5)),t.calc("ABSOLUTE",sub(arc,site)),1e5))
    fade=t.smooth(gap,add(half,.0125),add(half,.052))
    # Sample exact band positions per spline on the undisturbed centerline.
    rg=t.node("GeometryNodeResampleCurve");rg.inputs["Mode"].default_value="Count"
    temp=t.store(center,[("tie_count","INT",t.pick("INT",enabled,num,0))],"CURVE")
    t.put(temp,rg.inputs[0]);t.put(mx(2,t.attr("tie_count")),rg.inputs["Count"])
    curve_id=t.node("GeometryNodeCurveOfPoint");t.put(idx,curve_id.inputs[0])
    rounded=t.store(rg.outputs[0],[("tie_curve","INT",curve_id.outputs[0]),("tie_distance","FLOAT",mul(add(off,1),step)),("tie_valid","BOOLEAN",t.calc("LESS_THAN",off,t.attr("tie_count")))])
    sites=t.node("GeometryNodeCurveToPoints");sites.mode="EVALUATED";t.put(rounded,sites.inputs[0]);sites=t.sel(sites.outputs[0],t.attr("tie_valid","BOOLEAN"),"POINT")
    sample=t.node("GeometryNodeSampleCurve");sample.mode="LENGTH";t.put(center,sample.inputs[0]);t.put(t.attr("tie_curve"),sample.inputs["Curve Index"]);t.put(t.attr("tie_distance","FLOAT"),sample.inputs["Length"])
    sites=t.store(sites,[("tie_frame","QUATERNION",t.rot(sample.outputs["Tangent"])),("tie_origin","FLOAT_VECTOR",sample.outputs["Position"]),("tie_n","INT",cnt)])
    sites=t.pos(sites,t.attr("tie_origin","FLOAT_VECTOR"))
    ties=t.store(ties,[("tie_frame","QUATERNION",t.attr("mark_frame","QUATERNION")),("tie_n","INT",t.attr("mark_count"))])
    nearest_manual=nearest(table,t.xyz(t.attr("tie_distance","FLOAT"),mul(section,stride)))
    same_section=mul(t.calc("GREATER_THAN",size.outputs[0],.5),t.eq(t.sample(table,t.attr("mark_section"),nearest_manual,"INT"),section))
    overlap=mul(same_section,t.calc("LESS_THAN",t.calc("ABSOLUTE",sub(t.attr("tie_distance","FLOAT"),t.sample(table,marker_arc,nearest_manual,"FLOAT"))),add(width,.006)))
    sites=t.sel(sites,sub(1,overlap),"POINT")
    both=join(sites,ties)
    inside=add(add(packed(t.attr("tie_n")),r),mx(.0005,mul(width,.08)))
    straps=material(t,draw_bands(t,both,t.attr("tie_frame","QUATERNION"),inside,width,T,L,strap_template()),"配線・バンド",(.19,.16,.125))
    custom=t.node("GeometryNodeObjectInfo");t.put(inp["結束具"],custom.inputs["Object"])
    custom_size=t.node("GeometryNodeAttributeDomainSize");t.put(custom.outputs["Geometry"],custom_size.inputs[0])
    custom_instances=t.node("GeometryNodeInstanceOnPoints")
    t.set(custom_instances,Points=both,Instance=custom.outputs["Geometry"],Rotation=t.attr("tie_frame","QUATERNION"),Scale=custom.outputs["Scale"])
    custom_mesh=t.node("GeometryNodeRealizeInstances");t.put(custom_instances.outputs[0],custom_mesh.inputs[0])
    straps=t.pick("GEOMETRY",custom_size.outputs["Point Count"],custom_mesh.outputs[0],straps)
    def partmesh(value,prototype):
        wanted=t.sel(marks,t.eq(part,value),"POINT")
        info=t.node("GeometryNodeObjectInfo");t.put(prototype,info.inputs["Object"])
        inst=t.node("GeometryNodeInstanceOnPoints");t.set(inst,Points=wanted,Instance=info.outputs["Geometry"],Rotation=t.attr("mark_frame","QUATERNION"))
        real=t.node("GeometryNodeRealizeInstances");t.put(inst.outputs[0],real.inputs[0]);return real.outputs[0]
    components=join(tube_mesh,straps,partmesh(2,inp["マーカーの部品"]),partmesh(3,cover))
    wires=t.sel(center,t.calc("SUBTRACT",1,t.eq(kind,4)),"CURVE")
    # Select a conductor count per section, then keep its lane through each end.
    dup=t.node("GeometryNodeDuplicateElements");dup.domain="SPLINE";t.set(dup,Geometry=wires,Amount=cnt)
    lane=dup.outputs["Duplicate Index"];pi=2*math.pi
    normal=t.node("GeometryNodeInputNormal").outputs[0];tangent=t.node("GeometryNodeInputTangent").outputs[0];binormal=t.vec("CROSS_PRODUCT",tangent,normal)
    def polar(n,slot,phase):
        angle=add(t.calc("DIVIDE",mul(pi,slot),mx(n,1)),phase);rho=packed(n)
        return mul(rho,t.calc("COSINE",angle)),mul(rho,t.calc("SINE",angle))
    turn=t.pick("FLOAT",t.eq(kind,5),t.calc("DIVIDE",mul(arc,pi),mx(pitch,.025)),mul(arc,1.7))
    x,y=polar(cnt,lane,turn)
    offset=t.vec("ADD",t.vec("SCALE",normal,x),t.vec("SCALE",binormal,y))
    def noise(freq,seed):
        n=t.node("ShaderNodeTexNoise");n.noise_dimensions="4D";t.set(n,Vector=p,W=seed,Scale=freq,Detail=0)
        return [sub(mul(v,2),1) for v in t.axes(n.outputs["Color"])[:2]]
    seed=add(inp["揺らぎの種"],mul(add(lane,mul(section,13)),17.3))
    nx,ny=noise(2.8,seed);fx,fy=noise(11,add(seed,91))
    amp=t.pick("FLOAT",t.eq(kind,3),mul(r,8),t.pick("FLOAT",t.eq(kind,1),mul(r,1.4),0))
    fine=inp["細かな揺らぎ (m)"];f=mul(fade,t.smooth(mn(arc,sub(total,arc)),0,.08))
    offset=t.vec("ADD",offset,t.vec("SCALE",t.vec("ADD",t.vec("SCALE",normal,add(mul(amp,nx),mul(fine,fx))),t.vec("SCALE",binormal,add(mul(amp,ny),mul(fine,fy)))),f))
    for side,distance in [("start",arc),("end",sub(total,arc))]:
        anchor_n=t.attr(side+"wp_total")
        ax,ay=polar(anchor_n,add(t.attr(side+"wp_first"),lane),0)
        goal=t.rotate(t.xyz(ax,ay),t.rot(t.attr(side+"wp_axis","FLOAT_VECTOR")))
        weight=mul(t.attr(side+"wp_active","BOOLEAN"),sub(1,t.smooth(distance,0,mn(.09,mul(total,.44)))))
        offset=t.mix(offset,goal,weight)
        open_end=mul(sub(1,t.attr(side+"wp_active","BOOLEAN")),mul(t.calc("GREATER_THAN",cnt,1.5),t.calc("GREATER_THAN",spread,0)))
        fan=t.vec("SCALE",normal,mul(sub(t.calc("DIVIDE",lane,mx(1,sub(cnt,1))),.5),mx(spread,mul(mul(r,2.06),sub(cnt,1)))))
        offset=t.mix(offset,fan,mul(open_end,sub(1,t.smooth(distance,0,mn(.18,mul(total,.45))))))
    pos=t.node("GeometryNodeSetPosition");t.set(pos,Geometry=dup.outputs[0],Offset=offset)
    finished=pos.outputs[0]
    visible=join(material(t,mesh(finished,r,8),"配線・電線",(.025,.031,.038)),components)
    out=t.pick("GEOMETRY",inp["部品だけ出力"],components,t.pick("GEOMETRY",inp["辺だけ出力"],mesh(finished),visible))
    end=next(n for n in g.nodes if n.type=="GROUP_OUTPUT");t.put(out,end.inputs[0])
    # Retire the inactive study graph from this copy.
    live={end};queue=[end]
    while queue:
        for sock in queue.pop().inputs:
            for link in sock.links:
                if link.from_node not in live:live.add(link.from_node);queue.append(link.from_node)
    for node in list(g.nodes):
        if node not in live:g.nodes.remove(node)
    for obj in bpy.data.objects:
        for m in obj.modifiers:
            if getattr(m,"node_group",None)==g:
                for socket in [L,T,pitch]:
                    item=next(i for i in g.interface.items_tree if i.identifier==socket.identifier)
                    m.properties.inputs[item.identifier]["value"]=item.default_value
                clip=next(i for i in g.interface.items_tree if i.name=="結束具")
                slot=m.properties.inputs[clip.identifier]
                if slot["value"]==bpy.data.objects.get("結束具［置き換え可］"):slot["value"]=None
                obj.update_tag()
    edit_fields(g)
    return g

def sample_layout(g):
    import bpy
    root=bpy.data.objects["transformer_m_01_ROOT"]
    old=next(o for o in bpy.data.objects if o.name.startswith("確認用 単線"))
    obj=old.copy();obj.name="配線編集例　被覆・2本＋1本・折り返し"
    old.users_collection[0].objects.link(obj)
    coords=[(-1.12,0,.13),(-.86,.045,.18),(-.60,0,.03),(-.38,-.025,-.065),(-.13,.02,-.05),
            (.16,.035,.08),(.49,.08,.06),(.81,.10,.18),(1.00,.16,.30),(.63,-.21,-.05),
            (.015,-.12,-.255),(-.29,-.08,-.33),(-.49,-.11,-.35),
            (-.88,.055,.20),(-.42,-.07,-.35),(.87,.14,.26)]
    edges=[(0,1),(1,2),(2,3),(3,4),(4,5),(5,6),(6,7),(7,8),(7,9),(4,10),(10,11),(11,12)]
    mesh=bpy.data.meshes.new("辺を押し出して編集");mesh.from_pydata(coords,edges,[]);mesh.update();obj.data=mesh
    for name,vs in [(KIND,[3,3,4,4,5,5,1,0,0,0,0,0]),(COUNT,[3,3,0,0,2,2,2,0,0,0,0,0])]:
        a=mesh.attributes.new(name,"INT","EDGE")
        for v,num in zip(a.data,vs):v.value=num
    a=mesh.attributes.new("part","INT","POINT")
    for i,n in [(13,1),(14,2),(15,3)]:a.data[i].value=n
    def sleeve(name,profile,mat_color):
        seg=20;vertices=[(r*math.cos(i*2*math.pi/seg),r*math.sin(i*2*math.pi/seg),z) for r,z in profile for i in range(seg)]
        faces=[(j*seg+i,j*seg+(i+1)%seg,((j+1)%len(profile))*seg+(i+1)%seg,((j+1)%len(profile))*seg+i) for j in range(len(profile)) for i in range(seg)]
        mesh=bpy.data.meshes.new(name);mesh.from_pydata(vertices,[],faces);mesh.update()
        ob=bpy.data.objects.new(name,mesh);ob.use_fake_user=True
        mat=bpy.data.materials.new(name);mat.diffuse_color=(*mat_color,1);mesh.materials.append(mat)
        return ob
    proto=sleeve("スリーブ原型",[(.013,-.033),(.014,-.028),(.014,.028),(.013,.033),(.0095,.033),(.0095,-.033)],(.45,.42,.37))
    cover=sleeve("接続カバー原型",[(.014,-.041),(.021,-.025),(.022,.024),(.014,.041),(.0095,.041),(.0095,-.041)],(.12,.105,.09))
    inputs={"結束間隔 (m)":.19,BAND_WIDTH:.012,BAND_THICK:.002,BAND_LENGTH:.16,PITCH:.20,
            "マーカーの部品":proto,"接続カバー":cover,"大きな揺らぎ (m)":.004,"細かな揺らぎ (m)":.005}
    for k,v in inputs.items():
        s=next(s for s in g.interface.items_tree if s.name==k)
        obj.modifiers[0].properties.inputs[s.identifier]["value"]=v
    obj.update_tag()
    old.hide_set(True);obj.hide_set(False);old.select_set(False);obj.select_set(True)
    bpy.context.view_layer.objects.active=obj
    from mathutils import Matrix
    eye=Vector((.14,-1,.55)).normalized();right=Vector((1,.14,0)).normalized();up=eye.cross(right).normalized()
    for area in bpy.context.screen.areas:
        if area.type=="VIEW_3D":
            s=area.spaces.active;s.region_3d.view_rotation=Matrix((right,up,eye)).transposed().to_quaternion()
            s.region_3d.view_location=obj.matrix_world@Vector((-.04,0,-.025));s.region_3d.view_distance=2.85
            s.region_3d.view_perspective="ORTHO";s.shading.color_type="MATERIAL";s.overlay.show_extras=False
    return obj

def mounted_layout(sample):
    """Place the edited route on authored hardware; use the original reference fittings as contacts."""
    from mathutils.bvhtree import BVHTree
    scene=bpy.data.scenes.new("機材上　M01の配線")
    primary=bpy.context.scene
    fittings=bpy.data.collections["Fittings"]
    wiring=bpy.data.collections["配線案"]
    scene.collection.children.link(fittings);scene.collection.children.link(wiring)
    obj=sample.copy();obj.data=sample.data.copy();obj.name="M01 下側の被覆から碍子とタンクへ"
    wiring.objects.link(obj)
    coords=[(-.12,-.23,-.03),(-.13,-.31,-.22),(.07,-.34,-.37),(.34,-.36,-.31),(.70,-.29,-.14),
            (.85,-.30,-.09),(1.03,-.28,.005),(1.19,-.29,.13),(1.16,-.16,.24),(1.44,-.22,.13),
            (.67,-.39,-.26),(.46,-.40,-.20),(.32,-.30,.08),
            (-.10,-.31,-.23),(.40,-.39,-.17),(1.16,-.19,.22)]
    for v,p in zip(obj.data.vertices,coords):v.co=p
    # End the leads on the actual surfaces nearest the reference contact on the fittings.
    inv=obj.parent.matrix_world.inverted()
    surfaces=[]
    for source in fittings.all_objects:
        if source.type!="MESH":continue
        xf=inv@source.matrix_world
        surfaces.append(BVHTree.FromPolygons([xf@v.co for v in source.data.vertices],
                          [p.vertices[:] for p in source.data.polygons]))
    for index in (0,8,9,12):
        v=obj.data.vertices[index]
        hits=[tree.find_nearest(v.co) for tree in surfaces]
        hit=min((h for h in hits if h[0] is not None),key=lambda h:h[3]);v.co=hit[0]-hit[1]*.003
    obj.data.update()
    for ref in settings(obj):
        if ref.name=="結束具":continue
        if ref.name in ("線の半径 (m)","被覆の半径 (m)","バンドの幅 (m)","バンドの厚み (m)","バンドの長さ (m)"):
            props=obj.modifiers[0].properties.inputs[ref.identifier]
            props["value"]*=.68
    obj.update_tag()
    bpy.context.window.scene=scene
    scene.view_layers[0].objects.active=obj;obj.select_set(True)
    for ob in fittings.all_objects:ob.hide_set(False)
    for ob in wiring.all_objects:ob.hide_set(False)
    bpy.context.window.scene=primary
    obj.hide_set(True)


def settings(obj):
    return [s for s in obj.modifiers[0].node_group.interface.items_tree if getattr(s,"in_out","")=="INPUT"]


def arrange(group):
    layers={}
    walking=set()
    def column(n):
        if n in layers:
            return layers[n]
        # A node group can link back on itself; a node seen on the way down
        # counts as the start of the chain instead of recursing again.
        if n in walking:
            return 0
        walking.add(n)
        layers[n]=max((column(l.from_node)+1 for s in n.inputs for l in s.links),default=0)
        walking.discard(n)
        return layers[n]
    rows={}
    for n in group.nodes:
        depth=column(n)
        n.location=(depth*225,-rows.get(depth,0));rows[depth]=rows.get(depth,0)+175+min(12,len(n.inputs))*20


EDITOR_SOURCE="import bpy\nimport bmesh\n\nclass WireSection(bpy.types.Operator):\n    bl_idname = \"mesh.wiring_section\"\n    bl_label = \"配線区間を設定\"\n    bl_options = {\"REGISTER\", \"UNDO\"}\n    kind: bpy.props.EnumProperty(name=\"区間\", items=[\n        (\"0\",\"単線\",\"\"),(\"1\",\"密集束\",\"\"),(\"2\",\"細線\",\"\"),(\"3\",\"ばらけた束\",\"\"),(\"4\",\"被覆\",\"\"),(\"5\",\"撚り線\",\"\"),(\"6\",\"結線\",\"\")])\n    count: bpy.props.IntProperty(name=\"本数\", default=3, min=1, max=12)\n    @classmethod\n    def poll(cls,ctx): return ctx.mode==\"EDIT_MESH\"\n    def invoke(self,ctx,event): return ctx.window_manager.invoke_props_dialog(self)\n    def execute(self,ctx):\n        mesh=ctx.edit_object.data\n        bm=bmesh.from_edit_mesh(mesh)\n        edges=[e for e in bm.edges if e.select]\n        if not edges:\n            self.report({\"WARNING\"},\"先に辺を選択してください\");return {\"CANCELLED\"}\n        layers=bm.edges.layers.int\n        kind=layers.get(\"wire_kind\") or layers.new(\"wire_kind\")\n        count=layers.get(\"wire_count\") or layers.new(\"wire_count\")\n        for e in edges:\n            e[kind]=int(self.kind);e[count]=self.count if self.kind in {\"1\",\"3\",\"5\",\"6\"} else 0\n        bmesh.update_edit_mesh(mesh);return {\"FINISHED\"}\n\nclass WirePart(bpy.types.Operator):\n    bl_idname = \"mesh.wiring_part\"\n    bl_label = \"配線部品をカーソルに置く\"\n    bl_options = {\"REGISTER\",\"UNDO\"}\n    part: bpy.props.EnumProperty(name=\"部品\",items=[(\"1\",\"結束バンド\",\"\"),(\"2\",\"スリーブ\",\"\"),(\"3\",\"接続カバー\",\"\")])\n    @classmethod\n    def poll(cls,ctx): return ctx.mode==\"EDIT_MESH\"\n    def invoke(self,ctx,event): return ctx.window_manager.invoke_props_dialog(self)\n    def execute(self,ctx):\n        obj=ctx.edit_object;bm=bmesh.from_edit_mesh(obj.data)\n        marks=bm.verts.layers.int.get(\"part\") or bm.verts.layers.int.new(\"part\")\n        for e in bm.edges:e.select=False\n        for v in bm.verts:v.select=False\n        v=bm.verts.new(obj.matrix_world.inverted()@ctx.scene.cursor.location)\n        v[marks]=int(self.part);v.select=True;bm.select_history.add(v)\n        bmesh.update_edit_mesh(obj.data);return {\"FINISHED\"}\n\nfor cls in (WireSection,WirePart):\n    old=getattr(bpy.types,cls.__name__,None)\n    if old: bpy.utils.unregister_class(old)\n    bpy.utils.register_class(cls)\n"


SPLICE=6
STRAIGHT="結線はまっすぐ"


def splice():
    """Give 結線 the shape of a loose bundle that cannot bend.

    A splice sleeve is rigid, so the strands running through it are straight.
    Kind 6 answers yes wherever the graph asks for kind 3; the difference is
    that the wobble offsets are scaled to zero on its points. Each group is
    patched on its own because a refresh rebuilds only the guide.
    """
    def marked(g):return any(n.label==STRAIGHT for n in g.nodes)

    def keep_at(g,near,drop):
        read=g.nodes.new("GeometryNodeInputNamedAttribute");read.data_type="INT"
        read.inputs["Name"].default_value="wp_kind"
        same=g.nodes.new("ShaderNodeMath");same.operation="COMPARE"
        same.inputs[1].default_value=float(SPLICE);same.inputs[2].default_value=.1
        keep=g.nodes.new("ShaderNodeMath");keep.operation="SUBTRACT";keep.inputs[0].default_value=1.
        g.links.new(read.outputs["Attribute"],same.inputs[0]);g.links.new(same.outputs[0],keep.inputs[1])
        for i,n in enumerate((read,same,keep)):
            n.label=STRAIGHT;n.location=(near.location.x-540+i*180,near.location.y-drop)
        return keep.outputs[0]

    def gate(g,source,targets,near,drop):
        node=g.nodes.new("ShaderNodeVectorMath");node.operation="SCALE";node.label=STRAIGHT
        node.location=(near.location.x+180,near.location.y-drop)
        for socket in targets:g.links.new(node.outputs["Vector"],socket)
        g.links.new(source,node.inputs[0]);g.links.new(keep_at(g,near,drop+180),node.inputs["Scale"])

    def widen(g):
        reads={n.name for n in g.nodes if n.bl_idname=="GeometryNodeInputNamedAttribute"
               and not n.inputs["Name"].links
               and n.inputs["Name"].default_value in {"wire_kind","wg_kind","wp_kind"}}
        for test in [n for n in g.nodes if n.bl_idname=="ShaderNodeMath" and n.operation=="COMPARE"
                     and n.inputs[0].links and n.inputs[0].links[0].from_node.name in reads
                     and abs(n.inputs[1].default_value-3)<.01]:
            read=test.inputs[0].links[0].from_node
            also=g.nodes.new("ShaderNodeMath");also.operation="COMPARE";also.label=STRAIGHT
            also.location=(test.location.x,test.location.y-160)
            g.links.new(read.outputs["Attribute"],also.inputs[0])
            also.inputs[1].default_value=float(SPLICE);also.inputs[2].default_value=.1
            either=g.nodes.new("ShaderNodeMath");either.operation="MAXIMUM";either.label=STRAIGHT
            either.location=(test.location.x+170,test.location.y-80)
            for socket in [l.to_socket for l in test.outputs[0].links]:
                g.links.new(either.outputs[0],socket)
            g.links.new(test.outputs[0],either.inputs[0]);g.links.new(also.outputs[0],either.inputs[1])

    def meeting(g,starts):
        """The first node every one of these chains flows into."""
        reach=[]
        for start in starts:
            depth,frontier={},[(start,0)]
            while frontier:
                node,d=frontier.pop(0)
                if node.name in depth:continue
                depth[node.name]=d
                for out in node.outputs:
                    for link in out.links:frontier.append((link.to_node,d+1))
            reach.append(depth)
        shared=set.intersection(*[set(d) for d in reach])
        return g.nodes[min(shared,key=lambda name:max(d[name] for d in reach))]

    guide=bpy.data.node_groups["柱上の短い配線（辺ガイド）"]
    section=bpy.data.node_groups["配線ガイドの区間"]
    outer=bpy.data.node_groups[OUTER]
    if not marked(section):widen(section)
    if not marked(outer):
        widen(outer)
        fine="細かな揺らぎ (m)"
        entry=next(n for n in outer.nodes if n.type=="GROUP_INPUT"
                   and any(s.name==fine and s.links for s in n.outputs))
        starts=[l.to_node for s in entry.outputs if s.name==fine for l in s.links]
        join=meeting(outer,starts)
        gate(outer,join.outputs["Vector"],[l.to_socket for l in join.outputs["Vector"].links],join,120)
    if not marked(guide):
        centre=next(n for n in guide.nodes
                    if n.bl_idname=="GeometryNodeSetPosition" and n.label=="中心線")
        offset=centre.inputs["Offset"]
        gate(guide,offset.links[0].from_socket,[offset],centre,200)


def package(add_example=True):
    outer=bpy.data.node_groups[OUTER]
    if BAND_WIDTH in GN(outer).entry.outputs:
        # Refresh an already editable study without rebuilding its scenes or guides.
        node=next(n for n in outer.nodes if n.type=="GROUP" and n.label=="辺から区間と分岐断面を取る")
        previous=node.node_tree
        current=guides()
        arrange(current)
        name=previous.name
        previous.user_remap(current)
        bpy.data.node_groups.remove(previous)
        current.name=name
        edit_fields(outer)
        splice()
        return outer
    g=build()
    splice()
    for tree in [g,bpy.data.node_groups["配線ガイドの区間"]]:arrange(tree)
    tools=bpy.data.texts.get("配線編集コマンド.py") or bpy.data.texts.new("配線編集コマンド.py")
    tools.clear();tools.write(EDITOR_SOURCE)
    if add_example:
        scene=bpy.context.scene
        obj=sample_layout(g)
        variant=bpy.data.scenes.new("派生例　撚り線をほぐす")
        clone=obj.copy();clone.data=obj.data.copy();variant.collection.objects.link(clone)
        clone.name="派生　戻りの位置と束の種類を変更"
        clone.parent=None
        for i in [4,5]:clone.data.attributes[KIND].data[i].value=3
        clone.data.vertices[10].co+=Vector((.18,.15,-.12));clone.data.vertices[11].co+=Vector((.04,.12,.02));clone.data.update()
        for item in g.interface.items_tree:
            if item.name=="端で開く幅 (m)":clone.modifiers[0].properties.inputs[item.identifier]["value"]=.09
        variant.view_layers[0].objects.active=clone;clone.select_set(True,view_layer=variant.view_layers[0])
        scene.name="配線編集例"
        mounted_layout(obj)
    for name in ("スリーブ原型","接続カバー原型"):
        mat=bpy.data.materials.get(name)
        if mat:mat.node_tree.nodes.get("Principled BSDF").inputs["Base Color"].default_value=mat.diffuse_color
    note=bpy.data.texts.get("このファイルの使い方") or bpy.data.texts.new("このファイルの使い方")
    note.clear()
    note.write("配線編集例、派生例、機材上の各シーンを上部のシーン選択で切り替えます。\n"
               "ガイドは編集モードで頂点を移動、Eで押し出し。元の頂点から枝を伸ばせます。\n"
               "辺の種類と本数を設定する場合はテキストエディターで「配線編集コマンド.py」を一度実行してください。\n"
               "編集モードで辺を選択 → F3「配線区間を設定」。部品は3Dカーソルを置き、F3「配線部品をカーソルに置く」。\n"
               "バンドの幅は線に沿う寸法、厚みは帯の肉厚、長さは巻き付ける帯全体です。周長より短い値では輪が残ります。\n"
               "自動の間隔を0にすると手置きのバンドだけになります。原型を指定した結束具は原型の形で配置します。\n"
               "辺属性 wire_kind は0単線、1密集束、2細線、3ばらけた束、4被覆、5撚り線。wire_count は束の本数です。\n"
               "普通の分岐はその連結成分の先頭頂点を起点に辺を辿ります。被覆端では被覆の接線が優先されます。")

    return g


def save_copy():
    import subprocess
    import sys
    import tempfile
    if not bpy.data.filepath:raise ValueError("先に制作ファイルを保存してください")
    src=Path(bpy.data.filepath);out=src.with_name(src.stem+"・一括編集.blend")
    n=2
    while out.exists():
        out=src.with_name(src.stem+f"・一括編集_{n}.blend");n+=1
    space=getattr(bpy.context,"space_data",None)
    source=space.text.as_string() if getattr(space,"type",None)=="TEXT_EDITOR" and space.text else Path(__file__).read_text(encoding="utf-8-sig")
    with tempfile.TemporaryDirectory() as temp:
        folder=Path(temp);worker=folder/"wiring.py";worker.write_text(source,encoding="utf-8");snapshot=folder/"guide.blend"
        bpy.ops.wm.save_as_mainfile(filepath=str(snapshot),copy=True,relative_remap=True)
        result=subprocess.run([bpy.app.binary_path,"-b","-t","4","--factory-startup",str(snapshot),"--python-exit-code","3","--python",str(worker),"--","--update-guide",str(out)],capture_output=True)
        if result.returncode:raise RuntimeError(result.stdout.decode("utf8",errors="replace")[-1500:])
    if not bpy.app.background:bpy.context.window_manager.popup_menu(lambda self,ctx:self.layout.label(text=out.name),title="編集した形を含む別ファイルを保存しました",icon="FILE_TICK")


if __name__=="__main__":
    import sys
    if "--update-guide" in sys.argv:
        out=Path(sys.argv[-1])
        if out.exists():raise FileExistsError(out)
        edit=bpy.context.mode=="EDIT_MESH"
        if edit:bpy.ops.object.mode_set(mode="OBJECT")
        package(False)
        if edit:bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.wm.save_as_mainfile(filepath=str(out),relative_remap=True)
    else:
        save_copy()
