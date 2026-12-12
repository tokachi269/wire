#include "cases.hpp"
#include "fixtures.hpp"
#include "../registry.hpp"

#include "city/wire/coord_utils.hpp"

#include <algorithm>
#include <limits>
#include <set>

namespace backbone_tests {
namespace {

using namespace city::wire;
using helpers::add_backbone_bundle;
using helpers::almost_equal;

constexpr ModelAssemblyTemplateId eye_id = 9101;
constexpr ModelAssemblyTemplateId inline_id = 9102;
constexpr ModelAssemblyTemplateId clamp_id = 9103;
constexpr ModelAssemblyTemplateId support_id = 9104;
constexpr ModelAssemblyTemplateId device_id = 9105;
constexpr Vec3d inlet{-0.16, 0, 0};
constexpr Vec3d outlet{0.09, 0, 0};
constexpr Vec3d drop{0.03, 0, 0.07};

ModelAssemblyTemplate rigid_part(ModelAssemblyTemplateId id, std::string key,
                                 std::vector<ModelAssemblySocket> sockets) {
  ModelAssemblyTemplate assembly{};
  assembly.id = id;
  assembly.parts.push_back({1, std::move(key), 1, {}, ModelFitMode::kRigid, std::move(sockets)});
  return assembly;
}

ModelAssemblyTemplate line_part(ModelAssemblyTemplateId id, std::string key) {
  return rigid_part(id, std::move(key), {{"line_in", inlet}, {"line_out", outlet}});
}

ModelAssemblyTemplate branch_clamp() {
  auto clamp = line_part(clamp_id, "clamp");
  clamp.parts.front().sockets.push_back({"drop", drop, {0, 0, 1}});
  clamp.wire_socket = AssemblySocketRef{1, "drop"};
  return clamp;
}

bool make_hv_corner(CoreState& state) {
  auto spec = hv_poly3_req(state);
  spec.path.polyline = {{0, 0, 0}, {18, 0, 0}, {8, 5, 0}};
  auto eye = rigid_part(eye_id, "eye", {{"wire", {0, 0, 0.18}}});
  eye.wire_socket = AssemblySocketRef{1, "wire"};
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(eye).ok, "install HV endpoint");
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "bead")).ok, "install ground bead");
  auto peak = rigid_part(support_id, "peak", {{"peak_tip", {0, 0, 0}}});
  peak.parts.front().fit_mode = ModelFitMode::kUnitPoleHeight;
  peak.parts.front().local_transform.position.z = 1;
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(peak).ok, "install ground wire support");
  auto pole = state.view().pole_types().at(spec.pole_type_id);
  pole.pole_visual_assembly_id = support_id;
  WIRE_TEST_EXPECT(state.UpdatePoleTypeDefinition(pole).ok, "assign peak to pole");
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.endpoint_fixture_assembly_id = eye_id;
  hv.inline_assembly_id = inline_id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "assign grip and ground bead");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

using Kind = VisualCurvePartKind;
using Detail = VisualSupplementalKind;
using Parts = std::vector<VisualCurvePart>;

// Keep owned snapshots across edits, and compare the binding and geometry of each route.
Parts select(const Parts& all, Kind kind, Detail detail = Detail::kNone, ObjectId span = kInvalidObjectId) {
  Parts result;
  for (const auto& part : all) {
    if (part.kind == kind && part.supplemental_kind == detail &&
        (span == kInvalidObjectId || part.source_span_id == span)) result.push_back(part);
  }
  return result;
}

bool same_routes(const Parts& first, const Parts& second) {
  return std::ranges::equal(first, second, [](const auto& a, const auto& b) {
    return a.source_span_id == b.source_span_id && a.source_node_id == b.source_node_id &&
           a.source_edge_id == b.source_edge_id && a.source_bundle_id == b.source_bundle_id &&
           a.bundle_template_id == b.bundle_template_id && a.incident_edge_ids == b.incident_edge_ids &&
           a.section_key.instance_index == b.section_key.instance_index && a.wire_radius_m == b.wire_radius_m &&
           a.lane_index == b.lane_index && a.piece_index == b.piece_index &&
           a.kind == b.kind && a.supplemental_kind == b.supplemental_kind && a.fittings == b.fittings &&
           std::ranges::equal(a.samples, b.samples, [](Vec3d x, Vec3d y) { return almost_equal(x, y); });
  });
}

Vec3d socket_world(const VisualModelInstance& fitting, Vec3d socket) {
  const auto& pose = fitting.world_transform;
  return pose.position + RotateEulerXYZDeg(socket, pose.rotation_euler_deg);
}

bool on_line(const Vec3d& p, const VisualCurvePart& line) {
  for (std::size_t i = 1; i < line.samples.size(); ++i) {
    if (DistanceSquaredToSegment(p, line.samples[i - 1], line.samples[i]) < 1e-12) return true;
  }
  return false;
}

bool check_inline_sockets(const Parts& pieces, std::string_view key) {
  WIRE_TEST_EXPECT(pieces.size() >= 2, "inline replacement needs both sides");
  std::set<ObjectId> verified;
  for (const auto& carrier : pieces) {
    const auto model = std::ranges::find(carrier.fittings, key, &VisualModelInstance::model_key);
    if (model == carrier.fittings.end()) continue;
    WIRE_TEST_EXPECT_ORACLE(verified.insert(carrier.source_span_id).second, "duplicate inline model on one span");
    std::set<std::size_t> incoming, outgoing;
    for (const auto& piece : pieces) {
      if (piece.source_span_id != carrier.source_span_id) continue;
      WIRE_TEST_EXPECT(!piece.samples.empty(), "empty inline piece");
      const bool left = piece.piece_index == 0;
      WIRE_TEST_EXPECT((left ? incoming : outgoing).insert(piece.section_key.instance_index).second,
                       "duplicate half of an inline member");
      const Vec3d end = left ? piece.samples.back() : piece.samples.front();
      WIRE_TEST_EXPECT_ORACLE(almost_equal(end, socket_world(*model, left ? inlet : outlet)),
                              "displayed conductor misses the asymmetric inline socket");
    }
    WIRE_TEST_EXPECT_ORACLE(!incoming.empty() && incoming == outgoing, "each member needs both socket connections");
  }
  WIRE_TEST_EXPECT_PRESENCE(std::ranges::all_of(pieces, [&](const auto& p) { return verified.contains(p.source_span_id); }),
                            "no inline fitting on carrier");
  return true;
}

bool check_grip_joints(const Parts& all) {
  const auto bodies = select(all, Kind::kEdgeBody);
  const auto grips = select(all, Kind::kSupplemental, Detail::kGripWire);
  const auto jumpers = select(all, Kind::kJumper);
  WIRE_TEST_EXPECT_PRESENCE(bodies.size() == 6 && grips.size() == 12 && jumpers.size() == 3,
                            "expected two three-phase spans, twelve grips, and three paired jumpers");
  for (const auto& body : bodies) {
    WIRE_TEST_EXPECT(body.samples.size() >= 2, "missing main samples");
    for (const Vec3d seat : {body.samples.front(), body.samples.back()}) {
      WIRE_TEST_EXPECT_ORACLE(std::ranges::any_of(grips, [&](const auto& grip) {
        return grip.source_span_id == body.source_span_id && !grip.samples.empty() &&
               grip.wire_radius_m < body.wire_radius_m && almost_equal(grip.samples.back(), seat);
      }), "thick main must end on its own thin grip");
    }
  }
  for (const auto& jumper : jumpers) {
    WIRE_TEST_EXPECT(jumper.samples.size() >= 2, "missing jumper samples");
    for (bool start : {true, false}) {
      const auto& path = jumper.samples;
      const Vec3d seat = start ? path.front() : path.back();
      Vec3d departure = (start ? path[1] : path[path.size() - 2]) - seat;
      WIRE_TEST_EXPECT(Normalize(&departure), "zero jumper tangent");
      bool smooth = false;
      for (const auto& body : bodies) {
        const auto& p = body.samples;
        Vec3d into_seat;
        if (almost_equal(p.front(), seat)) into_seat = seat - p[1];
        else if (almost_equal(p.back(), seat)) into_seat = seat - p[p.size() - 2];
        else continue;
        smooth |= Normalize(&into_seat) && Dot(departure, into_seat) > 0.999;
      }
      WIRE_TEST_EXPECT_ORACLE(smooth, "jumper must continue the visible main tangent at the grip");
    }
  }
  return true;
}

} // namespace

bool C897_backbone_grips_and_ground_wire_are_independent_of_bead() {
  CoreState state;
  WIRE_TEST_EXPECT(make_hv_corner(state), "create fitted HV corner");
  const auto before = state.view().visual_curve_parts().parts;
  const auto ground = select(before, Kind::kSupplemental, Detail::kGroundWire);
  WIRE_TEST_EXPECT(ground.size() == 4 && check_inline_sockets(ground, "bead"), "two split ground wires");
  WIRE_TEST_EXPECT(check_grip_joints(before), "initial conductor joints");
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.inline_assembly_id = kInvalidModelAssemblyTemplateId;
  const auto edit = state.UpdateBundleTemplate(hv);
  WIRE_TEST_EXPECT(edit.ok, edit.error);
  const auto& after = state.view().visual_curve_parts().parts;
  const auto continuous = select(after, Kind::kSupplemental, Detail::kGroundWire);
  WIRE_TEST_EXPECT_PRESENCE(continuous.size() == 2, "each edge keeps one unbroken ground wire without the bead");
  const auto& poles = state.view().edit_state().poles.items();
  const auto at_pole_top = [&](const Vec3d& point) {
    return std::ranges::any_of(poles, [&](const Pole& pole) {
      const auto frame = BuildPoleFrame(pole.world_transform, 0);
      return almost_equal(point, LocalPointToWorld(frame, {0, 0, pole.height_m}));
    });
  };
  for (const auto& wire : continuous) {
    auto split = select(ground, Kind::kSupplemental, Detail::kGroundWire, wire.source_span_id);
    std::ranges::sort(split, {}, &VisualCurvePart::piece_index);
    WIRE_TEST_EXPECT_ORACLE(split.size() == 2 && wire.fittings.empty() && !wire.samples.empty() &&
                            almost_equal(wire.samples.front(), split.front().samples.front()) &&
                            almost_equal(wire.samples.back(), split.back().samples.back()),
                            "removing the bead must preserve both ground supports");
    WIRE_TEST_EXPECT_ORACLE(at_pole_top(wire.samples.front()) && at_pole_top(wire.samples.back()),
                            "ground wire supports must follow the actual pole tops");
  }
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(select(before, Kind::kEdgeBody), select(after, Kind::kEdgeBody)) &&
      same_routes(select(before, Kind::kJumper), select(after, Kind::kJumper)) &&
      same_routes(select(before, Kind::kSupplemental, Detail::kGripWire), select(after, Kind::kSupplemental, Detail::kGripWire)),
      "bead assignment changed a three-phase conductor or grip");
  return true;
}

bool C898_backbone_connection_slack_changes_only_the_free_bend() {
  CoreState state;
  WIRE_TEST_EXPECT(make_hv_corner(state), "create fitted corner");
  const auto& hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  auto cable = state.view().cable_templates().at(hv.cable_template_id);
  const auto initial = state.view().visual_curve_parts().parts;
  const auto original = select(initial, Kind::kJumper);
  WIRE_TEST_EXPECT_PRESENCE(original.size() == 3, "missing three-phase jumpers");
  for (double slack : {-0.1, std::numeric_limits<double>::quiet_NaN()}) {
    auto invalid = cable;
    invalid.connection_slack_m = slack;
    WIRE_TEST_EXPECT_ORACLE(!state.UpdateCableTemplate(invalid).ok &&
                            state.view().cable_templates().at(cable.id).connection_slack_m == cable.connection_slack_m &&
                            same_routes(initial, state.view().visual_curve_parts().parts),
                            "invalid slack must leave both the cable and its routes intact");
  }
  cable.connection_slack_m = 0;
  WIRE_TEST_EXPECT(state.UpdateCableTemplate(cable).ok, "remove slack through public template edit");
  const auto& taut_parts = state.view().visual_curve_parts().parts;
  const auto taut = select(taut_parts, Kind::kJumper);
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(select(initial, Kind::kEdgeBody), select(taut_parts, Kind::kEdgeBody)),
                                "connection slack leaked into main span sag");
  WIRE_TEST_EXPECT(taut.size() == original.size(), "lost a jumper after editing slack");
  for (std::size_t i = 0; i < taut.size(); ++i) {
    const auto& loose = original[i].samples;
    const auto& tight = taut[i].samples;
    WIRE_TEST_EXPECT(!loose.empty() && !tight.empty(), "missing jumper geometry");
    WIRE_TEST_EXPECT_ORACLE(almost_equal(loose.front(), tight.front()) && almost_equal(loose.back(), tight.back()) &&
                            std::ranges::max(loose, {}, &Vec3d::z).z > std::ranges::max(tight, {}, &Vec3d::z).z + 1e-5,
                            "slack must raise the free bend while retaining both seats");
  }
  cable.bend_stiffness *= 0.5;
  WIRE_TEST_EXPECT(state.UpdateCableTemplate(cable).ok, "edit stiffness");
  const auto flexible = select(state.view().visual_curve_parts().parts, Kind::kJumper);
  const auto bends_changed = [](const Parts& before, const Parts& after) {
    return std::ranges::equal(before, after, [](const auto& a, const auto& b) {
      return !a.samples.empty() && !b.samples.empty() && almost_equal(a.samples.front(), b.samples.front()) &&
             almost_equal(a.samples.back(), b.samples.back()) &&
             !std::ranges::equal(a.samples, b.samples, [](Vec3d x, Vec3d y) { return almost_equal(x, y); });
    });
  };
  WIRE_TEST_EXPECT_DIFFERENTIAL(bends_changed(taut, flexible), "stiffness must change the bends between fixed seats");
  cable.min_bend_radius_m *= 0.75;
  WIRE_TEST_EXPECT(state.UpdateCableTemplate(cable).ok, "edit bend radius");
  const auto adjusted = select(state.view().visual_curve_parts().parts, Kind::kJumper);
  WIRE_TEST_EXPECT_DIFFERENTIAL(bends_changed(flexible, adjusted), "radius must change the bends between fixed seats");
  WIRE_TEST_EXPECT(check_grip_joints(state.view().visual_curve_parts().parts), "edited joints");
  std::string saved;
  CoreState restored;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && restored.DeserializeAuthoritative(saved).ok, "reload edited cable");
  WIRE_TEST_EXPECT_ORACLE(restored.view().cable_templates().at(cable.id).connection_slack_m == 0, "lost authored slack");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(adjusted, select(restored.view().visual_curve_parts().parts, Kind::kJumper)),
                                "reloaded bends differ from live edits");
  return true;
}

bool C899_backbone_optical_splice_yields_only_to_a_bound_takeoff() {
  CoreState state;
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "splice")).ok, "install optical enclosure");
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(branch_clamp()).ok, "install messenger clamp");
  auto optical = state.view().bundle_templates().at(kDefaultOpticalBundleTemplateId);
  optical.inline_assembly_id = inline_id;
  optical.support_branch_assembly_id = clamp_id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(optical).ok, "assign optical fittings");
  auto spec = line_req(state);
  spec.path.polyline = {{0, 0, 0}, {21, 0, 0}};
  spec.bundles.clear();
  add_backbone_bundle(spec, BundleKind::kOptical);
  const auto trunk = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(trunk.ok && trunk.value.generated_span_ids.size() == 1, "expected one optical carrier");
  const ObjectId host_id = trunk.value.generated_span_ids.front();
  const auto& original = state.view().visual_curve_parts().parts;
  const auto bodies = select(original, Kind::kEdgeBody, Detail::kNone, host_id);
  const auto messenger = select(original, Kind::kSupplemental, Detail::kSupportPath, host_id);
  WIRE_TEST_EXPECT_PRESENCE(messenger.size() == 1 && bodies.size() == optical.span_visual_assembly.visual_member_count * 2,
                            "only optical members should be split; messenger stays continuous");
  WIRE_TEST_EXPECT(check_inline_sockets(bodies, "splice"), "enclosure sockets");
  const auto& owner = *std::ranges::find_if(bodies, [](const auto& p) { return !p.fittings.empty(); });
  const auto center = owner.fittings.front().world_transform.position;
  WIRE_TEST_EXPECT_ORACLE(!on_line(center, messenger.front()), "enclosure was placed on the messenger");
  const auto edge = state.view().backbone().edges.front();
  const auto a = *state.view().backbone_node(edge.node_a);
  const auto b = *state.view().backbone_node(edge.node_b);
  std::string saved;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok, "save host before adding branches");
  // A later distant branch must not restore an enclosure still obstructed by its sibling.
  const double first_branch = 12.0;
  for (const double x : {first_branch, center.x, 16.0}) {
    PickResult hit{};
    hit.hit_kind = PickHitKind::kSegment;
    hit.hit_pos_world = {x, 0, 0};
    hit.has_segment_endpoints = true;
    hit.segment_node_a_id = edge.node_a;
    hit.segment_node_b_id = edge.node_b;
    hit.segment_endpoint_a_world = a.position;
    hit.segment_endpoint_b_world = b.position;
    ResolveBranchPickOptions options{};
    options.selected_bundle_template_ids = {optical.id};
    const auto pick = state.ResolveBranchPick(hit, options);
    WIRE_TEST_EXPECT(pick.ok, pick.error);
    auto branch = spec;
    branch.path.polyline = {pick.value.position, {x, 12, 0}};
    BackboneInputSpec::NodeSpec source{};
    source.point_index = 0;
    source.support_kind = pick.value.support_kind;
    source.node_id = pick.value.resolved_node_id;
    branch.path.node_specs = {source};
    const auto made = state.GenerateFromBackboneSpec(branch);
    WIRE_TEST_EXPECT(made.ok && made.value.generated_span_ids.size() == 1, "generate bound optical branch");
    const auto& live = state.view().visual_curve_parts().parts;
    const auto host = select(live, Kind::kEdgeBody, Detail::kNone, host_id);
    if (x != first_branch) {
      WIRE_TEST_EXPECT_ORACLE(host.size() == optical.span_visual_assembly.visual_member_count &&
          std::ranges::all_of(host, [](const auto& p) { return p.fittings.empty(); }),
          "near takeoff must release the host's enclosure and both occupied intervals immediately");
    } else {
      WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(bodies, host), "distant takeoff displaced the enclosure");
    }
    const auto branch_id = made.value.generated_span_ids.front();
    const auto support = select(live, Kind::kSupplemental, Detail::kSupportPath, branch_id);
    WIRE_TEST_EXPECT_PRESENCE(support.size() == 1 && support.front().fittings.size() == 1 &&
                              !support.front().samples.empty(), "branch must own a single messenger clamp");
    const auto& clamp = support.front().fittings.front();
    WIRE_TEST_EXPECT_ORACLE(clamp.model_key == "clamp" && on_line(clamp.world_transform.position, messenger.front()) &&
                            almost_equal(support.front().samples.front(), socket_world(clamp, drop)),
                            "clamp belongs on the host messenger; branch messenger starts at drop socket");
    const auto leads = select(live, Kind::kLead, Detail::kNone, branch_id);
    WIRE_TEST_EXPECT_PRESENCE(leads.size() == optical.span_visual_assembly.visual_member_count, "missing optical takeoff");
    for (const auto& lead : leads) {
      WIRE_TEST_EXPECT_ORACLE(!lead.samples.empty() && !almost_equal(lead.samples.front(), socket_world(clamp, drop)) &&
          std::ranges::any_of(host, [&](const auto& p) {
            return p.section_key.instance_index == lead.section_key.instance_index && on_line(lead.samples.front(), p);
          }), "optical lead must leave its bound cable member separately from the messenger");
    }
    CoreState fresh;
    std::string edited;
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&edited).ok && fresh.DeserializeAuthoritative(edited).ok, "reload branched span");
    WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(live, fresh.view().visual_curve_parts().parts),
                                  "incremental branch fittings or geometry differ from fresh derivation");
  }
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  WIRE_TEST_EXPECT(state.DeserializeAuthoritative(saved).ok, "restore unbranched history");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(bodies, select(state.view().visual_curve_parts().parts, Kind::kEdgeBody,
                                                           Detail::kNone, host_id)),
                                "restoring the host did not restore its fitted enclosure");
  return true;
}

bool C900_backbone_device_leads_follow_bound_members_and_authored_outlets() {
  CoreState state;
  auto spec = line_req(state);
  spec.bundles.clear();
  add_backbone_bundle(spec, BundleKind::kHighVoltage);
  for (const double height : {7.5, 8.2}) {
    add_backbone_bundle(spec, BundleKind::kLowVoltage);
    spec.bundles.back().placement_explicit = true;
    spec.bundles.back().height_m = height;
    spec.bundles.back().spacing_m = 0.3;
  }
  const Vec3d hv0{0.55, -0.20, 7.2}, hv1{0.55, 0.20, 7.2}, lv_exit{0.58, 0.02, 6.9};
  const Vec3d guide0{0.23, -0.31, 0.10}, guide1{0.23, 0.29, 0.15};
  auto row = rigid_part(support_id, "row", {{"endpoint_mount", {0, 0, 0.05}}, {"lead_hv_0", guide0}, {"lead_hv_1", guide1}});
  row.endpoint_mount_socket = AssemblySocketRef{1, "endpoint_mount"};
  auto eye = rigid_part(eye_id, "eye", {{"wire", {0, 0, 0.15}}});
  eye.wire_socket = AssemblySocketRef{1, "wire"};
  auto device = rigid_part(device_id, "device", {{"connect_hv_0", hv0}, {"connect_hv_1", hv1},
                                                {"connect_lv_0", lv_exit}, {"connect_lv_1", lv_exit}});
  auto tie = rigid_part(inline_id, "tie", {{"line_in", {-0.02, 0, 0}}, {"line_out", {0.035, 0, 0}}});
  for (const auto& assembly : {row, eye, device, branch_clamp(), tie}) {
    const auto result = state.RegisterModelAssemblyTemplate(assembly);
    WIRE_TEST_EXPECT(result.ok, result.error);
  }
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.row_fixture_assembly_id = row.id;
  hv.endpoint_fixture_assembly_id = eye.id;
  hv.tap_assembly_id = clamp_id;
  auto lv = state.view().bundle_templates().at(kDefaultLowVoltageBundleTemplateId);
  lv.outlet_binding_assembly_id = tie.id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok && state.UpdateBundleTemplate(lv).ok, "assign lead fittings");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  const auto verify = [&](std::size_t lv_count) {
    const auto& all = state.view().visual_curve_parts().parts;
    const auto leads = select(all, Kind::kSupplemental, Detail::kLocalDecoration);
    const auto& models = state.view().visual_model_instances().instances;
    std::size_t poles = 0;
    for (const auto& transformer : models) {
      if (transformer.model_key != "device") continue;
      ++poles;
      std::set<ObjectId> high_spans, low_bundles;
      std::vector<const VisualCurvePart*> low_leads;
      std::vector<Vec3d> ties;
      for (const auto& lead : leads) {
        WIRE_TEST_EXPECT(lead.samples.size() >= 2, "empty equipment lead");
        const Vec3d end = lead.samples.back();
        if (lead.bundle_template_id == hv.id) {
          const bool first = almost_equal(end, socket_world(transformer, hv0));
          if (!first && !almost_equal(end, socket_world(transformer, hv1))) continue;
          high_spans.insert(lead.source_span_id);
          const auto body = select(all, Kind::kEdgeBody, Detail::kNone, lead.source_span_id);
          const auto grips = select(all, Kind::kSupplemental, Detail::kGripWire, lead.source_span_id);
          WIRE_TEST_EXPECT_PRESENCE(body.size() == 1 && lead.fittings.size() == 1, "HV outlet lacks a tap on its span");
          const auto& tap = lead.fittings.front();
          const Vec3d center = tap.world_transform.position;
          WIRE_TEST_EXPECT_ORACLE(on_line(center, body.front()) && almost_equal(lead.samples.front(), socket_world(tap, drop)),
                                  "device tap and lead must meet on the bound phase at the authored drop socket");
          WIRE_TEST_EXPECT_ORACLE(std::ranges::any_of(grips, [&](const auto& grip) {
            return grip.source_node_id == lead.source_node_id && grip.samples.size() >= 2 &&
              Dot(center - grip.samples.back(), grip.samples.back() - grip.samples.front()) > 0;
          }), "device takeoff must be on the span side of the grip");
          WIRE_TEST_EXPECT_ORACLE(std::ranges::any_of(models, [&](const auto& placed) {
            return placed.model_key == "row" && on_line(socket_world(placed, first ? guide0 : guide1), lead);
          }), "device lead bypassed its authored support");
        } else if (lead.bundle_template_id == lv.id && almost_equal(end, socket_world(transformer, lv_exit))) {
          low_bundles.insert(lead.source_bundle_id);
          low_leads.push_back(&lead);
          for (const auto& fitting : lead.fittings) {
            if (fitting.model_key == "tie") ties.push_back(fitting.world_transform.position);
          }
        }
      }
      WIRE_TEST_EXPECT_ORACLE(high_spans.size() == 2 && low_bundles.size() == lv_count,
                              "equipment sockets must select distinct conductors, including separate LV bundles");
      WIRE_TEST_EXPECT_ORACLE(ties.size() == (lv_count > 1 ? 1u : 0u), "a shared outlet needs one binding; a single outlet none");
      for (const auto& pos : ties) {
        for (const auto* lead : low_leads) {
          const auto& p = lead->samples;
          WIRE_TEST_EXPECT_ORACLE(DistanceSquaredToSegment(pos, p.back(), p[p.size() - 2]) < 1e-12,
                                  "binding must lie within every lead's shared outlet");
        }
      }
    }
    WIRE_TEST_EXPECT_PRESENCE(poles == 2, "expected devices at both route ends");
    return true;
  };
  WIRE_TEST_EXPECT(verify(2), "two LV outlets");
  const auto main = select(state.view().visual_curve_parts().parts, Kind::kEdgeBody);
  device.parts.front().sockets.pop_back();
  const auto updated = state.UpdateModelAssemblyTemplate(device);
  WIRE_TEST_EXPECT(updated.ok, updated.error);
  WIRE_TEST_EXPECT(verify(1), "one authored LV outlet remains after reload of the model definition");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(main, select(state.view().visual_curve_parts().parts, Kind::kEdgeBody)),
                                "device socket edit changed the carriers");
  return true;
}

} // namespace backbone_tests
