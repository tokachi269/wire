#include "cases.hpp"
#include "fixtures.hpp"
#include "../registry.hpp"

#include "city/wire/coord_utils.hpp"

#include "../../src/generation/backbone/model_assembly.hpp"
#include "../../src/support/instrumentation.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <sstream>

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

ModelAssemblyTemplate pole_device(std::string space, double share, ModelAssemblyTemplate assembly) {
  assembly.pole_space = std::move(space);
  assembly.pole_share = share;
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
  hv.inline_min_span_m = 4;
  hv.inline_fraction = 0.35;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "assign grip and ground bead");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

using Kind = VisualCurvePartKind;
using Detail = VisualSupplementalKind;
using Parts = EditRows<VisualCurvePart>;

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

bool sets_out_inside(const VisualCurvePart& lead, const VisualModelInstance& tap) {
  return lead.samples.size() > 2 && almost_equal(lead.samples.front(), socket_world(tap, inlet)) &&
         almost_equal(lead.samples[1], socket_world(tap, drop));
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

bool check_grip_joints(const Parts& all, std::size_t members = 1) {
  const auto bodies = select(all, Kind::kEdgeBody);
  const auto grips = select(all, Kind::kSupplemental, Detail::kGripWire);
  const auto jumpers = select(all, Kind::kJumper);
  WIRE_TEST_EXPECT_PRESENCE(bodies.size() == 6 * members && grips.size() == 12 * members &&
                            jumpers.size() == 3 * members, "every member needs both grips and its jumper");
  for (const auto& body : bodies) {
    WIRE_TEST_EXPECT(body.samples.size() >= 2, "missing main samples");
    for (const Vec3d seat : {body.samples.front(), body.samples.back()}) {
      WIRE_TEST_EXPECT_ORACLE(std::ranges::any_of(grips, [&](const auto& grip) {
        return grip.source_span_id == body.source_span_id &&
               grip.section_key.instance_index == body.section_key.instance_index && !grip.samples.empty() &&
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
  const auto span = ground.front().source_span_id;
  const auto* source = state.find_curve_cache(span);
  WIRE_TEST_EXPECT(source && source->detail.Length() > 0, "missing source conductor");
  const auto hidden = state.AddAttachment(span, hv.inline_fraction, AttachmentKind::kMarker);
  WIRE_TEST_EXPECT(hidden.ok && state.DeriveGeneratedSpanOutputs(span).ok, "hide a section on the conductor");
  WIRE_TEST_EXPECT_DIFFERENTIAL(!state.find_curve_cache(span)->detail.hidden_intervals.empty() &&
      same_routes(ground, select(state.view().visual_curve_parts().parts, Kind::kSupplemental, Detail::kGroundWire)),
      "a cut on the conductor must not evict the bead from the separate ground wire");
  auto longer_spans = hv;
  longer_spans.inline_min_span_m = 30;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(longer_spans).ok, "raise the fitting minimum span");
  const auto uncut = select(state.view().visual_curve_parts().parts, Kind::kSupplemental, Detail::kGroundWire);
  WIRE_TEST_EXPECT_ORACLE(uncut.size() == 2, "a placement-only change must remove both beads");
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "restore fitting distances with the same assembly");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(ground, select(state.view().visual_curve_parts().parts,
                                                          Kind::kSupplemental, Detail::kGroundWire)),
                               "restoring the placement must restore both cuts and sockets");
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
  {
    auto settings = state.view().variation_settings();
    settings.enabled = false;
    WIRE_TEST_EXPECT(state.UpdateVariationSettings(settings).ok, "pin the inline fitting");
  }
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "splice")).ok, "install optical enclosure");
  auto branch_model = branch_clamp();
  auto& sockets = branch_model.parts.front().sockets;
  sockets.push_back({"route_start", {-1.15, 0, 0}});
  sockets.push_back({"route_start_handle", {-0.35, 0, 0}});
  sockets.push_back({"route_end_handle", {0, 0, 0.15}});
  sockets.push_back({"route_end", {0, 0, 0.35}});
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(branch_model).ok, "install messenger clamp");
  auto optical = state.view().bundle_templates().at(kDefaultOpticalBundleTemplateId);
  optical.inline_assembly_id = inline_id;
  optical.inline_min_span_m = 8;
  optical.inline_distance_m = 2.4;
  optical.inline_clearance_m = 1.2;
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
  const double near_branch = 4.7;
  for (const double x : {first_branch, near_branch, 16.0}) {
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
      const auto kept = std::ranges::find_if(host, [](const auto& p) { return !p.fittings.empty(); });
      WIRE_TEST_EXPECT_DIFFERENTIAL(host.size() == bodies.size() && kept != host.end() &&
          Length(kept->fittings.front().world_transform.position - center) < 1.0,
          "distant takeoff removed the enclosure instead of hauling it along with its line");
    }
    const auto branch_id = made.value.generated_span_ids.front();
    const auto support = select(live, Kind::kSupplemental, Detail::kSupportPath, branch_id);
    WIRE_TEST_EXPECT_PRESENCE(support.size() == 1 && support.front().fittings.size() == 1 &&
                              !support.front().samples.empty(), "branch must own a single messenger clamp");
    const auto& clamp = support.front().fittings.front();
    WIRE_TEST_EXPECT_ORACLE(clamp.model_key == "clamp" && on_line(clamp.world_transform.position,
                                select(live, Kind::kSupplemental, Detail::kSupportPath, host_id).front()) &&
                            almost_equal(support.front().samples.front(), socket_world(clamp, drop)),
                            "clamp belongs on the host messenger; branch messenger starts at drop socket");
    const auto leads = select(live, Kind::kLead, Detail::kNone, branch_id);
    WIRE_TEST_EXPECT_PRESENCE(leads.size() == optical.span_visual_assembly.visual_member_count, "missing optical takeoff");
    if (x == near_branch) {
      WIRE_TEST_EXPECT_ORACLE(Length(center - clamp.world_transform.position) > optical.inline_clearance_m &&
                              Length(center - leads.front().attachment_point) < optical.inline_clearance_m,
                              "expected clear clamp and near takeoff; distances " +
                              std::to_string(Length(center - clamp.world_transform.position)) + " / " +
                              std::to_string(Length(center - leads.front().attachment_point)));
    }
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

bool C945_a_splice_hangs_right_beside_its_pole() {
  constexpr double kMostFromPoleM = 1.5;
  int placed = 0;
  for (const double length_m : {12.0, 21.0, 34.0}) {
    for (int row = 0; row < 12; ++row) {
      CoreState state;
      WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "splice")).ok, "install optical enclosure");
      auto optical = state.view().bundle_templates().at(kDefaultOpticalBundleTemplateId);
      optical.inline_assembly_id = inline_id;
      WIRE_TEST_EXPECT(state.UpdateBundleTemplate(optical).ok, "assign the enclosure");
      auto spec = line_req(state);
      const double y = 137.0 * row;
      spec.path.polyline = {{0, y, 0}, {length_m, y, 0}, {2 * length_m, y, 0}};
      spec.bundles.clear();
      add_backbone_bundle(spec, BundleKind::kOptical);
      WIRE_TEST_EXPECT(state.GenerateFromBackboneSpec(spec).ok, "lay an optical cable");
      const auto& parts = state.view().visual_curve_parts().parts;
      const auto bodies = select(parts, Kind::kEdgeBody, Detail::kNone);
      const auto windings = select(parts, Kind::kSupplemental, Detail::kHelix);
      WIRE_TEST_EXPECT_PRESENCE(!windings.empty(), "nothing winds round the cable");
      for (const auto& owner : bodies) {
        if (owner.fittings.empty()) continue;
        ++placed;
        const auto& fitting = owner.fittings.front();
        const double from_m = socket_world(fitting, inlet).x;
        const double to_m = socket_world(fitting, outlet).x;
        const double middle_m = (from_m + to_m) / 2.0;
        const double away_m = std::abs(middle_m - length_m * std::round(middle_m / length_m));
        WIRE_TEST_EXPECT_ORACLE(away_m > 0.6 && away_m < kMostFromPoleM, "the enclosure is " + std::to_string(away_m) + " m off its pole");
        for (const auto& winding : windings) {
          for (const Vec3d& point : winding.samples)
            WIRE_TEST_EXPECT_ORACLE(point.x < std::min(from_m, to_m) + 0.05 || point.x > std::max(from_m, to_m) - 0.05,
                                    "the winding runs through the enclosure");
        }
      }
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(placed >= 5, "too few enclosures were placed: " + std::to_string(placed));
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
  auto device = pole_device("front", 1.0, rigid_part(device_id, "device",
      {{"connect_hv_0", hv0}, {"connect_hv_1", hv1}, {"connect_lv_0", lv_exit}, {"connect_lv_1", lv_exit}}));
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
          WIRE_TEST_EXPECT_ORACLE(on_line(center, body.front()) && sets_out_inside(lead, tap),
                                  "a device lead must set out inside the bound phase and pass the authored drop socket");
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
  auto invalid = device;
  invalid.parts.front().sockets.front().name = "connect_hv_bad";
  WIRE_TEST_EXPECT_ORACLE(!state.UpdateModelAssemblyTemplate(invalid).ok && verify(2),
                          "an invalid connect name must not silently disconnect a placed transformer");
  auto raised = eye;
  raised.parts.front().sockets.front().local_position.z += 0.05;
  auto fewer = device;
  fewer.parts.front().sockets.pop_back();
  CoreState together = state;
  CoreState one_by_one = state;
  WIRE_TEST_EXPECT(one_by_one.UpdateModelAssemblyTemplate(raised).ok && one_by_one.UpdateModelAssemblyTemplate(fewer).ok,
                   "reload two definitions in turn");
  WIRE_TEST_EXPECT(together.UpdateModelAssemblyTemplates({raised, fewer}).ok, "reload two definitions at once");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(together.view().visual_curve_parts().parts, one_by_one.view().visual_curve_parts().parts) &&
                                    !same_routes(together.view().visual_curve_parts().parts, state.view().visual_curve_parts().parts),
                                "definitions reloaded at once draw other lines than in turn");
  WIRE_TEST_EXPECT_ORACLE(!state.UpdateModelAssemblyTemplates({raised, invalid}).ok && verify(2),
                          "one bad definition must leave the good one beside it out too");
  const auto main = select(state.view().visual_curve_parts().parts, Kind::kEdgeBody);
  device.parts.front().sockets.pop_back();
  const auto updated = state.UpdateModelAssemblyTemplate(device);
  WIRE_TEST_EXPECT(updated.ok, updated.error);
  WIRE_TEST_EXPECT(verify(1), "one authored LV outlet remains after reload of the model definition");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(main, select(state.view().visual_curve_parts().parts, Kind::kEdgeBody)),
                                "device socket edit changed the carriers");

  hv.tap_inset_m = 0.30; // Inside the grip, with no room for a connector.
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "edit tap distance");
  const auto& edited = state.view().visual_curve_parts().parts;
  std::size_t connected = 0;
  for (const auto& lead : select(edited, Kind::kSupplemental, Detail::kLocalDecoration)) {
    if (lead.bundle_template_id != hv.id) continue;
    const auto bodies = select(edited, Kind::kEdgeBody, Detail::kNone, lead.source_span_id);
    WIRE_TEST_EXPECT_ORACLE(bodies.size() == 1 && !lead.samples.empty() && on_line(lead.samples.front(), bodies.front()),
                            "a short tap must not land on the cut-away part of the conductor");
    ++connected;
  }
  WIRE_TEST_EXPECT_PRESENCE(connected == 4, "short tap setting disconnected the device");
  return true;
}

bool C901_fitting_placement_is_atomic_and_persistent() {
  CoreState state;
  WIRE_TEST_EXPECT(make_hv_corner(state), "create fitted corner");
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  std::string original;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&original).ok, "save original");
  for (auto field : {&BundleTemplate::inline_min_span_m, &BundleTemplate::inline_distance_m,
                     &BundleTemplate::inline_clearance_m, &BundleTemplate::tap_inset_m}) {
    for (double value : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
      auto bad = hv;
      bad.*field = value;
      std::string after;
      WIRE_TEST_EXPECT_ORACLE(!state.UpdateBundleTemplate(bad).ok && state.SerializeAuthoritative(&after).ok &&
                              original == after, "invalid placement must not change saved state");
    }
  }
  hv.inline_min_span_m = 30;
  hv.inline_fraction = 0.18;
  hv.tap_inset_m = 1.2;
  hv.inline_clearance_m = 2;
  std::string saved;
  CoreState loaded;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok && state.SerializeAuthoritative(&saved).ok &&
                   loaded.DeserializeAuthoritative(saved).ok, "reload placement edit");
  const auto& restored = loaded.view().bundle_templates().at(hv.id);
  WIRE_TEST_EXPECT_ORACLE(restored.inline_min_span_m == 30 && restored.inline_fraction == 0.18 &&
                          restored.tap_inset_m == 1.2 && restored.inline_clearance_m == 2, "lost placement edit");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(state.view().visual_curve_parts().parts, loaded.view().visual_curve_parts().parts),
                                "restored assembly differs from edited geometry");
  std::string before;
  WIRE_TEST_EXPECT(loaded.SerializeAuthoritative(&before).ok, "snapshot before the rejected load");
  saved.resize(saved.size() - 1);
  std::string after;
  WIRE_TEST_EXPECT_ORACLE(!loaded.DeserializeAuthoritative(saved).ok &&
                          loaded.SerializeAuthoritative(&after).ok && after == before,
                          "a partial archive must fail before replacing state");
  return true;
}

bool C902_support_style_follows_actual_consumers() {
  CoreState state;
  WIRE_TEST_EXPECT(make_hv_corner(state), "build high voltage only");
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.span_visual_assembly.support_path_enabled = false;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "turn off messenger");
  auto cable = state.view().cable_templates().at(kDefaultSupportWireCableTemplateId);
  cable.outer_diameter_m = 0.018;
  WIRE_TEST_EXPECT(state.UpdateCableTemplate(cable).ok, "change support diameter");
  const auto& live = state.view().visual_curve_parts().parts;
  for (auto kind : {Detail::kGroundWire, Detail::kGripWire}) {
    const auto wires = select(live, Kind::kSupplemental, kind);
    WIRE_TEST_EXPECT_PRESENCE(!wires.empty(), "missing wire using support material");
    WIRE_TEST_EXPECT_ORACLE(std::ranges::all_of(wires, [](const auto& wire) {
      return std::abs(wire.wire_radius_m - 0.009) < 1e-9;
    }), "support radius stale until reload");
  }
  CoreState loaded;
  std::string saved;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && loaded.DeserializeAuthoritative(saved).ok, "reload supports");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(live, loaded.view().visual_curve_parts().parts), "stale support appearance");
  return true;
}

bool C903_display_members_retain_grips_and_joints() {
  CoreState state;
  WIRE_TEST_EXPECT(make_hv_corner(state), "build fitted corner");
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.span_visual_assembly.visual_member_count = 2;
  for (double spacing : {0.06, 0.02}) {
    hv.span_visual_assembly.visual_member_spacing_m = spacing;
    WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "edit member spacing");
    const auto& live = state.view().visual_curve_parts().parts;
    WIRE_TEST_EXPECT(check_grip_joints(live, 2), "member expansion must preserve conductor joints");
    WIRE_TEST_EXPECT_ORACLE(select(live, Kind::kSupplemental, Detail::kGroundWire).size() == 4,
                            "visual members must not duplicate overhead ground wires");
    CoreState loaded;
    std::string saved;
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && loaded.DeserializeAuthoritative(saved).ok, "reload member edit");
    WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(live, loaded.view().visual_curve_parts().parts), "member reload changed joints");
  }
  return true;
}

bool C904_saved_line_intervals_take_priority_over_automatic_fittings() {
  using Mode = AttachmentLineInteractionMode;
  CoreState state;
  {
    auto settings = state.view().variation_settings();
    settings.enabled = false;
    WIRE_TEST_EXPECT(state.UpdateVariationSettings(settings).ok, "pin the inline fitting");
  }
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "splice")).ok, "install line model");
  auto optical = state.view().bundle_templates().at(kDefaultOpticalBundleTemplateId);
  optical.inline_assembly_id = inline_id;
  optical.inline_distance_m = 2.4;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(optical).ok, "enable inline placement");
  auto spec = line_req(state);
  spec.path.polyline = {{0, 0, 0}, {21, 0, 0}};
  spec.bundles.clear();
  add_backbone_bundle(spec, BundleKind::kOptical);
  const auto trunk = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(trunk.ok && trunk.value.generated_span_ids.size() == 1, "expected one carrier");
  const auto span = trunk.value.generated_span_ids.front();
  const auto initial = state.view().visual_curve_parts().parts;
  WIRE_TEST_EXPECT(check_inline_sockets(select(initial, Kind::kEdgeBody), "splice"), "initial inline model");
  const auto supports = select(initial, Kind::kSupplemental, Detail::kSupportPath);
  const auto* source = state.find_curve_cache(span);
  WIRE_TEST_EXPECT(source && source->detail.Length() > 0, "missing original curve");
  const double length = source->detail.Length();
  const auto templates = state.view().attachment_templates();
  const auto pick = [&](Mode mode) {
    return std::ranges::find_if(templates, [=](const auto& item) { return item.second.line_interaction_mode == mode; });
  };
  const auto verify = [&](Mode mode, bool pathless) {
    const auto it = pick(mode);
    WIRE_TEST_EXPECT(it != templates.end() && it->second.sockets.size() >= 2, "missing attachment sockets");
    auto manual = it->second;
    if (pathless) manual.internal_paths.clear();
    // Only the ends of the intervals overlap. Neither center is in the other interval.
    manual.sockets[0].local_position.x = -0.12;
    manual.sockets[1].local_position.x = 0.10;
    WIRE_TEST_EXPECT(state.UpdateAttachmentTemplate(manual).ok, "prepare saved socket extents");
    const auto placed = state.AddAttachment(span, (optical.inline_distance_m + 0.18) / length, manual.kind, 0, manual.id);
    WIRE_TEST_EXPECT(placed.ok && state.DeriveGeneratedSpanOutputs(span).ok, "derive saved attachment");
    const auto& detail = state.find_curve_cache(span)->detail;
    const auto& parts = state.view().visual_curve_parts().parts;
    if (mode == Mode::kAddInternalPath || mode == Mode::kPassThrough) {
      WIRE_TEST_EXPECT_DIFFERENTIAL(detail.hidden_intervals.empty() && same_routes(initial, parts),
                                    "a non-cutting attachment must not evict a fitting");
      return true;
    }
    WIRE_TEST_EXPECT_ORACLE(detail.hidden_intervals.size() == 1 &&
                            detail.replacement_paths.size() == (mode == Mode::kReplaceWithInternalPath && !pathless ? 1u : 0u),
                            "lost the saved cut or its internal path");
    const auto body = select(parts, Kind::kEdgeBody);
    WIRE_TEST_EXPECT_ORACLE(body.size() == optical.span_visual_assembly.visual_member_count &&
                            std::ranges::all_of(body, [](const auto& p) { return p.fittings.empty(); }) &&
                            select(parts, Kind::kSupplemental, Detail::kHelix).size() == 1,
                            "a saved interval must release the automatic fitting and all its cuts");
    WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(supports, select(parts, Kind::kSupplemental, Detail::kSupportPath)),
                                  "manual cable edit changed the messenger");
    CoreState loaded;
    std::string saved;
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && loaded.DeserializeAuthoritative(saved).ok, "reload occupied span");
    WIRE_TEST_EXPECT_DIFFERENTIAL(loaded.view().attachments().find(placed.value) && same_routes(parts, loaded.view().visual_curve_parts().parts),
                                  "conflict resolution changed on reload");
    manual.sockets[0].local_position.x = -0.02;
    WIRE_TEST_EXPECT(state.UpdateAttachmentTemplate(manual).ok, "shorten saved interval");
    WIRE_TEST_EXPECT_DIFFERENTIAL(same_routes(initial, state.view().visual_curve_parts().parts),
                                  "the fitting should return when the saved interval clears its seat");
    return true;
  };
  std::string empty;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&empty).ok, "save unoccupied carrier");
  for (auto mode : {Mode::kReplaceWithInternalPath, Mode::kHideSegment, Mode::kPassThrough, Mode::kAddInternalPath}) {
    WIRE_TEST_EXPECT(verify(mode, false), "check saved interaction mode");
    WIRE_TEST_EXPECT(state.DeserializeAuthoritative(empty).ok, "restore unoccupied carrier");
  }
  WIRE_TEST_EXPECT(verify(Mode::kReplaceWithInternalPath, true), "pathless replacement");
  return true;
}

namespace {

constexpr ModelAssemblyTemplateId row_id = 9110;
constexpr ModelAssemblyTemplateId lv_eye_id = 9111;
constexpr ModelAssemblyTemplateId lv_row_id = 9112;

bool install_full_fittings(CoreState& state, PoleTypeId pole_type_id) {
  auto eye = rigid_part(eye_id, "eye", {{"wire", {0, 0, 0.18}}});
  eye.wire_socket = AssemblySocketRef{1, "wire"};
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(eye).ok, "install HV endpoint");
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(line_part(inline_id, "bead")).ok, "install bead");
  auto peak = rigid_part(support_id, "peak", {{"peak_tip", {0, 0, 0}}});
  peak.parts.front().fit_mode = ModelFitMode::kUnitPoleHeight;
  peak.parts.front().local_transform.position.z = 1;
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(peak).ok, "install pole visual");
  const auto hv_row = state.RegisterModelAssemblyTemplate(
      pole_device("front", 0.6, rigid_part(row_id, "hv_row", {{"connect_hv_0", {0, 0, 0.1}}})));
  WIRE_TEST_EXPECT(hv_row.ok, hv_row.error);
  auto lv_eye = rigid_part(lv_eye_id, "lv_eye", {{"wire", {0, 0, 0.1}}});
  lv_eye.wire_socket = AssemblySocketRef{1, "wire"};
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(lv_eye).ok, "install LV endpoint");
  const auto lv_row = state.RegisterModelAssemblyTemplate(
      pole_device("shaft", 0.6, rigid_part(lv_row_id, "lv_row", {{"connect_lv_0", {0, 0, 0.06}}})));
  WIRE_TEST_EXPECT(lv_row.ok, lv_row.error);

  auto pole = state.view().pole_types().at(pole_type_id);
  pole.pole_visual_assembly_id = support_id;
  WIRE_TEST_EXPECT(state.UpdatePoleTypeDefinition(pole).ok, "assign pole visual");

  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.endpoint_fixture_assembly_id = eye_id;
  hv.row_fixture_assembly_id = row_id;
  hv.inline_assembly_id = inline_id;
  hv.inline_min_span_m = 4;
  hv.inline_fraction = 0.35;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "assign HV fittings");
  auto lv = state.view().bundle_templates().at(kDefaultLowVoltageBundleTemplateId);
  lv.endpoint_fixture_assembly_id = lv_eye_id;
  lv.row_fixture_assembly_id = lv_row_id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(lv).ok, "assign LV fittings");
  return true;
}

// A generate also leaves endpoint fittings on ports that ended up carrying no
// Span, which a derivation from the saved state alone does not produce. That
// predates keeping the cache per pole, so the comparison sets those aside and
// holds everything else to what deriving every pole would say.
bool wireless_port_instance(const CoreState& state, const VisualModelInstance& instance) {
  constexpr std::string_view prefix = "port:";
  if (!instance.stable_key.starts_with(prefix)) {
    return false;
  }
  const std::string tail = instance.stable_key.substr(prefix.size());
  const ObjectId port_id = static_cast<ObjectId>(std::stoull(tail.substr(0, tail.find(':'))));
  return std::ranges::none_of(state.view().spans().items(), [&](const Span& span) {
    return span.port_a_id == port_id || span.port_b_id == port_id;
  });
}

std::vector<VisualModelInstance> wired_instances(const CoreState& state,
                                                 const EditRows<VisualModelInstance>& all) {
  std::vector<VisualModelInstance> out{};
  for (const VisualModelInstance& instance : all) {
    if (!wireless_port_instance(state, instance)) out.push_back(instance);
  }
  return out;
}

bool models_match_full_rebuild(const CoreState& state, std::string* why) {
  const auto plan = generation::backbone::fixture_placement_plan_from_cache(state);
  if (!plan.ok) {
    *why = "full rebuild plan failed: " + plan.error;
    return false;
  }
  const auto rebuilt = generation::backbone::materialize_model_assemblies(state, plan.value);
  if (!rebuilt.ok) {
    *why = "full rebuild failed: " + rebuilt.error;
    return false;
  }
  const VisualModelInstanceCache& kept = state.view().visual_model_instances();
  const std::vector<VisualModelInstance> kept_wired = wired_instances(state, kept.instances);
  const std::vector<VisualModelInstance> rebuilt_wired =
      wired_instances(state, rebuilt.value.instances);
  if (kept_wired.size() != rebuilt_wired.size()) {
    std::ostringstream text;
    text << "instance count " << kept_wired.size() << " against a rebuild's "
         << rebuilt_wired.size();
    std::set<std::string> rebuilt_keys{};
    for (const auto& instance : rebuilt_wired) rebuilt_keys.insert(instance.stable_key);
    std::set<std::string> kept_keys{};
    for (const auto& instance : kept_wired) kept_keys.insert(instance.stable_key);
    for (const auto& key : kept_keys) if (!rebuilt_keys.contains(key)) text << " extra=" << key;
    for (const auto& key : rebuilt_keys) if (!kept_keys.contains(key)) text << " missing=" << key;
    *why = text.str();
    return false;
  }
  for (std::size_t i = 0; i < kept_wired.size(); ++i) {
    if (!(kept_wired[i] == rebuilt_wired[i])) {
      *why = "instance differs at " + kept_wired[i].stable_key + " against " +
             rebuilt_wired[i].stable_key;
      return false;
    }
  }
  if (kept.pole_decorations.size() != rebuilt.value.pole_decorations.size()) {
    *why = "decoration count differs";
    return false;
  }
  for (const auto& [pole_id, decorations] : rebuilt.value.pole_decorations) {
    const auto it = kept.pole_decorations.find(pole_id);
    if (it == kept.pole_decorations.end() ||
        !std::ranges::equal(it->second, decorations, {}, &city::wire::PoleDecorationPlacement::assembly_id,
                            &city::wire::PoleDecorationPlacement::assembly_id)) {
      *why = "decoration differs on pole " + std::to_string(pole_id);
      return false;
    }
  }
  return true;
}

} // namespace

bool C907_scoped_model_instances_match_a_full_rebuild() {
  CoreState state;
  auto spec = hv_poly3_req(state);
  spec.path.polyline = {{0, 0, 0}, {30, 0, 0}, {60, 0, 0}, {90, 6, 0}};
  helpers::add_backbone_bundle(spec, BundleKind::kLowVoltage);
  WIRE_TEST_EXPECT(install_full_fittings(state, spec.pole_type_id), "install fittings");

  std::string why{};
  const auto first = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(first.ok, first.error);
  WIRE_TEST_EXPECT_PRESENCE(!state.view().visual_model_instances().instances.empty(),
                            "the route placed no models to compare");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  // A pole far from the next edit keeps the models the first route gave it.
  const ObjectId far_pole = first.value.generated_pole_ids.front();
  std::vector<VisualModelInstance> far_before{};
  for (const VisualModelInstance& instance : state.view().visual_model_instances().instances) {
    if (instance.owner_pole_id == far_pole) far_before.push_back(instance);
  }
  WIRE_TEST_EXPECT_PRESENCE(!far_before.empty(), "the far pole carries no models");

  const ObjectId middle = first.value.generated_pole_ids[1];
  const Pole* middle_pole = state.view().poles().find(middle);
  WIRE_TEST_EXPECT(middle_pole != nullptr, "middle pole missing");
  const auto branch = state.GenerateFromBackboneSpec(
      hv_branch_req(state, middle, middle_pole->world_transform.position));
  WIRE_TEST_EXPECT(branch.ok, branch.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  std::vector<VisualModelInstance> far_after{};
  for (const VisualModelInstance& instance : state.view().visual_model_instances().instances) {
    if (instance.owner_pole_id == far_pole) far_after.push_back(instance);
  }
  WIRE_TEST_EXPECT_DIFFERENTIAL(far_after == far_before,
                                "an edit elsewhere rewrote an untouched pole's models");

  // Retiring a bundle strips rows from every pole it ran along, which is the
  // removal the models have to follow without a rebuild of the whole world.
  ObjectId low_voltage = kInvalidObjectId;
  for (const Bundle& bundle : state.view().bundles().items()) {
    if (bundle.bundle_template_id == kDefaultLowVoltageBundleTemplateId) {
      low_voltage = bundle.id;
      break;
    }
  }
  WIRE_TEST_EXPECT(low_voltage != kInvalidObjectId, "the route placed no low voltage bundle");
  const auto retired = state.RetireBackboneBundle(low_voltage);
  WIRE_TEST_EXPECT(retired.ok, retired.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  const ObjectId moved = first.value.generated_pole_ids[2];
  const Pole* moved_pole = state.view().poles().find(moved);
  WIRE_TEST_EXPECT(moved_pole != nullptr, "moved pole missing");
  Transformd shifted = moved_pole->world_transform;
  shifted.position.y += 2.5;
  WIRE_TEST_EXPECT(state.MovePole(moved, shifted).ok, "move a pole");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  WIRE_TEST_EXPECT(state.SetPoleTilt(middle, 4.0).ok, "tilt a pole");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  // Every command that moves what a pole carries has to leave the same answer,
  // because a pole outside the next edit is no longer rebuilt by it.
  const auto yawed = state.SetPoleManualYawOverride(middle, 18.0);
  WIRE_TEST_EXPECT(yawed.ok, yawed.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  const auto flipped = state.SetPoleFlip180(middle, true);
  WIRE_TEST_EXPECT(flipped.ok, flipped.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  const auto cleared = state.ClearPoleOrientationOverride(middle);
  WIRE_TEST_EXPECT(cleared.ok, cleared.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  ObjectId lowered_span = kInvalidObjectId;
  for (const Span& span : state.view().spans().items()) {
    const Port* a = state.view().ports().find(span.port_a_id);
    if (a != nullptr && a->owner_pole_id == middle) {
      lowered_span = span.id;
      break;
    }
  }
  if (lowered_span != kInvalidObjectId) {
    const auto lowered = state.SetSpanBranchDownOffsetOverride(lowered_span, 0.6);
    WIRE_TEST_EXPECT(lowered.ok, lowered.error);
    WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
    const auto restored = state.ClearSpanBranchDownOffsetOverride(lowered_span);
    WIRE_TEST_EXPECT(restored.ok, restored.error);
    WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  }

  const std::vector<ObjectId>& branch_spans = branch.value.generated_span_ids;
  WIRE_TEST_EXPECT(!branch_spans.empty(), "branch produced no span");
  const auto deleted_span = state.DeleteSpan(branch_spans.front());
  WIRE_TEST_EXPECT(deleted_span.ok, deleted_span.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  std::vector<ObjectId> spans_on_moved{};
  for (const Span& span : state.view().spans().items()) {
    const Port* a = state.view().ports().find(span.port_a_id);
    const Port* b = state.view().ports().find(span.port_b_id);
    if ((a != nullptr && a->owner_pole_id == moved) || (b != nullptr && b->owner_pole_id == moved)) {
      spans_on_moved.push_back(span.id);
    }
  }
  for (ObjectId span_id : spans_on_moved) {
    const auto dropped = state.DeleteSpan(span_id);
    WIRE_TEST_EXPECT(dropped.ok, dropped.error);
  }
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  const auto deleted_pole = state.DeletePole(moved);
  WIRE_TEST_EXPECT(deleted_pole.ok, deleted_pole.error);
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT_PRESENCE(
      std::ranges::none_of(state.view().visual_model_instances().instances,
                           [&](const VisualModelInstance& instance) {
                             return instance.owner_pole_id == moved;
                           }),
      "a deleted pole kept its models");
  return true;
}

bool C908_placement_cost_does_not_follow_the_world_size() {
  CoreState state;
  auto seed = hv_poly3_req(state);
  seed.path.polyline = {{0, 0, 0}, {30, 0, 0}};
  helpers::add_backbone_bundle(seed, BundleKind::kLowVoltage);
  WIRE_TEST_EXPECT(install_full_fittings(state, seed.pole_type_id), "install fittings");

  // Each step hangs one more pole off the last one, so the route grows while
  // every placement stays the same shape.
  double x = 0.0;
  ObjectId tail = kInvalidObjectId;
  const auto extend = [&]() -> std::string {
    auto step = seed;
    step.path.polyline = {{x, 0, 0}, {x + 30, 0, 0}};
    step.path.node_specs.clear();
    if (tail != kInvalidObjectId) {
      step.path.node_specs.push_back(pole_spec(0, tail));
    }
    const auto placed = state.GenerateFromBackboneSpec(step);
    if (!placed.ok) return placed.error;
    if (placed.value.generated_pole_ids.empty()) return "a step placed no pole";
    tail = placed.value.generated_pole_ids.back();
    x += 30.0;
    return {};
  };

  const auto visits_of_one_step = [&]() -> std::size_t {
    instrumentation::reset();
    const std::string failed = extend();
    if (!failed.empty()) return 0;
    return instrumentation::snapshot().row_binding_visit_count;
  };

  for (int step = 0; step < 4; ++step) {
    const std::string failed = extend();
    WIRE_TEST_EXPECT(failed.empty(), failed);
  }
  const std::size_t early = visits_of_one_step();
  WIRE_TEST_EXPECT(early > 0, "the probe measured no row work at all");
  const std::size_t early_bindings = state.view().backbone().port_bindings.size();

  for (int step = 0; step < 12; ++step) {
    const std::string failed = extend();
    WIRE_TEST_EXPECT(failed.empty(), failed);
  }
  const std::size_t late = visits_of_one_step();
  const std::size_t late_bindings = state.view().backbone().port_bindings.size();

  WIRE_TEST_EXPECT_PRESENCE(late_bindings > early_bindings * 2,
                            "the route did not grow enough to tell the two apart");
  // Without these the row reads a placement makes would not be measured at all.
  WIRE_TEST_EXPECT_PRESENCE(!state.view().backbone().row_continuities.empty(),
                            "the route joined no row across its poles");
  WIRE_TEST_EXPECT_ORACLE(late == early,
                          "a placement read " + std::to_string(late) +
                              " row bindings in a world of " + std::to_string(late_bindings) +
                              " against " + std::to_string(early) + " in a world of " +
                              std::to_string(early_bindings));
  return true;
}

bool C919_an_edit_reads_no_more_of_the_world_as_it_grows() {
  CoreState state;
  auto seed = hv_poly3_req(state);
  seed.path.polyline = {{0, 0, 0}, {30, 0, 0}};
  helpers::add_backbone_bundle(seed, BundleKind::kLowVoltage);
  WIRE_TEST_EXPECT(install_full_fittings(state, seed.pole_type_id), "install fittings");

  double x = 0.0;
  ObjectId tail = kInvalidObjectId;
  const auto extend = [&]() -> std::string {
    auto step = seed;
    step.path.polyline = {{x, 0, 0}, {x + 30, 0, 0}};
    step.path.node_specs.clear();
    if (tail != kInvalidObjectId) {
      step.path.node_specs.push_back(pole_spec(0, tail));
    }
    const auto placed = state.GenerateFromBackboneSpec(step);
    if (!placed.ok) return placed.error;
    if (placed.value.generated_pole_ids.empty()) return "a step placed no pole";
    tail = placed.value.generated_pole_ids.back();
    x += 30.0;
    return {};
  };

  // What one edit reads of the saved graph and of the kept layouts, counted
  // where a whole container is walked.
  const auto scan_of_one_step = [&]() -> std::size_t {
    instrumentation::reset();
    const std::string failed = extend();
    if (!failed.empty()) return static_cast<std::size_t>(-1);
    return instrumentation::snapshot().graph_scan_visit_count;
  };

  for (int step = 0; step < 4; ++step) {
    const std::string failed = extend();
    WIRE_TEST_EXPECT(failed.empty(), failed);
  }
  const std::size_t early = scan_of_one_step();
  const std::size_t early_spans = state.view().spans().size();

  for (int step = 0; step < 12; ++step) {
    const std::string failed = extend();
    WIRE_TEST_EXPECT(failed.empty(), failed);
  }
  const std::size_t late = scan_of_one_step();
  const std::size_t late_spans = state.view().spans().size();

  WIRE_TEST_EXPECT_PRESENCE(late_spans > early_spans * 2,
                            "the route did not grow enough to tell the two apart");
  WIRE_TEST_EXPECT_ORACLE(late == early,
                          "an edit walked " + std::to_string(late) +
                              " kept records in a world of " + std::to_string(late_spans) +
                              " spans against " + std::to_string(early) + " in a world of " +
                              std::to_string(early_spans));
  return true;
}

bool C927_poles_wear_only_the_hardware_their_lines_need() {
  const auto worn = [](double lateral_m, bool with_hv, std::map<std::string, int>* out) {
    CoreState state;
    auto spec = line_req(state);
    spec.path.polyline = {{0, 0, 0}, {25, 0, 0}};
    WIRE_TEST_EXPECT(install_full_fittings(state, spec.pole_type_id), "install fittings");
    auto settings = state.view().variation_settings();
    settings.enabled = false;
    WIRE_TEST_EXPECT(state.UpdateVariationSettings(settings).ok, "keep every line where it was asked for");
    auto row = rigid_part(9120, "arm", {{"endpoint_mount", {0, 0, 0.05}}});
    row.parts.front().fit_mode = ModelFitMode::kPoleArm;
    row.parts.push_back({2, "bracket", 1, {}, ModelFitMode::kPoleShaft, {{"endpoint_mount", {0, 0.05, 0}}}});
    row.endpoint_mount_socket = AssemblySocketRef{1, "endpoint_mount"};
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(row).ok, "register the row");
    auto lv = state.view().bundle_templates().at(kDefaultLowVoltageBundleTemplateId);
    lv.row_fixture_assembly_id = row.id;
    WIRE_TEST_EXPECT(state.UpdateBundleTemplate(lv).ok, "assign the row");
    spec.bundles = {{lv.id, 1, lv.default_layer, 1, true, 8.6, lateral_m, 0.2}};
    if (with_hv) add_backbone_bundle(spec, BundleKind::kHighVoltage);
    const auto made = state.GenerateFromBackboneSpec(spec);
    WIRE_TEST_EXPECT(made.ok, made.error);
    WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
    for (const auto& instance : state.view().visual_model_instances().instances) ++(*out)[instance.model_key];
    return true;
  };
  std::map<std::string, int> near_shaft;
  std::map<std::string, int> far_out;
  WIRE_TEST_EXPECT(worn(0.12, false, &near_shaft), "a line close to the pole");
  WIRE_TEST_EXPECT(worn(0.50, true, &far_out), "a line out on an arm");
  WIRE_TEST_EXPECT_PRESENCE(near_shaft["lv_eye"] == 2 && far_out["lv_eye"] == 2, "a line lost its holder");
  WIRE_TEST_EXPECT_ORACLE(near_shaft["bracket"] == 2 && near_shaft["arm"] == 0,
                          "a line the shaft can hold was given an arm");
  WIRE_TEST_EXPECT_ORACLE(far_out["bracket"] == 0 && far_out["arm"] == 2, "a line out of reach was given a bracket");
  WIRE_TEST_EXPECT_ORACLE(near_shaft["peak"] == 0 && far_out["peak"] == 2,
                          "the peak fitting does not follow the ground wire");
  return true;
}

bool C928_midair_branches_are_joined_to_their_line_not_to_each_other() {
  CoreState state;
  auto joint = branch_clamp();
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(joint).ok, "register the joint");
  auto lv = state.view().bundle_templates().at(kDefaultLowVoltageBundleTemplateId);
  lv.tap_assembly_id = joint.id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(lv).ok, "assign the joint");
  auto spec = line_req(state);
  spec.path.polyline = {{0, 0, 0}, {30, 0, 0}};
  WIRE_TEST_EXPECT(state.GenerateFromBackboneSpec(spec).ok, "draw the carrying line");
  PickResult pick{};
  pick.hit_kind = PickHitKind::kSegment;
  pick.hit_id = state.view().spans().items().front().id;
  pick.hit_pos_world = {15, 0, 0};
  ResolveBranchPickOptions options{};
  options.selected_bundle_template_ids = {lv.id};
  std::set<ObjectId> branches;
  for (const double side : {18.0, -18.0}) {
    const auto picked = state.ResolveBranchPick(pick, options);
    WIRE_TEST_EXPECT(picked.ok, picked.error);
    auto branch = spec;
    branch.path.polyline = {picked.value.position, {15, side, 0}};
    BackboneInputSpec::NodeSpec source{};
    source.point_index = 0;
    source.support_kind = picked.value.support_kind;
    source.node_id = picked.value.resolved_node_id;
    branch.path.node_specs = {source};
    const auto made = state.GenerateFromBackboneSpec(branch);
    WIRE_TEST_EXPECT(made.ok, made.error);
    branches.insert(made.value.generated_span_ids.begin(), made.value.generated_span_ids.end());
  }
  const auto& live = state.view().visual_curve_parts().parts;
  WIRE_TEST_EXPECT_ORACLE(select(live, Kind::kNodePatch).empty(), "two branches were joined to each other in midair");
  std::size_t joined = 0;
  for (const auto& lead : select(live, Kind::kLead)) {
    if (!branches.contains(lead.source_span_id)) continue;
    WIRE_TEST_EXPECT_ORACLE(lead.fittings.size() == 1 && sets_out_inside(lead, lead.fittings.front()),
                            "a branch meets its line without a joint");
    ++joined;
  }
  WIRE_TEST_EXPECT_PRESENCE(branches.size() >= 2 && joined == branches.size(), "a branch has no takeoff");
  return true;
}

bool C921_poles_draw_one_device_for_each_space() {
  CoreState state;
  auto spec = line_req(state);
  spec.bundles.clear();
  add_backbone_bundle(spec, BundleKind::kHighVoltage);
  add_backbone_bundle(spec, BundleKind::kLowVoltage);
  constexpr int pole_count = 240;
  spec.path.polyline.clear();
  for (int i = 0; i < pole_count; ++i) spec.path.polyline.push_back({30.0 * i, 0.0, 0.0});

  auto row = rigid_part(support_id, "row", {{"endpoint_mount", {0, 0, 0.05}}, {"lead_hv_0", {0.23, -0.31, 0.10}}});
  row.endpoint_mount_socket = AssemblySocketRef{1, "endpoint_mount"};
  const std::vector<ModelAssemblyTemplate> devices{
      pole_device("front", 0.5, rigid_part(8100, "common_front", {{"connect_hv_0", {0.4, 0.0, 8.0}}})),
      pole_device("front", 0.2, rigid_part(8101, "rare_front", {{"connect_hv_0", {0.4, 0.0, 8.0}}})),
      pole_device("shaft", 0.2, rigid_part(8102, "rare_shaft", {{"connect_lv_0", {0.4, 0.0, 5.0}}})),
      pole_device("shaft", 0.5, rigid_part(8103, "common_shaft", {{"connect_lv_0", {0.4, 0.0, 5.0}}})),
      pole_device("skin", 0.4, rigid_part(8104, "plate", {})),
      pole_device("eaves", 1.0, rigid_part(8105, "half_served", {{"connect_lv_0", {0.4, 0.0, 4.0}},
                                                                 {"connect_optical_0", {0.4, 0.0, 4.0}}})),
  };
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(row).ok, "register the row");
  for (const auto& device : devices) {
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(device).ok, "register a device");
  }
  auto hv = state.view().bundle_templates().at(kDefaultHighVoltageBundleTemplateId);
  hv.row_fixture_assembly_id = row.id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(hv).ok, "assign the row");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);

  std::map<std::string, int> seen;
  std::set<std::string> dressings;
  for (const ObjectId pole_id : generated.value.generated_pole_ids) {
    std::map<std::string, std::string> held;
    bool lead_support = false;
    for (const auto& instance : state.view().visual_model_instances().instances) {
      if (instance.owner_pole_id != pole_id) continue;
      lead_support |= instance.model_key == "row";
      if (!instance.stable_key.starts_with("pole-decoration:")) continue;
      const auto device = std::ranges::find_if(devices, [&](const ModelAssemblyTemplate& candidate) {
        return candidate.parts.front().model_key == instance.model_key;
      });
      WIRE_TEST_EXPECT_ORACLE(held.emplace(device->pole_space, instance.model_key).second,
                              "two devices took the same space on a pole");
      ++seen[instance.model_key];
    }
    WIRE_TEST_EXPECT_ORACLE(lead_support == held.contains("front"), "a lead support stands without a lead to carry");
    dressings.insert(held["front"] + "/" + held["shaft"] + "/" + held["skin"]);
  }
  WIRE_TEST_EXPECT_PRESENCE(dressings.size() == 18, "the poles do not show every pairing of devices");
  for (const auto& device : devices) {
    const double expected = device.pole_space == "eaves" ? 0.0 : device.pole_share * pole_count;
    WIRE_TEST_EXPECT_ORACLE(std::abs(seen[device.parts.front().model_key] - expected) <= 0.12 * pole_count,
                            device.parts.front().model_key + " is not carried by its share of the poles");
  }
  std::string why{};
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT(state.MovePole(generated.value.generated_pole_ids[7],
                                  [&] {
                                    auto root = state.view().poles().find(generated.value.generated_pole_ids[7])->world_transform;
                                    root.position.y += 1.5;
                                    return root;
                                  }()).ok, "move a pole");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  return true;
}

bool C939_a_lead_is_the_cable_the_device_brings() {
  CoreState state;
  auto spec = hv_poly3_req(state);
  spec.bundles.clear();
  add_backbone_bundle(spec, BundleKind::kLowVoltage);
  add_backbone_bundle(spec, BundleKind::kLowVoltage);
  constexpr Vec3d own{0.4, -0.1, 6.0};
  constexpr Vec3d plain{0.4, 0.1, 6.0};
  constexpr double own_radius_m = 0.0031;
  constexpr std::uint32_t own_rgba = 0x123456FFu;
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(pole_device("front", 1.0,
      rigid_part(device_id, "device", {{"connect_lv_0", own, {1, 0, 0}, own_radius_m, own_rgba},
                                       {"connect_lv_1", plain}}))).ok, "register a device");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  const auto& all = state.view().visual_curve_parts().parts;
  const auto bodies = select(all, Kind::kEdgeBody, Detail::kNone);
  int carried = 0;
  int plain_leads = 0;
  for (const auto& device : state.view().visual_model_instances().instances) {
    if (device.model_key != "device") continue;
    for (const auto& lead : select(all, Kind::kSupplemental, Detail::kLocalDecoration)) {
      if (almost_equal(lead.samples.back(), socket_world(device, own))) {
        ++carried;
        WIRE_TEST_EXPECT_ORACLE(lead.wire_radius_m == own_radius_m && lead.color_rgba == own_rgba,
                                "a lead changed its gauge where it met the device's cable");
      } else if (almost_equal(lead.samples.back(), socket_world(device, plain))) {
        ++plain_leads;
        const auto line = std::ranges::find(bodies, lead.source_span_id, &VisualCurvePart::source_span_id);
        WIRE_TEST_EXPECT_ORACLE(line != bodies.end() && lead.wire_radius_m == line->wire_radius_m &&
                                lead.color_rgba == line->color_rgba, "a lead without a cable to meet left its line's");
      }
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(carried > 0 && plain_leads == carried, "the device was not joined to both lines");
  return true;
}

// The table in docs/wire/pole_fittings.md.
bool C962_surroundings_weigh_what_a_pole_carries() {
  CoreState state;
  state.EnableHistory();
  constexpr ModelAssemblyTemplateId kLamp = 8100;
  constexpr ModelAssemblyTemplateId kRack = 8101;
  constexpr ModelAssemblyTemplateId kPoster = 8102;
  for (const auto& device : {pole_device("side", 0.2, rigid_part(kLamp, "lamp", {})),
                             pole_device("side", 0.3, rigid_part(kRack, "rack", {{"connect_hv_0", {0.4, 0.0, 8.0}}})),
                             pole_device("low", 0.5, rigid_part(kPoster, "poster", {}))}) {
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(device).ok, "register a device");
  }
  auto spec = hv_poly3_req(state);
  spec.path.polyline.clear();
  for (int i = 0; i < 120; ++i) spec.path.polyline.push_back({30.0 * i, 0.0, 0.0});
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  const std::vector<ObjectId> poles = generated.value.generated_pole_ids;
  const auto carried = [&] {
    std::map<std::string, std::set<ObjectId>> out{{"lamp", {}}, {"rack", {}}, {"poster", {}}};
    for (const auto& instance : state.view().visual_model_instances().instances)
      if (const auto found = out.find(instance.model_key); found != out.end()) found->second.insert(instance.owner_pole_id);
    return out;
  };
  const auto around = [&](double lamp, double poster, std::size_t from, std::size_t to) {
    std::vector<PoleSurroundings> all{};
    for (std::size_t at = from; at < to; ++at) all.push_back({poles[at], {{kLamp, lamp}, {kRack, 0.0}, {kPoster, poster}}});
    return all;
  };
  const auto before = carried();
  const std::size_t depth = state.undo_depth();
  std::string why{};

  (void)state.take_visual_part_update();
  const auto bare = state.SetPoleSurroundings(around(1.0, 0.0, 0, 60));
  WIRE_TEST_EXPECT(bare.ok, bare.error);
  auto now = carried();
  WIRE_TEST_EXPECT_ORACLE(now["lamp"] == before.at("lamp") && now["rack"] == before.at("rack"),
                          "taking the posters down changed something else");
  std::set<ObjectId> left_up = before.at("poster");
  for (std::size_t at = 0; at < 60; ++at) left_up.erase(poles[at]);
  WIRE_TEST_EXPECT_ORACLE(now["poster"] == left_up, "a poster stays where there is none, or went elsewhere");
  WIRE_TEST_EXPECT_ORACLE(bare.value.size() == before.at("poster").size() - left_up.size(), "it does not tell which poles changed");
  const auto told = state.take_visual_part_update();
  WIRE_TEST_EXPECT_ORACLE(!told.whole_models && told.models_removed.size() >= bare.value.size(), "the viewer reads every model again");
  WIRE_TEST_EXPECT_ORACLE(state.SetPoleSurroundings(around(1.0, 0.0, 0, 60)).value.empty(), "the same again changed a pole");

  WIRE_TEST_EXPECT(state.SetPoleSurroundings(around(3.0, 1.0, 0, poles.size())).ok, "light the street");
  const auto read_whole = [] { return instrumentation::snapshot().graph_scan_visit_count; };
  const std::size_t read_before = read_whole();
  WIRE_TEST_EXPECT(state.SetPoleSurroundings(around(3.0, 1.0, 3, poles.size())).ok, "forget three poles");
  WIRE_TEST_EXPECT(state.SetPoleSurroundings(around(3.0, 1.0, 0, poles.size())).ok, "light them again");
  WIRE_TEST_EXPECT_ORACLE(read_whole() == read_before, "three poles had every model of the town put in order");
  now = carried();
  WIRE_TEST_EXPECT_ORACLE(now["rack"] == before.at("rack") && now["poster"] == before.at("poster"), "the lamps moved something else");
  WIRE_TEST_EXPECT_ORACLE(std::ranges::includes(now["lamp"], before.at("lamp")), "a lamp went out where there should be more");
  WIRE_TEST_EXPECT_ORACLE(std::abs(static_cast<double>(now["lamp"].size()) / static_cast<double>(poles.size()) - 0.6) < 0.12,
                          "the lamps are not three times as many");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  WIRE_TEST_EXPECT_ORACLE(state.undo_depth() == depth, "the surroundings made a step of their own");
  WIRE_TEST_EXPECT(state.SetPoleTilt(poles[1], 3.0).ok, "tilt a pole");
  WIRE_TEST_EXPECT(state.SetPoleSurroundings({}).ok, "forget the surroundings");
  WIRE_TEST_EXPECT_ORACLE(carried() == before, "a pole did not go back to its own share");
  WIRE_TEST_EXPECT(state.UndoLastEdit().ok, "undo the tilt");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT(state.SetPoleSurroundings({}).ok, "forget them again");
  WIRE_TEST_EXPECT_ORACLE(carried() == before, "an undo keeps surroundings that are gone");
  WIRE_TEST_EXPECT(state.RedoLastEdit().ok, "redo the tilt");
  WIRE_TEST_EXPECT_ORACLE(state.take_visual_part_update().whole_models, "the viewer keeps models of another time");
  WIRE_TEST_EXPECT(!state.SetPoleSurroundings({{poles[0], {{kLamp, -1.0}}}}).ok, "less than none of a device was taken");
  return true;
}

bool C940_some_poles_are_crowded_and_some_are_bare() {
  CoreState state;
  constexpr int kSpaces = 5;
  constexpr double kShare = 0.6;
  for (int space = 0; space < kSpaces; ++space) {
    const std::string name = "space" + std::to_string(space);
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(
        pole_device(name, kShare, rigid_part(8100 + static_cast<ModelAssemblyTemplateId>(space), name, {}))).ok,
        "register a device");
  }
  auto spec = hv_poly3_req(state);
  spec.path.polyline.clear();
  for (int i = 0; i < 120; ++i) spec.path.polyline.push_back({30.0 * i, 0.0, 0.0});
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  std::map<ObjectId, int> carried;
  for (const ObjectId pole_id : generated.value.generated_pole_ids) carried[pole_id] = 0;
  for (const auto& instance : state.view().visual_model_instances().instances) {
    if (instance.model_key.starts_with("space")) ++carried[instance.owner_pole_id];
  }
  WIRE_TEST_EXPECT_PRESENCE(carried.size() > 100, "too few poles to tell");
  const double poles = static_cast<double>(carried.size());
  double mean = 0.0;
  for (const auto& [at, count] : carried) mean += count / poles;
  double variance = 0.0;
  for (const auto& [at, count] : carried) variance += (count - mean) * (count - mean) / poles;
  WIRE_TEST_EXPECT_ORACLE(std::abs(mean / kSpaces - kShare) < 0.08, "crowding changed how many devices there are");
  const double on_their_own = kSpaces * kShare * (1.0 - kShare);
  WIRE_TEST_EXPECT_ORACLE(variance > 1.4 * on_their_own, "every pole carries about as much as the next");
  return true;
}

bool C953_a_sign_faces_along_the_street() {
  CoreState state;
  WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(pole_device("low", 1.0, rigid_part(device_id, "sign", {}))).ok,
                   "register a sign");
  auto spec = hv_poly3_req(state);
  auto& path = spec.path.polyline;
  // Across a street first, then straight on, a slight bend and a square corner.
  path = {{-8, -6, 0}, {0, 0, 0}, {30, 0, 0}, {60, 0, 0}, {88, 11, 0}, {116, 22, 0}, {105, 50, 0}, {94, 78, 0}, {83, 106, 0}};
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  const auto turned_from = [](double yaw_deg, const Vec3d& way) {
    return std::abs(std::remainder(yaw_deg + 90.0 - std::atan2(way.y, way.x) * 180.0 / std::numbers::pi, 180.0));
  };
  int signs = 0;
  for (const auto& instance : state.view().visual_model_instances().instances) {
    if (instance.model_key != "sign") continue;
    ++signs;
    const auto& at = instance.world_transform.position;
    const auto pole = std::ranges::find_if(path, [&](const Vec3d& p) { return std::hypot(p.x - at.x, p.y - at.y) < 1.0; });
    WIRE_TEST_EXPECT(pole != path.end(), "a sign away from the poles");
    std::vector<Vec3d> ways;
    if (pole != path.begin()) ways.push_back(*pole - *(pole - 1));
    if (pole + 1 != path.end()) ways.push_back(*(pole + 1) - *pole);
    double longest_m = 0.0;
    for (const Vec3d& way : ways) longest_m = std::max(longest_m, std::hypot(way.x, way.y));
    double off = 180.0;
    for (const Vec3d& way : ways) {
      if (std::hypot(way.x, way.y) < 0.9 * longest_m) continue;
      off = std::min(off, turned_from(instance.world_transform.rotation_euler_deg.z, way));
    }
    WIRE_TEST_EXPECT_ORACLE(off < 5.0, "a sign faces " + std::to_string(off) + " degrees away from the long lines of its pole");
  }
  WIRE_TEST_EXPECT_PRESENCE(signs == static_cast<int>(path.size()), "poles without a sign");
  return true;
}

bool C941_a_lead_bends_as_a_cable_can() {
  CoreState state;
  auto spec = hv_poly3_req(state);
  spec.bundles.clear();
  std::vector<ModelAssemblySocket> sockets;
  for (int i = 0; i < 4; ++i) {
    add_backbone_bundle(spec, BundleKind::kLowVoltage);
    spec.bundles.back().placement_explicit = true;
    spec.bundles.back().height_m = 7.0;
    spec.bundles.back().spacing_m = 0.3;
    const double turn = std::numbers::pi * (0.5 * i + 0.1);
    sockets.push_back({"connect_lv_" + std::to_string(i),
                       {0.19 * std::cos(turn), 0.19 * std::sin(turn), 6.5 - 0.2 * i},
                       // A device's own cable runs down and away, so its line upwards points into the pole.
                       {-0.25 * std::cos(turn), -0.25 * std::sin(turn), 0.97}});
  }
  for (const auto& assembly : {branch_clamp(), pole_device("front", 1.0, rigid_part(device_id, "device", sockets))}) {
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(assembly).ok, "register the parts");
  }
  auto lv = state.view().bundle_templates().at(kDefaultLowVoltageBundleTemplateId);
  lv.tap_assembly_id = clamp_id;
  WIRE_TEST_EXPECT(state.UpdateBundleTemplate(lv).ok, "tap with a clamp");
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  std::size_t leads = 0;
  std::size_t roomy = 0;
  for (const auto& lead : select(state.view().visual_curve_parts().parts, Kind::kSupplemental, Detail::kLocalDecoration)) {
    ++leads;
    const auto device = std::ranges::find_if(state.view().visual_model_instances().instances, [&](const auto& placed) {
      return placed.model_key == "device" && std::ranges::any_of(sockets, [&](const auto& socket) {
        return almost_equal(lead.samples.back(), socket_world(placed, socket.local_position));
      });
    });
    WIRE_TEST_EXPECT(device != state.view().visual_model_instances().instances.end(), "a lead ends at no socket");
    const Pole* pole = state.view().poles().find(device->owner_pole_id);
    WIRE_TEST_EXPECT(pole != nullptr, "a device without a pole");
    const Vec3d foot = pole->world_transform.position;
    const Vec3d up = BuildPoleFrame(pole->world_transform, 0).up;
    const auto off_shaft = [&](const Vec3d& p) {
      const double height = Dot(p - foot, up);
      return Length((p - foot) - ScaleVec(up, height)) - state.view().pole_radius_at_height_m(*pole, height);
    };
    // Right under its line there is no room for a wide bend, only for one without corners.
    const bool has_room = Length(lead.samples.back() - lead.samples.front()) > 0.7;
    roomy += has_room;
    // The first two points lie in the clamp, which turns the cable itself.
    for (std::size_t i = 2; i + 1 < lead.samples.size(); ++i) {
      const Vec3d in = lead.samples[i] - lead.samples[i - 1];
      const Vec3d out = lead.samples[i + 1] - lead.samples[i];
      const double turn = std::acos(std::clamp(Dot(in, out) / (Length(in) * Length(out)), -1.0, 1.0));
      WIRE_TEST_EXPECT_ORACLE(turn < 0.3, "a lead has a corner of " + std::to_string(turn) + " rad");
      WIRE_TEST_EXPECT_ORACLE(!has_room || turn < 0.05 || 0.5 * (Length(in) + Length(out)) / turn > 0.07,
                              "a lead bends to a radius of " + std::to_string(0.5 * (Length(in) + Length(out)) / turn) + " m at point " +
                                  std::to_string(i) + " of " + std::to_string(lead.samples.size()));
      WIRE_TEST_EXPECT_ORACLE(off_shaft(lead.samples[i]) > 0.0, "a lead runs through the pole at point " + std::to_string(i));
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(leads >= 8 && roomy >= 6, "the devices were not joined all round the pole");
  return true;
}

bool C935_devices_face_the_side_the_lines_are_on() {
  for (const int side : {-1, 1}) {
    CoreState state;
    WIRE_TEST_EXPECT(state.RegisterModelAssemblyTemplate(
        pole_device("front", 1.0, rigid_part(8100, "front", {}))).ok, "register a device");
    auto spec = hv_poly3_req(state);
    spec.path.polyline = {{0, 0, 0}, {30, 0, 0}, {60, 0, 0}};
    spec.bundles.clear();
    spec.pole_type_id = 2;
    city::wire::RouteBundleVariationInput variation{};
    variation.route_seed = 0x918;
    variation.preferred_side_sign = side;
    variation.pole_type_id = 2;
    variation.rules = {{kDefaultHighVoltageBundleTemplateId, 1, 1, 3, 9.2, 9.2, 0.2, 0.2},
                       {city::wire::kDefaultLowVoltageBundleTemplateId, 2, 2, 1, 7.0, 7.7, 0.12, 0.52}};
    const auto generated = state.GenerateBackboneBundleVariation(spec, variation);
    WIRE_TEST_EXPECT(generated.ok, generated.error);
    int devices = 0;
    for (const auto& instance : state.view().visual_model_instances().instances) {
      if (instance.model_key != "front") continue;
      ++devices;
      const double yaw = instance.world_transform.rotation_euler_deg.z * 3.14159265358979 / 180.0;
      WIRE_TEST_EXPECT_ORACLE(std::sin(yaw) * side > 0.9, "a device faces away from the lines");
    }
    WIRE_TEST_EXPECT_PRESENCE(devices == 3, "a pole has no device");
  }
  return true;
}

bool C936_carried_poles_take_their_lines_and_join_the_last_step() {
  std::string why{};
  CoreState state;
  state.EnableHistory();
  auto spec = hv_poly3_req(state);
  spec.path.polyline = {{0, 0, 0}, {30, 0, 0}, {60, 0, 0}};
  const auto generated = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(generated.ok, generated.error);
  const std::vector<ObjectId> poles = generated.value.generated_pole_ids;
  WIRE_TEST_EXPECT_PRESENCE(poles.size() == 3, "the route has three poles");
  WIRE_TEST_EXPECT(state.SetPoleTilt(poles[1], 3.0).ok, "tilt a pole");
  const auto place = [&](std::size_t index) {
    return state.view().poles().find(poles[index])->world_transform.position;
  };
  const std::size_t depth = state.undo_depth();
  const PlacementMode mode = state.view().poles().find(poles[0])->placement_mode;

  const auto carried = state.CarryPoles(
      {{poles[0], {0, 5, 1}}, {poles[1], {30, 5, 2}}, {poles[2], {30, 5, 2}}, {9999999, {0, 0, 0}}});
  WIRE_TEST_EXPECT(carried.ok, carried.error);
  WIRE_TEST_EXPECT_ORACLE((carried.value == std::vector<ObjectId>{poles[0], poles[1]}),
                          "a pole was carried onto its neighbour, or one was left behind");
  WIRE_TEST_EXPECT_ORACLE(place(1).y == 5.0 && place(1).z == 2.0 && place(2).x == 60.0,
                          "a pole does not stand where it was carried");
  WIRE_TEST_EXPECT_ORACLE(state.view().poles().find(poles[0])->placement_mode == mode,
                          "carrying a pole changed who placed it");
  for (const Port& port : state.view().ports().items()) {
    if (port.owner_pole_id != poles[1]) continue;
    WIRE_TEST_EXPECT_ORACLE(std::abs(port.world_position.y - 5.0) < 2.0, "a line stayed behind its pole");
  }
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT_ORACLE(state.undo_depth() == depth, "carrying poles made a step of its own");

  WIRE_TEST_EXPECT(state.UndoLastEdit().ok, "undo the tilt");
  WIRE_TEST_EXPECT_ORACLE(place(1).y == 0.0 && state.view().poles().find(poles[1])->tilt_magnitude_deg == 0.0,
                          "the undo kept part of the step");
  WIRE_TEST_EXPECT_ORACLE(state.take_visual_part_update().whole_cache, "the viewer is not told to draw it all again");
  WIRE_TEST_EXPECT(state.CarryPoles({{poles[1], {30, 5, 2}}}).ok, "carry after an undo");
  (void)state.take_visual_part_update();
  const auto redone = state.RedoLastEdit();
  WIRE_TEST_EXPECT(redone.ok, redone.error);
  WIRE_TEST_EXPECT_ORACLE(state.view().poles().find(poles[1])->tilt_magnitude_deg != 0.0, "the redo lost the tilt");
  WIRE_TEST_EXPECT_ORACLE(state.take_visual_part_update().whole_cache,
                          "the viewer keeps the lines of the carried pole");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT(state.UndoLastEdit().ok, "undo the tilt again");
  WIRE_TEST_EXPECT(state.UndoLastEdit().ok, "undo the route");
  WIRE_TEST_EXPECT_ORACLE(state.view().poles().empty(), "the route outlives its own undo");
  return true;
}

bool C937_a_moved_pole_takes_its_node_and_the_branches_of_its_lines() {
  std::string why{};
  CoreState state;
  const BundleTemplateId low_voltage = kDefaultLowVoltageBundleTemplateId;
  auto route = hv_poly3_req(state);
  route.path.polyline = {{0, 0, 0}, {30, 0, 0}, {60, 0, 0}};
  route.bundles.clear();
  BackboneBundleSpec bundle{};
  bundle.bundle_template_id = low_voltage;
  bundle.layer = state.view().bundle_templates().at(low_voltage).default_layer;
  route.bundles.push_back(bundle);
  const auto main = state.GenerateFromBackboneSpec(route);
  WIRE_TEST_EXPECT(main.ok, main.error);

  PickResult pick{};
  pick.hit_kind = PickHitKind::kSegment;
  pick.hit_id = main.value.generated_span_ids.front();
  pick.hit_pos_world = {12.0, 0.0, 0.0};
  ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {low_voltage};
  const auto picked = state.ResolveBranchPick(pick, resolve);
  WIRE_TEST_EXPECT(picked.ok, picked.error);
  auto branch = route;
  branch.path.polyline = {picked.value.position, {12.0, 20.0, 0.0}};
  BackboneInputSpec::NodeSpec source{};
  source.point_index = 0;
  source.support_kind = picked.value.support_kind;
  source.node_id = picked.value.resolved_node_id;
  branch.path.node_specs = {source};
  const auto branched = state.GenerateFromBackboneSpec(branch);
  WIRE_TEST_EXPECT(branched.ok, branched.error);

  const auto carried = state.CarryPoles({{main.value.generated_pole_ids[0], {0, 5, 1}},
                                         {main.value.generated_pole_ids[1], {30, 10, 1}}});
  WIRE_TEST_EXPECT(carried.ok && carried.value.size() == 2, "carry two poles: " + carried.error);
  std::size_t branches = 0;
  for (const SavedBackboneNode& node : state.view().backbone().nodes) {
    if (node.pole_id != kInvalidObjectId) {
      const Vec3d pole = state.view().poles().find(node.pole_id)->world_transform.position;
      WIRE_TEST_EXPECT_ORACLE(Length(node.position - pole) < 1e-9, "a node stayed where its pole was");
      continue;
    }
    ++branches;
    WIRE_TEST_EXPECT_ORACLE(std::abs(node.position.y - 7.0) < 1e-6 &&
                                std::abs(node.position.z - picked.value.position.z - 1.0) < 1e-6,
                            "a branch left the line it comes off");
  }
  WIRE_TEST_EXPECT_PRESENCE(branches == 1, "the branch has no node on the line");
  for (const SavedBackboneEdge& edge : state.view().backbone().edges) {
    Vec3d run = state.view().backbone_node(edge.node_b)->position - state.view().backbone_node(edge.node_a)->position;
    Vec3d kept = edge.dir;
    WIRE_TEST_EXPECT(NormalizeXY(&run) && NormalizeXY(&kept), "an edge has no length");
    WIRE_TEST_EXPECT_ORACLE(Length(run - kept) < 1e-9, "an edge kept the direction it had");
  }
  std::size_t leads = 0;
  for (const auto& part : state.view().visual_curve_parts().parts) {
    if (part.kind != VisualCurvePartKind::kLead ||
        std::ranges::find(branched.value.generated_span_ids, part.source_span_id) ==
            branched.value.generated_span_ids.end()) continue;
    ++leads;
    WIRE_TEST_EXPECT_ORACLE(std::abs(part.boundary_a.y - 7.0) < 1.0, "a drawn branch left the line it comes off");
  }
  WIRE_TEST_EXPECT_PRESENCE(leads > 0, "the branch is not drawn");
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(models_match_full_rebuild(state, &why), why);

  auto onward = route;
  onward.path.polyline = {{0, 5, 1}, {-30, 5, 1}};
  BackboneInputSpec::NodeSpec from{};
  from.point_index = 0;
  from.support_kind = SupportKind::kPole;
  from.node_id = state.view().backbone_node_for_pole(main.value.generated_pole_ids[0])->node_id;
  onward.path.node_specs = {from};
  const auto extended = state.GenerateFromBackboneSpec(onward);
  WIRE_TEST_EXPECT(extended.ok, extended.error);
  WIRE_TEST_EXPECT_ORACLE(extended.value.generated_pole_ids.size() == 1,
                          "going on from a moved pole put up another where it was");
  return true;
}

} // namespace backbone_tests
