#include "fixtures.hpp"
#include "cases.hpp"
#include "../registry.hpp"
#include "city/wire/coord_utils.hpp"
#include "city/wire/core_test_hook.hpp"
#include "../../src/support/instrumentation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace backbone_tests {
namespace {

std::vector<city::wire::RandomBackboneBundleRule> visual_rules() {
  using namespace city::wire;
  return {
      {kDefaultHighVoltageBundleTemplateId, 1, 1, 3, 9.2, 9.2, 0.2, 0.2},
      {kDefaultLowVoltageBundleTemplateId, 2, 4, 1, 7.0, 7.7, 0.12, 0.52},
      {kDefaultCommunicationBundleTemplateId, 1, 4, 1, 5.0, 5.8, 0.12, 0.50},
      {kDefaultOpticalBundleTemplateId, 1, 2, 1, 4.9, 5.7, 0.12, 0.50},
  };
}

city::wire::RouteBundleVariationInput variation_input(std::uint64_t seed) {
  city::wire::RouteBundleVariationInput input{};
  input.route_seed = seed;
  input.preferred_side_sign = -1;
  input.pole_type_id = 2;
  input.rules = visual_rules();
  return input;
}

bool same_specs(const std::vector<city::wire::BackboneBundleSpec>& a,
                const std::vector<city::wire::BackboneBundleSpec>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t index = 0; index < a.size(); ++index) {
    if (a[index].bundle_template_id != b[index].bundle_template_id ||
        a[index].placement_key != b[index].placement_key ||
        a[index].count != b[index].count ||
        a[index].height_m != b[index].height_m ||
        a[index].lateral_m != b[index].lateral_m ||
        a[index].spacing_m != b[index].spacing_m) return false;
  }
  return true;
}

city::wire::BackboneSpec request_with(
    city::wire::CoreState& state,
    const std::vector<city::wire::BackboneBundleSpec>& bundles,
    std::vector<city::wire::Vec3d> points = {{0.0, 0.0, 0.0}, {12.0, 0.0, 0.0}}) {
  city::wire::BackboneSpec request = line_req(state);
  request.pole_type_id = 2;
  request.path.polyline = std::move(points);
  request.bundles = bundles;
  return request;
}

const city::wire::RandomBackboneBundleRule* rule_for(
    const std::vector<city::wire::RandomBackboneBundleRule>& rules,
    city::wire::BundleTemplateId id) {
  const auto found = std::ranges::find_if(rules, [id](const auto& rule) {
    return rule.bundle_template_id == id;
  });
  return found == rules.end() ? nullptr : &*found;
}

bool configure_non_hv_model_fixtures(city::wire::CoreState* state) {
  using namespace city::wire;
  constexpr ModelAssemblyTemplateId kRowAssembly = 9891;
  constexpr ModelAssemblyTemplateId kEndpointAssembly = 9892;
  ModelAssemblyTemplate row{};
  row.id = kRowAssembly;
  ModelAssemblyPart row_part{};
  row_part.part_id = 1;
  row_part.model_key = "test_non_hv_belt";
  row_part.descriptor_version = 1;
  row_part.fit_mode = ModelFitMode::kPoleRadial;
  row.parts.push_back(row_part);
  ModelAssemblyTemplate endpoint{};
  endpoint.id = kEndpointAssembly;
  ModelAssemblyPart endpoint_part{};
  endpoint_part.part_id = 1;
  endpoint_part.model_key = "test_non_hv_clamp";
  endpoint_part.descriptor_version = 1;
  endpoint_part.fit_mode = ModelFitMode::kPoleSurface;
  endpoint_part.sockets.push_back({"wire", {0.0, 0.18, 0.0}, {1.0, 0.0, 0.0}});
  endpoint.parts.push_back(endpoint_part);
  endpoint.wire_socket = AssemblySocketRef{1, "wire"};
  if (!state->RegisterModelAssemblyTemplate(row).ok ||
      !state->RegisterModelAssemblyTemplate(endpoint).ok) return false;
  for (BundleTemplateId id : {kDefaultLowVoltageBundleTemplateId,
                              kDefaultCommunicationBundleTemplateId,
                              kDefaultOpticalBundleTemplateId}) {
    BundleTemplate edited = state->view().bundle_templates().at(id);
    edited.row_fixture_assembly_id = kRowAssembly;
    edited.endpoint_fixture_assembly_id = kEndpointAssembly;
    if (!state->UpdateBundleTemplate(edited).ok) return false;
  }
  return true;
}

city::wire::PickResult midspan_pick(city::wire::ObjectId span_id) {
  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = span_id;
  pick.hit_pos_world = {15.0, 0.0, 0.0};
  return pick;
}

city::wire::BackboneInputSpec::NodeSpec midair_spec(std::size_t point_index,
                                                    city::wire::ObjectId node_id) {
  city::wire::BackboneInputSpec::NodeSpec spec{};
  spec.point_index = point_index;
  spec.support_kind = city::wire::SupportKind::kMidair;
  spec.node_id = node_id;
  return spec;
}

bool valid_and_drawn(city::wire::CoreState& state,
                     const std::vector<city::wire::ObjectId>& span_ids) {
  using namespace city::wire;
  for (const ValidationIssue& issue : CoreStateTestHook::validate(state).issues) {
    WIRE_TEST_EXPECT_ORACLE(issue.severity != ValidationSeverity::kError,
                            "the state is invalid: " + issue.code);
  }
  for (ObjectId span_id : span_ids) {
    const bool drawn = std::ranges::any_of(
        state.view().visual_curve_parts().parts,
        [&](const VisualCurvePart& part) { return part.source_span_id == span_id; });
    WIRE_TEST_EXPECT_ORACLE(drawn, "a span was never drawn");
  }
  return true;
}

city::wire::RouteBundleVariationInput counted_input(std::uint64_t seed, int low, int communication,
                                                    int optical) {
  city::wire::RouteBundleVariationInput input = variation_input(seed);
  const std::array<int, 4> counts{1, low, communication, optical};
  for (std::size_t i = 0; i < counts.size(); ++i) {
    input.rules[i].min_instances = input.rules[i].max_instances = counts[i];
  }
  return input;
}

std::map<city::wire::BundleTemplateId, int> kinds_at_pole(const city::wire::CoreState& state,
                                                         city::wire::ObjectId pole_id) {
  using namespace city::wire;
  std::map<BundleTemplateId, int> kinds{};
  const BackboneIndex& index = state.view().backbone_index();
  const SavedBackboneNode* node = state.view().backbone_node_for_pole(pole_id);
  if (node == nullptr) return kinds;
  const auto edges = index.node_edges.find(node->node_id);
  if (edges == index.node_edges.end()) return kinds;
  for (ObjectId edge_id : edges->second) {
    const auto rows = index.edge_bundles.find(edge_id);
    if (rows == index.edge_bundles.end()) continue;
    for (ObjectId row_id : rows->second) {
      const Bundle* bundle =
          state.view().bundles().find(state.view().backbone_edge_bundle(row_id)->bundle_id);
      if (bundle != nullptr) ++kinds[bundle->bundle_template_id];
    }
  }
  return kinds;
}

std::vector<city::wire::BackboneBundleSpec> support_fixture_specs() {
  using namespace city::wire;
  return {
      {kDefaultCommunicationBundleTemplateId, 1001, SpanLayer::kCommunication, 1, true, 5.10, -0.30, 0.20},
      {kDefaultCommunicationBundleTemplateId, 1002, SpanLayer::kCommunication, 1, true, 5.25, -0.40, 0.20},
      {kDefaultOpticalBundleTemplateId, 1003, SpanLayer::kOptical, 1, true, 5.35, -0.50, 0.20},
  };
}

std::vector<const city::wire::VisualCurvePart*> edge_bodies(
    const city::wire::CoreState& state, city::wire::BundleTemplateId template_id) {
  std::vector<const city::wire::VisualCurvePart*> out{};
  for (const auto& part : state.view().visual_curve_parts().parts) {
    if (part.kind == city::wire::VisualCurvePartKind::kEdgeBody &&
        part.bundle_template_id == template_id) out.push_back(&part);
  }
  std::sort(out.begin(), out.end(), [](const auto* a, const auto* b) {
    return std::tie(a->lane_index, a->source_span_id, a->section_key.instance_index) <
           std::tie(b->lane_index, b->source_span_id, b->section_key.instance_index);
  });
  return out;
}

// The last metre before a line ends closes in on its grip.
bool closes_on_grip(const std::vector<city::wire::Vec3d>& samples, std::size_t index) {
  return city::wire::Length(samples[index] - samples.front()) < 1.0 ||
         city::wire::Length(samples[index] - samples.back()) < 1.0;
}

bool same_samples(const std::vector<city::wire::Vec3d>& a,
                  const std::vector<city::wire::Vec3d>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t index = 0; index < a.size(); ++index) {
    if (a[index].x != b[index].x || a[index].y != b[index].y ||
        a[index].z != b[index].z) return false;
  }
  return true;
}

bool same_point(const city::wire::Vec3d& a, const city::wire::Vec3d& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z;
}

city::wire::Vec3d normalized(city::wire::Vec3d value) {
  city::wire::Normalize(&value);
  return value;
}

double polyline_length(const std::vector<city::wire::Vec3d>& samples) {
  double length = 0.0;
  for (std::size_t index = 1; index < samples.size(); ++index) {
    length += city::wire::Length(samples[index] - samples[index - 1]);
  }
  return length;
}

std::pair<city::wire::Vec3d, city::wire::Vec3d> sample_polyline(
    const std::vector<city::wire::Vec3d>& samples, double distance) {
  if (samples.size() < 2) return {};
  distance = std::clamp(distance, 0.0, polyline_length(samples));
  double accumulated = 0.0;
  for (std::size_t index = 1; index < samples.size(); ++index) {
    const city::wire::Vec3d segment = samples[index] - samples[index - 1];
    const double length = city::wire::Length(segment);
    if (distance <= accumulated + length || index + 1 == samples.size()) {
      const double fraction = length <= 1e-12 ? 0.0 :
          (distance - accumulated) / length;
      return {samples[index - 1] + city::wire::ScaleVec(
                  segment, std::clamp(fraction, 0.0, 1.0)),
              normalized(segment)};
    }
    accumulated += length;
  }
  return {samples.back(), normalized(samples.back() - samples[samples.size() - 2])};
}

} // namespace

std::set<city::wire::ObjectId> bundles_carrying(
    const city::wire::CoreState& state,
    const std::vector<city::wire::ObjectId>& span_ids) {
  using namespace city::wire;
  std::set<ObjectId> ids{};
  const BackboneIndex& index = state.view().backbone_index();
  for (ObjectId span_id : span_ids) {
    const auto found = index.span_edge_bundle.find(span_id);
    if (found == index.span_edge_bundle.end()) continue;
    const auto position = index.edge_bundle_positions.find(found->second);
    if (position == index.edge_bundle_positions.end()) continue;
    ids.insert(state.view().backbone().edge_bundles[position->second].bundle_id);
  }
  return ids;
}

bool C915_an_extension_draws_what_it_touched_not_the_route_behind_it() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), variation_input(0x24681357));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const ObjectId far_pole = first.value.generation.generated_pole_ids.front();
  ObjectId tip = first.value.generation.generated_pole_ids.back();
  auto extend_to = [&](const Vec3d& point) {
    const Pole* pole = state.view().poles().find(tip);
    if (pole == nullptr) return EditResult<GenerateBundleFromPathResult>{};
    BackboneSpec onward = request_with(state, {}, {pole->world_transform.position, point});
    onward.path.node_specs = {pole_spec(0, tip)};
    auto done = state.ExtendBackboneBundleVariation(first.value.variation_id, onward);
    if (done.ok && !done.value.generated_pole_ids.empty()) {
      tip = done.value.generated_pole_ids.back();
    }
    return done;
  };
  const auto second = extend_to({60.0, 0.0, 0.0});
  WIRE_TEST_EXPECT(second.ok, second.error);

  auto stands_on = [&](const Span& span, ObjectId pole_id) {
    for (ObjectId port_id : {span.port_a_id, span.port_b_id}) {
      const Port* port = state.view().ports().find(port_id);
      if (port != nullptr && port->owner_pole_id == pole_id) return true;
    }
    return false;
  };
  std::set<ObjectId> far_spans{};
  for (const Span& span : state.view().spans().items()) {
    if (stands_on(span, far_pole)) far_spans.insert(span.id);
  }
  WIRE_TEST_EXPECT_PRESENCE(!far_spans.empty(), "the route's far end carries no span");

  const ObjectId junction = tip;
  std::set<ObjectId> junction_spans{};
  for (const Span& span : state.view().spans().items()) {
    if (stands_on(span, junction)) junction_spans.insert(span.id);
  }
  state.take_visual_part_update();
  const auto third = extend_to({90.0, 0.0, 0.0});
  WIRE_TEST_EXPECT(third.ok, third.error);
  const VisualPartUpdate drew = state.take_visual_part_update();
  WIRE_TEST_EXPECT_PRESENCE(!drew.added.empty(), "the extension handed the viewer nothing to draw");
  bool drew_the_junction = false;
  for (const VisualCurvePart& part : drew.added) {
    WIRE_TEST_EXPECT_ORACLE(!far_spans.contains(part.source_span_id),
                            "the extension drew the far end of the route again");
    if (junction_spans.contains(part.source_span_id)) drew_the_junction = true;
  }
  // The pole the route ended on now carries the line through, so what stands on
  // it is drawn again even though the edit did not lay those spans.
  WIRE_TEST_EXPECT_ORACLE(drew_the_junction,
                          "the extension left the pole it started from as it was");
  return true;
}

bool C914_an_extension_carries_the_lines_the_route_joined() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), counted_input(0x11223344, 2, 3, 1));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const ObjectId anchor = first.value.generation.generated_pole_ids.back();
  const Pole* anchor_pole = state.view().poles().find(anchor);
  WIRE_TEST_EXPECT(anchor_pole != nullptr, "anchor pole missing");
  BackboneSpec branch = request_with(
      state, {}, {anchor_pole->world_transform.position, {30.0, 40.0, 0.0}});
  branch.path.node_specs = {pole_spec(0, anchor)};
  const auto second = state.GenerateBackboneBundleVariation(branch, counted_input(0x55667788, 2, 3, 1));
  WIRE_TEST_EXPECT(second.ok, second.error);
  const std::set<ObjectId> on_branch =
      bundles_carrying(state, second.value.generation.generated_span_ids);
  WIRE_TEST_EXPECT_PRESENCE(on_branch.size() > 1,
                            "the branch carries one line, so an extension cannot thin it");

  const ObjectId tip = second.value.generation.generated_pole_ids.back();
  const Pole* tip_pole = state.view().poles().find(tip);
  WIRE_TEST_EXPECT(tip_pole != nullptr, "tip pole missing");
  BackboneSpec onward = request_with(
      state, {}, {tip_pole->world_transform.position, {30.0, 80.0, 0.0}});
  onward.path.node_specs = {pole_spec(0, tip)};
  const auto extended =
      state.ExtendBackboneBundleVariation(second.value.variation_id, onward);
  WIRE_TEST_EXPECT(extended.ok, extended.error);
  const std::set<ObjectId> on_extension =
      bundles_carrying(state, extended.value.generated_span_ids);
  WIRE_TEST_EXPECT_DIFFERENTIAL(on_extension == on_branch,
                                "the extension dropped lines the route was carrying");
  const SavedBackboneBundleVariation* earlier =
      state.view().backbone_bundle_variation(first.value.variation_id);
  WIRE_TEST_EXPECT(earlier != nullptr, "the first route lost its variation");
  for (const SavedBackboneBundleVariationInstance& instance : earlier->instances) {
    const Bundle* bundle = state.view().bundles().find(instance.bundle_id);
    WIRE_TEST_EXPECT_ORACLE(bundle != nullptr && bundle->placement_key == instance.placement_key,
                            "the extension moved a line the first route owns");
  }
  for (const ValidationIssue& issue : CoreStateTestHook::validate(state).issues) {
    WIRE_TEST_EXPECT_ORACLE(issue.severity != ValidationSeverity::kError,
                            "extending a joined route left the state invalid: " + issue.code);
  }
  return true;
}

bool C917_a_variation_route_closed_into_a_ring_loads_again() {
  using namespace city::wire;
  CoreState state;
  const auto route = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {60.0, 30.0, 0.0}}),
      variation_input(0x11223344));
  WIRE_TEST_EXPECT(route.ok, route.error);
  const ObjectId start = route.value.generation.generated_pole_ids.front();
  const ObjectId end = route.value.generation.generated_pole_ids.back();
  const Pole* start_pole = state.view().poles().find(start);
  const Pole* end_pole = state.view().poles().find(end);
  WIRE_TEST_EXPECT(start_pole != nullptr && end_pole != nullptr,
                   "the route's end poles are missing");
  BackboneSpec close = request_with(
      state, {}, {end_pole->world_transform.position,
                  start_pole->world_transform.position});
  close.path.node_specs = {pole_spec(0, end), pole_spec(1, start)};
  const auto closed = state.ExtendBackboneBundleVariation(route.value.variation_id, close);
  WIRE_TEST_EXPECT(closed.ok, closed.error);

  std::string saved{};
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok,
                   "the ring world could not be saved");
  CoreState reloaded;
  const auto loaded = reloaded.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT_ORACLE(loaded.ok, loaded.error);
  std::string again{};
  WIRE_TEST_EXPECT(reloaded.SerializeAuthoritative(&again).ok,
                   "the reloaded ring world could not be saved");
  WIRE_TEST_EXPECT_ORACLE(again == saved,
                          "the reloaded world is not the world that was saved");
  return true;
}

bool C916_a_line_that_comes_back_to_its_own_pole_loads_again() {
  using namespace city::wire;
  CoreState state;
  BackboneSpec spec = request_with(
      state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {60.0, 30.0, 0.0}});
  helpers::add_backbone_bundle(spec, BundleKind::kHighVoltage);
  helpers::add_backbone_bundle(spec, BundleKind::kLowVoltage);
  const auto route = state.GenerateFromBackboneSpec(spec);
  WIRE_TEST_EXPECT(route.ok, route.error);
  const ObjectId start = route.value.generated_pole_ids.front();
  const ObjectId end = route.value.generated_pole_ids.back();
  const Pole* start_pole = state.view().poles().find(start);
  const Pole* end_pole = state.view().poles().find(end);
  WIRE_TEST_EXPECT(start_pole != nullptr && end_pole != nullptr,
                   "the route's end poles are missing");
  BackboneSpec close = request_with(
      state, {}, {end_pole->world_transform.position,
                  start_pole->world_transform.position});
  helpers::add_backbone_bundle(close, BundleKind::kHighVoltage);
  helpers::add_backbone_bundle(close, BundleKind::kLowVoltage);
  close.path.node_specs = {pole_spec(0, end), pole_spec(1, start)};
  const auto closed = state.GenerateFromBackboneSpec(close);
  WIRE_TEST_EXPECT(closed.ok, closed.error);

  std::string saved{};
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok,
                   "the looping world could not be saved");
  CoreState reloaded;
  const auto loaded = reloaded.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT_ORACLE(loaded.ok, loaded.error);
  std::string again{};
  WIRE_TEST_EXPECT(reloaded.SerializeAuthoritative(&again).ok,
                   "the reloaded world could not be saved");
  WIRE_TEST_EXPECT_ORACLE(again == saved,
                          "the reloaded world is not the world that was saved");
  return true;
}

bool C913_a_route_from_a_standing_pole_keeps_the_lines_it_joins() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), variation_input(0x11223344));
  WIRE_TEST_EXPECT(first.ok, first.error);
  WIRE_TEST_EXPECT_PRESENCE(!first.value.generation.generated_pole_ids.empty(),
                            "the first route put up no pole to draw from");
  const ObjectId anchor = first.value.generation.generated_pole_ids.front();
  const Pole* pole = state.view().poles().find(anchor);
  WIRE_TEST_EXPECT(pole != nullptr, "anchor pole missing");
  const std::size_t bundles_before = state.view().bundles().size();

  const auto descriptor = variation_input(0x55667788);
  BackboneSpec branch = request_with(
      state, {}, {pole->world_transform.position, {0.0, 40.0, 0.0}});
  branch.path.node_specs = {pole_spec(0, anchor)};
  const auto second = state.GenerateBackboneBundleVariation(branch, descriptor);
  WIRE_TEST_EXPECT_DIFFERENTIAL(second.ok,
                                "a route drawn from a standing pole was refused: " + second.error);
  WIRE_TEST_EXPECT_PRESENCE(state.view().bundles().size() > bundles_before,
                            "the second route put up no line of its own, so it shares nothing to check");

  const SavedBackboneBundleVariation* drawn =
      state.view().backbone_bundle_variation(second.value.variation_id);
  WIRE_TEST_EXPECT(drawn != nullptr, "the second route kept no variation");
  const SavedBackboneBundleVariation* earlier =
      state.view().backbone_bundle_variation(first.value.variation_id);
  WIRE_TEST_EXPECT(earlier != nullptr, "the first route lost its variation");
  // What it shares stays with the route that put it up; what it added is its own.
  for (const SavedBackboneBundleVariationInstance& instance : drawn->instances) {
    const Bundle* bundle = state.view().bundles().find(instance.bundle_id);
    WIRE_TEST_EXPECT_ORACLE(bundle != nullptr && bundle->placement_key == instance.placement_key,
                            "a kept instance does not name a live Bundle placement");
    const auto shared = std::ranges::find_if(
        earlier->instances, [&](const SavedBackboneBundleVariationInstance& item) {
          return item.bundle_id == instance.bundle_id;
        });
    WIRE_TEST_EXPECT_ORACLE(shared == earlier->instances.end(),
                            "the second route claimed a line the first one put up");
  }
  for (const ValidationIssue& issue : CoreStateTestHook::validate(state).issues) {
    WIRE_TEST_EXPECT_ORACLE(issue.severity != ValidationSeverity::kError,
                            "drawing from a standing pole left the state invalid: " + issue.code);
  }
  for (ObjectId span_id : second.value.generation.generated_span_ids) {
    const bool drawn_span = std::ranges::any_of(
        state.view().visual_curve_parts().parts,
        [&](const VisualCurvePart& part) { return part.source_span_id == span_id; });
    WIRE_TEST_EXPECT_ORACLE(drawn_span, "a span of the second route was never drawn");
  }
  return true;
}

bool C922_a_route_from_midair_leaves_out_what_may_not_branch_there() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), counted_input(0x11223344, 2, 3, 1));
  WIRE_TEST_EXPECT(first.ok, first.error);

  const RouteBundleVariationInput descriptor = counted_input(0x55667788, 2, 3, 1);
  ResolveBranchPickOptions options{};
  for (const auto& rule : descriptor.rules) {
    options.selected_bundle_template_ids.push_back(rule.bundle_template_id);
  }
  const auto picked = state.ResolveBranchPick(
      midspan_pick(first.value.generation.generated_span_ids.front()), options);
  WIRE_TEST_EXPECT(picked.ok, picked.error);
  WIRE_TEST_EXPECT(picked.value.support_kind == SupportKind::kMidair,
                   "the pick did not land between the poles");
  BackboneSpec branch = request_with(state, {}, {picked.value.position, {15.0, 30.0, 0.0}});
  branch.path.node_specs = {midair_spec(0, picked.value.resolved_node_id)};
  const auto second = state.GenerateBackboneBundleVariation(branch, descriptor);
  WIRE_TEST_EXPECT_DIFFERENTIAL(second.ok,
                                "a route drawn from midair was refused: " + second.error);

  const auto wanted = state.ResolveRouteBundleVariation(descriptor);
  WIRE_TEST_EXPECT(wanted.ok, wanted.error);
  std::set<std::uint64_t> may_branch{};
  for (const BackboneBundleSpec& spec : wanted.value) {
    if (state.view().bundle_templates().at(spec.bundle_template_id).allow_midair_branch) {
      may_branch.insert(spec.placement_key);
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(!may_branch.empty() && may_branch.size() < wanted.value.size(),
                            "every line may branch in midair, so nothing is left out");
  const SavedBackboneBundleVariation* drawn =
      state.view().backbone_bundle_variation(second.value.variation_id);
  WIRE_TEST_EXPECT(drawn != nullptr, "the midair route kept no variation");
  std::set<std::uint64_t> kept{};
  for (const SavedBackboneBundleVariationInstance& instance : drawn->instances) {
    const Bundle* bundle = state.view().bundles().find(instance.bundle_id);
    WIRE_TEST_EXPECT_ORACLE(bundle != nullptr && bundle->placement_key == instance.placement_key,
                            "a kept instance does not name a live Bundle placement");
    kept.insert(instance.placement_key);
  }
  WIRE_TEST_EXPECT_ORACLE(kept == may_branch,
                          "the midair route does not hold exactly the lines that may branch there");
  return valid_and_drawn(state, second.value.generation.generated_span_ids);
}

bool C923_a_route_can_end_on_another_routes_line() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), variation_input(0x11223344));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const auto second = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{15.0, 60.0, 0.0}, {15.0, 30.0, 0.0}}), variation_input(0x55667788));
  WIRE_TEST_EXPECT(second.ok, second.error);
  const std::set<ObjectId> before =
      bundles_carrying(state, first.value.generation.generated_span_ids);

  const auto picked = state.ResolveBackboneBundleVariationBranchPick(
      second.value.variation_id,
      midspan_pick(first.value.generation.generated_span_ids.front()));
  WIRE_TEST_EXPECT(picked.ok, picked.error);
  WIRE_TEST_EXPECT(picked.value.support_kind == SupportKind::kMidair,
                   "the pick did not land between the poles");
  const ObjectId tip = second.value.generation.generated_pole_ids.back();
  const Pole* tip_pole = state.view().poles().find(tip);
  WIRE_TEST_EXPECT(tip_pole != nullptr, "tip pole missing");
  BackboneSpec onward = request_with(
      state, {}, {tip_pole->world_transform.position, picked.value.position});
  onward.path.node_specs = {pole_spec(0, tip), midair_spec(1, picked.value.resolved_node_id)};
  const auto extended =
      state.ExtendBackboneBundleVariation(second.value.variation_id, onward);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      extended.ok, "a route could not end on another route's line: " + extended.error);
  WIRE_TEST_EXPECT_PRESENCE(!extended.value.generated_span_ids.empty(),
                            "the extension put up no line");
  WIRE_TEST_EXPECT_ORACLE(
      bundles_carrying(state, first.value.generation.generated_span_ids) == before,
      "ending on a line changed what that line carries");
  return valid_and_drawn(state, extended.value.generated_span_ids);
}

bool C960_a_line_runs_on_past_where_another_kind_turns_off() {
  using namespace city::wire;
  const auto line = [](BundleTemplateId kind, double height_m, int count) {
    BackboneBundleSpec bundle{};
    bundle.bundle_template_id = kind;
    bundle.placement_key = 1;
    bundle.count = count;
    bundle.placement_explicit = true;
    bundle.height_m = height_m;
    bundle.lateral_m = 0.2;
    return bundle;
  };
  const BackboneBundleSpec high = line(kDefaultHighVoltageBundleTemplateId, 9.2, 3);
  const BackboneBundleSpec low = line(kDefaultLowVoltageBundleTemplateId, 7.4, 1);
  for (const bool high_first : {false, true}) {
    CoreState state;
    const auto first = state.GenerateFromBackboneSpec(
        request_with(state, {high, low}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}));
    WIRE_TEST_EXPECT(first.ok, first.error);
    const ObjectId end = first.value.generated_pole_ids.back();
    const auto run_on = [&](const BackboneBundleSpec& kind, const Vec3d& to) {
      BackboneSpec request = request_with(
          state, {kind}, {state.view().poles().find(end)->world_transform.position, to});
      request.path.node_specs = {pole_spec(0, end)};
      return state.GenerateFromBackboneSpec(request);
    };
    for (const bool is_high : {high_first, !high_first}) {
      const auto on = is_high ? run_on(high, {60.0, 5.0, 0.0}) : run_on(low, {40.0, 0.0, 0.0});
      WIRE_TEST_EXPECT(on.ok, on.error);
      std::string why{};
      WIRE_TEST_EXPECT_DIFFERENTIAL(visual_parts_match_full_rebuild(state, &why), why);
    }
    const ObjectId node = state.view().backbone_node_for_pole(end)->node_id;
    std::map<BundleTemplateId, std::set<int>> levels{};
    std::map<BundleTemplateId, std::set<ObjectId>> edges{};
    for (const SavedBackbonePortBinding* binding : state.view().backbone_port_bindings_for_node(node)) {
      levels[binding->bundle_template_id].insert(binding->support_level);
      edges[binding->bundle_template_id].insert(state.view().backbone_edge_bundle(binding->edge_bundle_id)->edge_id);
    }
    WIRE_TEST_EXPECT_ORACLE(edges[high.bundle_template_id].size() == 2 && edges[low.bundle_template_id].size() == 2,
                            "a line is missing from the pole where the two part");
    WIRE_TEST_EXPECT_ORACLE(state.view().backbone_row_continuities_for_node(node).size() == 4,
                            "a line was let go where the other kind turned off");
    WIRE_TEST_EXPECT_ORACLE(levels[high.bundle_template_id] == std::set<int>{0},
                            "the high voltage changed its height where it runs on");
  }
  return true;
}

bool C959_edits_kept_as_one_step_are_undone_at_once() {
  using namespace city::wire;
  CoreState state;
  const auto put_up = [&](double y, std::uint64_t seed) {
    return state.GenerateBackboneBundleVariation(
        request_with(state, {}, {{0.0, y, 0.0}, {30.0, y, 0.0}}), variation_input(seed)).ok;
  };
  const auto saved = [&] {
    std::string text{};
    state.SerializeAuthoritative(&text);
    return text;
  };
  state.EnableHistory();
  WIRE_TEST_EXPECT(put_up(0.0, 1), "the first route was refused");
  const std::string before = saved();
  const std::size_t depth = state.undo_depth();
  state.BeginUndoStep();
  WIRE_TEST_EXPECT(put_up(60.0, 2) && put_up(120.0, 3) && put_up(180.0, 4), "a route of the step was refused");
  state.EndUndoStep();
  const std::string after = saved();
  WIRE_TEST_EXPECT_ORACLE(state.undo_depth() == depth + 1, "the edits took more than one step");
  WIRE_TEST_EXPECT(put_up(240.0, 5), "the route after the step was refused");
  WIRE_TEST_EXPECT_ORACLE(state.undo_depth() == depth + 2, "an edit after the step was kept with it");
  WIRE_TEST_EXPECT(state.UndoLastEdit().ok && saved() == after, "the later edit was not undone by itself");
  WIRE_TEST_EXPECT_ORACLE(state.UndoLastEdit().ok && saved() == before, "undoing left part of the step");
  std::string why{};
  WIRE_TEST_EXPECT_DIFFERENTIAL(visual_parts_match_full_rebuild(state, &why), why);
  WIRE_TEST_EXPECT_ORACLE(state.RedoLastEdit().ok && saved() == after, "redoing left part of the step");
  WIRE_TEST_EXPECT_DIFFERENTIAL(visual_parts_match_full_rebuild(state, &why), why);
  return true;
}

bool C958_an_arm_across_the_pole_holds_one_line_whichever_side_it_leans_to() {
  using namespace city::wire;
  const auto high_voltage = [](std::uint64_t key, double lateral_m) {
    BackboneBundleSpec bundle{};
    bundle.bundle_template_id = kDefaultHighVoltageBundleTemplateId;
    bundle.placement_key = key;
    bundle.count = 3;
    bundle.placement_explicit = true;
    bundle.height_m = 9.2;
    bundle.lateral_m = lateral_m;
    return bundle;
  };
  for (const double lateral_m : {0.2, -0.2}) {
    for (const bool side_first : {false, true}) {
      CoreState state;
      const auto first = state.GenerateFromBackboneSpec(
          request_with(state, {high_voltage(1, 0.2)}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {60.0, 0.0, 0.0}}));
      WIRE_TEST_EXPECT(first.ok, first.error);
      const auto from_pole = [&](std::size_t index, std::uint64_t key, const Vec3d& to) {
        const ObjectId pole = first.value.generated_pole_ids[index];
        BackboneSpec request = request_with(
            state, {high_voltage(key, lateral_m)},
            {state.view().poles().find(pole)->world_transform.position, to});
        request.path.node_specs = {pole_spec(0, pole)};
        return state.GenerateFromBackboneSpec(request);
      };
      const auto levels_at = [&](std::size_t index) {
        std::map<int, std::set<ObjectId>> edges{};
        const auto* node = state.view().backbone_node_for_pole(first.value.generated_pole_ids[index]);
        for (const SavedBackbonePortBinding* binding : state.view().backbone_port_bindings_for_node(node->node_id))
          edges[binding->support_level].insert(binding->row_key.edge_id);
        std::vector<std::size_t> counts{};
        for (const auto& [level, on_level] : edges) counts.push_back(on_level.size());
        return counts;
      };
      const auto side = side_first ? from_pole(1, 2, {30.0, 30.0, 0.0}) : from_pole(2, 2, {90.0, 0.0, 0.0});
      WIRE_TEST_EXPECT(side.ok, side.error);
      const auto on = side_first ? from_pole(2, 3, {90.0, 0.0, 0.0}) : from_pole(1, 3, {30.0, 30.0, 0.0});
      WIRE_TEST_EXPECT(on.ok, on.error);
      WIRE_TEST_EXPECT_ORACLE((levels_at(1) == std::vector<std::size_t>{2, 1}),
                              "a line to the side shares the arm of the one that passes");
      const auto& continued = state.view().backbone().row_continuities;
      const ObjectId end = state.view().backbone_node_for_pole(first.value.generated_pole_ids[2])->node_id;
      WIRE_TEST_EXPECT_ORACLE(
          std::ranges::count_if(continued, [end](const auto& item) { return item.node_id == end; }) == 3 &&
              levels_at(2).size() == 1,
          "a line that runs straight on is let go at the pole");
    }
  }
  return true;
}

bool C924_a_route_that_only_joins_goes_on_as_the_route_it_joined() {
  using namespace city::wire;
  // Pinned to one seat each, the second route's lines land where the first's are.
  auto pinned = [](std::uint64_t seed, int optical) {
    RouteBundleVariationInput input = counted_input(seed, 1, 1, optical);
    for (RandomBackboneBundleRule& rule : input.rules) {
      rule.height_max_m = rule.height_min_m;
      rule.lateral_abs_max_m = rule.lateral_abs_min_m;
    }
    return input;
  };
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}), pinned(0x11223344, 1));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const ObjectId anchor = first.value.generation.generated_pole_ids.back();
  const std::size_t bundles_before = state.view().bundles().size();
  BackboneSpec branch = request_with(
      state, {},
      {state.view().poles().find(anchor)->world_transform.position, {30.0, 40.0, 0.0}});
  branch.path.node_specs = {pole_spec(0, anchor)};
  const auto second =
      state.GenerateBackboneBundleVariation(branch, pinned(0x55667788, 0));
  WIRE_TEST_EXPECT_DIFFERENTIAL(second.ok,
                                "a route that only joins was refused: " + second.error);
  WIRE_TEST_EXPECT_PRESENCE(state.view().bundles().size() == bundles_before,
                            "the second route put up its own line, so it does more than join");
  WIRE_TEST_EXPECT_ORACLE(second.value.variation_id == first.value.variation_id &&
                              state.view().backbone_bundle_variations().size() == 1,
                          "the joined lines did not go on as the route that holds them");
  if (!valid_and_drawn(state, second.value.generation.generated_span_ids)) return false;

  const std::set<ObjectId> on_branch =
      bundles_carrying(state, second.value.generation.generated_span_ids);
  const ObjectId tip = second.value.generation.generated_pole_ids.back();
  BackboneSpec onward = request_with(
      state, {}, {state.view().poles().find(tip)->world_transform.position, {30.0, 80.0, 0.0}});
  onward.path.node_specs = {pole_spec(0, tip)};
  const auto extended = state.ExtendBackboneBundleVariation(second.value.variation_id, onward);
  WIRE_TEST_EXPECT(extended.ok, extended.error);
  WIRE_TEST_EXPECT_ORACLE(
      bundles_carrying(state, extended.value.generated_span_ids) == on_branch,
      "the extension does not carry exactly the lines that reach its start");
  return valid_and_drawn(state, extended.value.generated_span_ids);
}

bool C929_lines_come_and_go_along_a_route_however_it_is_drawn() {
  using namespace city::wire;
  std::vector<Vec3d> points{};
  for (int i = 0; i <= 10; ++i) points.push_back({30.0 * i, 0.0, 0.0});
  const RouteBundleVariationInput input = variation_input(0x11223344);
  using Lines = std::set<std::uint64_t>;
  auto lines_by_span = [](const CoreState& state) {
    std::map<double, Lines> lines{};
    for (const Span& span : state.view().spans().items()) {
      const Vec3d middle = ScaleVec(state.view().ports().find(span.port_a_id)->world_position +
                                        state.view().ports().find(span.port_b_id)->world_position,
                                    0.5);
      lines[std::floor(middle.x / 30.0)].insert(
          state.view().bundles().find(span.bundle_id)->placement_key);
    }
    return lines;
  };

  CoreState at_once;
  const auto drawn = at_once.GenerateBackboneBundleVariation(request_with(at_once, {}, points), input);
  WIRE_TEST_EXPECT(drawn.ok, drawn.error);
  if (!valid_and_drawn(at_once, drawn.value.generation.generated_span_ids)) return false;
  std::string why{};
  WIRE_TEST_EXPECT_DERIVED_EQUALITY(visual_parts_match_full_rebuild(at_once, &why), why);
  const auto lines = lines_by_span(at_once);
  const auto resolved = at_once.ResolveRouteBundleVariation(input);
  WIRE_TEST_EXPECT(resolved.ok, resolved.error);
  int ends_midway = 0;
  for (const BackboneBundleSpec& line : resolved.value) {
    const auto spans = std::ranges::count_if(
        lines, [&](const auto& span) { return span.second.contains(line.placement_key); });
    WIRE_TEST_EXPECT_ORACLE(line.comes_and_goes || spans == 10,
                            "a line every span needs is missing from one");
    if (spans > 0 && spans < 10) ++ends_midway;
  }
  WIRE_TEST_EXPECT_PRESENCE(ends_midway > 0, "no line ends or starts along the route");
  const auto& parts = at_once.view().visual_curve_parts().parts;
  int gripped = 0;
  for (const VisualCurvePart& messenger : parts) {
    if (messenger.supplemental_kind != VisualSupplementalKind::kSupportPath) continue;
    const std::uint64_t line = at_once.view().bundles().find(messenger.source_bundle_id)->placement_key;
    const auto next = lines.find(std::floor(messenger.samples.back().x / 30.0 + 0.5));
    if (messenger.bundle_template_id == kDefaultHighVoltageBundleTemplateId ||
        (next != lines.end() && next->second.contains(line))) continue;
    for (const VisualCurvePart& cable : parts) {
      if (cable.kind != VisualCurvePartKind::kEdgeBody || cable.source_span_id != messenger.source_span_id) continue;
      ++gripped;
      WIRE_TEST_EXPECT_ORACLE(Length(cable.samples.back() - messenger.samples.back()) < 1e-6,
                              "a line that ends is cut off beside its grip");
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(gripped > 0, "no line that ends hangs from a messenger");

  CoreState by_steps;
  const auto first = by_steps.GenerateBackboneBundleVariation(
      request_with(by_steps, {}, {points[0], points[1]}), input);
  WIRE_TEST_EXPECT(first.ok, first.error);
  ObjectId end = first.value.generation.generated_pole_ids.back();
  for (std::size_t i = 2; i < points.size(); ++i) {
    BackboneSpec onward = request_with(by_steps, {}, {points[i - 1], points[i]});
    onward.path.node_specs = {pole_spec(0, end)};
    const auto extended = by_steps.ExtendBackboneBundleVariation(first.value.variation_id, onward);
    WIRE_TEST_EXPECT(extended.ok, extended.error);
    if (!valid_and_drawn(by_steps, extended.value.generated_span_ids)) return false;
    end = extended.value.generated_pole_ids.back();
  }
  WIRE_TEST_EXPECT_ORACLE(lines_by_span(by_steps) == lines,
                          "drawing on span by span put the lines up elsewhere");
  WIRE_TEST_EXPECT_ORACLE(
      by_steps.view().backbone_bundle_variation(first.value.variation_id)->instances.size() ==
          at_once.view().backbone_bundle_variation(drawn.value.variation_id)->instances.size(),
      "a line that started midway does not belong to the route");

  std::string saved{};
  WIRE_TEST_EXPECT(by_steps.SerializeAuthoritative(&saved).ok, "the route could not be saved");
  CoreState loaded;
  const auto read = loaded.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT_ORACLE(read.ok && lines_by_span(loaded) == lines,
                          "the route did not load as it was saved: " + read.error);

  RouteBundleVariationInput denser = input;
  for (RandomBackboneBundleRule& rule : denser.rules) {
    if (rule.max_instances > 1) rule.max_instances += 3;
  }
  const auto applied = loaded.ApplyBackboneBundleVariation(first.value.variation_id, denser);
  WIRE_TEST_EXPECT(applied.ok, applied.error);
  CoreState dense_at_once;
  WIRE_TEST_EXPECT(dense_at_once
                       .GenerateBackboneBundleVariation(request_with(dense_at_once, {}, points), denser)
                       .ok,
                   "the denser route could not be drawn");
  WIRE_TEST_EXPECT_ORACLE(lines_by_span(loaded) == lines_by_span(dense_at_once),
                          "adding lines later put them up elsewhere");
  return valid_and_drawn(loaded, {});
}

bool C930_a_line_joining_two_others_continues_only_one() {
  using namespace city::wire;
  CoreState state;
  const RouteBundleVariationInput input = variation_input(0x11223344);
  const auto near = state.GenerateBackboneBundleVariation(request_with(state, {}, {{0, 0, 0}, {30, 0, 0}}), input);
  const auto far = state.GenerateBackboneBundleVariation(request_with(state, {}, {{90, 0, 0}, {60, 0, 0}}), input);
  WIRE_TEST_EXPECT(near.ok && far.ok, near.error + far.error);
  BackboneSpec joining = request_with(state, {}, {{30, 0, 0}, {60, 0, 0}});
  joining.path.node_specs = {pole_spec(0, near.value.generation.generated_pole_ids.back()),
                             pole_spec(1, far.value.generation.generated_pole_ids.back())};
  const auto joined = state.GenerateBackboneBundleVariation(joining, input);
  WIRE_TEST_EXPECT(joined.ok, joined.error);
  if (!valid_and_drawn(state, joined.value.generation.generated_span_ids)) return false;

  const auto again = state.GenerateBackboneBundleVariation(joining, input);
  WIRE_TEST_EXPECT_ORACLE(
      !again.ok && again.effective_failure_category() == CommitFailureCategory::kRequirementConstraint,
      "drawing the same span twice was not refused as already joined: " + again.error);

  std::string saved{};
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok, "the joined world could not be saved");
  CoreState loaded;
  const auto opened = loaded.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT(opened.ok, opened.error);
  return true;
}

bool C931_cables_round_a_corner_in_a_plain_arc_clear_of_the_pole() {
  using namespace city::wire;
  double deepest_straight = 0.0;
  for (const double turn_deg : {0.0, 45.0, 90.0, 110.0}) {
    CoreState state;
    const double turn = turn_deg * std::numbers::pi / 180.0;
    const auto drawn = state.GenerateBackboneBundleVariation(
        request_with(state, {}, {{-30, 0, 0}, {0, 0, 0}, {30 * std::cos(turn), 30 * std::sin(turn), 0}}),
        variation_input(0x11223344));
    WIRE_TEST_EXPECT(drawn.ok, drawn.error);
    const Pole& pole = *state.view().poles().find(drawn.value.generation.generated_pole_ids[1]);
    const PoleFrame frame = BuildPoleFrame(pole.world_transform, 0);
    int crossings = 0;
    for (const VisualCurvePart& part : state.view().visual_curve_parts().parts) {
      if (part.kind != VisualCurvePartKind::kNodePatch) continue;
      ++crossings;
      for (const Vec3d& point : part.samples) {
        const Vec3d from_axis = point - frame.origin;
        const double height = Dot(from_axis, frame.up);
        WIRE_TEST_EXPECT_ORACLE(
            Length(from_axis - ScaleVec(frame.up, height)) > state.view().pole_radius_at_height_m(pole, height) - 0.01,
            "a cable runs through the pole at " + std::to_string(turn_deg));
        const double hung = std::min(part.samples.front().z, part.samples.back().z) - point.z;
        if (turn_deg == 0.0) deepest_straight = std::max(deepest_straight, hung);
        WIRE_TEST_EXPECT_ORACLE(turn_deg < 90.0 || hung < 0.02,
                                "a cable still hangs in a loop round a square corner");
      }
    }
    WIRE_TEST_EXPECT_PRESENCE(crossings > 0, "no cable crosses the corner pole");
  }
  WIRE_TEST_EXPECT_PRESENCE(deepest_straight > 0.05, "no cable hangs where the line runs straight on");
  return true;
}

bool C950_a_cable_leaves_its_messenger_without_a_kink() {
  using namespace city::wire;
  const auto turn_deg = [](const Vec3d& before, const Vec3d& after) {
    const double cosine = Dot(before, after) / (Length(before) * Length(after));
    return std::acos(std::clamp(cosine, -1.0, 1.0)) * 180.0 / std::numbers::pi;
  };
  for (const double bend_deg : {0.0, 20.0}) {
    CoreState state;
    const double bend = bend_deg * std::numbers::pi / 180.0;
    const auto drawn = state.GenerateBackboneBundleVariation(
        request_with(state, {}, {{-30, 0, 0}, {0, 0, 0}, {30 * std::cos(bend), 30 * std::sin(bend), 0}}),
        variation_input(0x11223344));
    WIRE_TEST_EXPECT(drawn.ok, drawn.error);
    const auto& parts = state.view().visual_curve_parts().parts;
    int joins = 0;
    for (const VisualCurvePart& part : parts) {
      if (part.kind != VisualCurvePartKind::kNodePatch || part.samples.size() < 4) continue;
      for (const bool from_front : {true, false}) {
        std::vector<Vec3d> points = part.samples;
        if (!from_front) std::ranges::reverse(points);
        for (const VisualCurvePart& body : parts) {
          if (body.kind != VisualCurvePartKind::kEdgeBody || body.samples.size() < 2) continue;
          const bool at_front = Length(body.samples.front() - points.front()) < 1e-4;
          if (!at_front && Length(body.samples.back() - points.front()) >= 1e-4) continue;
          ++joins;
          const Vec3d arrives = at_front ? body.samples[0] - body.samples[1]
                                         : body.samples.back() - body.samples[body.samples.size() - 2];
          double turned = 0.0;
          double run_m = 0.0;
          for (std::size_t i = 0; i + 1 < points.size() && run_m < 0.15; ++i) {
            turned = std::max(turned, turn_deg(arrives, points[i + 1] - points[i]));
            run_m += Length(points[i + 1] - points[i]);
          }
          WIRE_TEST_EXPECT_ORACLE(turned < 12.0, "a cable turns " + std::to_string(turned) + " degrees right where it leaves its messenger");
        }
      }
    }
    WIRE_TEST_EXPECT_PRESENCE(joins > 4, "no cable crosses the pole");
  }
  return true;
}

bool C932_running_a_route_on_reads_no_more_as_the_world_grows() {
  using namespace city::wire;
  CoreState state;
  WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&state), "fixtures were refused");
  const RouteBundleVariationInput input = variation_input(0x11223344);
  double y = 0.0;
  std::string failed{};
  const auto rows_read_running_on = [&]() -> std::size_t {
    y += 60.0;
    const auto drawn =
        state.GenerateBackboneBundleVariation(request_with(state, {}, {{0, y, 0}, {30, y, 0}, {60, y, 0}}), input);
    if (!drawn.ok) failed = drawn.error;
    if (!drawn.ok) return 0;
    BackboneSpec onward = request_with(state, {}, {{60, y, 0}, {90, y + 4, 0}});
    onward.path.node_specs = {pole_spec(0, drawn.value.generation.generated_pole_ids.back())};
    instrumentation::reset();
    const auto extended = state.GenerateBackboneBundleVariation(onward, input);
    if (!extended.ok) failed = extended.error;
    return instrumentation::snapshot().row_binding_visit_count;
  };
  const std::size_t early = rows_read_running_on();
  for (int route = 0; route < 6; ++route) rows_read_running_on();
  const std::size_t late = rows_read_running_on();
  WIRE_TEST_EXPECT(failed.empty(), failed);
  WIRE_TEST_EXPECT_PRESENCE(early > 0, "the probe measured no row work at all");
  // A pole's lines come and go, so two alike routes differ by a few rows.
  WIRE_TEST_EXPECT_ORACLE(late < early + early / 4, "running a route on read " + std::to_string(late) + " rows against " +
                                             std::to_string(early) + " in a smaller world");
  return true;
}

bool C934_an_edit_copies_only_the_records_it_touches() {
  using namespace city::wire;
  const auto copied = [](int routes, std::string* why) -> std::size_t {
    CoreState state;
    EditResult<GenerateBackboneBundleVariationResult> last{};
    for (int row = 0; row < routes; ++row) {
      const double y = 60.0 * row;
      last = state.GenerateBackboneBundleVariation(request_with(state, {}, {{0, y, 0}, {30, y, 0}, {60, y, 0}}),
                                                   counted_input(7 + row, 2, 2, 2));
      if (!last.ok) { *why = last.error; return 0; }
    }
    const ObjectId tip = last.value.generation.generated_pole_ids.back();
    const Vec3d at = state.view().poles().find(tip)->world_transform.position;
    BackboneSpec onward = request_with(state, {}, {at, at + Vec3d{30, 0, 0}});
    onward.path.node_specs = {pole_spec(0, tip)};
    // A kept version shares every page, so writing one detaches it.
    const CoreState kept = state;
    page_copies = {};
    const auto picked =
        state.ResolveBranchPick(midspan_pick(last.value.generation.generated_span_ids.front()), {});
    const auto extended = state.ExtendBackboneBundleVariation(last.value.variation_id, onward);
    if (!picked.ok || !extended.ok) { *why = picked.error + extended.error; return 0; }
    return page_copies.records;
  };
  std::string why;
  const std::size_t small = copied(2, &why);
  const std::size_t large = copied(16, &why);
  WIRE_TEST_EXPECT(small > 0 && large > 0, why);
  WIRE_TEST_EXPECT_ORACLE(large < small * 2, "one edit copied " + std::to_string(large) +
                                                 " records in the larger world vs " + std::to_string(small));
  return true;
}

bool C933_lines_branching_in_midair_each_tap_a_line_of_their_own() {
  using namespace city::wire;
  bool spread = false;
  for (std::uint64_t seed = 1; seed <= 4; ++seed) {
    CoreState state;
    const auto main = state.GenerateBackboneBundleVariation(
        request_with(state, {}, {{0, 0, 0}, {30, 0, 0}}), counted_input(0x11223344, 1, 3, 2));
    WIRE_TEST_EXPECT(main.ok, main.error);
    const RouteBundleVariationInput input = counted_input(seed, 3, 4, 2);
    ResolveBranchPickOptions options{};
    for (const auto& rule : input.rules) options.selected_bundle_template_ids.push_back(rule.bundle_template_id);
    const auto picked =
        state.ResolveBranchPick(midspan_pick(main.value.generation.generated_span_ids.front()), options);
    WIRE_TEST_EXPECT(picked.ok && picked.value.support_kind == SupportKind::kMidair,
                     "the pick did not land between the poles: " + picked.error);
    BackboneSpec branch = request_with(state, {}, {picked.value.position, {15, 30, 0}});
    branch.path.node_specs = {midair_spec(0, picked.value.resolved_node_id)};
    const auto drawn = state.GenerateBackboneBundleVariation(branch, input);
    WIRE_TEST_EXPECT(drawn.ok, drawn.error);

    const CoreView view = state.view();
    std::set<ObjectId> tapped{};
    std::map<BundleTemplateId, std::vector<std::pair<double, double>>> heights{};
    for (ObjectId span_id : drawn.value.generation.generated_span_ids) {
      const SpanLayoutRule* rule = view.cache_state().span_layout_cache.rules_view(span_id).rule;
      WIRE_TEST_EXPECT(rule != nullptr, "a branch span kept no layout rule");
      for (const EndpointLayoutRule* end : {&rule->start, &rule->end}) {
        if (!end->source_projection.valid()) continue;
        const ObjectId line_id = end->source_projection.source_edge_bundle_id;
        WIRE_TEST_EXPECT_ORACLE(tapped.insert(line_id).second, "two lines of a branch meet at one line");
        const Bundle& own = *view.bundles().find(view.spans().find(span_id)->bundle_id);
        heights[own.bundle_template_id].emplace_back(
            own.height_m, view.bundles().find(view.backbone_edge_bundle(line_id)->bundle_id)->height_m);
      }
    }
    for (auto& [kind, lines] : heights) {
      std::ranges::sort(lines);
      WIRE_TEST_EXPECT_ORACLE(std::ranges::is_sorted(lines, {}, &std::pair<double, double>::second),
                              "two lines of a branch swap places on the way to their taps");
      spread = spread || lines.size() > 1;
    }
  }
  WIRE_TEST_EXPECT_PRESENCE(spread, "no branch carries two lines of one kind");
  return true;
}

bool C925_restyling_a_joined_route_counts_the_lines_it_shares() {
  using namespace city::wire;
  constexpr BundleTemplateId kLine = kDefaultCommunicationBundleTemplateId;
  bool mixed = false;
  for (std::uint64_t seed = 1; seed <= 40 && !mixed; ++seed) {
    CoreState state;
    const auto first = state.GenerateBackboneBundleVariation(
        request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}),
        counted_input(0x11223344, 2, 3, 1));
    WIRE_TEST_EXPECT(first.ok, first.error);
    const ObjectId far_pole = first.value.generation.generated_pole_ids.front();
    const ObjectId anchor = first.value.generation.generated_pole_ids.back();
    BackboneSpec branch = request_with(
        state, {},
        {state.view().poles().find(anchor)->world_transform.position, {30.0, 40.0, 0.0}});
    branch.path.node_specs = {pole_spec(0, anchor)};
    const auto second =
        state.GenerateBackboneBundleVariation(branch, counted_input(seed, 2, 3, 1));
    WIRE_TEST_EXPECT(second.ok, second.error);
    const SavedBackboneBundleVariation* route =
        state.view().backbone_bundle_variation(second.value.variation_id);
    const auto own_lines = std::ranges::count_if(
        route->instances, [&](const SavedBackboneBundleVariationInstance& instance) {
          return state.view().bundles().find(instance.bundle_id)->bundle_template_id == kLine;
        });
    const ObjectId tip = second.value.generation.generated_pole_ids.back();
    const auto before = kinds_at_pole(state, tip);
    if (own_lines == 0 || before.at(kLine) <= own_lines) continue;
    mixed = true;
    const auto first_before = kinds_at_pole(state, far_pole);

    for (const auto& [restyle_seed, count] : std::vector<std::pair<std::uint64_t, int>>{
             {seed, 4}, {seed + 1000, 4}, {seed + 1000, 3}, {seed + 1000, 5}}) {
      const auto applied = state.ApplyBackboneBundleVariation(
          second.value.variation_id, counted_input(restyle_seed, 2, count, 1));
      WIRE_TEST_EXPECT_DIFFERENTIAL(applied.ok,
                                    "a joined route could not be restyled: " + applied.error);
      auto expected = before;
      expected[kLine] = count;
      WIRE_TEST_EXPECT_ORACLE(kinds_at_pole(state, tip) == expected,
                              "the branch does not carry the lines it was asked for");
      WIRE_TEST_EXPECT_ORACLE(kinds_at_pole(state, far_pole) == first_before,
                              "restyling the branch changed the route it joined");
      if (!valid_and_drawn(state, {})) return false;
    }

    const auto original = state.ApplyBackboneBundleVariation(
        first.value.variation_id, counted_input(0x11223344, 2, 4, 1));
    WIRE_TEST_EXPECT(original.ok, original.error);
    WIRE_TEST_EXPECT_ORACLE(kinds_at_pole(state, far_pole).at(kLine) == 4,
                            "the first route counted a later route's lines as its own");
    if (!valid_and_drawn(state, {})) return false;
  }
  WIRE_TEST_EXPECT_PRESENCE(mixed, "no branch mixes shared lines with some of its own");
  return true;
}

bool C926_restyling_a_midair_route_leaves_out_what_never_came() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}),
      counted_input(0x11223344, 2, 2, 1));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const RouteBundleVariationInput descriptor = counted_input(0x55667788, 2, 2, 1);
  ResolveBranchPickOptions options{};
  for (const auto& rule : descriptor.rules) {
    options.selected_bundle_template_ids.push_back(rule.bundle_template_id);
  }
  const auto picked = state.ResolveBranchPick(
      midspan_pick(first.value.generation.generated_span_ids.front()), options);
  WIRE_TEST_EXPECT(picked.ok, picked.error);
  BackboneSpec branch = request_with(state, {}, {picked.value.position, {15.0, 30.0, 0.0}});
  branch.path.node_specs = {midair_spec(0, picked.value.resolved_node_id)};
  const auto second = state.GenerateBackboneBundleVariation(branch, descriptor);
  WIRE_TEST_EXPECT(second.ok, second.error);
  const ObjectId tip = second.value.generation.generated_pole_ids.back();
  const auto before = kinds_at_pole(state, tip);
  WIRE_TEST_EXPECT_PRESENCE(!before.contains(kDefaultHighVoltageBundleTemplateId),
                            "high voltage branched in midair, so nothing was left out");

  for (int count : {3, 1}) {
    const auto applied = state.ApplyBackboneBundleVariation(
        second.value.variation_id, counted_input(0x99aabbcc, 2, count, 1));
    WIRE_TEST_EXPECT_DIFFERENTIAL(applied.ok,
                                  "a midair route could not be restyled: " + applied.error);
    auto expected = before;
    expected[kDefaultCommunicationBundleTemplateId] = count;
    WIRE_TEST_EXPECT_ORACLE(kinds_at_pole(state, tip) == expected,
                            "the midair route does not carry the lines it was asked for");
    if (!valid_and_drawn(state, {})) return false;
  }
  return true;
}

bool C957_a_route_runs_beside_a_midair_branch() {
  using namespace city::wire;
  CoreState state;
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}}),
      counted_input(0x11223344, 4, 4, 1));
  WIRE_TEST_EXPECT(first.ok, first.error);
  const RouteBundleVariationInput descriptor = counted_input(0x55667788, 2, 2, 1);
  ResolveBranchPickOptions options{};
  for (const auto& rule : descriptor.rules) options.selected_bundle_template_ids.push_back(rule.bundle_template_id);
  ObjectId source = first.value.generation.generated_span_ids.front();
  ObjectId tip = kInvalidObjectId;
  // A branch, and a branch of the branch: neither has a high voltage line.
  for (const auto& [from, to] : {std::pair{Vec3d{15.0, 0.0, 0.0}, Vec3d{15.0, 40.0, 0.0}},
                                 std::pair{Vec3d{15.0, 20.0, 0.0}, Vec3d{45.0, 20.0, 0.0}}}) {
    PickResult pick = midspan_pick(source);
    pick.hit_pos_world = from;
    const auto picked = state.ResolveBranchPick(pick, options);
    WIRE_TEST_EXPECT(picked.ok, picked.error);
    BackboneSpec branch = request_with(state, {}, {picked.value.position, to});
    branch.path.node_specs = {midair_spec(0, picked.value.resolved_node_id)};
    const auto laid = state.GenerateBackboneBundleVariation(branch, descriptor);
    WIRE_TEST_EXPECT(laid.ok, laid.error);
    source = laid.value.generation.generated_span_ids.front();
    tip = laid.value.generation.generated_pole_ids.back();
    WIRE_TEST_EXPECT_PRESENCE(!kinds_at_pole(state, tip).contains(kDefaultHighVoltageBundleTemplateId),
                              "a branch lacks no kind of line");
  }

  BackboneSpec beside = request_with(state, {}, {{45.0, 20.0, 0.0}, {-5.0, 18.0, 0.0}, {-35.0, 17.0, 0.0}});
  beside.path.node_specs = {pole_spec(0, tip)};
  const auto third = state.GenerateBackboneBundleVariation(beside, descriptor);
  WIRE_TEST_EXPECT_DIFFERENTIAL(third.ok, "a line the branch lacks refused the route beside it: " + third.error);
  WIRE_TEST_EXPECT_ORACLE(kinds_at_pole(state, third.value.generation.generated_pole_ids.back())
                              .contains(kDefaultHighVoltageBundleTemplateId),
                          "the route lost a line for what is beside it");
  return valid_and_drawn(state, {});
}

bool C856_route_bundle_variation_is_seed_stable_and_seed_sensitive() {
  city::wire::CoreState state;
  const auto first = state.ResolveRouteBundleVariation(variation_input(0x10203040));
  const auto repeat = state.ResolveRouteBundleVariation(variation_input(0x10203040));
  const auto other = state.ResolveRouteBundleVariation(variation_input(0x50607080));
  return first.ok && repeat.ok && other.ok && same_specs(first.value, repeat.value) &&
         !same_specs(first.value, other.value);
}

bool C857_route_bundle_variation_obeys_side_envelopes() {
  city::wire::CoreState state;
  auto input = variation_input(0x12345678);
  // Room for every line at its widest spacing, so none has to go above.
  input.rules[1].height_max_m = 8.8;
  input.rules[2].height_max_m = input.rules[3].height_max_m = 6.5;
  const auto resolved = state.ResolveRouteBundleVariation(input);
  if (!resolved.ok || resolved.value.size() < 4) return false;
  for (std::size_t i = 0; i < resolved.value.size(); ++i) {
    const auto& spec = resolved.value[i];
    const auto* rule = rule_for(input.rules, spec.bundle_template_id);
    if (rule == nullptr || spec.lateral_m >= 0.0 ||
        -spec.lateral_m < rule->lateral_abs_min_m - 1e-12 ||
        spec.height_m < rule->height_min_m - 1e-12 ||
        spec.height_m > rule->height_max_m + 1e-12) return false;
    for (std::size_t j = 0; j < i; ++j) {
      const auto& other = resolved.value[j];
      if (std::abs(spec.lateral_m - other.lateral_m) < 0.1 - 1e-9 &&
          std::abs(spec.height_m - other.height_m) < 0.1 - 1e-9) return false;
    }
  }
  return true;
}

bool C948_lines_lie_apart_as_seen_from_the_road() {
  using namespace city::wire;
  const CoreState state;
  const VariationSettings& settings = state.view().variation_settings();
  int apart = 0;
  int seen = 0;
  for (std::uint64_t seed = 1; seed <= 40; ++seed) {
    RouteBundleVariationInput input = variation_input(seed);
    input.rules = {{kDefaultCommunicationBundleTemplateId, 4, 4, 1, 5.4, 6.9, 0.12, 0.85}};
    const auto resolved = state.ResolveRouteBundleVariation(input);
    WIRE_TEST_EXPECT(resolved.ok, resolved.error);
    const Vec3d place{static_cast<double>(seed) * 31.0, 7.0, 0.0};
    std::vector<double> out{};
    for (const auto& spec : resolved.value) {
      out.push_back(-SeatedLateralM(settings, place, ConnectionCategory::kCommunication, spec.lateral_m));
      WIRE_TEST_EXPECT_ORACLE(out.back() > 0.0 && out.back() < 1.3, "a line sits off its arm");
    }
    std::ranges::sort(out);
    ++seen;
    if (out.back() - out.front() > 0.25) ++apart;
  }
  WIRE_TEST_EXPECT_ORACLE(apart * 10 > seen * 8, "the lines of a route hang one above the other, " +
                                                     std::to_string(apart) + " of " + std::to_string(seen) + " apart");
  return true;
}

bool C955_communication_lines_trade_places_along_a_route() {
  using namespace city::wire;
  const CoreState state;
  const VariationSettings& settings = state.view().variation_settings();
  const PoleTypeDefinition& type = state.view().pole_types().begin()->second;
  const auto band = std::ranges::find(type.port_bands, ConnectionCategory::kCommunication, &PortPlacementBand::category);
  WIRE_TEST_EXPECT(band != type.port_bands.end(), "a pole without communication lines");
  double low = band->height_min_m;
  double high = band->height_max_m;
  for (const PortPlacementBand& held : type.port_bands) {
    const bool strapped = held.category == ConnectionCategory::kCommunication ||
                          held.category == ConnectionCategory::kOptical || held.category == ConnectionCategory::kDrop;
    if (!held.enabled || !strapped) continue;
    low = std::min(low, held.height_min_m);
    high = std::max(high, held.height_max_m);
  }
  const auto seated = [&](double x, double height_m) {
    Pole pole{};
    pole.world_transform.position = {x, 7.0, 0.0};
    PortPlacementBand placed = *band;
    placed.height_center_m = height_m;
    return height_m + DressingForBand(settings, pole, type, placed).height_offset_m;
  };
  const double middle = 0.5 * (low + high);
  int traded = 0;
  bool above = seated(0.0, middle + 0.05) > seated(0.0, middle - 0.05);
  for (int at = 1; at <= 40; ++at) {
    const bool now = seated(at * 30.0, middle + 0.05) > seated(at * 30.0, middle - 0.05);
    traded += now != above ? 1 : 0;
    above = now;
  }
  WIRE_TEST_EXPECT_ORACLE(traded >= 8 && traded <= 32, "two lines traded places " + std::to_string(traded) + " times in 40 spans");
  return true;
}

bool C858_route_bundle_variation_creates_only_requested_authoritative_topology() {
  using namespace city::wire;
  CoreState state;
  RouteBundleVariationInput input{};
  input.route_seed = 77;
  input.preferred_side_sign = -1;
  input.pole_type_id = 2;
  input.rules = {
      {kDefaultCommunicationBundleTemplateId, 2, 3, 1, 5.0, 5.8, 0.12, 0.50},
      {kDefaultOpticalBundleTemplateId, 1, 2, 1, 4.9, 5.7, 0.12, 0.50},
  };
  const auto resolved = state.ResolveRouteBundleVariation(input);
  if (!resolved.ok || resolved.value.empty()) return false;
  const auto generated = state.GenerateFromBackboneSpec(request_with(state, resolved.value));
  if (!generated.ok || state.view().bundles().size() != resolved.value.size() ||
      state.view().backbone().edge_bundles.size() != resolved.value.size() ||
      state.view().backbone().span_bindings.empty() || state.view().backbone().port_bindings.empty()) return false;
  return std::ranges::all_of(state.view().bundles().items(), [](const Bundle& bundle) {
    const BundleTemplateId id = bundle.bundle_template_id;
    return id == kDefaultCommunicationBundleTemplateId || id == kDefaultOpticalBundleTemplateId;
  });
}

bool C860_route_bundle_variation_survives_save_load_and_acute_corner() {
  city::wire::CoreState state;
  const auto resolved = state.ResolveRouteBundleVariation(variation_input(0x31415926));
  if (!resolved.ok) return false;
  const auto generated = state.GenerateFromBackboneSpec(request_with(
      state, resolved.value, {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {5.0, 1.5, 0.0}}));
  if (!generated.ok) return false;
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  std::unordered_map<std::uint64_t, std::pair<double, double>> placements{};
  for (const auto& bundle : state.view().bundles().items()) {
    placements[bundle.placement_key] = {bundle.height_m, bundle.lateral_m};
  }
  std::string saved{};
  if (!state.SerializeAuthoritative(&saved).ok) return false;
  city::wire::CoreState loaded;
  if (!loaded.DeserializeAuthoritative(saved).ok || loaded.view().bundles().size() != placements.size()) return false;
  for (const auto& bundle : loaded.view().bundles().items()) {
    const auto found = placements.find(bundle.placement_key);
    if (found == placements.end() || found->second.first != bundle.height_m ||
        found->second.second != bundle.lateral_m) return false;
  }
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(loaded);
  return true;
}

bool C861_route_bundle_variation_incremental_extension_preserves_existing_output() {
  city::wire::CoreState state;
  auto resolved = state.ResolveRouteBundleVariation(variation_input(0x27182818));
  if (!resolved.ok) return false;
  for (city::wire::BackboneBundleSpec& line : resolved.value) line.comes_and_goes = false;
  const auto first = state.GenerateFromBackboneSpec(request_with(state, resolved.value));
  if (!first.ok || first.value.generated_pole_ids.size() != 2 ||
      first.value.bundle_ids.size() != resolved.value.size()) return false;
  const std::vector<city::wire::ObjectId> existing_spans = first.value.generated_span_ids;
  const city::wire::ObjectId endpoint_id = first.value.generated_pole_ids.back();
  const city::wire::Pole* endpoint = state.view().poles().find(endpoint_id);
  if (endpoint == nullptr) return false;
  auto continued_bundles = resolved.value;
  for (std::size_t index = 0; index < continued_bundles.size(); ++index) {
    continued_bundles[index].source_bundle_id = first.value.bundle_ids[index];
  }
  auto extension = request_with(state, continued_bundles,
                                {endpoint->world_transform.position, {22.0, 4.0, 0.0}});
  extension.path.node_specs = {pole_spec(0, endpoint_id)};
  const auto second = state.GenerateFromBackboneSpec(extension);
  if (!second.ok || second.value.generated_span_ids.empty()) return false;
  if (!std::ranges::all_of(existing_spans, [&](city::wire::ObjectId span_id) {
        return state.view().spans().find(span_id) != nullptr;
      })) return false;
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

bool C882_backbone_variation_descriptor_is_atomically_associated_and_persisted() {
  using namespace city::wire;
  CoreState state;
  BackboneSpec request = request_with(state, {});
  const RouteBundleVariationInput descriptor = variation_input(0x8820102);
  const auto generated =
      state.GenerateBackboneBundleVariation(request, descriptor);
  const SavedBackboneBundleVariation* saved_descriptor =
      generated.ok
          ? state.view().backbone_bundle_variation(
                generated.value.variation_id)
          : nullptr;
  WIRE_TEST_EXPECT_ANCHOR(
      generated.ok && saved_descriptor != nullptr &&
          saved_descriptor->descriptor.route_seed == descriptor.route_seed &&
          saved_descriptor->descriptor.rules.size() == descriptor.rules.size() &&
          saved_descriptor->instances.size() ==
              generated.value.generation.bundle_ids.size(),
      generated.error.empty()
          ? "variation descriptor was not associated with exact generated scope"
          : generated.error);

  std::map<std::uint64_t, ObjectId> identities{};
  for (const auto& instance : saved_descriptor->instances) {
    const Bundle* bundle = state.view().bundles().find(instance.bundle_id);
    WIRE_TEST_EXPECT_PRESENCE(
        bundle != nullptr && bundle->placement_key == instance.placement_key,
        "variation descriptor instance does not reference exact concrete Bundle");
    identities.emplace(instance.placement_key, instance.bundle_id);
  }
  std::string serialized{};
  WIRE_TEST_EXPECT_PRESENCE(state.SerializeAuthoritative(&serialized).ok,
                            "variation descriptor save failed");
  CoreState loaded;
  WIRE_TEST_EXPECT_PRESENCE(loaded.DeserializeAuthoritative(serialized).ok,
                            "variation descriptor load failed");
  const SavedBackboneBundleVariation* loaded_descriptor =
      loaded.view().backbone_bundle_variation(generated.value.variation_id);
  std::string resaved{};
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      loaded_descriptor != nullptr &&
          loaded_descriptor->descriptor.route_seed == descriptor.route_seed &&
          loaded_descriptor->instances.size() == identities.size() &&
          loaded.SerializeAuthoritative(&resaved).ok && serialized == resaved,
      "variation descriptor did not survive save-load-save without reroll");
  for (const auto& instance : loaded_descriptor->instances) {
    const auto expected = identities.find(instance.placement_key);
    WIRE_TEST_EXPECT_ANCHOR(
        expected != identities.end() && expected->second == instance.bundle_id,
        "load changed a persisted variation placement identity");
  }

  CoreState malformed = loaded;
  auto& malformed_variations =
      CoreStateTestHook::backbone_bundle_variations(malformed);
  if (malformed_variations.empty()) return false;
  malformed_variations.front().descriptor.rules.clear();
  const ValidationResult malformed_validation =
      CoreStateTestHook::validate(malformed);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !malformed_validation.ok() &&
          std::ranges::any_of(
              malformed_validation.issues, [](const ValidationIssue& issue) {
                return issue.code ==
                       "BackboneBundleVariationDescriptorInvalid";
              }),
      "Validate accepted a malformed persisted variation descriptor");

  CoreState changed_resolver_input = loaded;
  auto& changed_variations =
      CoreStateTestHook::backbone_bundle_variations(changed_resolver_input);
  changed_variations.front().descriptor.route_seed ^= 0x5a5a5a5aULL;
  const ValidationResult changed_seed_validation =
      CoreStateTestHook::validate(changed_resolver_input);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      changed_seed_validation.ok(),
      "persistent validation reran the current resolver against saved concrete instances");

  std::string malformed_archive = serialized;
  malformed_archive.replace(0, std::string("wire_state_b3").size(),
                            "wire_state_v4");
  CoreState load_target = loaded;
  std::string load_before{};
  std::string load_after{};
  WIRE_TEST_EXPECT_PRESENCE(
      load_target.SerializeAuthoritative(&load_before).ok,
      "malformed variation load fixture save failed");
  const auto malformed_load =
      load_target.DeserializeAuthoritative(malformed_archive);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !malformed_load.ok &&
          load_target.SerializeAuthoritative(&load_after).ok &&
          load_before == load_after,
      "Deserialize accepted an obsolete schema or mutated state");

  CoreState failed;
  std::string before{};
  WIRE_TEST_EXPECT_PRESENCE(failed.SerializeAuthoritative(&before).ok,
                            "variation failure fixture save failed");
  RouteBundleVariationInput impossible = descriptor;
  impossible.rules = {{kDefaultLowVoltageBundleTemplateId, 2, 1, 1,
                       7.0, 7.0, 0.2, 0.2}};
  const auto rejected = failed.GenerateBackboneBundleVariation(
      request_with(failed, {}), impossible);
  std::string after{};
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !rejected.ok && failed.SerializeAuthoritative(&after).ok &&
          before == after,
      "failed variation generation partially persisted descriptor or topology");
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(loaded);
  return true;
}

bool C883_backbone_variation_apply_reconciles_concrete_scope_atomically() {
  using namespace city::wire;
  CoreState state;
  RouteBundleVariationInput initial{};
  initial.route_seed = 0x8830102;
  initial.preferred_side_sign = -1;
  initial.pole_type_id = 2;
  initial.rules = {{kDefaultCommunicationBundleTemplateId, 1, 1, 1,
                    5.1, 5.1, 0.20, 0.20}};
  const auto generated = state.GenerateBackboneBundleVariation(
      request_with(state, {}), initial);
  if (!generated.ok) return false;
  const ObjectId variation_id = generated.value.variation_id;
  const SavedBackboneBundleVariation* before =
      state.view().backbone_bundle_variation(variation_id);
  if (before == nullptr || before->instances.size() != 1) return false;
  const std::uint64_t surviving_key = before->instances.front().placement_key;
  const ObjectId surviving_id = before->instances.front().bundle_id;

  std::string neutral_before{};
  std::string neutral_after{};
  WIRE_TEST_EXPECT_PRESENCE(
      state.SerializeAuthoritative(&neutral_before).ok,
      "neutral variation Apply fixture save failed");
  const auto neutral =
      state.ApplyBackboneBundleVariation(variation_id, initial);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      neutral.ok && state.SerializeAuthoritative(&neutral_after).ok &&
          neutral_before == neutral_after,
      neutral.error.empty()
          ? "neutral variation Apply changed authoritative state"
          : neutral.error);

  RouteBundleVariationInput denser = initial;
  denser.rules.front().min_instances = 2;
  denser.rules.front().max_instances = 2;
  denser.rules.front().height_min_m = 5.25;
  denser.rules.front().height_max_m = 5.25;
  denser.rules.front().lateral_abs_min_m = 0.30;
  denser.rules.front().lateral_abs_max_m = 0.60;
  const auto applied = state.ApplyBackboneBundleVariation(variation_id, denser);
  const SavedBackboneBundleVariation* after =
      state.view().backbone_bundle_variation(variation_id);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      applied.ok && applied.value && after != nullptr &&
          after->instances.size() == 2,
      applied.error.empty() ? "variation density Apply did not add one instance"
                            : applied.error);
  const auto survivor = std::ranges::find_if(
      after->instances, [surviving_key](const auto& instance) {
        return instance.placement_key == surviving_key;
      });
  const Bundle* surviving_bundle =
      survivor == after->instances.end()
          ? nullptr
          : state.view().bundles().find(survivor->bundle_id);
  WIRE_TEST_EXPECT_ANCHOR(
      survivor != after->instances.end() && survivor->bundle_id == surviving_id &&
          surviving_bundle != nullptr && surviving_bundle->height_m == 5.25 &&
          surviving_bundle->lateral_m <= -0.30,
      "variation Apply did not preserve survivor identity while updating placement");

  std::string manual_before{};
  WIRE_TEST_EXPECT_PRESENCE(state.SerializeAuthoritative(&manual_before).ok,
                            "manual-edit boundary snapshot save failed");
  const auto manual = state.UpdateBackboneBundlePlacement(
      surviving_id, true, 5.4, -0.4, 0.2);
  std::string manual_after{};
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !manual.ok && state.SerializeAuthoritative(&manual_after).ok &&
          manual_before == manual_after,
      "recipe-backed Bundle accepted an individual placement edit");

  std::string stable_before{};
  WIRE_TEST_EXPECT_PRESENCE(state.SerializeAuthoritative(&stable_before).ok,
                            "variation Apply failure snapshot save failed");
  RouteBundleVariationInput impossible = denser;
  impossible.rules.front().min_instances = 3;
  impossible.rules.front().max_instances = 3;
  impossible.rules.front().height_min_m = 5.0;
  impossible.rules.front().height_max_m = 5.0;
  impossible.rules.front().lateral_abs_min_m = 0.2;
  impossible.rules.front().lateral_abs_max_m = 0.2;
  impossible.rules.front().max_instances = 2;
  const auto rejected =
      state.ApplyBackboneBundleVariation(variation_id, impossible);
  std::string stable_after{};
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !rejected.ok && state.SerializeAuthoritative(&stable_after).ok &&
          stable_before == stable_after,
      "failed variation Apply changed descriptor or physical authority");

  CoreState fixed_state;
  RouteBundleVariationInput fixed_descriptor{};
  fixed_descriptor.route_seed = 0x8830201;
  fixed_descriptor.preferred_side_sign = -1;
  fixed_descriptor.pole_type_id = 1;
  fixed_descriptor.rules = {{kDefaultLowVoltageBundleTemplateId, 1, 1, 1,
                             7.1, 7.1, 0.25, 0.25}};
  BackboneSpec fixed_request = line_req(fixed_state);
  fixed_request.pole_type_id = 1;
  fixed_request.bundles.clear();
  const auto fixed_generated = fixed_state.GenerateBackboneBundleVariation(
      fixed_request, fixed_descriptor);
  if (!fixed_generated.ok) return false;
  fixed_descriptor.rules.front().height_min_m = 7.5;
  fixed_descriptor.rules.front().height_max_m = 7.5;
  const auto fixed_applied = fixed_state.ApplyBackboneBundleVariation(
      fixed_generated.value.variation_id, fixed_descriptor);
  WIRE_TEST_EXPECT_ANCHOR(
      fixed_applied.ok,
      fixed_applied.error.empty()
          ? "fixed-count variation Apply did not use the template count contract"
          : fixed_applied.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(fixed_state);
  return true;
}

bool C884_backbone_variation_zero_count_retires_and_readd_is_unsupported() {
  using namespace city::wire;
  CoreState state;
  RouteBundleVariationInput one{};
  one.route_seed = 0x8840102;
  one.preferred_side_sign = -1;
  one.pole_type_id = 2;
  one.rules = {{kDefaultCommunicationBundleTemplateId, 1, 1, 1,
                5.2, 5.2, 0.25, 0.25}};
  const auto generated = state.GenerateBackboneBundleVariation(
      request_with(state, {},
                   {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0},
                    {18.0, 3.0, 0.0}}),
      one);
  if (!generated.ok || generated.value.generation.bundle_ids.size() != 1) {
    return false;
  }
  const ObjectId variation_id = generated.value.variation_id;
  const ObjectId retired_bundle_id =
      generated.value.generation.bundle_ids.front();

  RouteBundleVariationInput zero = one;
  zero.rules.front().min_instances = 0;
  zero.rules.front().max_instances = 0;
  const auto removed = state.ApplyBackboneBundleVariation(variation_id, zero);
  const SavedBackboneBundleVariation* empty =
      state.view().backbone_bundle_variation(variation_id);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      removed.ok && removed.value && empty != nullptr &&
          empty->instances.empty() &&
          state.view().bundles().find(retired_bundle_id) == nullptr &&
          state.view().backbone().edge_bundles.empty() &&
          state.view().backbone().edges.empty() &&
          state.view().backbone().row_continuities.empty(),
      removed.error.empty()
          ? "zero-count Apply retained live or dormant Bundle topology"
          : removed.error);

  std::string zero_archive{};
  CoreState loaded;
  WIRE_TEST_EXPECT_ANCHOR(
      state.SerializeAuthoritative(&zero_archive).ok &&
          loaded.DeserializeAuthoritative(zero_archive).ok &&
          loaded.view().backbone_bundle_variation(variation_id) != nullptr &&
          loaded.view().backbone_bundle_variation(variation_id)
              ->instances.empty() &&
          loaded.view().backbone().edges.empty(),
      "current zero-count variation did not roundtrip without replay topology");

  std::string before_readd{};
  std::string after_readd{};
  if (!loaded.SerializeAuthoritative(&before_readd).ok) return false;
  const auto rejected =
      loaded.ApplyBackboneBundleVariation(variation_id, one);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !rejected.ok &&
          rejected.error.find("zero-instance variation has no live exact membership source") !=
              std::string::npos &&
          loaded.SerializeAuthoritative(&after_readd).ok &&
          before_readd == after_readd,
      "zero-to-one Apply inferred deleted membership or changed authority");
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(loaded);
  return true;
}

bool C885_backbone_variation_apply_preserves_branch_cross_sharp_membership() {
  using namespace city::wire;
  CoreState state;
  RouteBundleVariationInput one{};
  one.route_seed = 0x8850102;
  one.preferred_side_sign = -1;
  one.pole_type_id = 2;
  one.rules = {{kDefaultCommunicationBundleTemplateId, 1, 1, 1,
                5.2, 5.2, 0.25, 0.25}};
  const auto generated = state.GenerateBackboneBundleVariation(
      request_with(state, {},
                   {{0.0, 0.0, 0.0}, {10.0, 0.0, 0.0},
                    {1.339745962155614, 5.0, 0.0}}),
      one);
  if (!generated.ok || generated.value.generation.generated_pole_ids.size() != 3 ||
      generated.value.generation.bundle_ids.size() != 1) return false;
  const ObjectId variation_id = generated.value.variation_id;
  const ObjectId bundle_id = generated.value.generation.bundle_ids.front();
  const Bundle* bundle = state.view().bundles().find(bundle_id);
  const Pole* junction = state.view().poles().find(
      generated.value.generation.generated_pole_ids[1]);
  if (bundle == nullptr || junction == nullptr) return false;
  BackboneBundleSpec concrete{};
  concrete.bundle_template_id = bundle->bundle_template_id;
  concrete.placement_key = bundle->placement_key;
  concrete.layer = SpanLayer::kCommunication;
  concrete.count = bundle->conductor_count;
  concrete.placement_explicit = true;
  concrete.height_m = bundle->height_m;
  concrete.lateral_m = bundle->lateral_m;
  concrete.spacing_m = bundle->spacing_override_m;
  concrete.existing_bundle_id = bundle_id;
  BackboneSpec crossing = request_with(
      state, {concrete},
      {{10.0, -8.0, 0.0}, junction->world_transform.position,
       {18.0, 2.0, 0.0}});
  crossing.path.node_specs = {
      pole_spec(1, generated.value.generation.generated_pole_ids[1])};
  std::string partial_before{};
  std::string partial_after{};
  WIRE_TEST_EXPECT_PRESENCE(
      state.SerializeAuthoritative(&partial_before).ok,
      "partial variation Extend fixture save failed");
  const auto partial =
      state.ExtendBackboneBundleVariation(variation_id, crossing);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      !partial.ok && state.SerializeAuthoritative(&partial_after).ok &&
          partial_before == partial_after,
      "variation Extend accepted caller-owned partial Bundle membership");
  crossing.bundles.clear();
  const auto extended =
      state.ExtendBackboneBundleVariation(variation_id, crossing);
  const SavedBackboneBundleVariation* extended_descriptor =
      state.view().backbone_bundle_variation(variation_id);
  if (!extended.ok || extended_descriptor == nullptr ||
      extended_descriptor->instances.size() != 1) return false;
  const ObjectId anchor_bundle_id =
      extended_descriptor->instances.front().bundle_id;
  std::set<ObjectId> anchor_edge_bundle_ids{};
  for (const SavedBackboneEdgeBundle& edge_bundle :
       state.view().backbone().edge_bundles) {
    if (edge_bundle.bundle_id == anchor_bundle_id) {
      anchor_edge_bundle_ids.insert(edge_bundle.edge_bundle_id);
    }
  }
  const std::size_t expected_edges = anchor_edge_bundle_ids.size();
  const std::size_t expected_continuities = static_cast<std::size_t>(
      std::count_if(state.view().backbone().row_continuities.begin(),
                    state.view().backbone().row_continuities.end(),
                    [&](const SavedBackboneRowContinuity& continuity) {
                      return anchor_edge_bundle_ids.contains(
                                 continuity.a.edge_bundle_id) &&
                             anchor_edge_bundle_ids.contains(
                                 continuity.b.edge_bundle_id);
                    }));
  if (expected_edges < 4 || expected_continuities == 0) return false;

  RouteBundleVariationInput two = one;
  two.rules.front().min_instances = 2;
  two.rules.front().max_instances = 2;
  two.rules.front().lateral_abs_max_m = 0.60;
  const auto applied = state.ApplyBackboneBundleVariation(variation_id, two);
  const SavedBackboneBundleVariation* final =
      state.view().backbone_bundle_variation(variation_id);
  WIRE_TEST_EXPECT_ANCHOR(
      applied.ok && final != nullptr && final->instances.size() == 2,
      applied.error.empty() ? "branch/cross/sharp variation Apply failed"
                            : applied.error);
  for (const SavedBackboneBundleVariationInstance& instance : final->instances) {
    std::set<ObjectId> edge_bundle_ids{};
    for (const SavedBackboneEdgeBundle& edge_bundle :
         state.view().backbone().edge_bundles) {
      if (edge_bundle.bundle_id == instance.bundle_id) {
        edge_bundle_ids.insert(edge_bundle.edge_bundle_id);
      }
    }
    const std::size_t continuity_count = static_cast<std::size_t>(
        std::count_if(state.view().backbone().row_continuities.begin(),
                      state.view().backbone().row_continuities.end(),
                      [&](const SavedBackboneRowContinuity& continuity) {
                        return edge_bundle_ids.contains(
                                   continuity.a.edge_bundle_id) &&
                               edge_bundle_ids.contains(
                                   continuity.b.edge_bundle_id);
                      }));
    WIRE_TEST_EXPECT_DIFFERENTIAL(
        edge_bundle_ids.size() == expected_edges &&
            continuity_count == expected_continuities,
        "branch/cross/sharp exact membership was not cloned");
  }
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

bool C886_backbone_variation_placement_identity_is_scope_local() {
  using namespace city::wire;
  CoreState state;
  RouteBundleVariationInput descriptor{};
  descriptor.route_seed = 0x8860102;
  descriptor.preferred_side_sign = -1;
  descriptor.pole_type_id = 2;
  descriptor.rules = {{kDefaultCommunicationBundleTemplateId, 1, 1, 1,
                       5.2, 5.2, 0.25, 0.25}};
  const auto first = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 0.0, 0.0}, {12.0, 0.0, 0.0}}),
      descriptor);
  const auto second = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0.0, 20.0, 0.0}, {12.0, 20.0, 0.0}}),
      descriptor);
  if (!first.ok || !second.ok) return false;
  const SavedBackboneBundleVariation* first_saved =
      state.view().backbone_bundle_variation(first.value.variation_id);
  const SavedBackboneBundleVariation* second_saved =
      state.view().backbone_bundle_variation(second.value.variation_id);
  if (first_saved == nullptr || second_saved == nullptr ||
      first_saved->instances.size() != 1 || second_saved->instances.size() != 1) {
    return false;
  }
  const auto first_instance = first_saved->instances.front();
  const auto second_instance = second_saved->instances.front();
  WIRE_TEST_EXPECT_ANCHOR(
      first_instance.placement_key == second_instance.placement_key &&
          first_instance.bundle_id != second_instance.bundle_id,
      "same-seed variations did not keep placement correlation scope-local");

  RouteBundleVariationInput changed = descriptor;
  changed.rules.front().height_min_m = 5.6;
  changed.rules.front().height_max_m = 5.6;
  const auto applied =
      state.ApplyBackboneBundleVariation(first.value.variation_id, changed);
  const Bundle* first_bundle =
      state.view().bundles().find(first_instance.bundle_id);
  const Bundle* second_bundle =
      state.view().bundles().find(second_instance.bundle_id);
  const SavedBackboneBundleVariation* second_after =
      state.view().backbone_bundle_variation(second.value.variation_id);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      applied.ok && first_bundle != nullptr && second_bundle != nullptr &&
          first_bundle->height_m == 5.6 && second_bundle->height_m == 5.2 &&
          second_after != nullptr &&
          second_after->descriptor.route_seed == descriptor.route_seed &&
          second_after->instances.front().bundle_id == second_instance.bundle_id,
      applied.error.empty()
          ? "Apply crossed variation scope through a shared placement_key"
          : applied.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

bool C862_non_hv_route_variation_covers_each_category_and_keeps_hv_fixed() {
  using namespace city::wire;
  CoreState state;
  std::map<BundleTemplateId, std::set<std::string>> signatures{};
  for (std::uint64_t seed = 1; seed <= 32; ++seed) {
    const auto resolved = state.ResolveRouteBundleVariation(variation_input(seed));
    if (!resolved.ok) return false;
    for (const BackboneBundleSpec& spec : resolved.value) {
      if (spec.bundle_template_id == kDefaultHighVoltageBundleTemplateId) {
        if (spec.count != 3 || spec.height_m != 9.2 || spec.lateral_m != -0.2 ||
            spec.spacing_m != 0.45) return false;
        continue;
      }
      std::ostringstream signature;
      signature << spec.count << ':' << spec.height_m << ':' << spec.lateral_m;
      signatures[spec.bundle_template_id].insert(signature.str());
      if (spec.bundle_template_id == kDefaultCommunicationBundleTemplateId) {
        if (spec.count != 1) return false;
      }
    }
  }
  return signatures[kDefaultLowVoltageBundleTemplateId].size() > 1 &&
         signatures[kDefaultCommunicationBundleTemplateId].size() > 1 &&
         signatures[kDefaultOpticalBundleTemplateId].size() > 1;
}

bool C863_non_hv_cables_sit_on_the_arm_they_share() {
  using namespace city::wire;
  constexpr double kTopM = 0.025;
  const auto configure = [&](CoreState* state) {
    ModelAssemblyTemplate row{};
    row.id = 9894;
    ModelAssemblyPart arm{};
    arm.part_id = 1;
    arm.model_key = "test_arm";
    arm.fit_mode = ModelFitMode::kPoleArm;
    arm.sockets.push_back({"endpoint_mount", {0.03, 0.0, kTopM}, {1.0, 0.0, 0.0}});
    ModelAssemblyPart belt{};
    belt.part_id = 2;
    belt.model_key = "test_belt";
    belt.fit_mode = ModelFitMode::kPoleRadial;
    row.parts = {arm, belt};
    row.endpoint_mount_socket = AssemblySocketRef{1, "endpoint_mount"};
    ModelAssemblyTemplate seat{};
    seat.id = 9895;
    ModelAssemblyPart clamp{};
    clamp.part_id = 1;
    clamp.model_key = "test_clamp";
    clamp.sockets.push_back({"wire", {0.0, 0.0, 0.05}, {1.0, 0.0, 0.0}});
    seat.parts.push_back(clamp);
    seat.wire_socket = AssemblySocketRef{1, "wire"};
    if (!state->RegisterModelAssemblyTemplate(row).ok || !state->RegisterModelAssemblyTemplate(seat).ok) return false;
    for (BundleTemplateId id : {kDefaultCommunicationBundleTemplateId, kDefaultOpticalBundleTemplateId}) {
      BundleTemplate edited = state->view().bundle_templates().at(id);
      edited.row_fixture_assembly_id = row.id;
      edited.endpoint_fixture_assembly_id = seat.id;
      if (!state->UpdateBundleTemplate(edited).ok) return false;
    }
    return true;
  };
  // Every cable stands on the top face of exactly one arm that reaches past it,
  // and every arm carries something.
  const auto seated = [&](const CoreState& state, std::size_t arms_per_pole, std::size_t poles, std::size_t cables) {
    std::vector<const VisualModelInstance*> arms{}, clamps{};
    std::size_t belts = 0;
    for (const auto& model : state.view().visual_model_instances().instances) {
      if (model.model_key == "test_arm") arms.push_back(&model);
      if (model.model_key == "test_clamp") clamps.push_back(&model);
      belts += model.model_key == "test_belt";
    }
    WIRE_TEST_EXPECT(arms.size() == arms_per_pole * poles && belts == arms.size() && clamps.size() == cables * poles,
                     "each arm needs one band and each cable one clamp");
    std::map<const VisualModelInstance*, std::vector<double>> carried{};
    for (const auto* clamp : clamps) {
      std::size_t homes = 0;
      for (const auto* arm : arms) {
        const Vec3d turn = arm->world_transform.rotation_euler_deg;
        const Vec3d away = clamp->world_transform.position - arm->world_transform.position;
        const double along = Dot(away, RotateEulerXYZDeg({0, 1, 0}, turn));
        if (std::abs(Dot(away, RotateEulerXYZDeg({1, 0, 0}, turn)) - 0.03) > 1e-8 ||
            std::abs(Dot(away, RotateEulerXYZDeg({0, 0, 1}, turn)) - kTopM) > 1e-8 || along <= 0.0 || along >= arm->world_transform.scale.y) continue;
        ++homes;
        carried[arm].push_back(along);
      }
      WIRE_TEST_EXPECT(homes == 1, "a cable left the face of its arm");
    }
    WIRE_TEST_EXPECT(carried.size() == arms.size(), "an arm carries nothing");
    std::set<double> leans{}, reaches{};
    for (const auto* arm : arms) {
      leans.insert(arm->world_transform.rotation_euler_deg.x);
      reaches.insert(arm->world_transform.scale.y);
    }
    WIRE_TEST_EXPECT(leans.size() == arms.size() && reaches.size() == arms.size(),
                     "arms bolted on by hand came out exactly alike");
    for (auto& [arm, seats] : carried) {
      std::ranges::sort(seats);
      for (std::size_t index = 1; index < seats.size(); ++index)
        WIRE_TEST_EXPECT(seats[index] - seats[index - 1] > 0.08, "two fittings share one seat");
    }
    return true;
  };

  CoreState apart;
  WIRE_TEST_EXPECT(configure(&apart), "configure arms");
  auto specs = support_fixture_specs();
  WIRE_TEST_EXPECT(apart.GenerateFromBackboneSpec(request_with(apart, specs)).ok, "generate three cables");
  WIRE_TEST_EXPECT(seated(apart, 2, apart.view().poles().size(), 3), "two cables of nearly one height share an arm");
  std::string saved;
  CoreState loaded;
  WIRE_TEST_EXPECT(apart.SerializeAuthoritative(&saved).ok && configure(&loaded) &&
                       loaded.DeserializeAuthoritative(saved).ok,
                   "reload the arms");
  WIRE_TEST_EXPECT_DIFFERENTIAL(loaded.view().visual_model_instances().instances.size() ==
                                    apart.view().visual_model_instances().instances.size() &&
                                    seated(loaded, 2, loaded.view().poles().size(), 3),
                                "reloading moved a cable off its arm");

  CoreState stacked;
  WIRE_TEST_EXPECT(configure(&stacked), "configure one arm");
  for (std::size_t index = 0; index < specs.size(); ++index) {
    specs[index].lateral_m = -0.14;
    specs[index].height_m = 5.10 + 0.04 * static_cast<double>(index);
  }
  WIRE_TEST_EXPECT(stacked.GenerateFromBackboneSpec(request_with(stacked, specs)).ok, "generate one crowded spot");
  WIRE_TEST_EXPECT(seated(stacked, 1, stacked.view().poles().size(), 3), "cables asked for one spot sit side by side");

  CoreState corner;
  WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&corner), "configure sharp corner");
  const auto turn = corner.GenerateFromBackboneSpec(
      request_with(corner, support_fixture_specs(), {{0, 0, 0}, {25, 0, 0}, {4, 11, 0}}));
  WIRE_TEST_EXPECT(turn.ok, "generate two independent directions on a shared pole");
  std::set<std::string> keys;
  std::size_t belts = 0;
  for (const auto& model : corner.view().visual_model_instances().instances) {
    WIRE_TEST_EXPECT(keys.insert(model.stable_key).second, "distinct directions must have distinct model keys");
    belts += model.model_key == "test_non_hv_belt" && std::abs(model.world_transform.position.x - 25) < 1;
  }
  WIRE_TEST_EXPECT(belts == support_fixture_specs().size(), "a band goes all the way round for both directions");

  CoreState single_member;
  CoreState four_members;
  if (!configure_non_hv_model_fixtures(&single_member) ||
      !configure_non_hv_model_fixtures(&four_members)) return false;
  BundleTemplate single_template =
      single_member.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId);
  single_template.span_visual_assembly.visual_member_count = 1;
  BundleTemplate four_template =
      four_members.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId);
  four_template.span_visual_assembly.visual_member_count = 4;
  if (!single_member.UpdateBundleTemplate(single_template).ok ||
      !four_members.UpdateBundleTemplate(four_template).ok ||
      !single_member.GenerateFromBackboneSpec(
          request_with(single_member, support_fixture_specs())).ok ||
      !four_members.GenerateFromBackboneSpec(
          request_with(four_members, support_fixture_specs())).ok) return false;
  WIRE_TEST_EXPECT(single_member.view().spans().size() == four_members.view().spans().size() &&
                       single_member.view().ports().size() == four_members.view().ports().size(),
                   "visual member count multiplied authoritative attachment topology");
  WIRE_TEST_EXPECT(single_member.view().visual_model_instances().instances ==
                       four_members.view().visual_model_instances().instances,
                   "visual member count multiplied endpoint or support fixtures");
  return edge_bodies(four_members, kDefaultCommunicationBundleTemplateId).size() ==
         edge_bodies(single_member, kDefaultCommunicationBundleTemplateId).size() * 4;
}

bool C906_shared_support_preserves_vertical_placements() {
  using namespace city::wire;
  for (const auto id : {kDefaultLowVoltageBundleTemplateId, kDefaultCommunicationBundleTemplateId}) {
    CoreState state;
    WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&state), "configure stacked attachments");
    const auto tpl = state.view().bundle_templates().at(id);
    const double base = id == kDefaultLowVoltageBundleTemplateId ? 8.60 : 5.80;
    std::vector<BackboneBundleSpec> stack;
    for (std::uint64_t i = 0; i < 3; ++i)
      stack.push_back({id, 1001 + i, tpl.default_layer, 1, true, base + 0.25 * i, -0.30, 0.20});

    const auto made = state.GenerateFromBackboneSpec(request_with(state, stack, {{0, 0, 0}, {25, 0, 0}}));
    WIRE_TEST_EXPECT(made.ok, made.error);
    const auto check = [&](const CoreState& scene, double mount_shift = 0.0) {
      // Everything strapped to this pole was put up together, a little off the
      // height it was drawn at; the binding records by how much.
      std::map<ObjectId, double> worn;
      for (const auto& binding : scene.view().backbone().port_bindings) {
        const Port* port = scene.view().ports().find(binding.port_id);
        const Pole* owner = port == nullptr ? nullptr : scene.view().poles().find(port->owner_pole_id);
        if (owner != nullptr && owner->world_transform.position.x <= 1.0) {
          worn[scene.view().backbone_edge_bundle(binding.edge_bundle_id)->bundle_id] =
              dressing_for_binding(scene, binding).height_offset_m;
        }
      }
      std::vector<Vec3d> sockets;
      for (const auto& m : scene.view().visual_model_instances().instances) {
        if (m.model_key != "test_non_hv_clamp" || m.world_transform.position.x > 1.0) continue;
        sockets.push_back(m.world_transform.position +
                          RotateEulerXYZDeg({0, 0.18, 0}, m.world_transform.rotation_euler_deg));
      }
      WIRE_TEST_EXPECT_PRESENCE(sockets.size() == stack.size(), "missing terminal fixtures");
      std::ranges::sort(sockets, {}, &Vec3d::z);
      for (std::size_t i = 0; i < stack.size(); ++i) {
        WIRE_TEST_EXPECT_ORACLE(std::abs(sockets[i].z - (stack[i].height_m + mount_shift + worn.at(made.value.bundle_ids.at(i)))) < 1e-8 &&
                                std::abs(sockets[i].y - sockets.front().y) < 1e-8,
                                "shared hardware flattened or spread an explicit vertical stack");
        Vec3d center{};
        int count = 0;
        for (const auto* part : edge_bodies(scene, id)) {
          if (part->source_bundle_id != made.value.bundle_ids.at(i)) continue;
          WIRE_TEST_EXPECT_PRESENCE(!part->samples.empty(), "missing terminal samples");
          center = center + part->samples.front();
          ++count;
        }
        WIRE_TEST_EXPECT_ORACLE(count == tpl.span_visual_assembly.visual_member_count,
                                "manual cable lost its template count");
        WIRE_TEST_EXPECT_DIFFERENTIAL(Length(ScaleVec(center, 1.0 / count) - sockets[i]) < 1e-8,
                                      "wire center missed the fixture socket");
      }
      return true;
    };
    WIRE_TEST_EXPECT(check(state), "initial vertical placement");
    CoreState loaded;
    std::string saved;
    WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && configure_non_hv_model_fixtures(&loaded) &&
                     loaded.DeserializeAuthoritative(saved).ok, "reload vertical placement");
    WIRE_TEST_EXPECT(check(loaded), "restored vertical placement");

    // A catalog refresh can replace an assembly in place or reassign a bundle.
    // In both cases the model and the actual line must use the new socket.
    auto fixture = loaded.view().model_assembly_templates().at(tpl.endpoint_fixture_assembly_id);
    fixture.parts.front().local_transform.position.z += 0.04;
    if (id == kDefaultCommunicationBundleTemplateId) {
      WIRE_TEST_EXPECT(loaded.UpdateModelAssemblyTemplate(fixture).ok, "replace fixture in place");
    } else {
      fixture.id = 9893;
      WIRE_TEST_EXPECT(loaded.RegisterModelAssemblyTemplate(fixture).ok, "register replacement fixture");
      auto reassigned = loaded.view().bundle_templates().at(id);
      reassigned.endpoint_fixture_assembly_id = fixture.id;
      WIRE_TEST_EXPECT(loaded.UpdateBundleTemplate(reassigned).ok, "reassign endpoint fixture");
    }
    WIRE_TEST_EXPECT(check(loaded, 0.04), "fixture and wire diverged after changing the model");
  }
  return true;
}

bool C905_route_population_follows_the_saved_bundle() {
  using namespace city::wire;
  CoreState state;
  WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&state), "configure population supports");
  RouteBundleVariationInput recipe{};
  recipe.pole_type_id = 2;
  recipe.route_seed = 12345;
  recipe.preferred_side_sign = -1;
  recipe.rules = {{kDefaultCommunicationBundleTemplateId, 6, 6, 1, 5.7, 6.5, 0.2, 0.5}};
  const auto made = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0, 0, 0}, {25, 0, 0}, {50, 0, 0}}), recipe);
  WIRE_TEST_EXPECT(made.ok && state.view().spans().size() == 12, "expected six independent cables on two spans");
  using Profile = std::pair<std::size_t, double>;
  std::map<std::pair<ObjectId, std::size_t>, Profile> profiles;
  const auto check = [&](const CoreState& scene, std::size_t count, std::size_t spans) {
    using Kind = VisualCurvePartKind;
    std::map<ObjectId, std::size_t> bodies, joints;
    for (const auto& part : scene.view().visual_curve_parts().parts) {
      if (part.kind != Kind::kEdgeBody && part.kind != Kind::kNodePatch) continue;
      const auto id = part.source_bundle_id;
      const Profile shape{part.section_count, part.wire_radius_m};
      const std::pair cable{id, part.section_key.instance_index};
      WIRE_TEST_EXPECT_DIFFERENTIAL(profiles.emplace(cable, shape).first->second == shape,
                                    "bundle changed diameter or count along its route");
      ++(part.kind == Kind::kEdgeBody ? bodies : joints)[id];
    }
    WIRE_TEST_EXPECT_PRESENCE(bodies.size() == count,
                              "a logical cable disappeared or lost its identity");
    for (const auto& [id, n] : bodies) {
      const auto members = profiles.at({id, 0}).first;
      WIRE_TEST_EXPECT_ORACLE(n == members * spans && joints[id] == members * (spans - 1),
                              "a through connection must carry the full section");
    }
    return true;
  };
  WIRE_TEST_EXPECT(check(state, 6, 2), "initial cross-sections");
  // The same concrete spec, outside a generated route, keeps its authored
  // section. Population must not move its endpoints or alter the sag model.
  CoreState manual;
  WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&manual), "configure manual controls");
  const auto specs = manual.ResolveRouteBundleVariation(recipe);
  WIRE_TEST_EXPECT(specs.ok, specs.error);
  const auto fixed = manual.GenerateFromBackboneSpec(
      request_with(manual, specs.value, {{0, 0, 0}, {25, 0, 0}, {50, 0, 0}}));
  WIRE_TEST_EXPECT(fixed.ok, fixed.error);
  const auto& section = manual.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId)
                            .span_visual_assembly;
  for (const auto* part : edge_bodies(manual, kDefaultCommunicationBundleTemplateId)) {
    WIRE_TEST_EXPECT_ORACLE(part->section_count == static_cast<std::size_t>(section.visual_member_count),
                            "manual placement key was mistaken for automatic route membership");
  }
  const auto& actual = made.value.generation.generated_span_ids;
  const auto& expected = fixed.value.generated_span_ids;
  WIRE_TEST_EXPECT_PRESENCE(actual.size() == expected.size(), "population changed logical span count");
  for (std::size_t i = 0; i < actual.size(); ++i) {
    const auto* left = state.find_curve_cache(actual[i]);
    const auto* right = manual.find_curve_cache(expected[i]);
    WIRE_TEST_EXPECT_DIFFERENTIAL(left && right && !left->detail.sample_points.empty() &&
                                   same_samples(left->detail.sample_points, right->detail.sample_points),
                                   "population changed the cable centerline");
  }

  std::set<double> diameters;
  std::set<std::size_t> counts;
  for (const auto& [id, shape] : profiles) {
    diameters.insert(shape.second);
    counts.insert(shape.first);
  }
  WIRE_TEST_EXPECT_ORACLE(counts.contains(1) && *counts.rbegin() > 1 && diameters.size() > 1,
                          "route still duplicates one uniform cross-section");
  const auto id = made.value.variation_id;
  auto tail = request_with(state, {}, {{50, 0, 0}, {75, 0, 0}});
  tail.path.node_specs = {pole_spec(0, made.value.generation.generated_pole_ids.back())};
  const auto extended = state.ExtendBackboneBundleVariation(id, tail);
  WIRE_TEST_EXPECT(extended.ok && check(state, 6, 3), "extension lost the original profiles");
  recipe.rules.front().min_instances = recipe.rules.front().max_instances = 7;
  const auto grown = state.ApplyBackboneBundleVariation(id, recipe);
  WIRE_TEST_EXPECT(grown.ok && check(state, 7, 3), "density edit changed existing profiles");
  CoreState loaded;
  std::string saved;
  WIRE_TEST_EXPECT(state.SerializeAuthoritative(&saved).ok && loaded.DeserializeAuthoritative(saved).ok &&
                   check(loaded, 7, 3), "reloaded population changed");

  const auto& span = loaded.view().spans().items().front();
  PickResult pick{};
  pick.hit_kind = PickHitKind::kSegment;
  pick.hit_id = span.id;
  const auto* a = loaded.view().ports().find(span.port_a_id);
  const auto* b = loaded.view().ports().find(span.port_b_id);
  WIRE_TEST_EXPECT_PRESENCE(a && b, "missing branch source endpoints");
  pick.hit_pos_world = ScaleVec(a->world_position + b->world_position, 0.5);
  const auto resolved = loaded.ResolveBackboneBundleVariationBranchPick(id, pick);
  WIRE_TEST_EXPECT(resolved.ok, resolved.error);
  const auto start = resolved.value.position;
  auto branch = request_with(loaded, {}, {start, {start.x, -16, 0}});
  BackboneInputSpec::NodeSpec takeoff{};
  takeoff.point_index = 0;
  takeoff.support_kind = resolved.value.support_kind;
  takeoff.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {takeoff};
  const auto branched = loaded.ExtendBackboneBundleVariation(id, branch);
  WIRE_TEST_EXPECT(branched.ok, branched.error);
  std::map<ObjectId, std::size_t> leads;
  for (const auto& part : loaded.view().visual_curve_parts().parts) {
    if (part.kind != VisualCurvePartKind::kLead) continue;
    const auto profile = profiles.find({part.source_bundle_id, part.section_key.instance_index});
    WIRE_TEST_EXPECT_ORACLE(profile != profiles.end() && profile->second.second == part.wire_radius_m,
                            "branch lost its source cable gauge");
    ++leads[part.source_bundle_id];
  }
  for (const auto& [cable, shape] : profiles) {
    WIRE_TEST_EXPECT_ORACLE(leads[cable.first] == shape.first, "midair lead dropped members of its bundle");
  }
  return true;
}

bool C938_a_trunk_hangs_in_rings_below_its_messenger() {
  using namespace city::wire;
  CoreState state;
  WIRE_TEST_EXPECT(configure_non_hv_model_fixtures(&state), "configure trunk supports");
  RouteBundleVariationInput recipe{};
  recipe.pole_type_id = 2;
  recipe.route_seed = 12345;
  recipe.preferred_side_sign = -1;
  recipe.rules = {{kDefaultCommunicationBundleTemplateId, 7, 7, 1, 5.3, 6.5, 0.15, 0.5}};
  const auto made = state.GenerateBackboneBundleVariation(
      request_with(state, {}, {{0, 0, 0}, {25, 0, 0}, {50, 0, 0}}), recipe);
  WIRE_TEST_EXPECT(made.ok, made.error);
  const auto& view = state.view();
  const double usual_m =
      0.5 * view.cable_templates().at(view.bundle_templates().at(kDefaultCommunicationBundleTemplateId).cable_template_id)
                .outer_diameter_m;
  std::map<ObjectId, std::vector<const VisualCurvePart*>> cables;
  std::map<ObjectId, const VisualCurvePart*> messengers, rings;
  for (const auto& part : view.visual_curve_parts().parts) {
    if (part.kind == VisualCurvePartKind::kEdgeBody) cables[part.source_span_id].push_back(&part);
    if (part.supplemental_kind == VisualSupplementalKind::kSupportPath) messengers[part.source_span_id] = &part;
    if (part.supplemental_kind == VisualSupplementalKind::kHanger) rings[part.source_span_id] = &part;
  }
  const auto height_at = [](const VisualCurvePart& part, double x) {
    for (std::size_t index = 1; index < part.samples.size(); ++index) {
      const Vec3d& a = part.samples[index - 1];
      const Vec3d& b = part.samples[index];
      if ((a.x - x) * (b.x - x) <= 0.0) return std::lerp(a.z, b.z, (x - a.x) / (b.x - a.x));
    }
    return std::numeric_limits<double>::quiet_NaN();
  };
  WIRE_TEST_EXPECT_PRESENCE(!rings.empty() && rings.size() < cables.size(),
                            "a route carries neither only trunks nor none");
  for (const auto& [span, members] : cables) {
    const bool trunk = rings.contains(span);
    WIRE_TEST_EXPECT_ORACLE(!trunk || members.size() == 1, "a trunk is one cable");
    if (!trunk) continue;
    const VisualCurvePart& cable = *members.front();
    const VisualCurvePart& messenger = *messengers.at(span);
    const double radius_m = rings.at(span)->resolved_helix_radius_m;
    WIRE_TEST_EXPECT_ORACLE(cable.wire_radius_m > 1.5 * usual_m, "a trunk is thicker than the lines beside it");
    WIRE_TEST_EXPECT_ORACLE(!cable.tied_to_messenger, "a trunk is too stiff to sag between its rings");
    const double middle_m = 0.5 * (cable.samples.front().x + cable.samples.back().x);
    const double below_m = height_at(messenger, middle_m) - height_at(cable, middle_m);
    WIRE_TEST_EXPECT_ORACLE(std::abs(below_m - (2.0 * radius_m - cable.wire_radius_m - messenger.wire_radius_m)) < 1e-3,
                            "a trunk lies at the bottom of its rings, not " + std::to_string(below_m) + " for " +
                                std::to_string(2.0 * radius_m - cable.wire_radius_m - messenger.wire_radius_m));
    WIRE_TEST_EXPECT_ORACLE(below_m > cable.wire_radius_m + messenger.wire_radius_m, "a trunk runs through its messenger");
  }
  return true;
}

bool C864_non_hv_span_visual_variation_preserves_attachment_contracts() {
  using namespace city::wire;
  auto generate = [](CoreState* state, BundleTemplateId template_id, int count,
                     std::uint64_t placement_key) {
    BackboneBundleSpec spec{template_id, placement_key,
        template_id == kDefaultHighVoltageBundleTemplateId ? SpanLayer::kHighVoltage
                                                            : SpanLayer::kCommunication,
        count, true, template_id == kDefaultHighVoltageBundleTemplateId ? 9.2 : 5.3,
        template_id == kDefaultHighVoltageBundleTemplateId ? -0.2 : -0.30,
        template_id == kDefaultHighVoltageBundleTemplateId ? 0.45 : 0.05};
    return state->GenerateFromBackboneSpec(request_with(*state, {spec}));
  };

  const std::vector<BackboneBundleSpec> independent_specs = {
      {kDefaultCommunicationBundleTemplateId, 3001, SpanLayer::kCommunication, 1, true, 5.1, -0.30, 0.20},
      {kDefaultCommunicationBundleTemplateId, 3002, SpanLayer::kCommunication, 1, true, 5.4, -0.40, 0.20},
      {kDefaultCommunicationBundleTemplateId, 3003, SpanLayer::kCommunication, 1, true, 5.7, -0.50, 0.20},
  };
  CoreState independent;
  BundleTemplate independent_comm = independent.view().bundle_templates().at(
      kDefaultCommunicationBundleTemplateId);
  independent_comm.span_visual_assembly.visual_member_count = 1;
  if (!independent.UpdateBundleTemplate(independent_comm).ok ||
      !independent.GenerateFromBackboneSpec(
          request_with(independent, independent_specs)).ok) return false;
  const auto independent_parts = edge_bodies(
      independent, kDefaultCommunicationBundleTemplateId);
  WIRE_TEST_EXPECT(independent_parts.size() == independent_specs.size(),
                   "independent communication cable count mismatch");
  std::set<double> sags{};
  for (const VisualCurvePart* part : independent_parts) {
    const double unvaried_sag = 0.03 * Length(part->boundary_b - part->boundary_a);
    // Hand-hung cable ranges twice as far as conductors drawn up on an arm.
    const double span = 2.0 * independent.view().variation_settings().sag_variation_scale;
    WIRE_TEST_EXPECT(part->sag_m >= unvaried_sag * (1.0 - span) - 1e-12 &&
                         part->sag_m <= unvaried_sag * (1.0 + span) + 1e-12,
                     "non-HV sag exceeded the configured variation range");
    sags.insert(part->sag_m);
  }
  WIRE_TEST_EXPECT(sags.size() >= 2, "non-HV sag did not vary by independent cable");

  CoreState bundled;
  BundleTemplate bundled_comm = bundled.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId);
  bundled_comm.span_visual_assembly.visual_member_count = 3;
  if (!bundled.UpdateBundleTemplate(bundled_comm).ok ||
      !generate(&bundled, kDefaultCommunicationBundleTemplateId, 1, 3010).ok) return false;
  const auto bundled_parts = edge_bodies(bundled, kDefaultCommunicationBundleTemplateId);
  WIRE_TEST_EXPECT(bundled.view().spans().size() == 1 && bundled_parts.size() == 3,
                   "visual members multiplied authoritative topology");
  const Span* bundled_span = bundled.view().spans().find(bundled_parts.front()->source_span_id);
  const Port* bundled_port_a = bundled_span == nullptr ? nullptr :
      bundled.view().ports().find(bundled_span->port_a_id);
  const Port* bundled_port_b = bundled_span == nullptr ? nullptr :
      bundled.view().ports().find(bundled_span->port_b_id);
  WIRE_TEST_EXPECT(bundled_port_a != nullptr && bundled_port_b != nullptr,
                   "visual bundle lost its authoritative endpoint ports");
  const std::size_t sample_count = bundled_parts.front()->samples.size();
  WIRE_TEST_EXPECT(sample_count >= 5 &&
                       std::ranges::all_of(bundled_parts, [sample_count](const auto* member) {
                         return member->samples.size() == sample_count;
                       }),
                   "visual bundle members do not share a stable sampling frame");
  const auto centroid_at = [&bundled_parts](std::size_t index) {
    Vec3d centroid{};
    for (const VisualCurvePart* member : bundled_parts) centroid = centroid + member->samples[index];
    return ScaleVec(centroid, 1.0 / static_cast<double>(bundled_parts.size()));
  };
  WIRE_TEST_EXPECT(Length(centroid_at(0) - bundled_port_a->world_position) <= 1e-9 &&
                       Length(centroid_at(sample_count - 1) - bundled_port_b->world_position) <= 1e-9,
                   "visual bundle endpoint centroid moved away from the authoritative Port");

  const double cable_diameter = bundled.view().cable_templates().at(
      bundled_comm.cable_template_id).outer_diameter_m;
  const double member_spacing = bundled_comm.span_visual_assembly.visual_member_spacing_m;
  WIRE_TEST_EXPECT(member_spacing >= cable_diameter &&
                       member_spacing - cable_diameter <= 0.0025,
                   "default communication bundle is not diameter-constrained");
  const auto pair_distances_at = [&bundled_parts](std::size_t index) {
    std::vector<double> distances{};
    for (std::size_t a = 0; a < bundled_parts.size(); ++a) {
      for (std::size_t b = a + 1; b < bundled_parts.size(); ++b) {
        distances.push_back(Length(bundled_parts[a]->samples[index] -
                                   bundled_parts[b]->samples[index]));
      }
    }
    std::sort(distances.begin(), distances.end());
    return distances;
  };
  const auto triangle_area_at = [&bundled_parts](std::size_t index) {
    return Length(Cross(bundled_parts[1]->samples[index] - bundled_parts[0]->samples[index],
                        bundled_parts[2]->samples[index] - bundled_parts[0]->samples[index])) * 0.5;
  };
  for (std::size_t index = 0; index < sample_count; ++index) {
    if (closes_on_grip(bundled_parts.front()->samples, index)) continue;
    const Vec3d centroid = centroid_at(index);
    const std::vector<double> pair_distances = pair_distances_at(index);
    WIRE_TEST_EXPECT(pair_distances.front() + 1e-9 >= cable_diameter &&
                         pair_distances.back() <= member_spacing + 1e-9,
                     "visual bundle members overlap or separate beyond the compact cross-section");
    WIRE_TEST_EXPECT(triangle_area_at(index) >= member_spacing * member_spacing * 0.25,
                     "three visual members collapsed to a collinear cross-section");
    for (const VisualCurvePart* member : bundled_parts) {
      WIRE_TEST_EXPECT(Length(member->samples[index] - centroid) <= member_spacing * 0.85,
                       "visual bundle member escaped the containment radius");
    }
  }
  CoreState connected;
  BundleTemplate connected_comm =
      connected.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId);
  connected_comm.span_visual_assembly.visual_member_count = 3;
  if (!connected.UpdateBundleTemplate(connected_comm).ok) return false;
  BackboneBundleSpec connected_spec{kDefaultCommunicationBundleTemplateId, 3201,
      SpanLayer::kCommunication, 1, true, 5.3, -0.30, 0.20};
  const auto connected_result = connected.GenerateFromBackboneSpec(request_with(
      connected, {connected_spec}, {{0.0, 0.0, 0.0}, {12.0, 0.0, 0.0},
                                    {18.0, 6.0, 0.0}}));
  if (!connected_result.ok) return false;
  std::vector<const VisualCurvePart*> connection_members{};
  for (const VisualCurvePart& part : connected.view().visual_curve_parts().parts) {
    if (part.kind == VisualCurvePartKind::kNodePatch &&
        part.bundle_template_id == kDefaultCommunicationBundleTemplateId) {
      connection_members.push_back(&part);
    }
  }
  WIRE_TEST_EXPECT(connection_members.size() == 3,
                   "visual bundle connection collapsed to one center curve");
  const std::size_t connection_middle = connection_members.front()->samples.size() / 2;
  WIRE_TEST_EXPECT(connection_members.front()->samples.size() >= 3 &&
                       std::ranges::all_of(connection_members,
                           [connection_middle](const VisualCurvePart* member) {
                             return member->samples.size() > connection_middle;
                           }),
                   "visual bundle connection members do not share a sampling frame");
  WIRE_TEST_EXPECT(Length(Cross(
                       connection_members[1]->samples[connection_middle] -
                           connection_members[0]->samples[connection_middle],
                       connection_members[2]->samples[connection_middle] -
                           connection_members[0]->samples[connection_middle])) > 1e-6,
                   "visual bundle connection lost its two-dimensional cross-section");
  const auto connected_bodies = edge_bodies(connected, kDefaultCommunicationBundleTemplateId);
  WIRE_TEST_EXPECT(connected_bodies.size() == 6,
                   "visual bundle main spans did not keep three members per edge");
  for (const VisualCurvePart* connection : connection_members) {
    for (const Vec3d endpoint : {connection->samples.front(), connection->samples.back()}) {
      double minimum_endpoint_distance = std::numeric_limits<double>::max();
      for (const VisualCurvePart* body : connected_bodies) {
        minimum_endpoint_distance = std::min({minimum_endpoint_distance,
            Length(body->samples.front() - endpoint),
            Length(body->samples.back() - endpoint)});
      }
      WIRE_TEST_EXPECT(minimum_endpoint_distance <= 0.0025,
                       "visual bundle connection member did not meet a main-span member: " +
                           std::to_string(minimum_endpoint_distance));
    }
  }

  CoreState hv_default;
  CoreState hv_no_variation;
  VariationSettings disabled = hv_no_variation.view().variation_settings();
  disabled.sag_variation_scale = 0.0;
  if (!hv_no_variation.UpdateVariationSettings(disabled).ok ||
      !generate(&hv_default, kDefaultHighVoltageBundleTemplateId, 3, 3002).ok ||
      !generate(&hv_no_variation, kDefaultHighVoltageBundleTemplateId, 3, 3002).ok) return false;
  const auto hv_a = edge_bodies(hv_default, kDefaultHighVoltageBundleTemplateId);
  const auto hv_b = edge_bodies(hv_no_variation, kDefaultHighVoltageBundleTemplateId);
  WIRE_TEST_EXPECT(!hv_a.empty() && hv_a.size() == hv_b.size(), "HV member count mismatch");
  WIRE_TEST_EXPECT(hv_a.front()->sag_m != hv_b.front()->sag_m, "HV ignored the sag variation setting");
  for (std::size_t index = 0; index < hv_a.size(); ++index) {
    WIRE_TEST_EXPECT(std::abs(hv_a[index]->sag_m - hv_a.front()->sag_m) <= 1e-9,
                     "phases of one HV span were not drawn up to one tension");
  }
  return true;
}

bool C865_non_hv_support_and_member_shape_survive_save_load() {
  using namespace city::wire;
  CoreState state;
  if (!configure_non_hv_model_fixtures(&state)) return false;
  BundleTemplate communication_template =
      state.view().bundle_templates().at(kDefaultCommunicationBundleTemplateId);
  communication_template.span_visual_assembly.visual_member_count = 3;
  if (!state.UpdateBundleTemplate(communication_template).ok) return false;
  BackboneBundleSpec communication{kDefaultCommunicationBundleTemplateId, 4001,
      SpanLayer::kCommunication, 1, true, 5.2, -0.40, 0.20};
  if (!state.GenerateFromBackboneSpec(request_with(state, {communication})).ok) return false;
  const auto models_before = state.view().visual_model_instances().instances;
  const auto bodies_before = edge_bodies(state, kDefaultCommunicationBundleTemplateId);
  std::vector<std::vector<Vec3d>> samples_before{};
  for (const auto* body : bodies_before) samples_before.push_back(body->samples);
  const ObjectId communication_span_id = bodies_before.empty() ? kInvalidObjectId :
      bodies_before.front()->section_key.logical_span_id;
  if (communication_span_id == kInvalidObjectId ||
      !state.DeriveGeneratedSpanOutputs(communication_span_id).ok) return false;
  const auto bodies_rederived = edge_bodies(state, kDefaultCommunicationBundleTemplateId);
  WIRE_TEST_EXPECT(bodies_rederived.size() == samples_before.size(),
                   "derived rebuild changed visual member count");
  for (std::size_t index = 0; index < bodies_rederived.size(); ++index) {
    WIRE_TEST_EXPECT(same_samples(bodies_rederived[index]->samples, samples_before[index]),
                     "derived rebuild rerolled the visual bundle cross-section");
  }
  std::string saved{};
  if (!state.SerializeAuthoritative(&saved).ok) return false;
  CoreState loaded;
  if (!loaded.DeserializeAuthoritative(saved).ok ||
      loaded.view().visual_model_instances().instances != models_before) return false;
  const auto bodies_after = edge_bodies(loaded, kDefaultCommunicationBundleTemplateId);
  if (bodies_after.size() != samples_before.size()) return false;
  for (std::size_t index = 0; index < bodies_after.size(); ++index) {
    if (!same_samples(bodies_after[index]->samples, samples_before[index])) return false;
  }

  CoreState optical;
  BundleTemplate optical_template =
      optical.view().bundle_templates().at(kDefaultOpticalBundleTemplateId);
  optical_template.span_visual_assembly.visual_member_count = 3;
  if (!optical.UpdateBundleTemplate(optical_template).ok) return false;
  BackboneBundleSpec optical_spec{kDefaultOpticalBundleTemplateId, 4101,
      SpanLayer::kOptical, 1, true, 5.1, -0.38, 0.20};
  if (!optical.GenerateFromBackboneSpec(request_with(optical, {optical_spec})).ok) return false;
  const auto optical_members = edge_bodies(optical, kDefaultOpticalBundleTemplateId);
  const VisualCurvePart* support = nullptr;
  const VisualCurvePart* helix = nullptr;
  for (const VisualCurvePart& part : optical.view().visual_curve_parts().parts) {
    if (part.bundle_template_id != kDefaultOpticalBundleTemplateId) continue;
    if (part.supplemental_kind == VisualSupplementalKind::kSupportPath) support = &part;
    if (part.supplemental_kind == VisualSupplementalKind::kHelix) helix = &part;
  }
  WIRE_TEST_EXPECT(optical.view().spans().size() == 1 && optical_members.size() == 3 &&
                       support != nullptr && helix != nullptr,
                   "optical did not use one span visual assembly pipeline");
  const ObjectId logical_span_id = optical_members.front()->section_key.logical_span_id;
  WIRE_TEST_EXPECT(optical_members.back()->section_key.logical_span_id == logical_span_id &&
                       support->source_span_id == logical_span_id && helix->source_span_id == logical_span_id,
                   "optical assembly lost source logical span identity");
  const double support_length = polyline_length(support->samples);
  const double helix_radius = helix->resolved_helix_radius_m;
  const double inset = support->wire_radius_m * 2.0 +
      optical_template.span_visual_assembly.helix_clearance_m;
  const double optical_diameter = optical.view().cable_templates().at(
      optical_template.cable_template_id).outer_diameter_m;
  WIRE_TEST_EXPECT(helix_radius > inset,
                   "optical helix axis does not expose its resolved containment radius");
  for (std::size_t index = 0; index < optical_members.front()->samples.size(); ++index) {
    if (closes_on_grip(optical_members.front()->samples, index)) continue;
    for (std::size_t a = 0; a < optical_members.size(); ++a) {
      for (std::size_t b = a + 1; b < optical_members.size(); ++b) {
        WIRE_TEST_EXPECT(Length(optical_members[a]->samples[index] -
                                    optical_members[b]->samples[index]) + 1e-6 >= optical_diameter,
                         "optical visual members overlap inside the helix");
      }
    }
    const double t = optical_members.front()->samples.size() < 2 ? 0.0 :
        static_cast<double>(index) /
            static_cast<double>(optical_members.front()->samples.size() - 1);
    if (t < 0.15 || t > 0.85) continue;
    const auto [anchor, tangent] = sample_polyline(support->samples, support_length * t);
    const Vec3d lateral = normalized(Cross({0.0, 0.0, 1.0}, tangent));
    const Vec3d up = normalized(Cross(tangent, lateral));
    const Vec3d axis = anchor - ScaleVec(up, helix_radius - inset);
    for (const VisualCurvePart* member : optical_members) {
      const double occupied_radius = Length(member->samples[index] - axis) +
          support->wire_radius_m + member->wire_radius_m +
          optical_template.span_visual_assembly.helix_clearance_m;
      WIRE_TEST_EXPECT(occupied_radius <= helix_radius + 1e-8,
                       "optical visual member escaped the shared helix containment radius");
    }
  }
  return true;
}

bool C894_non_hv_sharp_jumper_keeps_two_port_g1_contract() {
  using namespace city::wire;
  CoreState state;
  BundleTemplate communication = state.view().bundle_templates().at(
      kDefaultCommunicationBundleTemplateId);
  communication.span_visual_assembly.visual_member_count = 1;
  if (!state.UpdateBundleTemplate(communication).ok) return false;

  BackboneBundleSpec spec{kDefaultCommunicationBundleTemplateId, 89401,
      SpanLayer::kCommunication, 1, true, 5.2, -0.30, 0.20};
  const auto generated = state.GenerateFromBackboneSpec(request_with(
      state, {spec}, {{0.0, 0.0, 0.0}, {12.0, 0.0, 0.0}, {6.0, 3.0, 0.0}}));
  WIRE_TEST_EXPECT_ANCHOR(generated.ok && generated.value.generated_span_ids.size() == 2,
                          generated.error.empty() ?
                              "sharp communication fixture generation failed" : generated.error);

  std::vector<const VisualCurvePart*> bodies{};
  std::vector<const VisualCurvePart*> jumpers{};
  for (const VisualCurvePart& part : state.view().visual_curve_parts().parts) {
    if (part.bundle_template_id != kDefaultCommunicationBundleTemplateId) continue;
    if (part.kind == VisualCurvePartKind::kEdgeBody) bodies.push_back(&part);
    if (part.kind == VisualCurvePartKind::kJumper) jumpers.push_back(&part);
  }
  WIRE_TEST_EXPECT_ANCHOR(bodies.size() == 2 && jumpers.size() == 1,
                          "sharp communication did not keep two bodies and one Jumper");
  const VisualCurvePart& jumper = *jumpers.front();
  WIRE_TEST_EXPECT_PRESENCE(jumper.samples.size() >= 3,
                            "sharp communication Jumper has insufficient final samples");

  const auto body_away_from = [&](const Vec3d& endpoint) -> std::optional<Vec3d> {
    for (const VisualCurvePart* body : bodies) {
      if (body->samples.size() < 2) continue;
      if (Length(body->samples.front() - endpoint) <= 1e-9) {
        return normalized(body->samples[1] - body->samples.front());
      }
      if (Length(body->samples.back() - endpoint) <= 1e-9) {
        return normalized(body->samples[body->samples.size() - 2] - body->samples.back());
      }
    }
    return std::nullopt;
  };
  const std::array<std::pair<Vec3d, Vec3d>, 2> jumper_endpoints{{
      {jumper.samples.front(), normalized(jumper.samples[1] - jumper.samples.front())},
      {jumper.samples.back(), normalized(
          jumper.samples[jumper.samples.size() - 2] - jumper.samples.back())},
  }};
  for (const auto& [endpoint, jumper_away] : jumper_endpoints) {
    const std::optional<Vec3d> body_away = body_away_from(endpoint);
    WIRE_TEST_EXPECT_PRESENCE(body_away.has_value(),
                              "sharp Jumper endpoint did not meet a main body endpoint");
    const double endpoint_dot = Dot(*body_away, jumper_away);
    WIRE_TEST_EXPECT_ORACLE(endpoint_dot <= -0.995,
                            "sharp Jumper final samples are not G1 with the main body: dot=" +
                                std::to_string(endpoint_dot));
  }
  return true;
}

bool C888_variation_branch_pick_uses_exact_live_scope() {
  using namespace city::wire;
  CoreState state{};
  RouteBundleVariationInput descriptor{};
  descriptor.route_seed = 0x8880102;
  descriptor.preferred_side_sign = -1;
  descriptor.pole_type_id = 2;
  descriptor.rules = {
      {kDefaultCommunicationBundleTemplateId, 1, 1, 1,
       5.2, 5.2, 0.25, 0.25},
      {kDefaultHighVoltageBundleTemplateId, 0, 0, 3,
       9.2, 9.2, 0.2, 0.2}};
  const auto generated = state.GenerateBackboneBundleVariation(
      request_with(state, {}), descriptor);
  WIRE_TEST_EXPECT_PRESENCE(
      generated.ok && generated.value.generation.generated_span_ids.size() == 1,
      generated.error.empty()
          ? "variation branch-pick fixture did not create one live Bundle"
          : generated.error);
  const ObjectId span_id =
      generated.value.generation.generated_span_ids.front();
  const Span* span = state.view().spans().find(span_id);
  const Port* port_a = span == nullptr
                           ? nullptr
                           : state.view().ports().find(span->port_a_id);
  const Port* port_b = span == nullptr
                           ? nullptr
                           : state.view().ports().find(span->port_b_id);
  WIRE_TEST_EXPECT_PRESENCE(port_a != nullptr && port_b != nullptr,
                            "variation branch-pick Span endpoints are missing");
  PickResult pick{};
  pick.hit_kind = PickHitKind::kSegment;
  pick.hit_id = span_id;
  pick.hit_pos_world = ScaleVec(
      port_a->world_position + port_b->world_position, 0.5);
  const auto resolved = state.ResolveBackboneBundleVariationBranchPick(
      generated.value.variation_id, pick);
  const auto& pending = CoreStateTestHook::pending_support_nodes(state);
  WIRE_TEST_EXPECT_ANCHOR(
      resolved.ok && pending.size() == 1 &&
          pending.front().bundle_modes.size() == 1 &&
          pending.front().bundle_modes.front().bundle_template_id ==
              kDefaultCommunicationBundleTemplateId,
      resolved.error.empty()
          ? "zero-instance descriptor rule entered the physical branch scope"
          : resolved.error);
  return true;
}

bool C895_route_variation_controls_resolve_and_apply_full_range() {
  using namespace city::wire;
  auto controls = [](double density, double height_spread,
                     double lateral_spread) {
    auto rules = visual_rules();
    for (RandomBackboneBundleRule& rule : rules) {
      if (rule.bundle_template_id == kDefaultHighVoltageBundleTemplateId) {
        continue;
      }
      const double height_center =
          (rule.height_min_m + rule.height_max_m) * 0.5;
      const double height_half =
          (rule.height_max_m - rule.height_min_m) * 0.5 * height_spread;
      const double lateral_center =
          (rule.lateral_abs_min_m + rule.lateral_abs_max_m) * 0.5;
      const double lateral_half =
          (rule.lateral_abs_max_m - rule.lateral_abs_min_m) * 0.5 *
          lateral_spread;
      rule.min_instances = std::max(
          1, static_cast<int>(std::lround(rule.min_instances * density)));
      rule.max_instances = std::max(
          rule.min_instances,
          static_cast<int>(std::lround(rule.max_instances * density)));
      rule.height_min_m = height_center - height_half;
      rule.height_max_m = height_center + height_half;
      rule.lateral_abs_min_m = std::max(0.0, lateral_center - lateral_half);
      rule.lateral_abs_max_m = lateral_center + lateral_half;
    }
    return rules;
  };
  auto input = [&](double density, double height_spread,
                   double lateral_spread) {
    RouteBundleVariationInput descriptor{};
    descriptor.route_seed = 0x8950102;
    descriptor.preferred_side_sign = -1;
    descriptor.pole_type_id = 2;
    descriptor.rules = controls(density, height_spread, lateral_spread);
    return descriptor;
  };
  auto placement_by_key = [](const CoreState& state, ObjectId variation_id) {
    std::map<std::uint64_t, std::pair<double, double>> placements{};
    const SavedBackboneBundleVariation* variation =
        state.view().backbone_bundle_variation(variation_id);
    if (variation == nullptr) return placements;
    for (const SavedBackboneBundleVariationInstance& instance :
         variation->instances) {
      const Bundle* bundle = state.view().bundles().find(instance.bundle_id);
      if (bundle != nullptr) {
        placements.emplace(instance.placement_key,
                           std::pair{bundle->height_m, bundle->lateral_m});
      }
    }
    return placements;
  };

  CoreState state{};
  const RouteBundleVariationInput baseline = input(1.0, 1.0, 1.0);
  const RouteBundleVariationInput dense = input(5.0, 1.0, 1.0);
  const auto baseline_resolved = state.ResolveRouteBundleVariation(baseline);
  const auto dense_resolved = state.ResolveRouteBundleVariation(dense);
  WIRE_TEST_EXPECT_PRESENCE(
      baseline_resolved.ok && dense_resolved.ok &&
          dense_resolved.value.size() > baseline_resolved.value.size(),
      dense_resolved.error.empty()
          ? "Density 5x did not resolve a denser concrete Bundle set"
          : dense_resolved.error);

  const auto generated = state.GenerateBackboneBundleVariation(
      request_with(state, {}), baseline);
  WIRE_TEST_EXPECT_PRESENCE(generated.ok, generated.error);
  const ObjectId variation_id = generated.value.variation_id;
  const auto baseline_placements = placement_by_key(state, variation_id);
  const auto dense_applied =
      state.ApplyBackboneBundleVariation(variation_id, dense);
  const auto dense_placements = placement_by_key(state, variation_id);
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      dense_applied.ok && dense_applied.value &&
          dense_placements.size() > baseline_placements.size() &&
          std::ranges::all_of(dense_resolved.value, [&](const BackboneBundleSpec& line) {
            return line.comes_and_goes || dense_placements.contains(line.placement_key);
          }),
      dense_applied.error.empty()
          ? "Density 5x did not apply its full concrete Bundle set"
          : dense_applied.error);

  const RouteBundleVariationInput taller = input(5.0, 1.75, 1.0);
  const auto taller_applied =
      state.ApplyBackboneBundleVariation(variation_id, taller);
  const auto taller_placements = placement_by_key(state, variation_id);
  const bool height_changed = std::ranges::any_of(
      taller_placements, [&](const auto& placement) {
        const auto previous = dense_placements.find(placement.first);
        return previous != dense_placements.end() &&
               previous->second.first != placement.second.first;
      });
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      taller_applied.ok && taller_applied.value && height_changed,
      taller_applied.error.empty()
          ? "Height spread changed the descriptor without changing concrete placement"
          : taller_applied.error);

  const RouteBundleVariationInput wider = input(5.0, 1.75, 1.75);
  const auto wider_applied =
      state.ApplyBackboneBundleVariation(variation_id, wider);
  const auto wider_placements = placement_by_key(state, variation_id);
  const bool lateral_changed = std::ranges::any_of(
      wider_placements, [&](const auto& placement) {
        const auto previous = taller_placements.find(placement.first);
        return previous != taller_placements.end() &&
               previous->second.second != placement.second.second;
      });
  WIRE_TEST_EXPECT_DIFFERENTIAL(
      wider_applied.ok && wider_applied.value && lateral_changed,
      wider_applied.error.empty()
          ? "Lateral spread changed the descriptor without changing concrete placement"
          : wider_applied.error);

  RouteBundleVariationInput tiny = wider;
  tiny.rules[1].height_min_m += 1e-8;
  tiny.rules[1].height_max_m += 1e-8;
  const auto tiny_resolved = state.ResolveRouteBundleVariation(tiny);
  const auto tiny_applied =
      state.ApplyBackboneBundleVariation(variation_id, tiny);
  const SavedBackboneBundleVariation* tiny_variation =
      state.view().backbone_bundle_variation(variation_id);
  bool tiny_exact = tiny_resolved.ok && tiny_variation != nullptr;
  for (const BackboneBundleSpec& desired : tiny_resolved.value) {
    const auto instance = std::ranges::find_if(
        tiny_variation->instances,
        [&](const SavedBackboneBundleVariationInstance& value) {
          return value.placement_key == desired.placement_key;
        });
    const Bundle* bundle =
        instance == tiny_variation->instances.end()
            ? nullptr
            : state.view().bundles().find(instance->bundle_id);
    tiny_exact = tiny_exact &&
                 (bundle == nullptr ? desired.comes_and_goes
                                    : bundle->height_m == desired.height_m &&
                                          bundle->lateral_m == desired.lateral_m);
  }
  // A nudge below one seat step resolves to the same seats, so Apply has nothing
  // to reconcile. What must hold is that the stored placement is the resolved one.
  WIRE_TEST_EXPECT_ANCHOR(
      tiny_applied.ok && tiny_exact,
      tiny_applied.error.empty()
          ? "sub-tolerance control change was not stored as the exact desired placement"
          : tiny_applied.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(state);
  return true;
}

} // namespace backbone_tests
