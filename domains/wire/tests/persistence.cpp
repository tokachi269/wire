#include "backbone/fixtures.hpp"
#include "helpers.hpp"
#include "registry.hpp"

#include "city/wire/core_state.hpp"
#include "city/wire/core_test_hook.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/model_descriptor.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <map>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

namespace persistence_tests {
namespace {

struct DerivedSnapshot;
bool make_roundtrip_source(city::wire::CoreState* state, std::string* saved, DerivedSnapshot* snapshot);

bool C750_authoritative_save_is_deterministic_and_changes_after_edit() {
  city::wire::CoreState state;
  std::string first_save{};
  std::string repeated_save{};
  if (!make_roundtrip_source(&state, &first_save, nullptr)) return false;
  const auto saved = state.SerializeAuthoritative(&repeated_save);
  if (!saved.ok || first_save.empty() || first_save.rfind("wire_state_b3\n", 0) != 0 ||
      first_save != repeated_save) {
    return false;
  }
  if (state.view().poles().items().empty()) return false;
  const city::wire::Pole& pole = state.view().poles().items().front();
  const auto edited = state.AddPort(pole.id, pole.world_transform.position + city::wire::Vec3d{0.3, 0.2, 2.0});
  if (!edited.ok) return false;
  std::string edited_save{};
  const auto saved_after_edit = state.SerializeAuthoritative(&edited_save);
  return saved_after_edit.ok && edited_save != first_save;
}

bool same_double(double a, double b) {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

bool same_vec3(const city::wire::Vec3d& a, const city::wire::Vec3d& b) {
  return same_double(a.x, b.x) && same_double(a.y, b.y) && same_double(a.z, b.z);
}

bool same_aabb(const city::wire::AABBd& a, const city::wire::AABBd& b) {
  return same_vec3(a.min, b.min) && same_vec3(a.max, b.max);
}

bool same_layout_endpoint(const city::wire::LayoutEndpoint& a, const city::wire::LayoutEndpoint& b) {
  return a.owner_pole_id == b.owner_pole_id && a.relation_kind == b.relation_kind &&
         a.continuity_class == b.continuity_class && a.in_through_pair == b.in_through_pair &&
         a.support_pair_peer_low == b.support_pair_peer_low && a.support_pair_peer_high == b.support_pair_peer_high &&
         a.support_group_id == b.support_group_id && a.lower_required == b.lower_required &&
         a.lowering_blocked_by_policy == b.lowering_blocked_by_policy &&
         a.side_assignment_rule == b.side_assignment_rule &&
         a.support_orientation_rule == b.support_orientation_rule &&
         a.support_orientation_basis == b.support_orientation_basis && a.has_side_axis == b.has_side_axis &&
         same_vec3(a.side_axis, b.side_axis) && same_double(a.chosen_side_sign, b.chosen_side_sign) &&
         a.endpoint_node_id == b.endpoint_node_id && a.port_id == b.port_id &&
         a.source_projection.source_edge_id == b.source_projection.source_edge_id &&
         a.source_projection.source_edge_bundle_id == b.source_projection.source_edge_bundle_id &&
         a.source_projection.from_node_id == b.source_projection.from_node_id &&
         a.source_projection.bundle_template_id == b.source_projection.bundle_template_id &&
         a.source_projection.lane_index == b.source_projection.lane_index &&
         same_double(a.source_projection.t, b.source_projection.t) &&
         a.resolved_socket_id == b.resolved_socket_id && a.flow_kind == b.flow_kind && a.origin == b.origin &&
         a.endpoint_source == b.endpoint_source && a.port_source == b.port_source && a.side == b.side &&
         a.endpoint_mode == b.endpoint_mode &&
         same_vec3(a.support_world, b.support_world) && same_vec3(a.endpoint_world, b.endpoint_world) &&
         same_vec3(a.departure_dir, b.departure_dir) && same_vec3(a.endpoint_offset, b.endpoint_offset) &&
         same_double(a.local_departure_length_m, b.local_departure_length_m) &&
         same_double(a.automatic_branch_down_offset_m, b.automatic_branch_down_offset_m) &&
         same_double(a.branch_down_offset_m, b.branch_down_offset_m) &&
         same_double(a.automatic_endpoint_offset_z_m, b.automatic_endpoint_offset_z_m) &&
         same_double(a.endpoint_offset_z_m, b.endpoint_offset_z_m) &&
         a.default_lower_required == b.default_lower_required && a.same_level_feasible == b.same_level_feasible &&
         a.unresolved_same_level_conflict == b.unresolved_same_level_conflict &&
         a.same_level_reason == b.same_level_reason &&
         same_double(a.projected_spacing_topview_m, b.projected_spacing_topview_m) &&
         same_double(a.required_clearance_m, b.required_clearance_m) &&
         a.solver_used_same_level_constraint == b.solver_used_same_level_constraint &&
         a.used_special_case_ports == b.used_special_case_ports &&
         a.order_decision_policy == b.order_decision_policy && a.order_decision_choice == b.order_decision_choice &&
         a.order_decision_choice_reason == b.order_decision_choice_reason && a.chosen_side == b.chosen_side &&
         a.used_junction_pair_side_assignment == b.used_junction_pair_side_assignment;
}

bool same_layout(const city::wire::SpanLayoutEntry& a, const city::wire::SpanLayoutEntry& b) {
  if (a.span_id != b.span_id || a.flow_kind != b.flow_kind || a.pass_mode != b.pass_mode ||
      a.detail_curve_profile_hint != b.detail_curve_profile_hint || !same_double(a.basis_length_m, b.basis_length_m) ||
      !same_double(a.effective_sag_ratio, b.effective_sag_ratio) ||
      a.continuity_preference != b.continuity_preference ||
      !same_double(a.bend_stiffness_hint, b.bend_stiffness_hint) ||
      !same_double(a.min_bend_radius_hint_m, b.min_bend_radius_hint_m) ||
      a.variation_flow_key != b.variation_flow_key || a.lowering_kind != b.lowering_kind ||
      !same_layout_endpoint(a.start, b.start) || !same_layout_endpoint(a.end, b.end) ||
      a.lowered_support_group_keys.size() != b.lowered_support_group_keys.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.lowered_support_group_keys.size(); ++i) {
    if (!(a.lowered_support_group_keys[i] == b.lowered_support_group_keys[i])) return false;
  }
  return true;
}

struct SpanDerivedSnapshot {
  city::wire::ObjectId span_id = city::wire::kInvalidObjectId;
  city::wire::SpanLayoutEntry layout{};
  std::vector<city::wire::Vec3d> curve_samples{};
  city::wire::AABBd bounds{};
  std::vector<city::wire::AABBd> bound_segments{};
};

struct DerivedSnapshot {
  std::vector<SpanDerivedSnapshot> spans{};
  city::wire::VisualCurvePartCache visual{};
};

bool snapshot_derived(const city::wire::CoreState& state, DerivedSnapshot* out) {
  if (out == nullptr) return false;
  std::vector<city::wire::ObjectId> span_ids{};
  for (const city::wire::Span& span : state.view().spans().items()) span_ids.push_back(span.id);
  std::sort(span_ids.begin(), span_ids.end());
  for (city::wire::ObjectId span_id : span_ids) {
    const auto layout = state.span_layout(span_id);
    const auto* curve = state.find_curve_cache(span_id);
    const auto* bounds = state.find_bounds_cache(span_id);
    if (!layout.has_layout() || curve == nullptr || bounds == nullptr) return false;
    out->spans.push_back({span_id, *layout.entry, curve->detail.sample_points, bounds->whole, bounds->segments});
  }
  out->visual = state.visual_curve_parts();
  return true;
}

bool same_visual_part(const city::wire::VisualCurvePart& a, const city::wire::VisualCurvePart& b) {
  const bool same_section_key =
      a.section_key.logical_span_id == b.section_key.logical_span_id &&
      a.section_key.edge_bundle_id == b.section_key.edge_bundle_id &&
      a.section_key.rule_owner_id == b.section_key.rule_owner_id &&
      a.section_key.rule_id == b.section_key.rule_id &&
      a.section_key.instance_index == b.section_key.instance_index;
  if (a.kind != b.kind || a.supplemental_kind != b.supplemental_kind || a.piece_index != b.piece_index ||
      a.fittings != b.fittings || !same_double(a.resolved_helix_radius_m, b.resolved_helix_radius_m) ||
      a.tied_to_messenger != b.tied_to_messenger ||
      a.node_patch_classification != b.node_patch_classification ||
      a.source_node_id != b.source_node_id || a.source_edge_id != b.source_edge_id ||
      a.source_span_id != b.source_span_id || a.source_bundle_id != b.source_bundle_id ||
      a.bundle_template_id != b.bundle_template_id || a.lane_index != b.lane_index ||
      a.incident_edge_ids != b.incident_edge_ids || !same_vec3(a.boundary_a, b.boundary_a) ||
      !same_vec3(a.boundary_b, b.boundary_b) || !same_vec3(a.tangent_a, b.tangent_a) ||
      !same_vec3(a.tangent_b, b.tangent_b) || !same_vec3(a.attachment_point, b.attachment_point) ||
      a.has_attachment_point != b.has_attachment_point || a.passes_attachment_point != b.passes_attachment_point ||
      a.has_explicit_attachment_orientation != b.has_explicit_attachment_orientation ||
      a.section_count != b.section_count || a.sag_method != b.sag_method || !same_double(a.sag_m, b.sag_m) ||
      a.has_section_key != b.has_section_key || !same_section_key || a.cable_run_id != b.cable_run_id ||
      a.endpoint_a_pole_type_id != b.endpoint_a_pole_type_id ||
      a.endpoint_b_pole_type_id != b.endpoint_b_pole_type_id || a.endpoint_a_band_id != b.endpoint_a_band_id ||
      a.endpoint_b_band_id != b.endpoint_b_band_id || !same_double(a.wire_radius_m, b.wire_radius_m) ||
      a.color_rgba != b.color_rgba || a.material_style != b.material_style ||
      a.bezier_control_points.size() != b.bezier_control_points.size() || a.samples.size() != b.samples.size() ||
      !same_aabb(a.bounds, b.bounds) || a.source_version != b.source_version) {
    return false;
  }
  for (std::size_t i = 0; i < a.bezier_control_points.size(); ++i) {
    if (!same_vec3(a.bezier_control_points[i], b.bezier_control_points[i])) return false;
  }
  for (std::size_t i = 0; i < a.samples.size(); ++i) {
    if (!same_vec3(a.samples[i], b.samples[i])) return false;
  }
  return true;
}

bool same_derived(const DerivedSnapshot& a, const DerivedSnapshot& b) {
  if (a.spans.size() != b.spans.size() || a.visual.parts.size() != b.visual.parts.size() ||
      a.visual.diagnostics.size() != b.visual.diagnostics.size() ||
      a.visual.population_diagnostics.size() != b.visual.population_diagnostics.size() ||
      a.visual.stats.curve_builds != b.visual.stats.curve_builds ||
      a.visual.stats.sections != b.visual.stats.sections) {
    return false;
  }
  for (std::size_t i = 0; i < a.spans.size(); ++i) {
    if (a.spans[i].span_id != b.spans[i].span_id || !same_layout(a.spans[i].layout, b.spans[i].layout) ||
        a.spans[i].curve_samples.size() != b.spans[i].curve_samples.size() ||
        !same_aabb(a.spans[i].bounds, b.spans[i].bounds) ||
        a.spans[i].bound_segments.size() != b.spans[i].bound_segments.size()) {
      return false;
    }
    for (std::size_t j = 0; j < a.spans[i].curve_samples.size(); ++j) {
      if (!same_vec3(a.spans[i].curve_samples[j], b.spans[i].curve_samples[j])) {
        return false;
      }
    }
    for (std::size_t j = 0; j < a.spans[i].bound_segments.size(); ++j) {
      if (!same_aabb(a.spans[i].bound_segments[j], b.spans[i].bound_segments[j])) {
        return false;
      }
    }
  }
  for (std::size_t i = 0; i < a.visual.parts.size(); ++i) {
    if (!same_visual_part(a.visual.parts[i], b.visual.parts[i])) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.visual.diagnostics.size(); ++i) {
    const auto& x = a.visual.diagnostics[i];
    const auto& y = b.visual.diagnostics[i];
    if (x.source_node_id != y.source_node_id || x.source_span_id != y.source_span_id ||
        x.bundle_template_id != y.bundle_template_id || x.lane_index != y.lane_index || x.reason != y.reason) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.visual.population_diagnostics.size(); ++i) {
    const auto& x = a.visual.population_diagnostics[i];
    const auto& y = b.visual.population_diagnostics[i];
    if (x.logical_span_id != y.logical_span_id || x.edge_bundle_id != y.edge_bundle_id ||
        x.rule_id != y.rule_id || x.extra_count_requested != y.extra_count_requested ||
        x.extra_count_accepted != y.extra_count_accepted || x.omitted_count != y.omitted_count ||
        x.reason != y.reason) {
      return false;
    }
  }
  return true;
}

// Runtime versions and instrumentation are excluded by the persistence contract.
bool same_derived_values(DerivedSnapshot a, DerivedSnapshot b) {
  a.visual.stats = {};
  b.visual.stats = {};
  for (auto& part : a.visual.parts) part.source_version = 0;
  for (auto& part : b.visual.parts) part.source_version = 0;
  return same_derived(a, b);
}

city::wire::AttachmentTemplateId replace_attachment_template_id(const city::wire::CoreState& state) {
  for (const auto& [id, value] : state.view().attachment_templates()) {
    if (value.line_interaction_mode == city::wire::AttachmentLineInteractionMode::kReplaceWithInternalPath &&
        !value.internal_paths.empty()) return id;
  }
  return city::wire::kInvalidAttachmentTemplateId;
}

city::wire::CablePopulationRule population_rule(std::uint64_t id) {
  city::wire::CablePopulationRule rule{};
  rule.rule_id = id;
  rule.explicit_seed = 100 + id;
  rule.priority = static_cast<int>(10 + id);
  rule.min_extra_count = 1;
  rule.max_extra_count = 1;
  rule.min_spacing_m = 0.04;
  rule.lateral_min_m = -0.4;
  rule.lateral_max_m = 0.4;
  rule.height_min_m = 4.0;
  rule.height_max_m = 9.0;
  rule.randomness = 0.25;
  return rule;
}

bool has_authored_line_settings(const city::wire::CoreState& state) {
  const auto& view = state.view();
  const auto lv_it = view.bundle_templates().find(city::wire::kDefaultLowVoltageBundleTemplateId);
  if (lv_it == view.bundle_templates().end() || lv_it->second.population_rules.size() < 2 ||
      !lv_it->second.span_visual_assembly.helix_enabled || lv_it->second.tap_assembly_id != 9810 ||
      lv_it->second.support_branch_assembly_id != 9810 || lv_it->second.outlet_binding_assembly_id != 9811 ||
      lv_it->second.inline_assembly_id != 9811 || lv_it->second.tap_inset_m != 0.45 ||
      lv_it->second.inline_min_span_m != 6.0 || lv_it->second.inline_distance_m != 1.7 ||
      lv_it->second.inline_clearance_m != 0.85) return false;
  const auto cable = view.cable_templates().find(lv_it->second.cable_template_id);
  return cable != view.cable_templates().end() && cable->second.connection_slack_m == 0.12;
}

bool full_fat_fixture_is_non_default(const city::wire::CoreState& state) {
  const auto& view = state.view();
  if (!has_authored_line_settings(state)) return false;
  const auto comm_it = view.bundle_templates().find(
      city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kCommunication));
  const auto& overrides = city::wire::CoreStateTestHook::override_state(
      const_cast<city::wire::CoreState&>(state));
  const bool has_manual_port = std::any_of(view.ports().items().begin(), view.ports().items().end(),
      [](const city::wire::Port& port) { return !port.generated_from_template && !port.generated_by_rule; });
  const bool has_tilt = std::any_of(view.poles().items().begin(), view.poles().items().end(),
      [](const city::wire::Pole& pole) { return pole.tilt_magnitude_deg > 0.0; });
  const bool has_midair = std::any_of(view.backbone().nodes.begin(), view.backbone().nodes.end(),
      [](const city::wire::SavedBackboneNode& node) { return node.support_kind == city::wire::SupportKind::kMidair; });
  const bool has_offset_echo = std::any_of(view.backbone().edges.begin(), view.backbone().edges.end(),
      [](const city::wire::SavedBackboneEdge& edge) { return edge.lateral_offset_m == 0.35; });
  const bool has_route_echo = std::any_of(view.backbone().edges.begin(), view.backbone().edges.end(),
      [](const city::wire::SavedBackboneEdge& edge) { return edge.route != 0 || edge.order != 0; });
  return comm_it != view.bundle_templates().end() &&
         comm_it->second.count_rule == city::wire::BundleCountRuleKind::kRange &&
         view.context_profile().style_seed == 4242 && !view.layout_settings().angle_correction_enabled &&
         view.variation_settings().enabled && !overrides.pole_orientation_by_pole.empty() &&
         !overrides.span_endpoint_by_span.empty() && !overrides.span_support_by_span.empty() &&
         has_manual_port && has_tilt && has_midair && has_offset_echo && has_route_echo &&
         !view.attachments().empty();
}
bool make_roundtrip_source(city::wire::CoreState* state, std::string* saved, DerivedSnapshot* snapshot) {
  if (state == nullptr || saved == nullptr) return false;

  city::wire::ContextProfile context = state->view().context_profile();
  context.age = 0.21;
  context.clutter = 0.73;
  context.regularity = 0.38;
  context.service_mix = 0.84;
  context.style_seed = 4242;
  if (!state->UpdateContextProfile(context).ok) return false;
  city::wire::LayoutSettings layout = state->view().layout_settings();
  layout.angle_correction_enabled = false;
  layout.corner_threshold_deg = 63.0;
  layout.min_side_scale = 0.91;
  layout.max_side_scale = 1.42;
  if (!state->UpdateLayoutSettings(layout).ok) return false;
  city::wire::VariationSettings variation = state->view().variation_settings();
  variation.enabled = true;
  variation.global_seed = 987654;
  variation.world_cell_size_m = 31.0;
  variation.sag_variation_scale = 0.13;
  variation.branch_down_offset_variation_scale = 0.17;
  if (!state->UpdateVariationSettings(variation).ok) return false;
  city::wire::GeometrySettings geometry = state->view().geometry_settings();
  geometry.curve_samples = 12;
  geometry.sag_enabled = true;
  geometry.sag_factor = 0.041;
  geometry.pole_clearance_m = 0.19;
  if (!state->UpdateGeometrySettings(geometry).ok) return false;
  city::wire::VisualSettings visual = state->view().visual_settings();
  visual.insulator_length_m = 0.27;
  if (!state->UpdateVisualSettings(visual).ok) return false;

  const city::wire::AttachmentTemplateId attachment_template_id = replace_attachment_template_id(*state);
  if (attachment_template_id == city::wire::kInvalidAttachmentTemplateId) return false;
  city::wire::ModelDescriptor descriptor{};
  descriptor.measurement.name = "persistence_fixture_insulator";
  descriptor.measurement.version = 17;
  descriptor.measurement.replace_length_m = 0.34;
  descriptor.measurement.sockets = {
      {"line_in", city::wire::ModelSocketRole::kLineIn, {-0.17, 0.01, 0.0}, {-1.0, 0.0, 0.0}},
      {"line_out", city::wire::ModelSocketRole::kLineOut, {0.17, -0.01, 0.0}, {1.0, 0.0, 0.0}}};
  const auto built = city::wire::build_attachment_template(descriptor, attachment_template_id);
  if (!built.report.conflicts.empty() || !state->UpdateAttachmentTemplate(built.attachment_template).ok) return false;

  city::wire::BundleTemplate lv = state->view().bundle_templates().at(
      city::wire::kDefaultLowVoltageBundleTemplateId);
  city::wire::ModelAssemblyTemplate fitting{};
  fitting.id = 9810;
  descriptor.measurement.sockets[0].local_position = {-0.17, 0, 0};
  descriptor.measurement.sockets[1].local_position = {0.17, 0, 0};
  descriptor.measurement.sockets.push_back({"drop", {}, {0.08, 0, 0.03}, {1, 0, 0}});
  fitting.parts = {city::wire::build_model_assembly_part(descriptor, 1, "test-fitting").part};
  fitting.wire_socket = city::wire::AssemblySocketRef{1, "drop"};
  if (!state->RegisterModelAssemblyTemplate(fitting).ok) return false;
  lv.tap_assembly_id = fitting.id;
  lv.support_branch_assembly_id = fitting.id;
  fitting.id = 9811;
  fitting.wire_socket.reset();
  if (!state->RegisterModelAssemblyTemplate(fitting).ok) return false;
  lv.outlet_binding_assembly_id = fitting.id;
  lv.inline_assembly_id = fitting.id;
  lv.tap_inset_m = 0.45;
  lv.inline_min_span_m = 6.0;
  lv.inline_distance_m = 1.7;
  lv.inline_clearance_m = 0.85;
  lv.population_rules = {population_rule(31), population_rule(32)};
  lv.support_wire_pole_band_id = 100;
  lv.span_visual_assembly.support_path_enabled = true;
  lv.span_visual_assembly.helix_enabled = true;
  lv.span_visual_assembly.endpoint_trim_m = 0.2;
  lv.span_visual_assembly.visual_member_count = 3;
  lv.span_visual_assembly.visual_member_spacing_m = 0.04;
  if (!state->UpdateBundleTemplate(lv).ok) return false;
  city::wire::CableTemplate cable = state->view().cable_templates().at(lv.cable_template_id);
  cable.default_endpoint_attachment_template_id = attachment_template_id;
  cable.sag_factor = 0.029;
  cable.connection_slack_m = 0.12;
  if (!state->UpdateCableTemplate(cable).ok) return false;
  const auto comm_id = city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kCommunication);
  city::wire::BundleTemplate comm = state->view().bundle_templates().at(comm_id);
  comm.count_rule = city::wire::BundleCountRuleKind::kRange;
  comm.fixed_count = 0;
  comm.min_count = 1;
  comm.max_count = 4;
  comm.default_count = 2;
  if (!state->UpdateBundleTemplate(comm).ok) return false;

  city::wire::BackboneSpec sharp = backbone_tests::line_req(*state);
  sharp.path.polyline = {{0.0, -30.0, 0.0}, {10.0, -30.0, 0.0},
                         {5.0, -21.339745962155614, 0.0}};
  sharp.constraints.lateral_offset_m = 0.35;
  sharp.pole_placement.enable_tilt = true;
  sharp.pole_placement.max_tilt_deg = 9.0;
  const auto generated = state->GenerateFromBackboneSpec(sharp);
  if (!generated.ok || generated.value.generated_span_ids.empty() || generated.value.generated_pole_ids.empty()) return false;

  const city::wire::ObjectId first_pole_id = generated.value.generated_pole_ids.front();
  const city::wire::ObjectId first_span_id = generated.value.generated_span_ids.front();
  if (!state->SetPoleManualYawOverride(first_pole_id, 17.0).ok) return false;
  if (!state->SetSpanEndpointSocketOverride(first_span_id, true, 0).ok) return false;
  if (!state->SetSpanBranchDownOffsetOverride(first_span_id, 0.62).ok) return false;
  const city::wire::ObjectId branch_pole_id = generated.value.generated_pole_ids.back();
  const city::wire::Pole* branch_pole = state->view().poles().find(branch_pole_id);
  if (branch_pole == nullptr) return false;
  const city::wire::Vec3d branch_position = branch_pole->world_transform.position;
  city::wire::BackboneSpec midair_branch = backbone_tests::line_req(*state);
  midair_branch.path.polyline = {branch_position, branch_position + city::wire::Vec3d{4.0, 12.0, 6.0}};
  midair_branch.constraints.lateral_offset_m = 0.35;
  city::wire::BackboneInputSpec::NodeSpec existing_pole{};
  existing_pole.point_index = 0;
  existing_pole.support_kind = city::wire::SupportKind::kPole;
  existing_pole.node_id = branch_pole_id;
  city::wire::BackboneInputSpec::NodeSpec midair_node{};
  midair_node.point_index = 1;
  midair_node.support_kind = city::wire::SupportKind::kMidair;
  midair_branch.path.node_specs = {existing_pole, midair_node};
  if (!state->GenerateFromBackboneSpec(midair_branch).ok) return false;
  const city::wire::Pole* first_pole = state->view().poles().find(first_pole_id);
  if (first_pole == nullptr) return false;
  const city::wire::Vec3d manual_position = first_pole->world_transform.position + city::wire::Vec3d{0.3, -0.2, 3.4};
  if (!state->AddPort(first_pole_id, manual_position, city::wire::PortKind::kGeneric,
                      city::wire::PortLayer::kUnknown).ok) return false;
  const city::wire::AttachmentTemplate* attachment_template = state->find_attachment_template(attachment_template_id);
  if (attachment_template == nullptr ||
      !state->AddAttachment(first_span_id, 0.43, attachment_template->kind, 0.08, attachment_template_id).ok ||
      !state->DeriveGeneratedSpanOutputs(first_span_id).ok) return false;

  return full_fat_fixture_is_non_default(*state) && state->SerializeAuthoritative(saved).ok &&
         (snapshot == nullptr || snapshot_derived(*state, snapshot));
}

bool C751_authoritative_load_roundtrip_rederives_bit_exact_outputs() {
  city::wire::CoreState source;
  std::string saved{};
  DerivedSnapshot source_output{};
  WIRE_TEST_EXPECT_PRESENCE(make_roundtrip_source(&source, &saved, &source_output),
                            "source roundtrip fixture failed");
  city::wire::CoreState first_load;
  const auto first_loaded = first_load.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT_PRESENCE(first_loaded.ok, first_loaded.error);
  DerivedSnapshot before{};
  std::string canonical{};
  WIRE_TEST_EXPECT_PRESENCE(snapshot_derived(first_load, &before), "first load has no derived output");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_derived_values(source_output, before),
                                "first load changed source derived values");
  if (!first_load.SerializeAuthoritative(&canonical).ok) return false;
  city::wire::CoreState second_load;
  DerivedSnapshot after{};
  const auto second_loaded = second_load.DeserializeAuthoritative(canonical);
  WIRE_TEST_EXPECT_PRESENCE(second_loaded.ok, second_loaded.error);
  if (!snapshot_derived(second_load, &after)) return false;
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_derived(before, after),
                                "derived output changed across repeated load");
  return true;
}

bool same_models(const city::wire::CoreState& a, const city::wire::CoreState& b) {
  const auto keyed = [](const city::wire::CoreState& state) {
    std::map<std::string, city::wire::VisualModelInstance> out{};
    for (const auto& item : state.view().visual_model_instances().instances) out.emplace(item.stable_key, item);
    return out;
  };
  const auto x = keyed(a);
  const auto y = keyed(b);
  return x.size() == y.size() && std::ranges::equal(x, y, [](const auto& p, const auto& q) {
    return p.first == q.first && p.second.model_key == q.second.model_key &&
           p.second.owner_pole_id == q.second.owner_pole_id &&
           same_vec3(p.second.world_transform.position, q.second.world_transform.position) &&
           same_vec3(p.second.world_transform.rotation_euler_deg, q.second.world_transform.rotation_euler_deg);
  });
}

// The same with lines that run over several of the squares drawn together.
bool make_long_source(city::wire::CoreState* state, std::string* saved) {
  DerivedSnapshot ignored{};
  if (!make_roundtrip_source(state, saved, &ignored)) return false;
  city::wire::BackboneSpec line = backbone_tests::line_req(*state);
  line.path.polyline = {{-90.0, 60.0, 0.0}, {-60.0, 60.0, 0.0}, {-30.0, 61.0, 0.0}, {0.0, 60.0, 0.0},
                        {30.0, 60.0, 0.0},  {60.0, 64.0, 0.0},  {90.0, 60.0, 0.0}};
  helpers::add_backbone_bundle(line, city::wire::BundleKind::kHighVoltage);
  const auto made = state->GenerateFromBackboneSpec(line);
  if (!made.ok || made.value.generated_pole_ids.size() < 5) return false;
  const city::wire::ObjectId forks_at = made.value.generated_pole_ids[3];
  const auto branch = state->GenerateFromBackboneSpec(
      backbone_tests::hv_branch_req(*state, forks_at, state->view().poles().find(forks_at)->world_transform.position));
  return branch.ok && state->SerializeAuthoritative(saved).ok;
}

bool C963_drawing_a_loaded_state_bit_by_bit_matches_drawing_it_at_once() {
  city::wire::CoreState source;
  std::string saved{};
  WIRE_TEST_EXPECT_PRESENCE(make_long_source(&source, &saved), "source");
  city::wire::CoreState whole;
  WIRE_TEST_EXPECT_PRESENCE(whole.DeserializeAuthoritative(saved).ok, "load at once");
  WIRE_TEST_EXPECT_PRESENCE(whole.view().visual_curve_parts().parts.size() > 20, "nothing drawn at once");
  for (const city::wire::Vec3d from : {city::wire::Vec3d{}, city::wire::Vec3d{500.0, -300.0, 0.0}}) {
    for (const std::size_t most : {std::size_t{1}, std::size_t{3}}) {
      city::wire::CoreState later;
      WIRE_TEST_EXPECT_PRESENCE(later.DeserializeAuthoritative(saved, true).ok, "load to draw later");
      std::string resaved{};
      WIRE_TEST_EXPECT(later.draws_later() && later.view().visual_curve_parts().parts.empty() &&
                           later.SerializeAuthoritative(&resaved).ok && resaved == saved,
                       "the undrawn state is not the saved one");
      int steps = 0;
      for (std::size_t left = saved.size(); left > 0; ++steps) {
        const auto drawn = later.DrawNearest(from, most);
        WIRE_TEST_EXPECT(drawn.ok && drawn.value < left, "a step drew nothing: " + drawn.error);
        left = drawn.value;
      }
      WIRE_TEST_EXPECT_PRESENCE(steps > 3, "all was drawn together");
      std::string why{};
      WIRE_TEST_EXPECT_DIFFERENTIAL(backbone_tests::visual_parts_match_full_rebuild(later, &why), why);
      WIRE_TEST_EXPECT_DIFFERENTIAL(same_models(whole, later), "models differ from those drawn at once");
    }
  }
  return true;
}

bool C964_an_edit_draws_what_was_left_undrawn_first() {
  city::wire::CoreState source;
  std::string saved{};
  WIRE_TEST_EXPECT_PRESENCE(make_long_source(&source, &saved), "source");
  city::wire::CoreState whole;
  city::wire::CoreState later;
  WIRE_TEST_EXPECT_PRESENCE(whole.DeserializeAuthoritative(saved).ok && later.DeserializeAuthoritative(saved, true).ok &&
                                later.DrawNearest({}, 1).ok && later.draws_later(),
                            "load");
  whole.EnableHistory();
  DerivedSnapshot before{};
  WIRE_TEST_EXPECT_PRESENCE(snapshot_derived(whole, &before), "nothing drawn at once");
  const auto move = [](city::wire::CoreState& state) {
    const auto pole = state.view().poles().items().front();
    auto to = pole.world_transform;
    to.position.y += 1.0;
    return state.MovePole(pole.id, to).ok;
  };
  WIRE_TEST_EXPECT(move(whole) && move(later), "move a pole");
  DerivedSnapshot expected{};
  DerivedSnapshot edited{};
  WIRE_TEST_EXPECT_PRESENCE(snapshot_derived(whole, &expected) && snapshot_derived(later, &edited), "nothing drawn");
  WIRE_TEST_EXPECT_DIFFERENTIAL(!later.draws_later() && same_derived_values(expected, edited) && same_models(whole, later),
                                "the edit met an undrawn state");
  DerivedSnapshot undone{};
  WIRE_TEST_EXPECT(later.UndoLastEdit().ok && snapshot_derived(later, &undone), "undo");
  WIRE_TEST_EXPECT_DIFFERENTIAL(same_derived_values(before, undone), "undo went back to an undrawn state");
  return true;
}

bool C752_authoritative_load_resave_is_byte_identical() {
  city::wire::CoreState source;
  std::string saved{};
  DerivedSnapshot ignored{};
  if (!make_roundtrip_source(&source, &saved, &ignored)) return false;
  city::wire::CoreState loaded;
  std::string resaved{};
  return loaded.DeserializeAuthoritative(saved).ok &&
         loaded.SerializeAuthoritative(&resaved).ok && resaved == saved;
}

bool C753_authoritative_load_continues_editing_without_id_collision() {
  city::wire::CoreState source;
  const auto made = source.GenerateFromBackboneSpec(backbone_tests::line_req(source));
  std::string saved{};
  if (!made.ok || made.value.generated_pole_ids.empty() || !source.SerializeAuthoritative(&saved).ok) return false;
  const city::wire::ObjectId next_id = source.next_id();
  city::wire::CoreState loaded;
  if (!loaded.DeserializeAuthoritative(saved).ok) return false;
  const auto* end_pole = loaded.view().poles().find(made.value.generated_pole_ids.back());
  if (end_pole == nullptr) return false;
  city::wire::BackboneSpec extension = backbone_tests::line_req(loaded);
  extension.path.polyline = {end_pole->world_transform.position,
                             {end_pole->world_transform.position.x + 12.0,
                              end_pole->world_transform.position.y + 8.0, 0.0}};
  extension.path.node_specs.push_back(backbone_tests::pole_spec(0, end_pole->id));
  const auto extended = loaded.GenerateFromBackboneSpec(extension);
  WIRE_TEST_EXPECT_PRESENCE(extended.ok, extended.error);
  WIRE_TEST_EXPECT_BACKBONE_INVARIANTS(loaded);
  std::unordered_set<city::wire::ObjectId> ids{};
  for (const city::wire::Pole& pole : loaded.view().poles().items()) {
    if (!ids.insert(pole.id).second) return false;
  }
  city::wire::CableTemplate cable = loaded.view().cable_templates().begin()->second;
  cable.outer_diameter_m += 0.001;
  return loaded.next_id() > next_id && loaded.UpdateCableTemplate(cable).ok;
}

bool C754_authoritative_load_rejects_invalid_text_without_mutation() {
  city::wire::CoreState state;
  const auto request = backbone_tests::line_req(state);
  const auto generated = state.GenerateFromBackboneSpec(request);
  WIRE_TEST_EXPECT_PRESENCE(generated.ok, generated.error);
  WIRE_TEST_EXPECT_PRESENCE(!state.view().backbone().edges.empty(), "failed-load fixture has no edge");
  const auto edge = state.view().backbone().edges.front();
  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = edge.node_a;
  pick.segment_node_b_id = edge.node_b;
  pick.segment_endpoint_a_world = request.path.polyline.front();
  pick.segment_endpoint_b_world = request.path.polyline.back();
  city::wire::ResolveBranchPickOptions options{};
  options.selected_bundle_template_ids = {city::wire::kDefaultLowVoltageBundleTemplateId};
  const auto resolved = state.ResolveBranchPick(pick, options);
  WIRE_TEST_EXPECT_PRESENCE(resolved.ok, resolved.error);
  WIRE_TEST_EXPECT_PRESENCE(!city::wire::CoreStateTestHook::pending_support_nodes(state).empty(),
                            "failed-load fixture must contain a pending branch");

  city::wire::BackboneSpec branch = backbone_tests::line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto retry = [&](city::wire::CoreState copy, std::string* saved,
                         city::wire::ObjectId* next_pending) {
    if (!copy.GenerateFromBackboneSpec(branch).ok || !copy.SerializeAuthoritative(saved).ok) return false;
    copy.ClearPendingSupportNodes();
    auto next_pick = pick;
    next_pick.hit_pos_world = {3.0, 0.0, 0.0};
    const auto next = copy.ResolveBranchPick(next_pick, options);
    if (!next.ok) return false;
    *next_pending = next.value.resolved_node_id;
    return true;
  };
  std::string saved{}, expected_retry;
  DerivedSnapshot before{};
  city::wire::ObjectId expected_pending{};
  WIRE_TEST_EXPECT_PRESENCE(state.SerializeAuthoritative(&saved).ok, "failed-load fixture save failed");
  WIRE_TEST_EXPECT_PRESENCE(snapshot_derived(state, &before), "failed-load fixture has no derived output");
  WIRE_TEST_EXPECT_PRESENCE(retry(state, &expected_retry, &expected_pending), "baseline branch retry failed");
  city::wire::CoreState valid_probe;
  WIRE_TEST_EXPECT_PRESENCE(valid_probe.DeserializeAuthoritative(saved).ok, "valid archive control failed");
  // 保存済みの段を補完・振り直しする読込経路は別ルートの予約段を壊すため持たない (正本はstate_and_persistence.md)
  const auto saved_with_support_levels = [&](int level, bool all) {
    city::wire::CoreState copy = state;
    auto& bindings = city::wire::CoreStateTestHook::backbone(copy).port_bindings;
    if (bindings.empty()) return std::string{};
    for (city::wire::SavedBackbonePortBinding& binding : bindings) {
      binding.support_level = level;
      if (!all) break;
    }
    std::string text{};
    return copy.SerializeAuthoritative(&text).ok ? text : std::string{};
  };
  const std::string missing_support_levels = saved_with_support_levels(-1, true);
  const std::string ungrouped_lowered_row = saved_with_support_levels(2, false);
  WIRE_TEST_EXPECT_PRESENCE(!missing_support_levels.empty() && !ungrouped_lowered_row.empty(),
                            "failed-load fixture has no saved support levels");
  const std::vector<std::string> invalid = {
      "wire_state_v4\n",
      "wire_state_b0\n",
      saved + '\0',
      saved.substr(0, saved.size() - 1),
      missing_support_levels,
      ungrouped_lowered_row};
  for (const std::string& text : invalid) {
    const auto loaded = state.DeserializeAuthoritative(text);
    WIRE_TEST_EXPECT_ANCHOR(!loaded.ok, "invalid load unexpectedly succeeded");
    std::string after{};
    WIRE_TEST_EXPECT_PRESENCE(state.SerializeAuthoritative(&after).ok, "save after rejected load failed");
    WIRE_TEST_EXPECT_DIFFERENTIAL(after == saved, "failed load changed authoritative state or identity counters");
    DerivedSnapshot after_derived{};
    WIRE_TEST_EXPECT_DIFFERENTIAL(snapshot_derived(state, &after_derived) && same_derived(before, after_derived),
                                  "failed load changed derived output");
    std::string actual_retry;
    city::wire::ObjectId actual_pending{};
    WIRE_TEST_EXPECT_DIFFERENTIAL(retry(state, &actual_retry, &actual_pending),
                                  "failed load consumed or corrupted the pending branch");
    WIRE_TEST_EXPECT_DIFFERENTIAL(actual_retry == expected_retry && actual_pending == expected_pending,
                                  "failed load changed branch retry or pending identity allocation");
  }
  return true;
}

bool C756_persistence_has_no_type_specific_write_read_wrappers() {
  const std::filesystem::path source = backbone_tests::repo_root() / "domains" / "wire" / "src" / "state" / "persistence.cpp";
  std::string text{};
  if (!backbone_tests::file_text(source, &text)) return false;
  return text.find("#define WRITE_") == std::string::npos &&
         text.find("#define READ_") == std::string::npos &&
         text.find("void write_pole(") == std::string::npos &&
         text.find("bool read_pole(") == std::string::npos &&
         text.find("void write_bundle_template(") == std::string::npos &&
         text.find("bool read_bundle_template(") == std::string::npos;
}

bool C757_authoritative_roundtrip_compares_fields_directly() {
  city::wire::CoreState source;
  std::string saved{};
  DerivedSnapshot ignored{};
  WIRE_TEST_EXPECT_PRESENCE(make_roundtrip_source(&source, &saved, &ignored), "missing non-default archive inputs");
  city::wire::CoreState loaded;
  const auto result = loaded.DeserializeAuthoritative(saved);
  WIRE_TEST_EXPECT_PRESENCE(result.ok, result.error);
  WIRE_TEST_EXPECT_ORACLE(has_authored_line_settings(loaded), "lost fitting references or cable settings on reload");
  WIRE_TEST_EXPECT_DIFFERENTIAL(city::wire::CoreStateTestHook::authoritative_equals(source, loaded),
                                "authoritative fields differ after reload");
  return true;
}

bool C763_model_assembly_registration_is_transactional_and_persistent() {
  city::wire::CoreState state;
  city::wire::ModelAssemblyTemplate assembly{};
  assembly.id = 9001;
  city::wire::ModelAssemblyPart part{};
  part.part_id = 7;
  part.model_key = "hv_phase_1_disc_3";
  part.descriptor_version = 11;
  part.local_transform.position = {0.1, -0.2, 0.3};
  part.sockets.push_back({"wire", {0.35, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.006, 0x202020ffu});
  part.sockets.push_back({"mount", {0.0, 0.0, 0.1}, {0.0, 0.0, 1.0}});
  assembly.parts.push_back(part);
  assembly.wire_socket = city::wire::AssemblySocketRef{7, "wire"};
  assembly.endpoint_mount_socket = city::wire::AssemblySocketRef{7, "mount"};
  if (!state.RegisterModelAssemblyTemplate(assembly).ok) return false;

  std::string saved{};
  if (!state.SerializeAuthoritative(&saved).ok) return false;
  city::wire::CoreState loaded;
  if (!loaded.DeserializeAuthoritative(saved).ok ||
      loaded.view().model_assembly_templates().at(assembly.id) != assembly) {
    return false;
  }
  city::wire::ModelAssemblyTemplate invalid = assembly;
  invalid.id = 9002;
  invalid.wire_socket = city::wire::AssemblySocketRef{7, "missing"};
  const auto rejected = state.RegisterModelAssemblyTemplate(invalid);
  std::string after{};
  return !rejected.ok && rejected.error.find("ModelAssemblyWireSocketMissing") != std::string::npos &&
         state.SerializeAuthoritative(&after).ok && after == saved &&
         !state.RegisterModelAssemblyTemplate(assembly).ok;
}

void register_tests(test_registry::TestRegistry& tests) {
  test_registry::AddTest(tests, "C750_authoritative_save_is_deterministic_and_changes_after_edit",
                         "authoritative save is versioned, deterministic, and changes after state edit",
                         "Invariant", false, C750_authoritative_save_is_deterministic_and_changes_after_edit);
  test_registry::AddTest(tests, "C751_authoritative_load_roundtrip_rederives_bit_exact_outputs",
                         "authoritative load preserves source derived values and repeated-load bit equality",
                         "Invariant", false, C751_authoritative_load_roundtrip_rederives_bit_exact_outputs);
  test_registry::AddTest(tests, "C963_drawing_a_loaded_state_bit_by_bit_matches_drawing_it_at_once",
                         "a loaded state drawn from near to far ends as one drawn at once",
                         "Invariant", false, C963_drawing_a_loaded_state_bit_by_bit_matches_drawing_it_at_once);
  test_registry::AddTest(tests, "C964_an_edit_draws_what_was_left_undrawn_first",
                         "an edit and its undo never meet an undrawn state",
                         "Invariant", false, C964_an_edit_draws_what_was_left_undrawn_first);
  test_registry::AddTest(tests, "C752_authoritative_load_resave_is_byte_identical",
                         "authoritative load resaves to identical bytes", "Exact", false,
                         C752_authoritative_load_resave_is_byte_identical);
  test_registry::AddTest(tests, "C753_authoritative_load_continues_editing_without_id_collision",
                         "loaded authoritative state continues generation and template editing without id collision",
                         "Invariant", false, C753_authoritative_load_continues_editing_without_id_collision);
  test_registry::AddTest(tests, "C754_authoritative_load_rejects_invalid_text_without_mutation",
                         "authoritative load rejects version, unknown-key, and truncation errors without mutation",
                         "Boundary", true, C754_authoritative_load_rejects_invalid_text_without_mutation);
  test_registry::AddSourceGuardTest(tests, "C756_persistence_has_no_type_specific_write_read_wrappers",
                         "persistence derives write and read from type archive visitors",
                         "Boundary", false, C756_persistence_has_no_type_specific_write_read_wrappers);
  test_registry::AddTest(tests, "C757_authoritative_roundtrip_compares_fields_directly",
                         "authoritative roundtrip compares every archived field directly",
                         "Invariant", false, C757_authoritative_roundtrip_compares_fields_directly);
  test_registry::AddTest(tests, "C763_model_assembly_registration_is_transactional_and_persistent",
                         "model assembly registration validates before mutation and survives save/load",
                         "Boundary", true, C763_model_assembly_registration_is_transactional_and_persistent);
}

WIRE_REGISTER_TEST_SUITE(register_tests);

} // namespace
} // namespace persistence_tests
