#include "fixtures.hpp"
#include "cases.hpp"

#include "../registry.hpp"

#include "city/wire/core_test_hook.hpp"
#include "city/wire/core_view.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

using namespace helpers;

namespace backbone_tests {

bool C892_generic_pipeline_and_rebuild_do_not_read_variation_retention() {
  const std::filesystem::path pipeline =
      repo_root() / "domains" / "wire" / "src" / "generation" /
      "backbone" / "pipeline.cpp";
  const std::filesystem::path regenerate =
      repo_root() / "domains" / "wire" / "src" / "generation" /
      "backbone" / "regenerate.cpp";
  std::string pipeline_text{};
  std::string regenerate_text{};
  if (!file_text(pipeline, &pipeline_text) ||
      !file_text(regenerate, &regenerate_text)) {
    return false;
  }
  const std::array<std::string, 4> pipeline_forbidden = {
      "backbone_bundle_variations", "SavedBackboneBundleVariationMembership",
      "retained_edge_ids", "preserve_edge_ids"};
  for (const std::string& token : pipeline_forbidden) {
    if (contains_text(pipeline_text, token)) {
      return false;
    }
  }
  std::string rebuild_body{};
  std::string route_builder_body{};
  if (!function_body(
          regenerate_text,
          "EditResult<bool> CoreState::rebuild_loaded_outputs()",
          &rebuild_body) ||
      !function_body(
          regenerate_text,
          "EditResult<std::vector<LoadedRoute>> continuity_routes_from_saved_graph(",
          &route_builder_body)) {
    return false;
  }
  const std::array<std::string, 4> rebuild_forbidden = {
      "backbone_bundle_variations", "memberships", "retained_edge_ids",
      "preserve_edge_ids"};
  for (const std::string& token : rebuild_forbidden) {
    if (contains_text(rebuild_body, token) ||
        contains_text(route_builder_body, token)) {
      return false;
    }
  }
  return !contains_text(regenerate_text, "retained_edge_ids") &&
         !contains_text(regenerate_text, "preserve_edge_ids") &&
         contains_text(rebuild_body,
                       "continuity_routes_from_saved_graph(saved)");
}

bool C370_backbone_no_v1_deps() {
  const std::filesystem::path dir = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone";
  const std::vector<std::string> banned = {
      "support_layout_",
      "JunctionRelationKind",
      "SpanSupportLayoutDecisionSeed",
      "Authority",
      "Materialization",
      "generate_span_curve",
      "cache_rebuilt_span_geometry",
      "rebuild_span_bounds",
      "rebuild_span_visual",
      "build_aabb_from_points",
      "build_aabb_from_two_points",
      "Commit",
      "recalc",
      "materialization",
      "authority",
  };
  for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::string text;
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    for (const std::string& token : banned) {
      if (contains_text(text, token)) {
        return false;
      }
    }
  }
  return true;
}

bool C387_backbone_pairs_are_single_source() {
  const std::filesystem::path file = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string text;
  if (!file_text(file, &text)) {
    return false;
  }
  const std::string signature = "EditResult<pairs> pipeline::make(const graph& made) const";
  const std::size_t first = text.find(signature);
  if (first == std::string::npos || text.find(signature, first + signature.size()) != std::string::npos) {
    return false;
  }
  return !contains_text(text, "make_pairs") && !contains_text(text, "build_pairs") &&
         !contains_text(text, "regenerate_pairs");
}

bool C391_backbone_no_kind_label() {
  const std::filesystem::path dir = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone";
  const std::vector<std::string> banned = {
      "ThroughMain",
      "SideBranch",
      "CrossUnderpass",
      "CornerContinuation",
      "enum class junction",
      "enum class role",
  };
  for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::string text;
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    for (const std::string& token : banned) {
      if (contains_text(text, token)) {
        return false;
      }
    }
  }
  return true;
}

bool C395_backbone_is_new_does_not_affect_pairs() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  std::string body;
  if (!function_body(cpp, "EditResult<pairs> pipeline::make(const graph& made) const", &body)) {
    return false;
  }
  return !contains_text(body, "n.is_new") &&
         !contains_text(body, "made.nodes[n.id].is_new");
}

bool C396_backbone_existing_pole_does_not_read_existing_spans() {
  struct snapshot {
    city::wire::SpanLayoutRule rule{};
    city::wire::SpanLayoutEntry layout{};
    city::wire::CurveCacheEntry curve{};
    city::wire::BoundsCacheEntry bounds{};
    city::wire::SpanVisualCacheEntry visual{};
    city::wire::SpanRenderCacheEntry render{};
    std::uint64_t runtime_version = 0;
  };
  const auto same_points = [](const std::vector<city::wire::Vec3d>& lhs,
                              const std::vector<city::wire::Vec3d>& rhs) {
    if (lhs.size() != rhs.size()) return false;
    for (std::size_t i = 0; i < lhs.size(); ++i) {
      if (!almost_equal(lhs[i], rhs[i], 1e-12)) return false;
    }
    return true;
  };
  const auto same_rule = [](const city::wire::SpanLayoutRule& lhs, const city::wire::SpanLayoutRule& rhs) {
    return lhs.span_id == rhs.span_id && lhs.flow_kind == rhs.flow_kind && lhs.pass_mode == rhs.pass_mode &&
           lhs.variation_flow_key == rhs.variation_flow_key && lhs.lowering_kind == rhs.lowering_kind &&
           lhs.start.endpoint_node_id == rhs.start.endpoint_node_id && lhs.start.port_id == rhs.start.port_id &&
           lhs.end.endpoint_node_id == rhs.end.endpoint_node_id &&
           lhs.end.port_id == rhs.end.port_id;
  };
  const auto same_layout = [](const city::wire::SpanLayoutEntry& lhs, const city::wire::SpanLayoutEntry& rhs) {
    return lhs.span_id == rhs.span_id && lhs.flow_kind == rhs.flow_kind && lhs.pass_mode == rhs.pass_mode &&
           lhs.variation_flow_key == rhs.variation_flow_key && lhs.lowering_kind == rhs.lowering_kind &&
           lhs.source_version == rhs.source_version && almost_equal(lhs.basis_length_m, rhs.basis_length_m, 1e-12) &&
           almost_equal(lhs.start.support_world, rhs.start.support_world, 1e-12) &&
           almost_equal(lhs.start.endpoint_world, rhs.start.endpoint_world, 1e-12) &&
           almost_equal(lhs.end.support_world, rhs.end.support_world, 1e-12) &&
           almost_equal(lhs.end.endpoint_world, rhs.end.endpoint_world, 1e-12);
  };
  city::wire::CoreState state;
  city::wire::BackboneSpec first = line_req(state);
  const auto first_out = state.GenerateFromBackboneSpec(first);
  if (!first_out.ok || first_out.value.generated_pole_ids.empty() || first_out.value.generated_span_ids.empty()) {
    return false;
  }
  std::vector<snapshot> before{};
  for (city::wire::ObjectId span_id : first_out.value.generated_span_ids) {
    const auto rules = state.span_layout_rules(span_id);
    const auto layout = state.span_layout(span_id);
    const auto* curve = state.find_curve_cache(span_id);
    const auto* bounds = state.find_bounds_cache(span_id);
    const auto* visual = state.find_span_visual_cache(span_id);
    const auto* render = state.find_span_render_cache(span_id);
    const auto* runtime = state.view().find_span_runtime_state(span_id);
    if (!rules.has_rule() || !layout.has_layout() || curve == nullptr || bounds == nullptr || visual == nullptr ||
        render == nullptr || runtime == nullptr) {
      return false;
    }
    before.push_back({*rules.rule, *layout.entry, *curve, *bounds, *visual, *render, runtime->data_version});
  }
  const city::wire::ObjectId existing = first_out.value.generated_pole_ids.front();
  const auto* existing_pole = state.view().poles().find(existing);
  if (existing_pole == nullptr) {
    return false;
  }
  city::wire::BackboneSpec second = line_req(state);
  second.path.polyline = {existing_pole->world_transform.position, {0.0, 10.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = city::wire::SupportKind::kPole;
  node.node_id = existing;
  second.path.node_specs.push_back(node);
  const auto second_out = state.GenerateFromBackboneSpec(second);
  if (!second_out.ok || second_out.value.generated_span_ids.empty()) {
    return false;
  }
  for (city::wire::ObjectId span_id : second_out.value.generated_span_ids) {
    if (!state.span_layout_rules(span_id).has_rule() || !state.span_layout(span_id).has_layout() ||
        state.find_curve_cache(span_id) == nullptr || state.find_bounds_cache(span_id) == nullptr) {
      return false;
    }
  }
  for (std::size_t i = 0; i < first_out.value.generated_span_ids.size(); ++i) {
    const city::wire::ObjectId span_id = first_out.value.generated_span_ids[i];
    const auto rules = state.span_layout_rules(span_id);
    const auto layout = state.span_layout(span_id);
    const auto* curve = state.find_curve_cache(span_id);
    const auto* bounds = state.find_bounds_cache(span_id);
    const auto* visual = state.find_span_visual_cache(span_id);
    const auto* render = state.find_span_render_cache(span_id);
    const auto* runtime = state.view().find_span_runtime_state(span_id);
    const bool changed = std::find(second_out.change_set.updated_ids.begin(), second_out.change_set.updated_ids.end(), span_id) !=
                             second_out.change_set.updated_ids.end() ||
                         std::find(second_out.change_set.deleted_ids.begin(), second_out.change_set.deleted_ids.end(), span_id) !=
                             second_out.change_set.deleted_ids.end();
    if (!rules.has_rule() || !layout.has_layout() || curve == nullptr || bounds == nullptr || visual == nullptr ||
        render == nullptr || runtime == nullptr || !same_rule(*rules.rule, before[i].rule) ||
        curve->detail.sample_points.size() < 2 ||
        !almost_equal(curve->detail.sample_points.front(), layout.entry->start.endpoint_world, 1e-9) ||
        !almost_equal(curve->detail.sample_points.back(), layout.entry->end.endpoint_world, 1e-9)) {
      return false;
    }
    if (changed) {
      if (same_layout(*layout.entry, before[i].layout) ||
          curve->source_version != runtime->data_version ||
          bounds->source_version != runtime->data_version ||
          visual->source_version != runtime->data_version ||
          render->source_version != runtime->data_version ||
          runtime->data_version == before[i].runtime_version) {
        return false;
      }
    } else if (!same_layout(*layout.entry, before[i].layout) ||
               curve->source_version != before[i].curve.source_version ||
               !same_points(curve->detail.sample_points, before[i].curve.detail.sample_points) ||
               bounds->source_version != before[i].bounds.source_version ||
               !almost_equal(bounds->whole.min, before[i].bounds.whole.min, 1e-12) ||
               !almost_equal(bounds->whole.max, before[i].bounds.whole.max, 1e-12) ||
               bounds->segments.size() != before[i].bounds.segments.size() ||
               visual->source_version != before[i].visual.source_version ||
               render->source_version != before[i].render.source_version ||
               runtime->data_version != before[i].runtime_version) {
      return false;
    }
  }
  return true;
}

bool C402_backbone_bundle_spec_does_not_affect_pairs() {
  city::wire::CoreState single;
  city::wire::BackboneSpec a = poly3_req(single);
  const std::vector<city::wire::Vec3d> pa = pole_positions_for(single, a);

  city::wire::CoreState multi;
  city::wire::BackboneSpec b = poly3_req(multi);
  add_backbone_bundle(b, city::wire::BundleKind::kCommunication);
  const std::vector<city::wire::Vec3d> pb = pole_positions_for(multi, b);
  if (pa.empty() || pa.size() != pb.size()) {
    return false;
  }
  for (std::size_t i = 0; i < pa.size(); ++i) {
    if (!almost_equal(pa[i], pb[i], 1e-9)) {
      return false;
    }
  }
  return true;
}

bool C410_placement_height_does_not_affect_pairs() {
  const std::filesystem::path file = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string text;
  if (!file_text(file, &text)) {
    return false;
  }
  std::string body;
  if (!function_body(text, "EditResult<pairs> pipeline::make(const graph& made) const", &body)) {
    return false;
  }
  return !contains_text(body, "pole_type") && !contains_text(body, "PortPlacementBand") &&
         !contains_text(body, "height") && !contains_text(body, "BundleTemplate") &&
         !contains_text(body, "spec_.bundles");
}

bool C413_backbone_lateral_offset_does_not_affect_pairs() {
  const std::filesystem::path file = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string text;
  if (!file_text(file, &text)) {
    return false;
  }
  const std::string marker = "EditResult<pairs> pipeline::make(const graph& made) const";
  const std::size_t start = text.find(marker);
  if (start == std::string::npos) {
    return false;
  }
  const std::size_t end = text.find("EditResult<intent> pipeline::make", start);
  const std::string body = text.substr(start, end == std::string::npos ? std::string::npos : end - start);
  return !contains_text(body, "constraints") && !contains_text(body, "lateral_offset_m");
}

bool C420_backbone_node_mode_does_not_affect_pairs() {
  const std::filesystem::path file = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string text;
  if (!file_text(file, &text)) {
    return false;
  }
  const std::string marker = "EditResult<pairs> pipeline::make(const graph& made) const";
  const std::size_t start = text.find(marker);
  if (start == std::string::npos) {
    return false;
  }
  const std::size_t end = text.find("EditResult<intent> pipeline::make", start);
  const std::string body = text.substr(start, end == std::string::npos ? std::string::npos : end - start);
  return !contains_text(body, "node_bundle_modes") && !contains_text(body, "BundleNodeMode");
}

bool C421_backbone_topo_row_carries_source() {
  const std::filesystem::path header = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.hpp";
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string h;
  std::string cpp;
  if (!file_text(header, &h) || !file_text(source, &cpp)) {
    return false;
  }
  const std::size_t trow_pos = h.find("struct trow");
  const std::size_t tspan_pos = h.find("struct tspan", trow_pos);
  if (trow_pos == std::string::npos || tspan_pos == std::string::npos) {
    return false;
  }
  const std::string trow_body = h.substr(trow_pos, tspan_pos - trow_pos);
  if (!contains_text(trow_body, "std::size_t row") || !contains_text(trow_body, "std::size_t node") ||
      !contains_text(trow_body, "src source") || !contains_text(trow_body, "Vec3d axis")) {
    return false;
  }
  const std::size_t ports_pos = cpp.find("EditResult<bool> pipeline::emit_ports");
  const std::size_t spans_pos = cpp.find("EditResult<bool> pipeline::emit_spans", ports_pos);
  if (ports_pos == std::string::npos || spans_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(ports_pos, spans_pos - ports_pos);
  return contains_text(body, "tr.row = r.id") && contains_text(body, "tr.node = r.node") &&
         contains_text(body, "tr.source = r.source") && contains_text(body, "tr.axis = r.axis");
}

bool C439_backbone_source_still_avoids_support_layout_entrypoint() {
  const std::filesystem::path dir = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone";
  for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::string text;
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    if (contains_text(text, "cache_span_support_layout") || contains_text(text, "support_layout_")) {
      return false;
    }
  }
  return true;
}

bool C440_backbone_does_not_read_authoritative_backbone_directly() {
  const std::filesystem::path dir = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone";
  for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::string text;
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    if (entry.path().filename() == "pipeline.cpp") {
      std::string retire_body;
      if (function_body(text, "void pipeline::retire_untouched(route* route)", &retire_body)) {
        const std::size_t pos = text.find(retire_body);
        if (pos != std::string::npos) {
          text.replace(pos, retire_body.size(), "");
        }
      }
    }
    if (contains_text(text, "authoritative_.backbone")) {
      return false;
    }
  }
  return true;
}

bool C446_backbone_layout_boundary_behavior_unchanged() {
  city::wire::CoreState state;
  city::wire::BackboneSpec req = line_req(state);
  const auto out = state.GenerateFromBackboneSpec(req);
  if (!out.ok || out.value.generated_span_ids.empty()) {
    return false;
  }
  for (city::wire::ObjectId span_id : out.value.generated_span_ids) {
    if (!state.span_layout_rules(span_id).has_rule() || !state.span_layout(span_id).has_layout() ||
        state.find_curve_cache(span_id) == nullptr || state.find_bounds_cache(span_id) == nullptr) {
      return false;
    }
  }
  return true;
}

bool C449_backbone_layout_read_does_not_expose_authority() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "state" / "span_runtime.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("SpanLayoutView CoreState::span_layout");
  const std::size_t next_pos = cpp.find("SpanLayoutRulesView CoreState::span_layout_rules", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "span_layout_cache.layout_view") && !contains_text(body, "authority_view") &&
         !contains_text(body, "contract_view") && !contains_text(body, "seed");
}

bool C452_backbone_layout_state_does_not_expose_old_contract_names() {
  const std::filesystem::path header = repo_root() / "domains" / "wire" / "include" / "city" / "wire" / "span_layout_types.hpp";
  std::string h;
  if (!file_text(header, &h)) {
    return false;
  }
  const std::size_t type_pos = h.find("struct SpanLayoutState");
  const std::size_t next_pos = h.find("struct LoweredSupportGroupPlacement", type_pos);
  if (type_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = h.substr(type_pos, next_pos - type_pos);
  return !contains_text(body, "authority") && !contains_text(body, "seed") && !contains_text(body, "contract");
}

bool C456_backbone_source_avoids_old_layout_cache_names() {
  const std::filesystem::path dir = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone";
  const std::vector<std::string> banned = {"support_layout_cache", "support_layout_projection",
                                           "support_layout_contract"};
  for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::string text;
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    for (const std::string& token : banned) {
      if (contains_text(text, token)) {
        return false;
      }
    }
  }
  return true;
}

bool C457_backbone_layout_cache_boundary_behavior_unchanged() {
  return C446_backbone_layout_boundary_behavior_unchanged();
}

bool C465_backbone_duplicate_policy_does_not_read_existing_spans() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<bool> pipeline::check(const pairs& ps) const");
  const std::size_t next_pos = cpp.find("EditResult<bool> pipeline::emit_bundles", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "backbone_index().edge_bundles") && contains_text(body, "backbone_edge_bundle") &&
         !contains_text(body, ".spans") && !contains_text(body, "span_layout") && !contains_text(body, "seed") &&
         !contains_text(body, "layout");
}

bool C470_backbone_row_port_identity_does_not_use_position_match() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "state" / "backbone.cpp";
  std::string cpp;
  std::string body;
  if (!file_text(source, &cpp) ||
      !function_body(cpp, "EditResult<bool> CoreState::bind_backbone_port", &body)) {
    return false;
  }
  return contains_text(body, "edge_bundle_id") && contains_text(body, "row_key") &&
         !contains_text(body, "world_position") && !contains_text(body, "span_layout") &&
         !contains_text(body, "seed") && !contains_text(body, "position");
}

bool C475_backbone_port_resolution_does_not_read_existing_layout() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<ObjectId> resolve_port_binding");
  const std::size_t next_pos = cpp.find("bool route_clear_of_avoid_points", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "backbone_port_bindings_for_row") && !contains_text(body, "span_layout") &&
         !contains_text(body, "support_layout") && !contains_text(body, "seed") &&
         !contains_text(body, "world_position") && !contains_text(body, "position");
}

bool C479_backbone_row_separation_does_not_change_pairs() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t make_pos = cpp.find("EditResult<pairs> pipeline::make");
  const std::size_t check_pos = cpp.find("EditResult<bool> pipeline::emit_poles", make_pos);
  if (make_pos == std::string::npos || check_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(make_pos, check_pos - make_pos);
  return !contains_text(body, "row_shifts") && !contains_text(body, "kRowSeparationM");
}

bool C485_backbone_lowering_intent_does_not_read_existing_spans() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<intent> pipeline::make(const pairs& ps) const");
  const std::size_t next_pos = cpp.find("EditResult<bool> pipeline::emit_poles", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "node_bundle_modes") && !contains_text(body, ".spans") &&
         !contains_text(body, "span_layout") && !contains_text(body, "seed") && !contains_text(body, "layout");
}

bool C504_backbone_span_resolution_does_not_read_geometry_or_layout() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "state" / "backbone.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<bool> CoreState::bind_backbone_span");
  const std::size_t next_pos = cpp.find("EditResult<bool> CoreState::bind_backbone_port", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "edge_bundle_span_bindings") && contains_text(body, "lane_index") &&
         !contains_text(body, "span_layout") && !contains_text(body, "seed") &&
         !contains_text(body, "find_curve_cache") && !contains_text(body, "world_position");
}

bool C505_backbone_save_graph_propagates_span_binding_failure() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  std::string body;
  if (!function_body(cpp, "EditResult<bool> pipeline::save_graph(const topo& made, const pairs& ps,", &body)) {
    return false;
  }
  return contains_text(body, "bind_backbone_span(edge_bundle_id, span.lane, span.id)") &&
         contains_text(body, "span_bound.error");
}

bool C512_backbone_draw_does_not_read_topology() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("draw pipeline::make(const layout& placed, const geom& shaped) const");
  const std::size_t next_pos = cpp.find("void pipeline::save(const rules& made)", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return !contains_text(body, "pairs") && !contains_text(body, "ps.") && !contains_text(body, "backbone") &&
         !contains_text(body, "node_bundle_modes") && !contains_text(body, "save_backbone") &&
         !contains_text(body, "bind_backbone");
}

bool C517_backbone_migration_gate_does_not_infer_from_outputs() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<bool> pipeline::prepare()");
  const std::size_t next_pos = cpp.find("EditResult<bool> pipeline::check() const", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "backbone_node_for_pole") &&
         contains_text(body, "saved backbone graph missing for existing pole") &&
         !contains_text(body, ".spans") && !contains_text(body, "span_layout") &&
         !contains_text(body, "find_curve_cache") && !contains_text(body, "find_bounds_cache") &&
         !contains_text(body, "save_backbone_node");
}

bool C520_backbone_duplicate_span_binding_preflight_before_emit() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t route_pos = cpp.find("EditResult<pipeline::route> pipeline::emit_route");
  const std::size_t check_call = cpp.find("return check(ps.value)", route_pos);
  const std::size_t emit_call = cpp.find("return emit(ps.value, placement.value)", route_pos);
  if (route_pos == std::string::npos || check_call == std::string::npos || emit_call == std::string::npos ||
      check_call > emit_call) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("EditResult<bool> pipeline::check(const pairs& ps) const");
  const std::size_t next_pos = cpp.find("EditResult<bool> pipeline::emit_bundles", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return contains_text(body, "edge_bundle_span_bindings") && contains_text(body, "span_bindings") &&
         contains_text(body, "lane_index") && !contains_text(body, "AddPort") && !contains_text(body, "AddSpan") &&
         !contains_text(body, "AddBundle");
}

bool C522_backbone_supported_scope_is_documented() {
  std::string generation;
  std::string state;
  if (!file_text(repo_root() / "docs" / "wire" / "generation.md", &generation) ||
      !file_text(repo_root() / "docs" / "wire" / "state_and_persistence.md", &state)) {
    return false;
  }
  return contains_text(generation, "## Pipeline") && contains_text(generation, "`GenerateFromBackboneSpec()`") &&
         contains_text(generation, "`unsupported`") && contains_text(state, "`SavedBackboneGraph`") &&
         contains_text(state, "`pairs make(graph)`") && contains_text(generation, "duplicate edge bundle/span binding") &&
         contains_text(generation, "`support_world`") && contains_text(generation, "`endpoint_world`") &&
         contains_text(generation, "v1") && contains_text(generation, "fallback");
}

bool C736_unsupported_hold_docs_do_not_restore_supported_backbone_updates() {
  std::string viewer{};
  std::string readiness{};
  if (!file_text(repo_root() / "docs" / "viewer" / "operations.md", &viewer) ||
      !file_text(repo_root() / "docs" / "status.md", &readiness)) {
    return false;
  }
  const std::vector<std::string> stale_viewer_phrases{
      "backbone span \xE3\x81\xAF\x20\x75\x6E\x73\x75\x70\x70\x6F\x72\x74\x65\x64",
      "active backbone \xE4\xBD\xBF\xE7\x94\xA8\xE6\x99\x82\xE3\x81\xAF\x20\x75\x6E\x73\x75\x70\x70\x6F\x72\x74\x65\x64",
      "\x64\x65\x63\x69\x73\x69\x6F\x6E\x20\xE5\xB7\xAE\xE5\x88\x86\xE3\x81\xAF\x20\x75\x6E\x73\x75\x70\x70\x6F\x72\x74\x65\x64\x20\xE3\x82\x92\xE8\xA1\xA8\xE7\xA4\xBA\xE3\x81\x99\xE3\x82\x8B",
  };
  for (const std::string& phrase : stale_viewer_phrases) {
    if (contains_text(viewer, phrase)) {
      return false;
    }
  }
  return !contains_text(readiness, "| `UpdateLayoutSettings` |") &&
         !contains_text(readiness, "| `SetSpanEndpointSocketOverride`") &&
         !contains_text(readiness, "| `SetSpanBranchDownOffsetOverride`") &&
         !contains_text(readiness, "| A. Regenerate scenario pending | `UpdateBundleTemplate`") &&
         contains_text(readiness, "count_rule` fixed/range") &&
         contains_text(readiness, "`kTopology` policy") &&
         contains_text(readiness, "\xE6\x97\xA2\xE3\x81\xAB\xE4\xBF\x9D\xE7\x95\x99\xE3\x81\x8B\xE3\x82\x89\xE5\xA4\x96\xE3\x81\x97\xE3\x81\x9F\xE3\x82\x82\xE3\x81\xAE") &&
         contains_text(readiness, "`UpdateLayoutSettings`");
}

bool C523_backbone_scope_gate_matches_entrypoint() {
  const std::filesystem::path entry = repo_root() / "domains" / "wire" / "src" / "generation" / "generate_from_backbone.cpp";
  const std::filesystem::path backbone = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string entry_text;
  std::string backbone_text;
  if (!file_text(entry, &entry_text) || !file_text(backbone, &backbone_text)) {
    return false;
  }
  const bool entry_uses_backbone = contains_text(entry_text, "generation::backbone::pipeline") &&
                              contains_text(entry_text, "pipeline.prepare()") &&
                              contains_text(entry_text, "pipeline.check()") &&
                              contains_text(entry_text, "pipeline.build(pipeline.build_input_from_spec())");
  const std::size_t route_pos = backbone_text.find("EditResult<pipeline::route> pipeline::emit_route");
  const std::size_t check_call = backbone_text.find("return check(ps.value)", route_pos);
  const std::size_t intent_call = backbone_text.find("return make(ps.value)", route_pos);
  const std::size_t emit_call = backbone_text.find("return emit(ps.value, placement.value)", route_pos);
  const bool preflight_before_emit = route_pos != std::string::npos && check_call != std::string::npos &&
                                     intent_call != std::string::npos && emit_call != std::string::npos &&
                                     check_call < intent_call && intent_call < emit_call;
  return entry_uses_backbone && preflight_before_emit;
}

bool C493_backbone_pass_through_does_not_change_pair_open() {
  return C420_backbone_node_mode_does_not_affect_pairs() && C479_backbone_row_separation_does_not_change_pairs();
}

bool C494_backbone_lowering_v1_draw_does_not_redecide() {
  return C484_backbone_lowering_draw_uses_layout_only();
}

bool C495_backbone_lowering_v1_does_not_read_existing_spans() {
  return C485_backbone_lowering_intent_does_not_read_existing_spans();
}

bool C501_backbone_gate3_contract_passes() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  std::string body;
  if (!function_body(cpp, "EditResult<bool> pipeline::save_graph(const topo& made, const pairs& ps,", &body)) {
    return false;
  }
  const std::size_t new_gate = body.find("if (edge.is_new)");
  const std::size_t save_call = body.find("state_.save_backbone_edge", new_gate);
  const std::size_t context_ref = body.find("ref_for_existing_edge", save_call);
  return new_gate != std::string::npos && save_call != std::string::npos && context_ref != std::string::npos &&
         save_call < context_ref;
}

bool C533_backbone_build_mutation_order_is_fixed() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t route_pos = cpp.find("EditResult<pipeline::route> pipeline::emit_route");
  const std::size_t derived_pos = cpp.find("EditResult<bool> pipeline::save_derived", route_pos);
  const std::size_t pairs_pos = cpp.find("return make(g_)", route_pos);
  const std::size_t check_pos = cpp.find("return check(ps.value)", route_pos);
  const std::size_t intent_pos = cpp.find("return make(ps.value)", route_pos);
  const std::size_t group_pos = cpp.find("return make(ps.value, intents.value)", route_pos);
  const std::size_t emit_pos = cpp.find("return emit(ps.value, placement.value)", route_pos);
  const std::size_t graph_pos = cpp.find("return save_graph(", route_pos);
  const std::size_t rules_pos = cpp.find("rules next = make(route.made, route.ps, route.placement)", derived_pos);
  const std::size_t layout_pos = cpp.find("return make(saved)", derived_pos);
  const std::size_t geom_pos = cpp.find("return make(placed.value)", derived_pos);
  const std::size_t draw_pos = cpp.find("return make(placed.value, shaped.value)", derived_pos);
  if (route_pos == std::string::npos || derived_pos == std::string::npos || pairs_pos == std::string::npos ||
      check_pos == std::string::npos ||
      intent_pos == std::string::npos || group_pos == std::string::npos || emit_pos == std::string::npos ||
      graph_pos == std::string::npos || rules_pos == std::string::npos || layout_pos == std::string::npos ||
      geom_pos == std::string::npos || draw_pos == std::string::npos) {
    return false;
  }
  return pairs_pos < check_pos && check_pos < intent_pos && intent_pos < group_pos &&
         group_pos < emit_pos && emit_pos < graph_pos && graph_pos < rules_pos && rules_pos < layout_pos &&
         layout_pos < geom_pos && geom_pos < draw_pos;
}

bool C535_backbone_duplicate_preflight_is_mutation_boundary() {
  return C466_backbone_duplicate_reject_keeps_state_unchanged() &&
         C520_backbone_duplicate_span_binding_preflight_before_emit();
}

bool C537_backbone_draw_source_has_no_decision_inputs() {
  const std::filesystem::path source = repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp";
  std::string cpp;
  if (!file_text(source, &cpp)) {
    return false;
  }
  const std::size_t fn_pos = cpp.find("draw pipeline::make(const layout& placed, const geom& shaped) const");
  const std::size_t next_pos = cpp.find("void pipeline::save(const rules& made)", fn_pos);
  if (fn_pos == std::string::npos || next_pos == std::string::npos) {
    return false;
  }
  const std::string body = cpp.substr(fn_pos, next_pos - fn_pos);
  return !contains_text(body, "SavedBackbone") && !contains_text(body, "pairs") && !contains_text(body, "edge_bundle") &&
         !contains_text(body, "support_group") && !contains_text(body, "branch_down_offset_m");
}

bool C538_backbone_viewer_deps_are_not_core_draw_gate() {
  const std::filesystem::path doc = repo_root() / "docs" / "wire" / "architecture.md";
  std::string text;
  if (!file_text(doc, &text)) {
    return false;
  }
  return contains_text(text, "viewer") && contains_text(text, "visual / render cache") &&
         contains_text(text, "topology") && contains_text(text, "pair") &&
         contains_text(text, "row") && contains_text(text, "lowering");
}

bool C540_backbone_unsupported_request_does_not_create_v1_outputs() {
  city::wire::CoreState state;
  city::wire::BackboneSpec req = line_req(state);
  req.bundles.clear();
  const std::size_t poles = state.view().poles().size();
  const std::size_t ports = state.view().ports().size();
  const std::size_t bundles = state.view().bundles().size();
  const std::size_t spans = state.view().spans().size();
  const std::size_t nodes = state.view().backbone().nodes.size();
  const std::size_t edges = state.view().backbone().edges.size();
  const std::size_t edge_bundles = state.view().backbone().edge_bundles.size();
  const auto out = state.GenerateFromBackboneSpec(req);
  return !out.ok && state.view().poles().size() == poles && state.view().ports().size() == ports &&
         state.view().bundles().size() == bundles && state.view().spans().size() == spans &&
         state.view().backbone().nodes.size() == nodes && state.view().backbone().edges.size() == edges &&
         state.view().backbone().edge_bundles.size() == edge_bundles;
}

bool C541_backbone_manual_existing_pole_without_graph_is_gate_rejected() {
  return C515_backbone_rejects_existing_pole_without_saved_graph() &&
         C517_backbone_migration_gate_does_not_infer_from_outputs();
}

bool C542_backbone_usable_mainline_architecture_audit_passes() {
  const std::filesystem::path doc = repo_root() / "docs" / "wire" / "state_and_persistence.md";
  std::string text;
  if (!file_text(doc, &text)) {
    return false;
  }
  const bool doc_ok = contains_text(text, "`SavedBackboneGraph`") &&
                      contains_text(text, "| topology | `SavedBackboneGraph`") &&
                      contains_text(text, "| connectivity | `pairs make(graph)`") &&
                      contains_text(text, "| placement | support group / row placement") &&
                      contains_text(text, "| draw | visual / render cache");
  return doc_ok && C498_backbone_saved_graph_remains_topology_authority() && C387_backbone_pairs_are_single_source() &&
         C506_backbone_support_group_is_placement_layer() && C535_backbone_duplicate_preflight_is_mutation_boundary() &&
         C537_backbone_draw_source_has_no_decision_inputs() && C523_backbone_scope_gate_matches_entrypoint();
}

bool C601_backbone_context_only_bundle_policy_does_not_filter_new_route() {
  city::wire::CoreState state;
  city::wire::BackboneSpec base = line_req(state);
  add_backbone_bundle(base, city::wire::BundleKind::kCommunication);
  const auto base_out = state.GenerateFromBackboneSpec(base);
  if (!base_out.ok || base_out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId source_span_id =
      span_for_bundle(state, base_out.value.generated_span_ids, city::wire::BundleKind::kCommunication);
  const auto* source_span = state.view().spans().find(source_span_id);
  if (source_span == nullptr) {
    return false;
  }
  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = source_span->id;
  pick.hit_pos_world = {6.0, 0.0, 4.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kCommunication)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok || resolved.value.resolved_node_id == city::wire::kInvalidObjectId) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.bundles.clear();
  add_backbone_bundle(branch, city::wire::BundleKind::kLowVoltage);
  add_backbone_bundle(branch, city::wire::BundleKind::kCommunication);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec midair{};
  midair.point_index = 0;
  midair.support_kind = resolved.value.support_kind;
  midair.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {midair};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_pole_ids.size() != 1 || branch_out.value.bundle_ids.size() != 1) {
    return false;
  }
  const auto* branch_bundle = state.view().bundles().find(branch_out.value.bundle_ids.front());
  if (branch_bundle == nullptr || branch_bundle->bundle_template_id != city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kCommunication)) {
    return false;
  }

  const city::wire::ObjectId e = branch_out.value.generated_pole_ids.front();
  const auto* pole = state.view().poles().find(e);
  if (pole == nullptr) {
    return false;
  }
  city::wire::BackboneSpec cont = line_req(state);
  cont.bundles.clear();
  add_backbone_bundle(cont, city::wire::BundleKind::kLowVoltage);
  add_backbone_bundle(cont, city::wire::BundleKind::kCommunication);
  cont.path.polyline = {pole->world_transform.position, {6.0, 16.0, 0.0}};
  cont.path.node_specs = {pole_spec(0, e)};
  const auto out = state.GenerateFromBackboneSpec(cont);
  if (!out.ok || out.value.bundle_ids.size() != 2) {
    return false;
  }
  std::unordered_set<city::wire::BundleTemplateId> generated{};
  for (city::wire::ObjectId bundle_id : out.value.bundle_ids) {
    const auto* bundle = state.view().bundles().find(bundle_id);
    if (bundle != nullptr) {
      generated.insert(bundle->bundle_template_id);
    }
  }
  return generated.contains(city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)) &&
         generated.contains(city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kCommunication));
}

bool C602_backbone_context_only_pole_band_does_not_filter_new_route() {
  city::wire::CoreState state;
  const auto base = state.GenerateFromBackboneSpec(line_req(state));
  if (!base.ok || base.value.generated_pole_ids.size() != 2) {
    return false;
  }
  const city::wire::ObjectId a = base.value.generated_pole_ids[0];
  const city::wire::ObjectId b = base.value.generated_pole_ids[1];
  city::wire::PoleTypeId comm_type_id = city::wire::kInvalidPoleTypeId;
  for (const auto& item : state.view().pole_types()) {
    if (item.second.name == "CommunicationPole") {
      comm_type_id = item.first;
      break;
    }
  }
  if (comm_type_id == city::wire::kInvalidPoleTypeId) {
    return false;
  }
  auto type_it = state.view().pole_types().find(comm_type_id);
  if (type_it == state.view().pole_types().end()) {
    return false;
  }
  city::wire::PoleTypeDefinition comm_type = type_it->second;
  comm_type.port_bands.erase(std::remove_if(comm_type.port_bands.begin(), comm_type.port_bands.end(),
                                            [](const city::wire::PortPlacementBand& band) {
                                              return band.category == city::wire::ConnectionCategory::kLowVoltage &&
                                                     band.layer == 1;
                                            }),
                             comm_type.port_bands.end());
  if (!state.UpdatePoleTypeDefinition(comm_type).ok) {
    return false;
  }
  const auto rejected = state.ApplyPoleType(b, comm_type_id);
  const auto* unchanged_b = state.view().poles().find(b);
  if (rejected.ok || unchanged_b == nullptr || unchanged_b->pole_type_id == comm_type_id) {
    return false;
  }
  const auto* pole_a = state.view().poles().find(a);
  if (pole_a == nullptr) {
    return false;
  }
  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {pole_a->world_transform.position, {0.0, 8.0, 0.0}};
  branch.path.node_specs = {pole_spec(0, a)};
  const auto out = state.GenerateFromBackboneSpec(branch);
  return out.ok && out.value.generated_span_ids.size() ==
                       static_cast<std::size_t>(bundle_count(state, city::wire::BundleKind::kLowVoltage));
}

bool C603_backbone_context_node_does_not_affect_generated_endpoint_yaw() {
  city::wire::CoreState state;
  const auto base = state.GenerateFromBackboneSpec(line_req(state));
  if (!base.ok || base.value.generated_pole_ids.size() != 2) {
    return false;
  }
  const city::wire::ObjectId a = base.value.generated_pole_ids[0];
  const auto* pole_a = state.view().poles().find(a);
  if (pole_a == nullptr) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {pole_a->world_transform.position, {0.0, 8.0, 0.0}};
  branch.path.node_specs = {pole_spec(0, a)};
  const auto out = state.GenerateFromBackboneSpec(branch);
  if (!out.ok || out.value.generated_pole_ids.size() != 1) {
    return false;
  }
  const auto* endpoint = state.view().poles().find(out.value.generated_pole_ids.front());
  return endpoint != nullptr && almost_equal(endpoint->world_transform.rotation_euler_deg.z, 90.0, 1e-6);
}

bool C608_backbone_saved_backbone_result_does_not_duplicate_saved_pole_nodes() {
  city::wire::CoreState state;
  city::wire::BackboneSpec req = line_req(state);
  const auto out = state.GenerateFromBackboneSpec(req);
  if (!out.ok || state.view().backbone().nodes.empty()) {
    return false;
  }
  const city::wire::BackboneResult result = state.SavedBackboneResult();
  if (result.nodes.size() != state.view().backbone().nodes.size()) {
    return false;
  }
  std::unordered_set<city::wire::ObjectId> node_ids{};
  for (const city::wire::SupportNode& node : result.nodes) {
    if (node.node_id == city::wire::kInvalidObjectId || !node_ids.insert(node.node_id).second) {
      return false;
    }
    const auto* saved = state.view().backbone_node(node.node_id);
    if (saved == nullptr || saved->pole_id != node.pole_id || saved->support_kind != node.support_kind) {
      return false;
    }
  }
  return true;
}

bool C567_backbone_segment_pick_midair_uses_source_span_height() {
  city::wire::CoreState state;
  city::wire::BackboneSpec base = line_req(state);
  const auto base_out = state.GenerateFromBackboneSpec(base);
  if (!base_out.ok || base_out.value.generated_span_ids.empty()) {
    return false;
  }
  const auto* source_span = state.view().spans().find(base_out.value.generated_span_ids.front());
  if (source_span == nullptr) {
    return false;
  }
  const auto* source_a = state.view().ports().find(source_span->port_a_id);
  const auto* source_b = state.view().ports().find(source_span->port_b_id);
  if (source_a == nullptr || source_b == nullptr) {
    return false;
  }
  const double expected_z = 0.5 * (source_a->world_position.z + source_b->world_position.z);

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = source_span->id;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = false;
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok || resolved.value.resolved_node_id == city::wire::kInvalidObjectId ||
      !almost_equal(resolved.value.position.z, expected_z, 1e-9)) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto out = state.GenerateFromBackboneSpec(branch);
  if (!out.ok || out.value.generated_span_ids.size() != static_cast<std::size_t>(req_bundle_count(state, branch))) {
    return false;
  }
  for (city::wire::ObjectId span_id : out.value.generated_span_ids) {
    const auto* span = state.view().spans().find(span_id);
    if (span == nullptr) {
      return false;
    }
    const auto* a = state.view().ports().find(span->port_a_id);
    const auto* b = state.view().ports().find(span->port_b_id);
    if (a == nullptr || b == nullptr) {
      return false;
    }
    if ((a->owner_pole_id == city::wire::kInvalidObjectId && almost_equal(a->world_position.z, expected_z, 1e-9)) ||
        (b->owner_pole_id == city::wire::kInvalidObjectId && almost_equal(b->world_position.z, expected_z, 1e-9))) {
      return true;
    }
  }
  return false;
}

bool C568_backbone_source_edge_midair_branch_uses_source_curve_projection() {
  city::wire::CoreState state;
  city::wire::BackboneSpec base = line_req(state);
  const auto base_out = state.GenerateFromBackboneSpec(base);
  if (!base_out.ok || base_out.value.generated_span_ids.empty() || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::SavedBackboneEdge& source_edge = state.view().backbone().edges.front();
  const std::optional<city::wire::Vec3d> expected = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  if (!expected.has_value() || expected->z <= 0.0) {
    return false;
  }

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok || resolved.value.resolved_node_id == city::wire::kInvalidObjectId ||
      !almost_equal(resolved.value.position.z, 0.0, 1e-9) ||
      almost_equal(resolved.value.position, *expected, 1e-9)) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto out = state.GenerateFromBackboneSpec(branch);
  if (!out.ok || out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::SavedBackboneGraph& graph = state.view().backbone();
  if (graph.edges.size() != 2) {
    return false;
  }
  const auto saved_midair = std::find_if(graph.nodes.begin(), graph.nodes.end(),
                                         [](const city::wire::SavedBackboneNode& saved) {
                                           return saved.pole_id == city::wire::kInvalidObjectId &&
                                                  saved.has_source_edge;
                                         });
  if (saved_midair == graph.nodes.end() || !almost_equal(saved_midair->position.z, 0.0, 1e-9)) {
    return false;
  }

  for (city::wire::ObjectId span_id : out.value.generated_span_ids) {
    const auto* span = state.view().spans().find(span_id);
    const city::wire::SpanLayoutView layout = state.span_layout(span_id);
    if (span == nullptr || !layout.has_layout()) {
      return false;
    }
    const auto* a = state.view().ports().find(span->port_a_id);
    const auto* b = state.view().ports().find(span->port_b_id);
    if (a == nullptr || b == nullptr) {
      return false;
    }
    const bool start_ownerless = a->owner_pole_id == city::wire::kInvalidObjectId;
    const bool end_ownerless = b->owner_pole_id == city::wire::kInvalidObjectId;
    const city::wire::LayoutEndpoint& endpoint = start_ownerless ? layout.entry->start : layout.entry->end;
    const city::wire::Port* ownerless_port = start_ownerless ? a : b;
    if ((start_ownerless || end_ownerless) && !endpoint.default_lower_required && !endpoint.lower_required &&
        almost_equal(ownerless_port->world_position.z, 0.0, 1e-9) &&
        almost_equal(endpoint.endpoint_world, *expected, 1e-9)) {
      return true;
    }
  }
  return false;
}

bool C718_viewer_hit_world_height_is_not_source_edge_branch_authority() {
  city::wire::CoreState state;
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.empty() || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::SavedBackboneEdge& source_edge = state.view().backbone().edges.front();
  const auto expected = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  if (!expected.has_value()) {
    return false;
  }

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 123.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok || almost_equal(resolved.value.position.z, pick.hit_pos_world.z, 1e-9) ||
      !almost_equal(resolved.value.position.z, 0.0, 1e-9) ||
      almost_equal(resolved.value.position, *expected, 1e-9)) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto out = state.GenerateFromBackboneSpec(branch);
  if (!out.ok || out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::SavedBackboneGraph& graph = state.view().backbone();
  const bool saved_source = std::any_of(graph.nodes.begin(), graph.nodes.end(), [](const city::wire::SavedBackboneNode& saved) {
    return saved.pole_id == city::wire::kInvalidObjectId && saved.has_source_edge &&
           almost_equal(saved.position.z, 0.0, 1e-9);
  });
  if (!saved_source) {
    return false;
  }
  for (city::wire::ObjectId span_id : out.value.generated_span_ids) {
    const auto layout = state.span_layout(span_id);
    if (!layout.has_layout()) {
      return false;
    }
    if (almost_equal(layout.entry->start.endpoint_world, *expected, 1e-9) ||
        almost_equal(layout.entry->end.endpoint_world, *expected, 1e-9)) {
      return true;
    }
  }
  return false;
}

bool C719_source_edge_branch_endpoint_follows_current_curve_projection() {
  city::wire::CoreState state;
  city::wire::GeometrySettings initial_geometry = state.view().geometry_settings();
  initial_geometry.sag_enabled = false;
  if (!state.UpdateGeometrySettings(initial_geometry).ok) {
    return false;
  }
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() != 1 || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::ObjectId source_span_id = base_out.value.generated_span_ids.front();
  const city::wire::SavedBackboneEdge& source_edge = state.view().backbone().edges.front();
  const city::wire::ObjectId source_edge_id = source_edge.edge_id;
  const city::wire::ObjectId source_node_a = source_edge.node_a;
  const city::wire::ObjectId source_node_b = source_edge.node_b;
  const auto initial_projection = state.view().source_edge_projection_world(
      source_edge_id, source_node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  if (!initial_projection.has_value()) {
    return false;
  }

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_node_a;
  pick.segment_node_b_id = source_node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok || resolved.value.resolved_node_id == city::wire::kInvalidObjectId) {
    return false;
  }

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId branch_span_id = branch_out.value.generated_span_ids.front();

  city::wire::GeometrySettings geometry = state.view().geometry_settings();
  geometry.sag_enabled = true;
  geometry.sag_factor = std::max(geometry.sag_factor, 0.08);
  const auto updated = state.UpdateGeometrySettings(geometry);
  if (!updated.ok) {
    return false;
  }
  const city::wire::CurveCacheEntry* source_curve = state.find_curve_cache(source_span_id);
  const auto current_projection = state.view().source_edge_projection_world(
      source_edge_id, source_node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  const city::wire::SpanLayoutView branch_layout = state.span_layout(branch_span_id);
  const city::wire::Span* branch_span = state.view().spans().find(branch_span_id);
  if (source_curve == nullptr || !current_projection.has_value() || !branch_layout.has_layout() ||
      branch_span == nullptr) {
    return false;
  }
  const city::wire::Port* start_port = state.view().ports().find(branch_layout.entry->start.port_id);
  const bool start_ownerless = start_port != nullptr && start_port->owner_pole_id == city::wire::kInvalidObjectId;
  const city::wire::LayoutEndpoint& endpoint = start_ownerless ? branch_layout.entry->start : branch_layout.entry->end;
  const bool projection_changed = !almost_equal(*initial_projection, *current_projection, 1e-4);
  const bool has_ref = endpoint.source_projection.valid();
  const bool endpoint_matches = almost_equal(endpoint.endpoint_world, *current_projection, 1e-9);
  return projection_changed && has_ref && endpoint_matches;
}

bool C721_source_edge_identity_survives_projection_update() {
  city::wire::CoreState state;
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() != 1 || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::SavedBackboneEdge source_edge = state.view().backbone().edges.front();
  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok) {
    return false;
  }
  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId branch_span_id = branch_out.value.generated_span_ids.front();
  const city::wire::SpanLayoutView before_layout = state.span_layout(branch_span_id);
  if (!before_layout.has_layout()) {
    return false;
  }
  const city::wire::LayoutEndpoint& before_endpoint =
      before_layout.entry->start.source_projection.valid() ? before_layout.entry->start : before_layout.entry->end;
  const city::wire::SourceEdgeProjectionRef before_ref = before_endpoint.source_projection;
  if (!before_ref.valid()) {
    return false;
  }
  const auto saved_node_before = std::find_if(state.view().backbone().nodes.begin(), state.view().backbone().nodes.end(),
                                             [&](const city::wire::SavedBackboneNode& saved) {
                                               return saved.pole_id == city::wire::kInvalidObjectId &&
                                                      saved.has_source_edge && saved.source_edge_node_a == source_edge.node_a &&
                                                      saved.source_edge_node_b == source_edge.node_b;
                                             });
  if (saved_node_before == state.view().backbone().nodes.end()) {
    return false;
  }
  const city::wire::ObjectId source_node_id = saved_node_before->node_id;

  city::wire::GeometrySettings geometry = state.view().geometry_settings();
  geometry.sag_enabled = true;
  geometry.sag_factor = std::max(geometry.sag_factor, 0.08);
  if (!state.UpdateGeometrySettings(geometry).ok) {
    return false;
  }
  const city::wire::SpanLayoutView after_layout = state.span_layout(branch_span_id);
  if (!after_layout.has_layout()) {
    return false;
  }
  const city::wire::LayoutEndpoint& after_endpoint =
      after_layout.entry->start.source_projection.valid() ? after_layout.entry->start : after_layout.entry->end;
  const city::wire::SourceEdgeProjectionRef after_ref = after_endpoint.source_projection;
  const auto* saved_node_after = state.view().backbone_node(source_node_id);
  return saved_node_after != nullptr && saved_node_after->has_source_edge &&
         saved_node_after->source_edge_node_a == source_edge.node_a &&
         saved_node_after->source_edge_node_b == source_edge.node_b &&
         almost_equal(saved_node_after->source_edge_t, 0.5, 1e-12) &&
         after_ref.source_edge_id == before_ref.source_edge_id && after_ref.from_node_id == before_ref.from_node_id &&
         after_ref.bundle_template_id == before_ref.bundle_template_id && after_ref.lane_index == before_ref.lane_index &&
         almost_equal(after_ref.t, before_ref.t, 1e-12);
}

bool C722_unresolved_source_edge_reference_fails_before_mutation() {
  city::wire::CoreState state;
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || state.view().backbone().nodes.size() < 2) {
    return false;
  }
  const std::size_t pole_count = state.view().poles().size();
  const std::size_t port_count = state.view().ports().size();
  const std::size_t span_count = state.view().spans().size();
  const std::size_t bundle_count_before = state.view().bundles().size();
  const std::size_t saved_node_count = state.view().backbone().nodes.size();
  const std::size_t saved_edge_count = state.view().backbone().edges.size();

  city::wire::SupportNode pending{};
  pending.node_id = state.next_id();
  pending.support_kind = city::wire::SupportKind::kMidair;
  pending.position = {4.0, 0.0, 5.0};
  pending.has_source_edge = true;
  pending.source_edge_node_a_id = state.view().backbone().nodes.front().node_id;
  pending.source_edge_node_b_id = city::wire::kInvalidObjectId;
  pending.source_edge_t = 0.5;
  city::wire::CoreStateTestHook::pending_support_nodes(state).push_back(pending);

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {pending.position, {4.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = pending.support_kind;
  node.node_id = pending.node_id;
  branch.path.node_specs = {node};
  const auto out = state.GenerateFromBackboneSpec(branch);
  return !out.ok && contains_text(out.error, "unsupported") && state.view().poles().size() == pole_count &&
         state.view().ports().size() == port_count && state.view().spans().size() == span_count &&
         state.view().bundles().size() == bundle_count_before && state.view().backbone().nodes.size() == saved_node_count &&
         state.view().backbone().edges.size() == saved_edge_count;
}

bool C723_source_edge_branch_does_not_change_source_sag() {
  city::wire::CoreState state;
  city::wire::GeometrySettings geometry = state.view().geometry_settings();
  geometry.sag_enabled = true;
  geometry.sag_factor = std::max(geometry.sag_factor, 0.08);
  if (!state.UpdateGeometrySettings(geometry).ok) {
    return false;
  }
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() != 1 || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::ObjectId source_span_id = base_out.value.generated_span_ids.front();
  const city::wire::CurveCacheEntry* before_curve = state.find_curve_cache(source_span_id);
  if (before_curve == nullptr || before_curve->detail.sample_points.empty()) {
    return false;
  }
  const std::vector<city::wire::Vec3d> before_samples = before_curve->detail.sample_points;
  const double before_sag = before_curve->detail.sag_amplitude_m;
  const city::wire::SavedBackboneEdge source_edge = state.view().backbone().edges.front();

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok) {
    return false;
  }
  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  const city::wire::CurveCacheEntry* after_curve = state.find_curve_cache(source_span_id);
  if (!branch_out.ok || after_curve == nullptr || after_curve->detail.sample_points.size() != before_samples.size() ||
      !almost_equal(after_curve->detail.sag_amplitude_m, before_sag, 1e-12)) {
    return false;
  }
  for (std::size_t i = 0; i < before_samples.size(); ++i) {
    if (!almost_equal(after_curve->detail.sample_points[i], before_samples[i], 1e-12)) {
      return false;
    }
  }
  return true;
}

bool C724_source_template_sag_change_updates_branch_projection() {
  city::wire::CoreState state;
  city::wire::GeometrySettings geometry = state.view().geometry_settings();
  geometry.sag_enabled = true;
  geometry.sag_factor = std::max(geometry.sag_factor, 0.04);
  if (!state.UpdateGeometrySettings(geometry).ok) {
    return false;
  }
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() != 1 || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::ObjectId source_span_id = base_out.value.generated_span_ids.front();
  const city::wire::Span* source_span = state.view().spans().find(source_span_id);
  const city::wire::Bundle* source_bundle = source_span == nullptr ? nullptr : state.view().bundles().find(source_span->bundle_id);
  const auto bundle_template_it = source_bundle == nullptr ? state.view().bundle_templates().end()
                                                           : state.view().bundle_templates().find(source_bundle->bundle_template_id);
  const auto cable_template_it = bundle_template_it == state.view().bundle_templates().end()
                                     ? state.view().cable_templates().end()
                                     : state.view().cable_templates().find(bundle_template_it->second.cable_template_id);
  if (source_span == nullptr || source_bundle == nullptr || bundle_template_it == state.view().bundle_templates().end() ||
      cable_template_it == state.view().cable_templates().end()) {
    return false;
  }
  city::wire::CableTemplate edited_cable_template = cable_template_it->second;
  const city::wire::SavedBackboneEdge source_edge = state.view().backbone().edges.front();
  const auto before_projection = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  if (!before_projection.has_value()) {
    return false;
  }

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {6.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok) {
    return false;
  }
  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId branch_span_id = branch_out.value.generated_span_ids.front();

  edited_cable_template.sag_factor += 0.08;
  const auto updated = state.UpdateCableTemplate(edited_cable_template);
  const auto after_projection = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, 0.5);
  const city::wire::SpanLayoutView branch_layout = state.span_layout(branch_span_id);
  if (!updated.ok || !after_projection.has_value() || !branch_layout.has_layout() ||
      almost_equal(*before_projection, *after_projection, 1e-4)) {
    return false;
  }
  const city::wire::LayoutEndpoint& endpoint =
      branch_layout.entry->start.source_projection.valid() ? branch_layout.entry->start : branch_layout.entry->end;
  return endpoint.source_projection.valid() && almost_equal(endpoint.endpoint_world, *after_projection, 1e-6);
}

bool C725_source_layout_settings_update_keeps_branch_projection_current() {
  city::wire::CoreState state;
  const auto base_out = state.GenerateFromBackboneSpec(poly3_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() < 2 || state.view().backbone().edges.size() < 2) {
    return false;
  }
  const city::wire::SavedBackboneEdge source_edge = state.view().backbone().edges.front();
  constexpr double kSourceT = 11.0 / 12.0;
  const auto before_projection = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, kSourceT);
  if (!before_projection.has_value()) {
    return false;
  }

  city::wire::PickResult pick{};
  pick.hit_kind = city::wire::PickHitKind::kSegment;
  pick.hit_id = city::wire::kInvalidObjectId;
  pick.hit_pos_world = {11.0, 0.0, 0.0};
  pick.has_segment_endpoints = true;
  pick.segment_node_a_id = source_edge.node_a;
  pick.segment_node_b_id = source_edge.node_b;
  pick.segment_endpoint_a_world = {0.0, 0.0, 0.0};
  pick.segment_endpoint_b_world = {12.0, 0.0, 0.0};
  city::wire::ResolveBranchPickOptions resolve{};
  resolve.selected_bundle_template_ids = {city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage)};
  const auto resolved = state.ResolveBranchPick(pick, resolve);
  if (!resolved.ok) {
    return false;
  }
  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {resolved.value.position, {11.0, -8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = resolved.value.support_kind;
  node.node_id = resolved.value.resolved_node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId branch_span_id = branch_out.value.generated_span_ids.front();

  city::wire::LayoutSettings edited = state.view().layout_settings();
  edited.min_side_scale = 0.5;
  edited.max_side_scale = 0.5;
  const auto updated = state.UpdateLayoutSettings(edited);
  const auto after_projection = state.view().source_edge_projection_world(
      source_edge.edge_id, source_edge.node_a, city::wire::DefaultBundleTemplateId(city::wire::BundleKind::kLowVoltage), 0, kSourceT);
  const city::wire::SpanLayoutView branch_layout = state.span_layout(branch_span_id);
  if (!updated.ok || !updated.value || !after_projection.has_value() || !branch_layout.has_layout()) {
    return false;
  }
  const city::wire::LayoutEndpoint& endpoint =
      branch_layout.entry->start.source_projection.valid() ? branch_layout.entry->start : branch_layout.entry->end;
  const bool endpoint_matches = almost_equal(endpoint.endpoint_world, *after_projection, 1e-6);
  return endpoint.source_projection.valid() && endpoint_matches &&
         almost_equal(endpoint.source_projection.t, kSourceT, 1e-6);
}

bool C726_source_edge_branch_projection_does_not_require_prior_curve_cache() {
  city::wire::CoreState state;
  city::wire::GeometrySettings geometry = state.view().geometry_settings();
  geometry.sag_enabled = false;
  if (!state.UpdateGeometrySettings(geometry).ok) {
    return false;
  }
  const auto base_out = state.GenerateFromBackboneSpec(line_req(state));
  if (!base_out.ok || base_out.value.generated_span_ids.size() != 1 || state.view().backbone().edges.size() != 1) {
    return false;
  }
  const city::wire::ObjectId source_span_id = base_out.value.generated_span_ids.front();
  const city::wire::SpanLayoutView source_layout = state.span_layout(source_span_id);
  if (!source_layout.has_layout()) {
    return false;
  }
  const city::wire::SavedBackboneEdge source_edge = state.view().backbone().edges.front();
  constexpr double kSourceT = 0.5;
  const city::wire::Vec3d expected{
      source_layout.entry->start.endpoint_world.x +
          (source_layout.entry->end.endpoint_world.x - source_layout.entry->start.endpoint_world.x) * kSourceT,
      source_layout.entry->start.endpoint_world.y +
          (source_layout.entry->end.endpoint_world.y - source_layout.entry->start.endpoint_world.y) * kSourceT,
      source_layout.entry->start.endpoint_world.z +
          (source_layout.entry->end.endpoint_world.z - source_layout.entry->start.endpoint_world.z) * kSourceT,
  };

  city::wire::CacheState& cache = city::wire::CoreStateTestHook::cache_state(state);
  cache.curve_cache.by_span.erase(source_span_id);
  if (state.find_curve_cache(source_span_id) != nullptr) {
    return false;
  }

  city::wire::SupportNode pending{};
  pending.node_id = state.next_id();
  pending.support_kind = city::wire::SupportKind::kMidair;
  pending.position = {6.0, 0.0, 0.0};
  pending.has_source_edge = true;
  pending.source_edge_node_a_id = source_edge.node_a;
  pending.source_edge_node_b_id = source_edge.node_b;
  pending.source_edge_t = kSourceT;
  city::wire::CoreStateTestHook::pending_support_nodes(state).push_back(pending);

  city::wire::BackboneSpec branch = line_req(state);
  branch.path.polyline = {pending.position, {6.0, 8.0, 0.0}};
  city::wire::BackboneInputSpec::NodeSpec node{};
  node.point_index = 0;
  node.support_kind = pending.support_kind;
  node.node_id = pending.node_id;
  branch.path.node_specs = {node};
  const auto branch_out = state.GenerateFromBackboneSpec(branch);
  if (!branch_out.ok || branch_out.value.generated_span_ids.empty()) {
    return false;
  }

  const city::wire::SpanLayoutView branch_layout = state.span_layout(branch_out.value.generated_span_ids.front());
  if (!branch_layout.has_layout()) {
    return false;
  }
  const city::wire::LayoutEndpoint& endpoint =
      branch_layout.entry->start.source_projection.valid() ? branch_layout.entry->start : branch_layout.entry->end;
  return endpoint.source_projection.valid() && almost_equal(endpoint.endpoint_world, expected, 1e-9);
}

bool C720_source_edge_pipeline_front_half_does_not_read_curve_projection() {
  std::string text;
  if (!file_text(repo_root() / "domains" / "wire" / "src" / "generation" / "backbone" / "pipeline.cpp", &text)) {
    return false;
  }
  std::string check_body;
  std::string emit_ports_body;
  if (!function_body(text, "EditResult<bool> pipeline::check(const pairs& ps) const", &check_body) ||
      !function_body(text, "EditResult<bool> pipeline::emit_ports(topo* made, const pairs& ps,",
                     &emit_ports_body)) {
    return false;
  }
  const std::vector<std::string> banned = {"source_edge_projection_world", "find_curve_cache", "CurveCacheEntry",
                                           "EvaluatePosition"};
  for (const std::string& token : banned) {
    if (contains_text(check_body, token) || contains_text(emit_ports_body, token)) {
      return false;
    }
  }
  return contains_text(check_body, "source_span_binding_for") &&
         contains_text(emit_ports_body, "source_span_binding_for");
}

bool C612_backbone_direct_derive_does_not_call_recalc_paths() {
  std::string text;
  if (!file_text(repo_root() / "domains/wire/src/generation/backbone/derive.cpp", &text)) {
    return false;
  }
  const std::vector<std::string> banned = {"Commit(", "ProcessDirtyQueues", "rebuild_span_geometry",
                                           "rebuild_span_visual", "cache_span_support_layout",
                                           "support_layout_contract", "support_layout_projection",
                                           "materialization", "generate_span_curve"};
  for (const std::string& word : banned) {
    if (contains_text(text, word)) {
      return false;
    }
  }
  return contains_text(text, "DeriveGeneratedSpanOutputs") && contains_text(text, "cache_span_layout") &&
         contains_text(text, "cache_span_curve") && contains_text(text, "cache_span_bounds") &&
         contains_text(text, "cache_span_visual") && contains_text(text, "cache_span_render");
}

bool C617_backbone_reshape_does_not_rewrite_layout() {
  city::wire::CoreState state;
  const auto out = state.GenerateFromBackboneSpec(line_req(state));
  if (!out.ok || out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId span_id = out.value.generated_span_ids.front();
  const city::wire::SpanLayoutView before = state.span_layout(span_id);
  if (!before.has_layout()) {
    return false;
  }
  const city::wire::SpanLayoutEntry before_layout = *before.entry;
  city::wire::GeometrySettings settings = state.view().geometry_settings();
  settings.sag_enabled = !settings.sag_enabled;
  settings.sag_factor += 0.01;
  const auto updated = state.UpdateGeometrySettings(settings);
  const city::wire::SpanLayoutView after = state.span_layout(span_id);
  return updated.ok && after.has_layout() &&
         almost_equal(before_layout.start.endpoint_world.x, after.entry->start.endpoint_world.x, 1e-9) &&
         almost_equal(before_layout.start.endpoint_world.y, after.entry->start.endpoint_world.y, 1e-9) &&
         almost_equal(before_layout.start.endpoint_world.z, after.entry->start.endpoint_world.z, 1e-9) &&
         almost_equal(before_layout.end.endpoint_world.x, after.entry->end.endpoint_world.x, 1e-9) &&
         almost_equal(before_layout.end.endpoint_world.y, after.entry->end.endpoint_world.y, 1e-9) &&
         almost_equal(before_layout.end.endpoint_world.z, after.entry->end.endpoint_world.z, 1e-9) &&
         before_layout.source_version == after.entry->source_version;
}

bool C618_backbone_redraw_does_not_rewrite_layout_or_geom() {
  city::wire::CoreState state;
  const auto out = state.GenerateFromBackboneSpec(line_req(state));
  if (!out.ok || out.value.generated_span_ids.empty()) {
    return false;
  }
  const city::wire::ObjectId span_id = out.value.generated_span_ids.front();
  const city::wire::SpanLayoutView before_layout_view = state.span_layout(span_id);
  const city::wire::CurveCacheEntry* before_curve = state.find_curve_cache(span_id);
  const city::wire::BoundsCacheEntry* before_bounds = state.find_bounds_cache(span_id);
  if (!before_layout_view.has_layout() || before_curve == nullptr || before_bounds == nullptr) {
    return false;
  }
  const city::wire::SpanLayoutEntry before_layout = *before_layout_view.entry;
  const std::vector<city::wire::Vec3d> before_samples = before_curve->detail.sample_points;
  const city::wire::AABBd before_whole = before_bounds->whole;
  city::wire::VisualSettings settings = state.view().visual_settings();
  settings.insulator_radius_m += 0.01;
  const auto updated = state.UpdateVisualSettings(settings);
  const city::wire::SpanLayoutView after_layout = state.span_layout(span_id);
  const city::wire::CurveCacheEntry* after_curve = state.find_curve_cache(span_id);
  const city::wire::BoundsCacheEntry* after_bounds = state.find_bounds_cache(span_id);
  if (!updated.ok || !after_layout.has_layout() || after_curve == nullptr || after_bounds == nullptr ||
      before_layout.source_version != after_layout.entry->source_version ||
      before_samples.size() != after_curve->detail.sample_points.size()) {
    return false;
  }
  for (std::size_t i = 0; i < before_samples.size(); ++i) {
    if (!almost_equal(before_samples[i].x, after_curve->detail.sample_points[i].x, 1e-9) ||
        !almost_equal(before_samples[i].y, after_curve->detail.sample_points[i].y, 1e-9) ||
        !almost_equal(before_samples[i].z, after_curve->detail.sample_points[i].z, 1e-9)) {
      return false;
    }
  }
  return almost_equal(before_whole.min.x, after_bounds->whole.min.x, 1e-9) &&
         almost_equal(before_whole.min.y, after_bounds->whole.min.y, 1e-9) &&
         almost_equal(before_whole.min.z, after_bounds->whole.min.z, 1e-9) &&
         almost_equal(before_whole.max.x, after_bounds->whole.max.x, 1e-9) &&
         almost_equal(before_whole.max.y, after_bounds->whole.max.y, 1e-9) &&
         almost_equal(before_whole.max.z, after_bounds->whole.max.z, 1e-9);
}

bool C620_backbone_update_boundary_has_no_operation_specific_kinds() {
  std::string h;
  std::string cpp;
  if (!file_text(repo_root() / "domains/wire/include/city/wire/core_runtime_types.hpp", &h) ||
      !file_text(repo_root() / "domains/wire/src/generation/backbone/derive.cpp", &cpp)) {
    return false;
  }
  const std::vector<std::string> required = {"kRegenerate", "kReposition", "kReshape", "kRedraw"};
  for (const std::string& word : required) {
    if (!contains_text(h, word)) {
      return false;
    }
  }
  const std::vector<std::string> banned = {"PoleTilt", "PoleYaw", "PortHeight", "SagUpdate", "VisualStyleUpdate",
                                           "support_layout_contract", "support_layout_projection", "materialization",
                                           "ProcessDirtyQueues", "Commit("};
  for (const std::string& word : banned) {
    if (contains_text(h, word) || contains_text(cpp, word)) {
      return false;
    }
  }
  return true;
}

bool C674_backbone_port_band_selection_has_one_owner() {
  const auto occurrences = [](const std::string& text, const std::string& needle) {
    std::size_t count = 0;
    for (std::size_t pos = text.find(needle); pos != std::string::npos;
         pos = text.find(needle, pos + needle.size())) {
      ++count;
    }
    return count;
  };
  std::string state{};
  std::string endpoint{};
  std::string shared{};
  std::string emit{};
  if (!file_text(repo_root() / "domains/wire/src/state/state.cpp", &state) ||
      !file_text(repo_root() / "domains/wire/src/state/endpoint_refresh_service.cpp", &endpoint) ||
      !file_text(repo_root() / "domains/wire/src/state/port_placement.cpp", &shared) ||
      !file_text(repo_root() / "domains/wire/src/generation/backbone/emit_shared.cpp", &emit)) {
    return false;
  }
  const std::string priority_decision = "band.priority >";
  const std::size_t decision_count =
      occurrences(state, priority_decision) + occurrences(endpoint, priority_decision) +
      occurrences(shared, priority_decision) +
      occurrences(emit, priority_decision);
  return decision_count <= 2 && contains_text(shared, "placement_band_id");
}

bool C675_backbone_layout_yaw_does_not_read_debug_records() {
  std::string state{};
  std::string body{};
  if (!file_text(repo_root() / "domains/wire/src/state/state.cpp", &state) ||
      !function_body(state, "double CoreState::effective_port_layout_yaw_deg", &body)) {
    return false;
  }
  return !contains_text(state, "pole_orientation_debug_records") &&
         contains_text(body, "backbone_port_binding_for_port") &&
         contains_text(body, "layout_yaw_deg");
}

bool C677_backbone_corner_scale_has_one_definition() {
  std::size_t scale_definitions = 0;
  std::size_t side_definitions = 0;
  const std::filesystem::path root = repo_root() / "domains/wire/src";
  for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".cpp") {
      continue;
    }
    std::string source{};
    if (!file_text(entry.path(), &source)) {
      return false;
    }
    for (std::size_t pos = source.find("double apply_corner_side_scale(");
         pos != std::string::npos;
         pos = source.find("double apply_corner_side_scale(", pos + 1)) {
      ++scale_definitions;
    }
    for (std::size_t pos = source.find("SlotSide inner_side_for_turn(");
         pos != std::string::npos;
         pos = source.find("SlotSide inner_side_for_turn(", pos + 1)) {
      ++side_definitions;
    }
  }
  return scale_definitions == 1 && side_definitions == 1;
}

bool C784_backbone_fixture_plan_is_operation_scoped_for_reposition_and_materialization() {
  std::string derive_source{};
  std::string model_source{};
  std::string execute_body{};
  std::string materialize_body{};
  std::string row_fixture_body{};
  if (!file_text(repo_root() / "domains/wire/src/generation/backbone/derive.cpp", &derive_source) ||
      !file_text(repo_root() / "domains/wire/src/generation/backbone/model_assembly.cpp", &model_source) ||
      !function_body(derive_source, "EditResult<bool> CoreState::execute_update_plan", &execute_body) ||
      !function_body(model_source, "EditResult<VisualModelInstanceCache> materialize_model_assemblies", &materialize_body) ||
      !function_body(model_source, "EditResult<RowFixturePlacementPlan> row_fixture_placement_plan", &row_fixture_body)) {
    return false;
  }
  const std::size_t reposition_case = execute_body.find("case UpdateKind::kReposition:");
  const std::size_t reshape_case = execute_body.find("case UpdateKind::kReshape:");
  if (reposition_case == std::string::npos || reshape_case == std::string::npos ||
      reposition_case >= reshape_case) {
    return false;
  }
  auto count = [](const std::string& haystack, const std::string& needle) {
    std::size_t total = 0;
    for (std::size_t pos = haystack.find(needle); pos != std::string::npos;
         pos = haystack.find(needle, pos + needle.size())) {
      ++total;
    }
    return total;
  };
  const std::string reposition_case_body =
      execute_body.substr(reposition_case, reshape_case - reposition_case);
  return contains_text(execute_body, "build_reposition_context") &&
         count(execute_body, "fixture_placement_plan_from_rules") == 1 &&
         !contains_text(reposition_case_body, "DeriveGeneratedSpanOutputs(") &&
         !contains_text(materialize_body, "use_cache_fallback") &&
         !contains_text(materialize_body, "merged_fixture_plan") &&
         !contains_text(materialize_body, "empty_plan") &&
         !contains_text(row_fixture_body, "plan_it == fixture_plan.end() ? 0.0") &&
         contains_text(row_fixture_body, "placed_member_count") &&
         contains_text(row_fixture_body, "if (plan_it == fixture_plan.end())") &&
         !contains_text(materialize_body, "resolve_endpoint_placement(state, *port, 0.0, nullptr)");
}

bool C786_hash_mix_has_one_production_definition() {
  std::size_t splitmix_definitions = 0;
  std::size_t combine_definitions = 0;
  const std::filesystem::path root = repo_root() / "domains/wire/src";
  for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const std::string ext = entry.path().extension().string();
    if (ext != ".cpp" && ext != ".hpp") {
      continue;
    }
    std::string source{};
    if (!file_text(entry.path(), &source)) {
      return false;
    }
    for (std::size_t pos = source.find("splitmix64(std::uint64_t");
         pos != std::string::npos;
         pos = source.find("splitmix64(std::uint64_t", pos + 1)) {
      ++splitmix_definitions;
    }
    for (std::size_t pos = source.find("hash_combine(std::uint64_t");
         pos != std::string::npos;
         pos = source.find("hash_combine(std::uint64_t", pos + 1)) {
      ++combine_definitions;
    }
  }
  return splitmix_definitions == 1 && combine_definitions == 1 &&
         std::filesystem::exists(root / "support/hash_mix.hpp");
}

bool C787_web_bundle_template_category_has_no_layer_fallback() {
  std::string model{};
  if (!file_text(repo_root() / "web/src/model.ts", &model) ||
      contains_text(model, "category?: number") ||
      !contains_text(model, "category: number")) {
    return false;
  }
  const std::filesystem::path source_root = repo_root() / "web/src";
  const std::vector<std::string> banned = {
      "categoryFromSpanLayer",
      "bundleTemplateCategory",
      "targetTemplateLayerForCategory",
      "band.category === category && band.layer",
  };
  for (const auto& entry : std::filesystem::recursive_directory_iterator(source_root)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const auto extension = entry.path().extension().string();
    if (extension != ".ts" && extension != ".svelte") {
      continue;
    }
    std::string text{};
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    for (const std::string& token : banned) {
      if (contains_text(text, token)) {
        return false;
      }
    }
  }
  return true;
}

bool C825_core_silent_fallback_audit_is_recorded() {
  std::string audit{};
  WIRE_TEST_EXPECT(file_text(repo_root() / "docs/history/core_silent_fallback_audit.md", &audit),
                   "docs/history/core_silent_fallback_audit.md is missing");
  // Japanese labels use UTF-8 bytes independently of the MSVC execution charset.
  const std::vector<std::string> required_tokens = {
      "HorizontalNormalizedOr",
      "model_assembly.cpp",
      "span_visual_assembly.cpp",
      "detail_curve.cpp",
      "state/template/ports.cpp",
      "\xe6\xad\xa3\xe5\xbd\x93\xe3\x81\xaa\xe9\x80\x80\xe5\x8c\x96\xe5\x87\xa6\xe7\x90\x86",
      "\xe4\xb8\x8a\xe6\xb5\x81\xe3\x81\xae\xe4\xb8\x8d\xe6\x95\xb4\xe5\x90\x88\xe5\x80\x99\xe8\xa3\x9c",
      "\xe4\xbf\x9d\xe7\x95\x99",
  };
  for (const std::string& token : required_tokens) {
    WIRE_TEST_EXPECT(contains_text(audit, token), "silent fallback audit missing token: " + token);
  }
  return true;
}

bool C826_geometry_generation_tolerances_are_named() {
  WIRE_TEST_EXPECT(std::filesystem::exists(repo_root() / "domains/wire/include/city/wire/support/numeric_tolerances.hpp"),
                   "support/numeric_tolerances.hpp is missing");
  WIRE_TEST_EXPECT(!std::filesystem::exists(repo_root() / "domains/wire/include/city/wire/numeric_tolerances.hpp"),
                   "old numeric_tolerances.hpp path remains");
  const std::vector<std::filesystem::path> paths = {
      repo_root() / "domains/wire/include/city/wire/coord_utils.hpp",
      repo_root() / "domains/wire/src",
  };
  const std::vector<std::string> banned = {
      "1e-6",
      "1e-9",
      "1e-10",
      "1e-12",
      "kZeroLengthEps",
      "kCurveEps",
      "constexpr double kEps",
  };
  for (const std::filesystem::path& path : paths) {
    if (std::filesystem::is_regular_file(path)) {
      std::string text{};
      WIRE_TEST_EXPECT(file_text(path, &text), "failed to read tolerance source: " + path.string());
      for (const std::string& token : banned) {
        if (path.filename().string() == "numeric_tolerances.hpp" && token.rfind("1e-", 0) == 0) {
          continue;
        }
        WIRE_TEST_EXPECT(!contains_text(text, token), "naked tolerance " + token + " remains in " + path.string());
      }
      continue;
    }
    for (const auto& entry : std::filesystem::recursive_directory_iterator(path)) {
      if (!entry.is_regular_file()) {
        continue;
      }
      const std::string extension = entry.path().extension().string();
      if (extension != ".cpp" && extension != ".hpp") {
        continue;
      }
      std::string text{};
      WIRE_TEST_EXPECT(file_text(entry.path(), &text), "failed to read tolerance source: " + entry.path().string());
      for (const std::string& token : banned) {
        if (entry.path().filename().string() == "numeric_tolerances.hpp" && token.rfind("1e-", 0) == 0) {
          continue;
        }
        WIRE_TEST_EXPECT(!contains_text(text, token),
                         "naked tolerance " + token + " remains in " + entry.path().string());
      }
    }
  }
  return true;
}

bool C827_model_rotation_frame_contract_is_documented() {
  std::string models{};
  std::string coord_utils{};
  WIRE_TEST_EXPECT(file_text(repo_root() / "docs/wire/models.md", &models), "docs/wire/models.md is missing");
  WIRE_TEST_EXPECT(file_text(repo_root() / "domains/wire/include/city/wire/coord_utils.hpp", &coord_utils),
                   "coord_utils.hpp is missing");
  const std::vector<std::string> doc_tokens = {
      "rotation_euler_deg",
      "RotateEulerXYZDeg",
      "X -> Y -> Z",
      "BuildPoleFrame",
      "layout_yaw_deg",
      "WorldForward",
      "WorldLateral",
      "WorldUp",
  };
  for (const std::string& token : doc_tokens) {
    WIRE_TEST_EXPECT(contains_text(models, token), "model rotation docs missing token: " + token);
  }
  return contains_text(coord_utils, "RotateEulerXYZDeg") &&
         contains_text(coord_utils, "BuildPoleFrame");
}

bool C828_core_state_mutable_accessors_are_audited() {
  std::string core_state{};
  std::string audit{};
  WIRE_TEST_EXPECT(file_text(repo_root() / "domains/wire/include/city/wire/core_state.hpp", &core_state),
                   "core_state.hpp is missing");
  WIRE_TEST_EXPECT(file_text(repo_root() / "docs/history/core_state_mutable_access_audit.md", &audit),
                   "core state mutable accessor audit is missing");
  const std::vector<std::string> removed_tokens = {
      "connection_index_access",
      "relation_index_access",
      "span_runtime_states_access",
      "cache_state_access",
      "next_generation_session_id_access",
      "path_direction_debug_records_access",
  };
  for (const std::string& token : removed_tokens) {
    WIRE_TEST_EXPECT(!contains_text(core_state, token), "unused mutable accessor remains: " + token);
  }
  WIRE_TEST_EXPECT(!contains_text(core_state, "edit_state_access"),
                   "mutable edit_state_access remains in core_state.hpp");
  WIRE_TEST_EXPECT(!contains_text(core_state, "_access()"),
                   "mutable accessor naming remains in core_state.hpp");
  WIRE_TEST_EXPECT(contains_text(audit, "authoritative_.edit_state"), "audit does not mention friend edit_state access");
  WIRE_TEST_EXPECT(contains_text(audit, "pipeline.cpp"), "audit does not mention pipeline.cpp");
  WIRE_TEST_EXPECT(contains_text(audit, "CoreStateTestHook"), "audit does not mention CoreStateTestHook");
  return true;
}

bool C829_core_policy_constants_are_classified() {
  std::string audit{};
  WIRE_TEST_EXPECT(file_text(repo_root() / "docs/history/core_policy_constants.md", &audit),
                   "docs/history/core_policy_constants.md is missing");
  // Japanese labels use UTF-8 bytes independently of the MSVC execution charset.
  const std::vector<std::string> required_tokens = {
      "\xe7\x89\xa9\xe7\x90\x86\xe3\x83\xbb\xe6\x95\xb0\xe5\xad\xa6\xe4\xb8\x8a\xe3\x81\xae\xe5\xae\x9a\xe6\x95\xb0",
      "\xe5\x9b\xba\xe5\xae\x9a\xe3\x81\x95\xe3\x82\x8c\xe3\x81\x9f\xe5\xa5\x91\xe7\xb4\x84",
      "\xe8\xa6\x8b\xe3\x81\x9f\xe7\x9b\xae\xe3\x81\xae\xe6\x96\xb9\xe9\x87\x9d",
      "\xe8\xaa\xbf\xe6\x95\xb4\xe5\x80\x99\xe8\xa3\x9c",
      "kNodePatchHorizontalLengthM",
      "kPatchMetersPerSegment",
      "kAvoidClearanceM",
      "kDefaultCornerThresholdDeg",
      "kMaxCornerSideScale",
      "kG2EndpointOffsetMetersLimit",
      "kCandidateAttempts",
  };
  for (const std::string& token : required_tokens) {
    WIRE_TEST_EXPECT(contains_text(audit, token), "policy constant audit missing token: " + token);
  }
  return true;
}

bool C830_edit_errors_require_registered_prefixes() {
  const std::vector<std::string> prefixes = {
      "backbone invalid input:",
      "backbone requirement constraint:",
      "backbone state conflict:",
      "backbone unsupported:",
      "backbone internal:",
      "core invalid input:",
      "core requirement constraint:",
      "core state conflict:",
      "core unsupported:",
      "core internal:",
      "authoritative invalid input:",
      "authoritative unsupported:",
      "authoritative internal:",
      "cable curve invalid input:",
      "cable curve unsupported:",
      "cable curve internal:",
      "model assembly invalid input:",
      "model assembly unsupported:",
      "model assembly internal:",
      "model mount graph unsupported:",
      "model mount graph internal:",
      "cable population invalid input:",
      "cable population unsupported:",
      "cable population internal:",
  };
  city::wire::EditResult<bool> unknown{};
  unknown.error = "missing prefix example";
  WIRE_TEST_EXPECT(unknown.effective_failure_category() == city::wire::CommitFailureCategory::kInternalError,
                   "missing edit error prefix must be internal, not unsupported");

  const std::filesystem::path root = repo_root() / "domains/wire/src";
  const std::vector<std::string> markers = {
      ".error = \"",
      "->error = \"",
      "*error = \"",
      "failed.error = \"",
      "applied.error = \"",
      "derived.error = \"",
  };
  for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const std::string extension = entry.path().extension().string();
    if (extension != ".cpp" && extension != ".hpp") {
      continue;
    }
    std::string text{};
    WIRE_TEST_EXPECT(file_text(entry.path(), &text), "failed to read error source: " + entry.path().string());
    std::istringstream stream(text);
    std::string line{};
    std::size_t line_number = 0;
    while (std::getline(stream, line)) {
      ++line_number;
      std::size_t marker_pos = std::string::npos;
      for (const std::string& marker : markers) {
        marker_pos = line.find(marker);
        if (marker_pos != std::string::npos) {
          marker_pos += marker.size();
          break;
        }
      }
      if (marker_pos == std::string::npos) {
        continue;
      }
      const std::string literal = line.substr(marker_pos);
      bool registered = false;
      for (const std::string& prefix : prefixes) {
        if (literal.rfind(prefix, 0) == 0) {
          registered = true;
          break;
        }
      }
      WIRE_TEST_EXPECT(registered, "unregistered error prefix in " + entry.path().string() + ":" +
                                       std::to_string(line_number) + " -> " + literal);
    }
  }
  return true;
}

bool C831_normalization_fallback_calls_are_classified_in_source() {
  const std::vector<std::pair<std::filesystem::path, std::string>> required = {
      {repo_root() / "domains/wire/src/geometry/curve/curve.cpp", "R5 fallback: legitimate degenerate cable frame"},
      {repo_root() / "domains/wire/src/generation/backbone/curve_parts.cpp", "R5 fallback: legitimate degenerate patch tangent"},
      {repo_root() / "domains/wire/src/generation/backbone/span_visual_assembly.cpp",
       "R5 fallback: legitimate degenerate visual sampling"},
      {repo_root() / "domains/wire/src/generation/backbone/emit_shared.cpp",
       "R5 fallback: upstream row-axis inconsistency candidate"},
      {repo_root() / "domains/wire/src/generation/backbone/pipeline.cpp",
       "R5 fallback: deferred support-group axis classification"},
  };
  for (const auto& [path, token] : required) {
    std::string text{};
    WIRE_TEST_EXPECT(file_text(path, &text), "failed to read fallback source: " + path.string());
    WIRE_TEST_EXPECT(contains_text(text, token), "fallback source missing classification token: " + token);
  }
  return true;
}

bool C832_resolve_branch_pick_pure_split_is_merge_readiness_hold() {
  std::string readiness{};
  WIRE_TEST_EXPECT(file_text(repo_root() / "docs/status.md", &readiness),
                   "docs/status.md is missing");
  const std::vector<std::string> required_tokens = {
      "R2",
      "ResolveBranchPick",
      "pure",
      "pending support node",
      "bridge",
  };
  for (const std::string& token : required_tokens) {
    WIRE_TEST_EXPECT(contains_text(readiness, token), "merge readiness missing R2 hold token: " + token);
  }
  return true;
}

bool C788_model_assembly_keeps_belt_and_socket_authority_in_materialization() {
  std::string model_assembly{};
  std::string curve_parts{};
  std::string scene{};
  std::string model_assets{};
  std::string models_doc{};
  if (!file_text(repo_root() / "domains/wire/src/generation/backbone/model_assembly.cpp",
                 &model_assembly) ||
      !file_text(repo_root() / "domains/wire/src/generation/backbone/curve_parts.cpp",
                 &curve_parts) ||
      !file_text(repo_root() / "web/src/render/scene.ts", &scene) ||
      !file_text(repo_root() / "web/src/render/modelAssets.ts", &model_assets) ||
      !file_text(repo_root() / "docs/wire/models.md", &models_doc)) {
    return false;
  }
  return contains_text(model_assembly, "ModelFitMode::kPoleRadial") &&
         contains_text(model_assembly, "pole_radius_at_height_m(pole, placement_height_m)") &&
         contains_text(model_assembly, "row_reference_world") &&
         contains_text(model_assembly, "fixture_root.position = final_anchor + mount_delta_world") &&
         !contains_text(model_assembly, "Box3") &&
         !contains_text(model_assembly, "bounds") &&
         !contains_text(model_assembly, "mesh") &&
         !contains_text(curve_parts, "endpoint_mount_socket") &&
         !contains_text(curve_parts, "wire_socket") &&
         !contains_text(scene, "endpointMountSocket") &&
         !contains_text(scene, "wireSocket") &&
         contains_text(model_assets,
                       "radialReferenceM: poleRadiusAtDistanceFromTop(polePrimitive.totalLengthM)") &&
         contains_text(model_assets, "beltTransform.scaleX = 1 / beltInnerRadius") &&
         contains_text(model_assets, "beltTransform.scaleY = 1 / beltInnerRadius") &&
         contains_text(models_doc, "source authoring radius") &&
         contains_text(models_doc, "belt_mount_anchor_center") &&
         contains_text(models_doc, "target pole radius / source authoring radius") &&
         contains_text(models_doc, "core_does_not_use_mesh_lower_h_or_bbox") &&
         contains_text(models_doc, "no_belt_clearance_field") &&
         contains_text(models_doc, "no_belt_vertex_deformation") &&
         !contains_text(models_doc, "local anchor") &&
         !contains_text(models_doc, "model bottom") &&
         !contains_text(models_doc, "pole_radius_at_height(-2m)");
}

bool C793_backbone_derive_uses_canonical_rule_order_and_lookup() {
  std::string cpp{};
  std::string direct_body{};
  std::string update_body{};
  if (!file_text(repo_root() / "domains/wire/src/generation/backbone/derive.cpp", &cpp) ||
      !function_body(cpp, "EditResult<bool> CoreState::DeriveGeneratedSpanOutputs", &direct_body) ||
      !function_body(cpp, "EditResult<bool> CoreState::execute_update_plan", &update_body)) {
    return false;
  }
  return contains_text(direct_body, "UpdateKind::kReposition, UpdateTargetKind::kSpan, span_id") &&
         contains_text(direct_body, "return execute_update_plan(") &&
         !contains_text(direct_body, "fixture_placement_plan_from_rules") &&
         contains_text(update_body, "std::sort(cached_span_ids.begin(), cached_span_ids.end())") &&
         contains_text(update_body, "reposition_rules_by_span.emplace(rule.span_id, &rule)") &&
         contains_text(update_body, "reposition_rules_by_span.find(span_id)") &&
         contains_text(update_body, "endpoint.port_id <= representative_it->second");
}

bool C794_web_viewer_action_context_keeps_mutable_state_private() {
  std::string context{};
  if (!file_text(repo_root() / "web/src/actions/context.ts", &context)) {
    return false;
  }
  const std::array<std::string, 10> private_fields{
      "private pendingPreview",
      "private activeCancel",
      "private interactionFrames",
      "private interactionActive",
      "private suppressNextCommit",
      "private factoryCoreState",
      "private workspaceSaveTimer",
      "private workspaceSubscription",
      "private persistencePaused",
      "private pendingSceneSyncStats"};
  for (const std::string& field : private_fields) {
    if (!contains_text(context, field)) {
      return false;
    }
  }
  std::string action_sources{};
  for (const std::filesystem::directory_entry& entry :
       std::filesystem::directory_iterator(repo_root() / "web/src/actions")) {
    if (!entry.is_regular_file() || entry.path().filename() == "context.ts" ||
        entry.path().extension() != ".ts") {
      continue;
    }
    std::string text{};
    if (!file_text(entry.path(), &text)) {
      return false;
    }
    action_sources += text;
  }
  const std::array<std::string, 11> forbidden_accesses{
      "ctx.pendingPreview",
      "ctx.activeCancel",
      "ctx.interactionFrames",
      "ctx.interactionActive",
      "ctx.suppressNextCommit",
      "ctx.factoryCoreState",
      "ctx.workspaceSaveTimer",
      "ctx.workspaceSubscription",
      "ctx.persistencePaused",
      "ctx.pendingSceneSyncStats",
      "ctx.clearWorkspaceSaveTimer"};
  for (const std::string& access : forbidden_accesses) {
    if (contains_text(action_sources, access)) {
      return false;
    }
  }
  return contains_text(context, "beginInteraction(") &&
         contains_text(context, "schedulePreview(") &&
         contains_text(context, "scheduleWorkspaceSave(") &&
         contains_text(context, "consumeSceneContentSyncStats()");
}

} // namespace backbone_tests
