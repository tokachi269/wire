#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/coord_utils.hpp"

#include "curve_parts.hpp"
#include "derive_span_layout.hpp"
#include "model_assembly.hpp"
#include "out.hpp"
#include "../../support/instrumentation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

namespace city::wire {

EditResult<bool> CoreState::DeriveGeneratedSpanOutputs(ObjectId span_id) {
  // Use the same layout, curve and display refresh as a span edit. An attachment
  // can change the visible cuts even when neither endpoint has moved.
  const auto plan = make_update_plan({UpdateKind::kReposition, UpdateTargetKind::kSpan, span_id});
  if (!plan.ok) {
    EditResult<bool> result{};
    result.error = plan.error;
    return result;
  }
  return execute_update_plan(plan.value);
}

EditResult<bool> CoreState::derive_generated_span_shape_outputs(ObjectId span_id) {
  EditResult<bool> out{};
  const Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    out.error = "backbone internal: backbone update: span not found";
    return out;
  }
  const SpanLayoutView layout_view = runtime_.cache_state.span_layout_cache.layout_view(span_id);
  if (!layout_view.has_layout()) {
    out.error = "backbone internal: backbone update: span layout not found";
    return out;
  }
  const SpanLayoutEntry& layout = *layout_view.entry;
  EditResult<DetailCurve> curve = generation::backbone::make_curve(*this, span_id, layout);
  if (!curve.ok) {
    out.error = curve.error;
    return out;
  }
  BoundsCacheEntry bounds = generation::backbone::bounds(curve.value, layout.source_version);
  SpanVisualCacheEntry visual = generation::backbone::visual(authoritative_.visual_settings, layout);
  SpanRenderCacheEntry render = generation::backbone::render(*this, span_id, curve.value);
  cache_span_curve(span_id, std::move(curve.value));
  cache_span_bounds(span_id, std::move(bounds));
  cache_span_visual(span_id, std::move(visual));
  cache_span_render(span_id, std::move(render));
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::derive_generated_span_draw_outputs(ObjectId span_id) {
  EditResult<bool> out{};
  const Span* span = authoritative_.edit_state.spans.find(span_id);
  if (span == nullptr) {
    out.error = "backbone internal: backbone update: span not found";
    return out;
  }
  const SpanLayoutView layout_view = runtime_.cache_state.span_layout_cache.layout_view(span_id);
  if (!layout_view.has_layout()) {
    out.error = "backbone internal: backbone update: span layout not found";
    return out;
  }
  const CurveCacheEntry* curve = find_curve_cache(span_id);
  if (curve == nullptr) {
    out.error = "backbone internal: backbone update: span curve not found";
    return out;
  }
  SpanVisualCacheEntry visual = generation::backbone::visual(authoritative_.visual_settings, *layout_view.entry);
  SpanRenderCacheEntry render = generation::backbone::render(*this, span_id, curve->detail);
  cache_span_visual(span_id, std::move(visual));
  cache_span_render(span_id, std::move(render));
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::refresh_model_instances_for_poles(
    const std::vector<ObjectId>& pole_ids) {
  EditResult<bool> out{};
  generation::backbone::ModelPoleScope scope{pole_ids.begin(), pole_ids.end()};
  scope.erase(kInvalidObjectId);
  if (scope.empty()) {
    out.value = true;
    out.ok = true;
    return out;
  }
  EditResult<generation::backbone::FixturePlacementPlanByPort> fixture_plan =
      generation::backbone::fixture_placement_plan_from_cache(*this, &scope);
  if (!fixture_plan.ok) {
    out.error = fixture_plan.error;
    return out;
  }
  EditResult<VisualModelInstanceCache> model_instances =
      generation::backbone::materialize_model_assemblies(*this, fixture_plan.value, &scope);
  if (!model_instances.ok) {
    out.error = model_instances.error;
    return out;
  }
  cache_visual_model_instances_for_poles(scope, std::move(model_instances.value));
  out.value = true;
  out.ok = true;
  return out;
}

void CoreState::leave_undrawn() {
  cache_visual_model_instances({});
  cache_visual_curve_parts({});
  for (const Pole& pole : view().poles().items()) runtime_.undrawn_poles.insert(pole.id);
  const auto along = [](double m) { return static_cast<int>(std::floor(m / kDrawnSquareM)); };
  for (const SavedBackboneSpanBinding& binding : view().backbone().span_bindings) {
    const SpanLayoutEntry* placed = runtime_.cache_state.span_layout_cache.layout_view(binding.span_id).entry;
    const Vec3d at = placed == nullptr ? Vec3d{} : placed->start.endpoint_world;
    runtime_.undrawn_spans.insert(binding.span_id);
    runtime_.undrawn_squares[{along(at.x), along(at.y)}].push_back(binding.span_id);
  }
}

EditResult<std::size_t> CoreState::DrawNearest(const Vec3d& from, std::size_t most) {
  EditResult<std::size_t> out{};
  auto& squares = runtime_.undrawn_squares;
  const auto away = [&](const auto& square) {
    return DistanceSquared({(square.first.first + 0.5) * kDrawnSquareM, (square.first.second + 0.5) * kDrawnSquareM, from.z},
                           from);
  };
  std::vector<ObjectId> spans{};
  while (!squares.empty() && spans.size() < most) {
    const auto nearest = std::ranges::min_element(squares, {}, away);
    for (const ObjectId id : nearest->second) {
      if (runtime_.undrawn_spans.contains(id)) spans.push_back(id);
    }
    squares.erase(nearest);
  }
  std::vector<ObjectId> poles{};
  if (spans.empty()) {
    poles.assign(runtime_.undrawn_poles.begin(), runtime_.undrawn_poles.end());
    std::ranges::sort(poles);
  } else {
    // A wire that ends on a fitting reads where the fitting is.
    for (const ObjectId node_id : generation::backbone::nodes_read_for(*this, spans)) {
      const SavedBackboneNode* node = view().backbone_node(node_id);
      if (node != nullptr && runtime_.undrawn_poles.contains(node->pole_id)) poles.push_back(node->pole_id);
    }
  }
  if (const EditResult<bool> models = refresh_model_instances_for_poles(poles); !models.ok) {
    out.error = models.error;
    return out;
  }
  for (const ObjectId id : poles) runtime_.undrawn_poles.erase(id);
  if (!spans.empty()) {
    generation::backbone::VisualCurvePartScope scope{};
    EditResult<VisualCurvePartCache> parts =
        generation::backbone::make_visual_curve_parts(*this, {}, spans, nullptr, &scope);
    if (!parts.ok) {
      out.error = parts.error;
      return out;
    }
    merge_visual_curve_parts(scope.changed_spans, scope.affected_nodes, std::move(parts.value));
    runtime_.redrawn_spans.clear();
    for (const ObjectId id : spans) runtime_.undrawn_spans.erase(id);
    for (const ObjectId id : scope.changed_spans) runtime_.undrawn_spans.erase(id);
  }
  out.ok = true;
  out.value = runtime_.undrawn_spans.size() + runtime_.undrawn_poles.size();
  return out;
}

EditResult<bool> CoreState::draw_the_rest() {
  EditResult<bool> out{};
  while (draws_later()) {
    const EditResult<std::size_t> drawn =
        DrawNearest({}, runtime_.undrawn_spans.size() + runtime_.undrawn_poles.size());
    if (!drawn.ok) {
      out.error = drawn.error;
      return out;
    }
  }
  out.ok = out.value = true;
  return out;
}

EditResult<bool> CoreState::execute_update_plan(const UpdatePlan& plan) {
  const auto started = std::chrono::steady_clock::now();
  UpdateTiming timing{};
  timing.kind = plan.kind;
  timing.affected_span_count = plan.affected.spans.size();
  timing.plan_ms = plan.plan_ms;
  EditResult<bool> out{};
  if (plan.kind == UpdateKind::kRegenerate) {
    timing.total_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    debug_.last_update_timing = timing;
    out.error = "backbone unsupported: route-local regenerate is not implemented";
    return out;
  }

  std::vector<SpanLayoutRule> reposition_rules{};
  generation::backbone::FixturePlacementPlanByPort reposition_fixture_plan{};
  const auto hydrate_endpoint_from_decision = [&](ObjectId span_id,
                                                  EndpointLayoutRule* endpoint) {
    if (endpoint == nullptr) {
      return;
    }
    LoweredSupportGroupKey key{};
    bool hydrate_from_binding = false;
    if (UsesAuthoritativeGroupedLoweredSupport(endpoint->semantic)) {
      key = LoweredSupportGroupKeyFromDecision(endpoint->semantic);
    } else {
      if (has_span_branch_down_offset_override(span_id)) {
        return;
      }
      const SavedBackbonePortBinding* binding =
          view().backbone_port_binding_for_port(endpoint->port_id);
      if (binding == nullptr || binding->support_level <= 0 ||
          binding->support_group_id < 0 ||
          endpoint->semantic.owner_pole_id == kInvalidObjectId) {
        return;
      }
      key = {endpoint->semantic.owner_pole_id, binding->support_group_id};
      hydrate_from_binding = true;
    }
    const auto group_it = runtime_.cache_state.span_layout_cache.support_groups.decision.by_key.find(key);
    if (group_it == runtime_.cache_state.span_layout_cache.support_groups.decision.by_key.end()) {
      return;
    }
    const SupportGroupDecision& group = group_it->second;
    CopyLayoutSemantic(endpoint->semantic, group);
    endpoint->side = group.side;
    endpoint->origin = group.origin;
    endpoint->order_decision_policy = group.order_decision_policy;
    endpoint->order_decision_choice = group.order_decision_choice;
    endpoint->order_decision_choice_reason = group.order_decision_choice_reason;
    endpoint->chosen_side = group.chosen_side;
    endpoint->used_junction_pair_side_assignment = group.used_junction_pair_side_assignment;
    if (!hydrate_from_binding) {
      return;
    }
    const auto placement_it =
        runtime_.cache_state.span_layout_cache.support_groups.placement.by_key.find(key);
    if (placement_it == runtime_.cache_state.span_layout_cache.support_groups.placement.by_key.end()) {
      return;
    }
    const double down_offset = placement_it->second.down_offset_m;
    endpoint->default_lower_required = true;
    endpoint->same_level_feasible = false;
    endpoint->same_level_reason = SameLevelFeasibilityReason::kBundleRule;
    endpoint->endpoint_offset_z_m = -down_offset;
    endpoint->automatic_endpoint_offset_z_m = -down_offset;
    endpoint->branch_down_offset_m = down_offset;
    endpoint->automatic_branch_down_offset_m = down_offset;
  };
  // Only the poles the affected spans end on can see their models change: a
  // Pole reads its own ports and the plan of the spans that end on it.
  const generation::backbone::ModelPoleScope model_scope =
      generation::backbone::model_pole_scope(*this, plan.affected.spans);
  const auto build_reposition_context = [&]() -> EditResult<bool> {
    EditResult<bool> built{};
    // The plan is read for the scope's poles, so only the spans that end on
    // them carry a rule worth rebuilding.
    std::unordered_set<ObjectId> wanted(plan.affected.spans.begin(), plan.affected.spans.end());
    for (const ObjectId pole_id : model_scope) {
      const auto ports = runtime_.relation_index.ports_by_pole.find(pole_id);
      if (ports == runtime_.relation_index.ports_by_pole.end()) continue;
      for (const ObjectId port_id : ports->second) {
        const auto spans = runtime_.connection_index.spans_by_port.find(port_id);
        if (spans == runtime_.connection_index.spans_by_port.end()) continue;
        wanted.insert(spans->second.begin(), spans->second.end());
      }
    }
    reposition_rules.reserve(wanted.size());
    std::vector<ObjectId> cached_span_ids{};
    cached_span_ids.reserve(wanted.size());
    for (const ObjectId span_id : wanted) {
      const auto record = runtime_.cache_state.span_layout_cache.records_by_span.find(span_id);
      if (record == runtime_.cache_state.span_layout_cache.records_by_span.end()) {
        continue;
      }
      if (record->second.span_layout_rule() == nullptr) {
        continue;
      }
      cached_span_ids.push_back(span_id);
    }
    std::sort(cached_span_ids.begin(), cached_span_ids.end());
    for (ObjectId cached_span_id : cached_span_ids) {
      const auto record_it = runtime_.cache_state.span_layout_cache.records_by_span.find(cached_span_id);
      if (record_it == runtime_.cache_state.span_layout_cache.records_by_span.end()) {
        continue;
      }
      const SpanLayoutRule* cached_rule = record_it->second.span_layout_rule();
      if (cached_rule == nullptr) {
        continue;
      }
      SpanLayoutRule rule = *cached_rule;
      hydrate_endpoint_from_decision(cached_span_id, &rule.start);
      hydrate_endpoint_from_decision(cached_span_id, &rule.end);
      reposition_rules.push_back(std::move(rule));
    }
    // Both ends of every rule are resolved below, so the plan reaches the poles
    // one span past the scope and no further.
    const generation::backbone::ModelPoleScope plan_scope =
        generation::backbone::model_pole_scope(*this, cached_span_ids);
    EditResult<generation::backbone::FixturePlacementPlanByPort> fixture_plan =
        generation::backbone::fixture_placement_plan_from_rules(*this, reposition_rules, &plan_scope);
    if (!fixture_plan.ok) {
      built.error = fixture_plan.error;
      return built;
    }
    reposition_fixture_plan = std::move(fixture_plan.value);
    built.value = true;
    built.ok = true;
    return built;
  };
  std::unordered_map<ObjectId, const SpanLayoutRule*> reposition_rules_by_span{};
  if (plan.kind == UpdateKind::kReposition) {
    EditResult<bool> context = build_reposition_context();
    if (!context.ok) {
      timing.total_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      debug_.last_update_timing = timing;
      out.error = context.error;
      return out;
    }
    reposition_rules_by_span.reserve(reposition_rules.size());
    for (const SpanLayoutRule& rule : reposition_rules) {
      reposition_rules_by_span.emplace(rule.span_id, &rule);
    }
  }

  const auto derive_reposition_span = [&](ObjectId span_id) -> EditResult<bool> {
    EditResult<bool> derived{};
    const Span* span = authoritative_.edit_state.spans.find(span_id);
    if (span == nullptr) {
      derived.error = "backbone internal: backbone derive: span not found";
      return derived;
    }
    const auto rule_it = reposition_rules_by_span.find(span_id);
    if (rule_it == reposition_rules_by_span.end() || rule_it->second == nullptr) {
      derived.error = "backbone internal: backbone derive: span layout rule not found";
      return derived;
    }
    const SpanLayoutRule* rule = rule_it->second;
    const SpanRuntimeState* runtime = find_span_runtime_state(span_id);
    const auto endpoint_resolver = [&](const EndpointLayoutRule& endpoint) {
      return generation::backbone::resolve_span_layout_endpoint(
          *this, authoritative_.edit_state, endpoint, &reposition_fixture_plan);
    };
    EditResult<SpanLayoutEntry> layout = generation::backbone::derive_span_layout(
        *rule, endpoint_resolver, (runtime == nullptr) ? 0 : runtime->data_version);
    if (!layout.ok) {
      derived.error = layout.error;
      return derived;
    }
    EditResult<DetailCurve> curve = generation::backbone::make_curve(*this, span_id, layout.value);
    if (!curve.ok) {
      derived.error = curve.error;
      return derived;
    }
    BoundsCacheEntry bounds = generation::backbone::bounds(curve.value, layout.value.source_version);
    SpanVisualCacheEntry visual = generation::backbone::visual(authoritative_.visual_settings, layout.value);
    SpanRenderCacheEntry render = generation::backbone::render(*this, span_id, curve.value);
    cache_span_layout(std::move(layout.value));
    cache_span_curve(span_id, std::move(curve.value));
    cache_span_bounds(span_id, std::move(bounds));
    cache_span_visual(span_id, std::move(visual));
    cache_span_render(span_id, std::move(render));
    derived.value = true;
    derived.ok = true;
    return derived;
  };

  for (ObjectId span_id : plan.affected.spans) {
    if (span_id == kInvalidObjectId) {
      continue;
    }
    EditResult<bool> derived{};
    instrumentation::count_affected_span_derive();
    const auto derive_started = std::chrono::steady_clock::now();
    switch (plan.kind) {
    case UpdateKind::kReposition:
      derived = derive_reposition_span(span_id);
      break;
    case UpdateKind::kReshape:
      derived = derive_generated_span_shape_outputs(span_id);
      break;
    case UpdateKind::kRedraw:
      derived = derive_generated_span_draw_outputs(span_id);
      break;
    case UpdateKind::kRegenerate:
      break;
    }
    timing.derive_ms +=
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - derive_started).count();
    if (!derived.ok) {
      timing.total_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      debug_.last_update_timing = timing;
      out.error = derived.error;
      return out;
    }
  }
  if (plan.kind == UpdateKind::kReposition) {
    instrumentation::count_group_cache_refresh();
    auto rebuild_groups_from_rules = [&]() -> EditResult<SupportGroupCache> {
      EditResult<SupportGroupCache> rebuilt{};
      std::vector<std::pair<LoweredSupportGroupKey, ObjectId>> representative_port_by_key{};
      auto group_for = [&](const LoweredSupportGroupKey& key) ->
          std::pair<SupportGroupDecision*, LoweredSupportGroupPlacement*> {
        return {&rebuilt.value.decision.by_key[key], &rebuilt.value.placement.by_key[key]};
      };
      auto collect_group = [&](const LayoutEndpoint& endpoint) {
        if (!UsesAuthoritativeGroupedLoweredSupport(endpoint)) {
          return;
        }
        const LoweredSupportGroupKey key = LoweredSupportGroupKeyFromDecision(endpoint);
        auto [decision, placement] = group_for(key);
        CopyLayoutSemantic(*decision, endpoint);
        decision->side = endpoint.side;
        decision->origin = endpoint.origin;
        decision->order_decision_policy = endpoint.order_decision_policy;
        decision->order_decision_choice = endpoint.order_decision_choice;
        decision->order_decision_choice_reason = endpoint.order_decision_choice_reason;
        decision->chosen_side = endpoint.chosen_side;
        decision->used_junction_pair_side_assignment = endpoint.used_junction_pair_side_assignment;
        if (placement->attachment_worlds.empty()) {
          placement->grouped_port_count = 0;
        }
        placement->grouped_port_count += 1;
        placement->down_offset_m = std::max(placement->down_offset_m, endpoint.branch_down_offset_m);
        auto representative_it =
            std::find_if(representative_port_by_key.begin(), representative_port_by_key.end(),
                         [&](const auto& item) { return item.first == key; });
        if (representative_it == representative_port_by_key.end()) {
          representative_port_by_key.push_back({key, endpoint.port_id});
          representative_it = representative_port_by_key.end() - 1;
        }
        if (endpoint.port_id <= representative_it->second) {
          representative_it->second = endpoint.port_id;
          placement->mount_world = endpoint.support_world;
          placement->tip_world = endpoint.endpoint_world;
        }
        placement->attachment_worlds.push_back(endpoint.endpoint_world);
      };
      const auto endpoint_resolver = [&](const EndpointLayoutRule& endpoint) {
        return generation::backbone::resolve_span_layout_endpoint(
            *this, authoritative_.edit_state, endpoint, &reposition_fixture_plan);
      };
      for (const SpanLayoutRule& rule : reposition_rules) {
        const SpanRuntimeState* runtime = find_span_runtime_state(rule.span_id);
        EditResult<SpanLayoutEntry> layout = generation::backbone::derive_span_layout(
            rule, endpoint_resolver, (runtime == nullptr) ? 0 : runtime->data_version);
        if (!layout.ok) {
          rebuilt.error = layout.error;
          return rebuilt;
        }
        collect_group(layout.value.start);
        collect_group(layout.value.end);
      }
      rebuilt.ok = true;
      return rebuilt;
    };
    EditResult<SupportGroupCache> rebuilt_groups = rebuild_groups_from_rules();
    if (!rebuilt_groups.ok) {
      timing.total_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      debug_.last_update_timing = timing;
      out.error = rebuilt_groups.error;
      return out;
    }
    runtime_.cache_state.span_layout_cache.support_groups = std::move(rebuilt_groups.value);
  }
  generation::backbone::FixturePlacementPlanByPort model_fixture_plan{};
  if (plan.kind == UpdateKind::kReposition) {
    model_fixture_plan = std::move(reposition_fixture_plan);
  } else {
    EditResult<generation::backbone::FixturePlacementPlanByPort> fixture_plan =
        generation::backbone::fixture_placement_plan_from_cache(
            *this, model_scope.empty() ? nullptr : &model_scope);
    if (!fixture_plan.ok) {
      timing.total_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      debug_.last_update_timing = timing;
      out.error = fixture_plan.error;
      return out;
    }
    model_fixture_plan = std::move(fixture_plan.value);
  }
  EditResult<VisualModelInstanceCache> model_instances =
      generation::backbone::materialize_model_assemblies(
          *this, model_fixture_plan, model_scope.empty() ? nullptr : &model_scope);
  if (!model_instances.ok) {
    timing.total_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    debug_.last_update_timing = timing;
    out.error = model_instances.error;
    return out;
  }
  // Models first: a drop wire that lands on a fitting reads where that
  // fitting ended up, so it cannot be drawn against an older placement.
  cache_visual_model_instances_for_poles(model_scope, std::move(model_instances.value));
  VisualCurvePartCache rebuilt_visual_curves{};
  generation::backbone::VisualCurvePartScope rebuilt_visual_scope{};
  bool has_rebuilt_visual_curves = false;
  if (plan.kind == UpdateKind::kReposition || plan.kind == UpdateKind::kReshape) {
    EditResult<VisualCurvePartCache> visual_curves = generation::backbone::make_visual_curve_parts(
        *this, {}, plan.affected.spans, nullptr, &rebuilt_visual_scope);
    if (!visual_curves.ok) {
      timing.total_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      debug_.last_update_timing = timing;
      out.error = visual_curves.error;
      return out;
    }
    rebuilt_visual_curves = std::move(visual_curves.value);
    has_rebuilt_visual_curves = true;
  }
  if (has_rebuilt_visual_curves) {
    if (rebuilt_visual_scope.changed_spans.empty()) {
      cache_visual_curve_parts(std::move(rebuilt_visual_curves));
    } else {
      merge_visual_curve_parts(rebuilt_visual_scope.changed_spans,
                               rebuilt_visual_scope.affected_nodes,
                               std::move(rebuilt_visual_curves));
    }
  }
  timing.total_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  debug_.last_update_timing = timing;
  out.value = true;
  out.ok = true;
  return out;
}

} // namespace city::wire
