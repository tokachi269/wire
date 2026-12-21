#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "../generation/backbone/curve_parts.hpp"
#include "../generation/backbone/out.hpp"
#include <algorithm>
#include <chrono>
#include <iterator>
#include <unordered_set>
#include <vector>

namespace city::wire {

const CurveCacheEntry* CoreState::find_curve_cache(ObjectId span_id) const {
  auto it = runtime_.cache_state.curve_cache.by_span.find(span_id);
  if (it == runtime_.cache_state.curve_cache.by_span.end()) {
    return nullptr;
  }
  return &it->second;
}

const BoundsCacheEntry* CoreState::find_bounds_cache(ObjectId span_id) const {
  auto it = runtime_.cache_state.bounds_cache.by_span.find(span_id);
  if (it == runtime_.cache_state.bounds_cache.by_span.end()) {
    return nullptr;
  }
  return &it->second;
}

SpanLayoutView CoreState::span_layout(ObjectId span_id) const {
  return runtime_.cache_state.span_layout_cache.layout_view(span_id);
}

SpanLayoutState CoreState::span_layout_state(ObjectId span_id) const {
  return runtime_.cache_state.span_layout_cache.layout_state(span_id);
}

SpanLayoutRulesView CoreState::span_layout_rules(ObjectId span_id) const {
  return runtime_.cache_state.span_layout_cache.rules_view(span_id);
}

const SpanVisualCacheEntry* CoreState::find_span_visual_cache(ObjectId span_id) const {
  auto it = runtime_.cache_state.visual_cache.by_span.find(span_id);
  if (it == runtime_.cache_state.visual_cache.by_span.end()) {
    return nullptr;
  }
  return &it->second;
}

const SpanRenderCacheEntry* CoreState::find_span_render_cache(ObjectId span_id) const {
  auto it = runtime_.cache_state.render_cache.by_span.find(span_id);
  if (it == runtime_.cache_state.render_cache.by_span.end()) {
    return nullptr;
  }
  return &it->second;
}

const VisualCurvePartCache& CoreState::visual_curve_parts() const {
  // Reading the world is where the order is wanted; edits only append.
  VisualCurvePartCache& cache =
      const_cast<CoreState*>(this)->runtime_.cache_state.visual_curve_part_cache;
  generation::backbone::order_visual_parts(&cache);
  return cache;
}

const VisualModelInstanceCache& CoreState::visual_model_instances() const {
  // Reading the world is where the order is wanted; edits only append.
  VisualModelInstanceCache& cache =
      const_cast<CoreState*>(this)->runtime_.cache_state.visual_model_instance_cache;
  cache.order();
  return cache;
}

const SpanRuntimeState* CoreState::find_span_runtime_state(ObjectId span_id) const {
  return runtime_.span_runtime_states.find(span_id);
}

void CoreState::remove_span_from_indexes(const Span& span) {
  record_index(&ConnectionIndex::spans_by_port, span.port_a_id);
  record_index(&ConnectionIndex::spans_by_port, span.port_b_id);
  index_remove(runtime_.connection_index.spans_by_port, span.port_a_id, span.id);
  index_remove(runtime_.connection_index.spans_by_port, span.port_b_id, span.id);
  if (span.anchor_a_id != kInvalidObjectId) {
    record_index(&ConnectionIndex::spans_by_anchor, span.anchor_a_id);
    index_remove(runtime_.connection_index.spans_by_anchor, span.anchor_a_id, span.id);
  }
  if (span.anchor_b_id != kInvalidObjectId) {
    record_index(&ConnectionIndex::spans_by_anchor, span.anchor_b_id);
    index_remove(runtime_.connection_index.spans_by_anchor, span.anchor_b_id, span.id);
  }
  if (span.bundle_id != kInvalidObjectId) {
    record_index(&RelationIndex::spans_by_bundle, span.bundle_id);
    index_remove(runtime_.relation_index.spans_by_bundle, span.bundle_id, span.id);
  }
}

void CoreState::add_span_to_index(const Span& span) {
  record_index(&ConnectionIndex::spans_by_port, span.port_a_id);
  record_index(&ConnectionIndex::spans_by_port, span.port_b_id);
  index_add(runtime_.connection_index.spans_by_port, span.port_a_id, span.id);
  index_add(runtime_.connection_index.spans_by_port, span.port_b_id, span.id);
  if (span.anchor_a_id != kInvalidObjectId) {
    record_index(&ConnectionIndex::spans_by_anchor, span.anchor_a_id);
    index_add(runtime_.connection_index.spans_by_anchor, span.anchor_a_id, span.id);
  }
  if (span.anchor_b_id != kInvalidObjectId) {
    record_index(&ConnectionIndex::spans_by_anchor, span.anchor_b_id);
    index_add(runtime_.connection_index.spans_by_anchor, span.anchor_b_id, span.id);
  }
  if (span.bundle_id != kInvalidObjectId) {
    record_index(&RelationIndex::spans_by_bundle, span.bundle_id);
    index_add(runtime_.relation_index.spans_by_bundle, span.bundle_id, span.id);
  }
}

void CoreState::initialize_span_runtime_state(ObjectId span_id) {
  SpanRuntimeState runtime{};
  runtime.id = span_id;
  runtime.data_version = 0;
  runtime.geometry_version = 0;
  runtime.bounds_version = 0;
  runtime.render_version = 0;
  runtime.raycast_version = 0;
  runtime.variation_flow_key = 0;
  runtime_.span_runtime_states.insert(runtime);
}

void CoreState::touch_span(ObjectId span_id, bool bump_data_version) {
  if (authoritative_.edit_state.spans.find(span_id) == nullptr) {
    return;
  }
  SpanRuntimeState* runtime = runtime_.span_runtime_states.find(span_id);
  if (runtime == nullptr) {
    SpanRuntimeState created{};
    created.id = span_id;
    runtime = &runtime_.span_runtime_states.insert(created);
  }
  if (bump_data_version || runtime->data_version == 0) {
    runtime->data_version = identity_.next_data_version++;
  }
}

void CoreState::touch_connected_spans_from_port(ObjectId port_id, ChangeSet* change_set) {
  auto it = runtime_.connection_index.spans_by_port.find(port_id);
  if (it == runtime_.connection_index.spans_by_port.end()) {
    return;
  }
  for (ObjectId span_id : it->second) {
    touch_span(span_id, true);
    if (change_set != nullptr) {
      add_unique_id(change_set->updated_ids, span_id);
    }
  }
}

void CoreState::touch_connected_spans_from_anchor(ObjectId anchor_id, ChangeSet* change_set) {
  auto it = runtime_.connection_index.spans_by_anchor.find(anchor_id);
  if (it == runtime_.connection_index.spans_by_anchor.end()) {
    return;
  }
  for (ObjectId span_id : it->second) {
    touch_span(span_id, true);
    if (change_set != nullptr) {
      add_unique_id(change_set->updated_ids, span_id);
    }
  }
}

std::vector<ObjectId> CoreState::collect_topology_related_spans_for_ports(const std::vector<ObjectId>& port_ids,
                                                                          ObjectId exclude_span_id) const {
  std::unordered_set<ObjectId> related_span_ids{};
  for (ObjectId port_id : port_ids) {
    if (port_id == kInvalidObjectId) {
      continue;
    }
    const Port* port = authoritative_.edit_state.ports.find(port_id);
    if (port == nullptr) {
      continue;
    }
    const auto spans_it = runtime_.connection_index.spans_by_port.find(port_id);
    if (spans_it != runtime_.connection_index.spans_by_port.end()) {
      for (ObjectId span_id : spans_it->second) {
        if (span_id != exclude_span_id) {
          related_span_ids.insert(span_id);
        }
      }
    }
    if (port->owner_pole_id == kInvalidObjectId) {
      continue;
    }
    const auto pole_ports_it = runtime_.relation_index.ports_by_pole.find(port->owner_pole_id);
    if (pole_ports_it == runtime_.relation_index.ports_by_pole.end()) {
      continue;
    }
    for (ObjectId peer_port_id : pole_ports_it->second) {
      const auto peer_spans_it = runtime_.connection_index.spans_by_port.find(peer_port_id);
      if (peer_spans_it == runtime_.connection_index.spans_by_port.end()) {
        continue;
      }
      for (ObjectId span_id : peer_spans_it->second) {
        if (span_id != exclude_span_id) {
          related_span_ids.insert(span_id);
        }
      }
    }
  }
  return std::vector<ObjectId>(related_span_ids.begin(), related_span_ids.end());
}

void CoreState::touch_topology_related_spans_for_ports(const std::vector<ObjectId>& port_ids, ObjectId exclude_span_id,
                                                       ChangeSet* change_set) {
  const std::vector<ObjectId> related_span_ids = collect_topology_related_spans_for_ports(port_ids, exclude_span_id);
  for (ObjectId related_span_id : related_span_ids) {
    touch_span(related_span_id, true);
    if (change_set != nullptr) {
      add_unique_id(change_set->updated_ids, related_span_id);
    }
  }
}

EditResult<UpdatePlan> CoreState::make_update_plan(UpdateRequest request) const {
  const auto started = std::chrono::steady_clock::now();
  EditResult<UpdatePlan> out{};
  UpdatePlan plan{};
  plan.kind = request.kind;

  auto add_unique = [](std::vector<ObjectId>* ids, ObjectId id) {
    if (ids == nullptr || id == kInvalidObjectId) {
      return;
    }
    if (std::find(ids->begin(), ids->end(), id) == ids->end()) {
      ids->push_back(id);
    }
  };

  auto add_spans_for_edge_bundle = [&](ObjectId edge_bundle_id) {
    if (edge_bundle_id == kInvalidObjectId) {
      return;
    }
    const auto binding_it = runtime_.backbone_index.edge_bundle_span_bindings.find(edge_bundle_id);
    if (binding_it == runtime_.backbone_index.edge_bundle_span_bindings.end()) {
      return;
    }
    for (std::size_t binding_index : binding_it->second) {
      if (binding_index >= authoritative_.backbone.span_bindings.size()) {
        continue;
      }
      add_unique(&plan.affected.spans, authoritative_.backbone.span_bindings[binding_index].span_id);
    }
  };

  auto add_edge_bundle = [&](ObjectId edge_bundle_id) {
    if (edge_bundle_id != kInvalidObjectId) {
      add_spans_for_edge_bundle(edge_bundle_id);
    }
  };

  auto add_edge = [&](ObjectId edge_id) {
    if (edge_id == kInvalidObjectId) {
      return;
    }
    const auto edge_bundle_it = runtime_.backbone_index.edge_bundles.find(edge_id);
    if (edge_bundle_it == runtime_.backbone_index.edge_bundles.end() ||
        edge_bundle_it->second.empty()) {
      return;
    }
    add_unique(&plan.affected.edges, edge_id);
    for (ObjectId edge_bundle_id : edge_bundle_it->second) {
      add_edge_bundle(edge_bundle_id);
    }
  };

  auto add_node = [&](ObjectId node_id) {
    if (node_id == kInvalidObjectId) {
      return;
    }
    const auto edge_it = runtime_.backbone_index.node_edges.find(node_id);
    if (edge_it == runtime_.backbone_index.node_edges.end()) {
      return;
    }
    for (ObjectId edge_id : edge_it->second) {
      add_edge(edge_id);
    }
  };

  switch (request.target_kind) {
  case UpdateTargetKind::kPole: {
    add_unique(&plan.affected.poles, request.target_id);
    const auto ports_it = runtime_.relation_index.ports_by_pole.find(request.target_id);
    if (ports_it != runtime_.relation_index.ports_by_pole.end()) {
      for (ObjectId port_id : ports_it->second) {
        add_unique(&plan.affected.ports, port_id);
      }
    }
    const auto node_it = runtime_.backbone_index.pole_node.find(request.target_id);
    if (node_it != runtime_.backbone_index.pole_node.end()) {
      add_node(node_it->second);
    }
    break;
  }
  case UpdateTargetKind::kPort: {
    add_unique(&plan.affected.ports, request.target_id);
    const auto port_binding_it = runtime_.backbone_index.port_bindings_by_port.find(request.target_id);
    if (port_binding_it != runtime_.backbone_index.port_bindings_by_port.end()) {
      for (std::size_t binding_index : port_binding_it->second) {
        if (binding_index >= authoritative_.backbone.port_bindings.size()) {
          continue;
        }
        const SavedBackbonePortBinding& port_binding = authoritative_.backbone.port_bindings[binding_index];
        const auto span_binding_it = runtime_.backbone_index.edge_bundle_span_bindings.find(port_binding.edge_bundle_id);
        if (span_binding_it == runtime_.backbone_index.edge_bundle_span_bindings.end()) {
          continue;
        }
        for (std::size_t span_binding_index : span_binding_it->second) {
          if (span_binding_index >= authoritative_.backbone.span_bindings.size()) {
            continue;
          }
          const SavedBackboneSpanBinding& span_binding = authoritative_.backbone.span_bindings[span_binding_index];
          if (span_binding.lane_index == port_binding.lane_index) {
            add_unique(&plan.affected.spans, span_binding.span_id);
          }
        }
      }
    }
    break;
  }
  case UpdateTargetKind::kSpan:
    // The requested span is mandatory. Keep even an invalid ID for the validation below.
    plan.affected.spans.push_back(request.target_id);
    if (const auto edge_bundle_it = runtime_.backbone_index.span_edge_bundle.find(request.target_id);
        edge_bundle_it != runtime_.backbone_index.span_edge_bundle.end()) {
      const ObjectId edge_bundle_id = edge_bundle_it->second;
      const auto bundle_it =
          std::find_if(authoritative_.backbone.edge_bundles.begin(), authoritative_.backbone.edge_bundles.end(),
                       [&](const SavedBackboneEdgeBundle& bundle) { return bundle.edge_bundle_id == edge_bundle_id; });
      if (bundle_it != authoritative_.backbone.edge_bundles.end()) {
        add_unique(&plan.affected.edges, bundle_it->edge_id);
      }
    }
    break;
  case UpdateTargetKind::kAllSpans:
    for (const SavedBackboneSpanBinding& binding : authoritative_.backbone.span_bindings) {
      add_unique(&plan.affected.spans, binding.span_id);
    }
    for (const SavedBackboneEdge& edge : authoritative_.backbone.edges) {
      add_edge(edge.edge_id);
    }
    break;
  case UpdateTargetKind::kUnknown:
    out.error = "backbone internal: backbone update: unknown target";
    return out;
  }

  plan.plan_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  return complete_update_plan(std::move(plan));
}

EditResult<UpdatePlan> CoreState::complete_update_plan(UpdatePlan plan) const {
  const auto started = std::chrono::steady_clock::now();
  EditResult<UpdatePlan> out{};
  // A port edit can affect one lane without marking the whole edge. Follow the
  // saved span bindings so each projected endpoint gets the rebuilt carrier.
  std::unordered_multimap<ObjectId, ObjectId> branches;
  for (const SavedBackboneSpanBinding& binding : authoritative_.backbone.span_bindings) {
    const SpanLayoutRulesView rules = runtime_.cache_state.span_layout_cache.rules_view(binding.span_id);
    if (!rules.has_rule()) {
      continue;
    }
    for (const auto* side : {&rules.rule->start, &rules.rule->end}) {
      const auto& ref = side->source_projection;
      if (!ref.valid()) continue;
      if (const auto* source = generation::backbone::source_span_binding_for(*this, ref)) {
        branches.emplace(source->span_id, binding.span_id);
      }
    }
  }
  for (std::size_t i = 0; i < plan.affected.spans.size(); ++i) {
    const auto [first, last] = branches.equal_range(plan.affected.spans[i]);
    for (auto it = first; it != last; ++it) {
      add_unique_id(plan.affected.spans, it->second);
      if (plan.kind == UpdateKind::kReshape) plan.kind = UpdateKind::kReposition;
    }
  }

  std::sort(plan.affected.poles.begin(), plan.affected.poles.end());
  std::sort(plan.affected.ports.begin(), plan.affected.ports.end());
  std::sort(plan.affected.spans.begin(), plan.affected.spans.end());
  std::sort(plan.affected.edges.begin(), plan.affected.edges.end());
  for (ObjectId span_id : plan.affected.spans) {
    if (authoritative_.edit_state.spans.find(span_id) == nullptr) {
      out.error = "backbone internal: backbone update: affected span not found";
      return out;
    }
    if (plan.kind == UpdateKind::kReposition &&
        !runtime_.cache_state.span_layout_cache.rules_view(span_id).has_rule()) {
      out.error = "backbone internal: backbone update: affected span rules not found";
      return out;
    }
    if ((plan.kind == UpdateKind::kReshape || plan.kind == UpdateKind::kRedraw) &&
        !runtime_.cache_state.span_layout_cache.layout_view(span_id).has_layout()) {
      out.error = "backbone internal: backbone update: affected span layout not found";
      return out;
    }
    if (plan.kind == UpdateKind::kRedraw && find_curve_cache(span_id) == nullptr) {
      out.error = "backbone internal: backbone update: affected span curve not found";
      return out;
    }
  }
  plan.plan_ms +=
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  out.value = std::move(plan);
  out.ok = true;
  return out;
}

CoreState CoreState::lend_derived_state() {
  const auto started = std::chrono::steady_clock::now();
  CoreState trial;
  if (rehearsing_) {
    // A rehearsal already works on its own copy of the world and is thrown away
    // whole, so the edit inside it borrows that copy instead of copying again.
    trial.identity_ = std::move(identity_);
    trial.authoritative_ = std::move(authoritative_);
    trial.session_ = std::move(session_);
    trial.debug_ = std::move(debug_);
    trial.runtime_.span_runtime_states = std::move(runtime_.span_runtime_states);
    trial.borrowed_world_ = true;
  } else {
    trial.identity_ = identity_;
    trial.authoritative_ = authoritative_;
    trial.session_ = session_;
    trial.debug_ = debug_;
    trial.runtime_.span_runtime_states = runtime_.span_runtime_states;
  }
  trial.runtime_.connection_index = std::move(runtime_.connection_index);
  trial.runtime_.relation_index = std::move(runtime_.relation_index);
  trial.runtime_.backbone_index = std::move(runtime_.backbone_index);
  trial.runtime_.cache_state = std::move(runtime_.cache_state);
  trial.runtime_.visual_part_update = std::move(runtime_.visual_part_update);
  // A rehearsal's record of what to put back follows what it covers.
  trial.rehearsing_ = rehearsing_;
  trial.cache_rollback_ = std::move(cache_rollback_);
  cache_rollback_.reset();
  trial.index_rollback_ = std::move(index_rollback_);
  index_rollback_.reset();
  // This is the only copy of the world an edit makes, so its cost is left where
  // the generation timing can report it.
  trial.debug_.last_generation_timing.state_copy_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  return trial;
}

void CoreState::take_derived_state_back(CoreState& trial, bool trial_drew_an_edit) {
  if (trial.borrowed_world_) {
    // The trial worked this state's own world: what it wrote stands here, and a
    // rehearsal being thrown away whole is what undoes it.
    identity_ = std::move(trial.identity_);
    authoritative_ = std::move(trial.authoritative_);
    session_ = std::move(trial.session_);
    debug_ = std::move(trial.debug_);
    runtime_.span_runtime_states = std::move(trial.runtime_.span_runtime_states);
    trial.borrowed_world_ = false;
  }
  runtime_.cache_state = std::move(trial.runtime_.cache_state);
  runtime_.visual_part_update = std::move(trial.runtime_.visual_part_update);
  cache_rollback_ = std::move(trial.cache_rollback_);
  trial.cache_rollback_.reset();
  if (rehearsing_) begin_cache_rollback();
  if (trial_drew_an_edit) {
    // The trial drew an edit this state never took, so its derived outputs are
    // read again from what it kept.
    rebuild_indexes();
    rebuild_from_authoritative();
    return;
  }
  // The trial worked the world it was lent, so the indexes follow what it tried
  // rather than what stands here: either it kept what it overwrote, or they are
  // read back out of this state.
  if (trial.undo_index_rollback()) {
    runtime_.connection_index = std::move(trial.runtime_.connection_index);
    runtime_.relation_index = std::move(trial.runtime_.relation_index);
    runtime_.backbone_index = std::move(trial.runtime_.backbone_index);
    if (rehearsing_) begin_index_rollback();
    return;
  }
  rebuild_indexes();
  if (rehearsing_) begin_index_rollback();
}

CoreStateRehearsal::CoreStateRehearsal(CoreState& owner)
    : owner_(owner), trial_(owner.lend_derived_state()) {
  trial_.rehearsing_ = true;
  trial_.begin_cache_rollback();
  trial_.begin_index_rollback();
}

CoreStateRehearsal::~CoreStateRehearsal() noexcept {
  trial_.undo_cache_rollback();
  owner_.take_derived_state_back(trial_, false);
}

void CoreState::publish_trial_state(CoreState& trial) {
  cache_rollback_ = std::move(trial.cache_rollback_);
  trial.cache_rollback_.reset();
  index_rollback_ = std::move(trial.index_rollback_);
  trial.index_rollback_.reset();
  identity_ = std::move(trial.identity_);
  authoritative_ = std::move(trial.authoritative_);
  runtime_ = std::move(trial.runtime_);
  session_ = std::move(trial.session_);
  debug_ = std::move(trial.debug_);
}

void CoreState::begin_index_rollback() {
  if (index_rollback_.has_value()) {
    return;
  }
  index_rollback_.emplace();
}

bool CoreState::undo_index_rollback() {
  if (!index_rollback_.has_value()) {
    return false;
  }
  IndexRollback record = std::move(*index_rollback_);
  index_rollback_.reset();
  if (record.broken) {
    return false;
  }
  for (auto step = record.steps.rbegin(); step != record.steps.rend(); ++step) {
    (*step)(runtime_.relation_index, runtime_.connection_index, runtime_.backbone_index);
  }
  return true;
}

void CoreState::begin_cache_rollback() {
  // A rehearsal starts the record before the edit does, and what it already
  // keeps is what the whole run has to put back.
  if (cache_rollback_.has_value()) return;
  cache_rollback_.emplace();
  cache_rollback_->found_update = runtime_.visual_part_update;
}

void CoreState::record_span_caches(ObjectId span_id) {
  if (!cache_rollback_.has_value() || span_id == kInvalidObjectId) {
    return;
  }
  // Only the first touch is kept: that is the value the edit found.
  if (cache_rollback_->spans.contains(span_id)) {
    return;
  }
  const CacheState& caches = runtime_.cache_state;
  CacheRollback::SpanEntries entries{};
  if (const auto it = caches.span_layout_cache.records_by_span.find(span_id);
      it != caches.span_layout_cache.records_by_span.end()) {
    entries.layout = it->second;
  }
  if (const auto it = caches.curve_cache.by_span.find(span_id);
      it != caches.curve_cache.by_span.end()) {
    entries.curve = it->second;
  }
  if (const auto it = caches.bounds_cache.by_span.find(span_id);
      it != caches.bounds_cache.by_span.end()) {
    entries.bounds = it->second;
  }
  if (const auto it = caches.visual_cache.by_span.find(span_id);
      it != caches.visual_cache.by_span.end()) {
    entries.visual = it->second;
  }
  if (const auto it = caches.render_cache.by_span.find(span_id);
      it != caches.render_cache.by_span.end()) {
    entries.render = it->second;
  }
  cache_rollback_->spans.emplace(span_id, std::move(entries));
}

void CoreState::record_support_groups() {
  if (!cache_rollback_.has_value() || cache_rollback_->support_groups.has_value()) {
    return;
  }
  cache_rollback_->support_groups = runtime_.cache_state.span_layout_cache.support_groups;
}

void CoreState::record_visual_parts(const std::unordered_set<ObjectId>& changed_spans,
                                    const std::unordered_set<ObjectId>& affected_nodes) {
  if (!cache_rollback_.has_value()) {
    return;
  }
  CacheRollback::VisualPartStep step{};
  step.changed_spans = changed_spans;
  step.affected_nodes = affected_nodes;
  if (changed_spans.empty() && affected_nodes.empty()) {
    // The caller replaces the whole cache, so take what is there.
    step.share = std::move(runtime_.cache_state.visual_curve_part_cache);
    runtime_.cache_state.visual_curve_part_cache = {};
  } else {
    step.share = generation::backbone::visual_parts_share(
        &runtime_.cache_state.visual_curve_part_cache, changed_spans, affected_nodes);
  }
  cache_rollback_->visual_parts.push_back(std::move(step));
}

void CoreState::record_model_instances(const std::unordered_set<ObjectId>& pole_ids) {
  if (!cache_rollback_.has_value()) {
    return;
  }
  CacheRollback::ModelStep step{};
  step.pole_ids = pole_ids;
  VisualModelInstanceCache& held = runtime_.cache_state.visual_model_instance_cache;
  if (pole_ids.empty()) {
    step.share = std::move(held);
    held = {};
  } else {
    step.share.instances = held.copy_poles(pole_ids);
    for (ObjectId pole_id : pole_ids) {
      if (const auto it = held.pole_decorations.find(pole_id); it != held.pole_decorations.end()) {
        step.share.pole_decorations.emplace(pole_id, it->second);
      }
    }
  }
  cache_rollback_->models.push_back(std::move(step));
}

void CoreState::undo_cache_rollback() {
  if (!cache_rollback_.has_value()) {
    return;
  }
  CacheRollback record = std::move(*cache_rollback_);
  cache_rollback_.reset();
  CacheState& caches = runtime_.cache_state;
  runtime_.visual_part_update = std::move(record.found_update);
  for (auto step = record.models.rbegin(); step != record.models.rend(); ++step) {
    if (step->pole_ids.empty()) {
      caches.visual_model_instance_cache = std::move(step->share);
      continue;
    }
    caches.visual_model_instance_cache.replace_poles(step->pole_ids, std::move(step->share));
  }
  for (auto step = record.visual_parts.rbegin(); step != record.visual_parts.rend(); ++step) {
    if (step->changed_spans.empty() && step->affected_nodes.empty()) {
      caches.visual_curve_part_cache = std::move(step->share);
      continue;
    }
    generation::backbone::replace_affected_visual_parts(&caches.visual_curve_part_cache,
                                                        step->changed_spans,
                                                        step->affected_nodes,
                                                        std::move(step->share));
  }
  if (record.support_groups.has_value()) {
    caches.span_layout_cache.support_groups = std::move(*record.support_groups);
  }
  for (auto& [span_id, entries] : record.spans) {
    const auto put_back = [&](auto& by_span, auto& saved) {
      if (saved.has_value()) {
        by_span[span_id] = std::move(*saved);
      } else {
        by_span.erase(span_id);
      }
    };
    put_back(caches.span_layout_cache.records_by_span, entries.layout);
    put_back(caches.curve_cache.by_span, entries.curve);
    put_back(caches.bounds_cache.by_span, entries.bounds);
    put_back(caches.visual_cache.by_span, entries.visual);
    put_back(caches.render_cache.by_span, entries.render);
  }
}

void CoreState::cache_span_layout(SpanLayoutEntry layout) {
  record_span_caches(layout.span_id);
  runtime_.cache_state.span_layout_cache.store_layout(std::move(layout));
}

void CoreState::cache_span_curve(ObjectId span_id, DetailCurve detail) {
  record_span_caches(span_id);
  if (span_id == kInvalidObjectId || detail.sample_points.size() < 2) {
    return;
  }
  CurveCacheEntry entry{};
  entry.detail = std::move(detail);
  entry.points = entry.detail.sample_points;
  const SpanRuntimeState* runtime = find_span_runtime_state(span_id);
  entry.source_version = (runtime == nullptr) ? 0 : runtime->data_version;
  runtime_.cache_state.curve_cache.by_span[span_id] = std::move(entry);
}

void CoreState::cache_span_bounds(ObjectId span_id, BoundsCacheEntry bounds) {
  record_span_caches(span_id);
  if (span_id == kInvalidObjectId) {
    return;
  }
  const SpanRuntimeState* runtime = find_span_runtime_state(span_id);
  bounds.source_version = (runtime == nullptr) ? 0 : runtime->data_version;
  runtime_.cache_state.bounds_cache.by_span[span_id] = std::move(bounds);
}

void CoreState::cache_span_visual(ObjectId span_id, SpanVisualCacheEntry visual) {
  record_span_caches(span_id);
  if (span_id == kInvalidObjectId) {
    return;
  }
  const SpanRuntimeState* runtime = find_span_runtime_state(span_id);
  visual.source_version = (runtime == nullptr) ? 0 : runtime->data_version;
  runtime_.cache_state.visual_cache.by_span[span_id] = std::move(visual);
}

void CoreState::cache_span_render(ObjectId span_id, SpanRenderCacheEntry render) {
  record_span_caches(span_id);
  if (span_id == kInvalidObjectId) {
    return;
  }
  const SpanRuntimeState* runtime = find_span_runtime_state(span_id);
  render.source_version = (runtime == nullptr) ? 0 : runtime->data_version;
  runtime_.cache_state.render_cache.by_span[span_id] = std::move(render);
}

void CoreState::cache_visual_curve_parts(VisualCurvePartCache visual_curves) {
  record_visual_parts({}, {});
  runtime_.redrawn_spans.clear();
  runtime_.visual_part_update = {};
  runtime_.visual_part_update.whole_cache = true;
  runtime_.visual_part_update.whole_models = true;
  runtime_.cache_state.visual_curve_part_cache = std::move(visual_curves);
}

void CoreState::cache_visual_model_instances(VisualModelInstanceCache model_instances) {
  record_model_instances({});
  runtime_.visual_part_update.whole_models = true;
  runtime_.cache_state.visual_model_instance_cache = std::move(model_instances);
}

void CoreState::merge_visual_curve_parts(const std::unordered_set<ObjectId>& changed_spans,
                                         const std::unordered_set<ObjectId>& affected_nodes,
                                         VisualCurvePartCache parts) {
  runtime_.redrawn_spans.insert(changed_spans.begin(), changed_spans.end());
  // What the edit replaces is what puts it back, so the world is read once.
  CacheRollback::VisualPartStep step{};
  const bool rolling_back = cache_rollback_.has_value();
  if (rolling_back) {
    step.changed_spans = changed_spans;
    step.affected_nodes = affected_nodes;
  }
  generation::backbone::replace_affected_visual_parts(
      &runtime_.cache_state.visual_curve_part_cache, changed_spans, affected_nodes,
      std::move(parts), &runtime_.visual_part_update, rolling_back ? &step.share : nullptr);
  if (rolling_back) {
    cache_rollback_->visual_parts.push_back(std::move(step));
  }
}

VisualPartUpdate CoreState::take_visual_part_update() {
  VisualPartUpdate taken = std::move(runtime_.visual_part_update);
  runtime_.redrawn_spans.clear();
  runtime_.visual_part_update = {};
  return taken;
}

void CoreState::cache_visual_model_instances_for_poles(
    const std::unordered_set<ObjectId>& pole_ids, VisualModelInstanceCache model_instances) {
  if (pole_ids.empty()) {
    cache_visual_model_instances(std::move(model_instances));
    return;
  }
  // What the edit takes out is what the viewer drops and what puts the edit
  // back, found by pole rather than by reading every fitting in the world.
  VisualModelInstanceCache& held = runtime_.cache_state.visual_model_instance_cache;
  VisualPartUpdate& update = runtime_.visual_part_update;
  CacheRollback::ModelStep step{};
  const bool rolling_back = cache_rollback_.has_value();
  if (rolling_back) step.pole_ids = pole_ids;
  for (VisualModelInstance& instance : held.take_poles(pole_ids)) {
    update.models_removed.push_back(instance.stable_key);
    if (rolling_back) step.share.instances.push_back(std::move(instance));
  }
  for (ObjectId pole_id : pole_ids) {
    const auto it = held.pole_decorations.find(pole_id);
    if (it == held.pole_decorations.end()) continue;
    if (rolling_back) step.share.pole_decorations.emplace(pole_id, it->second);
    held.pole_decorations.erase(it);
  }
  for (const VisualModelInstance& instance : model_instances.instances) {
    update.models_added.push_back(instance);
  }
  if (!model_instances.instances.empty()) {
    for (VisualModelInstance& instance : model_instances.instances) held.add(std::move(instance));
    held.ordered = false;
  }
  for (auto& [pole_id, decoration] : model_instances.pole_decorations) {
    held.pole_decorations[pole_id] = decoration;
  }
  if (rolling_back) cache_rollback_->models.push_back(std::move(step));
}

void VisualModelInstanceCache::add(VisualModelInstance instance) {
  instances.push_back(std::move(instance));
  if (indexed) instances_by_pole[instances.back().owner_pole_id].push_back(instances.size() - 1);
}

std::vector<std::size_t> model_instance_slots(VisualModelInstanceCache& cache,
                                              const std::unordered_set<ObjectId>& pole_ids) {
  if (!cache.indexed) {
    cache.instances_by_pole.clear();
    for (std::size_t slot = 0; slot < cache.instances.size(); ++slot) {
      cache.instances_by_pole[cache.instances[slot].owner_pole_id].push_back(slot);
    }
    cache.indexed = true;
  }
  std::vector<std::size_t> slots{};
  for (ObjectId pole_id : pole_ids) {
    const auto held = cache.instances_by_pole.find(pole_id);
    if (held == cache.instances_by_pole.end()) continue;
    slots.insert(slots.end(), held->second.begin(), held->second.end());
  }
  std::sort(slots.begin(), slots.end());
  return slots;
}

std::vector<VisualModelInstance> VisualModelInstanceCache::copy_poles(
    const std::unordered_set<ObjectId>& pole_ids) {
  std::vector<VisualModelInstance> out{};
  for (std::size_t slot : model_instance_slots(*this, pole_ids)) out.push_back(instances[slot]);
  return out;
}

// Highest slot first, so what moves into a freed slot is always one that stays.
std::vector<VisualModelInstance> VisualModelInstanceCache::take_poles(
    const std::unordered_set<ObjectId>& pole_ids) {
  const std::vector<std::size_t> slots = model_instance_slots(*this, pole_ids);
  std::vector<VisualModelInstance> out{};
  for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
    const std::size_t slot = *it;
    std::erase(instances_by_pole[instances[slot].owner_pole_id], slot);
    out.push_back(std::move(instances[slot]));
    const std::size_t last = instances.size() - 1;
    if (slot != last) {
      instances[slot] = std::move(instances[last]);
      for (std::size_t& held : instances_by_pole[instances[slot].owner_pole_id]) {
        if (held == last) held = slot;
      }
      // What moved up came from the end, so the list no longer reads in order.
      ordered = false;
    }
    instances.pop_back();
  }
  return out;
}

void VisualModelInstanceCache::order() {
  if (ordered) {
    return;
  }
  std::sort(instances.begin(), instances.end(),
            [](const VisualModelInstance& a, const VisualModelInstance& b) {
              return a.stable_key < b.stable_key;
            });
  indexed = false;
  ordered = true;
}

void VisualModelInstanceCache::replace_poles(const std::unordered_set<ObjectId>& pole_ids,
                                             VisualModelInstanceCache replacement) {
  take_poles(pole_ids);
  if (!replacement.instances.empty()) {
    for (VisualModelInstance& instance : replacement.instances) add(std::move(instance));
    ordered = false;
  }
  for (ObjectId pole_id : pole_ids) {
    pole_decorations.erase(pole_id);
  }
  for (auto& [pole_id, decoration] : replacement.pole_decorations) {
    pole_decorations[pole_id] = decoration;
  }
}

void CoreState::cache_span_rules(const SpanLayoutRules& rules) {
  for (const SpanLayoutRule& rule : rules.spans) {
    record_span_caches(rule.span_id);
  }
  runtime_.cache_state.span_layout_cache.store_rules(rules);
}

void CoreState::remove_span_from_caches(ObjectId span_id) {
  record_span_caches(span_id);
  record_visual_parts({span_id}, {});
  runtime_.cache_state.curve_cache.by_span.erase(span_id);
  runtime_.cache_state.bounds_cache.by_span.erase(span_id);
  runtime_.cache_state.span_layout_cache.erase_record(span_id);
  runtime_.cache_state.visual_cache.by_span.erase(span_id);
  runtime_.cache_state.render_cache.by_span.erase(span_id);
  generation::backbone::drop_span_visual_parts(&runtime_.cache_state.visual_curve_part_cache,
                                               span_id, &runtime_.visual_part_update);
}

EditResult<bool> CoreState::merge_cached_span_outputs_from(
    const CoreState& source, ObjectId span_id) {
  EditResult<bool> out{};
  record_span_caches(span_id);
  const auto layout_it =
      source.runtime_.cache_state.span_layout_cache.records_by_span.find(span_id);
  const auto curve_it =
      source.runtime_.cache_state.curve_cache.by_span.find(span_id);
  const auto bounds_it =
      source.runtime_.cache_state.bounds_cache.by_span.find(span_id);
  const auto visual_it =
      source.runtime_.cache_state.visual_cache.by_span.find(span_id);
  const auto render_it =
      source.runtime_.cache_state.render_cache.by_span.find(span_id);
  if (layout_it ==
          source.runtime_.cache_state.span_layout_cache.records_by_span.end() ||
      curve_it == source.runtime_.cache_state.curve_cache.by_span.end() ||
      bounds_it == source.runtime_.cache_state.bounds_cache.by_span.end() ||
      visual_it == source.runtime_.cache_state.visual_cache.by_span.end() ||
      render_it == source.runtime_.cache_state.render_cache.by_span.end()) {
    out.error =
        "backbone internal: authoritative deserialization: span " +
        std::to_string(span_id) + " outputs are incomplete";
    return out;
  }
  runtime_.cache_state.span_layout_cache.records_by_span[span_id] =
      layout_it->second;
  runtime_.cache_state.curve_cache.by_span[span_id] = curve_it->second;
  runtime_.cache_state.bounds_cache.by_span[span_id] = bounds_it->second;
  runtime_.cache_state.visual_cache.by_span[span_id] = visual_it->second;
  runtime_.cache_state.render_cache.by_span[span_id] = render_it->second;
  out.ok = true;
  out.value = true;
  return out;
}

void CoreState::merge_cached_support_groups_from(const CoreState& source) {
  for (const auto& [key, decision] :
       source.runtime_.cache_state.span_layout_cache.support_groups.decision
           .by_key) {
    runtime_.cache_state.span_layout_cache.support_groups.decision.by_key[key] =
        decision;
  }
  for (const auto& [key, placement] :
       source.runtime_.cache_state.span_layout_cache.support_groups.placement
           .by_key) {
    runtime_.cache_state.span_layout_cache.support_groups.placement.by_key[key] =
        placement;
  }
}

} // namespace city::wire
