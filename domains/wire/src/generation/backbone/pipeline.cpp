#include "pipeline.hpp"

#include "../../collection_utils.hpp"
#include "../../state/port_placement.hpp"
#include "../../support/instrumentation.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/coord_utils.hpp"

#include "curve_parts.hpp"
#include "derive_span_layout.hpp"
#include "emit_shared.hpp"
#include "model_assembly.hpp"
#include "out.hpp"
#include "route_support.hpp"
#include "row_representation.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace city::wire::generation::backbone {

namespace {

using detail::append_unique;

double elapsed_ms_since(std::chrono::steady_clock::time_point started) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
}

template <typename Fn>
auto timed(GenerationTiming* timing, double GenerationTiming::*field, Fn&& fn) {
  const auto started = std::chrono::steady_clock::now();
  auto result = fn();
  if (timing != nullptr) {
    timing->*field = elapsed_ms_since(started);
  }
  return result;
}

void write_route_result(EditResult<GenerateBundleFromPathResult>* out, ChangeSet&& change_set, topo&& made) {
  out->change_set = std::move(change_set);
  out->value.generated_pole_ids = made.new_poles;
  out->value.bundle_ids = made.bundles;
  out->value.bundle_id = made.bundles.empty() ? kInvalidObjectId : made.bundles.front();
  out->value.generated_span_ids.reserve(made.spans.size());
  for (const tspan& span : made.spans) {
    out->value.generated_span_ids.push_back(span.id);
  }
}

bool finite_vec3(const Vec3d& value) {
  return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

EditResult<bool> validate_backbone_spec_external_input(const BackboneSpec& spec) {
  EditResult<bool> out{};
  auto fail = [&](const char* field) {
    out.error = std::string("backbone invalid input: ") + field;
    return out;
  };

  if (!std::isfinite(spec.interval_m) || spec.interval_m < 0.0) {
    return fail("interval_m must be finite and >= 0");
  }
  for (const Vec3d& point : spec.path.polyline) {
    if (!finite_vec3(point)) {
      return fail("path polyline points must be finite");
    }
  }
  for (const BackboneInputSpec::NodeSpec& node_spec : spec.path.node_specs) {
    if (node_spec.has_tangent_hint && !finite_vec3(node_spec.tangent_hint)) {
      return fail("node tangent hints must be finite");
    }
  }
  if (!std::isfinite(spec.constraints.avoid_radius_m) || spec.constraints.avoid_radius_m < 0.0) {
    return fail("avoid_radius_m must be finite and >= 0");
  }
  if (!std::isfinite(spec.constraints.lateral_offset_m)) {
    return fail("lateral_offset_m must be finite");
  }
  for (const Vec3d& point : spec.constraints.avoid_points) {
    if (!finite_vec3(point)) {
      return fail("avoid points must be finite");
    }
  }
  if (!std::isfinite(spec.pole_placement.max_tilt_deg) || spec.pole_placement.max_tilt_deg < 0.0) {
    return fail("max_tilt_deg must be finite and >= 0");
  }
  for (const BackboneBundleSpec& bundle : spec.bundles) {
    if (!std::isfinite(bundle.height_m) || !std::isfinite(bundle.lateral_m) ||
        !std::isfinite(bundle.spacing_m) || bundle.spacing_m < 0.0) {
      return fail("bundle placement values must be finite and spacing >= 0");
    }
  }

  out.ok = true;
  out.value = true;
  return out;
}

std::string bundle_label(const CoreState& state, BundleTemplateId template_id) {
  const auto found = state.view().bundle_templates().find(template_id);
  if (found == state.view().bundle_templates().end()) {
    return "that line type";
  }
  switch (found->second.category) {
    case ConnectionCategory::kHighVoltage: return "a high voltage line";
    case ConnectionCategory::kLowVoltage: return "a low voltage line";
    case ConnectionCategory::kCommunication: return "a communication line";
    case ConnectionCategory::kOptical: return "an optical line";
    case ConnectionCategory::kDrop: return "a drop line";
  }
  return "that line type";
}

// A line on a branch, as far as finding what it taps goes.
struct branch_line {
  ObjectId bundle = kInvalidObjectId;
  BundleTemplateId kind = kInvalidBundleTemplateId;
  double height_m = 0.0;
};

struct branch_lines {
  std::vector<branch_line> all{};
  std::size_t which = 0;
};

branch_line drawn_line(const BackboneBundleSpec& spec) {
  return {spec.existing_bundle_id != kInvalidObjectId ? spec.existing_bundle_id : spec.source_bundle_id,
          spec.bundle_template_id, spec.placement_explicit ? spec.height_m : 0.0};
}

branch_lines saved_branch_lines(const CoreView& view, ObjectId edge_id, ObjectId line_id) {
  branch_lines out{};
  const auto held = view.backbone_index().edge_bundles.find(edge_id);
  if (held == view.backbone_index().edge_bundles.end()) return out;
  for (const ObjectId id : held->second) {
    const SavedBackboneEdgeBundle* line = view.backbone_edge_bundle(id);
    const Bundle* bundle = line == nullptr ? nullptr : view.bundles().find(line->bundle_id);
    if (id == line_id) out.which = out.all.size();
    out.all.push_back(bundle == nullptr ? branch_line{}
                                        : branch_line{bundle->id, bundle->bundle_template_id,
                                                      bundle->placement_explicit ? bundle->height_m : 0.0});
  }
  return out;
}

// Lines of one kind on the source edge that no line of the branch runs on from.
std::vector<std::pair<double, ObjectId>> free_source_lines(const CoreView& view, ObjectId source_edge_id,
                                                           BundleTemplateId kind,
                                                           const std::vector<branch_line>& branch) {
  std::vector<std::pair<double, ObjectId>> out{};
  const auto held = view.backbone_index().edge_bundles.find(source_edge_id);
  if (held == view.backbone_index().edge_bundles.end()) return out;
  for (const ObjectId id : held->second) {
    const SavedBackboneEdgeBundle* line = view.backbone_edge_bundle(id);
    const Bundle* bundle = line == nullptr ? nullptr : view.bundles().find(line->bundle_id);
    if (bundle == nullptr || bundle->bundle_template_id != kind ||
        std::ranges::find(branch, bundle->id, &branch_line::bundle) != branch.end()) {
      continue;
    }
    out.emplace_back(bundle->placement_explicit ? bundle->height_m : 0.0, id);
  }
  std::ranges::sort(out);
  return out;
}

ObjectId own_line_on(const CoreView& view, ObjectId source_edge_id, ObjectId bundle_id) {
  const auto& own = view.backbone_index().edge_bundle_by_edge_and_bundle;
  const auto found = own.find(BackboneEdgeBundleKey{source_edge_id, bundle_id});
  return bundle_id == kInvalidObjectId || found == own.end() ? kInvalidObjectId : found->second;
}

// Both stacks are taken from the bottom up, so the branch spreads over the lines
// it taps and no two of its lines swap places on the way there.
ObjectId tapped_line(const CoreView& view, ObjectId source_edge_id, const branch_lines& branch) {
  if (branch.which >= branch.all.size()) return kInvalidObjectId;
  const branch_line& line = branch.all[branch.which];
  if (const ObjectId own = own_line_on(view, source_edge_id, line.bundle); own != kInvalidObjectId) return own;
  auto lines = free_source_lines(view, source_edge_id, line.kind, branch.all);
  if (lines.empty()) lines = free_source_lines(view, source_edge_id, line.kind, {});
  if (lines.empty()) return kInvalidObjectId;
  std::size_t below = 0;
  std::size_t count = 0;
  for (std::size_t other = 0; other < branch.all.size(); ++other) {
    const branch_line& beside = branch.all[other];
    if (beside.kind != line.kind || own_line_on(view, source_edge_id, beside.bundle) != kInvalidObjectId) continue;
    ++count;
    if (std::pair(beside.height_m, other) < std::pair(line.height_m, branch.which)) ++below;
  }
  return lines[(2 * below + 1) * lines.size() / (2 * count)].second;
}

} // namespace

EditResult<GenerateBundleFromPathResult> pipeline::build(build_input input) {
  // 今回の生成範囲をpipelineの作業状態へ取り込み、authoritative topologyの生成を開始する。
  const auto total_started = std::chrono::steady_clock::now();
  g_ = std::move(input.made);
  active_bundle_indices_ = std::move(input.active_bundle_indices);
  local_by_input_ = std::move(input.local_by_input);
  saved_node_by_input_.clear();
  row_continuity_input_ =
      std::move(input.row_continuity_constraints);

  EditResult<GenerateBundleFromPathResult> out{};
  GenerationTiming* timing = input.timing == nullptr ? &out.value.timing : input.timing;
  if (input.retired_bundle_id != kInvalidObjectId) {
    route retired{};
    retired.active = true;
    retired.retired_bundle_id = input.retired_bundle_id;
    retired.retired_edge_bundle_ids = std::move(input.retired_edge_bundle_ids);
    retired.scope_edge_bundle_ids = retired.retired_edge_bundle_ids;
    const EditResult<bool> checked = check_bundle_retirement(retired);
    if (!checked.ok) {
      out.error = checked.error;
      return out;
    }
    retire_untouched(&retired);
    write_route_result(&out, std::move(retired.change_set),
                       std::move(retired.made));
    out.ok = true;
    return out;
  }
  EditResult<route> made = emit_route(timing);
  if (!made.ok) {
    out.error = made.error;
    return out;
  }
  if (!made.value.active) {
    out.ok = true;
    return out;
  }

  const auto finish_started = std::chrono::steady_clock::now();
  // Spanが確定した後で、各endpointに必要な既定Attachmentを揃える。
  for (const tspan& span : made.value.made.spans) {
    const EditResult<bool> attachments = state_.ensure_default_endpoint_attachments_for_span(span.id);
    if (!attachments.ok) {
      out.error = attachments.error;
      return out;
    }
    append_unique(made.value.change_set.created_ids, attachments.change_set.created_ids);
    append_unique(made.value.change_set.updated_ids, attachments.change_set.updated_ids);
    append_unique(made.value.change_set.deleted_ids, attachments.change_set.deleted_ids);
  }

  double finish_ms = elapsed_ms_since(finish_started);
  // authoritative relationを入力としてlayout以降のderived cacheを一方向に再構築する。
  EditResult<bool> derived = save_derived(made.value, timing);
  if (!derived.ok) {
    out.error = derived.error;
    return out;
  }
  const auto rest_started = std::chrono::steady_clock::now();
  // 既存Spanを再利用した場合は、生成済みruleを保ったまま通常のreposition経路へ合流させる。
  std::vector<ObjectId> touched_existing_spans{};
  const auto was_created = [&](ObjectId id) {
    return std::find(made.value.change_set.created_ids.begin(),
                     made.value.change_set.created_ids.end(), id) !=
           made.value.change_set.created_ids.end();
  };
  for (ObjectId id : made.value.change_set.updated_ids) {
    if (state_.view().spans().find(id) == nullptr || was_created(id) ||
        !state_.span_layout_rules(id).has_rule()) {
      continue;
    }
    CoreState::add_unique_id(touched_existing_spans, id);
  }
  if (!touched_existing_spans.empty()) {
    UpdatePlan update{};
    update.kind = UpdateKind::kReposition;
    update.affected.spans = std::move(touched_existing_spans);
    EditResult<bool> updated = state_.execute_update_plan(update);
    if (!updated.ok) {
      out.error = updated.error;
      return out;
    }
  }
  // scope regenerationでは今回触れなかった旧要素を退役させてから、呼び出し側へ結果を返す。
  if (input.retire_untouched) retire_untouched(&made.value);
  EditResult<bool> refreshed =
      state_.refresh_model_instances_for_poles(made.value.retired_pole_ids);
  if (!refreshed.ok) {
    out.error = refreshed.error;
    return out;
  }
  write_route_result(&out, std::move(made.value.change_set), std::move(made.value.made));
  out.value.generated_node_ids = saved_node_by_input_;
  finish_ms += elapsed_ms_since(rest_started);
  if (timing != nullptr) timing->finish_ms = finish_ms;
  if (timing != nullptr) {
    timing->total_ms = elapsed_ms_since(total_started);
    state_.debug_.last_generation_timing = *timing;
  }
  out.ok = true;
  return out;
}

pipeline::build_input pipeline::build_input_from_spec() const {
  build_input input{};
  input.made = g_;
  input.active_bundle_indices = active_bundle_indices_;
  input.local_by_input = local_by_input_;
  return input;
}

pipeline::build_input pipeline::build_input_from_saved_scope(
    graph made_graph, std::vector<std::size_t> active_bundle_indices, bool retire_untouched,
    std::optional<std::vector<row_continuity_constraint>>
        row_continuity_constraints) const {
  build_input input{};
  input.made = std::move(made_graph);
  input.active_bundle_indices = std::move(active_bundle_indices);
  input.retire_untouched = retire_untouched;
  input.row_continuity_constraints =
      std::move(row_continuity_constraints);
  return input;
}

pipeline::build_input pipeline::build_input_for_bundle_retirement(
    ObjectId bundle_id, std::vector<ObjectId> edge_bundle_ids) const {
  build_input input{};
  input.retired_bundle_id = bundle_id;
  input.retired_edge_bundle_ids = std::move(edge_bundle_ids);
  return input;
}

EditResult<bool> pipeline::check_bundle_retirement(const route& retired) const {
  auto reject = [](std::string reason) {
    EditResult<bool> out{};
    out.error = "backbone unsupported: " + std::move(reason);
    return out;
  };
  if (state_.view().bundles().find(retired.retired_bundle_id) == nullptr) {
    return reject("exact Bundle retirement target is missing");
  }

  std::unordered_set<ObjectId> retired_edge_bundle_ids(
      retired.retired_edge_bundle_ids.begin(),
      retired.retired_edge_bundle_ids.end());
  const BackboneIndex& index = state_.view().backbone_index();
  for (ObjectId retired_id : retired.retired_edge_bundle_ids) {
    const SavedBackboneEdgeBundle* retired_line = state_.view().backbone_edge_bundle(retired_id);
    const SavedBackboneEdge* source =
        retired_line == nullptr ? nullptr : state_.view().backbone_edge(retired_line->edge_id);
    if (source == nullptr) continue;
    for (const SavedBackboneNode* tapped :
         state_.view().backbone_nodes_on_source_edge(source->node_a, source->node_b)) {
      const auto branches = index.node_edges.find(tapped->node_id);
      if (branches == index.node_edges.end()) continue;
      for (ObjectId branch_edge : branches->second) {
        const auto lines = index.edge_bundles.find(branch_edge);
        if (lines == index.edge_bundles.end()) continue;
        for (ObjectId line_id : lines->second) {
          const SavedBackboneEdgeBundle* line = state_.view().backbone_edge_bundle(line_id);
          const Bundle* branch_bundle = line == nullptr || retired_edge_bundle_ids.contains(line_id)
                                            ? nullptr
                                            : state_.view().bundles().find(line->bundle_id);
          if (branch_bundle == nullptr) continue;
          if (tapped_line(state_.view(), source->edge_id, saved_branch_lines(state_.view(), branch_edge, line_id)) ==
              retired_id) {
            return reject("exact Bundle retirement cannot discard a surviving source-edge dependency");
          }
        }
      }
    }
  }

  EditResult<bool> out{};
  out.ok = true;
  out.value = true;
  return out;
}

EditResult<pipeline::route> pipeline::emit_route(GenerationTiming* timing) {
  EditResult<route> out{};
  // graph上の各nodeで、連続するlinkと開放端をrowへ分類する。
  EditResult<pairs> ps = timed(timing, &GenerationTiming::pairs_ms, [&] { return make(g_); });
  if (!ps.ok) {
    out.error = ps.error;
    return out;
  }
  // stateを書き換える前に、pairingと既存authoritative relationの整合を検証する。
  EditResult<bool> duplicates = timed(timing, &GenerationTiming::preflight_ms, [&] { return check(ps.value); });
  if (!duplicates.ok) {
    out.error = duplicates.error;
    return out;
  }
  // 競合するrowに必要な上下配置とsupport groupの意図を決める。
  EditResult<intent> intents = timed(timing, &GenerationTiming::intent_ms, [&] { return make(ps.value); });
  if (!intents.ok) {
    out.error = intents.error;
    return out;
  }
  if (active_bundle_indices_.empty()) {
    out.value.ps = std::move(ps.value);
    out.ok = true;
    return out;
  }
  // open rowをpair rowへ昇格する場合に再利用するPort identityを、emit前に固定する。
  promotion_plan_.clear();
  EditResult<std::vector<PromotionPlanEntry>> promotions =
      timed(timing, &GenerationTiming::preflight_ms,
            [&] { return plan_promotions(ps.value); });
  if (!promotions.ok) {
    out.error = promotions.error;
    return out;
  }
  promotion_plan_ = std::move(promotions.value);

  // row intentを実際のsupport group配置へ変換する。
  EditResult<groups> placement =
      timed(timing, &GenerationTiming::support_groups_ms, [&] { return make(ps.value, intents.value); });
  if (!placement.ok) {
    out.error = placement.error;
    return out;
  }
  // Pole、Bundle、最終Port/frame、Spanの順でauthoritative objectを生成・更新する。
  EditResult<topo> made = timed(timing, &GenerationTiming::emit_ms, [&] {
    return emit(ps.value, placement.value);
  });
  if (!made.ok) {
    out.error = made.error;
    return out;
  }
  // 生成済みobjectをSavedBackboneGraphの正本identityへ結び付ける。
  EditResult<bool> graph_saved =
      timed(timing, &GenerationTiming::save_graph_ms,
            [&] { return save_graph(made.value, ps.value, placement.value,
                                    &made.change_set); });
  if (!graph_saved.ok) {
    out.error = graph_saved.error;
    return out;
  }

  out.value.active = true;
  out.value.change_set = std::move(made.change_set);
  out.value.ps = std::move(ps.value);
  out.value.placement = std::move(placement.value);
  out.value.made = std::move(made.value);
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::save_derived(const route& route, GenerationTiming* timing) {
  EditResult<bool> out{};
  // rules → layout → geometry → drawの順序を崩さず、全段階が成功してからcacheへ保存する。
  rules saved = timed(timing, &GenerationTiming::rules_ms, [&] {
    rules next = make(route.made, route.ps, route.placement);
    return next;
  });
  // Every rule this run derives has to find its own plan entry, so the scope is
  // read off the rules' ports rather than from looking their spans back up.
  ModelPoleScope pole_scope{};
  for (const SpanLayoutRule& rule : saved.data.spans) {
    for (ObjectId port_id : {rule.start.port_id, rule.end.port_id}) {
      const Port* port = state_.view().ports().find(port_id);
      if (port != nullptr && port->owner_pole_id != kInvalidObjectId) {
        pole_scope.insert(port->owner_pole_id);
      }
    }
  }
  for (ObjectId pole_id : route.made.poles) {
    if (pole_id != kInvalidObjectId) pole_scope.insert(pole_id);
  }
  EditResult<layout> placed =
      timed(timing, &GenerationTiming::layout_ms, [&] { return make(saved, pole_scope); });
  if (!placed.ok) {
    out.error = placed.error;
    return out;
  }
  // Models first: a drop wire that lands on a fitting reads where that fitting
  // ended up, so the stages below cannot draw against an older placement.
  const auto models_started = std::chrono::steady_clock::now();
  state_.cache_visual_model_instances_for_poles(pole_scope,
                                               std::move(placed.value.model_instances));
  const double t_models = elapsed_ms_since(models_started);
  EditResult<geom> shaped = timed(timing, &GenerationTiming::geom_ms, [&] { return make(placed.value); });
  if (!shaped.ok) {
    out.error = shaped.error;
    return out;
  }
  draw drawn = timed(timing, &GenerationTiming::draw_ms, [&] { return make(placed.value, shaped.value); });
  const auto cache_started = std::chrono::steady_clock::now();
  save(saved);
  save(std::move(placed.value));
  save(std::move(shaped.value));
  save(std::move(drawn));
  if (timing != nullptr) {
    timing->cache_ms = t_models + elapsed_ms_since(cache_started);
  }
  out.ok = true;
  out.value = true;
  return out;
}

namespace {

constexpr double kRadiansToDegrees = 57.2957795130823208768;

void add(ChangeSet& dst, const ChangeSet& src) {
  auto append = [](std::vector<ObjectId>& a, const std::vector<ObjectId>& b) {
    for (ObjectId id : b) {
      if (std::find(a.begin(), a.end(), id) == a.end()) {
        a.push_back(id);
      }
    }
  };
  append(dst.created_ids, src.created_ids);
  append(dst.updated_ids, src.updated_ids);
  append(dst.deleted_ids, src.deleted_ids);
}

bool contains_id(const std::vector<ObjectId>& ids, ObjectId id) {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

void erase_ids(std::vector<ObjectId>& ids, const std::vector<ObjectId>& removed) {
  ids.erase(std::remove_if(ids.begin(), ids.end(),
                           [&](ObjectId id) { return contains_id(removed, id); }),
            ids.end());
}

struct pole_pull {
  Vec3d dir{};
  std::size_t incident_count = 0;
};

pole_pull pull_for_node(const graph& made, std::size_t node_index) {
  pole_pull out{};
  if (node_index >= made.nodes.size()) {
    return out;
  }
  const Vec3d origin = made.nodes[node_index].pos;
  for (const link& edge : made.links) {
    std::size_t other = bad;
    if (edge.a == node_index) {
      other = edge.b;
    } else if (edge.b == node_index) {
      other = edge.a;
    }
    if (other == bad || other >= made.nodes.size()) {
      continue;
    }
    Vec3d dir = made.nodes[other].pos - origin;
    dir.z = 0.0;
    if (!NormalizeXY(&dir)) {
      continue;
    }
    out.dir = out.dir + dir;
    ++out.incident_count;
  }
  return out;
}

ObjectId saved_node_id_for(const CoreState& state, ObjectId node_or_pole_id) {
  if (node_or_pole_id == kInvalidObjectId) {
    return kInvalidObjectId;
  }
  if (const SavedBackboneNode* saved = state.view().backbone_node(node_or_pole_id); saved != nullptr) {
    return saved->node_id;
  }
  if (const SavedBackboneNode* saved = state.view().backbone_node_for_pole(node_or_pole_id); saved != nullptr) {
    return saved->node_id;
  }
  return kInvalidObjectId;
}

bool saved_edge_is_live(const CoreState& state, ObjectId edge_id) {
  const auto bundles = state.view().backbone_index().edge_bundles.find(edge_id);
  return bundles != state.view().backbone_index().edge_bundles.end() &&
         !bundles->second.empty();
}

bool saved_node_has_live_incident(const CoreState& state, ObjectId node_id) {
  const auto incident = state.view().backbone_index().node_edges.find(node_id);
  return incident != state.view().backbone_index().node_edges.end() &&
         std::ranges::any_of(incident->second, [&](ObjectId edge_id) {
           return saved_edge_is_live(state, edge_id);
         });
}

std::size_t live_saved_incident_count(const CoreState& state,
                                      ObjectId node_id) {
  const auto incident = state.view().backbone_index().node_edges.find(node_id);
  if (incident == state.view().backbone_index().node_edges.end()) return 0;
  return static_cast<std::size_t>(std::ranges::count_if(
      incident->second, [&](ObjectId edge_id) {
        return saved_edge_is_live(state, edge_id);
      }));
}

const SavedBackboneNode* saved_source_node_for(const CoreState& state, const SupportNode& node) {
  if (!node.has_source_edge) {
    return nullptr;
  }
  const ObjectId source_a = saved_node_id_for(state, node.source_edge_node_a_id);
  const ObjectId source_b = saved_node_id_for(state, node.source_edge_node_b_id);
  if (source_a == kInvalidObjectId || source_b == kInvalidObjectId || source_a == source_b) {
    return nullptr;
  }
  const ObjectId lo = std::min(source_a, source_b);
  const ObjectId hi = std::max(source_a, source_b);
  const BackboneEdgeKey source_key{lo, hi};
  const auto source_edge =
      state.view().backbone_index().edge_by_nodes.find(source_key);
  if (source_edge == state.view().backbone_index().edge_by_nodes.end() ||
      !saved_edge_is_live(state, source_edge->second)) {
    return nullptr;
  }
  for (const SavedBackboneNode* saved : state.view().backbone_nodes_on_source_edge(lo, hi)) {
    if (saved->pole_id != kInvalidObjectId || saved->support_kind != node.support_kind) {
      continue;
    }
    if (saved_node_has_live_incident(state, saved->node_id) &&
        std::abs(saved->source_edge_t - node.source_edge_t) <=
            kUnitlessTolerance) {
      return saved;
    }
  }
  return nullptr;
}

struct spec_view {
  const BackboneBundleSpec* spec = nullptr;
  const BundleTemplate* tmpl = nullptr;
  int count = 0;
  SpanLayer layer = SpanLayer::kUnknown;
  double spacing_m = 0.0;
};

struct port_scope {
  BundleTemplateId bundle = kInvalidBundleTemplateId;
  ObjectId bundle_id = kInvalidObjectId;
  std::uint64_t placement_key = 0;
  PortKind kind = PortKind::kGeneric;
  PortLayer layer = PortLayer::kUnknown;
  int placement_band_id = 0;
};

// How far a bundle already up sits from where the spec asks for one.
double anchor_gap_m(const CoreState& state, const Bundle& bundle, const BackboneBundleSpec& spec) {
  if (!spec.placement_explicit) return 0.0;
  const double height_m = std::abs(bundle.height_m - spec.height_m);
  const double lateral_m = std::abs(bundle.lateral_m - spec.lateral_m);
  const auto tmpl = state.view().bundle_templates().find(spec.bundle_template_id);
  // Rows that stack and would overlap on one arm are in one place, whichever way they lean.
  const double row_m = bundle.phase_spacing_m * std::max(0, bundle.conductor_count - 1);
  if (tmpl != state.view().bundle_templates().end() && tmpl->second.enable_branch_down_offset && lateral_m < row_m)
    return height_m;
  return std::max(height_m, lateral_m);
}

// 同じnodeで共有rowへ合流できるのは、同じテンプレートの同じ名目取付位置とlane構成だけとする。
// 1本の腕金に収まる近さは同じ取付位置とみなす。
bool bundle_shares_physical_anchor(const CoreState& state, const Bundle& bundle, const BackboneBundleSpec& spec) {
  return bundle.bundle_template_id == spec.bundle_template_id &&
         bundle.placement_explicit == spec.placement_explicit &&
         anchor_gap_m(state, bundle, spec) <= route_support::kRowMergeDistanceM;
}

bool bundle_merges_into_spec_row(const CoreState& state, const Bundle& bundle, const BackboneBundleSpec& spec, int count,
                                 double spacing_m) {
  return bundle_shares_physical_anchor(state, bundle, spec) && bundle.conductor_count == count &&
         bundle.phase_spacing_m == spacing_m;
}

EditResult<spec_view> view_for(const CoreState& state, const BackboneBundleSpec& spec) {
  EditResult<spec_view> out{};
  const auto tmpl_it = state.view().bundle_templates().find(spec.bundle_template_id);
  if (tmpl_it == state.view().bundle_templates().end()) {
    out.error = "backbone unsupported: bundle template not found";
    return out;
  }
  const BundleTemplate& tmpl = tmpl_it->second;
  if (tmpl.id != spec.bundle_template_id) {
    out.error = "backbone unsupported: bundle template id mismatch";
    return out;
  }
  if (spec.existing_bundle_id != kInvalidObjectId) {
    const Bundle* existing = state.view().bundles().find(spec.existing_bundle_id);
    if (existing == nullptr || existing->bundle_template_id != spec.bundle_template_id) {
      out.error = "backbone unsupported: existing bundle identity is invalid";
      return out;
    }
  }
  const int count = (tmpl.count_rule == BundleCountRuleKind::kFixed)
                        ? tmpl.fixed_count
                        : ((spec.count > 0) ? spec.count : tmpl.default_count);
  if (count <= 0) {
    out.error = "backbone unsupported: bundle count resolved to zero";
    return out;
  }
  if (tmpl.count_rule == BundleCountRuleKind::kFixed && spec.count > 0 && spec.count != tmpl.fixed_count) {
    out.error = "backbone unsupported: fixed bundle count override";
    return out;
  }
  if (tmpl.count_rule == BundleCountRuleKind::kRange && (count < tmpl.min_count || count > tmpl.max_count)) {
    out.error = "backbone unsupported: bundle count is out of range";
    return out;
  }
  const SpanLayer layer = (spec.layer == SpanLayer::kUnknown) ? tmpl.default_layer : spec.layer;
  if (layer == SpanLayer::kUnknown) {
    out.error = "backbone unsupported: bundle layer is unknown";
    return out;
  }
  if (!std::isfinite(spec.height_m) || !std::isfinite(spec.lateral_m) ||
      !std::isfinite(spec.spacing_m) || spec.spacing_m < 0.0) {
    out.error = "backbone unsupported: bundle placement is invalid";
    return out;
  }
  const double spacing_m = spec.spacing_m > 0.0 ? spec.spacing_m : tmpl.default_spacing_m;
  if (!std::isfinite(spacing_m) || spacing_m <= 0.0) {
    out.error = "backbone unsupported: bundle spacing is invalid";
    return out;
  }
  out.value = spec_view{&spec, &tmpl, count, layer, spacing_m};
  out.ok = true;
  return out;
}

EditResult<PoleTypeId> pole_type_for(const CoreState& state, const BackboneSpec& spec) {
  EditResult<PoleTypeId> out{};
  if (state.view().pole_types().find(spec.pole_type_id) != state.view().pole_types().end()) {
    out.value = spec.pole_type_id;
    out.ok = true;
    return out;
  }
  if (spec.pole_type_id != kInvalidPoleTypeId) {
    out.error = "backbone unsupported: pole type not found";
    return out;
  }
  PoleTypeId resolved = kInvalidPoleTypeId;
  for (const BackboneBundleSpec& bundle : spec.bundles) {
    const auto tmpl_it = state.view().bundle_templates().find(bundle.bundle_template_id);
    if (tmpl_it == state.view().bundle_templates().end()) {
      out.error = "backbone unsupported: bundle template not found";
      return out;
    }
    const PoleTypeId candidate = tmpl_it->second.related_pole_type_id;
    if (candidate == kInvalidPoleTypeId || state.view().pole_types().find(candidate) == state.view().pole_types().end()) {
      out.error = "backbone unsupported: pole type missing";
      return out;
    }
    if (resolved == kInvalidPoleTypeId) {
      resolved = candidate;
      continue;
    }
    if (resolved != candidate) {
      out.error = "backbone unsupported: pole type is ambiguous";
      return out;
    }
  }
  if (resolved == kInvalidPoleTypeId) {
    out.error = "backbone unsupported: pole type not found";
    return out;
  }
  out.value = resolved;
  out.ok = true;
  return out;
}

EditResult<std::vector<PortPlacementBand>> bands_for(const CoreState& state, ObjectId pole_id, const spec_view& view) {
  EditResult<std::vector<PortPlacementBand>> out{};
  const Pole* pole = state.view().poles().find(pole_id);
  if (pole == nullptr || pole->pole_type_id == kInvalidPoleTypeId) {
    out.error = "backbone unsupported: pole type missing";
    return out;
  }
  const auto type_it = state.view().pole_types().find(pole->pole_type_id);
  if (type_it == state.view().pole_types().end()) {
    out.error = "backbone unsupported: pole type missing";
    return out;
  }
  return SelectPortPlacementBands(type_it->second, view.tmpl->category, view.layer, view.count);
}

ObjectId saved_edge_for(const CoreState& state, const graph& made, const link& edge) {
  if (edge.a >= made.nodes.size() || edge.b >= made.nodes.size()) {
    return kInvalidObjectId;
  }
  const ObjectId a = made.nodes[edge.a].saved;
  const ObjectId b = made.nodes[edge.b].saved;
  if (a == kInvalidObjectId || b == kInvalidObjectId || a == b) {
    return kInvalidObjectId;
  }
  const BackboneEdgeKey key{std::min(a, b), std::max(a, b)};
  const auto it = state.view().backbone_index().edge_by_nodes.find(key);
  return it == state.view().backbone_index().edge_by_nodes.end() ? kInvalidObjectId : it->second;
}

ObjectId edge_bundle_for(const CoreState& state, const graph& made, const link& edge, ObjectId bundle_id) {
  const ObjectId edge_id = saved_edge_for(state, made, edge);
  if (edge_id == kInvalidObjectId || bundle_id == kInvalidObjectId) {
    return kInvalidObjectId;
  }
  const auto bundles_it = state.view().backbone_index().edge_bundles.find(edge_id);
  if (bundles_it == state.view().backbone_index().edge_bundles.end()) {
    return kInvalidObjectId;
  }
  ObjectId found = kInvalidObjectId;
  for (ObjectId edge_bundle_id : bundles_it->second) {
    const SavedBackboneEdgeBundle* edge_bundle = state.view().backbone_edge_bundle(edge_bundle_id);
    if (edge_bundle == nullptr || edge_bundle->bundle_id != bundle_id) {
      continue;
    }
    if (found != kInvalidObjectId && found != edge_bundle_id) {
      return kInvalidObjectId;
    }
    found = edge_bundle_id;
  }
  return found;
}

ObjectId existing_span_for_lane(const CoreState& state, ObjectId edge_bundle_id, std::size_t lane_index) {
  if (edge_bundle_id == kInvalidObjectId) {
    return kInvalidObjectId;
  }
  const auto bindings_it = state.view().backbone_index().edge_bundle_span_bindings.find(edge_bundle_id);
  if (bindings_it == state.view().backbone_index().edge_bundle_span_bindings.end()) {
    return kInvalidObjectId;
  }
  ObjectId found = kInvalidObjectId;
  for (std::size_t binding_index : bindings_it->second) {
    if (binding_index >= state.view().backbone().span_bindings.size()) {
      continue;
    }
    const SavedBackboneSpanBinding& binding = state.view().backbone().span_bindings[binding_index];
    if (binding.lane_index != lane_index) {
      continue;
    }
    if (found != kInvalidObjectId && found != binding.span_id) {
      return kInvalidObjectId;
    }
    found = binding.span_id;
  }
  return found;
}
EditResult<Vec3d> bound_row_direction(
    const CoreState& state, ObjectId edge_bundle_id,
    const SavedBackboneRowKey& row_key, std::size_t lane_count) {
  EditResult<Vec3d> out{};
  if (lane_count < 2) {
    out.error = "backbone internal: saved row has fewer than two lanes";
    return out;
  }
  std::vector<const Port*> ports(lane_count, nullptr);
  for (const SavedBackbonePortBinding* binding :
       state.view().backbone_port_bindings_for_edge_bundle(edge_bundle_id)) {
    if (binding == nullptr || binding->row_key != row_key) {
      continue;
    }
    if (binding->lane_index >= lane_count ||
        ports[binding->lane_index] != nullptr) {
      out.error = "backbone internal: saved row lane identity is ambiguous";
      return out;
    }
    ports[binding->lane_index] = state.view().ports().find(binding->port_id);
  }
  for (const Port* port : ports) {
    if (port == nullptr) {
      out.error = "backbone internal: saved row lane identity is missing";
      return out;
    }
  }
  out.value = ports.back()->world_position - ports.front()->world_position;
  out.ok = true;
  return out;
}

ObjectId resolve_existing_bundle(const CoreState& state, const graph& made, const BackboneBundleSpec& spec) {
  if (spec.existing_bundle_id != kInvalidObjectId) {
    return spec.existing_bundle_id;
  }
  ObjectId resolved = kInvalidObjectId;
  bool saw_existing_edge = false;
  for (const link& edge : made.links) {
    if (!edge.is_new) {
      continue;
    }
    const ObjectId edge_id = saved_edge_for(state, made, edge);
    if (edge_id == kInvalidObjectId) {
      return kInvalidObjectId;
    }
    saw_existing_edge = true;
    ObjectId edge_bundle_match = kInvalidObjectId;
    const auto bundles_it = state.view().backbone_index().edge_bundles.find(edge_id);
    if (bundles_it == state.view().backbone_index().edge_bundles.end()) {
      return kInvalidObjectId;
    }
    for (ObjectId edge_bundle_id : bundles_it->second) {
      const SavedBackboneEdgeBundle* edge_bundle = state.view().backbone_edge_bundle(edge_bundle_id);
      if (edge_bundle == nullptr) {
        continue;
      }
      const Bundle* bundle = state.view().bundles().find(edge_bundle->bundle_id);
      if (bundle == nullptr || bundle->bundle_template_id != spec.bundle_template_id) {
        continue;
      }
      if (spec.placement_key != 0 &&
          bundle->placement_key != spec.placement_key) {
        continue;
      }
      if (edge_bundle_match != kInvalidObjectId && edge_bundle_match != bundle->id) {
        return kInvalidObjectId;
      }
      edge_bundle_match = bundle->id;
    }
    if (edge_bundle_match == kInvalidObjectId) {
      return kInvalidObjectId;
    }
    if (resolved != kInvalidObjectId && resolved != edge_bundle_match) {
      return kInvalidObjectId;
    }
    resolved = edge_bundle_match;
  }
  return saw_existing_edge ? resolved : kInvalidObjectId;
}

// Lines of different kinds part at a pole, so how one goes on says nothing of another.
struct line_kinds {
  explicit line_kinds(const BackboneSpec& spec) {
    for (const BackboneBundleSpec& bundle : spec.bundles) ids.insert(bundle.bundle_template_id);
  }
  [[nodiscard]] bool has(BundleTemplateId id) const { return ids.contains(id); }
  [[nodiscard]] bool has(const CoreState& state, const SavedBackboneRowContinuity& continuity) const {
    const SavedBackboneEdgeBundle* carried = state.view().backbone_edge_bundle(continuity.a.edge_bundle_id);
    const Bundle* bundle = carried == nullptr ? nullptr : state.view().bundles().find(carried->bundle_id);
    return bundle != nullptr && has(bundle->bundle_template_id);
  }

  std::set<BundleTemplateId> ids{};
};
bool has_saved_open_row_for_edge(const CoreState& state, const line_kinds& of, ObjectId node_id, ObjectId edge_id);

SavedBackboneRowKey key_for_link(
    const trow& row, std::size_t link_id,
    const std::vector<ObjectId>& node_id_by_local,
    const std::vector<SavedBackboneEdgeRef>& edge_by_link) {
  SavedBackboneRowKey key{};
  if (row.node >= node_id_by_local.size() || link_id >= edge_by_link.size()) {
    return key;
  }
  key.node_id = node_id_by_local[row.node];
  key.edge_id = edge_by_link[link_id].edge_id;
  return key;
}

const std::vector<std::vector<ObjectId>>* ports_for_link(const trow& row,
                                                         std::size_t link_id) {
  const auto found = std::find_if(
      row.endpoints.begin(), row.endpoints.end(),
      [&](const trow::endpoint& endpoint) { return endpoint.link == link_id; });
  return found == row.endpoints.end() ? nullptr : &found->ports;
}

ObjectId port_for_link(const trow& row, std::size_t link_id,
                       std::size_t bundle_index, std::size_t lane_index) {
  const auto* ports = ports_for_link(row, link_id);
  if (ports == nullptr || bundle_index >= ports->size() ||
      lane_index >= (*ports)[bundle_index].size()) {
    return kInvalidObjectId;
  }
  return (*ports)[bundle_index][lane_index];
}

EditResult<bool> mirror_permutable_row_endpoints(
    const CoreState& state, const trow& row_a, const trow& row_b,
    std::size_t link_id, std::size_t bundle_index, std::size_t lane_count) {
  EditResult<bool> out{};
  out.ok = true;
  if (lane_count < 2) {
    return out;
  }
  const auto row_direction = [&](const trow& row, Vec3d* direction) {
    const ObjectId first_id = port_for_link(row, link_id, bundle_index, 0);
    const ObjectId last_id = port_for_link(row, link_id, bundle_index, lane_count - 1);
    const Port* first = state.view().ports().find(first_id);
    const Port* last = state.view().ports().find(last_id);
    if (first == nullptr || last == nullptr || direction == nullptr) {
      return false;
    }
    *direction = last->world_position - first->world_position;
    return true;
  };

  Vec3d direction_a{};
  Vec3d direction_b{};
  if (!row_direction(row_a, &direction_a) || !row_direction(row_b, &direction_b)) {
    out.ok = false;
    out.error = "backbone internal: permutable multi-lane row ports are missing";
    return out;
  }
  out.value = PermutableLaneMirror(direction_a, direction_b);
  return out;
}

EditResult<bool> mirror_permutable_continuity_lanes(
    const CoreState& state, ObjectId node_id, ObjectId edge_bundle_a_id,
    ObjectId edge_bundle_b_id) {
  EditResult<bool> out{};
  const SavedBackboneEdgeBundle* edge_bundle_a =
      state.view().backbone_edge_bundle(edge_bundle_a_id);
  const SavedBackboneEdgeBundle* edge_bundle_b =
      state.view().backbone_edge_bundle(edge_bundle_b_id);
  const Bundle* bundle_a = edge_bundle_a == nullptr
                               ? nullptr
                               : state.view().bundles().find(edge_bundle_a->bundle_id);
  const Bundle* bundle_b = edge_bundle_b == nullptr
                               ? nullptr
                               : state.view().bundles().find(edge_bundle_b->bundle_id);
  if (bundle_a == nullptr || bundle_b == nullptr ||
      bundle_a->bundle_template_id != bundle_b->bundle_template_id ||
      bundle_a->conductor_count != bundle_b->conductor_count) {
    out.error = "backbone internal: continuity bundles have incompatible lane layouts";
    return out;
  }
  const auto template_it =
      state.view().bundle_templates().find(bundle_a->bundle_template_id);
  if (template_it == state.view().bundle_templates().end()) {
    out.error = "backbone internal: continuity bundle template is missing";
    return out;
  }
  if (bundle_a->conductor_count < 2 ||
      template_it->second.preserve_conductor_identity ||
      template_it->second.order_decision_policy !=
          OrderDecisionPolicyKind::kPermutableHomogeneous) {
    out.ok = true;
    return out;
  }

  const auto row_direction = [&](ObjectId edge_bundle_id, Vec3d* direction) {
    const std::size_t last_lane =
        static_cast<std::size_t>(bundle_a->conductor_count - 1);
    const Port* first = nullptr;
    const Port* last = nullptr;
    for (const SavedBackbonePortBinding* binding :
         state.view().backbone_port_bindings_for_edge_bundle(edge_bundle_id)) {
      if (binding == nullptr || binding->row_key.node_id != node_id) {
        continue;
      }
      if (binding->lane_index == 0) {
        first = state.view().ports().find(binding->port_id);
      } else if (binding->lane_index == last_lane) {
        last = state.view().ports().find(binding->port_id);
      }
    }
    if (first == nullptr || last == nullptr || direction == nullptr) {
      return false;
    }
    *direction = last->world_position - first->world_position;
    return NormalizeXY(direction);
  };

  Vec3d direction_a{};
  Vec3d direction_b{};
  out.value = row_direction(edge_bundle_a_id, &direction_a) &&
              row_direction(edge_bundle_b_id, &direction_b) &&
              PermutableLaneMirror(direction_a, direction_b);
  out.ok = true;
  return out;
}

SavedBackboneEdgeRef ref_for_existing_edge(const CoreState& state, const graph& made, const link& edge) {
  SavedBackboneEdgeRef out{};
  (void)made;
  if (edge.saved == kInvalidObjectId) {
    return out;
  }
  const SavedBackboneEdge* saved = state.view().backbone_edge(edge.saved);
  if (saved == nullptr) {
    return out;
  }
  out.edge_id = saved->edge_id;
  out.node_a = saved->node_a;
  out.node_b = saved->node_b;
  return out;
}

SourceEdgeProjectionRef source_projection_for(const CoreState& state, const node& source,
                                              const branch_lines& branch, std::size_t lane) {
  SourceEdgeProjectionRef out{};
  const ObjectId source_a = saved_node_id_for(state, source.source_edge_node_a);
  const ObjectId source_b = saved_node_id_for(state, source.source_edge_node_b);
  if (!source.has_source_edge || source_a == kInvalidObjectId || source_b == kInvalidObjectId ||
      source_a == source_b) {
    return out;
  }
  const BackboneEdgeKey key{std::min(source_a, source_b), std::max(source_a, source_b)};
  const auto edge_it = state.view().backbone_index().edge_by_nodes.find(key);
  if (edge_it == state.view().backbone_index().edge_by_nodes.end() ||
      !saved_edge_is_live(state, edge_it->second)) {
    return out;
  }
  out.source_edge_id = edge_it->second;
  out.source_edge_bundle_id = tapped_line(state.view(), out.source_edge_id, branch);
  out.from_node_id = source_a;
  if (branch.which < branch.all.size()) out.bundle_template_id = branch.all[branch.which].kind;
  out.lane_index = lane;
  out.t = source.source_edge_t;
  return out;
}

bool same_scope(const CoreState& state, const SavedBackbonePortBinding& binding, port_scope scope) {
  if (binding.bundle_template_id != scope.bundle || binding.port_kind != scope.kind ||
      binding.port_layer != scope.layer) {
    return false;
  }
  if (scope.bundle_id == kInvalidObjectId) {
    if (scope.placement_key == 0) {
      return true;
    }
    const SavedBackboneEdgeBundle* edge_bundle = state.view().backbone_edge_bundle(binding.edge_bundle_id);
    const Bundle* bundle = edge_bundle == nullptr ? nullptr : state.view().bundles().find(edge_bundle->bundle_id);
    return bundle != nullptr &&
           (bundle->placement_key == 0 || bundle->placement_key == scope.placement_key);
  }
  const SavedBackboneEdgeBundle* edge_bundle = state.view().backbone_edge_bundle(binding.edge_bundle_id);
  return edge_bundle != nullptr && edge_bundle->bundle_id == scope.bundle_id;
}

bool is_open_row_for_edge(const SavedBackboneRowKey& row_key, ObjectId node_id, ObjectId edge_id) {
  return row_key.node_id == node_id && row_key.edge_id == edge_id;
}

bool continuity_contains(const SavedBackboneRowContinuity& continuity,
                         ObjectId edge_bundle_id, std::size_t lane_index) {
  return (continuity.a.edge_bundle_id == edge_bundle_id &&
          continuity.a.lane_index == lane_index) ||
         (continuity.b.edge_bundle_id == edge_bundle_id &&
          continuity.b.lane_index == lane_index);
}

ObjectId edge_for_bundle(const CoreState& state, ObjectId edge_bundle_id) {
  const SavedBackboneEdgeBundle* edge_bundle =
      state.view().backbone_edge_bundle(edge_bundle_id);
  return edge_bundle == nullptr ? kInvalidObjectId : edge_bundle->edge_id;
}

bool binding_is_connected(const CoreState& state,
                          const SavedBackbonePortBinding& binding) {
  return std::any_of(
      state.view().backbone().row_continuities.begin(),
      state.view().backbone().row_continuities.end(),
      [&](const SavedBackboneRowContinuity& continuity) {
        return continuity.node_id == binding.row_key.node_id &&
               continuity_contains(continuity, binding.edge_bundle_id,
                                   binding.lane_index);
      });
}

bool has_saved_open_row_for_edge(const CoreState& state, const line_kinds& of, ObjectId node_id, ObjectId edge_id) {
  if (node_id == kInvalidObjectId || edge_id == kInvalidObjectId) {
    return false;
  }
  for (const SavedBackbonePortBinding* binding : state.view().backbone_port_bindings_for_node(node_id)) {
    if (of.has(binding->bundle_template_id) && is_open_row_for_edge(binding->row_key, node_id, edge_id) &&
        !binding_is_connected(state, *binding)) {
      return true;
    }
  }
  return false;
}

bool has_saved_open_row_at_node(const CoreState& state, const line_kinds& of, ObjectId node_id) {
  if (node_id == kInvalidObjectId) {
    return false;
  }
  for (const SavedBackbonePortBinding* binding : state.view().backbone_port_bindings_for_node(node_id)) {
    if (of.has(binding->bundle_template_id) && !binding_is_connected(state, *binding)) {
      return true;
    }
  }
  return false;
}

bool has_saved_pair_row_for_edge(const CoreState& state, const line_kinds& of, ObjectId node_id, ObjectId edge_id) {
  if (node_id == kInvalidObjectId || edge_id == kInvalidObjectId) {
    return false;
  }
  for (const SavedBackboneRowContinuity* continuity :
       state.view().backbone_row_continuities_for_node(node_id)) {
    if (!of.has(state, *continuity)) continue;
    if (edge_for_bundle(state, continuity->a.edge_bundle_id) == edge_id ||
        edge_for_bundle(state, continuity->b.edge_bundle_id) == edge_id) {
      return true;
    }
  }
  return false;
}

bool has_saved_pair_row_for_edges(const CoreState& state, const line_kinds& of, ObjectId node_id, ObjectId edge_a,
                                  ObjectId edge_b) {
  if (node_id == kInvalidObjectId || edge_a == kInvalidObjectId || edge_b == kInvalidObjectId) {
    return false;
  }
  for (const SavedBackboneRowContinuity* continuity :
       state.view().backbone_row_continuities_for_node(node_id)) {
    if (!of.has(state, *continuity)) continue;
    const ObjectId a = edge_for_bundle(state, continuity->a.edge_bundle_id);
    const ObjectId b = edge_for_bundle(state, continuity->b.edge_bundle_id);
    if ((a == edge_a && b == edge_b) || (a == edge_b && b == edge_a)) {
      return true;
    }
  }
  return false;
}

bool has_saved_pair_row_at_node(const CoreState& state, const line_kinds& of, ObjectId node_id) {
  if (node_id == kInvalidObjectId) {
    return false;
  }
  return std::ranges::any_of(state.view().backbone_row_continuities_for_node(node_id),
                             [&](const SavedBackboneRowContinuity* continuity) { return of.has(state, *continuity); });
}

bool makes_pole(const node& item) {
  return item.support == SupportKind::kPole && item.is_new;
}

bool needs_pole_type(const graph& made) {
  return std::any_of(made.nodes.begin(), made.nodes.end(), makes_pole);
}

bool has_band(const PoleTypeDefinition& pole_type, const spec_view& spec) {
  return SelectPortPlacementBands(pole_type, spec.tmpl->category, spec.layer, spec.count).ok;
}

EditResult<bool> check_port_bands(const CoreState& state, const graph& made, const BackboneSpec& spec,
                                  const std::vector<std::size_t>& active_bundle_indices) {
  for (const node& item : made.nodes) {
    if (!item.on_route) {
      continue;
    }
    if (item.support == SupportKind::kMidair || item.support == SupportKind::kExternal ||
        item.support == SupportKind::kGround) {
      continue;
    }
    PoleTypeId pole_type_id = kInvalidPoleTypeId;
    if (item.is_new) {
      EditResult<PoleTypeId> resolved_type = pole_type_for(state, spec);
      if (!resolved_type.ok) {
        EditResult<bool> failed{};
        failed.error = resolved_type.error;
        return failed;
      }
      pole_type_id = resolved_type.value;
    } else {
      const ObjectId pole_id = item.pole;
      if (pole_id == kInvalidObjectId) {
        EditResult<bool> failed{};
        failed.error = "backbone unsupported: existing pole is missing";
        return failed;
      }
      const Pole* pole = state.view().poles().find(pole_id);
      if (pole == nullptr) {
        EditResult<bool> failed{};
        failed.error = "backbone unsupported: existing pole is missing";
        return failed;
      }
      pole_type_id = pole->pole_type_id;
    }
    const auto type_it = state.view().pole_types().find(pole_type_id);
    if (type_it == state.view().pole_types().end()) {
      EditResult<bool> failed{};
      failed.error = "backbone unsupported: pole type missing";
      return failed;
    }
    for (const std::size_t bundle_index : active_bundle_indices) {
      if (bundle_index >= spec.bundles.size()) {
        EditResult<bool> failed{};
        failed.error = "backbone unsupported: active bundle index is invalid";
        return failed;
      }
      const BackboneBundleSpec& bundle = spec.bundles[bundle_index];
      EditResult<spec_view> checked = view_for(state, bundle);
      if (!checked.ok) {
        EditResult<bool> failed{};
        failed.error = checked.error;
        return failed;
      }
      if (!has_band(type_it->second, checked.value)) {
        EditResult<bool> failed{};
        failed.error = "backbone unsupported: port band missing";
        return failed;
      }
    }
  }
  EditResult<bool> out{};
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<ObjectId> resolve_port_binding(const CoreState& state, ObjectId pole_id,
                                          ObjectId edge_bundle_id,
                                          const SavedBackboneRowKey& row_key,
                                          std::size_t lane_index, port_scope scope) {
  EditResult<ObjectId> out{};
  out.value = kInvalidObjectId;
  out.ok = true;
  if (edge_bundle_id == kInvalidObjectId ||
      row_key.node_id == kInvalidObjectId ||
      row_key.edge_id == kInvalidObjectId) {
    return out;
  }
  ObjectId found = kInvalidObjectId;
  for (const SavedBackbonePortBinding* binding : state.view().backbone_port_bindings_for_row(row_key, lane_index)) {
    if (binding == nullptr) {
      continue;
    }
    if (binding->edge_bundle_id != edge_bundle_id) {
      continue;
    }
    if (!same_scope(state, *binding, scope)) {
      continue;
    }
    const Port* port = state.view().ports().find(binding->port_id);
    if (port == nullptr || port->owner_pole_id != pole_id || port->kind != scope.kind || port->layer != scope.layer) {
      continue;
    }
    if (found != kInvalidObjectId && found != port->id) {
      out.error = "backbone unsupported: ambiguous backbone port binding";
      out.ok = false;
      return out;
    }
    found = port->id;
  }
  out.value = found;
  return out;
}

bool route_clear_of_avoid_points(const graph& made, const std::vector<Vec3d>& points, double radius) {
  if (points.empty() || radius <= 0.0) {
    return true;
  }
  const double radius2 = radius * radius;
  const auto same_point = [](const Vec3d& lhs, const Vec3d& rhs) {
    return DistanceSquared(lhs, rhs) <= 1e-18;
  };
  for (const Vec3d& point : points) {
    if (!made.nodes.empty() && (same_point(point, made.nodes.front().pos) || same_point(point, made.nodes.back().pos))) {
      continue;
    }
    const auto node_it = std::find_if(made.nodes.begin(), made.nodes.end(), [&](const node& n) {
      return (!n.is_new || n.explicit_support) && same_point(point, n.pos);
    });
    if (node_it != made.nodes.end()) {
      continue;
    }
    for (const link& edge : made.links) {
      if (!edge.is_new || edge.a >= made.nodes.size() || edge.b >= made.nodes.size()) {
        continue;
      }
      if (DistanceSquaredToSegment(point, made.nodes[edge.a].pos, made.nodes[edge.b].pos) <= radius2) {
        return false;
      }
    }
  }
  return true;
}

struct segment_insert {
  double t = 0.0;
  Vec3d p{};
  SupportKind support = SupportKind::kPole;
  bool detour = false;
};

bool ownerless_support(SupportKind kind) {
  return kind == SupportKind::kMidair || kind == SupportKind::kExternal || kind == SupportKind::kGround;
}

EditResult<std::size_t> avoid_detours_for_segment(const Vec3d& a, const Vec3d& b, const std::vector<Vec3d>& points,
                                                  double radius, SupportKind inserted_support,
                                                  std::vector<segment_insert>* inserts) {
  EditResult<std::size_t> out{};
  out.value = 0;
  if (points.empty() || radius <= 0.0) {
    out.ok = true;
    return out;
  }
  Vec3d ab = b - a;
  const double len2 = LengthSquared(ab);
  if (len2 <= kLengthSquaredToleranceM2) {
    out.error = "backbone unsupported: avoid routing source segment is zero length";
    return out;
  }
  Vec3d dir = ab;
  if (!NormalizeXY(&dir)) {
    out.error = "backbone unsupported: avoid routing source segment is zero length";
    return out;
  }
  const Vec3d detour_axis = ComputeLateralAxis(dir);
  constexpr double kAvoidClearanceM = 0.5;
  for (const Vec3d& p : points) {
    const double t = Dot(p - a, ab) / len2;
    if (t <= kParameterTolerance || t >= 1.0 - kParameterTolerance || DistanceSquaredToSegment(p, a, b) > radius * radius) {
      continue;
    }
    const Vec3d closest = {a.x + ab.x * t, a.y + ab.y * t, a.z + ab.z * t};
    const double len_m = Length(ab);
    const double before_m = t * len_m;
    const double after_m = (1.0 - t) * len_m;
    if (radius >= before_m || radius >= after_m) {
      out.error = "backbone unsupported: avoid radius reaches a fixed route endpoint";
      return out;
    }
    double clearance = radius + kAvoidClearanceM;
    clearance = std::min(clearance, std::min(before_m, after_m) - kGeometryToleranceM);
    auto required_detour = [&](double along_m) {
      const double denom2 = along_m * along_m - clearance * clearance;
      return denom2 > kLengthSquaredToleranceM2 ? (clearance * along_m) / std::sqrt(denom2) : along_m + radius + kAvoidClearanceM;
    };
    const double detour = std::max(required_detour(before_m), required_detour(after_m));
    if (inserts != nullptr) {
      inserts->push_back(
          {t, closest + Vec3d{detour_axis.x * detour, detour_axis.y * detour, 0.0}, inserted_support, true});
    }
    ++out.value;
  }
  out.ok = true;
  return out;
}

bool detour_internal_vertex(Vec3d prev, Vec3d current, Vec3d next, const std::vector<Vec3d>& points, double radius,
                            Vec3d* out) {
  if (points.empty() || radius <= 0.0) {
    return false;
  }
  const double radius2 = radius * radius;
  bool needs_detour = false;
  for (const Vec3d& point : points) {
    if (DistanceSquared(point, current) <= radius2) {
      needs_detour = true;
      break;
    }
  }
  if (!needs_detour) {
    return false;
  }
  Vec3d chord = next - prev;
  if (!NormalizeXY(&chord)) {
    chord = current - prev;
    if (!NormalizeXY(&chord)) {
      chord = next - current;
      if (!NormalizeXY(&chord)) {
        return false;
      }
    }
  }
  constexpr double kAvoidClearanceM = 0.5;
  const Vec3d axis = ComputeLateralAxis(chord);
  *out = current + Vec3d{axis.x * (radius + kAvoidClearanceM), axis.y * (radius + kAvoidClearanceM), 0.0};
  return true;
}

EditResult<bool> unsupported(std::string reason) {
  EditResult<bool> out{};
  out.error = "backbone unsupported: " + std::move(reason);
  return out;
}

EditResult<pairs> unsupported_pairs(std::string reason) {
  EditResult<pairs> out{};
  out.error = "backbone unsupported: " + std::move(reason);
  return out;
}

bool has_explicit_continuity_pair(
    const std::optional<std::vector<row_continuity_constraint>>& input,
    ObjectId node_id, ObjectId edge_a, ObjectId edge_b) {
  if (!input.has_value() || node_id == kInvalidObjectId ||
      edge_a == kInvalidObjectId || edge_b == kInvalidObjectId) {
    return false;
  }
  return std::any_of(
      input->begin(), input->end(),
      [&](const row_continuity_constraint& item) {
        return item.node_id == node_id &&
               ((item.edge_a == edge_a && item.edge_b == edge_b) ||
                (item.edge_a == edge_b && item.edge_b == edge_a));
      });
}

bool has_current_route_pair_at(const graph& made, std::size_t node_id) {
  const link* incoming = nullptr;
  const link* outgoing = nullptr;
  for (const link& edge : made.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.b == node_id) {
      if (incoming != nullptr) {
        return false;
      }
      incoming = &edge;
    }
    if (edge.a == node_id) {
      if (outgoing != nullptr) {
        return false;
      }
      outgoing = &edge;
    }
  }
  return incoming != nullptr && outgoing != nullptr && incoming->b == node_id && outgoing->a == node_id;
}

std::size_t current_route_incident_count_at(const graph& made, std::size_t node_id) {
  std::size_t count = 0;
  for (const link& edge : made.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.a == node_id || edge.b == node_id) {
      ++count;
    }
  }
  return count;
}

std::size_t context_incident_count_at(const graph& made, std::size_t node_id) {
  std::size_t count = 0;
  for (const link& edge : made.links) {
    if (edge.is_new) {
      continue;
    }
    if (edge.a == node_id || edge.b == node_id) {
      ++count;
    }
  }
  return count;
}

std::size_t add_open(pairs* out, std::size_t node_id, std::size_t link_id, const Vec3d& axis) {
  const std::size_t open_id = out->opens.size();
  out->opens.push_back(open{open_id, node_id, link_id, axis});
  const std::size_t row_id = out->rows.size();
  out->rows.push_back(row{row_id, node_id, src{true, open_id}, axis});
  return row_id;
}

std::size_t add_pair(pairs* out, std::size_t node_id, std::size_t left, std::size_t right, const Vec3d& axis) {
  const std::size_t pair_id = out->joins.size();
  out->joins.push_back(pair{pair_id, node_id, left, right, axis});
  const std::size_t row_id = out->rows.size();
  out->rows.push_back(row{row_id, node_id, src{false, pair_id}, axis});
  return row_id;
}

void flip_open_row_axis(pairs* out, std::size_t row_id) {
  if (out == nullptr || row_id >= out->rows.size()) {
    return;
  }
  row& item = out->rows[row_id];
  if (!item.source.is_open) {
    return;
  }
  item.axis = ScaleVec(item.axis, -1.0);
  if (item.source.id < out->opens.size()) {
    out->opens[item.source.id].axis = item.axis;
  }
}

void align_open_row_axis_to_pair(pairs* out, std::size_t open_row_id, std::size_t pair_row_id,
                                 const Vec3d& edge_lateral_axis) {
  if (out == nullptr || open_row_id >= out->rows.size() || pair_row_id >= out->rows.size()) {
    return;
  }
  const row& open_row = out->rows[open_row_id];
  const row& pair_row = out->rows[pair_row_id];
  if (!open_row.source.is_open || pair_row.source.is_open) {
    return;
  }
  const double open_dot = Dot(open_row.axis, edge_lateral_axis);
  const double pair_dot = Dot(pair_row.axis, edge_lateral_axis);
  if (std::abs(open_dot) <= kUnitlessTolerance || std::abs(pair_dot) <= kUnitlessTolerance || open_dot * pair_dot >= 0.0) {
    return;
  }
  flip_open_row_axis(out, open_row_id);
}

void align_terminal_open_rows_to_pairs(pairs* out) {
  if (out == nullptr) {
    return;
  }
  for (const link& edge : out->links) {
    if (edge.arow >= out->rows.size() || edge.brow >= out->rows.size()) {
      continue;
    }
    const Vec3d edge_lateral_axis = ComputeLateralAxis(edge.dir);
    if (out->rows[edge.arow].source.is_open && !out->rows[edge.brow].source.is_open) {
      align_open_row_axis_to_pair(out, edge.arow, edge.brow, edge_lateral_axis);
    } else if (!out->rows[edge.arow].source.is_open && out->rows[edge.brow].source.is_open) {
      align_open_row_axis_to_pair(out, edge.brow, edge.arow, edge_lateral_axis);
    }
  }
}

double interior_angle_deg(const link& incoming, const link& outgoing) {
  const double dot = std::clamp(Dot(ScaleVec(incoming.dir, -1.0), outgoing.dir), -1.0, 1.0);
  return std::acos(dot) * kRadiansToDegrees;
}

Vec3d away_from_node(const link& edge, std::size_t node_id) {
  if (edge.a == node_id) {
    return edge.dir;
  }
  if (edge.b == node_id) {
    return ScaleVec(edge.dir, -1.0);
  }
  return {};
}

std::uint64_t canonical_edge_order_key(const link& edge) {
  if (edge.saved != kInvalidObjectId) {
    return static_cast<std::uint64_t>(edge.saved);
  }
  return (std::uint64_t{1} << 63) + static_cast<std::uint64_t>(edge.id);
}

Vec3d canonical_pair_axis(const link& a, const link& b, std::size_t node_id) {
  const bool a_low = canonical_edge_order_key(a) < canonical_edge_order_key(b);
  const Vec3d low = away_from_node(a_low ? a : b, node_id);
  const Vec3d high = away_from_node(a_low ? b : a, node_id);
  return high - low;
}

bool is_promoted_open_continuation(const CoreState& state, const line_kinds& of, const node& n, const link& a,
                                   const link& b) {
  if (!n.on_route || a.is_new == b.is_new) {
    return false;
  }
  const link& context = a.is_new ? b : a;
  return context.saved != kInvalidObjectId && n.saved != kInvalidObjectId &&
         !has_saved_pair_row_for_edge(state, of, n.saved, context.saved) &&
         has_saved_open_row_for_edge(state, of, n.saved, context.saved) &&
         interior_angle_deg(a, b) > kAngleToleranceDeg;
}

bool is_saved_pair_continuation(const CoreState& state, const line_kinds& of, const node& n, const link& a,
                                const link& b) {
  return n.saved != kInvalidObjectId && a.saved != kInvalidObjectId && b.saved != kInvalidObjectId &&
         has_saved_pair_row_for_edges(state, of, n.saved, a.saved, b.saved);
}

bool is_sharp_corner_continuation(const link& incoming, const link& outgoing) {
  return IsSharpBackboneInteriorAngle(
      interior_angle_deg(incoming, outgoing));
}

bool moved_more_than_epsilon(const Vec3d& lhs, const Vec3d& rhs) {
  const Vec3d d = lhs - rhs;
  return d.x * d.x + d.y * d.y + d.z * d.z > 1e-18;
}

} // namespace

void pipeline::retire_untouched(route* route) {
  if (route == nullptr) {
    return;
  }
  auto add_id = [](std::vector<ObjectId>& ids, ObjectId id) {
    if (id != kInvalidObjectId && !contains_id(ids, id)) {
      ids.push_back(id);
    }
  };
  // 今回の生成結果から、scope内で保持すべきSpanとPortを先に収集する。
  for (const tspan& span : route->made.spans) {
    add_id(route->touched_span_ids, span.id);
    if (span.arow < route->made.rows.size()) {
      add_id(route->touched_port_ids,
             port_for_link(route->made.rows[span.arow], span.link, span.bundle, span.a_lane));
    }
    if (span.brow < route->made.rows.size()) {
      add_id(route->touched_port_ids,
             port_for_link(route->made.rows[span.brow], span.link, span.bundle, span.b_lane));
    }
  }
  for (const link& edge : route->ps.links) {
    if (!edge.is_new || edge.saved == kInvalidObjectId) {
      continue;
    }
    for (ObjectId bundle_id : route->made.bundles) {
      add_id(route->scope_edge_bundle_ids, edge_bundle_for(state_, g_, edge, bundle_id));
    }
  }
  if (route->scope_edge_bundle_ids.empty()) {
    return;
  }

  // scope内の既存bindingと比較し、今回触れなかった要素だけを退役候補にする。
  std::vector<ObjectId> retired_spans{};
  std::vector<ObjectId> retired_ports{};
  const SavedBackboneGraph& saved = state_.view().backbone();
  for (ObjectId edge_bundle_id : route->scope_edge_bundle_ids) {
    const auto span_binding_it = state_.runtime_.backbone_index.edge_bundle_span_bindings.find(edge_bundle_id);
    if (span_binding_it != state_.runtime_.backbone_index.edge_bundle_span_bindings.end()) {
      for (std::size_t binding_index : span_binding_it->second) {
        if (binding_index >= saved.span_bindings.size()) {
          continue;
        }
        ObjectId span_id = saved.span_bindings[binding_index].span_id;
        if (!contains_id(route->touched_span_ids, span_id)) {
          add_id(retired_spans, span_id);
        }
      }
    }
    const auto port_binding_it = state_.runtime_.backbone_index.edge_bundle_ports.find(edge_bundle_id);
    if (port_binding_it != state_.runtime_.backbone_index.edge_bundle_ports.end()) {
      for (std::size_t binding_index : port_binding_it->second) {
        if (binding_index >= saved.port_bindings.size()) {
          continue;
        }
        ObjectId port_id = saved.port_bindings[binding_index].port_id;
        if (!contains_id(route->touched_port_ids, port_id)) {
          add_id(retired_ports, port_id);
        }
      }
    }
  }
  const bool retires_bundle = route->retired_bundle_id != kInvalidObjectId;
  if (retired_spans.empty() && retired_ports.empty() && !retires_bundle) {
    return;
  }

  // The ports go away below, so whose poles they were is read while they last.
  for (ObjectId port_id : retired_ports) {
    const Port* port = state_.authoritative_.edit_state.ports.find(port_id);
    if (port != nullptr) add_id(route->retired_pole_ids, port->owner_pole_id);
  }
  for (ObjectId span_id : retired_spans) {
    const Span* span = state_.authoritative_.edit_state.spans.find(span_id);
    if (span == nullptr) continue;
    for (ObjectId port_id : {span->port_a_id, span->port_b_id}) {
      const Port* port = state_.authoritative_.edit_state.ports.find(port_id);
      if (port != nullptr) add_id(route->retired_pole_ids, port->owner_pole_id);
    }
  }

  // Spanとその従属Attachmentを除去した後、他のSpanが使わないPortだけを除去する。
  for (ObjectId span_id : retired_spans) {
    const Span* span = state_.authoritative_.edit_state.spans.find(span_id);
    if (span == nullptr) {
      continue;
    }
    const Span copy = *span;
    std::vector<ObjectId> attachment_ids{};
    if (const auto attachments_it = state_.runtime_.relation_index.attachments_by_span.find(span_id);
        attachments_it != state_.runtime_.relation_index.attachments_by_span.end()) {
      attachment_ids = attachments_it->second;
    }
    state_.remove_span_from_indexes(copy);
    state_.authoritative_.edit_state.spans.remove(span_id);
    state_.runtime_.span_runtime_states.remove(span_id);
    state_.remove_span_from_caches(span_id);
    for (ObjectId attachment_id : attachment_ids) {
      if (state_.authoritative_.edit_state.attachments.remove(attachment_id)) {
        CoreState::add_unique_id(route->change_set.deleted_ids, attachment_id);
      }
    }
    state_.runtime_.relation_index.attachments_by_span.erase(span_id);
    CoreState::add_unique_id(route->change_set.deleted_ids, span_id);
  }
  retired_ports.erase(
      std::remove_if(retired_ports.begin(), retired_ports.end(), [&](ObjectId port_id) {
        const auto spans_it = state_.runtime_.connection_index.spans_by_port.find(port_id);
        return spans_it != state_.runtime_.connection_index.spans_by_port.end() &&
               std::any_of(spans_it->second.begin(), spans_it->second.end(),
                           [&](ObjectId span_id) { return !contains_id(retired_spans, span_id); });
      }),
      retired_ports.end());
  for (ObjectId port_id : retired_ports) {
    const Port* port = state_.authoritative_.edit_state.ports.find(port_id);
    if (port == nullptr) {
      continue;
    }
    CoreState::index_remove(state_.runtime_.relation_index.ports_by_pole, port->owner_pole_id, port_id);
    state_.runtime_.connection_index.spans_by_port.erase(port_id);
    state_.authoritative_.edit_state.ports.remove(port_id);
    CoreState::add_unique_id(route->change_set.deleted_ids, port_id);
  }
  SavedBackboneGraph& graph = state_.authoritative_.backbone;
  graph.span_bindings.erase(
      std::remove_if(graph.span_bindings.begin(), graph.span_bindings.end(),
                     [&](const SavedBackboneSpanBinding& binding) {
                       return contains_id(retired_spans, binding.span_id) ||
                              contains_id(route->retired_edge_bundle_ids,
                                          binding.edge_bundle_id);
                     }),
      graph.span_bindings.end());
  graph.port_bindings.erase(
      std::remove_if(graph.port_bindings.begin(), graph.port_bindings.end(),
                     [&](const SavedBackbonePortBinding& binding) {
                       return contains_id(retired_ports, binding.port_id) ||
                              contains_id(route->retired_edge_bundle_ids,
                                          binding.edge_bundle_id);
                     }),
      graph.port_bindings.end());
  if (retires_bundle) {
    graph.row_continuities.erase(
        std::remove_if(graph.row_continuities.begin(),
                       graph.row_continuities.end(),
                       [&](const SavedBackboneRowContinuity& continuity) {
                         return contains_id(route->retired_edge_bundle_ids,
                                            continuity.a.edge_bundle_id) ||
                                contains_id(route->retired_edge_bundle_ids,
                                            continuity.b.edge_bundle_id);
                       }),
        graph.row_continuities.end());
    graph.edge_bundles.erase(
        std::remove_if(graph.edge_bundles.begin(), graph.edge_bundles.end(),
                       [&](const SavedBackboneEdgeBundle& edge_bundle) {
                         return contains_id(route->retired_edge_bundle_ids,
                                            edge_bundle.edge_bundle_id);
                       }),
        graph.edge_bundles.end());
    if (state_.authoritative_.edit_state.bundles.remove(
            route->retired_bundle_id)) {
      CoreState::add_unique_id(route->change_set.deleted_ids,
                               route->retired_bundle_id);
    }
    for (ObjectId edge_bundle_id : route->retired_edge_bundle_ids) {
      CoreState::add_unique_id(route->change_set.deleted_ids, edge_bundle_id);
    }
  }

  // authoritative graphを削除後の唯一の入力としてruntime indexを再構築する。
  state_.rebuild_backbone_index();
}

std::size_t pipeline::local(std::size_t input_point) const {
  return input_point < local_by_input_.size() ? local_by_input_[input_point] : bad;
}

EditResult<bool> pipeline::prepare() {
  EditResult<bool> out{};
  // 外部入力を検証し、前回の作業状態を持ち越さずにroute graphを組み直す。
  g_ = {};
  active_bundle_indices_.clear();
  local_by_input_.clear();
  EditResult<bool> external_input = validate_backbone_spec_external_input(spec_);
  if (!external_input.ok) {
    return external_input;
  }
  const std::vector<Vec3d>& input = spec_.path.polyline;
  std::vector<Vec3d> guide = input;
  std::unordered_map<std::size_t, const BackboneInputSpec::NodeSpec*> spec_by_point{};
  spec_by_point.reserve(spec_.path.node_specs.size());
  for (const BackboneInputSpec::NodeSpec& spec : spec_.path.node_specs) {
    if (spec.point_index >= input.size()) {
      out.error = "backbone unsupported: node spec point index is out of range";
      return out;
    }
    if (spec.support_kind != SupportKind::kPole && spec.support_kind != SupportKind::kMidair &&
        spec.support_kind != SupportKind::kExternal && spec.support_kind != SupportKind::kGround) {
      out.error = "backbone unsupported: node specs require pole, midair, external, or ground support";
      return out;
    }
    if (spec.has_tangent_hint) {
      Vec3d tangent = spec.tangent_hint;
      if (!NormalizeXY(&tangent)) {
        out.error = "backbone unsupported: node spec tangent hint is zero";
        return out;
      }
    }
    if (!spec_by_point.emplace(spec.point_index, &spec).second) {
      out.error = "backbone unsupported: duplicate node spec";
      return out;
    }
  }
  // 指定方向を先に正規化し、以降は常に生成方向のindexだけを扱う。
  if (spec_.direction_mode == PathDirectionMode::kReverse) {
    std::reverse(guide.begin(), guide.end());
    std::unordered_map<std::size_t, const BackboneInputSpec::NodeSpec*> reversed{};
    reversed.reserve(spec_by_point.size());
    for (const auto& item : spec_by_point) {
      reversed.emplace(guide.size() - 1 - item.first, item.second);
    }
    spec_by_point.swap(reversed);
  }
  for (std::size_t guide_index = 0; guide_index < guide.size(); ++guide_index) {
    if (spec_by_point.find(guide_index) != spec_by_point.end()) {
      continue;
    }
    if (state_.view().backbone_node_at(guide[guide_index]) != nullptr) {
      out.error = "backbone unsupported: existing support requires an explicit node reference";
      return out;
    }
  }
  // guide segmentへinterval supportとavoid detourを挿入し、実際に生成する点列を作る。
  std::vector<Vec3d> pts{};
  std::vector<std::size_t> guide_by_local{};
  std::vector<SupportKind> support_by_local{};
  pts.reserve(guide.size());
  guide_by_local.reserve(guide.size());
  support_by_local.reserve(guide.size());
  auto push_point = [&](const Vec3d& p, std::size_t guide_index, SupportKind support = SupportKind::kPole) {
    pts.push_back(p);
    guide_by_local.push_back(guide_index);
    support_by_local.push_back(support);
  };
  auto inserted_support_for_segment = [&](std::size_t a, std::size_t b) {
    const auto spec_a = spec_by_point.find(a);
    const auto spec_b = spec_by_point.find(b);
    if (spec_a == spec_by_point.end() || spec_b == spec_by_point.end()) {
      return SupportKind::kPole;
    }
    const SupportKind support = spec_a->second->support_kind;
    return support == spec_b->second->support_kind && ownerless_support(support) ? support : SupportKind::kPole;
  };
  if (!guide.empty()) {
    push_point(guide.front(), 0);
    for (std::size_t i = 0; i + 1 < guide.size(); ++i) {
      const Vec3d a = guide[i];
      Vec3d b = guide[i + 1];
      if (i + 2 < guide.size() && spec_by_point.find(i + 1) == spec_by_point.end()) {
        Vec3d detoured{};
        if (detour_internal_vertex(guide[i], guide[i + 1], guide[i + 2], spec_.constraints.avoid_points,
                                   spec_.constraints.avoid_radius_m, &detoured)) {
          b = detoured;
          guide[i + 1] = detoured;
        }
      }
      const SupportKind inserted_support = inserted_support_for_segment(i, i + 1);
      const Vec3d seg = b - a;
      constexpr double kIntervalEps = kLengthToleranceM;
      const double len = Length(seg);
      std::vector<segment_insert> inserts{};
      if (spec_.interval_m > 0.0 && len > kIntervalEps) {
        for (std::size_t step = 1;; ++step) {
          const double dist = spec_.interval_m * static_cast<double>(step);
          if (dist >= len - kIntervalEps) {
            break;
          }
          const double t = std::clamp(dist / len, 0.0, 1.0);
          inserts.push_back({t, {a.x + seg.x * t, a.y + seg.y * t, a.z + seg.z * t}, inserted_support, false});
        }
      }
      EditResult<std::size_t> avoid =
          avoid_detours_for_segment(a, b, spec_.constraints.avoid_points, spec_.constraints.avoid_radius_m,
                                    inserted_support, &inserts);
      if (!avoid.ok) {
        out.error = avoid.error;
        return out;
      }
      std::sort(inserts.begin(), inserts.end(), [](const segment_insert& lhs, const segment_insert& rhs) {
        if (std::abs(lhs.t - rhs.t) > kUnitlessTolerance) {
          return lhs.t < rhs.t;
        }
        const auto len2 = [](const Vec3d& p) { return p.x * p.x + p.y * p.y + p.z * p.z; };
        return len2(lhs.p) < len2(rhs.p);
      });
      std::vector<segment_insert> unique_inserts{};
      unique_inserts.reserve(inserts.size());
      const auto same_point = [](const Vec3d& lhs, const Vec3d& rhs) {
        const Vec3d d = lhs - rhs;
        return d.x * d.x + d.y * d.y + d.z * d.z <= 1e-18;
      };
      for (const segment_insert& item : inserts) {
        if (!unique_inserts.empty() && std::abs(unique_inserts.back().t - item.t) <= kUnitlessTolerance &&
            unique_inserts.back().support == item.support) {
          if (item.detour && !unique_inserts.back().detour) {
            unique_inserts.back() = item;
          }
          continue;
        }
        const bool duplicate = !unique_inserts.empty() && unique_inserts.back().support == item.support &&
                               same_point(unique_inserts.back().p, item.p);
        if (duplicate) {
          continue;
        }
        unique_inserts.push_back(item);
      }
      for (const segment_insert& item : unique_inserts) {
        push_point(item.p, bad, item.support);
      }
      push_point(b, i + 1);
    }
  }
  // 自動生成された近接supportだけを畳み、明示点と固定点は残す。
  if (pts.size() > 2 && !spec_.pole_placement.pin_vertices) {
    constexpr double kAutoCollapseDistanceM = 1.5;
    constexpr double kAutoCollapseDistanceSq = kAutoCollapseDistanceM * kAutoCollapseDistanceM;
    auto is_auto_generic = [&](std::size_t index) {
      if (index >= guide_by_local.size() || index >= support_by_local.size()) {
        return false;
      }
      const std::size_t guide_index = guide_by_local[index];
      return guide_index != bad && support_by_local[index] == SupportKind::kPole &&
             spec_by_point.find(guide_index) == spec_by_point.end();
    };
    auto is_endpoint = [&](std::size_t index) {
      const std::size_t guide_index = guide_by_local[index];
      return guide_index == 0 || guide_index + 1 == guide.size();
    };
    std::vector<bool> drop(pts.size(), false);
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      if (drop[i] || !is_auto_generic(i) || !is_auto_generic(i + 1)) {
        continue;
      }
      const Vec3d d = pts[i + 1] - pts[i];
      const double dist_sq = d.x * d.x + d.y * d.y + d.z * d.z;
      if (dist_sq <= 1e-18 || dist_sq >= kAutoCollapseDistanceSq) {
        continue;
      }
      const bool a_endpoint = is_endpoint(i);
      const bool b_endpoint = is_endpoint(i + 1);
      if (a_endpoint && b_endpoint) {
        continue;
      }
      drop[a_endpoint ? i + 1 : i] = true;
    }
    if (std::any_of(drop.begin(), drop.end(), [](bool item) { return item; })) {
      std::vector<Vec3d> kept_pts{};
      std::vector<std::size_t> kept_guide{};
      std::vector<SupportKind> kept_support{};
      kept_pts.reserve(pts.size());
      kept_guide.reserve(guide_by_local.size());
      kept_support.reserve(support_by_local.size());
      for (std::size_t i = 0; i < pts.size(); ++i) {
        if (drop[i]) {
          continue;
        }
        kept_pts.push_back(pts[i]);
        kept_guide.push_back(guide_by_local[i]);
        kept_support.push_back(support_by_local[i]);
      }
      pts = std::move(kept_pts);
      guide_by_local = std::move(kept_guide);
      support_by_local = std::move(kept_support);
    }
  }
  std::vector<std::size_t> local_by_guide(guide.size(), bad);
  for (std::size_t i = 0; i < guide_by_local.size(); ++i) {
    if (guide_by_local[i] != bad && guide_by_local[i] < local_by_guide.size()) {
      local_by_guide[guide_by_local[i]] = i;
    }
  }
  local_by_input_.assign(input.size(), bad);
  for (std::size_t i = 0; i < input.size(); ++i) {
    const std::size_t guide_index = (spec_.direction_mode == PathDirectionMode::kReverse) ? input.size() - 1 - i : i;
    local_by_input_[i] = guide_index < local_by_guide.size() ? local_by_guide[guide_index] : bad;
  }
  // 点列をnodeへ変換し、明示された既存support identityを解決する。
  g_.nodes.reserve(pts.size());
  for (std::size_t i = 0; i < pts.size(); ++i) {
    node n{};
    n.id = i;
    n.pos = pts[i];
    n.support = support_by_local[i];
    n.on_route = true;
    const std::size_t guide_index = guide_by_local[i];
    if (guide_index != bad) {
      const bool endpoint = guide_index == 0 || guide_index + 1 == guide.size();
      n.pinned = spec_.pole_placement.pin_vertices || (spec_.pole_placement.pin_endpoints && endpoint);
    }
    if (guide_index != bad) {
      const auto spec_it = spec_by_point.find(guide_index);
      if (spec_it == spec_by_point.end()) {
        g_.nodes.push_back(n);
        continue;
      }
      if (spec_it->second->has_tangent_hint) {
        Vec3d tangent = spec_it->second->tangent_hint;
        (void)NormalizeXY(&tangent);
        n.has_tangent = true;
        n.tangent = tangent;
      }
      n.explicit_support = true;
      n.support = spec_it->second->support_kind;
      if (n.support == SupportKind::kMidair || n.support == SupportKind::kExternal ||
          n.support == SupportKind::kGround) {
        if (spec_it->second->node_id == kInvalidObjectId) {
          g_.nodes.push_back(n);
          continue;
        }
        const SavedBackboneNode* saved = state_.view().backbone_node(spec_it->second->node_id);
        if (saved != nullptr && saved->pole_id == kInvalidObjectId && saved->support_kind == n.support) {
          n.saved = saved->node_id;
          n.pos = saved->position;
          n.is_new = false;
          if (saved_node_has_live_incident(state_, saved->node_id)) {
            n.has_source_edge = saved->has_source_edge;
            n.source_edge_node_a = saved->source_edge_node_a;
            n.source_edge_node_b = saved->source_edge_node_b;
            n.source_edge_t = saved->source_edge_t;
            n.bundle_modes = saved->bundle_modes;
          }
          g_.nodes.push_back(n);
          continue;
        }
        const SupportNode* pending = state_.view().pending_support_node(spec_it->second->node_id);
        if (pending != nullptr && pending->support_kind == n.support) {
          n.pos = pending->position;
          n.bundle_modes = pending->bundle_modes;
          n.has_source_edge = pending->has_source_edge;
          n.source_edge_node_a = pending->source_edge_node_a_id;
          n.source_edge_node_b = pending->source_edge_node_b_id;
          n.source_edge_t = pending->source_edge_t;
          const SavedBackboneNode* resolved = nullptr;
          if (pending->saved_backbone_node_id != kInvalidObjectId) {
            resolved = state_.view().backbone_node(pending->saved_backbone_node_id);
          }
          if (resolved == nullptr) {
            resolved = saved_source_node_for(state_, *pending);
          }
          if (resolved != nullptr && resolved->pole_id == kInvalidObjectId && resolved->support_kind == n.support) {
            n.saved = resolved->node_id;
            n.pos = resolved->position;
            n.is_new = false;
            n.has_source_edge = resolved->has_source_edge;
            n.source_edge_node_a = resolved->source_edge_node_a;
            n.source_edge_node_b = resolved->source_edge_node_b;
            n.source_edge_t = resolved->source_edge_t;
          }
          if (pending->has_tangent_hint) {
            Vec3d tangent = pending->tangent_hint;
            if (NormalizeXY(&tangent)) {
              n.has_tangent = true;
              n.tangent = tangent;
            }
          }
          g_.nodes.push_back(n);
          continue;
        }
        if (saved == nullptr || saved->pole_id != kInvalidObjectId || saved->support_kind != n.support) {
          out.error = "backbone state conflict: unknown node reference";
          return out;
        }
      }
      if (spec_it->second->node_id == kInvalidObjectId) {
        g_.nodes.push_back(n);
        continue;
      }
      const SupportNode* pending_pole = state_.view().pending_support_node(spec_it->second->node_id);
      ObjectId pole_id = spec_it->second->node_id;
      ObjectId saved_node_id = kInvalidObjectId;
      if (pending_pole != nullptr && pending_pole->support_kind == SupportKind::kPole &&
          pending_pole->pole_id != kInvalidObjectId) {
        pole_id = pending_pole->pole_id;
        n.bundle_modes = pending_pole->bundle_modes;
        saved_node_id = pending_pole->saved_backbone_node_id;
      } else if (const SavedBackboneNode* saved_pole_node =
                     state_.view().backbone_node(spec_it->second->node_id);
                 saved_pole_node != nullptr && saved_pole_node->support_kind == SupportKind::kPole &&
                 saved_pole_node->pole_id != kInvalidObjectId) {
        pole_id = saved_pole_node->pole_id;
        saved_node_id = saved_pole_node->node_id;
      }
      const Pole* pole = state_.view().poles().find(pole_id);
      if (pole == nullptr) {
        out.error = "backbone state conflict: unknown node reference";
        return out;
      }
      n.pole = pole->id;
      n.pos = pole->world_transform.position;
      if (saved_node_id != kInvalidObjectId) {
        n.saved = saved_node_id;
      } else if (const SavedBackboneNode* saved = state_.view().backbone_node_for_pole(pole->id); saved != nullptr) {
        n.saved = saved->node_id;
      } else {
        out.error = "backbone unsupported: saved backbone graph missing for existing pole";
        return out;
      }
      n.is_new = false;
    }
    g_.nodes.push_back(n);
  }
  // requested route本体のlinkを生成する。
  g_.links.reserve(pts.size() > 0 ? pts.size() - 1 : 0);
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    link edge{};
    edge.id = i;
    edge.a = i;
    edge.b = i + 1;
    edge.route = 0;
    edge.order = i;
    edge.dir = g_.nodes[i + 1].pos - g_.nodes[i].pos;
    edge.is_new = true;
    g_.links.push_back(edge);
  }
  const line_kinds of(spec_);
  std::unordered_map<ObjectId, std::size_t> local_by_saved{};
  for (const node& n : g_.nodes) {
    if (n.saved != kInvalidObjectId) {
      local_by_saved[n.saved] = n.id;
    }
  }
  auto has_requested_saved_pair = [&](ObjectId a, ObjectId b) {
    if (a == kInvalidObjectId || b == kInvalidObjectId) {
      return false;
    }
    const ObjectId lo = std::min(a, b);
    const ObjectId hi = std::max(a, b);
    for (const link& edge : g_.links) {
      if (!edge.is_new || edge.a >= g_.nodes.size() || edge.b >= g_.nodes.size()) {
        continue;
      }
      const ObjectId ea = g_.nodes[edge.a].saved;
      const ObjectId eb = g_.nodes[edge.b].saved;
      if (ea == kInvalidObjectId || eb == kInvalidObjectId) {
        continue;
      }
      if (std::min(ea, eb) == lo && std::max(ea, eb) == hi) {
        return true;
      }
    }
    return false;
  };
  auto local_for_saved = [&](ObjectId saved_node_id) -> std::size_t {
    if (const auto it = local_by_saved.find(saved_node_id); it != local_by_saved.end()) {
      return it->second;
    }
    const SavedBackboneNode* saved = state_.view().backbone_node(saved_node_id);
    if (saved == nullptr) {
      return bad;
    }
    node n{};
    n.id = g_.nodes.size();
    n.pos = saved->position;
    n.support = saved->support_kind;
    n.pole = saved->pole_id;
    n.saved = saved->node_id;
    n.is_new = false;
    n.has_source_edge = saved->has_source_edge;
    n.source_edge_node_a = saved->source_edge_node_a;
    n.source_edge_node_b = saved->source_edge_node_b;
    n.source_edge_t = saved->source_edge_t;
    n.bundle_modes = saved->bundle_modes;
    g_.nodes.push_back(n);
    local_by_saved[n.saved] = n.id;
    return n.id;
  };
  // 既存edgeはpairing判断のcontextとしてgraphへ加えるが、新規生成対象にはしない。
  std::unordered_set<ObjectId> context_edges{};
  const std::size_t route_node_count = pts.size();
  for (std::size_t i = 0; i < route_node_count && i < g_.nodes.size(); ++i) {
    // local_for_saved may append context nodes and reallocate g_.nodes.
    const node n = g_.nodes[i];
    if (n.saved == kInvalidObjectId) {
      continue;
    }
    const auto incident_it = state_.view().backbone_index().node_edges.find(n.saved);
    if (incident_it == state_.view().backbone_index().node_edges.end()) {
      continue;
    }
    for (ObjectId edge_id : incident_it->second) {
      if (context_edges.contains(edge_id)) {
        continue;
      }
      const SavedBackboneEdge* saved = state_.view().backbone_edge(edge_id);
      if (saved == nullptr || !saved_edge_is_live(state_, edge_id)) {
        continue;
      }
      if (has_requested_saved_pair(saved->node_a, saved->node_b)) {
        continue;
      }
      std::size_t a = local_for_saved(saved->node_a);
      std::size_t b = local_for_saved(saved->node_b);
      if (a == bad || b == bad || a == b) {
        continue;
      }
      bool reversed_context = false;
      const bool has_open_and_pair =
          has_saved_open_row_at_node(state_, of, n.saved) && has_saved_pair_row_at_node(state_, of, n.saved);
      const bool preserve_open_direction =
          has_open_and_pair && has_saved_pair_row_for_edge(state_, of, n.saved, saved->edge_id);
      // A route endpoint with exactly one saved incident edge is a continuation candidate.
      // Orient that context edge toward the route start or away from the route end so pairs
      // can decide continuity without changing saved edge direction or identity.
      if (!preserve_open_direction && ((i == 0 && b != n.id) || (i + 1 == route_node_count && a != n.id))) {
        std::swap(a, b);
        reversed_context = true;
      }
      link edge{};
      edge.id = g_.links.size();
      edge.a = a;
      edge.b = b;
      edge.route = route_node_count + g_.links.size() + 1;
      edge.order = saved->order;
      edge.dir = saved->dir;
      if (reversed_context) {
        edge.dir = ScaleVec(edge.dir, -1.0);
      }
      edge.saved = saved->edge_id;
      edge.is_new = false;
      g_.links.push_back(edge);
      context_edges.insert(edge_id);
    }
  }
  const std::size_t source_context_node_count = g_.nodes.size();
  for (std::size_t node_index = 0; node_index < source_context_node_count; ++node_index) {
    const node n = g_.nodes[node_index];
    const ObjectId source_a = saved_node_id_for(state_, n.source_edge_node_a);
    const ObjectId source_b = saved_node_id_for(state_, n.source_edge_node_b);
    if (!n.has_source_edge || source_a == kInvalidObjectId || source_b == kInvalidObjectId ||
        source_a == source_b) {
      continue;
    }
    const std::size_t a = local_for_saved(source_a);
    const std::size_t b = local_for_saved(source_b);
    if (a == bad || b == bad || n.id >= g_.nodes.size() || a == n.id || b == n.id) {
      out.error = "backbone unsupported: source edge context node is missing";
      return out;
    }
    const BackboneEdgeKey key{std::min(source_a, source_b), std::max(source_a, source_b)};
    const auto edge_it = state_.view().backbone_index().edge_by_nodes.find(key);
    if (edge_it == state_.view().backbone_index().edge_by_nodes.end()) {
      out.error = "backbone unsupported: source edge context is missing";
      return out;
    }
    const ObjectId edge_id = edge_it->second;
    if (!saved_edge_is_live(state_, edge_id)) {
      out.error = "backbone unsupported: source edge context is not live";
      return out;
    }
    const SavedBackboneEdge* saved = state_.view().backbone_edge(edge_id);
    if (saved == nullptr) {
      out.error = "backbone unsupported: source edge context is missing";
      return out;
    }
    const std::size_t source_route = g_.links.size() + 1;
    auto add_source_context = [&](std::size_t from, std::size_t to, std::size_t order) {
      link edge{};
      edge.id = g_.links.size();
      edge.a = from;
      edge.b = to;
      edge.route = source_route;
      edge.order = order;
      edge.dir = g_.nodes[to].pos - g_.nodes[from].pos;
      edge.saved = edge_id;
      edge.is_new = false;
      g_.links.push_back(edge);
    };
    add_source_context(a, n.id, 0);
    add_source_context(n.id, b, 1);
  }
  // route上の全nodeで許可されているBundleだけを今回の生成対象に残す。
  // A line that cannot run on a span is left out of it; the route is refused only
  // when that leaves it with no line at all.
  std::string reason{};
  bool any_line = false;
  active_bundle_indices_.reserve(spec_.bundles.size());
  for (std::size_t bundle_index = 0; bundle_index < spec_.bundles.size(); ++bundle_index) {
    bool allowed = true;
    const BundleTemplateId bundle_template_id = spec_.bundles[bundle_index].bundle_template_id;
    for (const node& n : g_.nodes) {
      if (!n.on_route) {
        continue;
      }
      const auto bundle_mode = std::find_if(n.bundle_modes.begin(), n.bundle_modes.end(),
                                            [&](const SupportNodeBundleMode& mode) {
                                              return mode.bundle_template_id == bundle_template_id;
                                            });
      if (!n.bundle_modes.empty() && bundle_mode == n.bundle_modes.end()) {
        allowed = false;
        break;
      }
      if (bundle_mode != n.bundle_modes.end() && bundle_mode->mode == BundleNodeMode::kNotPresent) {
        allowed = false;
        break;
      }
    }
    if (!allowed) continue;
    const BackboneBundleSpec& spec = spec_.bundles[bundle_index];
    const bool ahead_of_source = spec.existing_bundle_id == kInvalidObjectId &&
                                 std::ranges::any_of(g_.links, [&](const link& edge) {
                                   return edge.is_new && std::ranges::any_of(std::array{edge.a, edge.b}, [&](std::size_t end) {
                                            const node& at = g_.nodes[end];
                                            return at.has_source_edge && ownerless_support(at.support) &&
                                                   outnumbers_source(edge, at, spec);
                                          });
                                 });
    const bool drawn = !ahead_of_source &&
                       std::ranges::any_of(g_.links, [&](const link& edge) { return draws(edge, spec); });
    any_line = any_line || drawn;
    for (const link& edge : g_.links) {
      if (reason.empty() && edge.is_new) reason = blocked(edge, spec);
    }
    // A line already up stays in even where it ends here: its last pole still turns with the row.
    if (drawn || spec.existing_bundle_id != kInvalidObjectId) active_bundle_indices_.push_back(bundle_index);
  }
  if (!any_line && !reason.empty()) {
    out.error = "backbone requirement constraint: " + reason;
    return out;
  }
  out.value = true;
  out.ok = true;
  return out;
}

bool pipeline::runs(const link& edge, const BackboneBundleSpec& spec) const {
  return !spec.comes_and_goes ||
         LineRunsAt(state_.view().variation_settings(),
                    ScaleVec(g_.nodes[edge.a].pos + g_.nodes[edge.b].pos, 0.5), spec.placement_key);
}

bool pipeline::draws(const link& edge, const BackboneBundleSpec& spec) const {
  return edge.is_new && runs(edge, spec) && blocked(edge, spec).empty();
}

// A line feeds one branch at a place, or the branch's lines would meet there in
// a single point.
bool pipeline::outnumbers_source(const link& edge, const node& at, const BackboneBundleSpec& spec) const {
  const CoreView view = state_.view();
  const ObjectId source_a = saved_node_id_for(state_, at.source_edge_node_a);
  const ObjectId source_b = saved_node_id_for(state_, at.source_edge_node_b);
  const auto source = view.backbone_index().edge_by_nodes.find({std::min(source_a, source_b), std::max(source_a, source_b)});
  if (source == view.backbone_index().edge_by_nodes.end() ||
      own_line_on(view, source->second, drawn_line(spec).bundle) != kInvalidObjectId) return false;
  std::vector<branch_line> beside{};
  std::size_t ahead = 0;
  for (const BackboneBundleSpec& other : spec_.bundles) {
    if (other.bundle_template_id != spec.bundle_template_id || !runs(edge, other)) continue;
    if (&other < &spec && own_line_on(view, source->second, drawn_line(other).bundle) == kInvalidObjectId) ++ahead;
    beside.push_back(drawn_line(other));
  }
  return ahead >= free_source_lines(view, source->second, spec.bundle_template_id, beside).size();
}

std::string pipeline::blocked(const link& edge, const BackboneBundleSpec& spec) const {
  for (std::size_t end : {edge.a, edge.b}) {
    const node& at = g_.nodes[end];
    if (at.has_source_edge && ownerless_support(at.support) &&
        source_span_binding_for(state_, source_projection_for(state_, at, {{drawn_line(spec)}, 0}, 0)) == nullptr) {
      return "the line branched from does not carry " + bundle_label(state_, spec.bundle_template_id);
    }
    if (outnumbers_source(edge, at, spec)) {
      return "the line branched from has no more of " + bundle_label(state_, spec.bundle_template_id) + " to branch";
    }
  }
  const auto& held = state_.view().backbone_index().edge_bundles;
  const auto lines = held.find(saved_edge_for(state_, g_, edge));
  if (edge.saved != kInvalidObjectId || lines == held.end()) return {};
  for (ObjectId line_id : lines->second) {
    const SavedBackboneEdgeBundle* line = state_.view().backbone_edge_bundle(line_id);
    const Bundle* bundle = line == nullptr ? nullptr : state_.view().bundles().find(line->bundle_id);
    if (bundle != nullptr && bundle->bundle_template_id == spec.bundle_template_id &&
        (spec.placement_key == 0 || bundle->placement_key == spec.placement_key)) {
      return "these supports are already joined by " + bundle_label(state_, spec.bundle_template_id);
    }
  }
  return {};
}

EditResult<bool> pipeline::check() const {
  // graph全体とnode単位のmode指定が、対応可能なrouteを表しているか検証する。
  if (g_.nodes.size() < 2 || g_.links.empty()) {
    return unsupported("path needs at least two points");
  }
  if (spec_.bundles.empty()) {
    return unsupported("at least one bundle is required");
  }
  for (const BackboneSpec::NodeBundleModeSpec& mode : spec_.node_bundle_modes) {
    if (mode.point_index >= spec_.path.polyline.size()) {
      return unsupported("node bundle mode point index is out of range");
    }
    const auto bundle_it = std::find_if(spec_.bundles.begin(), spec_.bundles.end(), [&](const BackboneBundleSpec& bundle) {
      return bundle.bundle_template_id == mode.bundle_template_id;
    });
    if (bundle_it == spec_.bundles.end()) {
      return unsupported("node bundle mode references missing bundle");
    }
    if (mode.mode == BundleNodeMode::kPassThrough) {
      const std::size_t local = this->local(mode.point_index);
      if (local == bad || local >= g_.nodes.size()) {
        return unsupported("pass-through node mode point is missing");
      }
      if (has_current_route_pair_at(g_, local)) {
        continue;
      }
      if (g_.nodes[local].saved == kInvalidObjectId) {
        const std::size_t source_context_incidents =
            g_.nodes[local].has_source_edge ? context_incident_count_at(g_, local) : 0U;
        if (source_context_incidents + current_route_incident_count_at(g_, local) < 2) {
          return unsupported("pass-through node mode requires current route pair or saved source context");
        }
        continue;
      }
      const std::size_t saved_incidents =
          live_saved_incident_count(state_, g_.nodes[local].saved);
      if (saved_incidents + current_route_incident_count_at(g_, local) < 2) {
        return unsupported("pass-through node mode requires current route pair or saved junction context");
      }
      continue;
    }
    if (mode.mode != BundleNodeMode::kNotPresent) {
      return unsupported("node bundle mode is not supported");
    }
  }
  // detour処理後の最終routeがavoid制約を満たすことを確認する。
  if (!route_clear_of_avoid_points(g_, spec_.constraints.avoid_points, spec_.constraints.avoid_radius_m)) {
    return unsupported("avoid routing cannot satisfy the requested constraints");
  }
  if (needs_pole_type(g_)) {
    EditResult<PoleTypeId> resolved_type = pole_type_for(state_, spec_);
    if (!resolved_type.ok) {
      EditResult<bool> failed{};
      failed.error = resolved_type.error;
      return failed;
    }
  }
  // 使用するtemplateとPort bandを、state変更前にすべて解決できることを確認する。
  for (const BackboneBundleSpec& spec : spec_.bundles) {
    EditResult<spec_view> checked = view_for(state_, spec);
    if (!checked.ok) {
      EditResult<bool> failed{};
      failed.error = checked.error;
      return failed;
    }
  }
  EditResult<bool> bands = check_port_bands(state_, g_, spec_, active_bundle_indices_);
  if (!bands.ok) {
    return bands;
  }
  EditResult<bool> out{};
  out.value = true;
  out.ok = true;
  return out;
}

namespace {

// 既に繋がっている線どうしを柱で通すと輪になり、一本の路として保存できない。
std::optional<std::pair<std::size_t, std::size_t>> ring_closing_joint(
    const CoreState& state, const line_kinds& of, const graph& made, const pairs& planned) {
  std::vector<std::size_t> parent(planned.links.size());
  for (std::size_t i = 0; i < parent.size(); ++i) {
    parent[i] = i;
  }
  std::unordered_map<ObjectId, std::size_t> slot_by_edge{};
  auto root = [&](std::size_t slot) {
    while (parent[slot] != slot) {
      parent[slot] = parent[parent[slot]];
      slot = parent[slot];
    }
    return slot;
  };
  auto unite = [&](std::size_t lhs, std::size_t rhs) {
    const std::size_t left = root(lhs);
    const std::size_t right = root(rhs);
    if (left != right) {
      parent[right] = left;
    }
  };
  auto slot_for_edge = [&](ObjectId edge_id) {
    // Edges the saved joints already tie together share one slot.
    const ObjectId route = state.view().backbone_row_route(edge_id);
    const auto found = slot_by_edge.find(route);
    if (found != slot_by_edge.end()) {
      return found->second;
    }
    const std::size_t slot = parent.size();
    parent.push_back(slot);
    slot_by_edge.emplace(route, slot);
    return slot;
  };
  auto slot_for_link = [&](std::size_t link_id) {
    const link& edge = planned.links[link_id];
    return edge.saved == kInvalidObjectId ? link_id : slot_for_edge(edge.saved);
  };
  auto link_of_row = [&](std::size_t row_id) {
    if (row_id >= planned.rows.size() || !planned.rows[row_id].source.is_open ||
        planned.rows[row_id].source.id >= planned.opens.size()) {
      return bad;
    }
    return planned.opens[planned.rows[row_id].source.id].link;
  };
  std::vector<std::pair<std::size_t, std::size_t>> joints{};
  for (const pair& joined : planned.joins) {
    const ObjectId node_id = joined.node < made.nodes.size()
                                 ? made.nodes[joined.node].saved
                                 : kInvalidObjectId;
    // 既に通っている柱をそのまま作り直すだけなら、新しく輪を閉じてはいない。
    if (has_saved_pair_row_for_edges(state, of, node_id,
                                     planned.links[joined.left].saved,
                                     planned.links[joined.right].saved)) {
      continue;
    }
    joints.emplace_back(joined.left, joined.right);
  }
  // 鋭角のjumperも柱で線を通しているので、輪になりうる。
  for (const jumper& connected : planned.jumpers) {
    const std::size_t left = link_of_row(connected.row_a);
    const std::size_t right = link_of_row(connected.row_b);
    const ObjectId node_id = connected.node < made.nodes.size()
                                 ? made.nodes[connected.node].saved
                                 : kInvalidObjectId;
    if (left == bad || right == bad ||
        has_saved_pair_row_for_edges(state, of, node_id, planned.links[left].saved,
                                     planned.links[right].saved)) {
      continue;
    }
    joints.emplace_back(left, right);
  }
  std::optional<std::pair<std::size_t, std::size_t>> closing{};
  for (const auto& [left, right] : joints) {
    if (left >= planned.links.size() || right >= planned.links.size()) {
      continue;
    }
    if (root(slot_for_link(left)) != root(slot_for_link(right))) {
      unite(slot_for_link(left), slot_for_link(right));
      continue;
    }
    // 新しい線が既存の線へ戻った柱が、引き留めるのに自然な場所。
    if (planned.links[left].is_new != planned.links[right].is_new) {
      return std::make_pair(left, right);
    }
    if (!closing.has_value()) {
      closing = std::make_pair(left, right);
    }
  }
  return closing;
}

} // namespace

EditResult<pairs> pipeline::make(const graph& made) const {
  instrumentation::count_pair_build();
  const line_kinds of(spec_);
  auto plan = [&](const std::vector<std::pair<std::size_t, std::size_t>>& tied_off) {
  if (made.nodes.size() < 2 || made.links.empty()) {
    return unsupported_pairs("path needs at least two points");
  }

  EditResult<pairs> out{};
  out.value.links = made.links;
  std::vector<std::vector<std::size_t>> in(made.nodes.size());
  std::vector<std::vector<std::size_t>> out_links(made.nodes.size());
  for (link& edge : out.value.links) {
    if (edge.a >= made.nodes.size() || edge.b >= made.nodes.size()) {
      return unsupported_pairs("link endpoint is out of range");
    }
    if (!NormalizeXY(&edge.dir)) {
      return unsupported_pairs("zero length link");
    }
    out_links[edge.a].push_back(edge.id);
    in[edge.b].push_back(edge.id);
  }

  // 各nodeで一意に対応できるincoming/outgoingを同じrowへまとめる。
  std::vector<bool> aused(out.value.links.size(), false);
  std::vector<bool> bused(out.value.links.size(), false);
  for (const node& n : made.nodes) {
    std::vector<std::size_t> incoming = in[n.id];
    std::vector<std::size_t> outgoing = out_links[n.id];
    auto link_less = [&](std::size_t lhs, std::size_t rhs) {
      const link& a = out.value.links[lhs];
      const link& b = out.value.links[rhs];
      if (a.route != b.route) {
        return a.route < b.route;
      }
      if (a.order != b.order) {
        return a.order < b.order;
      }
      return a.id < b.id;
    };
    std::sort(incoming.begin(), incoming.end(), link_less);
    std::sort(outgoing.begin(), outgoing.end(), link_less);
    auto is_candidate = [&](std::size_t left, std::size_t right) {
      const link& a = out.value.links[left];
      const link& b = out.value.links[right];
      if (std::find(tied_off.begin(), tied_off.end(),
                    std::make_pair(left, right)) != tied_off.end()) {
        return false;
      }
      if (row_continuity_input_.has_value()) {
        return has_explicit_continuity_pair(row_continuity_input_, n.saved,
                                            a.saved, b.saved);
      }
      if (is_saved_pair_continuation(state_, of, n, a, b)) {
        return true;
      }
      const bool a_connected =
          a.saved != kInvalidObjectId && n.saved != kInvalidObjectId &&
          has_saved_pair_row_for_edge(state_, of, n.saved, a.saved);
      const bool b_connected =
          b.saved != kInvalidObjectId && n.saved != kInvalidObjectId &&
          has_saved_pair_row_for_edge(state_, of, n.saved, b.saved);
      if (a_connected || b_connected) {
        return false;
      }
      if (a.is_new && b.is_new) {
        return true;
      }
      return is_promoted_open_continuation(state_, of, n, a, b);
    };

    for (std::size_t left : incoming) {
      if (bused[left]) {
        continue;
      }
      int candidate_count = 0;
      for (std::size_t right : outgoing) {
        if (aused[right]) {
          continue;
        }
        if (!is_candidate(left, right)) {
          continue;
        }
        ++candidate_count;
      }
      if (candidate_count != 1) {
        continue;
      }
      std::size_t matched = bad;
      for (std::size_t right : outgoing) {
        if (aused[right]) {
          continue;
        }
        if (!is_candidate(left, right)) {
          continue;
        }
        matched = right;
      }
      if (matched == bad) {
        continue;
      }
      int reverse_candidate_count = 0;
      for (std::size_t candidate_left : incoming) {
        if (!bused[candidate_left] &&
            is_candidate(candidate_left, matched)) {
          ++reverse_candidate_count;
        }
      }
      if (reverse_candidate_count != 1) {
        continue;
      }
      const link& a = out.value.links[left];
      const link& b = out.value.links[matched];
      const double interior_angle = interior_angle_deg(a, b);
      if (interior_angle <= kAngleToleranceDeg) {
        return unsupported_pairs("zero angle route reversal");
      }
      // 急角度はpass-through rowへ畳まず、2つのopen rowとjumperとして表す。
      if (IsSharpBackboneInteriorAngle(interior_angle)) {
        bused[left] = true;
        aused[matched] = true;
        if (out.value.links[left].brow != bad || out.value.links[matched].arow != bad) {
          return unsupported_pairs("incident already used");
        }
        const std::size_t left_row =
            add_open(&out.value, n.id, left, ComputeLateralAxis(out.value.links[left].dir));
        const std::size_t right_row =
            add_open(&out.value, n.id, matched, ComputeLateralAxis(out.value.links[matched].dir));
        out.value.links[left].brow = left_row;
        out.value.links[matched].arow = right_row;
        Vec3d node_forward = ScaleVec(a.dir, -1.0) + b.dir;
        if (!NormalizeXY(&node_forward)) {
          return unsupported_pairs("zero length sharp corner bisector");
        }
        out.value.jumpers.push_back(jumper{n.id, left_row, right_row, interior_angle, node_forward});
        continue;
      }
      const bool promoted_pair = is_promoted_open_continuation(state_, of, n, a, b);
      const bool canonical_saved_pair = is_saved_pair_continuation(state_, of, n, a, b) || promoted_pair;
      const Vec3d pair_axis = canonical_saved_pair
                                  ? canonical_pair_axis(out.value.links[left], out.value.links[matched], n.id)
                                  : out.value.links[left].dir + out.value.links[matched].dir;
      Vec3d row_axis = ComputeLateralAxis(pair_axis);
      if (!NormalizeXY(&row_axis)) {
        return unsupported_pairs("zero length pair tangent sum");
      }
      bused[left] = true;
      aused[matched] = true;
      if (out.value.links[left].brow != bad || out.value.links[matched].arow != bad) {
        return unsupported_pairs("incident already used");
      }
      const std::size_t row_id = add_pair(&out.value, n.id, left, matched, row_axis);
      out.value.links[left].brow = row_id;
      out.value.links[matched].arow = row_id;
    }

    // pairにならなかったincident linkには、それぞれ独立したopen rowを割り当てる。
    for (std::size_t link_id : outgoing) {
      if (aused[link_id]) {
        continue;
      }
      aused[link_id] = true;
      if (out.value.links[link_id].arow != bad) {
        return unsupported_pairs("incident already used");
      }
      out.value.links[link_id].arow =
          add_open(&out.value, n.id, link_id, ComputeLateralAxis(out.value.links[link_id].dir));
    }
    for (std::size_t link_id : incoming) {
      if (bused[link_id]) {
        continue;
      }
      bused[link_id] = true;
      if (out.value.links[link_id].brow != bad) {
        return unsupported_pairs("incident already used");
      }
      out.value.links[link_id].brow =
          add_open(&out.value, n.id, link_id, ComputeLateralAxis(out.value.links[link_id].dir));
    }
  }

  for (const link& edge : out.value.links) {
    if (edge.arow == bad || edge.brow == bad) {
      return unsupported_pairs("link row is unresolved");
    }
  }
  // terminal open rowの軸を隣接pairへ揃え、後段のPort配置方向を安定させる。
  align_terminal_open_rows_to_pairs(&out.value);
  out.ok = true;
  return out;
  };

  std::vector<std::pair<std::size_t, std::size_t>> tied_off{};
  for (std::size_t attempt = 0; attempt <= made.links.size(); ++attempt) {
    EditResult<pairs> planned = plan(tied_off);
    if (!planned.ok || row_continuity_input_.has_value()) {
      return planned;
    }
    const auto closing = ring_closing_joint(state_, of, made, planned.value);
    if (!closing.has_value()) {
      return planned;
    }
    tied_off.push_back(*closing);
  }
  return unsupported_pairs("route closes on itself");
}

EditResult<bool> pipeline::check(const pairs& ps) const {
  // pairingが参照する既存node/edge identityを解決し、欠落をstate変更前に止める。
  std::vector<ObjectId> node_id_by_local(g_.nodes.size(), kInvalidObjectId);
  for (std::size_t i = 0; i < g_.nodes.size(); ++i) {
    node_id_by_local[i] = g_.nodes[i].saved;
    if (g_.nodes[i].saved != kInvalidObjectId && state_.view().backbone_node(g_.nodes[i].saved) == nullptr) {
      return unsupported("saved backbone node is missing");
    }
  }
  std::vector<SavedBackboneEdgeRef> edge_by_link(ps.links.size());
  for (const link& edge : ps.links) {
    if (edge.id >= edge_by_link.size()) {
      continue;
    }
    edge_by_link[edge.id] = ref_for_existing_edge(state_, g_, edge);
    if (edge.saved != kInvalidObjectId && edge_by_link[edge.id].edge_id == kInvalidObjectId) {
      EditResult<bool> failed{};
      failed.error = "backbone internal: backbone graph: context link saved edge missing";
      return failed;
    }
  }
  // 新規routeが実際に使用するrowだけを抽出し、PoleとPort bandを検証する。
  std::vector<bool> active_rows(ps.rows.size(), false);
  for (const link& edge : ps.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.arow < active_rows.size()) {
      active_rows[edge.arow] = true;
    }
    if (edge.brow < active_rows.size()) {
      active_rows[edge.brow] = true;
    }
  }
  for (const row& r : ps.rows) {
    if (r.node >= g_.nodes.size()) {
      return unsupported("row node missing");
    }
    if (r.id >= active_rows.size() || !active_rows[r.id]) {
      continue;
    }
    const bool ownerless = ownerless_support(g_.nodes[r.node].support);
    ObjectId pole_id = kInvalidObjectId;
    const PoleTypeDefinition* new_pole_type = nullptr;
    if (!ownerless && g_.nodes[r.node].is_new) {
      EditResult<PoleTypeId> resolved_type = pole_type_for(state_, spec_);
      if (!resolved_type.ok) {
        EditResult<bool> failed{};
        failed.error = resolved_type.error;
        return failed;
      }
      const auto type_it = state_.view().pole_types().find(resolved_type.value);
      if (type_it == state_.view().pole_types().end()) {
        return unsupported("pole type missing");
      }
      new_pole_type = &type_it->second;
    } else if (!ownerless) {
      pole_id = g_.nodes[r.node].pole;
      if (pole_id == kInvalidObjectId || state_.view().poles().find(pole_id) == nullptr) {
        return unsupported("active row pole missing");
      }
    }
    for (std::size_t bundle_index = 0; bundle_index < active_bundle_indices_.size(); ++bundle_index) {
      const std::size_t spec_index = active_bundle_indices_[bundle_index];
      if (spec_index >= spec_.bundles.size()) {
        return unsupported("active bundle index is invalid");
      }
      const BackboneBundleSpec& bundle_spec = spec_.bundles[spec_index];
      if (std::ranges::none_of(ps.links, [&](const link& edge) {
            return (edge.arow == r.id || edge.brow == r.id) && draws(edge, bundle_spec);
          })) continue;
      EditResult<spec_view> v = view_for(state_, bundle_spec);
      if (!v.ok) {
        EditResult<bool> failed{};
        failed.error = v.error;
        return failed;
      }
      std::vector<PortPlacementBand> bands(static_cast<std::size_t>(v.value.count));
      if (!ownerless) {
        EditResult<std::vector<PortPlacementBand>> resolved_bands =
            new_pole_type == nullptr
                ? bands_for(state_, pole_id, v.value)
                : SelectPortPlacementBands(*new_pole_type, v.value.tmpl->category, v.value.layer, v.value.count);
        if (!resolved_bands.ok) {
          EditResult<bool> failed{};
          failed.error = resolved_bands.error;
          return failed;
        }
        bands = std::move(resolved_bands.value);
      }
    }
  }
  EditResult<bool> out{};
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<std::vector<pipeline::PromotionPlanEntry>> pipeline::plan_promotions(const pairs& ps) const {
  EditResult<std::vector<PromotionPlanEntry>> out{};

  std::vector<ObjectId> node_id_by_local(g_.nodes.size(), kInvalidObjectId);
  for (std::size_t i = 0; i < g_.nodes.size(); ++i) {
    node_id_by_local[i] = g_.nodes[i].saved;
  }

  auto edge_bundle_for_spec = [&](ObjectId edge_id, const BackboneBundleSpec& spec, int merge_count,
                                  double merge_spacing_m,
                                  ObjectId* bundle_id) -> EditResult<ObjectId> {
    EditResult<ObjectId> found{};
    found.value = kInvalidObjectId;
    found.ok = true;
    if (bundle_id != nullptr) {
      *bundle_id = kInvalidObjectId;
    }
    const auto bundles_it = state_.view().backbone_index().edge_bundles.find(edge_id);
    if (bundles_it == state_.view().backbone_index().edge_bundles.end()) {
      return found;
    }
    ObjectId merged_edge_bundle = kInvalidObjectId;
    ObjectId merged_bundle = kInvalidObjectId;
    double merged_gap_m = std::numeric_limits<double>::infinity();
    for (ObjectId edge_bundle_id : bundles_it->second) {
      const SavedBackboneEdgeBundle* edge_bundle = state_.view().backbone_edge_bundle(edge_bundle_id);
      const Bundle* bundle = edge_bundle == nullptr ? nullptr : state_.view().bundles().find(edge_bundle->bundle_id);
      if (bundle == nullptr || bundle->bundle_template_id != spec.bundle_template_id) {
        continue;
      }
      if (spec.source_bundle_id != kInvalidObjectId && bundle->id != spec.source_bundle_id) {
        continue;
      }
      if (spec.placement_key != 0 && bundle->placement_key != spec.placement_key) {
        // 同じ名目取付位置の別ルートは共有rowへ合流できるが、同じkeyの相手を優先する。
        if (bundle_merges_into_spec_row(state_, *bundle, spec, merge_count, merge_spacing_m) &&
            anchor_gap_m(state_, *bundle, spec) < merged_gap_m) {
          merged_gap_m = anchor_gap_m(state_, *bundle, spec);
          merged_edge_bundle = edge_bundle_id;
          merged_bundle = bundle->id;
        }
        continue;
      }
      if (found.value != kInvalidObjectId) {
        found.ok = false;
        found.error = "backbone unsupported: ambiguous promoted bundle placement";
        return found;
      }
      found.value = edge_bundle_id;
      if (bundle_id != nullptr) {
        *bundle_id = bundle->id;
      }
    }
    if (found.value == kInvalidObjectId) {
      found.value = merged_edge_bundle;
      if (bundle_id != nullptr) {
        *bundle_id = merged_bundle;
      }
    }
    return found;
  };

  auto binding_for = [&](const SavedBackboneRowKey& open_key, ObjectId edge_bundle_id,
                         std::size_t lane_index) -> EditResult<const SavedBackbonePortBinding*> {
    EditResult<const SavedBackbonePortBinding*> found{};
    found.value = nullptr;
    found.ok = true;
    for (const SavedBackbonePortBinding* binding :
         state_.view().backbone_port_bindings_for_row(open_key, lane_index)) {
      if (binding == nullptr || binding->edge_bundle_id != edge_bundle_id) {
        continue;
      }
      if (found.value != nullptr) {
        found.ok = false;
        found.error = "backbone unsupported: ambiguous promoted open row binding";
        return found;
      }
      found.value = binding;
    }
    return found;
  };

  // 既存open rowの正本bindingから、昇格後も引き継ぐPort identityをlaneごとに収集する。
  auto plan_existing_row = [&](std::size_t row_id,
                               const link& existing) -> bool {
    if (row_id >= ps.rows.size()) {
      out.error = "backbone unsupported: promoted row is missing";
      return false;
    }
    const row& r = ps.rows[row_id];
    if (r.node >= node_id_by_local.size() ||
        existing.saved == kInvalidObjectId ||
        !has_saved_open_row_for_edge(state_, line_kinds(spec_), node_id_by_local[r.node],
                                     existing.saved)) {
      return true;
    }
    SavedBackboneRowKey open_key{};
    open_key.node_id = node_id_by_local[r.node];
    open_key.edge_id = existing.saved;

    for (std::size_t spec_index : active_bundle_indices_) {
      if (spec_index >= spec_.bundles.size()) {
        out.error = "backbone unsupported: active bundle index is invalid";
        return false;
      }
      const BackboneBundleSpec& spec = spec_.bundles[spec_index];
      EditResult<spec_view> v = view_for(state_, spec);
      if (!v.ok) {
        out.error = v.error;
        return false;
      }
      ObjectId bundle_id = kInvalidObjectId;
      EditResult<ObjectId> edge_bundle = edge_bundle_for_spec(
          existing.saved, spec, v.value.count, v.value.spacing_m, &bundle_id);
      if (!edge_bundle.ok) {
        out.error = edge_bundle.error;
        return false;
      }
      if (edge_bundle.value == kInvalidObjectId || bundle_id == kInvalidObjectId) {
        continue;
      }
      for (int lane = 0; lane < v.value.count; ++lane) {
        EditResult<const SavedBackbonePortBinding*> binding =
            binding_for(open_key, edge_bundle.value, static_cast<std::size_t>(lane));
        if (!binding.ok) {
          out.error = binding.error;
          return false;
        }
        if (binding.value == nullptr ||
            std::ranges::any_of(
                state_.view().backbone_row_continuities_for_node(open_key.node_id),
                [&](const SavedBackboneRowContinuity* held) {
                  return continuity_contains(*held, edge_bundle.value, static_cast<std::size_t>(lane));
                })) {
          continue;
        }
        PromotionPlanEntry entry{};
        entry.row = row_id;
        entry.spec_index = spec_index;
        entry.lane_index = static_cast<std::size_t>(lane);
        entry.row_key = open_key;
        entry.existing_edge_bundle_id = edge_bundle.value;
        entry.existing_bundle_id = bundle_id;
        entry.placement_key = spec.placement_key;
        entry.port_id = binding.value->port_id;
        const auto duplicate = std::find_if(out.value.begin(), out.value.end(), [&](const PromotionPlanEntry& item) {
          return item.row == entry.row && item.spec_index == entry.spec_index &&
                 item.lane_index == entry.lane_index;
        });
        if (duplicate != out.value.end()) {
          out.error = "backbone unsupported: duplicate promoted pair placement";
          return false;
        }
        out.value.push_back(entry);
      }
    }
    return true;
  };

  // 通常のpair rowと急角度jumperの両方から、既存側rowのpromotionを計画する。
  for (const row& r : ps.rows) {
    if (r.source.is_open || r.source.id >= ps.joins.size() ||
        r.node >= node_id_by_local.size()) {
      continue;
    }
    const pair& join = ps.joins[r.source.id];
    const link* left =
        join.left < ps.links.size() ? &ps.links[join.left] : nullptr;
    const link* right =
        join.right < ps.links.size() ? &ps.links[join.right] : nullptr;
    if (left == nullptr || right == nullptr ||
        left->is_new == right->is_new) {
      continue;
    }
    const link& existing = left->is_new ? *right : *left;
    if (!plan_existing_row(r.id, existing)) {
      return out;
    }
  }
  for (const jumper& connected : ps.jumpers) {
    if (connected.row_a >= ps.rows.size() ||
        connected.row_b >= ps.rows.size()) {
      continue;
    }
    const row& row_a = ps.rows[connected.row_a];
    const row& row_b = ps.rows[connected.row_b];
    if (!row_a.source.is_open || !row_b.source.is_open ||
        row_a.source.id >= ps.opens.size() ||
        row_b.source.id >= ps.opens.size()) {
      continue;
    }
    const std::size_t link_a = ps.opens[row_a.source.id].link;
    const std::size_t link_b = ps.opens[row_b.source.id].link;
    if (link_a >= ps.links.size() || link_b >= ps.links.size() ||
        ps.links[link_a].is_new == ps.links[link_b].is_new) {
      continue;
    }
    const bool a_existing = !ps.links[link_a].is_new;
    if (!plan_existing_row(a_existing ? connected.row_a : connected.row_b,
                           a_existing ? ps.links[link_a]
                                      : ps.links[link_b])) {
      return out;
    }
  }

  // A line runs on as one line. Where its two ends meet two different ones it
  // continues the first and stops beside the other, and it never continues one that
  // already runs between the same two supports.
  std::unordered_set<ObjectId> continued{};
  for (std::size_t spec_index : active_bundle_indices_) {
    continued.insert(spec_.bundles[spec_index].existing_bundle_id);
  }
  for (std::size_t spec_index : active_bundle_indices_) {
    const BackboneBundleSpec& spec = spec_.bundles[spec_index];
    ObjectId runs_on_as = spec.existing_bundle_id;
    for (const PromotionPlanEntry& entry : out.value) {
      if (entry.spec_index != spec_index || spec.existing_bundle_id != kInvalidObjectId ||
          continued.contains(entry.existing_bundle_id) ||
          std::ranges::any_of(ps.links, [&](const link& edge) {
            return edge.is_new && draws(edge, spec) &&
                   edge_bundle_for(state_, g_, edge, entry.existing_bundle_id) != kInvalidObjectId;
          })) continue;
      const Bundle* bundle = state_.view().bundles().find(entry.existing_bundle_id);
      const bool same_line = bundle != nullptr && bundle->placement_key == spec.placement_key;
      if (runs_on_as == kInvalidObjectId || same_line) runs_on_as = entry.existing_bundle_id;
      if (same_line) break;
    }
    continued.insert(runs_on_as);
    std::erase_if(out.value, [&](const PromotionPlanEntry& entry) {
      return entry.spec_index == spec_index && entry.existing_bundle_id != runs_on_as;
    });
  }

  out.ok = true;
  return out;
}

EditResult<intent> pipeline::make(const pairs& ps) const {
  EditResult<intent> out{};
  struct saved_row_support {
    DerivedBackboneRowKey row_key{};
    int support_level = 0;
    int support_group_id = -1;
    bool merged_anchor = false;
  };
  // 保存済みsupport groupを予約し、新規group idが衝突しない開始位置を求める。
  std::unordered_map<ObjectId, int> next_support_group_id_by_node{};
  auto next_support_group_id = [&](ObjectId node_id) {
    auto held = next_support_group_id_by_node.find(node_id);
    if (held == next_support_group_id_by_node.end()) {
      int next = 0;
      for (const SavedBackbonePortBinding* binding :
           state_.view().backbone_port_bindings_for_node(node_id)) {
        if (binding->support_group_id >= 0) {
          next = std::max(next, binding->support_group_id + 1);
        }
      }
      held = next_support_group_id_by_node.emplace(node_id, next).first;
    }
    return held->second++;
  };
  std::vector<const BundleTemplate*> bundle_templates(active_bundle_indices_.size(), nullptr);
  for (std::size_t bundle = 0; bundle < active_bundle_indices_.size(); ++bundle) {
    const std::size_t spec_index = active_bundle_indices_[bundle];
    if (spec_index >= spec_.bundles.size()) {
      out.error = "backbone unsupported: active bundle index is invalid";
      return out;
    }
    const BackboneBundleSpec& bundle_spec = spec_.bundles[spec_index];
    const EditResult<spec_view> v = view_for(state_, bundle_spec);
    if (!v.ok || v.value.tmpl == nullptr) {
      out.error = v.ok ? "backbone unsupported: bundle template not found" : v.error;
      return out;
    }
    bundle_templates[bundle] = v.value.tmpl;
  }
  auto add_row_intent = [&](std::size_t row_id, std::size_t bundle,
                            intent_reason reason, std::size_t support_level,
                            int support_group_id) {
    const BundleTemplate* tmpl =
        bundle < bundle_templates.size() ? bundle_templates[bundle] : nullptr;
    const double endpoint_offset =
        tmpl == nullptr ? 0.0
                        : tmpl->branch_endpoint_offset_m * static_cast<double>(support_level);
    for (row_intent& item : out.value.rows) {
      if (item.row == row_id && item.bundle == bundle) {
        item.lower_required = true;
        item.support_level = static_cast<int>(support_level);
        item.support_group_id = support_group_id;
        item.endpoint_offset_m = endpoint_offset;
        if (item.reason == intent_reason::none) {
          item.reason = reason;
        }
        return;
      }
    }
    out.value.rows.push_back(
        row_intent{row_id, bundle, CurvePassMode::kPassThrough, true, reason,
                   static_cast<int>(support_level), support_group_id,
                   endpoint_offset});
  };
  for (const BackboneSpec::NodeBundleModeSpec& mode : spec_.node_bundle_modes) {
    if (mode.mode != BundleNodeMode::kPassThrough) {
      continue;
    }
    const std::size_t local = this->local(mode.point_index);
    if (local == bad || local >= g_.nodes.size()) {
      out.error = "backbone unsupported: pass-through node mode point is missing";
      return out;
    }
    const auto bundle_it = std::find_if(spec_.bundles.begin(), spec_.bundles.end(), [&](const BackboneBundleSpec& spec) {
      return spec.bundle_template_id == mode.bundle_template_id;
    });
    if (bundle_it == spec_.bundles.end()) {
      out.error = "backbone unsupported: pass-through bundle is missing";
      return out;
    }
    const std::size_t spec_index = static_cast<std::size_t>(std::distance(spec_.bundles.begin(), bundle_it));
    const auto active_it = std::find(active_bundle_indices_.begin(), active_bundle_indices_.end(), spec_index);
    if (active_it == active_bundle_indices_.end()) {
      out.error = "backbone unsupported: pass-through bundle is inactive";
      return out;
    }
    const std::size_t bundle = static_cast<std::size_t>(std::distance(active_bundle_indices_.begin(), active_it));
    std::vector<std::size_t> matches{};
    for (const link& edge : ps.links) {
      if (!edge.is_new) {
        continue;
      }
      if (edge.a == local && edge.arow != bad) {
        matches.push_back(edge.arow);
      }
      if (edge.b == local && edge.brow != bad) {
        matches.push_back(edge.brow);
      }
    }
    std::sort(matches.begin(), matches.end());
    matches.erase(std::unique(matches.begin(), matches.end()), matches.end());
    if (matches.size() != 1) {
      out.error = "backbone unsupported: pass-through target row is ambiguous";
      return out;
    }
    (void)bundle;
  }

  auto row_links = [&](const row& r) {
    std::vector<std::size_t> links{};
    if (r.source.is_open) {
      if (r.source.id < ps.opens.size()) {
        links.push_back(ps.opens[r.source.id].link);
      }
      return links;
    }
    if (r.source.id < ps.joins.size()) {
      links.push_back(ps.joins[r.source.id].left);
      links.push_back(ps.joins[r.source.id].right);
    }
    return links;
  };
  auto row_sort_angle = [&](std::size_t row_id) {
    if (row_id >= ps.rows.size() || ps.rows[row_id].node >= g_.nodes.size()) {
      return 0.0;
    }
    const Vec3d node_pos = g_.nodes[ps.rows[row_id].node].pos;
    double angle = std::numeric_limits<double>::infinity();
    for (std::size_t link_id : row_links(ps.rows[row_id])) {
      if (link_id >= ps.links.size()) {
        continue;
      }
      const link& edge = ps.links[link_id];
      std::size_t other = bad;
      if (edge.a == ps.rows[row_id].node) {
        other = edge.b;
      } else if (edge.b == ps.rows[row_id].node) {
        other = edge.a;
      }
      if (other == bad || other >= g_.nodes.size()) {
        continue;
      }
      Vec3d away = g_.nodes[other].pos - node_pos;
      if (!NormalizeXY(&away)) {
        continue;
      }
      const double angle_deg = std::atan2(away.y, away.x) * kRadiansToDegrees;
      angle = std::min(angle, angle_deg);
    }
    return std::isfinite(angle) ? angle : 0.0;
  };
  auto saved_rows_for_scope = [&](ObjectId node_id, const BackboneBundleSpec& bundle_spec,
                                  int count, double spacing_m) {
    const BundleTemplateId bundle_template_id = bundle_spec.bundle_template_id;
    const std::uint64_t placement_key = bundle_spec.placement_key;
    EditResult<std::vector<saved_row_support>> out{};
    for (const SavedBackbonePortBinding* held : state_.view().backbone_port_bindings_for_node(node_id)) {
      const SavedBackbonePortBinding& binding = *held;
      if (binding.bundle_template_id != bundle_template_id) {
        continue;
      }
      const SavedBackboneEdgeBundle* edge_bundle =
          state_.view().backbone_edge_bundle(binding.edge_bundle_id);
      const Bundle* bundle =
          edge_bundle == nullptr ? nullptr : state_.view().bundles().find(edge_bundle->bundle_id);
      const bool same_scope_key = placement_key == 0 || bundle == nullptr ||
                                  bundle->placement_key == 0 ||
                                  bundle->placement_key == placement_key;
      if (bundle == nullptr ||
          (!same_scope_key &&
           !bundle_merges_into_spec_row(state_, *bundle, bundle_spec, count, spacing_m))) {
        continue;
      }
      if (binding.support_level < 0) {
        out.error = "backbone unsupported: saved row support level is missing";
        return out;
      }
      if (binding.support_group_id < -1 ||
          (binding.support_level > 0 && binding.support_group_id < 0)) {
        out.error = "backbone unsupported: saved row support group is invalid";
        return out;
      }
      const EditResult<EndpointRowRepresentation> representation =
          DeriveEndpointRowRepresentation(state_, binding);
      if (!representation.ok) {
        out.error = representation.error;
        return out;
      }
      const auto existing =
          std::find_if(out.value.begin(), out.value.end(), [&](const auto& item) {
            return item.row_key == representation.value.row_key;
          });
      if (existing == out.value.end()) {
        out.value.push_back({representation.value.row_key, binding.support_level,
                             binding.support_group_id, !same_scope_key});
      } else if (existing->support_level != binding.support_level ||
                 existing->support_group_id != binding.support_group_id) {
        // 同じkeyの保存済み判断が正本で、合流候補はそれを上書きしない。
        if (!same_scope_key) {
          continue;
        }
        if (existing->merged_anchor) {
          existing->support_level = binding.support_level;
          existing->support_group_id = binding.support_group_id;
          existing->merged_anchor = false;
        }
      }
    }
    out.ok = true;
    return out;
  };

  // nodeごとの有効rowを集め、既存配置を尊重しながら上下levelを割り当てる。
  std::unordered_map<std::size_t, std::vector<std::size_t>> rows_by_node{};
  std::vector<bool> referenced(ps.rows.size(), false);
  for (const link& edge : ps.links) {
    if (edge.arow < referenced.size()) {
      referenced[edge.arow] = true;
    }
    if (edge.brow < referenced.size()) {
      referenced[edge.brow] = true;
    }
  }
  for (const row& r : ps.rows) {
    if (r.id < referenced.size() && referenced[r.id]) {
      rows_by_node[r.node].push_back(r.id);
    }
  }
  std::vector<bool> active(ps.rows.size(), false);
  for (const link& edge : ps.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.arow < active.size()) {
      active[edge.arow] = true;
    }
    if (edge.brow < active.size()) {
      active[edge.brow] = true;
    }
  }
  for (const jumper& connection : ps.jumpers) {
    if (connection.row_a >= active.size() ||
        connection.row_b >= active.size()) {
      continue;
    }
    if (active[connection.row_a] || active[connection.row_b]) {
      active[connection.row_a] = true;
      active[connection.row_b] = true;
    }
  }
  for (const auto& item : rows_by_node) {
    if (item.second.size() < 2) {
      continue;
    }
    std::vector<std::size_t> active_rows{};
    for (std::size_t row_id : item.second) {
      if (row_id < active.size() && active[row_id]) {
        active_rows.push_back(row_id);
      }
    }
    if (active_rows.empty()) {
      continue;
    }
    std::sort(active_rows.begin(), active_rows.end(),
              [&](std::size_t a, std::size_t b) {
                const double angle_a = row_sort_angle(a);
                const double angle_b = row_sort_angle(b);
                if (std::abs(angle_a - angle_b) > kAngleToleranceDeg) {
                  return angle_a < angle_b;
                }
                return a < b;
              });
    for (std::size_t bundle = 0; bundle < active_bundle_indices_.size(); ++bundle) {
      const BundleTemplate* tmpl = bundle_templates[bundle];
      if (tmpl == nullptr || !tmpl->enable_branch_down_offset || tmpl->branch_endpoint_offset_m == 0.0) {
        continue;
      }
      const std::size_t spec_index = active_bundle_indices_[bundle];
      if (spec_index >= spec_.bundles.size()) {
        out.error = "backbone unsupported: active bundle index is invalid";
        return out;
      }
      const BackboneBundleSpec& bundle_spec = spec_.bundles[spec_index];
      const ObjectId node_id =
          ps.rows[active_rows.front()].node < g_.nodes.size()
              ? g_.nodes[ps.rows[active_rows.front()].node].saved
              : kInvalidObjectId;
      const EditResult<spec_view> bundle_view = view_for(state_, bundle_spec);
      if (!bundle_view.ok) {
        out.error = bundle_view.error;
        return out;
      }
      EditResult<std::vector<saved_row_support>> existing_rows = saved_rows_for_scope(
          node_id, bundle_spec, bundle_view.value.count, bundle_view.value.spacing_m);
      if (!existing_rows.ok) {
        out.error = existing_rows.error;
        return out;
      }
      std::unordered_set<std::size_t> used_levels{};
      for (const saved_row_support& saved : existing_rows.value) {
        if (saved.support_level < 0) {
          out.error =
              "backbone unsupported: saved row support level is invalid";
          return out;
        }
        used_levels.insert(static_cast<std::size_t>(saved.support_level));
      }
      // Reserve physical space across route identities without making those
      // rows eligible for topology or support-group reuse below.
      for (const SavedBackbonePortBinding* held : state_.view().backbone_port_bindings_for_node(node_id)) {
        const SavedBackbonePortBinding& binding = *held;
        if (binding.bundle_template_id != tmpl->id) {
          continue;
        }
        const SavedBackboneEdgeBundle* edge_bundle =
            state_.view().backbone_edge_bundle(binding.edge_bundle_id);
        const Bundle* saved_bundle = edge_bundle == nullptr
            ? nullptr : state_.view().bundles().find(edge_bundle->bundle_id);
        if (saved_bundle == nullptr ||
            !bundle_shares_physical_anchor(state_, *saved_bundle, bundle_spec)) {
          continue;
        }
        if (binding.support_level < 0) {
          out.error = "backbone unsupported: saved row support level is invalid";
          return out;
        }
        used_levels.insert(static_cast<std::size_t>(binding.support_level));
      }
      auto row_matches_saved = [&](std::size_t row_id,
                                   const saved_row_support& saved) {
        for (std::size_t link_id : row_links(ps.rows[row_id])) {
          if (link_id >= ps.links.size() ||
              ps.links[link_id].saved == kInvalidObjectId) {
            continue;
          }
          const ObjectId saved_edge_id = ps.links[link_id].saved;
          if (saved.row_key.edge_a == saved_edge_id ||
              saved.row_key.edge_b == saved_edge_id) {
            return true;
          }
        }
        return false;
      };
      for (std::size_t row_id : active_rows) {
        int selected_existing_level = -1;
        int selected_existing_group_id = -1;
        bool selected_is_merged = false;
        for (const saved_row_support& saved : existing_rows.value) {
          if (!row_matches_saved(row_id, saved)) {
            continue;
          }
          if (selected_existing_level >= 0) {
            // 合流してきた行は、この経路自身の保存済み判断を上書きしない。
            if (selected_is_merged != saved.merged_anchor) {
              if (!selected_is_merged) {
                continue;
              }
            } else {
              continue;
            }
          }
          selected_existing_level = saved.support_level;
          selected_existing_group_id = saved.support_group_id;
          selected_is_merged = saved.merged_anchor;
        }
        std::size_t support_level = 0;
        if (selected_existing_level >= 0) {
          support_level =
              static_cast<std::size_t>(selected_existing_level);
        } else if (std::ranges::none_of(row_links(ps.rows[row_id]), [&](std::size_t link_id) {
                     return link_id < ps.links.size() && draws(ps.links[link_id], bundle_spec);
                   })) {
          continue;
        } else {
          while (used_levels.contains(support_level)) {
            ++support_level;
          }
          used_levels.insert(support_level);
        }
        const int support_group_id =
            selected_existing_level >= 0 && selected_existing_group_id >= 0
                ? selected_existing_group_id
                : next_support_group_id(node_id);
        add_row_intent(row_id, bundle, intent_reason::conflicting_rows,
                       support_level, support_group_id);
      }
    }
  }
  out.ok = true;
  return out;
}

EditResult<groups> pipeline::make(const pairs& ps, const intent& intents) const {
  EditResult<groups> out{};
  // loweringが必要なrow intentだけを、後段が消費する配置groupへ写す。
  for (const row_intent& item : intents.rows) {
    if (!item.lower_required) {
      continue;
    }
    if (item.row >= ps.rows.size() || item.bundle >= active_bundle_indices_.size()) {
      out.error = "backbone unsupported: support group row is invalid";
      return out;
    }
    group placed{};
    if (item.support_group_id < 0) {
      out.error = "backbone unsupported: support group id is missing";
      return out;
    }
    placed.id = static_cast<std::size_t>(item.support_group_id);
    placed.node = ps.rows[item.row].node;
    placed.row_members.push_back(group_member{item.row, item.bundle});
    placed.group_axis = ps.rows[item.row].axis;
    placed.vertical_order = item.support_level;
    placed.endpoint_offset_m = item.endpoint_offset_m;
    placed.reason = item.reason;
    out.value.items.push_back(std::move(placed));
  }
  out.ok = true;
  return out;
}

EditResult<topo> pipeline::emit(const pairs& ps, const groups& placement) {
  EditResult<topo> out{};
  topo made{};
  auto step = [&](EditResult<bool> result) -> bool {
    if (!result.ok) {
      out.error = result.error;
      return false;
    }
    return true;
  };
  // Port frameをSpan pairingより先に確定するため、この呼び出し順序を維持する。
  if (!step(emit_poles(&made, ps, &out.change_set)) || !step(emit_bundles(&made, &out.change_set)) ||
      !step(emit_ports(&made, ps, placement, &out.change_set)) ||
      !step(emit_spans(&made, ps, &out.change_set))) {
    return out;
  }
  out.value = std::move(made);
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::emit_poles(topo* made, const pairs& ps, ChangeSet* changes) {
  EditResult<bool> out{};
  if (made == nullptr || changes == nullptr) {
    out.error = "backbone internal: backbone topology: output missing";
    return out;
  }
  // ownerless supportはPoleを持たず、既存Poleは再利用し、新規nodeだけを生成する。
  made->poles.reserve(g_.nodes.size());
  PoleTypeId pole_type = kInvalidPoleTypeId;
  if (needs_pole_type(g_)) {
    EditResult<PoleTypeId> resolved_type = pole_type_for(state_, spec_);
    if (!resolved_type.ok) {
      out.error = resolved_type.error;
      return out;
    }
    pole_type = resolved_type.value;
  }
  for (std::size_t i = 0; i < g_.nodes.size(); ++i) {
    if (g_.nodes[i].support == SupportKind::kMidair || g_.nodes[i].support == SupportKind::kExternal ||
        g_.nodes[i].support == SupportKind::kGround) {
      made->poles.push_back(kInvalidObjectId);
      continue;
    }
    if (!g_.nodes[i].is_new) {
      made->poles.push_back(g_.nodes[i].pole);
      continue;
    }
    Transformd tf{};
    tf.position = g_.nodes[i].pos;
    std::size_t prev_index = bad;
    std::size_t next_index = bad;
    for (const link& edge : g_.links) {
      if (!edge.is_new) {
        continue;
      }
      if (edge.b == i) {
        prev_index = edge.a;
      }
      if (edge.a == i) {
        next_index = edge.b;
      }
    }
    const Vec3d next = (next_index != bad && next_index < g_.nodes.size()) ? g_.nodes[next_index].pos : g_.nodes[i].pos;
    const Vec3d prev = (prev_index != bad && prev_index < g_.nodes.size()) ? g_.nodes[prev_index].pos : g_.nodes[i].pos;
    Vec3d dir = (next_index != bad) ? (next - g_.nodes[i].pos) : (g_.nodes[i].pos - prev);
    if (g_.nodes[i].has_tangent) {
      dir = g_.nodes[i].tangent;
    } else {
      const auto sharp = std::find_if(ps.jumpers.begin(), ps.jumpers.end(),
                                      [&](const jumper& connection) { return connection.node == i; });
      if (sharp != ps.jumpers.end()) {
        dir = sharp->node_forward;
      }
    }
    tf.rotation_euler_deg.z = YawDegFromXY(dir);
    EditResult<ObjectId> pole =
        state_.AddPole(tf, PlantedPoleHeightM(state_.view().variation_settings(), tf.position, 10.0),
                       "backbone-pole", PoleKind::kConcrete,
                       g_.nodes[i].pinned ? PlacementMode::kManual : PlacementMode::kAuto);
    if (!pole.ok) {
      out.error = pole.error;
      return out;
    }
    add(*changes, pole.change_set);
    if (spec_.pole_placement.enable_tilt && spec_.pole_placement.max_tilt_deg > 0.0) {
      const pole_pull pull = pull_for_node(g_, i);
      EditResult<bool> tilted = state_.apply_pole_tilt_from_pull(pole.value, spec_.pole_placement.max_tilt_deg,
                                                                  pull.dir, pull.incident_count, changes);
      if (!tilted.ok) {
        out.error = tilted.error;
        return out;
      }
    }
    EditResult<ObjectId> typed = state_.ApplyPoleType(pole.value, pole_type);
    if (!typed.ok) {
      out.error = typed.error;
      return out;
    }
    add(*changes, typed.change_set);
    made->poles.push_back(pole.value);
    made->new_poles.push_back(pole.value);
  }

  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::emit_bundles(topo* made, ChangeSet* changes) {
  EditResult<bool> out{};
  if (made == nullptr || changes == nullptr) {
    out.error = "backbone internal: backbone topology: output missing";
    return out;
  }
  // promotion対象、同一scopeの既存Bundle、新規Bundleの順でidentityを解決する。
  made->bundles.reserve(active_bundle_indices_.size());
  made->bundle_specs.reserve(active_bundle_indices_.size());
  for (std::size_t spec_index : active_bundle_indices_) {
    const BackboneBundleSpec& spec = spec_.bundles[spec_index];
    EditResult<spec_view> v = view_for(state_, spec);
    if (!v.ok) {
      out.error = v.error;
      return out;
    }
    ObjectId promoted_bundle = kInvalidObjectId;
    for (const PromotionPlanEntry& entry : promotion_plan_) {
      if (entry.spec_index != spec_index) {
        continue;
      }
      promoted_bundle = entry.existing_bundle_id;
    }
    if (promoted_bundle != kInvalidObjectId) {
      made->bundles.push_back(promoted_bundle);
      made->bundle_specs.push_back(spec_index);
      continue;
    }
    const ObjectId resolved = resolve_existing_bundle(state_, g_, spec);
    if (resolved != kInvalidObjectId) {
      made->bundles.push_back(resolved);
      made->bundle_specs.push_back(spec_index);
      continue;
    }
    EditResult<ObjectId> bundle = state_.AddBundle(
        v.value.count, v.value.spacing_m, v.value.tmpl->id, spec.placement_explicit,
        spec.height_m, spec.lateral_m, spec.spacing_m, spec.placement_key);
    if (!bundle.ok) {
      out.error = bundle.error;
      return out;
    }
    add(*changes, bundle.change_set);
    made->bundles.push_back(bundle.value);
    made->bundle_specs.push_back(spec_index);
  }

  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::emit_ports(topo* made, const pairs& ps,
                                      const groups& placement,
                                      ChangeSet* changes) {
  EditResult<bool> out{};
  if (made == nullptr || changes == nullptr) {
    out.error = "backbone internal: backbone topology: output missing";
    return out;
  }

  // pairing結果を、linkごとのendpointとBundle/laneを持つ最終rowへ展開する。
  std::vector<ObjectId> node_id_by_local(g_.nodes.size(), kInvalidObjectId);
  for (std::size_t i = 0; i < g_.nodes.size(); ++i) {
    node_id_by_local[i] = g_.nodes[i].saved;
  }
  std::vector<SavedBackboneEdgeRef> edge_by_link(ps.links.size());
  for (const link& edge : ps.links) {
    if (edge.id < edge_by_link.size()) {
      edge_by_link[edge.id] = ref_for_existing_edge(state_, g_, edge);
    }
  }
  std::vector<bool> active_rows(ps.rows.size(), false);
  for (const link& edge : ps.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.arow < active_rows.size()) {
      active_rows[edge.arow] = true;
    }
    if (edge.brow < active_rows.size()) {
      active_rows[edge.brow] = true;
    }
  }
  // 各rowでPort bandと最終world positionを決め、既存Portを解決または新規作成する。
  made->rows.resize(ps.rows.size());
  for (const row& r : ps.rows) {
    if (r.node >= made->poles.size() || r.node >= g_.nodes.size()) {
      out.error = "backbone internal: backbone topology: row node missing";
      return out;
    }
    trow& tr = made->rows[r.id];
    tr.row = r.id;
    tr.node = r.node;
    tr.source = r.source;
    tr.axis = r.axis;
    tr.pole = made->poles[r.node];
    const bool row_active = r.id < active_rows.size() && active_rows[r.id];
    const bool ownerless = g_.nodes[r.node].support == SupportKind::kMidair ||
                           g_.nodes[r.node].support == SupportKind::kExternal ||
                           g_.nodes[r.node].support == SupportKind::kGround;
    if (row_active && !ownerless && tr.pole == kInvalidObjectId) {
      out.error = "backbone internal: backbone topology: active row pole missing";
      return out;
    }
    auto add_endpoint = [&](std::size_t link_id) {
      if (link_id == bad ||
          std::any_of(tr.endpoints.begin(), tr.endpoints.end(),
                      [&](const trow::endpoint& endpoint) { return endpoint.link == link_id; })) {
        return;
      }
      trow::endpoint endpoint{};
      endpoint.link = link_id;
      endpoint.ports.resize(made->bundles.size());
      tr.endpoints.push_back(std::move(endpoint));
    };
    if (r.source.is_open && r.source.id < ps.opens.size()) {
      add_endpoint(ps.opens[r.source.id].link);
    } else if (!r.source.is_open && r.source.id < ps.joins.size()) {
      add_endpoint(ps.joins[r.source.id].left);
      add_endpoint(ps.joins[r.source.id].right);
    }
    if (tr.endpoints.empty()) {
      out.error = "backbone internal: backbone topology: row endpoint missing";
      return out;
    }
    tr.placement_band_ids.resize(made->bundles.size());
    for (std::size_t bundle_index = 0; bundle_index < made->bundles.size(); ++bundle_index) {
      if (bundle_index >= made->bundle_specs.size()) {
        out.error = "backbone internal: backbone topology: bundle spec missing";
        return out;
      }
      const std::size_t spec_index = made->bundle_specs[bundle_index];
      const BackboneBundleSpec& bundle_spec = spec_.bundles[spec_index];
      EditResult<spec_view> v = view_for(state_, bundle_spec);
      if (!v.ok) {
        out.error = v.error;
        return out;
      }
      for (trow::endpoint& endpoint : tr.endpoints) {
        endpoint.ports[bundle_index].reserve(static_cast<std::size_t>(v.value.count));
      }
      std::vector<PortPlacementBand> bands(static_cast<std::size_t>(v.value.count));
      if (!ownerless) {
        EditResult<std::vector<PortPlacementBand>> resolved_bands = bands_for(state_, tr.pole, v.value);
        if (!resolved_bands.ok) {
          out.error = resolved_bands.error;
          return out;
        }
        bands = std::move(resolved_bands.value);
      }
      tr.placement_band_ids[bundle_index].resize(static_cast<std::size_t>(v.value.count));
      const bool uses_lane_bands = !bundle_spec.placement_explicit &&
                                   std::adjacent_find(bands.begin(), bands.end(), [](const auto& a, const auto& b) {
                                     return a.band_id != b.band_id;
                                   }) != bands.end();
      for (int lane = 0; lane < v.value.count; ++lane) {
        const PortPlacementBand& band = bands[static_cast<std::size_t>(lane)];
        tr.placement_band_ids[bundle_index][static_cast<std::size_t>(lane)] = band.band_id;
        const port_scope scope{spec_.bundles[spec_index].bundle_template_id, made->bundles[bundle_index],
                               spec_.bundles[spec_index].placement_key,
                               PortKindForCategory(v.value.tmpl->category),
                               PortLayerForSpanLayer(v.value.layer), band.band_id};
        const double lane_offset =
            uses_lane_bands
                ? 0.0
                : LaneOffset(static_cast<std::size_t>(lane), v.value.count,
                             v.value.spacing_m);
        PortPlacementBand placement_band = band;
        if (bundle_spec.placement_explicit) {
          placement_band.height_center_m = bundle_spec.height_m;
          placement_band.lateral_center_m = bundle_spec.lateral_m;
        }
        Vec3d p{};
        if (ownerless) {
          if (g_.nodes[r.node].has_source_edge) {
            const SourceEdgeProjectionRef ref = source_projection_for(
                state_, g_.nodes[r.node], {{drawn_line(bundle_spec)}, 0}, static_cast<std::size_t>(lane));
            // A branch beside the route is only looked at.
            if (row_active && source_span_binding_for(state_, ref) == nullptr) {
              out.error = "backbone unsupported: the line branched from does not carry " +
                          bundle_label(state_, bundle_spec.bundle_template_id);
              return out;
            }
            p = g_.nodes[r.node].pos;
          } else {
            p = g_.nodes[r.node].pos;
          }
        } else {
          const Pole* pole = state_.authoritative_.edit_state.poles.find(tr.pole);
          if (pole == nullptr) {
            out.error = "backbone internal: backbone topology: row pole missing";
            return out;
          }
          if (bundle_spec.placement_explicit) {
            placement_band.lateral_center_m =
                SeatedLateralM(state_.view().variation_settings(), pole->world_transform.position,
                               v.value.tmpl->category, bundle_spec.lateral_m);
          }
          p = PortWorldPosition(
              *pole, r.axis,
              WithDressing(placement_band, state_internal::DressingOnPole(state_, *pole, placement_band)),
              lane_offset, spec_.constraints.lateral_offset_m, Vec3d{});
        }
        ObjectId planned_port = kInvalidObjectId;
        PromotionPlanEntry* planned_entry = nullptr;
        for (PromotionPlanEntry& entry : promotion_plan_) {
          if (entry.row == r.id && entry.spec_index == spec_index &&
              entry.lane_index == static_cast<std::size_t>(lane)) {
            planned_port = entry.port_id;
            planned_entry = &entry;
            break;
          }
        }
        if (planned_entry != nullptr) {
          planned_entry->resolved_world_position = p;
          planned_entry->frame_resolved = true;
        }
        for (trow::endpoint& endpoint : tr.endpoints) {
          const link* endpoint_link =
              endpoint.link < ps.links.size() ? &ps.links[endpoint.link] : nullptr;
          const ObjectId edge_bundle_id =
              endpoint_link == nullptr
                  ? kInvalidObjectId
                  : edge_bundle_for(state_, g_, *endpoint_link, made->bundles[bundle_index]);
          const SavedBackboneRowKey row_key =
              key_for_link(tr, endpoint.link, node_id_by_local, edge_by_link);
          const bool promoted_endpoint =
              planned_port != kInvalidObjectId &&
              std::any_of(promotion_plan_.begin(), promotion_plan_.end(),
                          [&](const PromotionPlanEntry& entry) {
                            return entry.row == r.id && entry.spec_index == spec_index &&
                                   entry.lane_index == static_cast<std::size_t>(lane) &&
                                   entry.existing_edge_bundle_id == edge_bundle_id;
                          });
          EditResult<ObjectId> resolved{};
          resolved.ok = true;
          resolved.value = promoted_endpoint ? planned_port : kInvalidObjectId;
          if (resolved.value == kInvalidObjectId) {
            resolved = resolve_port_binding(state_, tr.pole, edge_bundle_id, row_key,
                                            static_cast<std::size_t>(lane), scope);
            if (!resolved.ok) {
              out.error = resolved.error;
              return out;
            }
          }
          if (resolved.value != kInvalidObjectId) {
            Port* existing_port = state_.authoritative_.edit_state.ports.find(resolved.value);
            if (existing_port == nullptr) {
              out.error = "backbone internal: backbone topology: resolved port missing";
              return out;
            }
            const SavedBackbonePortBinding* exact_binding = nullptr;
            if (!promoted_endpoint) {
              for (const SavedBackbonePortBinding* candidate :
                   state_.view().backbone_port_bindings_for_row(
                       row_key, static_cast<std::size_t>(lane))) {
                if (candidate == nullptr ||
                    candidate->edge_bundle_id != edge_bundle_id ||
                    candidate->port_id != existing_port->id) {
                  continue;
                }
                if (exact_binding != nullptr) {
                  out.error =
                      "backbone unsupported: canonical row frame binding is ambiguous";
                  return out;
                }
                exact_binding = candidate;
              }
              if (exact_binding == nullptr) {
                out.error =
                    "backbone internal: canonical row frame binding is missing";
                return out;
              }
            }
            const bool saved_connected =
                exact_binding != nullptr &&
                binding_is_connected(state_, *exact_binding);
            Vec3d resolved_row_axis = r.axis;
            if (saved_connected) {
              const EditResult<EndpointRowRepresentation> representation =
                  DeriveEndpointRowRepresentation(state_, *exact_binding);
              if (!representation.ok) {
                out.error = representation.error;
                return out;
              }
              resolved_row_axis = representation.value.row_axis;
              if (!ownerless) {
                const Pole* pole =
                    state_.authoritative_.edit_state.poles.find(tr.pole);
                if (pole == nullptr) {
                  out.error =
                      "backbone internal: backbone topology: row pole missing";
                  return out;
                }
                p = PortWorldPosition(
                    *pole, resolved_row_axis,
                    WithDressing(placement_band,
                                 state_internal::DressingOnPole(state_, *pole, placement_band)),
                    lane_offset, spec_.constraints.lateral_offset_m, Vec3d{});
              }
            }
            const double layout_yaw_deg =
                PortLayoutYawDeg(resolved_row_axis);
            const bool moved = moved_more_than_epsilon(existing_port->world_position, p);
            bool height_reflow_required = moved;
            if (!ownerless) {
              const Pole* pole = state_.authoritative_.edit_state.poles.find(tr.pole);
              if (pole == nullptr) {
                out.error = "backbone internal: backbone topology: row pole missing";
                return out;
              }
              const PoleFrame frame = BuildPoleFrame(pole->world_transform, layout_yaw_deg);
              height_reflow_required =
                  std::abs(WorldPointToLocal(frame, existing_port->world_position).z -
                           WorldPointToLocal(frame, p).z) > kLengthToleranceM;
            }
            if (!promoted_endpoint && moved &&
                (existing_port->position_mode == PortPositionMode::kManual ||
                 existing_port->user_edited_position) &&
                height_reflow_required) {
              out.error = "backbone unsupported: canonical row reflow requires moving manual ports";
              return out;
            }
            if (!promoted_endpoint &&
                existing_port->position_mode != PortPositionMode::kManual &&
                !existing_port->user_edited_position) {
              const int support_level = exact_binding->support_level;
              const int support_group_id = exact_binding->support_group_id;
              EditResult<bool> frame_updated =
                  state_.update_backbone_port_binding_frame_exact(
                      edge_bundle_id, row_key, static_cast<std::size_t>(lane),
                      layout_yaw_deg, support_level, support_group_id,
                      existing_port->id, p);
              if (!frame_updated.ok) {
                out.error = frame_updated.error;
                return out;
              }
              ApplyPortBandTemplateFields(existing_port, band);
              if (frame_updated.value) {
                CoreState::add_unique_id(changes->updated_ids,
                                         existing_port->id);
                state_.touch_connected_spans_from_port(existing_port->id,
                                                       changes);
              }
            }
            endpoint.ports[bundle_index].push_back(resolved.value);
            continue;
          }
          if (!row_active || endpoint_link == nullptr || !draws(*endpoint_link, bundle_spec)) {
            continue;
          }
          EditResult<ObjectId> port =
              state_.AddPort(ownerless ? kInvalidObjectId : made->poles[r.node], p,
                             scope.kind, scope.layer);
          if (!port.ok) {
            out.error = port.error;
            return out;
          }
          Port* created_port = state_.authoritative_.edit_state.ports.find(port.value);
          ApplyPortBandTemplateFields(created_port, band);
          add(*changes, port.change_set);
          endpoint.ports[bundle_index].push_back(port.value);
        }
      }
    }
  }

  auto support_for = [&](std::size_t row_index, std::size_t bundle_index) {
    for (const group& item : placement.items) {
      if (std::any_of(item.row_members.begin(), item.row_members.end(),
                      [&](const group_member& member) {
                        return member.row == row_index && member.bundle == bundle_index;
                      })) {
        return std::pair<int, int>{item.vertical_order,
                                   static_cast<int>(item.id)};
      }
    }
    return std::pair<int, int>{0, -1};
  };
  auto bundle_index_for_spec = [&](std::size_t spec_index) {
    for (std::size_t bundle_index = 0; bundle_index < made->bundle_specs.size();
         ++bundle_index) {
      if (made->bundle_specs[bundle_index] == spec_index) {
        return bundle_index;
      }
    }
    return bad;
  };
  // promotionで再利用するPortBindingを、確定済みの最終frameへ更新する。
  for (const PromotionPlanEntry& entry : promotion_plan_) {
    if (entry.row >= made->rows.size()) {
      out.error = "backbone internal: promoted binding row missing";
      return out;
    }
    const std::size_t bundle_index = bundle_index_for_spec(entry.spec_index);
    if (bundle_index == bad) {
      out.error = "backbone internal: promoted binding bundle missing";
      return out;
    }
    if (!entry.frame_resolved) {
      out.error = "backbone internal: promoted binding frame is missing";
      return out;
    }
    const double layout_yaw_deg = PortLayoutYawDeg(made->rows[entry.row].axis);
    const auto [support_level, support_group_id] =
        support_for(entry.row, bundle_index);
    EditResult<bool> promoted =
        state_.update_backbone_port_binding_frame_exact(
            entry.existing_edge_bundle_id, entry.row_key,
            entry.lane_index, layout_yaw_deg,
            support_level, support_group_id, entry.port_id,
            entry.resolved_world_position);
    if (!promoted.ok) {
      out.error = promoted.error;
      return out;
    }
    if (promoted.value) {
      CoreState::add_unique_id(changes->updated_ids, entry.port_id);
      state_.touch_connected_spans_from_port(entry.port_id, changes);
    }
  }

  // permutable rowは最終Port方向からmirrorを一度だけ決め、必要ならrow全体をreverseする。
  for (const PromotionPlanEntry& entry : promotion_plan_) {
    if (entry.lane_index != 0) {
      continue;
    }
    const auto bundle_it = std::find(made->bundle_specs.begin(),
                                     made->bundle_specs.end(), entry.spec_index);
    if (bundle_it == made->bundle_specs.end()) {
      out.error = "backbone internal: promoted binding bundle missing";
      return out;
    }
    const std::size_t bundle_index = static_cast<std::size_t>(
        std::distance(made->bundle_specs.begin(), bundle_it));
    const EditResult<spec_view> v =
        view_for(state_, spec_.bundles[entry.spec_index]);
    if (!v.ok) {
      out.error = v.error;
      return out;
    }
    if (v.value.count < 2 || v.value.tmpl->preserve_conductor_identity ||
        v.value.tmpl->order_decision_policy !=
            OrderDecisionPolicyKind::kPermutableHomogeneous) {
      continue;
    }

    const link* context = nullptr;
    for (const link& edge : ps.links) {
      if (edge.is_new ||
          (edge.arow != entry.row && edge.brow != entry.row) ||
          edge_bundle_for(state_, g_, edge, made->bundles[bundle_index]) !=
              entry.existing_edge_bundle_id) {
        continue;
      }
      if (context != nullptr) {
        out.error = "backbone unsupported: promoted row context is ambiguous";
        return out;
      }
      context = &edge;
    }
    if (context == nullptr) {
      out.error = "backbone internal: promoted row context is missing";
      return out;
    }

    const auto* row_ports = ports_for_link(made->rows[entry.row], context->id);
    if (row_ports == nullptr || bundle_index >= row_ports->size() ||
        (*row_ports)[bundle_index].size() !=
            static_cast<std::size_t>(v.value.count)) {
      out.error = "backbone internal: promoted row lane input is missing";
      return out;
    }
    const std::size_t far_row =
        entry.row == context->arow ? context->brow : context->arow;
    if (far_row >= made->rows.size()) {
      out.error = "backbone internal: promoted row far context is missing";
      return out;
    }
    const SavedBackboneRowKey far_key = key_for_link(
        made->rows[far_row], context->id, node_id_by_local, edge_by_link);
    if (far_key.node_id == kInvalidObjectId ||
        far_key.edge_id == kInvalidObjectId) {
      out.error = "backbone internal: promoted row far identity is missing";
      return out;
    }
    const EditResult<Vec3d> far_direction = bound_row_direction(
        state_, entry.existing_edge_bundle_id, far_key,
        static_cast<std::size_t>(v.value.count));
    const Port* promoted_first =
        state_.view().ports().find((*row_ports)[bundle_index].front());
    const Port* promoted_last =
        state_.view().ports().find((*row_ports)[bundle_index].back());
    if (promoted_first == nullptr || promoted_last == nullptr) {
      out.error = "backbone internal: promoted row direction is missing";
      return out;
    }
    if (far_direction.ok &&
        PermutableLaneMirror(far_direction.value,
                             promoted_last->world_position - promoted_first->world_position)) {
      EditResult<bool> reversed = state_.reverse_backbone_row_lanes(
          entry.existing_edge_bundle_id, entry.row_key);
      if (!reversed.ok) {
        out.error = reversed.error;
        return out;
      }
      add(*changes, reversed.change_set);
    }
  }

  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::emit_spans(topo* made, const pairs& ps, ChangeSet* changes) {
  EditResult<bool> out{};
  if (made == nullptr || changes == nullptr) {
    out.error = "backbone internal: backbone topology: output missing";
    return out;
  }
  // context linkは判断入力に留め、新規route linkだけをSpan生成対象にする。
  for (const link& edge : ps.links) {
    if (!edge.is_new) {
      continue;
    }
    if (edge.arow >= made->rows.size() || edge.brow >= made->rows.size()) {
      out.error = "backbone internal: backbone topology: span row missing";
      return out;
    }
    for (std::size_t bundle_index = 0; bundle_index < made->bundles.size(); ++bundle_index) {
      if (bundle_index >= made->bundle_specs.size()) {
        out.error = "backbone internal: backbone topology: bundle spec missing";
        return out;
      }
      const BackboneBundleSpec& bundle_spec = spec_.bundles[made->bundle_specs[bundle_index]];
      if (!draws(edge, bundle_spec)) continue;
      EditResult<spec_view> v = view_for(state_, bundle_spec);
      if (!v.ok) {
        out.error = v.error;
        return out;
      }
      // permutable multi-lane rowはidentityかcomplete reverseのどちらかでendpointを対応させる。
      bool mirror_b = false;
      if (!v.value.tmpl->preserve_conductor_identity &&
          v.value.tmpl->order_decision_policy ==
              OrderDecisionPolicyKind::kPermutableHomogeneous) {
        const EditResult<bool> mirror = mirror_permutable_row_endpoints(
            state_, made->rows[edge.arow], made->rows[edge.brow], edge.id,
            bundle_index, static_cast<std::size_t>(v.value.count));
        if (!mirror.ok) {
          out.error = mirror.error;
          return out;
        }
        mirror_b = mirror.value;
      }
      for (int lane = 0; lane < v.value.count; ++lane) {
        const std::size_t lane_a = static_cast<std::size_t>(lane);
        const std::size_t lane_b = mirror_b
                                       ? static_cast<std::size_t>(v.value.count - 1 - lane)
                                       : lane_a;
        const ObjectId port_a =
            port_for_link(made->rows[edge.arow], edge.id, bundle_index,
                          lane_a);
        const ObjectId port_b =
            port_for_link(made->rows[edge.brow], edge.id, bundle_index,
                          lane_b);
        if (port_a == kInvalidObjectId || port_b == kInvalidObjectId) {
          out.error = "backbone internal: backbone topology: span port missing";
          return out;
        }
        const ObjectId existing_edge_bundle_id = edge_bundle_for(state_, g_, edge, made->bundles[bundle_index]);
        const ObjectId existing_span_id = existing_span_for_lane(state_, existing_edge_bundle_id,
                                                                 static_cast<std::size_t>(lane));
        if (existing_span_id != kInvalidObjectId) {
          Span* existing_span = state_.authoritative_.edit_state.spans.find(existing_span_id);
          if (existing_span == nullptr) {
            out.error = "backbone internal: backbone topology: existing span is missing";
            return out;
          }
          if (existing_span->port_a_id != port_a || existing_span->port_b_id != port_b) {
            const Span before = *existing_span;
            state_.remove_span_from_indexes(before);
            existing_span->port_a_id = port_a;
            existing_span->port_b_id = port_b;
            state_.add_span_to_index(*existing_span);
            state_.touch_span(existing_span_id, true);
            CoreState::add_unique_id(changes->updated_ids, existing_span_id);
          }
          EditResult<bool> endpoints = state_.set_span_endpoint_nodes(
              existing_span_id, made->rows[edge.arow].pole, made->rows[edge.brow].pole);
          if (!endpoints.ok) {
            out.error = endpoints.error;
            return out;
          }
          made->spans.push_back(tspan{existing_span_id, edge.id, bundle_index,
                                      static_cast<std::size_t>(lane), lane_a,
                                      lane_b, edge.arow, edge.brow, false});
          continue;
        }
        EditResult<ObjectId> span = state_.AddSpan(
            port_a, port_b,
            SpanKindForCategory(v.value.tmpl->category),
            v.value.layer, made->bundles[bundle_index]);
        if (!span.ok) {
          out.error = span.error;
          return out;
        }
        EditResult<bool> endpoints = state_.set_span_endpoint_nodes(span.value, made->rows[edge.arow].pole,
                                                                     made->rows[edge.brow].pole);
        if (!endpoints.ok) {
          out.error = endpoints.error;
          return out;
        }
        add(*changes, span.change_set);
        made->spans.push_back(
            tspan{span.value, edge.id, bundle_index,
                  static_cast<std::size_t>(lane), lane_a, lane_b, edge.arow,
                  edge.brow, true});
      }
    }
  }

  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> pipeline::save_graph(const topo& made, const pairs& ps,
                                      const groups& placement,
                                      ChangeSet* changes) {
  EditResult<bool> out{};
  // local nodeをSavedBackboneNodeへ対応付け、入力点から正本nodeを引けるようにする。
  std::vector<int> path_index_by_local(g_.nodes.size(), -1);
  for (std::size_t input_index = 0; input_index < local_by_input_.size(); ++input_index) {
    const std::size_t local = local_by_input_[input_index];
    if (local < path_index_by_local.size()) {
      path_index_by_local[local] = static_cast<int>(input_index);
    }
  }

  std::vector<ObjectId> node_id_by_local(g_.nodes.size(), kInvalidObjectId);
  for (std::size_t i = 0; i < g_.nodes.size() && i < made.poles.size(); ++i) {
    const ObjectId source_a = saved_node_id_for(state_, g_.nodes[i].source_edge_node_a);
    const ObjectId source_b = saved_node_id_for(state_, g_.nodes[i].source_edge_node_b);
    if (g_.nodes[i].saved != kInvalidObjectId) {
      node_id_by_local[i] = g_.nodes[i].saved;
      if (g_.nodes[i].on_route && i < path_index_by_local.size() && path_index_by_local[i] >= 0) {
        EditResult<bool> indexed =
            state_.bind_backbone_node_path_point_index(node_id_by_local[i], path_index_by_local[i]);
        if (!indexed.ok) {
          out.error = indexed.error;
          return out;
        }
      }
      if (g_.nodes[i].pole == kInvalidObjectId) {
        EditResult<bool> bound = state_.bind_backbone_node_bundle_modes(g_.nodes[i].saved, g_.nodes[i].bundle_modes);
        if (!bound.ok) {
          out.error = bound.error;
          return out;
        }
      }
      continue;
    }
    node_id_by_local[i] = state_.save_backbone_node(made.poles[i], g_.nodes[i].pos, g_.nodes[i].support, source_a,
                                                    source_b, g_.nodes[i].source_edge_t, g_.nodes[i].bundle_modes);
    g_.nodes[i].saved = node_id_by_local[i];
    if (g_.nodes[i].on_route && i < path_index_by_local.size() && path_index_by_local[i] >= 0) {
      EditResult<bool> indexed =
          state_.bind_backbone_node_path_point_index(node_id_by_local[i], path_index_by_local[i]);
      if (!indexed.ok) {
        out.error = indexed.error;
        return out;
      }
    }
  }
  saved_node_by_input_.assign(local_by_input_.size(), kInvalidObjectId);
  for (std::size_t input_index = 0; input_index < local_by_input_.size(); ++input_index) {
    const std::size_t local = local_by_input_[input_index];
    if (local < node_id_by_local.size()) {
      saved_node_by_input_[input_index] = node_id_by_local[local];
    }
  }

  // 新規route edgeを保存し、context edgeは既存identityの参照だけを保持する。
  std::vector<SavedBackboneEdgeRef> edge_by_link(ps.links.size());
  for (const link& edge : ps.links) {
    if (edge.a >= node_id_by_local.size() || edge.b >= node_id_by_local.size() || edge.id >= edge_by_link.size()) {
      continue;
    }
    if (edge.is_new) {
      if (edge.saved == kInvalidObjectId) {
        const SavedBackboneEdgeRef saved_edge = state_.save_backbone_edge(
            node_id_by_local[edge.a], node_id_by_local[edge.b], edge.route,
            edge.order, edge.dir, spec_.constraints.lateral_offset_m);
        if (saved_edge.edge_id == kInvalidObjectId) {
          out.error =
              "backbone unsupported: saved edge identity is incompatible with the requested route";
          return out;
        }
        edge_by_link[edge.id] = saved_edge;
        continue;
      }
      edge_by_link[edge.id] = ref_for_existing_edge(state_, g_, edge);
      if (edge_by_link[edge.id].edge_id == kInvalidObjectId) {
        out.error = "backbone internal: backbone graph: context link saved edge missing";
        return out;
      }
      continue;
    }
    edge_by_link[edge.id] = ref_for_existing_edge(state_, g_, edge);
    if (edge_by_link[edge.id].edge_id == kInvalidObjectId) {
      out.error = "backbone internal: backbone graph: context link saved edge missing";
      return out;
    }
  }

  // 後続のSpan/Port/continuity bindingが共有するedge bundle identityを解決する。
  std::vector<std::vector<ObjectId>> edge_bundle_by_link_bundle(
      ps.links.size(), std::vector<ObjectId>(made.bundles.size(), kInvalidObjectId));
  auto refresh_edge_bundle_by_link_bundle = [&](std::size_t link_id, std::size_t bundle_index) {
    if (link_id >= edge_bundle_by_link_bundle.size() || bundle_index >= made.bundles.size() ||
        link_id >= edge_by_link.size()) {
      return kInvalidObjectId;
    }
    ObjectId& cached = edge_bundle_by_link_bundle[link_id][bundle_index];
    if (cached != kInvalidObjectId) {
      return cached;
    }
    const SavedBackboneEdgeRef& stored = edge_by_link[link_id];
    if (stored.edge_id == kInvalidObjectId || made.bundles[bundle_index] == kInvalidObjectId) {
      return kInvalidObjectId;
    }
    const BackboneEdgeBundleKey key{stored.edge_id, made.bundles[bundle_index]};
    const auto it = state_.view().backbone_index().edge_bundle_by_edge_and_bundle.find(key);
    if (it != state_.view().backbone_index().edge_bundle_by_edge_and_bundle.end()) {
      cached = it->second;
    }
    return cached;
  };
  for (std::size_t link_id = 0; link_id < ps.links.size(); ++link_id) {
    for (std::size_t bundle_index = 0; bundle_index < made.bundles.size(); ++bundle_index) {
      (void)refresh_edge_bundle_by_link_bundle(link_id, bundle_index);
    }
  }
  auto edge_bundle_lane_port_binding_count_at_node =
      [&](ObjectId edge_bundle_id, std::size_t lane, ObjectId node_id) {
    const BackboneIndex& index = state_.view().backbone_index();
    const SavedBackboneGraph& graph = state_.view().backbone();
    const auto held = index.edge_bundle_ports.find(edge_bundle_id);
    std::size_t count = 0;
    if (held == index.edge_bundle_ports.end()) {
      return count;
    }
    for (const std::size_t position : held->second) {
      if (position >= graph.port_bindings.size()) continue;
      instrumentation::count_row_binding_visit();
      const SavedBackbonePortBinding& binding = graph.port_bindings[position];
      if (binding.lane_index == lane && binding.row_key.node_id == node_id) {
        ++count;
      }
    }
    return count;
  };
  auto edge_bundle_lane_binding_matches_span_at_node =
      [&](ObjectId edge_bundle_id, std::size_t lane, ObjectId node_id) {
    const BackboneIndex& index = state_.view().backbone_index();
    const SavedBackboneGraph& graph = state_.view().backbone();
    ObjectId bound_port_id = kInvalidObjectId;
    const auto ports = index.edge_bundle_ports.find(edge_bundle_id);
    if (ports != index.edge_bundle_ports.end()) {
      for (const std::size_t position : ports->second) {
        if (position >= graph.port_bindings.size()) continue;
        instrumentation::count_row_binding_visit();
        const SavedBackbonePortBinding& binding = graph.port_bindings[position];
        if (binding.lane_index != lane || binding.row_key.node_id != node_id) {
          continue;
        }
        if (bound_port_id != kInvalidObjectId) {
          return false;
        }
        bound_port_id = binding.port_id;
      }
    }
    if (bound_port_id == kInvalidObjectId) {
      return false;
    }
    std::size_t span_binding_count = 0;
    bool endpoint_matches = false;
    const auto spans = index.edge_bundle_span_bindings.find(edge_bundle_id);
    if (spans != index.edge_bundle_span_bindings.end()) {
      for (const std::size_t position : spans->second) {
        if (position >= graph.span_bindings.size()) continue;
        instrumentation::count_row_binding_visit();
        const SavedBackboneSpanBinding& binding = graph.span_bindings[position];
        if (binding.lane_index != lane) {
          continue;
        }
        ++span_binding_count;
        const Span* span = state_.view().spans().find(binding.span_id);
        endpoint_matches =
            span != nullptr &&
            (span->port_a_id == bound_port_id ||
             span->port_b_id == bound_port_id);
      }
    }
    return span_binding_count == 1 && endpoint_matches;
  };
  auto edge_bundle_incident_to_node = [&](ObjectId edge_bundle_id, ObjectId node_id) {
    const SavedBackboneEdgeBundle* edge_bundle = state_.view().backbone_edge_bundle(edge_bundle_id);
    const auto* edge =
        edge_bundle == nullptr ? nullptr : state_.view().backbone_edge(edge_bundle->edge_id);
    return edge != nullptr && (edge->node_a == node_id || edge->node_b == node_id);
  };
  auto support_for = [&](std::size_t row_index, std::size_t bundle_index) {
    for (const group& item : placement.items) {
      if (std::any_of(item.row_members.begin(), item.row_members.end(),
                      [&](const group_member& member) {
                        return member.row == row_index && member.bundle == bundle_index;
                      })) {
        return std::pair<int, int>{item.vertical_order,
                                   static_cast<int>(item.id)};
      }
    }
    return std::pair<int, int>{0, -1};
  };
  // Span endpoint対応を正本SpanBindingとPortBindingへ保存する。
  for (const tspan& span : made.spans) {
    if (!span.is_new) {
      continue;
    }
    if (span.link >= edge_by_link.size() || span.link >= ps.links.size() || span.bundle >= made.bundles.size()) {
      continue;
    }
    const link& edge = ps.links[span.link];
    const SavedBackboneEdgeRef& stored = edge_by_link[span.link];
    if (stored.edge_id == kInvalidObjectId || edge.a >= node_id_by_local.size() || edge.b >= node_id_by_local.size()) {
      continue;
    }
    const bool edge_forward =
        stored.node_a == node_id_by_local[edge.a] && stored.node_b == node_id_by_local[edge.b];
    const ObjectId edge_bundle_id =
        state_.bind_backbone_bundle(stored.edge_id, made.bundles[span.bundle], edge_forward, edge.route, edge.order, edge.dir);
    if (span.link < edge_bundle_by_link_bundle.size() &&
        span.bundle < edge_bundle_by_link_bundle[span.link].size()) {
      edge_bundle_by_link_bundle[span.link][span.bundle] = edge_bundle_id;
    }
    EditResult<bool> span_bound = state_.bind_backbone_span(edge_bundle_id, span.lane, span.id);
    if (!span_bound.ok) {
      out.error = span_bound.error;
      return out;
    }
    auto bind_port = [&](std::size_t row_index,
                         std::size_t physical_lane) -> bool {
      if (row_index >= made.rows.size()) {
        out.error = "backbone internal: backbone graph: port binding row missing";
        return false;
      }
      const SavedBackboneRowKey row_key =
          key_for_link(made.rows[row_index], span.link, node_id_by_local,
                       edge_by_link);
      const Bundle* bundle = state_.view().bundles().find(made.bundles[span.bundle]);
      if (bundle == nullptr) {
        out.error = "backbone internal: backbone graph: bundle missing for port binding";
        return false;
      }
      const ObjectId port_id =
          port_for_link(made.rows[row_index], span.link, span.bundle,
                        physical_lane);
      const Port* port = state_.view().ports().find(port_id);
      if (port == nullptr) {
        out.error = "backbone internal: backbone graph: port missing for binding";
        return false;
      }
      const int placement_band_id =
          span.bundle < made.rows[row_index].placement_band_ids.size() &&
                  physical_lane < made.rows[row_index].placement_band_ids[span.bundle].size()
              ? made.rows[row_index].placement_band_ids[span.bundle][physical_lane]
              : 0;
      const double layout_yaw_deg = PortLayoutYawDeg(made.rows[row_index].axis);
      const auto [support_level, support_group_id] =
          support_for(row_index, span.bundle);
      EditResult<bool> bound =
          state_.bind_backbone_port(edge_bundle_id, row_key, span.lane, bundle->bundle_template_id, port->kind,
                                    port->layer, placement_band_id,
                                    support_level, support_group_id,
                                    layout_yaw_deg, port->id);
      if (!bound.ok) {
        out.error = bound.error;
        return false;
      }
      return true;
    };
    if (!bind_port(span.arow, span.a_lane) ||
        !bind_port(span.brow, span.b_lane)) {
      return out;
    }
  }

  auto bind_continuity_lane =
      [&](ObjectId node_id, std::size_t link_a, std::size_t link_b,
          std::size_t bundle_index, std::size_t lane_a,
          std::size_t lane_b) {
        const ObjectId edge_bundle_a =
            refresh_edge_bundle_by_link_bundle(link_a, bundle_index);
        const ObjectId edge_bundle_b =
            refresh_edge_bundle_by_link_bundle(link_b, bundle_index);
        if (edge_bundle_a == kInvalidObjectId ||
            edge_bundle_b == kInvalidObjectId ||
            edge_bundle_a == edge_bundle_b) {
          out.error =
              "backbone internal: row continuity target edge bundle relation is missing";
          return false;
        }
        if (!edge_bundle_incident_to_node(edge_bundle_a, node_id) ||
            !edge_bundle_incident_to_node(edge_bundle_b, node_id)) {
          out.error =
              "backbone internal: row continuity edge bundle is not incident to its node";
          return false;
        }
        if (edge_bundle_lane_port_binding_count_at_node(
                edge_bundle_a, lane_a, node_id) != 1 ||
            edge_bundle_lane_port_binding_count_at_node(
                edge_bundle_b, lane_b, node_id) != 1 ||
            !edge_bundle_lane_binding_matches_span_at_node(
                edge_bundle_a, lane_a, node_id) ||
            !edge_bundle_lane_binding_matches_span_at_node(
                edge_bundle_b, lane_b, node_id)) {
          out.error =
              "backbone internal: row continuity lane relation is incomplete";
          return false;
        }
        // An end that already runs on keeps the line it runs on with.
        if (std::ranges::any_of(
                state_.view().backbone_row_continuities_for_node(node_id),
                [&](const SavedBackboneRowContinuity* held) {
                  return continuity_contains(*held, edge_bundle_a, lane_a) ||
                         continuity_contains(*held, edge_bundle_b, lane_b);
                })) {
          return true;
        }
        EditResult<bool> continuity = state_.bind_backbone_row_continuity(
            node_id, edge_bundle_a, lane_a, edge_bundle_b, lane_b);
        if (!continuity.ok) {
          out.error = continuity.error;
          return false;
        }
        return true;
      };

  auto constrained_lane_pairs =
      [&](ObjectId node_id, std::size_t link_a, std::size_t link_b,
          std::size_t lane_count)
      -> EditResult<std::vector<std::pair<std::size_t, std::size_t>>> {
    EditResult<std::vector<std::pair<std::size_t, std::size_t>>> result{};
    if (!row_continuity_input_.has_value() ||
        link_a >= edge_by_link.size() || link_b >= edge_by_link.size()) {
      result.error =
          "backbone internal: row continuity constraint input is missing";
      return result;
    }
    const ObjectId edge_a = edge_by_link[link_a].edge_id;
    const ObjectId edge_b = edge_by_link[link_b].edge_id;
    std::vector<bool> used_a(lane_count, false);
    std::vector<bool> used_b(lane_count, false);
    for (const row_continuity_constraint& constraint :
         *row_continuity_input_) {
      if (constraint.node_id != node_id) continue;
      std::size_t lane_a = bad;
      std::size_t lane_b = bad;
      if (constraint.edge_a == edge_a && constraint.edge_b == edge_b) {
        lane_a = constraint.lane_a;
        lane_b = constraint.lane_b;
      } else if (constraint.edge_a == edge_b &&
                 constraint.edge_b == edge_a) {
        lane_a = constraint.lane_b;
        lane_b = constraint.lane_a;
      } else {
        continue;
      }
      if (lane_a >= lane_count || lane_b >= lane_count || used_a[lane_a] ||
          used_b[lane_b]) {
        result.error =
            "backbone invalid input: row continuity constraint lanes are inconsistent";
        return result;
      }
      used_a[lane_a] = true;
      used_b[lane_b] = true;
      result.value.emplace_back(lane_a, lane_b);
    }
    if (result.value.size() != lane_count ||
        std::find(used_a.begin(), used_a.end(), false) != used_a.end() ||
        std::find(used_b.begin(), used_b.end(), false) != used_b.end()) {
      result.error =
          "backbone invalid input: row continuity constraint lanes are incomplete";
      return result;
    }
    std::sort(result.value.begin(), result.value.end());
    result.ok = true;
    return result;
  };

  // cross-edge continuityはSpan endpoint対応とは別の正本relationとして保存する。
  for (std::size_t row_index = 0; row_index < made.rows.size(); ++row_index) {
    const trow& row = made.rows[row_index];
    if (row.source.is_open || row.source.id >= ps.joins.size() || row.node >= node_id_by_local.size()) {
      continue;
    }
    const pair& joined = ps.joins[row.source.id];
    if (joined.left >= ps.links.size() || joined.right >= ps.links.size()) {
      continue;
    }
    const ObjectId node_id = node_id_by_local[row.node];
    if (node_id == kInvalidObjectId) {
      continue;
    }
    for (std::size_t bundle_index = 0; bundle_index < made.bundles.size();
         ++bundle_index) {
      const ObjectId left_edge_bundle_id = refresh_edge_bundle_by_link_bundle(joined.left, bundle_index);
      const ObjectId right_edge_bundle_id = refresh_edge_bundle_by_link_bundle(joined.right, bundle_index);
      if (left_edge_bundle_id == kInvalidObjectId || right_edge_bundle_id == kInvalidObjectId ||
          left_edge_bundle_id == right_edge_bundle_id) {
        continue;
      }
      const auto* row_ports =
          row.endpoints.empty() ? nullptr : &row.endpoints.front().ports;
      if (row_ports == nullptr || bundle_index >= row_ports->size()) {
        out.error =
            "backbone internal: row continuity lane input is missing";
        return out;
      }
      const std::size_t lane_count = (*row_ports)[bundle_index].size();
      if (row_continuity_input_.has_value()) {
        const auto constrained = constrained_lane_pairs(
            node_id, joined.left, joined.right, lane_count);
        if (!constrained.ok) {
          out.error = constrained.error;
          return out;
        }
        for (const auto& [left_lane, right_lane] : constrained.value) {
          if (!bind_continuity_lane(node_id, joined.left, joined.right,
                                    bundle_index, left_lane, right_lane)) {
            return out;
          }
        }
      } else {
        const EditResult<bool> mirror = mirror_permutable_continuity_lanes(
            state_, node_id, left_edge_bundle_id, right_edge_bundle_id);
        if (!mirror.ok) {
          out.error = mirror.error;
          return out;
        }
        for (std::size_t lane = 0; lane < lane_count; ++lane) {
          const std::size_t right_lane =
              mirror.value ? lane_count - 1 - lane : lane;
          if (!bind_continuity_lane(node_id, joined.left, joined.right,
                                    bundle_index, lane, right_lane)) {
            return out;
          }
        }
      }
    }
  }
  for (const jumper& connected : ps.jumpers) {
    if (connected.node >= node_id_by_local.size() ||
        connected.row_a >= made.rows.size() ||
        connected.row_b >= made.rows.size()) {
      continue;
    }
    const trow& row_a = made.rows[connected.row_a];
    const trow& row_b = made.rows[connected.row_b];
    if (!row_a.source.is_open || !row_b.source.is_open ||
        row_a.source.id >= ps.opens.size() ||
        row_b.source.id >= ps.opens.size()) {
      continue;
    }
    const std::size_t link_a = ps.opens[row_a.source.id].link;
    const std::size_t link_b = ps.opens[row_b.source.id].link;
    if (link_a >= ps.links.size() || link_b >= ps.links.size()) {
      continue;
    }
    const ObjectId node_id = node_id_by_local[connected.node];
    if (node_id == kInvalidObjectId) {
      continue;
    }
    for (std::size_t bundle_index = 0;
         bundle_index < made.bundles.size(); ++bundle_index) {
      const Bundle* bundle =
          state_.view().bundles().find(made.bundles[bundle_index]);
      if (bundle == nullptr) {
        continue;
      }
      const ObjectId edge_bundle_a =
          refresh_edge_bundle_by_link_bundle(link_a, bundle_index);
      const ObjectId edge_bundle_b =
          refresh_edge_bundle_by_link_bundle(link_b, bundle_index);
      if (edge_bundle_a == kInvalidObjectId ||
          edge_bundle_b == kInvalidObjectId ||
          edge_bundle_a == edge_bundle_b) {
        continue;
      }
      const std::size_t lane_count =
          static_cast<std::size_t>(bundle->conductor_count);
      if (row_continuity_input_.has_value()) {
        const auto constrained = constrained_lane_pairs(
            node_id, link_a, link_b, lane_count);
        if (!constrained.ok) {
          out.error = constrained.error;
          return out;
        }
        for (const auto& [lane_a, lane_b] : constrained.value) {
          if (!bind_continuity_lane(node_id, link_a, link_b, bundle_index,
                                    lane_a, lane_b)) {
            return out;
          }
        }
      } else {
        const EditResult<bool> mirror = mirror_permutable_continuity_lanes(
            state_, node_id, edge_bundle_a, edge_bundle_b);
        if (!mirror.ok) {
          out.error = mirror.error;
          return out;
        }
        for (std::size_t lane = 0; lane < lane_count; ++lane) {
          const std::size_t right_lane =
              mirror.value ? lane_count - 1 - lane : lane;
          if (!bind_continuity_lane(node_id, link_a, link_b, bundle_index,
                                    lane, right_lane)) {
            return out;
          }
        }
      }
    }
  }

  out.value = true;
  out.ok = true;
  return out;
}

// What a span's layout is decided by comes from its two ends alone, so a drawn
// line and one read back from a save go through the same rule.
SpanLayoutRule pipeline::layout_rule(ObjectId span_id, const endpoint_facts& start,
                                     const endpoint_facts& end) const {
  const Span* span = state_.view().spans().find(span_id);
  SpanLayoutRule rule{};
  rule.span_id = span_id;
  rule.flow_kind = BackboneFlowKind::kMain;
  rule.pass_mode = CurvePassMode::kPassThrough;
  auto endpoint_rule = [&](const endpoint_facts& facts, bool is_start) {
    EndpointLayoutRule e{};
    e.endpoint_node_id = facts.endpoint_node;
    e.port_id = facts.port;
    e.semantic.owner_pole_id = facts.pole;
    e.flow_kind = BackboneFlowKind::kMain;
    e.origin = LayoutOriginKind::kMainSupport;
    e.endpoint_source = LayoutEndpointSourceKind::kPlainSupport;
    e.port_source = PortPlacementSourceKind::kGenerated;
    e.side = SlotSide::kCenter;
    e.endpoint_mode = CurveEndpointMode::kDirectThrough;
    e.same_level_feasible = true;
    e.source_projection = facts.projection;
    if (facts.support_group_id >= 0) {
      const double automatic_down = std::max(0.0, -facts.endpoint_offset_m);
      const double resolved_down =
          span == nullptr ? automatic_down
                          : state_.resolve_span_branch_down_offset_m(*span, automatic_down);
      e.origin = LayoutOriginKind::kPlacementConstraint;
      e.default_lower_required = automatic_down > 0.0;
      e.same_level_feasible = false;
      e.same_level_reason = SameLevelFeasibilityReason::kBundleRule;
      e.semantic.lower_required = automatic_down > 0.0;
      e.semantic.lowering_blocked_by_policy = false;
      e.semantic.support_group_id = facts.support_group_id;
      e.semantic.side_assignment_rule = SideAssignmentRuleKind::kChord;
      e.semantic.support_orientation_rule = SupportOrientationRuleKind::kChord;
      e.semantic.support_orientation_basis = SupportOrientationBasisKind::kChordForward;
      e.semantic.has_side_axis = true;
      // R5 fallback: deferred support-group axis classification. Tightening this needs a focused support-group invariant.
      e.semantic.side_axis = HorizontalNormalizedOr(facts.row_axis);
      e.semantic.chosen_side_sign = 1.0;
      e.endpoint_offset_z_m = -resolved_down;
      e.automatic_endpoint_offset_z_m = facts.endpoint_offset_m;
      e.branch_down_offset_m = resolved_down;
      e.automatic_branch_down_offset_m = automatic_down;
    }
    if (span != nullptr && state_.has_span_branch_down_offset_override(span_id)) {
      const double automatic_down = e.automatic_branch_down_offset_m;
      const double resolved_down = state_.resolve_span_branch_down_offset_m(*span, automatic_down);
      if (resolved_down > 0.0) {
        e.default_lower_required = true;
        e.semantic.lower_required = true;
        e.semantic.lowering_blocked_by_policy = false;
        e.same_level_feasible = false;
        e.same_level_reason = SameLevelFeasibilityReason::kBundleRule;
        e.endpoint_offset_z_m = -resolved_down;
        e.branch_down_offset_m = resolved_down;
        e.automatic_branch_down_offset_m = automatic_down;
      }
    }
    if (const int socket_id = span == nullptr ? -1 : state_.resolve_span_endpoint_socket_id(*span, is_start);
        socket_id >= 0) {
      e.endpoint_source = LayoutEndpointSourceKind::kAttachmentSocketOverride;
      e.attachment_request.kind = EndpointAttachmentRequestKind::kAttachmentSocket;
      e.attachment_request.requested_socket_id = socket_id;
      e.resolved_socket_id = socket_id;
    }
    return e;
  };
  rule.start = endpoint_rule(start, true);
  rule.end = endpoint_rule(end, false);
  for (const EndpointLayoutRule* endpoint : {&rule.start, &rule.end}) {
    if (!UsesAuthoritativeGroupedLoweredSupport(endpoint->semantic)) {
      continue;
    }
    SupportGroupDecision& group =
        rule.support_group_rules[LoweredSupportGroupKeyFromDecision(endpoint->semantic)];
    CopyLayoutSemantic(group, endpoint->semantic);
    group.side = endpoint->side;
    group.origin = endpoint->origin;
    group.order_decision_policy = endpoint->order_decision_policy;
    group.order_decision_choice = endpoint->order_decision_choice;
    group.order_decision_choice_reason = endpoint->order_decision_choice_reason;
    group.chosen_side = endpoint->chosen_side;
    group.used_junction_pair_side_assignment = endpoint->used_junction_pair_side_assignment;
  }
  return rule;
}

rules pipeline::make(const topo& made, const pairs& ps, const groups& placement) const {
  rules out{};
  for (const tspan& span : made.spans) {
    auto facts_at = [&](std::size_t row_id, std::size_t lane) {
      const trow& row = made.rows[row_id];
      endpoint_facts facts{};
      const node* at = row.node < g_.nodes.size() ? &g_.nodes[row.node] : nullptr;
      facts.pole = row.pole;
      facts.endpoint_node = at != nullptr && ownerless_support(at->support) ? at->saved : row.pole;
      facts.port = port_for_link(row, span.link, span.bundle, lane);
      if (at != nullptr && at->has_source_edge) {
        facts.projection = source_projection_for(
            state_, *at,
            saved_branch_lines(state_.view(), saved_edge_for(state_, g_, g_.links[span.link]),
                               edge_bundle_for(state_, g_, g_.links[span.link], made.bundles[span.bundle])),
            span.lane);
      }
      const auto group_for = std::ranges::find_if(placement.items, [&](const group& item) {
        return std::ranges::any_of(item.row_members, [&](const group_member& member) {
          return member.row == row_id && member.bundle == span.bundle;
        });
      });
      if (group_for != placement.items.end()) {
        facts.support_group_id = static_cast<int>(group_for->id);
        facts.endpoint_offset_m = group_for->endpoint_offset_m;
        facts.row_axis = group_for->group_axis;
      }
      return facts;
    };
    out.data.spans.push_back(
        layout_rule(span.id, facts_at(span.arow, span.a_lane), facts_at(span.brow, span.b_lane)));
  }
  return out;
}

EditResult<bool> pipeline::draw_saved() {
  EditResult<bool> out{};
  const CoreView view = state_.view();
  const BackboneIndex& index = view.backbone_index();
  rules all{};
  for (const SavedBackboneSpanBinding& binding : view.backbone().span_bindings) {
    const Span* span = view.spans().find(binding.span_id);
    const SavedBackboneEdgeBundle* edge_bundle = view.backbone_edge_bundle(binding.edge_bundle_id);
    const Bundle* bundle = edge_bundle == nullptr ? nullptr : view.bundles().find(edge_bundle->bundle_id);
    if (span == nullptr || bundle == nullptr) {
      out.error = "authoritative invalid input: saved span " + std::to_string(binding.span_id) +
                  " has lost its line";
      return out;
    }
    const auto template_it = view.bundle_templates().find(bundle->bundle_template_id);
    auto facts_at = [&](ObjectId port_id) {
      endpoint_facts facts{};
      facts.port = port_id;
      const auto held = index.port_bindings_by_port.find(port_id);
      if (held == index.port_bindings_by_port.end()) return facts;
      for (const std::size_t position : held->second) {
        const SavedBackbonePortBinding& at = view.backbone().port_bindings[position];
        if (at.edge_bundle_id != binding.edge_bundle_id) continue;
        const SavedBackboneNode* saved = view.backbone_node(at.row_key.node_id);
        if (saved == nullptr) continue;
        facts.pole = saved->pole_id;
        facts.endpoint_node = ownerless_support(saved->support_kind) ? saved->node_id : saved->pole_id;
        if (saved->has_source_edge) {
          node tapped{};
          tapped.has_source_edge = true;
          tapped.source_edge_node_a = saved->source_edge_node_a;
          tapped.source_edge_node_b = saved->source_edge_node_b;
          tapped.source_edge_t = saved->source_edge_t;
          facts.projection = source_projection_for(
              state_, tapped, saved_branch_lines(view, edge_bundle->edge_id, binding.edge_bundle_id), binding.lane_index);
        }
        if (at.support_group_id >= 0 && template_it != view.bundle_templates().end() &&
            template_it->second.enable_branch_down_offset) {
          facts.support_group_id = at.support_group_id;
          facts.endpoint_offset_m = template_it->second.branch_endpoint_offset_m * at.support_level;
          const double yaw = at.layout_yaw_deg / kRadiansToDegrees;
          facts.row_axis = ComputeLateralAxis({std::cos(yaw), std::sin(yaw), 0.0});
        }
        return facts;
      }
      return facts;
    };
    all.data.spans.push_back(layout_rule(span->id, facts_at(span->port_a_id), facts_at(span->port_b_id)));
  }
  save(all);
  EditResult<FixturePlacementPlanByPort> fixtures =
      fixture_placement_plan_from_cache_with_rules(state_, all.data.spans, nullptr);
  if (!fixtures.ok) {
    out.error = fixtures.error;
    return out;
  }
  const auto endpoint_at = [&](const EndpointLayoutRule& endpoint) {
    return resolve_span_layout_endpoint(state_, view.edit_state(), endpoint, &fixtures.value);
  };
  // A line tapping another in mid air hangs from that one's curve, so each pass
  // draws what no longer waits for a line still to come.
  with_visual_curves_ = false;
  std::unordered_set<ObjectId> waiting{};
  for (const SavedBackboneSpanBinding& binding : view.backbone().span_bindings) {
    waiting.insert(binding.edge_bundle_id);
  }
  const auto waits = [&](const EndpointLayoutRule& endpoint) {
    return endpoint.source_projection.valid() &&
           waiting.contains(endpoint.source_projection.source_edge_bundle_id);
  };
  layout whole{};
  std::vector<SpanLayoutRule> pending = std::move(all.data.spans);
  while (!pending.empty()) {
    auto rest = std::partition(pending.begin(), pending.end(), [&](const SpanLayoutRule& rule) {
      return !waits(rule.start) && !waits(rule.end);
    });
    // Lines that hang from each other have no first one; the points they were
    // put up at still stand.
    if (rest == pending.begin()) {
      for (SpanLayoutRule& rule : pending) rule.start.source_projection = rule.end.source_projection = {};
      rest = pending.end();
    }
    layout placed{};
    for (auto rule = pending.begin(); rule != rest; ++rule) {
      for (EndpointLayoutRule* endpoint : {&rule->start, &rule->end}) {
        if (endpoint->source_projection.valid() &&
            !source_edge_projection_world(state_, endpoint->source_projection).has_value()) {
          endpoint->source_projection = {};
        }
      }
      EditResult<SpanLayoutEntry> entry = derive_span_layout(*rule, endpoint_at, 0);
      if (!entry.ok) {
        out.error = entry.error;
        return out;
      }
      placed.entries.push_back(std::move(entry.value));
    }
    EditResult<geom> shaped = make(placed);
    if (!shaped.ok) {
      out.error = shaped.error;
      return out;
    }
    save(make(placed, shaped.value));
    save(std::move(shaped.value));
    for (auto rule = pending.begin(); rule != rest; ++rule) {
      const auto drawn = index.span_edge_bundle.find(rule->span_id);
      if (drawn != index.span_edge_bundle.end()) waiting.erase(drawn->second);
    }
    std::ranges::move(placed.entries, std::back_inserter(whole.entries));
    pending.erase(pending.begin(), rest);
  }
  save(std::move(whole));
  out.ok = out.value = true;
  return out;
}

EditResult<layout> pipeline::make(const rules& made,
                                  const std::unordered_set<ObjectId>& pole_scope) const {
  EditResult<layout> out{};
  // rulesを実座標へ解決し、同じfixture planからmodel instanceもmaterializeする。
  const EditState& edit = state_.view().edit_state();
  // The scope holds every pole these rules end on, so narrowing the plan to it
  // still answers every endpoint the derive below resolves, and the rows it
  // reads are the ones at those poles.
  const ModelPoleScope* scope = pole_scope.empty() ? nullptr : &pole_scope;
  EditResult<FixturePlacementPlanByPort> fixture_plan =
      fixture_placement_plan_from_cache_with_rules(state_, made.data.spans, scope);
  if (!fixture_plan.ok) {
    out.error = fixture_plan.error;
    return out;
  }
  const auto endpoint_resolver = [&](const EndpointLayoutRule& endpoint) {
    return resolve_span_layout_endpoint(state_, edit, endpoint, &fixture_plan.value);
  };
  for (const SpanLayoutRule& rule : made.data.spans) {
    const Span* span = edit.spans.find(rule.span_id);
    if (span == nullptr) {
      out.error = "backbone internal: backbone layout: span not found";
      return out;
    }
    EditResult<SpanLayoutEntry> entry = derive_span_layout(rule, endpoint_resolver, 0);
    if (!entry.ok) {
      out.error = entry.error;
      return out;
    }
    out.value.entries.push_back(std::move(entry.value));
  }
  EditResult<VisualModelInstanceCache> model_instances =
      materialize_model_assemblies(state_, fixture_plan.value, scope);
  if (!model_instances.ok) {
    out.error = model_instances.error;
    return out;
  }
  out.value.model_instances = std::move(model_instances.value);
  out.ok = true;
  return out;
}

EditResult<geom> pipeline::make(const layout& made) const {
  EditResult<geom> out{};
  // 確定済みlayoutからcurve、bounds、viewer向けcurve partを派生する。
  out.value.curves.data.reserve(made.entries.size());
  out.value.boxes.data.reserve(made.entries.size());
  for (const SpanLayoutEntry& entry : made.entries) {
    EditResult<DetailCurve> detail = make_curve(state_, entry.span_id, entry);
    if (!detail.ok) {
      out.error = detail.error;
      return out;
    }
    BoundsCacheEntry cached = bounds(detail.value);
    out.value.boxes.data.push_back({entry.span_id, std::move(cached)});
    out.value.curves.data.push_back({entry.span_id, std::move(detail.value)});
  }
  if (!with_visual_curves_) {
    out.value.visual_curves_built = false;
    out.ok = true;
    return out;
  }
  std::vector<ObjectId> visual_scope_span_ids{};
  visual_scope_span_ids.reserve(made.entries.size());
  for (const SpanLayoutEntry& entry : made.entries) {
    visual_scope_span_ids.push_back(entry.span_id);
  }
  EditResult<VisualCurvePartCache> visual_curves = make_visual_curve_parts(
      state_, made, visual_scope_span_ids, &out.value.curves, &out.value.visual_scope);
  if (!visual_curves.ok) {
    out.error = visual_curves.error;
    return out;
  }
  out.value.visual_curves = std::move(visual_curves.value);
  out.ok = true;
  return out;
}

draw pipeline::make(const layout& placed, const geom& shaped) const {
  draw out{};
  // geometryを描画用mesh情報へ変換し、layoutからvisual metadataを作る。
  out.visuals.reserve(placed.entries.size());
  out.renders.reserve(shaped.curves.data.size());
  const VisualSettings& visual_settings = state_.view().visual_settings();
  for (const auto& item : shaped.curves.data) {
    out.renders.push_back({item.first, render(state_, item.first, item.second)});
  }
  for (const SpanLayoutEntry& entry : placed.entries) {
    out.visuals.push_back({entry.span_id, visual(visual_settings, entry)});
  }
  return out;
}

void pipeline::save(const rules& made) {
  state_.cache_span_rules(made.data);
}

void pipeline::save(layout made) {
  instrumentation::count_group_cache_refresh();
  struct cached_group {
    LoweredSupportGroupKey key{};
    SupportGroupDecision decision{};
    LoweredSupportGroupPlacement placement{};
  };
  std::vector<cached_group> groups{};
  auto group_for = [&](const LoweredSupportGroupKey& key) -> cached_group& {
    for (cached_group& item : groups) {
      if (item.key == key) {
        return item;
      }
    }
    cached_group item{};
    item.key = key;
    item.placement.grouped_port_count = 0;
    groups.push_back(std::move(item));
    return groups.back();
  };
  auto collect_group = [&](const LayoutEndpoint& endpoint) {
    if (!UsesAuthoritativeGroupedLoweredSupport(endpoint)) {
      return;
    }
    const LoweredSupportGroupKey key = LoweredSupportGroupKeyFromDecision(endpoint);
    cached_group& item = group_for(key);
    CopyLayoutSemantic(item.decision, endpoint);
    item.decision.side = endpoint.side;
    item.decision.origin = endpoint.origin;
    item.decision.order_decision_policy = endpoint.order_decision_policy;
    item.decision.order_decision_choice = endpoint.order_decision_choice;
    item.decision.order_decision_choice_reason = endpoint.order_decision_choice_reason;
    item.decision.chosen_side = endpoint.chosen_side;
    item.decision.used_junction_pair_side_assignment = endpoint.used_junction_pair_side_assignment;
    item.placement.grouped_port_count += 1;
    item.placement.down_offset_m = std::max(item.placement.down_offset_m, endpoint.branch_down_offset_m);
    if (item.placement.attachment_worlds.empty()) {
      item.placement.mount_world = endpoint.support_world;
      item.placement.tip_world = endpoint.endpoint_world;
    }
    item.placement.attachment_worlds.push_back(endpoint.endpoint_world);
  };
  for (const SpanLayoutEntry& entry : made.entries) {
    collect_group(entry.start);
    collect_group(entry.end);
  }
  for (cached_group& item : groups) {
    state_.cache_support_group(std::move(item.decision), std::move(item.placement));
  }
  for (SpanLayoutEntry& entry : made.entries) {
    state_.cache_span_layout(std::move(entry));
  }
}

void pipeline::save(geom made) {
  for (auto& item : made.curves.data) {
    state_.cache_span_curve(item.first, std::move(item.second));
  }
  for (auto& item : made.boxes.data) {
    state_.cache_span_bounds(item.first, std::move(item.second));
  }
  if (!made.visual_curves_built) {
    return;
  }
  if (made.visual_scope.changed_spans.empty()) {
    state_.cache_visual_curve_parts(std::move(made.visual_curves));
    return;
  }
  state_.merge_visual_curve_parts(made.visual_scope.changed_spans,
                                  made.visual_scope.affected_nodes,
                                  std::move(made.visual_curves), made.visual_scope.met_spans);
}

void pipeline::save(draw made) {
  for (auto& item : made.visuals) {
    state_.cache_span_visual(item.first, std::move(item.second));
  }
  for (auto& item : made.renders) {
    state_.cache_span_render(item.first, std::move(item.second));
  }
}

} // namespace city::wire::generation::backbone
