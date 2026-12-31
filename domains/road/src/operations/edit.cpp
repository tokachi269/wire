// Editing a road that already exists: its shape, where its nodes sit, and
// removing one segment together with the state only it owned.
#include "city/road/road.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "operation_plan.hpp"
#include "../geometry/alignment.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <map>
#include <set>

namespace city::road {
namespace {

using internal::add;
using internal::align_first_span_start;
using internal::align_last_span_end;
using internal::distance;
using internal::find_node;
using internal::find_policy_override;
using internal::find_approach_override;
using internal::find_segment;
using internal::node_degree;
using internal::find_template;
using internal::find_transition;
using internal::is_finite;
using internal::distance_epsilon;
using internal::magnitude;
using internal::make_linear_shape;
using internal::manual_area_distance_bounds;
using internal::manual_line_distance_bounds;
using internal::path_end;
using internal::path_start;
using internal::PathSplit;
using internal::scale;
using internal::shift_manual_line_distance;
using internal::split_path_at_distance;
using internal::subtract;

} // namespace

Result<bool> RoadState::EditSegmentShape(EditSegmentShapeRequest request) {
  const RoadSegmentId segment_id = request.segment_id;
  SegmentShape shape = std::move(request.shape);
  const RoadSegment* segment = find_segment(graph_, segment_id);
  if (segment == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "road segment does not exist");
  }
  const RoadNode* node_a = find_node(graph_, segment->node_a);
  const RoadNode* node_b = find_node(graph_, segment->node_b);
  const Result<Path> alignment = DeriveCanonicalAlignment(node_a->position, node_b->position, shape);
  if (!alignment.ok) return Result<bool>::Fail(alignment.failure_category, alignment.error);
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  RoadSegment replacement = *segment;
  replacement.shape = std::move(shape);
  plan.replace_segments.push_back(std::move(replacement));
  plan.fit_segments.push_back(segment_id);
  return Execute(plan);
}

Result<bool> RoadState::MoveNode(MoveNodeRequest request) {
  const RoadNodeId node_id = request.node_id;
  const Vec2d position = request.position;
  if (!is_finite(position) ||
      (request.elevation_m.has_value() && !is_finite(*request.elevation_m))) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road node position is non-finite");
  }
  const RoadNode* node = find_node(graph_, node_id);
  if (node == nullptr) return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "road node does not exist");
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  RoadNode replacement = *node;
  replacement.position = position;
  if (request.elevation_m.has_value()) {
    replacement.elevation_m = *request.elevation_m;
    replacement.follows_ground = false;
  }
  plan.replace_nodes.push_back(replacement);
  plan.fit_nodes.push_back(node_id);
  for (const RoadSegment* beside : graph_.segments.referring(node_id)) {
    const RoadSegment& segment = *beside;
    plan.fit_segments.push_back(segment.id);
    if (segment.shape.intent != SegmentShapeIntent::kStraight) continue;
    const RoadNode* node_a = find_node(graph_, segment.node_a);
    const RoadNode* node_b = find_node(graph_, segment.node_b);
    if (node_a == nullptr || node_b == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road segment endpoint node is missing");
    }
    const Vec2d start = segment.node_a == node_id ? position : node_a->position;
    const Vec2d end = segment.node_b == node_id ? position : node_b->position;
    Result<SegmentShape> linear_shape = make_linear_shape(start, end);
    if (!linear_shape.ok) {
      return Result<bool>::Fail(linear_shape.failure_category, linear_shape.error);
    }
    RoadSegment updated = segment;
    updated.shape = std::move(linear_shape.value);
    plan.replace_segments.push_back(std::move(updated));
  }
  return Execute(plan);
}

Result<bool> RoadState::FitToGround(FitToGroundRequest request) {
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  for (const RoadSegmentId segment_id : request.segment_ids) {
    const RoadSegment* segment = find_segment(graph_, segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road segment does not exist");
    }
    plan.fit_nodes.push_back(segment->node_a);
    plan.fit_nodes.push_back(segment->node_b);
  }
  plan.fit_segments = std::move(request.segment_ids);
  return Execute(plan);
}

Result<RoadStructureId> RoadState::AddRoadStructure(AddRoadStructureRequest request) {
  operations::OperationPlan plan{};
  const RoadStructureId id = next_id_;
  plan.next_id_after = next_id_ + 1;
  request.structure.id = id;
  plan.add_structures.push_back(std::move(request.structure));
  const Result<bool> added = Execute(plan);
  return added.ok ? Result<RoadStructureId>::Ok(id)
                  : Result<RoadStructureId>::Fail(added.failure_category, added.error);
}

Result<bool> RoadState::SetSegmentStructure(SetSegmentStructureRequest request) {
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  for (const RoadSegmentId segment_id : request.segment_ids) {
    const RoadSegment* segment = find_segment(graph_, segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road segment does not exist");
    }
    RoadSegment replacement = *segment;
    replacement.structure = request.structure;
    plan.replace_segments.push_back(std::move(replacement));
  }
  plan.fit_segments = std::move(request.segment_ids);
  return Execute(plan);
}

Result<bool> RoadState::SetSegmentCondition(SetSegmentConditionRequest request) {
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  for (const RoadSegmentId segment_id : request.segment_ids) {
    const RoadSegment* segment = find_segment(graph_, segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road segment does not exist");
    }
    RoadSegment replacement = *segment;
    replacement.condition = request.condition;
    plan.replace_segments.push_back(std::move(replacement));
  }
  return Execute(plan);
}

Result<bool> RoadState::DeleteSegment(DeleteSegmentRequest request) {
  const RoadSegmentId segment_id = request.segment_id;
  const RoadSegment* target = find_segment(graph_, segment_id);
  if (target == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road segment does not exist");
  }
  operations::OperationPlan plan{};
  std::uint64_t next_id = next_id_;
  plan.remove_segments.push_back(segment_id);
  const RoadCorridor* corridor = FindCorridorForSegment(graph_, segment_id);
  if (corridor == nullptr) {
    return Result<bool>::Fail(
        CommitFailureCategory::kInternalError, "road segment corridor is missing");
  }
  const auto ref_it =
      std::find_if(corridor->segments.begin(), corridor->segments.end(),
                   [segment_id](const DirectedSegmentRef& ref) {
                     return ref.segment_id == segment_id;
                   });
  if (ref_it == corridor->segments.end()) {
    return Result<bool>::Fail(
        CommitFailureCategory::kInternalError, "road corridor segment reference is missing");
  }
  std::vector<DirectedSegmentRef> before(corridor->segments.begin(), ref_it);
  std::vector<DirectedSegmentRef> after(ref_it + 1,
                                        corridor->segments.end());
  if (before.empty() && after.empty()) {
    plan.remove_corridors.push_back(corridor->id);
  } else if (before.empty() || after.empty()) {
    RoadCorridor replacement = *corridor;
    replacement.segments =
        before.empty() ? std::move(after) : std::move(before);
    plan.replace_corridors.push_back(std::move(replacement));
  } else {
    RoadCorridor start_side = *corridor;
    start_side.segments = std::move(before);
    RoadCorridor end_side{next_id++, corridor->layout_template_id,
                          std::move(after)};
    plan.replace_corridors.push_back(std::move(start_side));
    plan.add_corridors.push_back(std::move(end_side));
  }
  for (const RoadNodeId node_id :
       std::array<RoadNodeId, 2>{target->node_a, target->node_b}) {
    if (node_degree(graph_, node_id) == 1) {
      plan.remove_nodes.push_back(node_id);
    }
  }
  for (const RoadNodeId node_id : plan.remove_nodes) {
    for (const NodeConnectionPolicyOverride* policy : graph_.connection_policy_overrides.referring(node_id))
      plan.remove_connection_policy_overrides.push_back(policy->id);
  }
  for (const ManualLineMarking* marking : graph_.manual_lines.referring(segment_id))
    plan.remove_manual_lines.push_back(marking->id);
  for (const ManualAreaMarking* marking : graph_.manual_areas.referring(segment_id))
    plan.remove_manual_areas.push_back(marking->id);
  for (const SideOverride* item : graph_.side_overrides.referring(segment_id))
    plan.remove_side_overrides.push_back(item->id);
  for (const LaneConnection* connection : graph_.lane_connections.referring(segment_id))
    plan.remove_lane_connections.push_back(connection->id);
  for (const BoundaryContinuation* continuation : graph_.boundary_continuations.referring(segment_id))
    plan.remove_boundary_continuations.push_back(continuation->id);
  for (const ApproachGeometryOverride* override : graph_.approach_geometry_overrides.referring(segment_id))
    plan.remove_approach_geometry_overrides.push_back(override->key);
  // Each goes with the segment, or with a junction that goes with it.
  std::set<AutoMarkingKey> auto_markings{};
  std::set<JunctionMarkingOverrideId> junction_markings{};
  std::vector<std::uint64_t> gone = plan.remove_nodes;
  gone.push_back(segment_id);
  for (const std::uint64_t id : gone) {
    for (const AutoMarkingOverride* override : graph_.auto_marking_overrides.referring(id))
      auto_markings.insert(override->key);
    for (const JunctionMarkingOverride* override : graph_.junction_marking_overrides.referring(id))
      junction_markings.insert(override->id);
  }
  std::map<RoadAreaId, RoadArea> closed{};
  for (const RoadNodeId id : plan.remove_nodes) {
    for (const RoadArea* area : graph_.areas.referring(id)) {
      RoadArea& left = closed.try_emplace(area->id, *area).first->second;
      std::size_t mouths = 0;
      for (AreaPoint& point : left.outline.points) {
        std::erase(point.mouths, id);
        mouths += point.mouths.size();
      }
      if (mouths == 0) left.elevation_m = find_node(graph_, id)->elevation_m;
    }
  }
  for (auto& [id, area] : closed) plan.replace_areas.push_back(std::move(area));
  plan.remove_auto_marking_overrides.assign(auto_markings.begin(), auto_markings.end());
  plan.remove_junction_marking_overrides.assign(junction_markings.begin(), junction_markings.end());
  if (target->transition.has_value() && graph_.segments.count_referring(*target->transition) == 1)
    plan.remove_transitions.push_back(*target->transition);
  plan.next_id_after = next_id;
  return Execute(plan);
}

Result<SideOverrideId> RoadState::AddSideOverride(AddSideOverrideRequest request) {
  using Out = Result<SideOverrideId>;
  const DerivedSegment* segment = FindDerivedSegment(derived_, request.segment_id);
  if (segment == nullptr)
    return Out::Fail(CommitFailureCategory::kInvalidInput, "road segment does not exist");
  if (!is_finite(request.middle_m) || request.middle_m < 0.0 || request.middle_m > segment->length_m)
    return Out::Fail(CommitFailureCategory::kInvalidInput, "side override lies off the road segment");
  const SideOverrideId id = next_id_;
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_ + 1;
  plan.add_side_overrides.push_back(
      SideOverride{id, request.segment_id, request.side,
                   internal::from_nearer_end(request.middle_m, segment->length_m), request.length_m,
                   request.edge_step_m, request.ramp_m});
  RoadState trial = *this;
  const Result<bool> added = trial.Execute(plan);
  if (!added.ok) return Out::Fail(added.failure_category, added.error);
  const std::vector<DerivedSideOverride>& openings =
      FindDerivedSegment(trial.derived_, request.segment_id)->side_overrides;
  if (std::ranges::none_of(openings, [id](const DerivedSideOverride& item) { return item.id == id && item.drawn; }))
    return Out::Fail(CommitFailureCategory::kNotImplemented, "the road has no edge to lower here");
  *this = std::move(trial);
  return Out::Ok(id);
}

Result<std::size_t> RoadState::SetGeneratedSideOverrides(const std::vector<AddSideOverrideRequest>& wanted) {
  using Out = Result<std::size_t>;
  constexpr double kSameM = 1e-4;
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  std::set<SideOverrideId> kept{};
  std::size_t left_out = 0;
  for (const AddSideOverrideRequest& request : wanted) {
    const DerivedSegment* segment = FindDerivedSegment(derived_, request.segment_id);
    if (segment == nullptr || !is_finite(request.middle_m) || request.middle_m < 0.0 ||
        request.middle_m > segment->length_m) {
      ++left_out;
      continue;
    }
    const auto near = graph_.side_overrides.referring(request.segment_id);
    const auto middle_of = [&](const SideOverride& item) {
      return internal::distance_value(item.middle, segment->length_m);
    };
    const auto by_hand = std::ranges::any_of(near, [&](const SideOverride* item) {
      return !item->generated && item->side == request.side &&
             std::abs(middle_of(*item) - request.middle_m) < (item->length_m + request.length_m) * 0.5;
    });
    if (by_hand) {
      ++left_out;
      continue;
    }
    const auto same = std::ranges::find_if(near, [&](const SideOverride* item) {
      return item->generated && item->side == request.side && !kept.contains(item->id) &&
             std::abs(middle_of(*item) - request.middle_m) < kSameM &&
             std::abs(item->length_m - request.length_m) < kSameM && item->edge_step_m == request.edge_step_m &&
             item->ramp_m == request.ramp_m;
    });
    if (same != near.end()) {
      kept.insert((*same)->id);
      continue;
    }
    plan.add_side_overrides.push_back(
        SideOverride{plan.next_id_after++, request.segment_id, request.side,
                     internal::from_nearer_end(request.middle_m, segment->length_m), request.length_m,
                     request.edge_step_m, request.ramp_m, true});
  }
  for (const SideOverride& item : graph_.side_overrides)
    if (item.generated && !kept.contains(item.id)) plan.remove_side_overrides.push_back(item.id);
  if (plan.add_side_overrides.empty() && plan.remove_side_overrides.empty()) return Out::Ok(left_out);

  RoadState trial = *this;
  if (const Result<bool> done = trial.Execute(plan); !done.ok) return Out::Fail(done.failure_category, done.error);
  operations::OperationPlan undrawn{};
  undrawn.next_id_after = trial.next_id_;
  for (const SideOverride& added : plan.add_side_overrides) {
    const auto& openings = FindDerivedSegment(trial.derived_, added.segment_id)->side_overrides;
    if (std::ranges::none_of(openings, [&](const DerivedSideOverride& item) { return item.id == added.id && item.drawn; }))
      undrawn.remove_side_overrides.push_back(added.id);
  }
  if (!undrawn.remove_side_overrides.empty()) {
    left_out += undrawn.remove_side_overrides.size();
    if (const Result<bool> done = trial.Execute(undrawn); !done.ok) return Out::Fail(done.failure_category, done.error);
  }
  *this = std::move(trial);
  return Out::Ok(left_out);
}

Result<bool> RoadState::RemoveSideOverride(RemoveSideOverrideRequest request) {
  if (!graph_.side_overrides.contains(request.id))
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "side override does not exist");
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  plan.remove_side_overrides.push_back(request.id);
  return Execute(plan);
}

namespace {

template <typename Change>
void change_approach(const SavedRoadGraph& graph, const ApproachKey& key, Change change, operations::OperationPlan& plan) {
  ApproachGeometryOverride row{key};
  if (const ApproachGeometryOverride* saved = graph.approach_geometry_overrides.find(key)) {
    row = *saved;
    plan.remove_approach_geometry_overrides.push_back(key);
  }
  change(row);
  if (row != ApproachGeometryOverride{key}) plan.add_approach_geometry_overrides.push_back(row);
}

} // namespace

Result<bool> RoadState::SetJunctionPriority(SetJunctionPriorityRequest request) {
  const ResolvedConnection* junction = FindResolvedConnection(derived_, request.node_id);
  if (junction == nullptr || junction->kind != NodeConnectionKind::kJunction || junction->approaches.size() < 3)
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "no junction is here");
  if (request.priority != JunctionPriority::kOneRoadPasses) request.passing.reset();
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  std::optional<NodeConnectionPolicy> policy{};
  if (request.priority == JunctionPriority::kOneRoadPasses) policy = NodeConnectionPolicy::kOneRoadPasses;
  if (request.priority == JunctionPriority::kAllStop) policy = NodeConnectionPolicy::kAllStop;
  bool same = !policy.has_value();
  for (const NodeConnectionPolicyOverride* row : graph_.connection_policy_overrides.referring(request.node_id)) {
    same = policy == row->policy;
    plan.remove_connection_policy_overrides.push_back(row->id);
  }
  for (const ResolvedApproach& approach : junction->approaches) {
    const ApproachGeometryOverride* saved = graph_.approach_geometry_overrides.find(approach.key);
    const bool passes = request.passing == approach.key;
    if ((saved != nullptr && saved->passes) == passes) continue;
    same = false;
    change_approach(graph_, approach.key, [passes](ApproachGeometryOverride& row) { row.passes = passes; }, plan);
  }
  if (same) return Result<bool>::Ok(true);
  if (policy.has_value()) {
    plan.add_connection_policy_overrides.push_back({next_id_, request.node_id, *policy});
    plan.next_id_after = next_id_ + 1;
  }
  RoadState trial = *this;
  const Result<bool> set = trial.Execute(plan);
  if (!set.ok) return set;
  if (policy == NodeConnectionPolicy::kOneRoadPasses) {
    const std::optional<ThroughRoad>& through = FindResolvedConnection(trial.derived_, request.node_id)->through;
    if (!through.has_value() ||
        (request.passing.has_value() && through->from != *request.passing && through->to != *request.passing))
      return Result<bool>::Fail(CommitFailureCategory::kNotImplemented, "no road runs on through here");
  }
  *this = std::move(trial);
  return set;
}

Result<bool> RoadState::SetCornerCut(SetCornerCutRequest request) {
  const ResolvedConnection* junction = FindResolvedConnection(derived_, request.approach.node_id);
  const bool stands = junction != nullptr &&
                      std::ranges::any_of(junction->junction_corners, [&](const ResolvedJunctionCorner& corner) {
                        return corner.first_approach == request.approach && corner.holds_a_site;
                      });
  if (!stands) return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "no corner is here");
  const ApproachGeometryOverride* saved = graph_.approach_geometry_overrides.find(request.approach);
  if ((saved == nullptr ? CornerCut::kAuto : saved->left_corner) == request.cut) return Result<bool>::Ok(true);
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  change_approach(graph_, request.approach,
                  [&request](ApproachGeometryOverride& row) { row.left_corner = request.cut; }, plan);
  return Execute(plan);
}
} // namespace city::road
