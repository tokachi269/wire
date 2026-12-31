// Parting a segment: the owners past the cut move to the new half.
#include "split.hpp"

#include "../geometry/alignment.hpp"
#include "../geometry/geometry.hpp"
#include "../lookup.hpp"

#include <algorithm>
#include <iterator>

namespace city::road::operations {
namespace {

using internal::distance_epsilon;
using internal::find_approach_override;
using internal::find_node;
using internal::find_segment;
using internal::find_transition;
using internal::is_finite;
using internal::manual_area_distance_bounds;
using internal::manual_line_distance_bounds;
using internal::PathSplit;
using internal::shift_manual_line_distance;
using internal::split_path_at_distance;

std::optional<LaneEndpointKey> remap_split_lane_endpoint(
    LaneEndpointKey key, RoadSegmentId source_id, RoadSegmentId second_id) {
  if (key.segment_id != source_id) return key;
  if (key.endpoint_role == EndpointRole::kStart) return key;
  key.segment_id = second_id;
  return key;
}

std::optional<BoundaryEndpointKey> remap_split_boundary_endpoint(
    BoundaryEndpointKey key, RoadSegmentId source_id, RoadSegmentId second_id) {
  if (key.segment_id != source_id) return key;
  if (key.endpoint_role == EndpointRole::kStart) return key;
  key.segment_id = second_id;
  return key;
}

template <typename Id>
void append_once(std::vector<Id>& values, Id value) {
  if (std::find(values.begin(), values.end(), value) == values.end()) {
    values.push_back(value);
  }
}

// The saved rows that name `id`, and those an earlier split of the same plan has
// already moved, which may name it by now.
template <typename Rows>
std::vector<typename Rows::value_type> named_with_planned(
    const Rows& rows, std::uint64_t id, const std::vector<typename Rows::value_type>& planned) {
  std::vector<typename Rows::value_type> found{};
  for (const auto* row : rows.referring(id)) found.push_back(*row);
  for (const auto& moved : planned) {
    const auto* row = rows.find(moved.id);
    if (row != nullptr && std::find(found.begin(), found.end(), *row) == found.end()) found.push_back(*row);
  }
  std::ranges::sort(found, {}, [](const auto& row) { return row.id; });
  return found;
}

void plan_split_endpoint_topology_remap(const SavedRoadGraph& graph,
                                        RoadSegmentId source_id,
                                        RoadSegmentId second_id,
                                        OperationPlan& plan) {
  // A later split composes its endpoint substitution into the relation already
  // planned by an earlier split, while the saved row is removed only once.
  for (const LaneConnection& connection : named_with_planned(graph.lane_connections, source_id, plan.add_lane_connections)) {
    const auto planned = std::find_if(
        plan.add_lane_connections.begin(), plan.add_lane_connections.end(),
        [&connection](const LaneConnection& candidate) {
          return candidate.id == connection.id;
        });
    const LaneConnection& current =
        planned == plan.add_lane_connections.end() ? connection : *planned;
    const std::optional<LaneEndpointKey> source =
        remap_split_lane_endpoint(current.source, source_id, second_id);
    const std::optional<LaneEndpointKey> target =
        remap_split_lane_endpoint(current.target, source_id, second_id);
    if (!source.has_value() || !target.has_value()) {
      append_once(plan.remove_lane_connections, connection.id);
      if (planned != plan.add_lane_connections.end()) {
        plan.add_lane_connections.erase(planned);
      }
      continue;
    }
    if (*source == current.source && *target == current.target) continue;
    LaneConnection mapped = current;
    mapped.source = *source;
    mapped.target = *target;
    append_once(plan.remove_lane_connections, connection.id);
    if (planned == plan.add_lane_connections.end()) {
      plan.add_lane_connections.push_back(std::move(mapped));
    } else {
      *planned = std::move(mapped);
    }
  }
  for (const BoundaryContinuation& continuation :
       named_with_planned(graph.boundary_continuations, source_id, plan.add_boundary_continuations)) {
    const auto planned = std::find_if(
        plan.add_boundary_continuations.begin(),
        plan.add_boundary_continuations.end(),
        [&continuation](const BoundaryContinuation& candidate) {
          return candidate.id == continuation.id;
        });
    const BoundaryContinuation& current =
        planned == plan.add_boundary_continuations.end() ? continuation
                                                         : *planned;
    const std::optional<BoundaryEndpointKey> source =
        remap_split_boundary_endpoint(current.source, source_id,
                                      second_id);
    const std::optional<BoundaryEndpointKey> target =
        remap_split_boundary_endpoint(current.target, source_id,
                                      second_id);
    if (!source.has_value() || !target.has_value()) {
      append_once(plan.remove_boundary_continuations, continuation.id);
      if (planned != plan.add_boundary_continuations.end()) {
        plan.add_boundary_continuations.erase(planned);
      }
      continue;
    }
    if (*source == current.source && *target == current.target) {
      continue;
    }
    BoundaryContinuation mapped = current;
    mapped.source = *source;
    mapped.target = *target;
    append_once(plan.remove_boundary_continuations, continuation.id);
    if (planned == plan.add_boundary_continuations.end()) {
      plan.add_boundary_continuations.push_back(std::move(mapped));
    } else {
      *planned = std::move(mapped);
    }
  }
}

} // namespace

bool replace_in_corridor(const SavedRoadGraph& graph, RoadSegmentId segment_id,
                         const std::vector<RoadSegmentId>& pieces, OperationPlan& plan) {
  const RoadCorridor* corridor = FindCorridorForSegment(graph, segment_id);
  if (corridor == nullptr) return false;
  auto planned = std::ranges::find(plan.replace_corridors, corridor->id, &RoadCorridor::id);
  if (planned == plan.replace_corridors.end()) {
    plan.replace_corridors.push_back(*corridor);
    planned = std::prev(plan.replace_corridors.end());
  }
  auto& refs = planned->segments;
  const auto found = std::ranges::find(refs, segment_id, &DirectedSegmentRef::segment_id);
  if (found == refs.end()) return false;
  std::vector<DirectedSegmentRef> parts{};
  for (const RoadSegmentId id : pieces) parts.push_back({id, found->reversed});
  if (found->reversed) std::ranges::reverse(parts);
  refs.insert(refs.erase(found), parts.begin(), parts.end());
  return true;
}

Result<PlannedSegmentSplit> plan_segment_split(
    const SavedRoadGraph& graph, const DerivedRoad& derived,
    RoadSegmentId source_id, double segment_distance_m,
    OperationPlan& plan, std::uint64_t& next_id) {
  const RoadSegment* source = find_segment(graph, source_id);
  if (source == nullptr || !is_finite(segment_distance_m)) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInvalidInput, "road split request is invalid");
  }
  const Path* source_path = FindCanonicalAlignment(derived, source->id);
  if (source_path == nullptr) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInternalError,
        "road split canonical alignment is missing");
  }
  const Result<PathSplit> split =
      split_path_at_distance(*source_path, segment_distance_m);
  if (!split.ok) {
    return Result<PlannedSegmentSplit>::Fail(split.failure_category,
                                             split.error);
  }
  const Result<double> source_length = PathLength(*source_path);
  if (!source_length.ok || source_length.value <= distance_epsilon) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInternalError,
        "road split source length is invalid");
  }

  std::optional<RoadLayoutTransition> remapped_transition{};
  bool transition_moves_to_second = false;
  if (source->transition.has_value()) {
    const RoadLayoutTransition* transition =
        find_transition(graph, *source->transition);
    if (transition == nullptr) {
      return Result<PlannedSegmentSplit>::Fail(
          CommitFailureCategory::kInternalError,
          "transitioning road split data is incomplete");
    }
    if (transition->start.kind != DistanceRefKind::kRatio ||
        transition->end.kind != DistanceRefKind::kRatio) {
      return Result<PlannedSegmentSplit>::Fail(
          CommitFailureCategory::kNotImplemented,
          "only segment-local ratio transitions can be split");
    }
    const double split_t = segment_distance_m / source_length.value;
    const double start_t = transition->start.value;
    const double complete_t = transition->end.value;
    remapped_transition = *transition;
    if (split_t < start_t - distance_epsilon) {
      transition_moves_to_second = true;
      remapped_transition->start.value =
          (start_t - split_t) / (1.0 - split_t);
      remapped_transition->end.value =
          (complete_t - split_t) / (1.0 - split_t);
    } else if (split_t > complete_t + distance_epsilon) {
      remapped_transition->start.value = start_t / split_t;
      remapped_transition->end.value = complete_t / split_t;
    } else {
      return Result<PlannedSegmentSplit>::Fail(
          CommitFailureCategory::kNotImplemented,
          "a road cannot be split inside its section transition; choose a position before or after the lane change");
    }
  }

  for (const ManualLineMarking* marking : graph.manual_lines.referring(source->id)) {
    const auto [minimum, maximum] = manual_line_distance_bounds(*marking);
    if (minimum < segment_distance_m - distance_epsilon &&
        maximum > segment_distance_m + distance_epsilon) {
      return Result<PlannedSegmentSplit>::Fail(
          CommitFailureCategory::kNotImplemented,
          "road split crosses a manual line marking");
    }
  }
  for (const ManualAreaMarking* marking : graph.manual_areas.referring(source->id)) {
    const auto [minimum, maximum] = manual_area_distance_bounds(*marking);
    if (minimum < segment_distance_m - distance_epsilon &&
        maximum > segment_distance_m + distance_epsilon) {
      return Result<PlannedSegmentSplit>::Fail(
          CommitFailureCategory::kNotImplemented,
          "road split crosses a manual area marking");
    }
  }

  const Result<SegmentShape> first_shape =
      SegmentShapeFromPath(split.value.before);
  const Result<SegmentShape> second_shape =
      SegmentShapeFromPath(split.value.after);
  if (!first_shape.ok || !second_shape.ok) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInternalError,
        "road split shape derivation failed");
  }
  const RoadNodeId split_node = next_id++;
  const RoadSegmentId second_id = next_id++;
  RoadSegment first = *source;
  first.node_b = split_node;
  first.shape = first_shape.value;
  first.grade_breaks.clear();
  std::vector<GradeBreak> second_breaks{};
  const double split_along = segment_distance_m / source_length.value;
  for (const GradeBreak& at : source->grade_breaks) {
    if (at.along < split_along) {
      first.grade_breaks.push_back({at.along / split_along, at.elevation_m});
    } else if (at.along > split_along) {
      second_breaks.push_back(
          {(at.along - split_along) / (1.0 - split_along), at.elevation_m});
    }
  }
  if (remapped_transition.has_value() && transition_moves_to_second) {
    first.transition.reset();
  }
  plan.replace_segments.push_back(std::move(first));
  const DerivedSegment* derived_source = FindDerivedSegment(derived, source->id);
  if (derived_source == nullptr) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInternalError,
        "road split source is not derived");
  }
  const double split_elevation =
      EvaluateElevation(*derived_source, segment_distance_m);
  plan.add_nodes.push_back(
      RoadNode{split_node, split.value.point, split_elevation,
               source->structure == 0 &&
                   find_node(graph, source->node_a)->follows_ground &&
                   find_node(graph, source->node_b)->follows_ground});
  RoadSegment second{second_id, split_node, source->node_b, second_shape.value,
                     source->layout_template, source->transition,
                     source->corner_radius_m, std::move(second_breaks), source->structure, source->condition};
  if (remapped_transition.has_value()) {
    if (transition_moves_to_second) {
      second.layout_template = remapped_transition->from_template;
    } else {
      second.layout_template = remapped_transition->to_template;
      second.transition.reset();
    }
    plan.remove_transitions.push_back(remapped_transition->id);
    plan.add_transitions.push_back(*remapped_transition);
  }
  plan.add_segments.push_back(std::move(second));
  plan.splits.push_back({source->id, second_id, segment_distance_m,
                         source_length.value});

  if (!replace_in_corridor(graph, source->id, {source->id, second_id}, plan)) {
    return Result<PlannedSegmentSplit>::Fail(
        CommitFailureCategory::kInternalError,
        "road split corridor reference is missing");
  }

  const ApproachKey old_end_key{source->node_b, source->id,
                                EndpointRole::kEnd};
  if (const ApproachGeometryOverride* old_end =
          find_approach_override(graph, old_end_key)) {
    ApproachGeometryOverride mapped = *old_end;
    mapped.key =
        ApproachKey{source->node_b, second_id, EndpointRole::kEnd};
    plan.remove_approach_geometry_overrides.push_back(old_end_key);
    plan.add_approach_geometry_overrides.push_back(std::move(mapped));
  }
  for (const ManualLineMarking* row : graph.manual_lines.referring(source->id)) {
    const ManualLineMarking& marking = *row;
    if (manual_line_distance_bounds(marking).first + distance_epsilon <
            segment_distance_m) {
      continue;
    }
    ManualLineMarking mapped = marking;
    mapped.owner_segment_id = second_id;
    shift_manual_line_distance(mapped, -segment_distance_m);
    plan.remove_manual_lines.push_back(marking.id);
    plan.add_manual_lines.push_back(std::move(mapped));
  }
  for (const ManualAreaMarking* row : graph.manual_areas.referring(source->id)) {
    const ManualAreaMarking& marking = *row;
    if (manual_area_distance_bounds(marking).first + distance_epsilon <
            segment_distance_m) {
      continue;
    }
    ManualAreaMarking mapped = marking;
    mapped.owner_segment_id = second_id;
    mapped.frame_origin.x -= segment_distance_m;
    plan.remove_manual_areas.push_back(marking.id);
    plan.add_manual_areas.push_back(std::move(mapped));
  }
  for (const SideOverride* row : graph.side_overrides.referring(source->id)) {
    const double middle_m = internal::distance_value(row->middle, source_length.value);
    const double from_m = middle_m - row->length_m * 0.5;
    const double to_m = middle_m + row->length_m * 0.5;
    const double second_length_m = source_length.value - segment_distance_m;
    const auto keep = [&](RoadSegmentId segment_id, SideOverrideId id, double low_m, double high_m,
                          double origin_m, double length_m) {
      SideOverride part = *row;
      part.id = id;
      part.segment_id = segment_id;
      part.length_m = high_m - low_m;
      part.middle = internal::from_nearer_end((low_m + high_m) * 0.5 - origin_m, length_m);
      plan.add_side_overrides.push_back(part);
    };
    const bool before = from_m < segment_distance_m - distance_epsilon;
    const bool after = to_m > segment_distance_m + distance_epsilon;
    plan.remove_side_overrides.push_back(row->id);
    if (before)
      keep(source->id, row->id, from_m, std::min(to_m, segment_distance_m), 0.0, segment_distance_m);
    if (after)
      keep(second_id, before ? next_id++ : row->id, std::max(from_m, segment_distance_m), to_m,
           segment_distance_m, second_length_m);
  }
  for (const AutoMarkingOverride* row : graph.auto_marking_overrides.referring(source->id)) {
    const AutoMarkingOverride& override = *row;
    if (override.key.owner.kind != MarkingOwner::Kind::kRoadSegment ||
        override.key.owner.segment_id != source->id ||
        !override.key.track.has_value()) {
      continue;
    }
    AutoMarkingOverride mapped = override;
    mapped.key.owner.segment_id = second_id;
    mapped.key.track->segment_id = second_id;
    plan.add_auto_marking_overrides.push_back(std::move(mapped));
  }
  for (const JunctionMarkingOverride& override :
       named_with_planned(graph.junction_marking_overrides, source->id, plan.add_junction_marking_overrides)) {
    // The same override may name both split sources, so continue from its
    // planned mapping instead of rebuilding the other approach from the graph.
    const auto planned = std::find_if(
        plan.add_junction_marking_overrides.begin(),
        plan.add_junction_marking_overrides.end(),
        [&override](const JunctionMarkingOverride& candidate) {
          return candidate.id == override.id;
        });
    const JunctionMarkingOverride& current =
        planned == plan.add_junction_marking_overrides.end() ? override
                                                             : *planned;
    const bool source_end = current.source.approach == old_end_key;
    const bool target_end = current.target.has_value() &&
                            current.target->approach == old_end_key;
    if (!source_end && !target_end) continue;
    JunctionMarkingOverride mapped = current;
    const ApproachKey mapped_key{source->node_b, second_id,
                                 EndpointRole::kEnd};
    if (source_end) mapped.source.approach = mapped_key;
    if (target_end) mapped.target->approach = mapped_key;
    append_once(plan.remove_junction_marking_overrides, override.id);
    if (planned == plan.add_junction_marking_overrides.end()) {
      plan.add_junction_marking_overrides.push_back(std::move(mapped));
    } else {
      *planned = std::move(mapped);
    }
  }
  plan_split_endpoint_topology_remap(graph, source->id, second_id, plan);
  return Result<PlannedSegmentSplit>::Ok(
      {split_node, second_id, split.value.point, split_elevation});
}

} // namespace city::road::operations
