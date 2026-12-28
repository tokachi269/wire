#include "lookup.hpp"

#include "geometry/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace city::road::internal {

const RoadNode *find_node(const SavedRoadGraph &graph, RoadNodeId id) {
  return graph.nodes.find(id);
}

const RoadSegment *find_segment(const SavedRoadGraph &graph, RoadSegmentId id) {
  return graph.segments.find(id);
}

const RoadLayoutTemplate *find_template(const SavedRoadGraph &graph,
                                          RoadLayoutTemplateId id) {
  return graph.layout_templates.find(id);
}

const RoadLayoutTransition *find_transition(const SavedRoadGraph &graph,
                                         RoadLayoutTransitionId id) {
  return graph.transitions.find(id);
}

const NodeConnectionPolicyOverride *
find_policy_override(const SavedRoadGraph &graph, RoadNodeId node_id) {
  const auto found = graph.connection_policy_overrides.referring(node_id);
  return found.empty() ? nullptr : found.front();
}

const ApproachGeometryOverride *
find_approach_override(const SavedRoadGraph &graph, const ApproachKey &key) {
  return graph.approach_geometry_overrides.find(key);
}

const RoadLayoutTemplate *
find_endpoint_template(const SavedRoadGraph &graph, const RoadSegment &segment,
                       EndpointRole endpoint_role) {
  if (!segment.transition.has_value()) {
    return find_template(graph, segment.layout_template);
  }
  const RoadLayoutTransition *transition =
      find_transition(graph, *segment.transition);
  if (transition == nullptr) {
    return nullptr;
  }
  return find_template(graph, endpoint_role == EndpointRole::kStart
                                  ? transition->from_template
                                  : transition->to_template);
}

LaneEndpointLookup find_lane_endpoint(const SavedRoadGraph &graph,
                                      const LaneEndpointKey &key) {
  LaneEndpointLookup result{};
  result.segment = find_segment(graph, key.segment_id);
  if (result.segment == nullptr) {
    return result;
  }
  result.node_id = key.endpoint_role == EndpointRole::kStart
                       ? result.segment->node_a
                       : result.segment->node_b;
  result.section = find_endpoint_template(graph, *result.segment,
                                          key.endpoint_role);
  if (result.section == nullptr) {
    return result;
  }
  const auto lane = std::find_if(
      result.section->lane_bands.begin(), result.section->lane_bands.end(),
      [&key](const LaneBand &candidate) { return candidate.id == key.lane_id; });
  result.lane = lane == result.section->lane_bands.end() ? nullptr : &*lane;
  return result;
}

BoundaryEndpointLookup
find_boundary_endpoint(const SavedRoadGraph &graph,
                       const BoundaryEndpointKey &key) {
  BoundaryEndpointLookup result{};
  result.segment = find_segment(graph, key.segment_id);
  if (result.segment == nullptr) {
    return result;
  }
  result.node_id = key.endpoint_role == EndpointRole::kStart
                       ? result.segment->node_a
                       : result.segment->node_b;
  result.section = find_endpoint_template(graph, *result.segment,
                                          key.endpoint_role);
  if (result.section == nullptr) {
    return result;
  }
  const auto boundary = std::find_if(
      result.section->boundaries.begin(), result.section->boundaries.end(),
      [&key](const BoundaryProfile &candidate) {
        return candidate.boundary_id == key.boundary_id;
      });
  result.boundary =
      boundary == result.section->boundaries.end() ? nullptr : &*boundary;
  return result;
}

std::size_t node_degree(const SavedRoadGraph &graph, RoadNodeId id) {
  return graph.segments.count_referring(id);
}
} // namespace city::road::internal

namespace city::road {

using internal::distance_epsilon;
using internal::is_finite;

const DerivedSegment *FindDerivedSegment(const DerivedRoad &derived,
                                         RoadSegmentId segment_id) {
  const auto *part =
      derived.segments.of({PartOwner::Kind::kSegment, segment_id});
  return part == nullptr ? nullptr : part->begin();
}

const ResolvedConnection *FindResolvedConnection(const DerivedRoad &derived,
                                                 RoadNodeId node_id) {
  const auto *part =
      derived.connections.of({PartOwner::Kind::kConnection, node_id});
  return part == nullptr ? nullptr : part->begin();
}

const ResolvedApproach *FindResolvedApproach(const DerivedRoad &derived,
                                             const ApproachKey &key) {
  const ResolvedConnection *connection =
      FindResolvedConnection(derived, key.node_id);
  if (connection == nullptr)
    return nullptr;
  for (const ResolvedApproach &approach : connection->approaches) {
    if (approach.key == key)
      return &approach;
  }
  return nullptr;
}

const SectionEvaluation *FindSectionAt(const DerivedSegment &segment,
                                       double segment_distance_m) {
  const SectionEvaluation *match = nullptr;
  for (const SectionEvaluation &section : segment.sections) {
    if (std::abs(section.segment_distance_m - segment_distance_m) >
        internal::distance_epsilon)
      continue;
    if (match != nullptr)
      return nullptr;
    match = &section;
  }
  return match;
}

const Path *FindCanonicalAlignment(const DerivedRoad &derived,
                                   RoadSegmentId segment_id) {
  const DerivedSegment *segment = FindDerivedSegment(derived, segment_id);
  return segment == nullptr ? nullptr : &segment->alignment;
}

const RoadCorridor* FindRoadCorridor(const SavedRoadGraph& graph,
                                     RoadCorridorId corridor_id) {
  return graph.corridors.find(corridor_id);
}

const RoadCorridor* FindCorridorForSegment(const SavedRoadGraph& graph,
                                           RoadSegmentId segment_id) {
  const auto found = graph.corridors.referring(segment_id);
  return found.empty() ? nullptr : found.front();
}

Result<ResolvedSegmentDistance>
ResolveCorridorDistance(const SavedRoadGraph& graph, const DerivedRoad& derived,
                       CorridorDistanceRef distance) {
  if (!is_finite(distance.corridor_distance_m) ||
      distance.corridor_distance_m < 0.0) {
    return Result<ResolvedSegmentDistance>::Fail(
        CommitFailureCategory::kInvalidInput, "road corridor distance is invalid");
  }
  const RoadCorridor* corridor =
      FindRoadCorridor(graph, distance.corridor_id);
  if (corridor == nullptr || corridor->segments.empty()) {
    return Result<ResolvedSegmentDistance>::Fail(
        CommitFailureCategory::kInvalidInput, "road corridor does not exist");
  }
  double accumulated = 0.0;
  for (std::size_t index = 0; index < corridor->segments.size(); ++index) {
    const DirectedSegmentRef& ref = corridor->segments[index];
    const DerivedSegment* segment = FindDerivedSegment(derived, ref.segment_id);
    if (segment == nullptr || !is_finite(segment->length_m) ||
        segment->length_m <= 0.0) {
      return Result<ResolvedSegmentDistance>::Fail(
          CommitFailureCategory::kInternalError, "road corridor segment length is missing");
    }
    const double end = accumulated + segment->length_m;
    const bool last = index + 1 == corridor->segments.size();
    if (distance.corridor_distance_m < end ||
        (last && distance.corridor_distance_m <= end + distance_epsilon)) {
      const double corridor_local =
          std::clamp(distance.corridor_distance_m - accumulated, 0.0,
                     segment->length_m);
      return Result<ResolvedSegmentDistance>::Ok(ResolvedSegmentDistance{
          ref.segment_id,
          ref.reversed ? segment->length_m - corridor_local : corridor_local,
          ref.reversed});
    }
    accumulated = end;
  }
  return Result<ResolvedSegmentDistance>::Fail(
      CommitFailureCategory::kInvalidInput, "road corridor distance exceeds its length");
}

} // namespace city::road
