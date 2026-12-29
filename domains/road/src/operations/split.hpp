#pragma once

#include "operation_plan.hpp"

#include <vector>

namespace city::road::operations {

struct PlannedSegmentSplit {
  RoadNodeId split_node_id = 0;
  RoadSegmentId second_segment_id = 0;
  Vec2d point{};
  double elevation_m = 0.0;
};

[[nodiscard]] Result<PlannedSegmentSplit>
plan_segment_split(const SavedRoadGraph& graph, const DerivedRoad& derived,
                   RoadSegmentId source_id, double segment_distance_m,
                   OperationPlan& plan, std::uint64_t& next_id);

// `pieces` run along the segment they stand in for.
[[nodiscard]] bool replace_in_corridor(const SavedRoadGraph& graph, RoadSegmentId segment_id,
                                       const std::vector<RoadSegmentId>& pieces,
                                       OperationPlan& plan);

} // namespace city::road::operations
