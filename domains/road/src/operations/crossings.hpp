#pragma once

#include "operation_plan.hpp"

#include <vector>

namespace city::road::operations {

struct CrossingPlan {
  OperationPlan plan{};
  // False while a road crossed more than once still has to be parted again.
  bool complete = true;
};

// Joins a road already in the graph to those of `beside` it crosses on the
// level. `ends` are its nodes that still look for the height of the ground.
[[nodiscard]] Result<CrossingPlan>
plan_crossings(const SavedRoadGraph& graph, const DerivedRoad& derived, RoadSegmentId drawn,
               const std::vector<RoadSegmentId>& beside, const std::vector<RoadNodeId>& ends,
               std::uint64_t next_id);

} // namespace city::road::operations
