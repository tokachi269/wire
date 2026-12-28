#pragma once

#include "city/road/road.hpp"

#include <vector>

namespace city::road::operations {

// Puts the named nodes that follow the ground on it, no steeper than the class
// of their roads allows, then finds where each named segment changes grade.
// Every other node holds still.
[[nodiscard]] Result<bool> fit_to_ground(
    SavedRoadGraph& graph, const Ground& ground,
    const std::vector<RoadNodeId>& nodes,
    const std::vector<RoadSegmentId>& segments);

} // namespace city::road::operations
