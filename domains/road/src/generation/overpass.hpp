#pragma once

#include "generation.hpp"

namespace city::road::generation {

// Brings the columns below raised roads and the room left under them up to
// date. Only what lies over or under a part that was made again is read.
[[nodiscard]] Result<bool> update_overpasses(const SavedRoadGraph &graph,
                                             const RoadParts &before,
                                             RoadParts &parts,
                                             DerivedRoad &derived);

// The segments that may meet the path in plan.
[[nodiscard]] std::vector<RoadSegmentId>
segments_beside(const SavedRoadGraph &graph, const RoadParts &parts, const Path &path);

} // namespace city::road::generation
