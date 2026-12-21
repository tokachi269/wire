#pragma once

#include "city/wire/coord_utils.hpp"
#include "city/wire/workflow_types.hpp"

namespace city::wire {

// Tangents point in the direction of travel. Bow is the displacement inside the free section.
std::vector<Vec3d> connection_bend(const Vec3d& start, const Vec3d& start_tangent,
                                   const Vec3d& end, const Vec3d& end_tangent,
                                   const CableTemplate& cable, const Vec3d& bow, double peak = 0.5);

void clear_pole_shaft(std::vector<Vec3d>& samples, const PoleFrame& frame, double clearance);

} // namespace city::wire
