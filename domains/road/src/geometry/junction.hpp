#pragma once

#include "city/road/road.hpp"

namespace city::road::internal {

// Corner and junction surfaces follow from resolved gates alone. These take the
// gates and the control distances already decided by connection resolution.
[[nodiscard]] Result<ConnectionGeometry>
generate_connection_geometry(RoadNodeId node_id, const ConnectionGate &first,
                             const ConnectionGate &second,
                             const SectionEvaluation &first_section,
                             const SectionEvaluation &second_section,
                             double corner_control_m, bool folds);

[[nodiscard]] Result<JunctionGeometry>
generate_junction_geometry(RoadNodeId node_id,
                           const std::vector<ApproachKey> &ordered_approaches,
                           const std::vector<ConnectionGate> &gates,
                           const std::vector<const SectionEvaluation *> &sections,
                           const std::vector<ResolvedJunctionCorner> &corners);

// At a lateral of the section, which looks along the segment and not away from
// the node.
[[nodiscard]] Vec3d gate_point_at(const ConnectionGate &gate, double section_lateral_m,
                                  double height_m);

} // namespace city::road::internal
