#pragma once

#include "city/road/road.hpp"

#include <cstdint>
#include <vector>

namespace city::road::operations {

struct OperationPlan {
  std::uint64_t next_id_after = 0;

  std::vector<RoadNode> add_nodes{};
  std::vector<RoadNode> replace_nodes{};
  std::vector<RoadNodeId> remove_nodes{};

  std::vector<RoadSegment> add_segments{};
  std::vector<RoadSegment> replace_segments{};
  std::vector<RoadSegmentId> remove_segments{};
  std::vector<RoadCorridor> add_corridors{};
  std::vector<RoadCorridor> replace_corridors{};
  std::vector<RoadCorridorId> remove_corridors{};

  std::vector<RoadLayoutTemplate> add_layout_templates{};
  std::vector<RoadLayoutTemplate> replace_layout_templates{};

  std::vector<RoadStructure> add_structures{};

  std::vector<RoadLayoutTransition> add_transitions{};
  std::vector<RoadLayoutTransitionId> remove_transitions{};

  std::vector<LaneConnection> add_lane_connections{};
  std::vector<LaneConnectionId> remove_lane_connections{};
  std::vector<BoundaryContinuation> add_boundary_continuations{};
  std::vector<BoundaryContinuationId> remove_boundary_continuations{};

  std::vector<NodeConnectionPolicyOverride> add_connection_policy_overrides{};
  std::vector<NodeConnectionPolicyOverrideId> remove_connection_policy_overrides{};

  std::vector<ApproachGeometryOverride> add_approach_geometry_overrides{};
  std::vector<ApproachKey> remove_approach_geometry_overrides{};

  std::vector<AutoMarkingOverride> add_auto_marking_overrides{};
  std::vector<AutoMarkingKey> remove_auto_marking_overrides{};

  std::vector<JunctionMarkingOverride> add_junction_marking_overrides{};
  std::vector<JunctionMarkingOverrideId> remove_junction_marking_overrides{};

  std::vector<ManualLineMarking> add_manual_lines{};
  std::vector<ManualMarkingId> remove_manual_lines{};
  std::vector<ManualAreaMarking> add_manual_areas{};
  std::vector<ManualMarkingId> remove_manual_areas{};

  std::vector<SideOverride> add_side_overrides{};
  std::vector<SideOverrideId> remove_side_overrides{};

  std::vector<RoadArea> add_areas{};
  std::vector<RoadArea> replace_areas{};
  std::vector<RoadAreaId> remove_areas{};

  std::vector<SegmentSplit> splits{};

  // Read from the ground once everything above is in place.
  std::vector<RoadNodeId> fit_nodes{};
  std::vector<RoadSegmentId> fit_segments{};
};

[[nodiscard]] Result<bool> Apply(const OperationPlan& plan,
                                 SavedRoadGraph& authoritative,
                                 std::uint64_t& next_id);

} // namespace city::road::operations
