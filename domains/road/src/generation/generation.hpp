#pragma once

#include "city/road/road.hpp"

#include "emit.hpp"

#include <memory>
#include <optional>
#include <unordered_map>

namespace city::road::generation {

// Which segment endpoints meet at a node. Derived once per generation and read by
// connection resolution; it is not part of the derived output.
struct NodeEndpoint {
  RoadSegmentId segment_id = 0;
  EndpointRole role = EndpointRole::kStart;
};
struct NodeIncidence {
  RoadNodeId node_id = 0;
  std::vector<NodeEndpoint> endpoints{};
};

[[nodiscard]] std::vector<NodeIncidence> derive_node_incidence(const SavedRoadGraph &graph);

using SegmentIndex = std::unordered_map<RoadSegmentId, const DerivedSegment *>;

[[nodiscard]] Result<DerivedSegment>
derive_segment_shape(const SavedRoadGraph &graph, const RoadSegment &segment);

// Nothing where the node ends a road or stands alone.
[[nodiscard]] Result<std::optional<ResolvedConnection>>
resolve_connection(const SavedRoadGraph &graph, const NodeIncidence &incidence,
                   const SegmentIndex &segments);

// Shares out segments too short for the setbacks at both ends.
[[nodiscard]] Result<bool>
fit_short_segment_gates(const SavedRoadGraph &graph,
                        const SegmentIndex &segments,
                        std::vector<ResolvedConnection> &connections);

[[nodiscard]] Result<bool>
resolve_approach_marks(const SavedRoadGraph &graph,
                       const SegmentIndex &segments,
                       std::vector<ResolvedConnection> &connections);

// How far the crosswalk painted at an approach reaches either side of its
// centre.
inline constexpr double crosswalk_half_length_m = 1.4;

[[nodiscard]] Result<bool>
validate_transition_strip_actions(const SavedRoadGraph &graph);

// The distances every consumer shares and the section at each of them.
[[nodiscard]] Result<DerivedSegment>
derive_segment_sections(const SavedRoadGraph &graph,
                        const DerivedSegment &shape,
                        const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] bool carries_section_anchor(const SavedRoadGraph &graph,
                                          const RoadCorridor &corridor);

// Shifts the sections of a whole corridor; every segment in it must be fresh.
[[nodiscard]] Result<bool> carry_section_anchor(
    const SavedRoadGraph &graph, const RoadCorridor &corridor,
    const std::unordered_map<RoadSegmentId, DerivedSegment *> &segments);

[[nodiscard]] Result<std::vector<DerivedSegmentLanePath>>
derive_segment_lane_paths(const SavedRoadGraph &graph,
                          const DerivedSegment &segment);

[[nodiscard]] Result<bool>
resolve_connection_geometry(ResolvedConnection &connection,
                            const SegmentIndex &segments);

// A point part way through a node, at the height of the surface there.
[[nodiscard]] Vec3d point_across(const ResolvedConnection &connection,
                                 Vec3d start, Vec3d end, Vec2d point, double t);

struct TopologyPaths {
  std::vector<DerivedLanePath> lane_paths{};
  std::vector<DerivedBoundaryPath> boundary_paths{};
  std::vector<DerivedSeparationArea> separation_areas{};
};

[[nodiscard]] Result<bool> validate_topology_connections(
    const SavedRoadGraph &graph,
    const std::vector<ResolvedConnection> &connections);

[[nodiscard]] Result<TopologyPaths>
derive_topology_paths(const SavedRoadGraph &graph,
                      const ResolvedConnection &connection,
                      const SegmentIndex &segments);

[[nodiscard]] Result<bool>
validate_marking_mapping(const SavedRoadGraph &graph,
                         const std::vector<ResolvedConnection> &connections);

[[nodiscard]] Result<std::vector<DerivedMarking>>
derive_segment_markings(const SavedRoadGraph &graph,
                        const DerivedSegment &segment,
                        const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] Result<std::vector<DerivedMarking>> derive_connection_markings(
    const SavedRoadGraph &graph, const ResolvedConnection &connection,
    const SegmentIndex &segments,
    const std::vector<DerivedBoundaryPath> &boundary_paths);

[[nodiscard]] Result<segment_output>
emit_segment_geometry(const DerivedSegment &segment);

[[nodiscard]] Result<std::vector<Mesh>>
emit_connection_geometry(const ResolvedConnection &connection);

struct SegmentOutline {
  RoadFootprint footprint{};
  std::vector<RoadEdge> edges{};
};
struct ConnectionOutline {
  RoadFootprint footprint{};
  std::vector<RoadCornerEdge> edges{};
};

[[nodiscard]] Result<SegmentOutline>
derive_segment_outline(const DerivedSegment &segment,
                         const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] ConnectionOutline
derive_connection_outline(const ResolvedConnection &connection,
                            const std::vector<Mesh> &meshes);

// What one segment produced, with the inputs that decided it.
struct SegmentPart {
  DerivedSegment shape{};
  std::vector<ResolvedApproach> approaches{};

  DerivedSegment segment{};
  std::vector<DerivedSegmentLanePath> lane_paths{};
  std::vector<DerivedMarking> markings{};
  segment_output surface{};
  SegmentOutline outline{};
  std::vector<Mesh> marking_meshes{};
};

struct ConnectionPart {
  // Before and after the neighbours had their say.
  ResolvedConnection alone{};
  ResolvedConnection decided{};

  ResolvedConnection connection{};
  TopologyPaths paths{};
  std::vector<DerivedMarking> markings{};
  std::vector<Mesh> meshes{};
  ConnectionOutline outline{};
  std::vector<Mesh> marking_meshes{};
};

struct RoadParts {
  std::unordered_map<RoadSegmentId, std::shared_ptr<const SegmentPart>>
      segments{};
  std::unordered_map<RoadNodeId, std::shared_ptr<const ConnectionPart>>
      connections{};
};

struct PreviousRoad {
  const SavedRoadGraph &graph;
  const RoadParts &parts;
};

struct GeneratedRoad {
  DerivedRoad derived{};
  std::shared_ptr<const RoadParts> parts{};
};

// Generates every derived value from the authoritative graph. Pure: it does
// not touch RoadState and publishes nothing on failure.
[[nodiscard]] Result<DerivedRoad> generate_road(const SavedRoadGraph &graph);

// The same result, sharing the parts whose inputs did not change.
[[nodiscard]] Result<GeneratedRoad> generate_road(const SavedRoadGraph &graph,
                                                  const PreviousRoad *previous);

} // namespace city::road::generation
