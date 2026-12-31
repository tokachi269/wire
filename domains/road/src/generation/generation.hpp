#pragma once

#include "city/road/road.hpp"

#include "emit.hpp"

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>

namespace city::road::generation {

// Which segment endpoints meet at a node.
struct NodeEndpoint {
  RoadSegmentId segment_id = 0;
  EndpointRole role = EndpointRole::kStart;
};
struct NodeIncidence {
  RoadNodeId node_id = 0;
  std::vector<NodeEndpoint> endpoints{};
};

[[nodiscard]] NodeIncidence derive_node_incidence(const SavedRoadGraph &graph,
                                                  RoadNodeId node_id);

// A segment as this generation has it, else as the last one left it.
class SegmentIndex {
public:
  SegmentIndex() = default;
  SegmentIndex(const DerivedRoad *previous,
               const std::unordered_map<RoadSegmentId, DerivedSegment> *made)
      : previous_(previous), made_(made) {}
  void put(RoadSegmentId id, const DerivedSegment *segment) { own_[id] = segment; }
  [[nodiscard]] const DerivedSegment *find(RoadSegmentId id) const {
    if (const auto found = own_.find(id); found != own_.end())
      return found->second;
    if (made_ != nullptr) {
      if (const auto found = made_->find(id); found != made_->end())
        return &found->second;
    }
    return previous_ == nullptr ? nullptr : FindDerivedSegment(*previous_, id);
  }

private:
  const DerivedRoad *previous_ = nullptr;
  const std::unordered_map<RoadSegmentId, DerivedSegment> *made_ = nullptr;
  std::unordered_map<RoadSegmentId, const DerivedSegment *> own_{};
};

[[nodiscard]] Result<DerivedSegment>
derive_segment_shape(const SavedRoadGraph &graph, const RoadSegment &segment);

// Where an opening comes to lie on its road, and whether there is an edge to lower.
[[nodiscard]] Result<DerivedSideOverride>
resolve_side_override(const SavedRoadGraph &graph, const DerivedSegment &derived,
                      const SideOverride &item);

// Nothing where the node ends a road or stands alone.
[[nodiscard]] Result<std::optional<ResolvedConnection>>
resolve_connection(const SavedRoadGraph &graph, const NodeIncidence &incidence,
                   const SegmentIndex &segments);

// Shares out those of `between` too short for the setbacks at both ends.
[[nodiscard]] Result<bool>
fit_short_segment_gates(const SavedRoadGraph &graph,
                        const std::set<RoadSegmentId> &between,
                        const SegmentIndex &segments,
                        std::vector<ResolvedConnection> &connections);

// Finds the junctions that one road passes without giving way.
[[nodiscard]] Result<bool>
resolve_through_roads(const SavedRoadGraph &graph, const SegmentIndex &segments,
                      std::vector<ResolvedConnection> &connections);

// From mouth to mouth, leaving both along their roads.
[[nodiscard]] std::vector<Vec3d>
across_node(const ConnectionGate &from, double from_lateral_m,
            double from_height_m, const ConnectionGate &to,
            double to_lateral_m, double to_height_m);

// Carries the islands across, and cuts the surface so that it keeps the shape
// of the road under every line that goes on.
[[nodiscard]] Result<bool>
run_through(ThroughRoad &through, const std::vector<ConnectionGate> &gates,
            const SegmentIndex &segments,
            std::vector<ResolvedSurfaceRegion> &regions);

[[nodiscard]] Result<bool>
resolve_approach_marks(const SavedRoadGraph &graph,
                       const SegmentIndex &segments,
                       std::vector<ResolvedConnection> &connections);

// Along and beside the segment, in the order the outline is drawn.
[[nodiscard]] std::array<Vec2d, 4> area_corners(const ManualAreaMarking &area);

[[nodiscard]] Result<bool>
validate_transition_strip_actions(const SavedRoadGraph &graph,
                                  const RoadSegment &segment);

// The distances every consumer shares and the section at each of them.
[[nodiscard]] Result<DerivedSegment>
derive_segment_sections(const SavedRoadGraph &graph,
                        const DerivedSegment &shape,
                        const std::vector<ResolvedApproach> &approaches);

// The raised strips of the section and where the approaches let them stand.
[[nodiscard]] Result<bool>
place_islands(const SavedRoadGraph &graph, const RoadSegment &segment,
              const std::vector<ResolvedApproach> &approaches,
              DerivedSegment &derived);

// The section where the island is not: level road from foot to foot.
void level_island(const DerivedIsland &island, SectionEvaluation &section);

[[nodiscard]] bool stands_at(const DerivedIsland &island, double distance_m);

// The rounded ends of one island.
[[nodiscard]] Result<std::vector<ResolvedSurfaceStrip>>
island_ends(const DerivedSegment &segment, const DerivedIsland &island);

// One rounded end. The place is asked for by how far beyond the straight
// sides it lies, and across and up in the section.
[[nodiscard]] Result<std::vector<ResolvedSurfaceStrip>>
round_end(const SectionEvaluation &section, const DerivedIsland &island,
          bool at_end,
          const std::function<Result<Vec3d>(double, double, double)> &place);

struct NoseRoads {
  const DerivedSegment *main = nullptr;
  EndpointRole main_role = EndpointRole::kStart;
  SectionEvaluation main_section{};
  const DerivedSegment *ramp = nullptr;
  EndpointRole ramp_role = EndpointRole::kStart;
  SectionEvaluation ramp_section{};
  double node_elevation_m = 0.0;
  double leaving_grade = 0.0;
};
// Read from the plan alone, so it can be decided before the heights are.
[[nodiscard]] Result<NoseLayout> lay_out_nose(const NoseRoads &roads);

[[nodiscard]] Result<NoseGeometry> build_nose(const NoseLayout &nose,
                                              const DerivedSegment &main,
                                              const DerivedSegment &ramp,
                                              const JunctionPaint &paint);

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
resolve_connection_geometry(const SavedRoadGraph &graph,
                            ResolvedConnection &connection,
                            const SegmentIndex &segments);

// A point part way through a node, at the height of the surface there.
[[nodiscard]] Vec3d point_across(const ResolvedConnection &connection,
                                 Vec3d start, Vec3d end, Vec2d point, double t);

struct TopologyPaths {
  std::vector<DerivedLanePath> lane_paths{};
  std::vector<DerivedBoundaryPath> boundary_paths{};
  std::vector<DerivedSeparationArea> separation_areas{};
};

// The continuations of the segments that meet there, in the order of their ids.
[[nodiscard]] std::vector<const BoundaryContinuation *>
continuations_at(const SavedRoadGraph &graph,
                 const ResolvedConnection &connection);

[[nodiscard]] Result<TopologyPaths>
derive_topology_paths(const SavedRoadGraph &graph,
                      const ResolvedConnection &connection,
                      const SegmentIndex &segments);

[[nodiscard]] Result<bool>
validate_marking_mapping(const SavedRoadGraph &graph,
                         const RoadSegment &segment);

[[nodiscard]] Result<std::vector<DerivedMarking>>
derive_segment_markings(const SavedRoadGraph &graph,
                        const DerivedSegment &segment,
                        const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] Result<std::vector<WearMesh>>
derive_segment_wear(const SavedRoadGraph &graph, const DerivedSegment &segment);

// Where the middles of the lanes are, or the one place everyone drives on a road
// too narrow to keep to a side.
[[nodiscard]] Result<std::vector<double>>
driven_middles(const RoadLayoutTemplate &layout, const SectionEvaluation &section);

// Of the asphalt among the meshes, none beside it.
[[nodiscard]] std::optional<double> surface_height_at(const std::vector<Mesh> &meshes, Vec2d at);

// `meshes` are those of the connection's own surface.
[[nodiscard]] Result<std::vector<WearMesh>>
derive_connection_wear(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                       const SegmentIndex &segments, const std::vector<Mesh> &meshes);

[[nodiscard]] Result<std::vector<DerivedMarking>> derive_connection_markings(
    const SavedRoadGraph &graph, const ResolvedConnection &connection,
    const SegmentIndex &segments,
    const std::vector<DerivedBoundaryPath> &boundary_paths);

// The cross or the T where narrow roads meet. `meshes` as above.
[[nodiscard]] Result<bool>
derive_crossing_mark(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                     const SegmentIndex &segments, const std::vector<Mesh> &meshes,
                     std::vector<DerivedMarking> &markings);

[[nodiscard]] Result<segment_output>
emit_segment_geometry(const DerivedSegment &segment);

[[nodiscard]] Result<std::vector<Mesh>>
emit_connection_geometry(const ResolvedConnection &connection);

// As the road lies, whatever carries it.
struct SegmentOutline {
  RoadFootprint footprint{};
  std::vector<RoadEdge> edges{};
};
struct ConnectionOutline {
  RoadFootprint footprint{};
  std::vector<RoadCornerEdge> edges{};
};

[[nodiscard]] Result<SegmentOutline>
derive_segment_outline(const SavedRoadGraph &graph,
                       const DerivedSegment &segment,
                       const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] ConnectionOutline
derive_connection_outline(const SavedRoadGraph &graph,
                          const ResolvedConnection &connection,
                          const std::vector<Mesh> &meshes);

// Where the meshes lie and where the ground beside them begins, but for the
// gates, where a road goes on.
[[nodiscard]] RoadFootprint
derive_footprint(const std::vector<Mesh> &meshes,
                 const std::vector<ConnectionGate> &gates);

// Between the underside of a road and the ground cleared below it.
inline constexpr double kGroundBelowM = 0.05;

struct StructureOutput {
  std::vector<Mesh> meshes{};
  std::vector<std::array<Vec3d, 3>> ceilings{};
};

[[nodiscard]] Result<StructureOutput>
derive_segment_structure(const RoadStructure &structure,
                         const DerivedSegment &segment,
                         const std::vector<ResolvedApproach> &approaches);

[[nodiscard]] StructureOutput
derive_connection_structure(const RoadStructure &structure,
                            const ResolvedConnection &connection,
                            const RoadFootprint &footprint);

// What one segment produced, with the inputs that decided it.
struct SegmentPart {
  DerivedSegment shape{};
  std::vector<ResolvedApproach> approaches{};

  DerivedSegment segment{};
  std::vector<DerivedSegmentLanePath> lane_paths{};
  std::vector<DerivedMarking> markings{};
  segment_output surface{};
  SegmentOutline outline{};
  StructureOutput structure{};
  // What the ground is asked for in place of the outline.
  std::optional<RoadFootprint> ground{};
  std::vector<Mesh> marking_meshes{};
  std::vector<WearMesh> wear{};
};

struct ConnectionPart {
  // Before and after the neighbours had their say.
  ResolvedConnection alone{};
  ResolvedConnection decided{};

  ResolvedConnection connection{};
  TopologyPaths paths{};
  std::vector<DerivedMarking> markings{};
  std::vector<Mesh> meshes{};
  std::vector<WearMesh> wear{};
  ConnectionOutline outline{};
  StructureOutput structure{};
  std::optional<RoadFootprint> ground{};
  std::vector<Mesh> marking_meshes{};
};

struct AreaPart {
  DerivedArea area{};
  std::vector<DerivedMarking> markings{};
  std::vector<Mesh> meshes{};
  std::vector<Mesh> marking_meshes{};
  RoadFootprint footprint{};
};

[[nodiscard]] Result<AreaPart> derive_area(const SavedRoadGraph &graph,
                                           const RoadArea &area,
                                           const SegmentIndex &segments);

template <typename Part> struct PartRow {
  std::uint64_t id = 0;
  std::shared_ptr<const Part> part{};

  bool operator==(const PartRow &) const = default;
};
// A part, by one of the 64 m squares it lies in.
struct LaidIn {
  std::pair<int, int> cell{};
  PartOwner owner{};

  auto operator<=>(const LaidIn &) const = default;
};
struct AsKey {
  [[nodiscard]] const LaidIn &operator()(const LaidIn &row) const { return row; }
};
struct RoadParts {
  KeyedRows<PartRow<SegmentPart>, ById> segments{};
  KeyedRows<PartRow<ConnectionPart>, ById> connections{};
  KeyedRows<LaidIn, AsKey> laid_in{};
};

struct PreviousRoad {
  const SavedRoadGraph &graph;
  const RoadParts &parts;
  const DerivedRoad &derived;
};

struct GeneratedRoad {
  DerivedRoad derived{};
  std::shared_ptr<const RoadParts> parts{};
  // Whose parts were made, and every segment and node the edit reached.
  std::vector<PartOwner> made{};
  std::set<RoadSegmentId> segments{};
  std::set<RoadNodeId> nodes{};
};

// Generates every derived value from the authoritative graph. Pure: it does
// not touch RoadState and publishes nothing on failure.
[[nodiscard]] Result<DerivedRoad> generate_road(const SavedRoadGraph &graph);

// The same result, sharing the parts whose inputs did not change.
[[nodiscard]] Result<GeneratedRoad> generate_road(const SavedRoadGraph &graph,
                                                  const PreviousRoad *previous);

} // namespace city::road::generation
