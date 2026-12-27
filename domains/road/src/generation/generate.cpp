#include "generation.hpp"

#include <algorithm>
#include <cmath>

#include "../geometry/geometry.hpp"

namespace city::road::generation {

// The only entry point that turns the authoritative graph into derived state.
// Nothing is published until every step succeeded.
Result<DerivedRoad> generate_road(const SavedRoadGraph &graph) {
  const std::vector<NodeIncidence> incidence = derive_node_incidence(graph);

  Result<std::vector<DerivedSegment>> segments = derive_segment_shapes(graph);
  if (!segments.ok) {
    return Result<DerivedRoad>::Fail(segments.failure_category, segments.error);
  }

  DerivedRoad derived{};
  Result<std::vector<ResolvedConnection>> connections = resolve_connections(graph, incidence, segments.value);
  if (!connections.ok) {
    return Result<DerivedRoad>::Fail(connections.failure_category, connections.error);
  }

  const Result<bool> marks =
      resolve_approach_marks(graph, segments.value, connections.value);
  if (!marks.ok) {
    return Result<DerivedRoad>::Fail(marks.failure_category, marks.error);
  }

  const Result<bool> sections =
      derive_segment_sections(graph, segments.value, connections.value);
  if (!sections.ok) {
    return Result<DerivedRoad>::Fail(sections.failure_category, sections.error);
  }

  Result<std::vector<DerivedSegmentLanePath>> segment_lane_paths =
      derive_segment_lane_paths(graph, segments.value);
  if (!segment_lane_paths.ok) {
    return Result<DerivedRoad>::Fail(segment_lane_paths.failure_category,
                                     segment_lane_paths.error);
  }
  derived.segment_lane_paths = std::move(segment_lane_paths.value);

  const Result<bool> geometry =
      resolve_connection_geometry(connections.value, segments.value);
  if (!geometry.ok) {
    return Result<DerivedRoad>::Fail(geometry.failure_category, geometry.error);
  }

  const Result<bool> topology_paths = derive_topology_paths(
      graph, connections.value, segments.value, derived.lane_paths,
      derived.boundary_paths, derived.separation_areas);
  if (!topology_paths.ok) {
    return Result<DerivedRoad>::Fail(topology_paths.failure_category,
                                     topology_paths.error);
  }

  Result<std::vector<DerivedMarking>> markings =
      derive_markings(graph, segments.value, connections.value,
                      derived.boundary_paths);
  if (!markings.ok) {
    return Result<DerivedRoad>::Fail(markings.failure_category, markings.error);
  }

  derived.segments = std::move(segments.value);
  derived.connections = std::move(connections.value);
  derived.markings = std::move(markings.value);

  const Result<bool> emitted = emit_geometry(derived);
  if (!emitted.ok) {
    return Result<DerivedRoad>::Fail(emitted.failure_category, emitted.error);
  }
  return Result<DerivedRoad>::Ok(std::move(derived));
}

} // namespace city::road::generation
