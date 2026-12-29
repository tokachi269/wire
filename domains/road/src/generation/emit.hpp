#pragma once

#include "city/road/derived_types/derived_road.hpp"

#include <utility>
#include <vector>

namespace city::road::generation {

struct segment_sample {
  Vec3d center{};
  Vec3d lateral{};
  Vec3d normal{0.0, 0.0, 1.0};
  double segment_distance_m = 0.0;
  std::vector<SectionBoundarySample> boundaries{};
  std::vector<RenderStyleRef> surface_styles{};
};

struct segment_input {
  RoadSegmentId segment_id = 0;
  std::vector<segment_sample> samples{};
  // Between which distances an edge may slope down or up again.
  std::vector<std::pair<double, double>> ramps{};
};

struct segment_output {
  std::vector<Mesh> surface_meshes{};
};

struct junction_output {
  std::vector<Mesh> surface_meshes{};
};

// Fills in the normals and the material group.
void finalize_mesh(Mesh &mesh, MeshUvMapping mapping);

[[nodiscard]] Result<segment_output> emit_segment(const segment_input &input);
[[nodiscard]] Result<std::vector<Mesh>>
emit_connection(const ConnectionGeometry &input);
[[nodiscard]] Result<junction_output>
emit_junction(const JunctionGeometry &input);
[[nodiscard]] Result<std::vector<Mesh>>
emit_markings(const std::vector<DerivedMarking> &markings);

} // namespace city::road::generation
