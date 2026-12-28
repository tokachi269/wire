#pragma once

#include "city/road/derived_types/derived_road.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace city::road {

// One length of something authored to stand in for a swept profile. x runs along
// the road; y and z are those of the boundary contour it replaces.
struct RunShape {
  double length_m = 0.0;
  std::vector<ProfilePoint> contour{};
  // What lies this near a corner of the contour goes with the corner, so only
  // the straight between two corners takes up another height or width.
  double rounding_m = 0.0;
  std::vector<Vec3d> vertices{};
  std::vector<Vec3d> normals{};
  std::vector<Vec2d> uv0{};
  std::vector<std::uint32_t> indices{};
};

[[nodiscard]] bool IsRunShape(const RunShape& shape);

// Appends the shape, bent and repeated along the run. The ends of its contour
// lie on the outer lines of the run. False, with the mesh as it was, where the
// profile has another number of corners.
[[nodiscard]] bool LayAlong(const ProfileRun& run, const RunShape& shape, Mesh& mesh);

} // namespace city::road
