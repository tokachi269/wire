#pragma once

#include "city/terrain/height_field.hpp"

#include <array>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace city::terrain {

// Convex, seen from above, counterclockwise.
using Outline = std::vector<std::pair<double, double>>;

// Something laid on the ground that hides it.
struct Footprint {
  std::vector<Outline> pieces{};
  // The edges the ground has to meet, with the outside to the right.
  std::vector<std::vector<Point>> rims{};
  // Every rim is met by a wall.
  bool walled = false;
  // Triangles the ground stays below without being hidden, counterclockwise.
  std::vector<std::array<Point, 3>> ceilings{};

  bool operator==(const Footprint&) const = default;
};

// One straight stretch of a rim. `held` stretches keep the ground as it is and
// take the difference with a wall.
struct Edge {
  Point a{};
  Point b{};
  // One metre outward, shared by neighbouring stretches.
  std::pair<double, double> out_a{};
  std::pair<double, double> out_b{};
  bool held = false;

  bool operator==(const Edge&) const = default;
};

struct GradedFootprint {
  std::shared_ptr<const Footprint> footprint{};
  std::vector<std::vector<Edge>> rims{};
};

struct Bounds {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
};

// Everything outside stays as it is.
[[nodiscard]] Bounds reach_of(const Footprint& footprint);
[[nodiscard]] Bounds bounds_of(TileKey key);
[[nodiscard]] bool overlap(const Bounds& a, const Bounds& b);

// Decides where the ground is graded and where a wall holds it.
[[nodiscard]] GradedFootprint
grade_footprint(const HeightField& field,
                std::shared_ptr<const Footprint> footprint);

// The top of the wall that holds higher ground back at a point of the rim, or
// nothing where the ground comes down to it.
[[nodiscard]] std::optional<double> wall_top_at(const HeightField& field,
                                                const GradedFootprint& graded,
                                                const Point& on_rim);

struct TileSurface {
  SurfaceMesh ground{};
  SurfaceMesh walls{};
  // Pairs of points along the grid, where the ground is not hidden.
  std::vector<Point> grid{};
};

[[nodiscard]] TileSurface
derive_tile_surface(const HeightField& field, TileKey key,
                    const std::vector<std::shared_ptr<const GradedFootprint>>&
                        footprints);

} // namespace city::terrain
