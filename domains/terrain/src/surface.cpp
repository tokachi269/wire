#include "city/terrain/height_field.hpp"

#include <algorithm>
#include <cmath>

namespace city::terrain {
namespace {

constexpr double kThinnestPieceM2 = 1e-6;

using Polygon = std::vector<Point>;
using Corner = std::pair<double, double>;

double side_of(const Corner& a, const Corner& b, const Point& point) {
  return (b.first - a.first) * (point.y - a.second) -
         (b.second - a.second) * (point.x - a.first);
}

Polygon clip(const Polygon& polygon, const Corner& a, const Corner& b,
             double keep) {
  Polygon kept{};
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const Point& from = polygon[index];
    const Point& to = polygon[(index + 1) % polygon.size()];
    const double from_side = keep * side_of(a, b, from);
    const double to_side = keep * side_of(a, b, to);
    if (from_side >= 0.0) kept.push_back(from);
    if ((from_side > 0.0 && to_side < 0.0) ||
        (from_side < 0.0 && to_side > 0.0)) {
      const double t = from_side / (from_side - to_side);
      kept.push_back({from.x + (to.x - from.x) * t,
                      from.y + (to.y - from.y) * t,
                      from.z + (to.z - from.z) * t});
    }
  }
  return kept;
}

double area(const Polygon& polygon) {
  double twice = 0.0;
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const Point& a = polygon[index];
    const Point& b = polygon[(index + 1) % polygon.size()];
    twice += a.x * b.y - b.x * a.y;
  }
  return 0.5 * twice;
}

struct Bounds {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
};

Bounds bounds_of(const Opening& opening) {
  const Corner& first = opening.outline.front();
  Bounds bounds{first.first, first.second, first.first, first.second};
  for (const auto& [x, y] : opening.outline) {
    bounds = {std::min(bounds.min_x, x), std::min(bounds.min_y, y),
              std::max(bounds.max_x, x), std::max(bounds.max_y, y)};
  }
  return bounds;
}

// What stays of a convex piece outside a convex opening: one convex piece per
// side of the opening it sticks out over.
void subtract(const Polygon& piece, const Opening& opening,
              std::vector<Polygon>& out) {
  Polygon inside = piece;
  std::vector<Polygon> outside{};
  for (std::size_t index = 0; index < opening.outline.size(); ++index) {
    const Corner& a = opening.outline[index];
    const Corner& b = opening.outline[(index + 1) % opening.outline.size()];
    Polygon beyond = clip(inside, a, b, -1.0);
    if (beyond.size() >= 3 && area(beyond) > kThinnestPieceM2)
      outside.push_back(std::move(beyond));
    inside = clip(inside, a, b, 1.0);
    if (inside.size() < 3 || area(inside) <= kThinnestPieceM2) {
      out.push_back(piece);
      return;
    }
  }
  out.insert(out.end(), outside.begin(), outside.end());
}

} // namespace

SurfaceMesh derive_tile_surface(const HeightField& field, TileKey key,
                                const std::vector<const Opening*>& openings) {
  SurfaceMesh mesh{};
  if (!field.tiles().contains(key)) return mesh;
  std::vector<Bounds> bounds{};
  for (const Opening* opening : openings) bounds.push_back(bounds_of(*opening));
  const auto corner = [&field](int column, int row) {
    return Point{column * kCellM, row * kCellM, field.corner(column, row)};
  };
  // Shaded by the slope of the ground itself, so that neighbouring tiles agree.
  const auto normal = [&field](int column, int row) {
    const double x = field.corner(column - 1, row) - field.corner(column + 1, row);
    const double y = field.corner(column, row - 1) - field.corner(column, row + 1);
    const double z = 2.0 * kCellM;
    const double length = std::sqrt(x * x + y * y + z * z);
    return Point{x / length, y / length, z / length};
  };
  const int first_row = key.second * kTileCells;
  const int first_column = key.first * kTileCells;
  for (int row = first_row; row < first_row + kTileCells; ++row) {
    for (int column = first_column; column < first_column + kTileCells;
         ++column) {
      const double x = column * kCellM;
      const double y = row * kCellM;
      std::vector<const Opening*> here{};
      for (std::size_t index = 0; index < openings.size(); ++index) {
        if (bounds[index].min_x < x + kCellM && bounds[index].max_x > x &&
            bounds[index].min_y < y + kCellM && bounds[index].max_y > y)
          here.push_back(openings[index]);
      }
      const std::array<Point, 4> normals{
          normal(column, row), normal(column + 1, row),
          normal(column + 1, row + 1), normal(column, row + 1)};
      const Point low = corner(column, row);
      const Point high = corner(column + 1, row + 1);
      for (const Polygon& half :
           {Polygon{low, corner(column + 1, row), high},
            Polygon{low, high, corner(column, row + 1)}}) {
        std::vector<Polygon> pieces{half};
        for (const Opening* opening : here) {
          std::vector<Polygon> rest{};
          for (const Polygon& piece : pieces) subtract(piece, *opening, rest);
          pieces = std::move(rest);
        }
        for (const Polygon& piece : pieces) {
          const auto first = static_cast<unsigned>(mesh.vertices.size());
          for (const Point& point : piece) {
            const double u = (point.x - x) / kCellM;
            const double v = (point.y - y) / kCellM;
            const std::array<double, 4> weights{
                (1.0 - u) * (1.0 - v), u * (1.0 - v), u * v, (1.0 - u) * v};
            Point shaded{};
            for (std::size_t index = 0; index < weights.size(); ++index) {
              shaded.x += normals[index].x * weights[index];
              shaded.y += normals[index].y * weights[index];
              shaded.z += normals[index].z * weights[index];
            }
            mesh.vertices.push_back(point);
            mesh.normals.push_back(shaded);
          }
          for (unsigned index = 2; index < piece.size(); ++index) {
            mesh.triangles.push_back(first);
            mesh.triangles.push_back(first + index - 1);
            mesh.triangles.push_back(first + index);
          }
        }
      }
    }
  }
  return mesh;
}

} // namespace city::terrain
