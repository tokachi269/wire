#include "graded_ground.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>

namespace city::terrain {
namespace {

constexpr double kThinnestPieceM2 = 1e-6;

// The shape of a wall, chosen by eye.
constexpr double kLeastWallM = 0.3;
constexpr double kWallThicknessM = 0.3;
constexpr double kWallAboveGroundM = 0.1;
constexpr double kWallInGroundM = 0.5;

using Polygon = std::vector<Point>;
using Corner = std::pair<double, double>;

Polygon clip(const Polygon& polygon, const Corner& a, const Corner& b,
             double keep) {
  Polygon kept{};
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const Point& from = polygon[index];
    const Point& to = polygon[(index + 1) % polygon.size()];
    const double from_side = keep * side_of(a, b, from.x, from.y);
    const double to_side = keep * side_of(a, b, to.x, to.y);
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

// What stays of a convex piece outside a convex outline: one convex piece per
// side of the outline it sticks out over.
void subtract(Polygon piece, const Outline& outline,
              std::vector<Polygon>& out) {
  // Most pieces lie wholly on one side of most sides of the outline.
  std::vector<std::size_t> crossed{};
  for (std::size_t index = 0; index < outline.size(); ++index) {
    const Corner& a = outline[index];
    const Corner& b = outline[(index + 1) % outline.size()];
    bool some_in = false;
    bool some_out = false;
    for (const Point& point : piece) {
      const double side = side_of(a, b, point.x, point.y);
      some_in = some_in || side > 0.0;
      some_out = some_out || side < 0.0;
    }
    if (!some_in) {
      out.push_back(std::move(piece));
      return;
    }
    if (some_out) crossed.push_back(index);
  }
  if (crossed.empty()) return;
  Polygon inside = piece;
  std::vector<Polygon> outside{};
  for (const std::size_t index : crossed) {
    const Corner& a = outline[index];
    const Corner& b = outline[(index + 1) % outline.size()];
    Polygon beyond = clip(inside, a, b, -1.0);
    if (beyond.size() >= 3 && area(beyond) > kThinnestPieceM2)
      outside.push_back(std::move(beyond));
    inside = clip(inside, a, b, 1.0);
    if (inside.size() < 3 || area(inside) <= kThinnestPieceM2) {
      out.push_back(std::move(piece));
      return;
    }
  }
  std::move(outside.begin(), outside.end(), std::back_inserter(out));
}

enum class Laid { kBeside, kAcross, kOver };

// How an outline lies on a square of the grid.
Laid laid_on(const Outline& outline, double x, double y, double size) {
  bool over = true;
  for (std::size_t index = 0; index < outline.size(); ++index) {
    const Corner& a = outline[index];
    const Corner& b = outline[(index + 1) % outline.size()];
    const double right = -(b.second - a.second) * size;
    const double up = (b.first - a.first) * size;
    const double at = side_of(a, b, x, y);
    if (at + std::max(right, 0.0) + std::max(up, 0.0) <= 0.0) return Laid::kBeside;
    over = over && at + std::min(right, 0.0) + std::min(up, 0.0) >= 0.0;
  }
  return over ? Laid::kOver : Laid::kAcross;
}

Point scaled(const Point& point, double by) {
  return {point.x * by, point.y * by, point.z * by};
}

Point sum(const Point& a, const Point& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Point unit(const Point& point) {
  return scaled(point, 1.0 / std::hypot(point.x, point.y, point.z));
}

// A flat face that is seen from the side `toward` points to.
void add_face(SurfaceMesh& mesh, const std::array<Point, 4>& corners,
              const Point& toward) {
  const auto edge = [&corners](std::size_t from, std::size_t to) {
    return sum(corners[to], scaled(corners[from], -1.0));
  };
  const Point u = edge(0, 2);
  const Point v = edge(1, 3);
  Point normal{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z,
               u.x * v.y - u.y * v.x};
  if (std::hypot(normal.x, normal.y, normal.z) < 1e-9) return;
  normal = unit(normal);
  const bool faces = normal.x * toward.x + normal.y * toward.y +
                         normal.z * toward.z > 0.0;
  if (!faces) normal = scaled(normal, -1.0);
  const auto first = static_cast<unsigned>(mesh.vertices.size());
  for (const Point& corner : corners) {
    mesh.vertices.push_back(corner);
    mesh.normals.push_back(normal);
  }
  for (const unsigned index : faces ? std::array<unsigned, 6>{0, 1, 2, 0, 2, 3}
                                    : std::array<unsigned, 6>{0, 2, 1, 0, 3, 2})
    mesh.triangles.push_back(first + index);
}

class TileBuilder {
public:
  TileBuilder(const HeightField& field, TileKey key,
              const std::vector<std::shared_ptr<const GradedFootprint>>& footprints)
      : key_(key), ground_(field, key, footprints) {}

  void add_cell(int column, int row) {
    if (is_hidden(column, row)) return;
    const int steps = is_plain(column, row) ? 1 : kFineSteps;
    const int size = kFineSteps / steps;
    for (int up = 0; up < steps; ++up) {
      for (int right = 0; right < steps; ++right)
        add_square(column * kFineSteps + right * size,
                   row * kFineSteps + up * size, size,
                   ground_.pieces_near(column, row));
    }
  }

  void add_grid() {
    for (int line = 0; line <= kTileCells; ++line) {
      for (int cell = 0; cell < kTileCells; ++cell) {
        add_grid_side(cell * kFineSteps, line * kFineSteps, 1, 0,
                      is_plain(cell, line) && is_plain(cell, line - 1));
        add_grid_side(line * kFineSteps, cell * kFineSteps, 0, 1,
                      is_plain(line, cell) && is_plain(line - 1, cell));
      }
    }
  }

  // The upright face that is left between a rim and the ground beside it.
  void add_walls(const std::vector<Edge>& rim) {
    std::vector<Station> run{};
    bool run_is_cut = false;
    const auto finish = [&] {
      if (run.size() > 1) add_wall(run, run_is_cut);
      run.clear();
    };
    const Bounds tile = bounds_of(key_);
    for (const Edge& edge : rim) {
      if (!overlap(tile, {std::min(edge.a.x, edge.b.x), std::min(edge.a.y, edge.b.y),
                          std::max(edge.a.x, edge.b.x), std::max(edge.a.y, edge.b.y)})) {
        finish();
        continue;
      }
      const std::vector<double> stops = crossings(edge);
      for (std::size_t index = 0; index + 1 < stops.size(); ++index) {
        std::array<Station, 2> ends{station(edge, stops[index]),
                                    station(edge, stops[index + 1])};
        const Station middle =
            station(edge, 0.5 * (stops[index] + stops[index + 1]));
        const bool here = middle.at.x >= tile.min_x && middle.at.x < tile.max_x &&
                          middle.at.y >= tile.min_y && middle.at.y < tile.max_y &&
                          !ground_.covered(middle.at.x + 0.01 * middle.out.first,
                                           middle.at.y + 0.01 * middle.out.second);
        if (!here) {
          finish();
          continue;
        }
        double height = 0.0;
        for (Station& end : ends) {
          end.ground = ground_.on_triangle(middle.at.x, middle.at.y, end.at.x, end.at.y);
          height += 0.5 * (end.ground - end.at.z);
        }
        const bool cut = height > 0.0;
        if (std::abs(height) < kLeastWallM) {
          finish();
          add_lip(ends, cut);
          continue;
        }
        if (cut != run_is_cut) finish();
        run_is_cut = cut;
        if (run.empty()) run.push_back(ends[0]);
        run.push_back(ends[1]);
      }
    }
    finish();
  }

  [[nodiscard]] TileSurface take() { return std::move(surface_); }

private:
  struct Station {
    Point at{};
    Corner out{};
    double ground = 0.0;
  };

  [[nodiscard]] bool is_plain(int column, int row) {
    if (!ground_.pieces_near(column, row).empty()) return false;
    for (int up = 0; up <= kFineSteps; ++up) {
      for (int right = 0; right <= kFineSteps; ++right) {
        if (ground_.changed(column * kFineSteps + right, row * kFineSteps + up))
          return false;
      }
    }
    return true;
  }

  [[nodiscard]] bool is_hidden(int column, int row) const {
    const auto& pieces = ground_.pieces_near(column, row);
    return std::any_of(pieces.begin(), pieces.end(), [&](const Outline* piece) {
      return laid_on(*piece, ground_.origin_x() + column * kCellM,
                     ground_.origin_y() + row * kCellM, kCellM) == Laid::kOver;
    });
  }

  [[nodiscard]] Point point_at(int column, int row) {
    return {ground_.origin_x() + column * kFineM,
            ground_.origin_y() + row * kFineM, ground_.at(column, row)};
  }

  // Shaded by the slope of the ground itself, so that neighbouring tiles agree.
  [[nodiscard]] Point corner_normal(int column, int row) const {
    return unit({ground_.corner(column - 1, row) - ground_.corner(column + 1, row),
                 ground_.corner(column, row - 1) - ground_.corner(column, row + 1),
                 2.0 * kCellM});
  }

  [[nodiscard]] Point normal_at(int column, int row) {
    if (ground_.changed(column, row) || ground_.changed(column - 1, row) ||
        ground_.changed(column + 1, row) || ground_.changed(column, row - 1) ||
        ground_.changed(column, row + 1))
      return unit({ground_.at(column - 1, row) - ground_.at(column + 1, row),
                   ground_.at(column, row - 1) - ground_.at(column, row + 1),
                   2.0 * kFineM});
    const int cell_column = std::min(column / kFineSteps, kTileCells - 1);
    const int cell_row = std::min(row / kFineSteps, kTileCells - 1);
    return blend({corner_normal(cell_column, cell_row),
                  corner_normal(cell_column + 1, cell_row),
                  corner_normal(cell_column + 1, cell_row + 1),
                  corner_normal(cell_column, cell_row + 1)},
                 static_cast<double>(column) / kFineSteps - cell_column,
                 static_cast<double>(row) / kFineSteps - cell_row);
  }

  [[nodiscard]] static Point blend(const std::array<Point, 4>& corners, double u,
                                   double v) {
    return sum(sum(scaled(corners[0], (1.0 - u) * (1.0 - v)),
                   scaled(corners[1], u * (1.0 - v))),
               sum(scaled(corners[2], u * v), scaled(corners[3], (1.0 - u) * v)));
  }

  void add_square(int column, int row, int size,
                  const std::vector<const Outline*>& outlines) {
    across_.clear();
    for (const Outline* outline : outlines) {
      const Laid laid = laid_on(*outline, ground_.origin_x() + column * kFineM,
                                ground_.origin_y() + row * kFineM, size * kFineM);
      if (laid == Laid::kOver) return;
      if (laid == Laid::kAcross) across_.push_back(outline);
    }
    const Point low = point_at(column, row);
    const Point high = point_at(column + size, row + size);
    std::optional<std::array<Point, 4>> normals{};
    for (const Polygon& half :
         {Polygon{low, point_at(column + size, row), high},
          Polygon{low, high, point_at(column, row + size)}}) {
      std::vector<Polygon> pieces{half};
      for (const Outline* outline : across_) {
        std::vector<Polygon> rest{};
        for (Polygon& piece : pieces) subtract(std::move(piece), *outline, rest);
        pieces = std::move(rest);
      }
      for (const Polygon& piece : pieces) {
        if (!normals.has_value()) {
          normals = {normal_at(column, row), normal_at(column + size, row),
                     normal_at(column + size, row + size),
                     normal_at(column, row + size)};
        }
        SurfaceMesh& mesh = surface_.ground;
        const auto first = static_cast<unsigned>(mesh.vertices.size());
        for (const Point& point : piece) {
          mesh.vertices.push_back(point);
          mesh.normals.push_back(blend(*normals, (point.x - low.x) / (size * kFineM),
                                       (point.y - low.y) / (size * kFineM)));
        }
        for (unsigned index = 2; index < piece.size(); ++index)
          mesh.triangles.insert(mesh.triangles.end(),
                                {first, first + index - 1, first + index});
      }
    }
  }

  void add_grid_side(int column, int row, int right, int up, bool plain) {
    const int step = plain ? kFineSteps : 1;
    for (int at = 0; at < kFineSteps; at += step) {
      const Point from = point_at(column + right * at, row + up * at);
      const Point to =
          point_at(column + right * (at + step), row + up * (at + step));
      if (!plain && ground_.covered(0.5 * (from.x + to.x), 0.5 * (from.y + to.y)))
        continue;
      surface_.grid.push_back(from);
      surface_.grid.push_back(to);
    }
  }

  [[nodiscard]] static Station station(const Edge& edge, double t) {
    const auto mix = [t](double a, double b) { return a + (b - a) * t; };
    return {{mix(edge.a.x, edge.b.x), mix(edge.a.y, edge.b.y), mix(edge.a.z, edge.b.z)},
            {mix(edge.out_a.first, edge.out_b.first),
             mix(edge.out_a.second, edge.out_b.second)}};
  }

  // Where an edge passes from one triangle of the fine grid to the next.
  [[nodiscard]] static std::vector<double> crossings(const Edge& edge) {
    std::vector<double> stops{0.0, 1.0};
    for (const auto& [from, to] :
         {Corner{edge.a.x, edge.b.x}, Corner{edge.a.y, edge.b.y},
          Corner{edge.a.x - edge.a.y, edge.b.x - edge.b.y}}) {
      const double low = std::min(from, to) / kFineM;
      const double high = std::max(from, to) / kFineM;
      for (double line = std::ceil(low); line <= high; line += 1.0) {
        const double t = (line * kFineM - from) / (to - from);
        if (t > 1e-6 && t < 1.0 - 1e-6) stops.push_back(t);
      }
    }
    std::sort(stops.begin(), stops.end());
    stops.erase(std::unique(stops.begin(), stops.end(),
                            [](double a, double b) { return b - a < 1e-6; }),
                stops.end());
    stops.back() = 1.0;
    return stops;
  }

  [[nodiscard]] static Point beside(const Station& station, double out_m, double z) {
    return {station.at.x + station.out.first * out_m,
            station.at.y + station.out.second * out_m, z};
  }

  void add_lip(const std::array<Station, 2>& ends, bool cut) {
    const double side = cut ? -1.0 : 1.0;
    add_face(surface_.ground,
             {ends[0].at, ends[1].at, beside(ends[1], 0.0, ends[1].ground),
              beside(ends[0], 0.0, ends[0].ground)},
             {side * ends[0].out.first, side * ends[0].out.second, 0.0});
  }

  // Across the wall from the road: the foot of the face, its top, the far side
  // of the top and the foot of the back.
  [[nodiscard]] std::array<Point, 4> section(const Station& station, bool cut) {
    if (cut) {
      const double top = station.ground + kWallAboveGroundM;
      return {beside(station, 0.0, station.at.z - kWallAboveGroundM),
              beside(station, 0.0, top), beside(station, kWallThicknessM, top),
              beside(station, kWallThicknessM, station.ground - kWallInGroundM)};
    }
    const double foot = station.ground - kWallInGroundM;
    return {beside(station, 0.0, foot), beside(station, 0.0, station.at.z),
            beside(station, kWallThicknessM, station.at.z),
            beside(station, kWallThicknessM, foot)};
  }

  void add_wall(const std::vector<Station>& run, bool cut) {
    SurfaceMesh& mesh = surface_.walls;
    std::array<Point, 4> before = section(run.front(), cut);
    const auto along = [](const Station& from, const Station& to, double by) {
      return Point{(to.at.x - from.at.x) * by, (to.at.y - from.at.y) * by, 0.0};
    };
    add_face(mesh, before, along(run[0], run[1], -1.0));
    for (std::size_t index = 1; index < run.size(); ++index) {
      const std::array<Point, 4> after = section(run[index], cut);
      const Point out{run[index].out.first, run[index].out.second, 0.0};
      const std::array<Point, 3> toward{scaled(out, -1.0), Point{0.0, 0.0, 1.0}, out};
      for (std::size_t face = cut ? 0 : 1; face < toward.size(); ++face)
        add_face(mesh, {before[face], after[face], after[face + 1], before[face + 1]},
                 toward[face]);
      before = after;
    }
    add_face(mesh, before, along(run[run.size() - 2], run.back(), 1.0));
  }

  TileKey key_;
  GradedGround ground_;
  TileSurface surface_{};
  std::vector<const Outline*> across_{};
};

} // namespace

TileSurface derive_tile_surface(
    const HeightField& field, TileKey key,
    const std::vector<std::shared_ptr<const GradedFootprint>>& footprints) {
  if (!field.tiles().contains(key)) return {};
  TileBuilder builder(field, key, footprints);
  for (int row = 0; row < kTileCells; ++row) {
    for (int column = 0; column < kTileCells; ++column)
      builder.add_cell(column, row);
  }
  builder.add_grid();
  for (const auto& graded : footprints) {
    for (const std::vector<Edge>& rim : graded->rims) builder.add_walls(rim);
  }
  return builder.take();
}

} // namespace city::terrain
