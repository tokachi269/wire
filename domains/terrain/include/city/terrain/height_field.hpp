#pragma once

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace city::terrain {

inline constexpr double kCellM = 2.0;
inline constexpr int kTileCells = 16;

struct Point {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  bool operator==(const Point&) const = default;
};

// Column and row of the tile's lower corner, counted in tiles.
using TileKey = std::pair<int, int>;

// The grid points a tile owns, row by row. Its cells also reach the first
// points of the tiles above and to the right.
struct Tile {
  std::array<double, kTileCells * kTileCells> heights{};
};

struct Brush {
  double x = 0.0;
  double y = 0.0;
  double radius_m = 0.0;
};

struct EditResult {
  bool ok = false;
  std::string error{};
};

class HeightField {
public:
  using Tiles = std::map<TileKey, std::shared_ptr<const Tile>>;

  [[nodiscard]] EditResult Raise(const Brush& brush, double height_m);
  // `strength` runs from 0, which changes nothing, to 1.
  [[nodiscard]] EditResult Level(const Brush& brush, double height_m,
                                 double strength);
  [[nodiscard]] EditResult Smooth(const Brush& brush, double strength);
  void Clear();

  // Nothing where the ground has not been decided.
  [[nodiscard]] std::optional<double> HeightAt(double x, double y) const;
  // Where a ray first meets the ground lifted by `above_m`. Nothing where it
  // only crosses ground that has not been decided.
  [[nodiscard]] std::optional<Point> Pick(const Point& origin,
                                          const Point& direction,
                                          double above_m) const;
  // A grid point; zero where no tile holds it.
  [[nodiscard]] double corner(int column, int row) const;
  [[nodiscard]] const Tiles& tiles() const { return tiles_; }

  [[nodiscard]] std::string Save() const;
  [[nodiscard]] EditResult Load(const std::string& text);

private:
  template <typename Change>
  [[nodiscard]] EditResult edit(const Brush& brush, Change change);

  Tiles tiles_{};
};

struct SurfaceMesh {
  std::vector<Point> vertices{};
  std::vector<Point> normals{};
  std::vector<unsigned> triangles{};
};

// A convex outline seen from above, counterclockwise, that the ground leaves
// open for something else to fill.
struct Opening {
  std::vector<std::pair<double, double>> outline{};
};

[[nodiscard]] SurfaceMesh
derive_tile_surface(const HeightField& field, TileKey key,
                    const std::vector<const Opening*>& openings);

} // namespace city::terrain
