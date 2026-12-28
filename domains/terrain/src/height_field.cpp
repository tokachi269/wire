#include "city/terrain/height_field.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace city::terrain {
namespace {

constexpr double kMaximumBrushRadiusM = 500.0;
constexpr double kReachM = 1e6;
constexpr const char* kArchiveName = "city-terrain";

int floor_divide(int value, int by) {
  return value >= 0 ? value / by : -((-value + by - 1) / by);
}

TileKey tile_of(int column, int row) {
  return {floor_divide(column, kTileCells), floor_divide(row, kTileCells)};
}

std::size_t index_in(TileKey key, int column, int row) {
  return static_cast<std::size_t>((row - key.second * kTileCells) * kTileCells +
                                  (column - key.first * kTileCells));
}

// Full at the centre, level at both ends.
double falloff(double distance_m, double radius_m) {
  const double t = std::clamp(1.0 - distance_m / radius_m, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

} // namespace

double HeightField::corner(int column, int row) const {
  const TileKey key = tile_of(column, row);
  const auto found = tiles_.find(key);
  return found == tiles_.end()
             ? 0.0
             : found->second->heights[index_in(key, column, row)];
}

template <typename Change>
EditResult HeightField::edit(const Brush& brush, Change change) {
  if (!std::isfinite(brush.x) || !std::isfinite(brush.y) ||
      !std::isfinite(brush.radius_m) || brush.radius_m <= 0.0 ||
      brush.radius_m > kMaximumBrushRadiusM ||
      std::max(std::abs(brush.x), std::abs(brush.y)) > kReachM)
    return {false, "terrain brush is out of range"};
  const auto cell_below = [](double value) {
    return static_cast<int>(std::floor(value / kCellM));
  };
  const int first_column = cell_below(brush.x - brush.radius_m);
  const int last_column = cell_below(brush.x + brush.radius_m) + 1;
  const int first_row = cell_below(brush.y - brush.radius_m);
  const int last_row = cell_below(brush.y + brush.radius_m) + 1;
  Tiles changed = tiles_;
  const TileKey from = tile_of(first_column, first_row);
  const TileKey to = tile_of(last_column, last_row);
  for (int tile_row = from.second; tile_row <= to.second; ++tile_row) {
    for (int tile_column = from.first; tile_column <= to.first; ++tile_column) {
      const TileKey key{tile_column, tile_row};
      const auto held = tiles_.find(key);
      auto tile = held == tiles_.end() ? std::make_shared<Tile>()
                                       : std::make_shared<Tile>(*held->second);
      bool touched = held == tiles_.end();
      const int row_end = std::min(last_row, (tile_row + 1) * kTileCells - 1);
      const int column_end =
          std::min(last_column, (tile_column + 1) * kTileCells - 1);
      for (int row = std::max(first_row, tile_row * kTileCells); row <= row_end;
           ++row) {
        for (int column = std::max(first_column, tile_column * kTileCells);
             column <= column_end; ++column) {
          const double distance_m =
              std::hypot(column * kCellM - brush.x, row * kCellM - brush.y);
          if (distance_m >= brush.radius_m) continue;
          double& height = tile->heights[index_in(key, column, row)];
          const double next =
              change(column, row, height, falloff(distance_m, brush.radius_m));
          if (!std::isfinite(next))
            return {false, "terrain height would not be finite"};
          touched = touched || next != height;
          height = next;
        }
      }
      if (touched) changed[key] = std::move(tile);
    }
  }
  tiles_ = std::move(changed);
  return {true, {}};
}

EditResult HeightField::Raise(const Brush& brush, double height_m) {
  if (!std::isfinite(height_m)) return {false, "terrain height is not finite"};
  return edit(brush, [height_m](int, int, double height, double weight) {
    return height + height_m * weight;
  });
}

EditResult HeightField::Level(const Brush& brush, double height_m,
                              double strength) {
  if (!std::isfinite(height_m) || !(strength >= 0.0 && strength <= 1.0))
    return {false, "terrain level is out of range"};
  return edit(brush, [=](int, int, double height, double weight) {
    return height + (height_m - height) * weight * strength;
  });
}

EditResult HeightField::Smooth(const Brush& brush, double strength) {
  if (!(strength >= 0.0 && strength <= 1.0))
    return {false, "terrain smoothing is out of range"};
  return edit(brush, [strength, this](int column, int row, double height,
                                      double weight) {
    double sum = 0.0;
    for (int up = -1; up <= 1; ++up) {
      for (int right = -1; right <= 1; ++right)
        sum += corner(column + right, row + up);
    }
    return height + (sum / 9.0 - height) * weight * strength;
  });
}

void HeightField::Clear() { tiles_.clear(); }

std::optional<double> HeightField::HeightAt(double x, double y) const {
  if (!std::isfinite(x) || !std::isfinite(y) ||
      std::max(std::abs(x), std::abs(y)) > 2.0 * kReachM)
    return std::nullopt;
  const int column = static_cast<int>(std::floor(x / kCellM));
  const int row = static_cast<int>(std::floor(y / kCellM));
  if (!tiles_.contains(tile_of(column, row))) return std::nullopt;
  const double u = x / kCellM - column;
  const double v = y / kCellM - row;
  const double low = corner(column, row);
  const double high = corner(column + 1, row + 1);
  if (u >= v) {
    const double right = corner(column + 1, row);
    return low + (right - low) * u + (high - right) * v;
  }
  const double up = corner(column, row + 1);
  return low + (high - up) * u + (up - low) * v;
}

std::optional<Point> HeightField::Pick(const Point& origin,
                                       const Point& direction,
                                       double above_m) const {
  const double length = std::hypot(direction.x, direction.y, direction.z);
  if (tiles_.empty() || !std::isfinite(length) || length <= 0.0 ||
      !std::isfinite(origin.x + origin.y + origin.z + above_m))
    return std::nullopt;
  const Point step{direction.x / length, direction.y / length,
                   direction.z / length};
  constexpr double kTileM = kCellM * kTileCells;
  Point low{1e300, 1e300, 0.0};
  Point high{-1e300, -1e300, 0.0};
  for (const auto& [key, tile] : tiles_) {
    low.x = std::min(low.x, key.first * kTileM);
    low.y = std::min(low.y, key.second * kTileM);
    high.x = std::max(high.x, (key.first + 1) * kTileM);
    high.y = std::max(high.y, (key.second + 1) * kTileM);
    const auto [least, most] =
        std::minmax_element(tile->heights.begin(), tile->heights.end());
    low.z = std::min(low.z, *least);
    high.z = std::max(high.z, *most);
  }
  double from = 0.0;
  double to = std::numeric_limits<double>::infinity();
  const auto narrow = [&from, &to](double start, double along, double least,
                                   double most) {
    if (std::abs(along) < 1e-12) {
      if (start < least || start > most) to = -1.0;
      return;
    }
    const double a = (least - start) / along;
    const double b = (most - start) / along;
    from = std::max(from, std::min(a, b));
    to = std::min(to, std::max(a, b));
  };
  narrow(origin.x, step.x, low.x, high.x);
  narrow(origin.y, step.y, low.y, high.y);
  // Room on both sides, so that ground at its own lowest point is crossed.
  narrow(origin.z, step.z, low.z + above_m - 1.0, high.z + above_m + 1.0);
  if (!(from < to)) return std::nullopt;
  const auto at = [&origin, &step](double t) {
    return Point{origin.x + step.x * t, origin.y + step.y * t,
                 origin.z + step.z * t};
  };
  const auto over = [this, &at, above_m](double t) -> std::optional<double> {
    const Point point = at(t);
    const auto ground = HeightAt(point.x, point.y);
    if (!ground.has_value()) return std::nullopt;
    return point.z - *ground - above_m;
  };
  constexpr double kStepM = 0.5;
  constexpr int kMostSteps = 20000;
  const int steps = static_cast<int>(
      std::min<double>(kMostSteps, std::ceil((to - from) / kStepM)));
  const double stride = (to - from) / steps;
  std::optional<double> before = over(from);
  for (int index = 1; index <= steps; ++index) {
    const double t = from + stride * index;
    const std::optional<double> now = over(t);
    if (before.has_value() && now.has_value() && *before >= 0.0 && *now < 0.0) {
      double outside = t - stride;
      double inside = t;
      for (int halving = 0; halving < 40; ++halving) {
        const double middle = 0.5 * (outside + inside);
        (over(middle).value_or(-1.0) >= 0.0 ? outside : inside) = middle;
      }
      return at(outside);
    }
    before = now;
  }
  return std::nullopt;
}

std::string HeightField::Save() const {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  out << kArchiveName << ' ' << kCellM << ' ' << kTileCells << ' '
      << tiles_.size() << '\n';
  for (const auto& [key, tile] : tiles_) {
    out << key.first << ' ' << key.second;
    for (const double height : tile->heights) out << ' ' << height;
    out << '\n';
  }
  return out.str();
}

EditResult HeightField::Load(const std::string& text) {
  std::istringstream in(text);
  in.imbue(std::locale::classic());
  std::string name;
  double cell_m = 0.0;
  int tile_cells = 0;
  std::size_t count = 0;
  if (!(in >> name >> cell_m >> tile_cells >> count) || name != kArchiveName ||
      cell_m != kCellM || tile_cells != kTileCells)
    return {false, "terrain archive is not in the current form"};
  Tiles loaded{};
  for (std::size_t index = 0; index < count; ++index) {
    TileKey key{};
    auto tile = std::make_shared<Tile>();
    in >> key.first >> key.second;
    for (double& height : tile->heights) in >> height;
    if (!in ||
        !std::all_of(tile->heights.begin(), tile->heights.end(),
                     [](double height) { return std::isfinite(height); }))
      return {false, "terrain archive ends early or holds a bad height"};
    if (!loaded.emplace(key, std::move(tile)).second)
      return {false, "terrain archive repeats a tile"};
  }
  std::string rest;
  if (in >> rest) return {false, "terrain archive has trailing data"};
  tiles_ = std::move(loaded);
  return {true, {}};
}

} // namespace city::terrain
