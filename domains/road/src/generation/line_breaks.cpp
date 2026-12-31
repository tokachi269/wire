#include "city/road/road.hpp"

#include "emit.hpp"
#include "../geometry/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <utility>

namespace city::road {
namespace {

// docs/road/operation_semantics.md says where the numbers come from.
constexpr double kRoomM = 0.1;
constexpr double kLeastPieceM = 0.3;
constexpr double kSameLevelM = 1.0;

using Stretch = std::pair<double, double>;

double painted_half_m(const LinePaint& paint) {
  return paint.pair_gap_m > 0.0 ? paint.width_m + paint.pair_gap_m * 0.5 : paint.width_m * 0.5;
}

std::vector<double> distances_along(const std::vector<Vec3d>& points) {
  std::vector<double> along{0.0};
  for (std::size_t index = 1; index < points.size(); ++index)
    along.push_back(along.back() + std::hypot(points[index].x - points[index - 1].x, points[index].y - points[index - 1].y,
                                              points[index].z - points[index - 1].z));
  return along;
}

// Where the paint would run into something, in order and without overlaps.
std::vector<Stretch> taken(const DerivedMarking& line, const std::vector<double>& along,
                           std::span<const RoundThing* const> things) {
  std::vector<Stretch> stretches{};
  for (std::size_t index = 0; index + 1 < line.points.size(); ++index) {
    const Vec3d& a = line.points[index];
    const Vec3d& b = line.points[index + 1];
    const double x = b.x - a.x;
    const double y = b.y - a.y;
    const double long_m = std::hypot(x, y);
    if (long_m <= internal::distance_epsilon) continue;
    for (const RoundThing* thing : things) {
      const double to_x = thing->at.x - a.x;
      const double to_y = thing->at.y - a.y;
      const double beside_m = std::abs(to_x * y - to_y * x) / long_m;
      const double reach_m = thing->radius_m + kRoomM;
      if (beside_m >= reach_m + painted_half_m(line.paint)) continue;
      const double gap_m = std::max(0.0, beside_m - painted_half_m(line.paint));
      const double half_m = std::sqrt(reach_m * reach_m - gap_m * gap_m);
      const double middle_m = (to_x * x + to_y * y) / long_m;
      const double from_m = std::max(0.0, middle_m - half_m);
      const double to_m = std::min(long_m, middle_m + half_m);
      if (from_m >= to_m) continue;
      const double t = (from_m + to_m) * 0.5 / long_m;
      if (std::abs(a.z + (b.z - a.z) * t - thing->at.z) >= kSameLevelM) continue;
      const double scale = (along[index + 1] - along[index]) / long_m;
      stretches.emplace_back(along[index] + from_m * scale, along[index] + to_m * scale);
    }
  }
  std::ranges::sort(stretches);
  std::vector<Stretch> joined{};
  for (const Stretch& stretch : stretches) {
    if (!joined.empty() && stretch.first <= joined.back().second)
      joined.back().second = std::max(joined.back().second, stretch.second);
    else
      joined.push_back(stretch);
  }
  return joined;
}

DerivedMarking piece_of(const DerivedMarking& line, const std::vector<double>& along, const Stretch& kept) {
  DerivedMarking piece = line;
  piece.points.clear();
  piece.along_m.clear();
  piece.beside_m.clear();
  if (line.along_m.empty()) piece.road_m = along.back();
  const auto road_m = [&](std::size_t index) { return line.along_m.empty() ? along[index] : line.along_m[index]; };
  const auto put = [&](std::size_t index, double at_m) {
    const double t = (at_m - along[index]) / (along[index + 1] - along[index]);
    const Vec3d& a = line.points[index];
    const Vec3d& b = line.points[index + 1];
    piece.points.push_back({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t});
    piece.along_m.push_back(road_m(index) + (road_m(index + 1) - road_m(index)) * t);
    if (!line.beside_m.empty())
      piece.beside_m.push_back(line.beside_m[index] + (line.beside_m[index + 1] - line.beside_m[index]) * t);
  };
  for (std::size_t index = 0; index + 1 < along.size(); ++index) {
    if (along[index + 1] <= kept.first || along[index] >= kept.second || along[index + 1] <= along[index]) continue;
    if (piece.points.empty()) put(index, std::max(kept.first, along[index]));
    put(index, std::min(kept.second, along[index + 1]));
  }
  piece.goes_on_before = line.goes_on_before || kept.first > 0.0;
  piece.goes_on_after = line.goes_on_after || kept.second < along.back();
  return piece;
}

} // namespace

Result<std::vector<BrokenLines>> BreakLinesAround(const DerivedRoad& derived, std::vector<RoundThing> things) {
  std::vector<BrokenLines> broken{};
  std::ranges::sort(things, {}, [](const RoundThing& thing) { return thing.at.x; });
  double widest_m = 0.0;
  for (const RoundThing& thing : things) widest_m = std::max(widest_m, thing.radius_m);
  for (const auto& part : derived.markings.parts()) {
    Vec2d low{std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    Vec2d high{-low.x, -low.y};
    double half_m = 0.0;
    for (const DerivedMarking& line : part) {
      if (!line.points.empty()) half_m = std::max(half_m, painted_half_m(line.paint));
      for (const Vec3d& point : line.points) {
        low = {std::min(low.x, point.x), std::min(low.y, point.y)};
        high = {std::max(high.x, point.x), std::max(high.y, point.y)};
      }
    }
    const double room_m = widest_m + kRoomM + half_m;
    std::vector<const RoundThing*> near{};
    for (auto thing = std::ranges::lower_bound(things, low.x - room_m, {}, [](const RoundThing& item) { return item.at.x; });
         thing != things.end() && thing->at.x < high.x + room_m; ++thing) {
      if (thing->at.y > low.y - room_m && thing->at.y < high.y + room_m) near.push_back(&*thing);
    }
    if (near.empty()) continue;

    std::vector<DerivedMarking> lines{};
    bool changed = false;
    for (const DerivedMarking& line : part) {
      const std::vector<double> along = distances_along(line.points);
      const std::vector<Stretch> gaps = line.points.empty() ? std::vector<Stretch>{} : taken(line, along, near);
      if (gaps.empty()) {
        lines.push_back(line);
        continue;
      }
      changed = true;
      double from_m = 0.0;
      const auto keep_to = [&](double to_m) {
        if (to_m - from_m >= kLeastPieceM) lines.push_back(piece_of(line, along, {from_m, to_m}));
      };
      for (const Stretch& gap : gaps) {
        keep_to(gap.first);
        from_m = gap.second;
      }
      keep_to(along.back());
    }
    if (!changed) continue;
    Result<std::vector<Mesh>> meshes = generation::emit_markings(lines);
    if (!meshes.ok) return Result<std::vector<BrokenLines>>::Fail(meshes.failure_category, meshes.error);
    broken.push_back({part.key, std::move(meshes.value)});
  }
  return Result<std::vector<BrokenLines>>::Ok(std::move(broken));
}

} // namespace city::road
