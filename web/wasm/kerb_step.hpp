#pragma once

#include "city/road/derived_types/derived_road.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace city::web {

// Where the edge of a road steps down to what vehicles use.
struct KerbStep {
  road::Vec3d top{};
  // Level, and of length one.
  road::Vec3d inward{};
  // From the top to the road, `reach_m` further in.
  double drop_m = 0.0;
};

// `on_m` along the edge from where it runs at `distance_m` along the road.
inline std::optional<KerbStep> kerb_step(const road::DerivedSegment& segment, const road::RoadEdge& edge, double distance_m,
                                         double on_m, double reach_m) {
  constexpr double kLeastStepM = 0.04;
  // Steeper than this is a face to drive against, and not a slope.
  constexpr double kSteep = 1.0;
  if (segment.sections.size() < 2 || edge.points.size() < 2) return std::nullopt;

  const auto& along = edge.segment_distances_m;
  const auto between = [](double low, double high, double at) { return high > low ? std::clamp((at - low) / (high - low), 0.0, 1.0) : 0.0; };
  auto next = static_cast<std::size_t>(std::ranges::upper_bound(along, distance_m) - along.begin());
  next = std::clamp<std::size_t>(next, 1, along.size() - 1);
  const auto length = [&](std::size_t index) {
    return std::hypot(edge.points[index].x - edge.points[index - 1].x, edge.points[index].y - edge.points[index - 1].y);
  };
  double into_m = between(along[next - 1], along[next], distance_m) * length(next) + on_m;
  while (into_m < 0.0 && next > 1) into_m += length(--next);
  while (into_m > length(next) && next + 1 < along.size()) into_m -= length(next++);
  const double long_m = length(next);
  if (into_m < 0.0 || into_m > long_m || long_m <= 0.0) return std::nullopt;
  const double part = into_m / long_m;
  const auto& from = edge.points[next - 1];
  const auto& to = edge.points[next];
  const double here_m = along[next - 1] + (along[next] - along[next - 1]) * part;
  const double turned = edge.side == road::RoadSide::kLeft ? 1.0 : -1.0;
  const road::Vec3d inward{turned * (to.y - from.y) / long_m, -turned * (to.x - from.x) / long_m, 0.0};

  const auto after = std::ranges::upper_bound(segment.sections, here_m, {}, &road::SectionEvaluation::segment_distance_m);
  if (after == segment.sections.begin() || after == segment.sections.end()) return std::nullopt;
  const auto before = std::prev(after);
  const double share = between(before->segment_distance_m, after->segment_distance_m, here_m);
  if (before->boundaries.size() != after->boundaries.size() || before->boundaries.size() < 2) return std::nullopt;
  struct Across {
    double in_m;
    double height_m;
  };
  std::vector<Across> line{};
  for (std::size_t index = 0; index < before->boundaries.size(); ++index) {
    const auto& a = before->boundaries[index];
    const auto& b = after->boundaries[index];
    line.push_back({a.lateral_m + (b.lateral_m - a.lateral_m) * share, a.height_m + (b.height_m - a.height_m) * share});
  }
  const bool outer_last = (line.back().in_m > line.front().in_m) == (edge.side == road::RoadSide::kLeft);
  if (outer_last) std::ranges::reverse(line);
  const Across outer = line.front();
  for (auto& [in_m, height_m] : line) {
    in_m = std::abs(in_m - outer.in_m);
    height_m -= outer.height_m;
  }
  for (std::size_t index = 1; index < line.size(); ++index) {
    const double step_m = line[index - 1].height_m - line[index].height_m;
    if (step_m < kLeastStepM || step_m < kSteep * (line[index].in_m - line[index - 1].in_m)) continue;
    const double toe_m = line[index - 1].in_m + reach_m;
    std::size_t far = index;
    while (far + 1 < line.size() && line[far].in_m < toe_m) ++far;
    const double toe_height_m = line[far - 1].height_m + (line[far].height_m - line[far - 1].height_m) *
                                                             between(line[far - 1].in_m, line[far].in_m, toe_m);
    const double in_m = line[index - 1].in_m;
    return KerbStep{{from.x + (to.x - from.x) * part + inward.x * in_m, from.y + (to.y - from.y) * part + inward.y * in_m,
                     from.z + (to.z - from.z) * part + line[index - 1].height_m},
                    inward, line[index - 1].height_m - toe_height_m};
  }
  return std::nullopt;
}

} // namespace city::web
