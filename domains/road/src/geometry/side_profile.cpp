#include "side_profile.hpp"

#include "geometry.hpp"
#include "junction.hpp"
#include "section.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::road::internal {
namespace {

// A step the height of a kerb tells more of a profile than the widths beside it.
constexpr double kStepWeight = 10.0;
// Of a walkway's width, what is left at a corner of the site that is not cut.
constexpr double kWalkwayKept = 0.5;

} // namespace

Result<junction_section>
resolve_junction_section(const std::vector<SectionBoundarySample> &samples,
                         const std::vector<RenderStyleRef> &surface_styles) {
  if (samples.size() < 2 || surface_styles.size() + 1 != samples.size()) {
    return Result<junction_section>::Fail(
        CommitFailureCategory::kInternalError,
        "road junction section does not describe its own surfaces");
  }
  std::vector<std::size_t> carriageway_edges{};
  for (std::size_t index = 0; index < samples.size(); ++index) {
    if (samples[index].carriageway_side != 0.0)
      carriageway_edges.push_back(index);
  }
  if (carriageway_edges.size() < 2) {
    return Result<junction_section>::Fail(
        CommitFailureCategory::kNotImplemented,
        "road junction section requires a carriageway with two edges");
  }
  junction_section resolved{};
  for (std::size_t index = carriageway_edges.front() + 1; index-- > 0;) {
    resolved.left.chain.push_back(&samples[index]);
    if (index > 0) resolved.left.faces.push_back(surface_styles[index - 1]);
  }
  resolved.left.follows_section_order = false;
  for (std::size_t index = carriageway_edges.back(); index < samples.size(); ++index) {
    resolved.right.chain.push_back(&samples[index]);
    if (index + 1 < samples.size())
      resolved.right.faces.push_back(surface_styles[index]);
  }
  resolved.right.follows_section_order = true;
  return Result<junction_section>::Ok(std::move(resolved));
}

std::vector<Vec2d> profile_of(const junction_side &side) {
  std::vector<Vec2d> profile{};
  for (const SectionBoundarySample *sample : side.chain)
    profile.push_back({std::abs(sample->lateral_m - side.chain.front()->lateral_m),
                       sample->height_m});
  return profile;
}

std::vector<side_pair> pair_sides(const std::vector<Vec2d> &first,
                                  const std::vector<Vec2d> &second) {
  const std::size_t width = second.size();
  const auto apart = [&](std::size_t a, std::size_t b) {
    const double across_m = first[a].x - second[b].x;
    const double up_m = (first[a].y - second[b].y) * kStepWeight;
    return across_m * across_m + up_m * up_m;
  };
  std::vector<double> least(first.size() * width);
  std::vector<side_pair> before(least.size());
  for (std::size_t a = 0; a < first.size(); ++a) {
    for (std::size_t b = 0; b < width; ++b) {
      if (a == 0 && b == 0)
        continue;
      double best = std::numeric_limits<double>::infinity();
      const auto from = [&](std::size_t at_a, std::size_t at_b) {
        if (least[at_a * width + at_b] >= best)
          return;
        best = least[at_a * width + at_b];
        before[a * width + b] = {at_a, at_b};
      };
      if (a > 0 && b > 0) from(a - 1, b - 1);
      if (a > 0) from(a - 1, b);
      if (b > 0) from(a, b - 1);
      least[a * width + b] = best + apart(a, b);
    }
  }
  std::vector<side_pair> pairs{{first.size() - 1, width - 1}};
  while (pairs.back().first != 0 || pairs.back().second != 0)
    pairs.push_back(before[pairs.back().first * width + pairs.back().second]);
  std::ranges::reverse(pairs);
  return pairs;
}

bool first_owns_face(const std::vector<Vec2d> &first, const std::vector<Vec2d> &second,
                     const side_pair &from, const side_pair &to) {
  if (from.first == to.first || from.second == to.second)
    return from.first != to.first;
  return magnitude(subtract(first[to.first], first[from.first])) >=
         magnitude(subtract(second[to.second], second[from.second]));
}

std::vector<side_pair> pair_sides_behind(const std::vector<Vec2d> &first,
                                         bool first_has_walkway,
                                         const std::vector<Vec2d> &second,
                                         bool second_has_walkway) {
  const auto kerb_of = [](const std::vector<Vec2d> &profile, bool has_walkway) {
    return std::vector<Vec2d>(profile.begin(), profile.end() - (has_walkway ? 1 : 0));
  };
  std::vector<side_pair> pairs = pair_sides(kerb_of(first, first_has_walkway),
                                            kerb_of(second, second_has_walkway));
  pairs.push_back({first.size() - 1, second.size() - 1});
  return pairs;
}

double kerb_radius_beside_square_site(double first_walkway_m,
                                      double second_walkway_m,
                                      double angle_rad) {
  const double half_sine = std::sin(angle_rad * 0.5);
  const double least_m = std::min(first_walkway_m, second_walkway_m);
  return least_m > distance_epsilon
             ? least_m * (1.0 - kWalkwayKept * half_sine) / (1.0 - half_sine)
             : std::max(first_walkway_m, second_walkway_m) * kWalkwayKept /
                   (1.0 + std::cos(angle_rad));
}

std::vector<Vec3d> crown_at(const ConnectionGate &gate,
                            const SectionEvaluation &section) {
  std::vector<LaneSectionPosition> places{};
  double first_m = std::numeric_limits<double>::infinity();
  double last_m = -std::numeric_limits<double>::infinity();
  for (const SectionBoundarySample &sample : section.boundaries) {
    places.push_back({sample.lateral_m, sample.height_m});
    if (sample.carriageway_side == 0.0)
      continue;
    first_m = std::min(first_m, sample.lateral_m);
    last_m = std::max(last_m, sample.lateral_m);
  }
  if (const std::optional<std::size_t> face =
          crown_face(section.boundaries, section.surface_styles))
    places.push_back(crown_point(section.boundaries, section.surface_styles, *face));
  std::ranges::stable_sort(places, {}, &LaneSectionPosition::lateral_m);
  std::vector<Vec3d> points{};
  for (const LaneSectionPosition &place : places) {
    if (place.lateral_m > first_m + distance_epsilon &&
        place.lateral_m < last_m - distance_epsilon)
      points.push_back(gate_point_at(gate, place.lateral_m, place.height_m));
  }
  return points;
}

} // namespace city::road::internal
