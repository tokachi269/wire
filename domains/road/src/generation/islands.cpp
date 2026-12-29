#include "generation.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>

namespace city::road::generation {
namespace {

using internal::distance_epsilon;

constexpr double kClearOfMarksM = 0.5;
constexpr double kRoundStepM = 0.25;

struct IslandEdges {
  std::size_t first = 0;
  std::size_t last = 0;
  // Samples to each edge, from its foot to its top.
  std::size_t points = 0;
};

// Only edges that can be led round an end: alike in their corners, and with
// room between them.
std::vector<IslandEdges> raised_strips(const RoadLayoutTemplate &section,
                                       const SectionEvaluation &evaluated) {
  std::vector<IslandEdges> found{};
  const auto carries_vehicles = [](const RoadLayoutStrip &strip) {
    return strip.function == StripFunction::kCarriageway ||
           strip.function == StripFunction::kShoulder;
  };
  std::size_t sample = 0;
  for (std::size_t index = 1; index + 1 < section.strips.size(); ++index) {
    sample += section.boundaries[index - 1].contour.size();
    const std::size_t near = section.boundaries[index].contour.size();
    const std::size_t far = section.boundaries[index + 1].contour.size();
    if (section.strips[index].function != StripFunction::kMedian ||
        !carries_vehicles(section.strips[index - 1]) ||
        !carries_vehicles(section.strips[index + 1]) || near != far || near < 2)
      continue;
    const IslandEdges edges{sample, sample + near + far - 1, near};
    const auto &at = evaluated.boundaries;
    const double radius_m =
        (at[edges.last].lateral_m - at[edges.first].lateral_m) * 0.5;
    const double near_m =
        at[edges.first + near - 1].lateral_m - at[edges.first].lateral_m;
    const double far_m =
        at[edges.last].lateral_m - at[edges.last - near + 1].lateral_m;
    if (at[edges.first + near - 1].height_m >
            at[edges.first].height_m + distance_epsilon &&
        at[edges.last - near + 1].height_m >
            at[edges.last].height_m + distance_epsilon &&
        radius_m > std::max(near_m, far_m) + distance_epsilon)
      found.push_back(edges);
  }
  return found;
}

double half_width_m(const DerivedIsland &island,
                    const SectionEvaluation &section) {
  return (section.boundaries[island.last_sample].lateral_m -
          section.boundaries[island.first_sample].lateral_m) *
         0.5;
}

} // namespace

Result<bool> place_islands(const SavedRoadGraph &graph,
                           const RoadSegment &segment,
                           const std::vector<ResolvedApproach> &approaches,
                           DerivedSegment &derived) {
  derived.islands.clear();
  const auto fail = [](const auto &result) {
    return Result<bool>::Fail(result.failure_category, result.error);
  };
  const Result<RoadLayoutTemplate> layout = internal::template_at(
      graph, segment, derived.surface_start_m, derived.length_m);
  const Result<SectionEvaluation> entry = internal::section_at(
      graph, segment, derived.surface_start_m, derived.length_m);
  const Result<SectionEvaluation> exit = internal::section_at(
      graph, segment, derived.surface_end_m, derived.length_m);
  if (!layout.ok) return fail(layout);
  if (!entry.ok) return fail(entry);
  if (!exit.ok) return fail(exit);

  // How far inside the surface an end has its tip. Nothing where the island
  // goes on.
  const auto tip_inside = [&](EndpointRole role) -> std::optional<double> {
    const auto approach = std::ranges::find(
        approaches, role,
        [](const ResolvedApproach &item) { return item.key.endpoint_role; });
    if (approach == approaches.end())
      return 0.0;
    if (approach->section_continues || approach->runs_through)
      return std::nullopt;
    double marks_m = 0.0;
    if (approach->stop_line_distance_m.has_value())
      marks_m = std::abs(*approach->stop_line_distance_m -
                         approach->gate_segment_distance_m);
    if (approach->crosswalk_distance_m.has_value())
      marks_m = std::max(marks_m, std::abs(*approach->crosswalk_distance_m -
                                           approach->gate_segment_distance_m) +
                                      approach->crosswalk_half_length_m);
    return marks_m + kClearOfMarksM;
  };
  const std::optional<double> at_start = tip_inside(EndpointRole::kStart);
  const std::optional<double> at_end = tip_inside(EndpointRole::kEnd);
  for (const IslandEdges &edges : raised_strips(layout.value, entry.value)) {
    DerivedIsland island{edges.first, edges.last, derived.surface_start_m,
                         derived.surface_end_m};
    island.closed_at_start = at_start.has_value();
    island.closed_at_end = at_end.has_value();
    if (at_start.has_value())
      island.from_m += *at_start + half_width_m(island, entry.value);
    if (at_end.has_value())
      island.to_m -= *at_end + half_width_m(island, exit.value);
    island.drawn = island.to_m - island.from_m > distance_epsilon;
    if (island.drawn) {
      derived.semantic_segment_distances_m.push_back(island.from_m);
      derived.semantic_segment_distances_m.push_back(island.to_m);
    } else {
      island.from_m = island.to_m = 0.0;
      island.closed_at_start = island.closed_at_end = false;
    }
    derived.islands.push_back(island);
  }
  return Result<bool>::Ok(true);
}

bool stands_at(const DerivedIsland &island, double distance_m) {
  return island.drawn && distance_m >= island.from_m - distance_epsilon &&
         distance_m <= island.to_m + distance_epsilon;
}

void level_island(const DerivedIsland &island, SectionEvaluation &section) {
  const SectionBoundarySample first = section.boundaries[island.first_sample];
  const SectionBoundarySample last = section.boundaries[island.last_sample];
  const double width_m = last.lateral_m - first.lateral_m;
  for (std::size_t index = island.first_sample; index <= island.last_sample;
       ++index) {
    SectionBoundarySample &sample = section.boundaries[index];
    sample.height_m = first.height_m + (last.height_m - first.height_m) *
                                           (sample.lateral_m - first.lateral_m) /
                                           width_m;
    sample.hard_edge = false;
    if (index < island.last_sample)
      section.surface_styles[index] =
          section.surface_styles[island.first_sample - 1];
  }
}

Result<std::vector<ResolvedSurfaceStrip>>
island_ends(const DerivedSegment &segment, const DerivedIsland &island) {
  using Out = Result<std::vector<ResolvedSurfaceStrip>>;
  std::vector<ResolvedSurfaceStrip> strips{};
  for (const bool at_end : {false, true}) {
    if (at_end ? !island.closed_at_end : !island.closed_at_start)
      continue;
    const double straight_m = at_end ? island.to_m : island.from_m;
    const SectionEvaluation *section = FindSectionAt(segment, straight_m);
    if (section == nullptr)
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road island has no section at its end");
    Out end = round_end(*section, island, at_end,
                        [&](double ahead_m, double lateral_m, double height_m) {
                          const Result<RoadFrame> frame = road_frame_at(
                              segment, straight_m + (at_end ? ahead_m : -ahead_m));
                          return frame.ok ? Result<Vec3d>::Ok(place_on_frame(
                                                frame.value, lateral_m, height_m))
                                          : Result<Vec3d>::Fail(
                                                frame.failure_category, frame.error);
                        });
    if (!end.ok)
      return end;
    strips.insert(strips.end(), std::make_move_iterator(end.value.begin()),
                  std::make_move_iterator(end.value.end()));
  }
  return Out::Ok(std::move(strips));
}

Result<std::vector<ResolvedSurfaceStrip>>
round_end(const SectionEvaluation &section, const DerivedIsland &island,
          bool at_end,
          const std::function<Result<Vec3d>(double, double, double)> &place) {
  using Out = Result<std::vector<ResolvedSurfaceStrip>>;
  std::vector<ResolvedSurfaceStrip> strips{};
  // Goes round from the side it keeps on its left hand to the other, so
  // that every face looks outward.
  const std::size_t points =
      (island.last_sample - island.first_sample + 1) / 2;
  const auto near = [&](std::size_t point) -> const SectionBoundarySample & {
    return section.boundaries[at_end ? island.first_sample + point
                                     : island.last_sample - point];
  };
  const auto far = [&](std::size_t point) -> const SectionBoundarySample & {
    return section.boundaries[at_end ? island.last_sample - point
                                     : island.first_sample + point];
  };
  const double middle_m = (near(0).lateral_m + far(0).lateral_m) * 0.5;
  const int half = std::max(
      3, static_cast<int>(std::ceil(half_width_m(island, section) *
                                    std::numbers::pi * 0.5 / kRoundStepM)));
  std::vector<std::vector<Vec3d>> rails(points);
  for (int step = 0; step <= half * 2; ++step) {
    const double turn = std::numbers::pi * 0.5 * step / half;
    const double share = (1.0 - std::cos(turn)) * 0.5;
    for (std::size_t point = 0; point < points; ++point) {
      const double near_m = near(point).lateral_m - middle_m;
      const double far_m = far(point).lateral_m - middle_m;
      const double lateral_m = middle_m + near_m + (far_m - near_m) * share;
      const double radius_m = std::abs(far_m - near_m) * 0.5;
      const double height_m =
          near(point).height_m +
          (far(point).height_m - near(point).height_m) * share;
      const Result<Vec3d> at =
          place(radius_m * std::sin(turn), lateral_m, height_m);
      if (!at.ok)
        return Out::Fail(at.failure_category, at.error);
      rails[point].push_back(at.value);
    }
  }
  for (std::size_t face = 0; face + 1 < points; ++face) {
    ResolvedSurfaceStrip strip{};
    strip.style = section.surface_styles[island.first_sample + face];
    strip.left = rails[face];
    strip.right = rails[face + 1];
    strips.push_back(std::move(strip));
  }
  ResolvedSurfaceStrip top{};
  top.style = section.surface_styles[island.first_sample + points - 1];
  top.left.assign(rails.back().begin(), rails.back().begin() + half + 1);
  top.right.assign(rails.back().rbegin(), rails.back().rbegin() + half + 1);
  strips.push_back(std::move(top));
  return Out::Ok(std::move(strips));
}

} // namespace city::road::generation
