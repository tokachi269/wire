#include "generation.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/junction.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>
#include <tuple>
#include <utility>

namespace city::road::generation {
namespace {

using internal::distance_epsilon;
using internal::flat;

constexpr double kThroughBendRad = std::numbers::pi / 4.0;
constexpr double kStraightRad = 1e-3;
constexpr int kBentSteps = 12;
constexpr double kClearOfMouthM = 0.5;
constexpr double kSamePlaceM = 1e-6;
constexpr double kLeastPartM2 = 1e-3;

ResolvedApproach *approach_of(ResolvedConnection &connection, const ApproachKey &key) {
  const auto found = std::ranges::find(connection.approaches, key, &ResolvedApproach::key);
  return found == connection.approaches.end() ? nullptr : &*found;
}

double bend_rad(Vec3d a, Vec3d b) {
  const Vec2d from = internal::normalize(flat(a));
  const Vec2d to = internal::normalize(flat(b));
  return std::acos(std::clamp(-internal::dot(from, to), -1.0, 1.0));
}

bool same_section(const SectionEvaluation &a, const SectionEvaluation &b, bool mirrored) {
  const std::size_t count = a.boundaries.size();
  if (count != b.boundaries.size() || a.surface_styles.size() != b.surface_styles.size())
    return false;
  for (std::size_t index = 0; index < count; ++index) {
    const SectionBoundarySample &one = a.boundaries[index];
    const SectionBoundarySample &other = b.boundaries[mirrored ? count - 1 - index : index];
    if (one.role != other.role ||
        std::abs(one.lateral_m - (mirrored ? -other.lateral_m : other.lateral_m)) > kSamePlaceM ||
        std::abs(one.height_m - other.height_m) > kSamePlaceM)
      return false;
  }
  for (std::size_t face = 0; face < a.surface_styles.size(); ++face) {
    if (a.surface_styles[face] !=
        b.surface_styles[mirrored ? a.surface_styles.size() - 1 - face : face])
      return false;
  }
  return true;
}

bool at_same_place(const Vec3d &a, const Vec3d &b) {
  return internal::magnitude(internal::subtract(flat(a), flat(b))) <= kSamePlaceM;
}

double area_m2(const std::vector<Vec3d> &round) {
  double twice = 0.0;
  for (std::size_t index = 0; index < round.size(); ++index)
    twice += internal::cross(internal::subtract(flat(round[index]), flat(round.front())),
                             internal::subtract(flat(round[(index + 1) % round.size()]), flat(round.front())));
  return twice * 0.5;
}

bool crosses(const Vec3d &a, const Vec3d &b, const Vec3d &c, const Vec3d &d) {
  if (at_same_place(a, c) || at_same_place(a, d) || at_same_place(b, c) || at_same_place(b, d))
    return false;
  const auto turn = [](const Vec3d &from, const Vec3d &to, const Vec3d &point) {
    return internal::cross(internal::subtract(flat(to), flat(from)), internal::subtract(flat(point), flat(from)));
  };
  return turn(a, b, c) * turn(a, b, d) <= 0.0 && turn(c, d, a) * turn(c, d, b) <= 0.0;
}

bool leaves(const std::vector<Vec3d> &line, const std::vector<Vec3d> &round) {
  for (std::size_t step = 1; step < line.size(); ++step) {
    for (std::size_t index = 0; index < round.size(); ++index) {
      if (crosses(line[step - 1], line[step], round[index], round[(index + 1) % round.size()]))
        return true;
    }
  }
  return false;
}

// Cuts the surface along a line whose ends are both corners of one of its parts.
// Beside a bend the line may stray over a corner's kerb, and then cuts nothing.
void cut_along(std::vector<ResolvedSurfaceRegion> &regions, const std::vector<Vec3d> &line) {
  for (std::size_t index = 0; index < regions.size(); ++index) {
    const std::vector<Vec3d> &round = regions[index].perimeter;
    const auto corner = [&round](const Vec3d &at) {
      return static_cast<std::size_t>(
          std::ranges::find_if(round, [&at](const Vec3d &point) { return at_same_place(point, at); }) -
          round.begin());
    };
    const std::size_t first = corner(line.front());
    const std::size_t last = corner(line.back());
    if (first == round.size() || last == round.size() || first == last)
      continue;
    const auto along = [&round](std::size_t from, std::size_t to) {
      std::vector<Vec3d> points{round[from]};
      while (from != to) {
        from = (from + 1) % round.size();
        points.push_back(round[from]);
      }
      return points;
    };
    std::vector<Vec3d> ahead = along(first, last);
    std::vector<Vec3d> behind = along(last, first);
    ahead.insert(ahead.end(), line.rbegin() + 1, line.rend() - 1);
    behind.insert(behind.end(), line.begin() + 1, line.end() - 1);
    // The line may run along the edge of the surface itself.
    if (area_m2(ahead) <= kLeastPartM2 || area_m2(behind) <= kLeastPartM2 || leaves(line, round))
      continue;
    regions[index].perimeter = std::move(ahead);
    regions.push_back({regions[index].style, std::move(behind)});
    return;
  }
}

struct Mouth {
  const ConnectionGate *gate = nullptr;
  const SectionEvaluation *section = nullptr;
  const DerivedSegment *segment = nullptr;

  [[nodiscard]] bool at_end() const { return gate->approach.endpoint_role == EndpointRole::kEnd; }
  [[nodiscard]] bool reached_by(const DerivedIsland &island) const {
    return island.drawn && !(at_end() ? island.closed_at_end : island.closed_at_start);
  }
};

} // namespace

std::vector<Vec3d> across_node(const ConnectionGate &from, double from_lateral_m, double from_height_m,
                               const ConnectionGate &to, double to_lateral_m, double to_height_m) {
  const Vec3d start = internal::gate_point_at(from, from_lateral_m, from_height_m);
  const Vec3d end = internal::gate_point_at(to, to_lateral_m, to_height_m);
  if (bend_rad(from.tangent, to.tangent) <= kStraightRad)
    return {start, end};
  const double control_m = internal::magnitude(internal::subtract(flat(end), flat(start))) / 3.0;
  const Vec2d leaving = internal::add(
      flat(start), internal::scale(internal::normalize(flat(from.tangent)), -control_m));
  const Vec2d entering =
      internal::add(flat(end), internal::scale(internal::normalize(flat(to.tangent)), -control_m));
  std::vector<Vec3d> points{start};
  for (int step = 1; step < kBentSteps; ++step) {
    const double t = static_cast<double>(step) / kBentSteps;
    const double u = 1.0 - t;
    const auto mix = [&](double a, double b, double c, double d) {
      return a * u * u * u + b * 3.0 * u * u * t + c * 3.0 * u * t * t + d * t * t * t;
    };
    points.push_back({mix(start.x, leaving.x, entering.x, end.x),
                      mix(start.y, leaving.y, entering.y, end.y), start.z + (end.z - start.z) * t});
  }
  points.push_back(end);
  return points;
}

Result<bool> resolve_through_roads(const SavedRoadGraph &graph, const SegmentIndex &segments,
                                   std::vector<ResolvedConnection> &connections) {
  for (ResolvedConnection &connection : connections) {
    connection.through.reset();
    if (connection.kind != NodeConnectionKind::kJunction)
      continue;
    const NodeConnectionPolicyOverride *asked = internal::find_policy_override(graph, connection.node_id);
    const auto asks_for = [asked](NodeConnectionPolicy policy) {
      return asked != nullptr && asked->policy == policy;
    };
    std::vector<ResolvedApproach *> passing{};
    std::vector<ResolvedApproach *> local{};
    for (const ApproachKey &key : connection.ordered_approaches) {
      ResolvedApproach *approach = approach_of(connection, key);
      const RoadLayoutTemplate *layout =
          approach == nullptr ? nullptr
                              : internal::find_template(graph, approach->endpoint_template_id);
      if (layout == nullptr)
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "junction approach has no section");
      approach->runs_through = false;
      if (layout->road_class != RoadClass::kLocal)
        passing.push_back(approach);
      else
        local.push_back(approach);
    }
    if (connection.ordered_approaches.size() < 3 || asks_for(NodeConnectionPolicy::kAllStop))
      continue;
    const bool chosen = asks_for(NodeConnectionPolicy::kOneRoadPasses);
    if (passing.size() != 2 && !chosen)
      continue;
    std::vector<ResolvedApproach *> candidates = passing;
    if (chosen)
      candidates.insert(candidates.end(), local.begin(), local.end());
    std::vector<SectionEvaluation> sections{};
    for (const ResolvedApproach *approach : candidates) {
      const RoadSegment *segment = graph.segments.find(approach->key.segment_id);
      const DerivedSegment *shape = segments.find(approach->key.segment_id);
      if (segment == nullptr || shape == nullptr)
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "junction approach is missing");
      Result<SectionEvaluation> section = internal::section_at(
          graph, *segment, approach->gate_segment_distance_m, shape->length_m);
      if (!section.ok)
        return Result<bool>::Fail(section.failure_category, section.error);
      sections.push_back(std::move(section.value));
    }
    const auto picked = [&graph](const ResolvedApproach &approach) {
      const ApproachGeometryOverride *override = internal::find_approach_override(graph, approach.key);
      return override != nullptr && override->passes;
    };
    std::optional<std::tuple<bool, bool, double>> best{};
    for (std::size_t first = 0; first < candidates.size(); ++first) {
      for (std::size_t second = first + 1; second < candidates.size(); ++second) {
        const ResolvedApproach &a = *candidates[first];
        const ResolvedApproach &b = *candidates[second];
        const double bend = bend_rad(a.tangent, b.tangent);
        const bool mirrored = a.key.endpoint_role == b.key.endpoint_role;
        const std::tuple rank{chosen && !picked(a) && !picked(b), second >= passing.size(), bend};
        if (bend > kThroughBendRad || (best.has_value() && *best <= rank) ||
            !same_section(sections[first], sections[second], mirrored))
          continue;
        best = rank;
        connection.through = ThroughRoad{a.key, b.key, mirrored, {}};
      }
    }
    if (!connection.through.has_value())
      continue;
    for (const ApproachKey &key : {connection.through->from, connection.through->to})
      approach_of(connection, key)->runs_through = true;
  }
  return Result<bool>::Ok(true);
}

Result<bool> run_through(ThroughRoad &through, const std::vector<ConnectionGate> &gates,
                         const SegmentIndex &segments, std::vector<ResolvedSurfaceRegion> &regions) {
  const auto mouth_of = [&](const ApproachKey &key) {
    const auto gate = std::ranges::find(gates, key, &ConnectionGate::approach);
    const DerivedSegment *segment = segments.find(key.segment_id);
    if (gate == gates.end() || segment == nullptr)
      return Mouth{};
    const auto section = std::ranges::min_element(segment->sections, {}, [&](const SectionEvaluation &item) {
      return std::abs(item.segment_distance_m -
                      (key.endpoint_role == EndpointRole::kEnd ? segment->surface_end_m
                                                               : segment->surface_start_m));
    });
    return Mouth{&*gate, &*section, segment};
  };
  Mouth from = mouth_of(through.from);
  Mouth to = mouth_of(through.to);
  if (from.gate == nullptr || to.gate == nullptr)
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "a road through a junction is missing");
  const std::size_t count = from.section->boundaries.size();
  const auto opposite = [&](std::size_t sample) { return through.mirrored ? count - 1 - sample : sample; };
  const std::vector<DerivedIsland> &islands = from.segment->islands;

  SectionEvaluation level = *from.section;
  for (const DerivedIsland &island : islands)
    level_island(island, level);
  std::vector<std::pair<double, double>> lines{};
  const auto paved = internal::find_paved_span(level.surface_styles);
  if (!paved.has_value())
    return Result<bool>::Ok(true);
  for (std::size_t sample = paved->first + 1; sample <= paved->last; ++sample) {
    if (std::ranges::none_of(islands, [sample](const DerivedIsland &island) {
          return sample > island.first_sample && sample < island.last_sample;
        }))
      lines.emplace_back(level.boundaries[sample].lateral_m, level.boundaries[sample].height_m);
  }
  if (const auto face = internal::crown_face(level.boundaries, level.surface_styles)) {
    const internal::LaneSectionPosition top = internal::crown_point(level.boundaries, level.surface_styles, *face);
    lines.emplace_back(top.lateral_m, top.height_m);
  }
  std::ranges::sort(lines);
  // The two sections agree but for where a widened road before them put the whole.
  const double moved_m = to.section->boundaries[opposite(0)].lateral_m * (through.mirrored ? -1.0 : 1.0) -
                         from.section->boundaries.front().lateral_m;
  for (const auto &[lateral_m, height_m] : lines)
    cut_along(regions, across_node(*from.gate, lateral_m, height_m, *to.gate,
                                   (lateral_m + moved_m) * (through.mirrored ? -1.0 : 1.0), height_m));

  for (std::size_t index = 0; index < islands.size(); ++index) {
    const std::vector<DerivedIsland> &others = to.segment->islands;
    if (others.size() != islands.size())
      break;
    const DerivedIsland *near = &islands[index];
    const DerivedIsland *far = &others[through.mirrored ? others.size() - 1 - index : index];
    Mouth start = from;
    Mouth end = to;
    if (!start.reached_by(*near)) {
      std::swap(near, far);
      std::swap(start, end);
    }
    if (!start.reached_by(*near))
      continue;
    const std::vector<SectionBoundarySample> &samples = start.section->boundaries;
    const auto rail = [&](const SectionBoundarySample &sample) {
      const std::size_t at = static_cast<std::size_t>(&sample - samples.data());
      return across_node(*start.gate, sample.lateral_m, sample.height_m, *end.gate,
                         end.section->boundaries[opposite(at)].lateral_m, sample.height_m);
    };
    const auto length_of = [](const std::vector<Vec3d> &points) {
      double length_m = 0.0;
      for (std::size_t point = 1; point < points.size(); ++point)
        length_m += internal::magnitude(internal::subtract(flat(points[point]), flat(points[point - 1])));
      return length_m;
    };
    const double half_m = (samples[near->last_sample].lateral_m - samples[near->first_sample].lateral_m) * 0.5;
    const bool goes_on = end.reached_by(*far);
    const double across_m = length_of(rail(samples[near->first_sample]));
    const double straight_m = goes_on ? across_m : std::max(0.0, across_m - kClearOfMouthM - half_m);
    const auto point_at = [&](double share, const std::vector<Vec3d> &points) {
      const double place = std::clamp(share, 0.0, 1.0) * static_cast<double>(points.size() - 1);
      const std::size_t step = std::min(static_cast<std::size_t>(place), points.size() - 2);
      const double t = place - static_cast<double>(step);
      const auto mix = [t](double a, double b) { return a + (b - a) * t; };
      return Vec3d{mix(points[step].x, points[step + 1].x), mix(points[step].y, points[step + 1].y),
                   mix(points[step].z, points[step + 1].z)};
    };
    if (straight_m > distance_epsilon) {
      const double share = straight_m / across_m;
      std::vector<std::vector<Vec3d>> rails{};
      for (std::size_t sample = near->first_sample; sample <= near->last_sample; ++sample) {
        const std::vector<Vec3d> whole = rail(samples[sample]);
        std::vector<Vec3d> &kept = rails.emplace_back();
        for (std::size_t point = 0; point < whole.size(); ++point) {
          const double at = static_cast<double>(point) / static_cast<double>(whole.size() - 1);
          if (at >= share)
            break;
          kept.push_back(whole[point]);
        }
        kept.push_back(point_at(share, whole));
      }
      for (std::size_t face = 0; face + 1 < rails.size(); ++face) {
        const std::size_t at = start.at_end() ? face : rails.size() - 2 - face;
        ResolvedSurfaceStrip strip{};
        strip.style = start.section->surface_styles[near->first_sample + at];
        strip.left = rails[start.at_end() ? at : at + 1];
        strip.right = rails[start.at_end() ? at + 1 : at];
        through.island_strips.push_back(std::move(strip));
      }
    }
    if (goes_on)
      continue;
    const Result<std::vector<ResolvedSurfaceStrip>> round = round_end(
        *start.section, *near, start.at_end(), [&](double ahead_m, double lateral_m, double height_m) {
          const double middle_m = lateral_m - samples[near->first_sample].lateral_m;
          const SectionBoundarySample &first = end.section->boundaries[opposite(near->first_sample)];
          return Result<Vec3d>::Ok(point_at((straight_m + ahead_m) / across_m,
                                            across_node(*start.gate, lateral_m, height_m, *end.gate,
                                                        first.lateral_m + (through.mirrored ? -middle_m : middle_m),
                                                        height_m)));
        });
    if (!round.ok)
      return Result<bool>::Fail(round.failure_category, round.error);
    through.island_strips.insert(through.island_strips.end(), round.value.begin(), round.value.end());
  }
  return Result<bool>::Ok(true);
}

} // namespace city::road::generation
