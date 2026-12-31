#include "generation.hpp"

#include "chance.hpp"
#include "figures.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <string>
#include <vector>

namespace city::road::generation {
namespace {

using internal::add;
using internal::find_template;
using internal::find_transition;
using internal::scale;
using internal::distance_epsilon;
using internal::tangent_at;

constexpr double kMarkingElevationM = 0.025;
constexpr double kLeastStopLineBeforeCrosswalkM = 0.3;
constexpr std::size_t kSignalledApproaches = 3;
constexpr double kThroughRoadBendRad = std::numbers::pi / 4.0;
constexpr double kStraighterByRad = std::numbers::pi / 36.0;
// No boundary line is emitted where an adjacent strip is at most this wide.
// This is the single decision value for degenerate runs.
constexpr double kDegenerateStripWidthM = 0.05;
// docs/road/architecture.md says how much traffic each width stands for.
constexpr double kStreetWithTrafficM = 3.0;
constexpr double kCarsPassEachOtherM = 4.0;
constexpr double kSmallLetters = 0.7;
constexpr double kFirstDiamondM = 30.0;
constexpr double kSecondDiamondM = 45.0;
constexpr double kLargestPaintM = 0.4;

enum class Painted : std::uint64_t { kLettersFrom = 2, kWhichSide = 4, kCrossingSize = 6 };

double painted_chance(std::uint64_t id, Painted what, std::uint64_t which = 0) {
  return chance_of(id, {static_cast<std::uint64_t>(what), which});
}

bool suppressed(const SavedRoadGraph &graph, const AutoMarkingKey &key) {
  const AutoMarkingOverride *found = graph.auto_marking_overrides.find(key);
  return found != nullptr && found->suppressed;
}

double surface_height(const std::vector<SectionBoundarySample> &boundaries,
                      double lateral_m) {
  if (boundaries.empty())
    return 0.0;
  if (lateral_m <= boundaries.front().lateral_m) {
    return boundaries.front().height_m;
  }
  for (std::size_t index = 1; index < boundaries.size(); ++index) {
    const SectionBoundarySample &a = boundaries[index - 1];
    const SectionBoundarySample &b = boundaries[index];
    if (lateral_m > b.lateral_m)
      continue;
    const double width = b.lateral_m - a.lateral_m;
    const double t =
        width <= distance_epsilon ? 0.0 : (lateral_m - a.lateral_m) / width;
    return a.height_m + (b.height_m - a.height_m) * t;
  }
  return boundaries.back().height_m;
}

Result<Vec3d> segment_point(const DerivedSegment &segment,
                            double segment_distance_m,
                            double lateral_m) {
  const Result<RoadFrame> frame = road_frame_at(segment, segment_distance_m);
  const SectionEvaluation *section =
      FindSectionAt(segment, segment_distance_m);
  if (!frame.ok || section == nullptr) {
    return Result<Vec3d>::Fail(CommitFailureCategory::kInternalError,
                               "marking segment point is missing");
  }
  return Result<Vec3d>::Ok(place_on_frame(
      frame.value, lateral_m,
      surface_height(section->boundaries, lateral_m) + kMarkingElevationM));
}

Vec3d gate_point(const ConnectionGate &gate, double longitudinal_m,
                 double lateral_m) {
  const double world_lateral_m =
      gate.approach.endpoint_role == EndpointRole::kEnd ? -lateral_m
                                                        : lateral_m;
  const double height =
      surface_height(gate.boundaries, lateral_m) + kMarkingElevationM;
  return Vec3d{
      gate.position.x + gate.tangent.x * longitudinal_m +
          gate.lateral.x * world_lateral_m + gate.normal.x * height,
      gate.position.y + gate.tangent.y * longitudinal_m +
          gate.lateral.y * world_lateral_m + gate.normal.y * height,
      gate.position.z + gate.tangent.z * longitudinal_m +
          gate.lateral.z * world_lateral_m + gate.normal.z * height,
  };
}

Result<std::vector<Vec3d>> cross_section_line(const DerivedSegment &segment,
                                              double segment_distance_m,
                                              const SectionEvaluation &section,
                                              double left_lateral_m,
                                              double right_lateral_m,
                                              const std::vector<double> &also_at) {
  using Out = Result<std::vector<Vec3d>>;
  std::vector<double> laterals{left_lateral_m, right_lateral_m};
  for (const double lateral_m : also_at) {
    if (lateral_m > left_lateral_m && lateral_m < right_lateral_m)
      laterals.push_back(lateral_m);
  }
  for (const SectionBoundarySample &boundary : section.boundaries) {
    if (boundary.lateral_m > left_lateral_m &&
        boundary.lateral_m < right_lateral_m)
      laterals.push_back(boundary.lateral_m);
  }
  internal::sort_unique_distances(laterals);
  std::vector<Vec3d> points{};
  points.reserve(laterals.size());
  for (const double lateral_m : laterals) {
    const Result<Vec3d> point =
        segment_point(segment, segment_distance_m, lateral_m);
    if (!point.ok)
      return Out::Fail(point.failure_category, point.error);
    points.push_back(point.value);
  }
  return Out::Ok(std::move(points));
}

MarkingRole role_from_boundary(BoundaryRole role,
                               const AutoMarkingPolicy &policy) {
  if (policy.role != MarkingRole::kLaneSeparator)
    return policy.role;
  if (role == BoundaryRole::kLaneDivider)
    return MarkingRole::kLaneSeparator;
  return MarkingRole::kCarriagewayEdge;
}

struct line_run {
  MarkingStyleId style_id{};
  LinePaint paint{};
  std::vector<Vec3d> points{};
  std::vector<double> along_m{};
};

struct line_track {
  MarkingRole role = MarkingRole::kLaneSeparator;
  line_run active{};
  std::vector<line_run> completed_runs{};
};

void finish_run(line_track &track) {
  if (track.active.points.size() >= 2) {
    track.completed_runs.push_back(track.active);
  }
  track.active.points.clear();
  track.active.along_m.clear();
}

const SectionBoundarySample *find_gate_boundary(const ConnectionGate &gate,
                                                std::uint64_t boundary_id) {
  const SectionBoundarySample *match = nullptr;
  for (const SectionBoundarySample &boundary : gate.boundaries) {
    if (boundary.boundary_id != boundary_id)
      continue;
    if (match != nullptr)
      return nullptr;
    match = &boundary;
  }
  return match;
}

const ResolvedApproach *
find_connection_approach(const ResolvedConnection &connection,
                         const ApproachKey &key) {
  const auto found =
      std::find_if(connection.approaches.begin(), connection.approaches.end(),
                   [&key](const ResolvedApproach &approach) {
                     return approach.key == key;
                   });
  return found == connection.approaches.end() ? nullptr : &*found;
}

std::vector<const SectionBoundarySample *>
find_marked_gate_boundaries(const ConnectionGate &gate,
                            std::uint64_t boundary_id) {
  std::vector<const SectionBoundarySample *> matches{};
  for (const SectionBoundarySample &boundary : gate.boundaries) {
    if (boundary.boundary_id == boundary_id && boundary.marking.enabled)
      matches.push_back(&boundary);
  }
  return matches;
}

bool has_role(const RoadLayoutTemplate &layout, MarkingRole role) {
  return std::ranges::any_of(layout.boundaries, [role](const auto &boundary) {
    return boundary.marking.enabled && boundary.marking.role == role;
  });
}

bool has_median(const RoadLayoutTemplate &layout) {
  return std::ranges::any_of(layout.strips, [](const RoadLayoutStrip &strip) { return strip.function == StripFunction::kMedian; });
}

struct approach_marks {
  bool stop_line = false;
  bool crosswalk = false;
  bool signalled = false;
  bool gives_way = false;
};

double carriageway_width_m(const RoadLayoutTemplate &layout) {
  double width_m = 0.0;
  for (const RoadLayoutStrip &strip : layout.strips)
    width_m += strip.function == StripFunction::kCarriageway ? strip.width_m : 0.0;
  return width_m;
}

// The bend a vehicle takes going straight on from one approach to the other.
double through_bend_rad(const ResolvedApproach &a, const ResolvedApproach &b) {
  const Vec2d from = internal::normalize({a.tangent.x, a.tangent.y});
  const Vec2d to = internal::normalize({b.tangent.x, b.tangent.y});
  return std::acos(std::clamp(-internal::dot(from, to), -1.0, 1.0));
}

// Approaches are in angular order, as are the returned marks.
std::vector<approach_marks>
decide_approach_marks(const std::vector<const ResolvedApproach *> &approaches,
                      const std::vector<const RoadLayoutTemplate *> &sections,
                      RoadNodeId node, std::optional<NodeConnectionPolicy> asked) {
  std::vector<approach_marks> marks(approaches.size());
  const auto local = [&sections](std::size_t index) {
    return sections[index]->road_class == RoadClass::kLocal;
  };
  const auto at_least = [&sections](std::size_t index, double width_m) {
    return carriageway_width_m(*sections[index]) >= width_m - distance_epsilon;
  };
  const bool all_stop = asked == NodeConnectionPolicy::kAllStop && approaches.size() >= 3;
  std::size_t local_count = 0;
  for (std::size_t index = 0; index < approaches.size(); ++index)
    local_count += local(index) ? 1 : 0;
  if (all_stop) {
    for (std::size_t index = 0; index < approaches.size(); ++index)
      marks[index] = {true, !local(index) || local_count == approaches.size()};
    return marks;
  }
  if (std::ranges::any_of(approaches, &ResolvedApproach::runs_through)) {
    std::size_t streets = 0;
    bool wide_street = false;
    for (std::size_t index = 0; index < approaches.size(); ++index) {
      marks[index].gives_way = !approaches[index]->runs_through;
      marks[index].stop_line = marks[index].gives_way &&
                               (asked == NodeConnectionPolicy::kOneRoadPasses || !local(index) || at_least(index, kStreetWithTrafficM));
      if (!marks[index].gives_way)
        continue;
      streets += at_least(index, kStreetWithTrafficM) ? 1 : 0;
      wide_street |= at_least(index, kCarsPassEachOtherM);
    }
    const auto takes_one = [&](std::size_t index) {
      return approaches[index]->runs_through && sections[index]->road_class == RoadClass::kCollector &&
             !has_median(*sections[index]);
    };
    if (streets >= 2 || wide_street) {
      std::size_t skipped = painted_chance(node, Painted::kWhichSide) < 0.5 ? 0 : 1;
      for (std::size_t index = 0; index < approaches.size(); ++index) {
        if (!takes_one(index) || skipped-- > 0)
          continue;
        marks[index].stop_line = marks[index].crosswalk = true;
        break;
      }
    }
    return marks;
  }
  if (local_count < approaches.size()) {
    const bool signalled =
        approaches.size() - local_count >= kSignalledApproaches;
    for (std::size_t index = 0; index < approaches.size(); ++index) {
      marks[index].gives_way = !signalled && local(index);
      marks[index].stop_line = signalled || (local(index) && at_least(index, kStreetWithTrafficM));
      marks[index].crosswalk = signalled && !local(index);
      marks[index].signalled = signalled;
    }
    return marks;
  }
  if (approaches.size() == 3) {
    std::size_t stem = 0;
    double straightest = std::numeric_limits<double>::infinity();
    double next_straightest = straightest;
    for (std::size_t index = 0; index < 3; ++index) {
      const double bend = through_bend_rad(*approaches[(index + 1) % 3],
                                           *approaches[(index + 2) % 3]);
      if (bend < straightest) {
        next_straightest = straightest;
        straightest = bend;
        stem = index;
      } else {
        next_straightest = std::min(next_straightest, bend);
      }
    }
    marks[stem].gives_way = straightest <= kThroughRoadBendRad &&
                            next_straightest - straightest >= kStraighterByRad;
  } else if (approaches.size() == 4) {
    const auto road_width = [&sections](std::size_t index) {
      return std::max(internal::layout_width_m(*sections[index]),
                      internal::layout_width_m(*sections[index + 2]));
    };
    const double difference = road_width(0) - road_width(1);
    if (std::abs(difference) > distance_epsilon) {
      const std::size_t narrow = difference < 0.0 ? 0 : 1;
      const std::size_t wide = 1 - narrow;
      const bool busy = at_least(wide, kCarsPassEachOtherM) || at_least(wide + 2, kCarsPassEachOtherM);
      for (const std::size_t index : {narrow, narrow + 2}) {
        marks[index].gives_way = true;
        marks[index].stop_line = busy && at_least(index, kStreetWithTrafficM);
      }
    }
  }
  return marks;
}

// Named lines run on past the stop line to meet what they were joined to.
bool is_joined_at_gate(const SavedRoadGraph &graph, const ApproachKey &approach,
                       std::uint64_t boundary_id, MarkingRole role) {
  const JunctionMarkingEndpoint line{approach, boundary_id, role};
  const BoundaryEndpointKey boundary{approach.segment_id, boundary_id,
                                     approach.endpoint_role};
  return std::ranges::any_of(
             graph.junction_marking_overrides.referring(approach.segment_id),
             [&line](const JunctionMarkingOverride *value) {
               return value->action ==
                          JunctionMarkingAction::kConnectToApproach &&
                      (value->source == line || value->target == line);
             }) ||
         std::ranges::any_of(
             graph.boundary_continuations.referring(approach.segment_id),
             [&boundary](const BoundaryContinuation *value) {
               return value->source == boundary || value->target == boundary;
             });
}

// The edge of the carriageway on the side of the next approach round the node,
// or of the one before.
const BoundaryProfile *edge_facing(const RoadLayoutTemplate &layout,
                                   EndpointRole endpoint_role, bool next) {
  const auto carries_cars = [](const RoadLayoutStrip &strip) {
    return strip.function == StripFunction::kCarriageway;
  };
  const auto &strips = layout.strips;
  if (layout.boundaries.size() != strips.size() + 1)
    return nullptr;
  if ((endpoint_role == EndpointRole::kEnd) == next) {
    const auto first = std::ranges::find_if(strips, carries_cars);
    return first == strips.end()
               ? nullptr
               : &layout.boundaries[static_cast<std::size_t>(first - strips.begin())];
  }
  const auto last = std::find_if(strips.rbegin(), strips.rend(), carries_cars);
  return last == strips.rend()
             ? nullptr
             : &layout.boundaries[static_cast<std::size_t>(last.base() - strips.begin())];
}

std::vector<std::uint64_t>
edges_without_a_corner_line(const SavedRoadGraph &graph,
                            const std::vector<ApproachKey> &round,
                            const std::vector<const RoadLayoutTemplate *> &layouts,
                            std::size_t index) {
  std::vector<std::uint64_t> ending{};
  for (const bool next : {false, true}) {
    const std::size_t beside =
        (index + (next ? 1 : round.size() - 1)) % round.size();
    const BoundaryProfile *own =
        edge_facing(*layouts[index], round[index].endpoint_role, next);
    const BoundaryProfile *met =
        edge_facing(*layouts[beside], round[beside].endpoint_role, !next);
    if (own == nullptr || (met != nullptr && met->marking.enabled) ||
        is_joined_at_gate(graph, round[index], own->boundary_id,
                          role_from_boundary(own->role, own->marking)))
      continue;
    ending.push_back(own->boundary_id);
  }
  return ending;
}

struct lateral_extent {
  double left_m = 0.0;
  double right_m = 0.0;
};

constexpr double kCarWidthM = 1.8;

lateral_extent carriageway_extent(const SectionEvaluation &section) {
  lateral_extent extent{std::numeric_limits<double>::infinity(),
                        -std::numeric_limits<double>::infinity()};
  for (const SectionBoundarySample &boundary : section.boundaries) {
    if (boundary.carriageway_side == 0.0)
      continue;
    extent.left_m = std::min(extent.left_m, boundary.lateral_m);
    extent.right_m = std::max(extent.right_m, boundary.lateral_m);
  }
  return extent;
}

// The edge the entering lanes run along, or the traffic's left where they are
// as near to both.
RoadSide stopping_side(const RoadLayoutTemplate &layout,
                       EndpointRole endpoint_role) {
  const LaneTravelDirection entering =
      endpoint_role == EndpointRole::kEnd ? LaneTravelDirection::kAlongSegment
                                          : LaneTravelDirection::kAgainstSegment;
  // Lanes between the entering ones and either edge. Strips run from the right.
  std::size_t to_right = 0;
  std::size_t to_left = 0;
  bool seen = false;
  for (const RoadLayoutStrip &strip : layout.strips) {
    std::vector<const LaneBand *> lanes{};
    for (const LaneBand &lane : layout.lane_bands) {
      if (lane.surface_strip_id == strip.id)
        lanes.push_back(&lane);
    }
    std::ranges::sort(lanes, {}, &LaneBand::lateral_start_m);
    for (const LaneBand *lane : lanes) {
      if (lane->direction == entering) {
        seen = true;
        to_left = 0;
      } else {
        ++to_left;
        to_right += seen ? 0 : 1;
      }
    }
  }
  if (!seen || to_right == to_left)
    return endpoint_role == EndpointRole::kEnd ? RoadSide::kLeft
                                               : RoadSide::kRight;
  return to_right < to_left ? RoadSide::kRight : RoadSide::kLeft;
}

// docs/road/operation_semantics.md has the table.
lateral_extent stopping_extent(const RoadLayoutTemplate &layout,
                               const SectionEvaluation &section,
                               EndpointRole endpoint_role) {
  const bool separated = std::any_of(
      section.boundaries.begin(), section.boundaries.end(),
      [](const SectionBoundarySample &boundary) {
        return boundary.role == BoundaryRole::kMedianEdge ||
               (boundary.marking.enabled &&
                boundary.marking.role == MarkingRole::kCenterLine);
      });
  const LaneTravelDirection entering =
      endpoint_role == EndpointRole::kEnd ? LaneTravelDirection::kAlongSegment
                                          : LaneTravelDirection::kAgainstSegment;
  if (!separated) {
    lateral_extent extent = carriageway_extent(section);
    const auto enters = [entering](const LaneBand &lane) { return lane.direction == entering; };
    if (std::ranges::all_of(layout.lane_bands, enters) || std::ranges::none_of(layout.lane_bands, enters))
      return extent;
    const double width_m = extent.right_m - extent.left_m;
    const double length_m = std::min(width_m, std::max(0.5 * width_m, kCarWidthM));
    if (stopping_side(layout, endpoint_role) == RoadSide::kLeft)
      extent.left_m = extent.right_m - length_m;
    else
      extent.right_m = extent.left_m + length_m;
    return extent;
  }
  lateral_extent extent{std::numeric_limits<double>::infinity(),
                        -std::numeric_limits<double>::infinity()};
  for (const LaneBand &lane : layout.lane_bands) {
    if (lane.direction != entering)
      continue;
    lateral_extent strip{-std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::infinity()};
    for (const SectionBoundarySample &boundary : section.boundaries) {
      if (boundary.right_strip_id == lane.surface_strip_id)
        strip.left_m = std::max(strip.left_m, boundary.lateral_m);
      if (boundary.left_strip_id == lane.surface_strip_id)
        strip.right_m = std::min(strip.right_m, boundary.lateral_m);
    }
    extent.left_m = std::min(extent.left_m, strip.left_m);
    extent.right_m = std::max(extent.right_m, strip.right_m);
  }
  return extent;
}

// Segment lines follow the boundary of the same ID. A line begins where the
// boundary appears and ends where it disappears; runs where the neighbouring
// lane has collapsed carry no line at all.
Result<bool>
derive_segment_lines(const SavedRoadGraph &graph, const DerivedSegment &segment,
                     const std::vector<ResolvedApproach> &approaches,
                     std::vector<DerivedMarking> &markings) {
  std::vector<const ResolvedApproach *> marked{};
  for (const ResolvedApproach &approach : approaches) {
    if (approach.stop_line_distance_m.has_value() ||
        approach.crosswalk_distance_m.has_value())
      marked.push_back(&approach);
  }
  const bool between_near_junctions =
      std::ranges::any_of(approaches, &ResolvedApproach::nearly_touches_next);
  const auto past_stop_line = [&](double distance_m, std::uint64_t boundary_id,
                                  MarkingRole role) {
    if (role != MarkingRole::kCenterLine && role != MarkingRole::kLaneSeparator)
      return false;
    if (between_near_junctions)
      return true;
    return std::any_of(
        marked.begin(), marked.end(), [&](const ResolvedApproach *approach) {
          const double from_gate =
              std::abs(distance_m - approach->gate_segment_distance_m);
          const double line_end =
              approach->stop_line_distance_m.has_value()
                  ? std::abs(*approach->stop_line_distance_m -
                             approach->gate_segment_distance_m)
                  : std::abs(*approach->crosswalk_distance_m -
                             approach->gate_segment_distance_m) +
                        approach->crosswalk_half_length_m;
          return from_gate < line_end - distance_epsilon &&
                 !is_joined_at_gate(graph, approach->key, boundary_id, role);
        });
  };
  const auto goes_on_at = [&approaches](double distance_m) {
    return std::ranges::any_of(approaches, [distance_m](const ResolvedApproach &approach) {
      return (approach.runs_through || approach.section_continues) &&
             std::abs(distance_m - approach.gate_segment_distance_m) < distance_epsilon;
    });
  };
  const auto on_a_crosswalk = [&marked](double distance_m) {
    return std::ranges::any_of(marked, [distance_m](const ResolvedApproach *approach) {
      return approach->crosswalk_distance_m.has_value() &&
             std::abs(distance_m - *approach->crosswalk_distance_m) <
                 approach->crosswalk_half_length_m - distance_epsilon;
    });
  };
  const auto past_the_last_crosswalk = [&marked](double distance_m, std::uint64_t boundary_id) {
    return std::ranges::any_of(marked, [&](const ResolvedApproach *approach) {
      return approach->crosswalk_distance_m.has_value() &&
             std::ranges::find(approach->edges_end_at_crosswalk, boundary_id) !=
                 approach->edges_end_at_crosswalk.end() &&
             std::abs(distance_m - approach->gate_segment_distance_m) <
                 std::abs(*approach->crosswalk_distance_m - approach->gate_segment_distance_m) +
                     approach->crosswalk_half_length_m - distance_epsilon;
    });
  };
  std::map<std::pair<std::uint64_t, MarkingRole>, line_track> tracks{};
  std::optional<double> before_m{};
  for (const double distance : segment.surface_segment_distances_m) {
    // A straight road may have no point between the two sides of a crosswalk.
    if (before_m.has_value() && on_a_crosswalk(0.5 * (*before_m + distance))) {
      for (auto &[group, track] : tracks) {
        if (group.second == MarkingRole::kCarriagewayEdge)
          finish_run(track);
      }
    }
    before_m = distance;
    const SectionEvaluation *section = FindSectionAt(segment, distance);
    if (section == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "marking section sample is missing");
    }
    std::set<std::pair<std::uint64_t, MarkingRole>> active_groups{};
    for (const SectionBoundarySample &boundary : section->boundaries) {
      if (!boundary.marking.enabled)
        continue;
      const MarkingRole role =
          role_from_boundary(boundary.role, boundary.marking);
      if (past_stop_line(distance, boundary.boundary_id, role))
        continue;
      if (role == MarkingRole::kCarriagewayEdge &&
          std::ranges::any_of(segment.openings, [&](const SideOpening &opening) {
            const auto edge = [](const SectionBoundarySample &sample) {
              return sample.carriageway_side != 0.0;
            };
            const auto &all = section->boundaries;
            const SectionBoundarySample &outermost =
                opening.side == RoadSide::kRight
                    ? *std::ranges::find_if(all, edge)
                    : *std::find_if(all.rbegin(), all.rend(), edge);
            return boundary.boundary_id == outermost.boundary_id &&
                   distance > opening.unlined_from_m + distance_epsilon &&
                   distance < opening.unlined_to_m - distance_epsilon;
          }))
        continue;
      if (role == MarkingRole::kCarriagewayEdge &&
          (on_a_crosswalk(distance) || past_the_last_crosswalk(distance, boundary.boundary_id)))
        continue;
      const MarkingOwner owner{MarkingOwner::Kind::kRoadSegment, segment.id, 0,
                               0};
      const MarkingTrackKey track_key{segment.id, boundary.boundary_id, role};
      if (suppressed(graph,
                     AutoMarkingKey{owner, role, track_key, std::nullopt})) {
        continue;
      }
      const auto group = std::pair{boundary.boundary_id, role};
      auto [it, inserted] = tracks.emplace(group, line_track{});
      if (inserted)
        it->second.role = role;
      const bool degenerate_adjacent_strip =
          std::min(boundary.left_strip_width_m, boundary.right_strip_width_m) <=
          kDegenerateStripWidthM;
      const bool visible_edge_boundary =
          role == MarkingRole::kCarriagewayEdge &&
          std::max(boundary.left_strip_width_m, boundary.right_strip_width_m) >
              kDegenerateStripWidthM;
      if (degenerate_adjacent_strip && !visible_edge_boundary) {
        finish_run(it->second);
        continue;
      }
      Result<Vec3d> point =
          segment_point(segment, distance, boundary.marking_lateral_m);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      line_run &run = it->second.active;
      const auto add_point = [&] {
        run.points.push_back(point.value);
        run.along_m.push_back(distance);
      };
      if (run.style_id != boundary.marking.style_id ||
          run.paint != boundary.marking.paint) {
        if (!run.points.empty())
          add_point();
        finish_run(it->second);
        run.style_id = boundary.marking.style_id;
        run.paint = boundary.marking.paint;
      }
      add_point();
      active_groups.insert(group);
    }
    for (auto &[group, track] : tracks) {
      if (!active_groups.contains(group)) {
        finish_run(track);
      }
    }
  }
  for (auto &[group, track] : tracks) {
    finish_run(track);
    for (line_run &run : track.completed_runs) {
      DerivedMarking marking{};
      marking.owner =
          MarkingOwner{MarkingOwner::Kind::kRoadSegment, segment.id, 0, 0};
      marking.boundary_id = group.first;
      marking.role = track.role;
      marking.style_id = run.style_id;
      marking.paint = run.paint;
      marking.points = std::move(run.points);
      marking.along_m = std::move(run.along_m);
      marking.road_m = segment.length_m;
      marking.goes_on_before = goes_on_at(marking.along_m.front());
      marking.goes_on_after = goes_on_at(marking.along_m.back());
      markings.push_back(std::move(marking));
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_manual_markings(const SavedRoadGraph &graph,
                                    const DerivedSegment &segment,
                                    std::vector<DerivedMarking> &markings) {
  for (const ManualLineMarking *row : graph.manual_lines.referring(segment.id)) {
    const ManualLineMarking &source = *row;
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kManual, 0, 0, source.id};
    marking.role = MarkingRole::kFree;
    marking.style_id = source.style_id;
    marking.paint = source.paint;
    for (const Vec2d local : FlattenPath(source.path)) {
      Result<Vec3d> point = segment_point(segment, local.x, local.y);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      marking.points.push_back(point.value);
    }
    if (marking.points.size() >= 2) {
      markings.push_back(std::move(marking));
    }
  }

  for (const ManualAreaMarking *row : graph.manual_areas.referring(segment.id)) {
    const ManualAreaMarking &source = *row;
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kManual, 0, 0, source.id};
    marking.role = MarkingRole::kFree;
    marking.style_id = source.style_id;
    for (const Vec2d local : area_corners(source)) {
      Result<Vec3d> point = segment_point(segment, local.x, local.y);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      marking.polygon.push_back(point.value);
    }
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

// Each half keeps the rhythm of the road it belongs to; the two meet where the
// roads do, in the middle of a gap.
Result<bool> lay_from_gate_to_gate(const DerivedMarking &line,
                                   const ResolvedApproach &from,
                                   const ResolvedApproach &to,
                                   const SegmentIndex &segments,
                                   std::vector<DerivedMarking> &markings) {
  if (line.paint.dash_m <= 0.0) {
    markings.push_back(line);
    return Result<bool>::Ok(true);
  }
  std::vector<double> gone_m{0.0};
  for (std::size_t index = 1; index < line.points.size(); ++index) {
    const Vec3d &a = line.points[index - 1];
    const Vec3d &b = line.points[index];
    gone_m.push_back(gone_m.back() + std::hypot(b.x - a.x, b.y - a.y, b.z - a.z));
  }
  struct side {
    const ResolvedApproach *approach;
    double length_m, node_m, to_node_m;
  };
  std::array<side, 2> sides{};
  for (std::size_t index = 0; index < 2; ++index) {
    const ResolvedApproach &approach = index == 0 ? from : to;
    const DerivedSegment *segment = segments.find(approach.key.segment_id);
    if (segment == nullptr)
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "a line across a node has no road");
    const double node_m =
        internal::endpoint_distance(approach.key, segment->length_m);
    sides[index] = {&approach, segment->length_m, node_m,
                    std::abs(node_m - approach.gate_segment_distance_m)};
  }
  const double both_m = sides[0].to_node_m + sides[1].to_node_m;
  if (both_m <= distance_epsilon || gone_m.back() <= distance_epsilon)
    return Result<bool>::Ok(true);
  const double meet_m = gone_m.back() * sides[0].to_node_m / both_m;
  for (std::size_t index = 0; index < 2; ++index) {
    const side &half = sides[index];
    if (half.to_node_m <= distance_epsilon)
      continue;
    const auto keep = [&](double at_m, const Vec3d &point) {
      return std::pair{point, half.approach->gate_segment_distance_m +
                                  (half.node_m - half.approach->gate_segment_distance_m) *
                                      (index == 0 ? at_m / meet_m
                                                  : (gone_m.back() - at_m) /
                                                        (gone_m.back() - meet_m))};
    };
    std::vector<std::pair<Vec3d, double>> kept{};
    for (std::size_t at = 0; at < gone_m.size(); ++at) {
      const bool inside = index == 0 ? gone_m[at] < meet_m : gone_m[at] > meet_m;
      if (at > 0 && gone_m[at - 1] <= meet_m && meet_m <= gone_m[at] &&
          gone_m[at] > gone_m[at - 1]) {
        const double t = (meet_m - gone_m[at - 1]) / (gone_m[at] - gone_m[at - 1]);
        const Vec3d &a = line.points[at - 1];
        const Vec3d &b = line.points[at];
        if (index == 0 || kept.empty())
          kept.push_back(keep(meet_m, {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                                       a.z + (b.z - a.z) * t}));
        if (index == 0)
          break;
      }
      if (inside)
        kept.push_back(keep(gone_m[at], line.points[at]));
    }
    if (kept.size() < 2)
      continue;
    if (kept.back().second < kept.front().second)
      std::ranges::reverse(kept);
    DerivedMarking marking = line;
    marking.points.clear();
    for (const auto &[point, along_m] : kept) {
      marking.points.push_back(point);
      marking.along_m.push_back(along_m);
    }
    marking.road_m = half.length_m;
    marking.goes_on_before = marking.goes_on_after = true;
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool>
derive_connection_boundary_markings(const SavedRoadGraph &graph,
                                    const ResolvedConnection &connection,
                                    const SegmentIndex &segments,
                                    std::vector<DerivedMarking> &markings) {
  const std::vector<ResolvedBoundaryCurve> *curves = nullptr;
  if (connection.kind == NodeConnectionKind::kCorner) {
    curves = &connection.connection_geometry.boundary_curves;
  } else if (connection.kind == NodeConnectionKind::kJunction) {
    curves = &connection.junction_geometry.perimeter_curves;
  } else {
    return Result<bool>::Ok(true);
  }
  const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0, connection.node_id,
                           0};
  for (const ResolvedBoundaryCurve &curve : *curves) {
    const BoundaryEndpointKey source_endpoint{
        curve.source_approach.segment_id, curve.source_boundary_id,
        curve.source_approach.endpoint_role};
    const BoundaryEndpointKey target_endpoint{
        curve.target_approach.segment_id, curve.target_boundary_id,
        curve.target_approach.endpoint_role};
    const bool explicitly_connected = std::ranges::any_of(
        graph.boundary_continuations.referring(source_endpoint.segment_id),
        [&source_endpoint, &target_endpoint](const auto *continuation) {
          return (continuation->source == source_endpoint &&
                  continuation->target == target_endpoint) ||
                 (continuation->source == target_endpoint &&
                  continuation->target == source_endpoint);
        });
    if (explicitly_connected || !curve.carries_marking)
      continue;
    const ResolvedApproach *source =
        find_connection_approach(connection, curve.source_approach);
    const ResolvedApproach *target =
        find_connection_approach(connection, curve.target_approach);
    if (source == nullptr || target == nullptr) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "connection boundary marking approach is missing");
    }
    const std::vector<const SectionBoundarySample *> source_boundaries =
        find_marked_gate_boundaries(source->gate, curve.source_boundary_id);
    const std::vector<const SectionBoundarySample *> target_boundaries =
        find_marked_gate_boundaries(target->gate, curve.target_boundary_id);
    if (source_boundaries.size() > 1 || target_boundaries.size() > 1) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "connection marking boundary is not uniquely mapped");
    }
    if (source_boundaries.empty() || target_boundaries.empty())
      continue;
    const SectionBoundarySample *source_boundary = source_boundaries.front();
    const SectionBoundarySample *target_boundary = target_boundaries.front();
    const MarkingRole source_role =
        role_from_boundary(source_boundary->role, source_boundary->marking);
    const MarkingRole target_role =
        role_from_boundary(target_boundary->role, target_boundary->marking);
    if (source_role != target_role || source_boundary->marking.style_id !=
                                          target_boundary->marking.style_id) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "connection marking role or style changes across the connection");
    }
    const MarkingTrackKey source_track{source->key.segment_id,
                                       curve.source_boundary_id, source_role};
    const MarkingTrackKey target_track{target->key.segment_id,
                                       curve.target_boundary_id, target_role};
    const MarkingOwner source_owner{MarkingOwner::Kind::kRoadSegment,
                                    source->key.segment_id, 0, 0};
    const MarkingOwner target_owner{MarkingOwner::Kind::kRoadSegment,
                                    target->key.segment_id, 0, 0};
    if (suppressed(graph, AutoMarkingKey{source_owner, source_role,
                                         source_track, std::nullopt}) ||
        suppressed(graph, AutoMarkingKey{target_owner, target_role,
                                         target_track, std::nullopt})) {
      continue;
    }
    DerivedMarking marking{};
    marking.owner = owner;
    marking.boundary_id = curve.source_boundary_id;
    marking.role = source_role;
    marking.style_id = source_boundary->marking.style_id;
    marking.paint = source_boundary->marking.paint;
    marking.points = curve.marking_points;
    for (Vec3d &point : marking.points)
      point.z += kMarkingElevationM;
    if (marking.points.size() < 2)
      continue;
    const Result<bool> laid =
        lay_from_gate_to_gate(marking, *source, *target, segments, markings);
    if (!laid.ok)
      return laid;
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_nose_markings(const SavedRoadGraph &graph,
                                  const ResolvedConnection &connection,
                                  std::vector<DerivedMarking> &markings) {
  if (!connection.nose.has_value())
    return Result<bool>::Ok(true);
  const ResolvedNose &nose = *connection.nose;
  const ResolvedApproach *ramp = find_connection_approach(connection, nose.ramp);
  const ResolvedApproach *main = find_connection_approach(connection, nose.main);
  const RoadLayoutTemplate *layout =
      main == nullptr ? nullptr
                      : find_template(graph, main->endpoint_template_id);
  if (ramp == nullptr || layout == nullptr)
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "ramp marking approach is missing");
  const auto raised = [](std::vector<Vec3d> points) {
    for (Vec3d &point : points)
      point.z += kMarkingElevationM;
    return points;
  };
  const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0, connection.node_id,
                           0};
  for (const ResolvedNoseLine &line : nose.geometry.lines) {
    const SectionBoundarySample *boundary =
        find_gate_boundary(ramp->gate, line.boundary_id);
    if (boundary == nullptr)
      continue;
    DerivedMarking marking{};
    marking.owner = owner;
    marking.boundary_id = line.boundary_id;
    marking.role = role_from_boundary(boundary->role, boundary->marking);
    marking.style_id = boundary->marking.style_id;
    marking.paint = boundary->marking.paint;
    marking.points = raised(line.points);
    markings.push_back(std::move(marking));
  }
  for (const std::vector<Vec3d> &bar : nose.geometry.bars) {
    DerivedMarking marking{};
    marking.owner = owner;
    marking.role = MarkingRole::kFree;
    marking.style_id = layout->junction_paint.crosswalk_style;
    marking.polygon = raised(bar);
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_boundary_continuation_markings(
    const SavedRoadGraph &graph, const ResolvedConnection &connection,
    const std::vector<DerivedBoundaryPath> &boundary_paths,
    std::vector<DerivedMarking> &markings) {
  for (const BoundaryContinuation *row :
       continuations_at(graph, connection)) {
    const BoundaryContinuation &continuation = *row;
    if (find_connection_approach(
            connection,
            ApproachKey{connection.node_id, continuation.source.segment_id,
                        continuation.source.endpoint_role}) == nullptr)
      continue;
    const auto path = std::find_if(
        boundary_paths.begin(), boundary_paths.end(),
        [&continuation](const DerivedBoundaryPath &candidate) {
          return candidate.continuation_id == continuation.id;
        });
    if (path == boundary_paths.end()) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "boundary continuation marking path is missing");
    }
    if (path->path.spans.empty())
      continue;
    const internal::BoundaryEndpointLookup source_lookup =
        internal::find_boundary_endpoint(graph, continuation.source);
    const internal::BoundaryEndpointLookup target_lookup =
        internal::find_boundary_endpoint(graph, continuation.target);
    if (source_lookup.boundary == nullptr ||
        target_lookup.boundary == nullptr) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "boundary continuation marking endpoint is missing");
    }
    const ResolvedApproach *source = find_connection_approach(
        connection,
        ApproachKey{source_lookup.node_id, continuation.source.segment_id,
                    continuation.source.endpoint_role});
    const ResolvedApproach *target = find_connection_approach(
        connection,
        ApproachKey{target_lookup.node_id, continuation.target.segment_id,
                    continuation.target.endpoint_role});
    if (source == nullptr || target == nullptr) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "boundary continuation marking approach is missing");
    }
    const auto source_boundaries = find_marked_gate_boundaries(
        source->gate, continuation.source.boundary_id);
    const auto target_boundaries = find_marked_gate_boundaries(
        target->gate, continuation.target.boundary_id);
    if (source_boundaries.empty() && target_boundaries.empty())
      continue;
    if (source_boundaries.size() != 1 || target_boundaries.size() != 1) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "boundary continuation marking is not uniquely mapped");
    }
    const SectionBoundarySample &source_boundary = *source_boundaries.front();
    const SectionBoundarySample &target_boundary = *target_boundaries.front();
    const MarkingRole source_role =
        role_from_boundary(source_boundary.role, source_boundary.marking);
    const MarkingRole target_role =
        role_from_boundary(target_boundary.role, target_boundary.marking);
    if (continuation.kind == BoundaryContinuationKind::kContinuation &&
        (source_role != target_role ||
         source_boundary.marking.style_id != target_boundary.marking.style_id)) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "continued boundary marking changes role or style");
    }
    const SectionBoundarySample &policy_boundary =
        continuation.kind == BoundaryContinuationKind::kMerge
            ? target_boundary
            : source_boundary;
    const MarkingRole role = continuation.kind == BoundaryContinuationKind::kMerge
                                 ? target_role
                                 : source_role;
    const MarkingOwner source_owner{MarkingOwner::Kind::kRoadSegment,
                                    continuation.source.segment_id, 0, 0};
    const MarkingOwner target_owner{MarkingOwner::Kind::kRoadSegment,
                                    continuation.target.segment_id, 0, 0};
    if (suppressed(graph,
                   AutoMarkingKey{
                       source_owner, source_role,
                       MarkingTrackKey{continuation.source.segment_id,
                                       continuation.source.boundary_id,
                                       source_role},
                       std::nullopt}) ||
        suppressed(graph,
                   AutoMarkingKey{
                       target_owner, target_role,
                       MarkingTrackKey{continuation.target.segment_id,
                                       continuation.target.boundary_id,
                                       target_role},
                       std::nullopt})) {
      continue;
    }
    const std::vector<Vec2d> points = FlattenPath(path->path);
    if (points.size() < 2)
      continue;
    const Vec3d start =
        gate_point(source->gate, 0.0, source_boundary.marking_lateral_m);
    const Vec3d end =
        gate_point(target->gate, 0.0, target_boundary.marking_lateral_m);
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kJunction, 0,
                                 source_lookup.node_id, 0};
    marking.boundary_id = continuation.source.boundary_id;
    marking.role = role;
    marking.style_id = policy_boundary.marking.style_id;
    marking.paint = policy_boundary.marking.paint;
    marking.points.reserve(points.size());
    for (std::size_t index = 0; index < points.size(); ++index) {
      const double t = static_cast<double>(index) /
                       static_cast<double>(points.size() - 1);
      marking.points.push_back(
          point_across(connection, start, end, points[index], t));
    }
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_through_markings(const SavedRoadGraph &graph,
                                     const ResolvedConnection &connection,
                                     const SegmentIndex &segments,
                                     std::vector<DerivedMarking> &markings) {
  if (!connection.through.has_value())
    return Result<bool>::Ok(true);
  const ThroughRoad &through = *connection.through;
  const ResolvedApproach *from = find_connection_approach(connection, through.from);
  const ResolvedApproach *to = find_connection_approach(connection, through.to);
  if (from == nullptr || to == nullptr ||
      from->gate.boundaries.size() != to->gate.boundaries.size())
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "a road through a junction is missing");
  const std::size_t count = from->gate.boundaries.size();
  const auto left_out = [&graph](const ResolvedApproach &approach,
                                 const SectionBoundarySample &boundary,
                                 MarkingRole role) {
    const RoadSegmentId id = approach.key.segment_id;
    return is_joined_at_gate(graph, approach.key, boundary.boundary_id, role) ||
           suppressed(graph,
                      AutoMarkingKey{
                          MarkingOwner{MarkingOwner::Kind::kRoadSegment, id, 0, 0},
                          role, MarkingTrackKey{id, boundary.boundary_id, role},
                          std::nullopt});
  };
  for (std::size_t index = 0; index < count; ++index) {
    const SectionBoundarySample &boundary = from->gate.boundaries[index];
    const SectionBoundarySample &other =
        to->gate.boundaries[through.mirrored ? count - 1 - index : index];
    if (!boundary.marking.enabled || !other.marking.enabled ||
        std::min(boundary.left_strip_width_m, boundary.right_strip_width_m) <=
            kDegenerateStripWidthM)
      continue;
    const MarkingRole role = role_from_boundary(boundary.role, boundary.marking);
    if ((role != MarkingRole::kCenterLine && role != MarkingRole::kLaneSeparator) ||
        role != role_from_boundary(other.role, other.marking) ||
        left_out(*from, boundary, role) || left_out(*to, other, role))
      continue;
    const Vec3d start = gate_point(from->gate, 0.0, boundary.marking_lateral_m);
    const Vec3d end = gate_point(to->gate, 0.0, other.marking_lateral_m);
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kJunction, 0, connection.node_id, 0};
    marking.boundary_id = boundary.boundary_id;
    marking.role = role;
    marking.style_id = boundary.marking.style_id;
    marking.paint = boundary.marking.paint;
    const std::vector<Vec3d> path =
        across_node(from->gate, boundary.marking_lateral_m, 0.0, to->gate,
                    other.marking_lateral_m, 0.0);
    for (std::size_t point = 0; point < path.size(); ++point)
      marking.points.push_back(point_across(
          connection, start, end, internal::flat(path[point]),
          static_cast<double>(point) / static_cast<double>(path.size() - 1)));
    const Result<bool> laid =
        lay_from_gate_to_gate(marking, *from, *to, segments, markings);
    if (!laid.ok)
      return laid;
  }
  return Result<bool>::Ok(true);
}

// Between two rows of the road its surface is flat, so the paint is laid on that.
Result<Vec3d> point_on_surface(const DerivedSegment &segment, double distance_m, double lateral_m) {
  const std::vector<double> &rows = segment.surface_segment_distances_m;
  const auto next = std::ranges::lower_bound(rows, distance_m - distance_epsilon);
  if (next == rows.end() || (next == rows.begin() && *next > distance_m + distance_epsilon))
    return Result<Vec3d>::Fail(CommitFailureCategory::kInternalError, "paint lies beyond the road");
  Result<Vec3d> to = segment_point(segment, *next, lateral_m);
  if (!to.ok || *next <= distance_m + distance_epsilon)
    return to;
  const Result<Vec3d> from = segment_point(segment, *std::prev(next), lateral_m);
  if (!from.ok)
    return from;
  const double t = (distance_m - *std::prev(next)) / (*next - *std::prev(next));
  return Result<Vec3d>::Ok({std::lerp(from.value.x, to.value.x, t), std::lerp(from.value.y, to.value.y, t),
                            std::lerp(from.value.z, to.value.z, t)});
}

double least_apart(const std::vector<double> &middles, double lateral_m) {
  double least_m = std::numeric_limits<double>::max();
  for (const double middle_m : middles)
    least_m = std::min(least_m, std::abs(lateral_m - middle_m));
  return least_m;
}

// `near_m` is where who drives towards the node comes to the figure first.
Result<bool> paint_figure(const DerivedSegment &segment, EndpointRole ahead, const Figure &figure, double scale,
                          double near_m, double middle_m, const std::vector<double> &driven, DerivedMarking like,
                          std::vector<DerivedMarking> &markings) {
  const double forward = ahead == EndpointRole::kEnd ? 1.0 : -1.0;
  for (const std::vector<Vec2d> &piece : cut_up(figure, kLargestPaintM)) {
    like.polygon.clear();
    like.beside_m.clear();
    for (const Vec2d corner : piece) {
      const double lateral_m = middle_m - forward * corner.x * scale;
      const Result<Vec3d> point = point_on_surface(segment, near_m + forward * corner.y * scale, lateral_m);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      like.polygon.push_back(point.value);
      if (!driven.empty())
        like.beside_m.push_back(least_apart(driven, lateral_m));
    }
    markings.push_back(like);
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_painted_words(const ResolvedApproach &approach, const RoadLayoutTemplate &layout,
                                  const DerivedSegment &segment, const MarkingOwner &owner,
                                  std::vector<DerivedMarking> &markings) {
  const EndpointRole role = approach.key.endpoint_role;
  const double forward = role == EndpointRole::kEnd ? 1.0 : -1.0;
  DerivedMarking like{};
  like.owner = owner;
  const SectionEvaluation *section = FindSectionAt(segment, approach.gate_segment_distance_m);
  if (section == nullptr)
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "painted road has no section");
  const Result<std::vector<double>> driven = driven_middles(layout, *section);
  if (!driven.ok)
    return Result<bool>::Fail(driven.failure_category, driven.error);
  if (approach.stop_letters_distance_m.has_value()) {
    like.role = MarkingRole::kStopLetters;
    like.style_id = layout.junction_paint.stop_line_style;
    const lateral_extent extent = stopping_extent(layout, *section, role);
    const Result<bool> painted = paint_figure(
        segment, role, stop_letters(), approach.stop_letters_scale,
        *approach.stop_letters_distance_m - forward * kStopLettersM * approach.stop_letters_scale,
        0.5 * (extent.left_m + extent.right_m), driven.value, like, markings);
    if (!painted.ok)
      return painted;
  }
  like.role = MarkingRole::kCrosswalkAhead;
  like.style_id = layout.junction_paint.crosswalk_style;
  const LaneTravelDirection entering =
      role == EndpointRole::kEnd ? LaneTravelDirection::kAlongSegment : LaneTravelDirection::kAgainstSegment;
  for (const double middle_m : approach.crosswalk_ahead_m) {
    for (const LaneBand &lane : layout.lane_bands) {
      if (lane.direction != entering)
        continue;
      const Result<internal::LaneSectionPosition> at = internal::lane_position(layout, lane, *section);
      if (!at.ok)
        return Result<bool>::Fail(at.failure_category, at.error);
      const Result<bool> painted = paint_figure(segment, role, crosswalk_diamond(), 1.0, middle_m - forward * 0.5 * kDiamondM,
                                                at.value.lateral_m, driven.value, like, markings);
      if (!painted.ok)
        return painted;
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_junction_markings(const SavedRoadGraph &graph,
                                      const ResolvedConnection &connection,
                                      const SegmentIndex &segments,
                                      std::vector<DerivedMarking> &markings) {
  const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0, connection.node_id,
                           0};
  for (const ApproachKey &key : connection.ordered_approaches) {
    const ResolvedApproach *approach =
        find_connection_approach(connection, key);
    if (approach == nullptr || (!approach->stop_line_distance_m.has_value() &&
                                !approach->crosswalk_distance_m.has_value() &&
                                approach->crosswalk_ahead_m.empty()))
      continue;
    const DerivedSegment *segment = segments.find(key.segment_id);
    const RoadLayoutTemplate *layout =
        find_template(graph, approach->endpoint_template_id);
    if (segment == nullptr || layout == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "junction marking approach is missing");
    }
    if (const Result<bool> words = derive_painted_words(*approach, *layout, *segment, owner, markings); !words.ok)
      return words;
    if (approach->stop_line_distance_m.has_value()) {
      const double distance_m = *approach->stop_line_distance_m;
      const SectionEvaluation *section = FindSectionAt(*segment, distance_m);
      if (section == nullptr) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "stop line section is missing");
      }
      const lateral_extent extent =
          stopping_extent(*layout, *section, key.endpoint_role);
      if (extent.left_m < extent.right_m) {
        DerivedMarking stop{};
        stop.owner = owner;
        stop.role = MarkingRole::kStopLine;
        stop.style_id = layout->junction_paint.stop_line_style;
        stop.paint.width_m = layout->junction_paint.stop_line_width_m;
        const Result<std::vector<double>> driven = driven_middles(*layout, *section);
        if (!driven.ok)
          return Result<bool>::Fail(driven.failure_category, driven.error);
        std::vector<double> turns = driven.value;
        for (std::size_t index = 1; index < driven.value.size(); ++index)
          turns.push_back(0.5 * (driven.value[index - 1] + driven.value[index]));
        Result<std::vector<Vec3d>> points = cross_section_line(
            *segment, distance_m, *section, extent.left_m, extent.right_m, turns);
        if (!points.ok)
          return Result<bool>::Fail(points.failure_category, points.error);
        stop.points = std::move(points.value);
        if (!driven.value.empty()) {
          double lateral_m = extent.left_m;
          for (std::size_t index = 0; index < stop.points.size(); ++index) {
            if (index > 0)
              lateral_m += std::hypot(stop.points[index].x - stop.points[index - 1].x,
                                      stop.points[index].y - stop.points[index - 1].y);
            stop.beside_m.push_back(least_apart(driven.value, lateral_m));
          }
        }
        markings.push_back(std::move(stop));
      }
    }
    if (!approach->crosswalk_distance_m.has_value())
      continue;
    const double near_m =
        *approach->crosswalk_distance_m - approach->crosswalk_half_length_m;
    const double far_m =
        *approach->crosswalk_distance_m + approach->crosswalk_half_length_m;
    const SectionEvaluation *section = FindSectionAt(*segment, near_m);
    if (section == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "crosswalk section is missing");
    }
    const lateral_extent extent = carriageway_extent(*section);
    const JunctionPaint &paint = layout->junction_paint;
    const Result<std::vector<double>> driven = driven_middles(*layout, *section);
    if (!driven.ok)
      return Result<bool>::Fail(driven.failure_category, driven.error);
    const double step_m = paint.stripe_width_m + paint.stripe_gap_m;
    const double room_m = extent.right_m - extent.left_m + paint.stripe_gap_m;
    const int stripes =
        room_m < step_m ? 0 : static_cast<int>(room_m / step_m + distance_epsilon);
    const double first_left_m =
        extent.left_m + (room_m - stripes * step_m) * 0.5;
    for (int index = 0; index < stripes; ++index) {
      DerivedMarking stripe{};
      stripe.owner = owner;
      stripe.role = MarkingRole::kCrosswalk;
      stripe.style_id = paint.crosswalk_style;
      const double left_m = first_left_m + index * step_m;
      const double right_m = left_m + paint.stripe_width_m;
      for (const Vec2d corner :
           {Vec2d{near_m, left_m}, Vec2d{far_m, left_m}, Vec2d{far_m, right_m},
            Vec2d{near_m, right_m}}) {
        const Result<Vec3d> point = segment_point(*segment, corner.x, corner.y);
        if (!point.ok)
          return Result<bool>::Fail(point.failure_category, point.error);
        stripe.polygon.push_back(point.value);
        if (!driven.value.empty())
          stripe.beside_m.push_back(least_apart(driven.value, corner.y));
      }
      markings.push_back(std::move(stripe));
    }
  }
  return Result<bool>::Ok(true);
}

// Lines only cross a junction when the user names both endpoints. Nothing is
// inferred from angles, distance or approach order.
Result<bool>
derive_junction_override_markings(const SavedRoadGraph &graph,
                                  const ResolvedConnection &connection,
                                  std::vector<DerivedMarking> &markings) {
  for (const JunctionMarkingOverride *row :
       graph.junction_marking_overrides.referring(connection.node_id)) {
    const JunctionMarkingOverride &override = *row;
    if (override.action != JunctionMarkingAction::kConnectToApproach)
      continue;
    if (!override.target.has_value()) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "junction marking override target is missing");
    }
    const auto approach_of = [&connection](const ApproachKey &key) {
      return std::find_if(connection.approaches.begin(),
                          connection.approaches.end(),
                          [&key](const ResolvedApproach &approach) {
                            return approach.key == key;
                          });
    };
    const auto source = approach_of(override.source.approach);
    const auto target = approach_of(override.target->approach);
    if (source == connection.approaches.end() ||
        target == connection.approaches.end()) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "junction marking override gate is missing");
    }
    const SectionBoundarySample *source_boundary =
        find_gate_boundary(source->gate, override.source.boundary_id);
    const SectionBoundarySample *target_boundary =
        find_gate_boundary(target->gate, override.target->boundary_id);
    if (source_boundary == nullptr || target_boundary == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "junction marking endpoint boundary is missing");
    }
    DerivedMarking marking{};
    marking.owner =
        MarkingOwner{MarkingOwner::Kind::kJunction, 0, override.node_id, 0};
    marking.boundary_id = override.source.boundary_id;
    marking.role = override.source.role;
    marking.style_id = source_boundary->marking.style_id;
    marking.paint = source_boundary->marking.paint;
    marking.points = {
        gate_point(source->gate, 0.0, source_boundary->marking_lateral_m),
        gate_point(target->gate, 0.0, target_boundary->marking_lateral_m)};
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool>
validate_marking_styles(const std::vector<DerivedMarking> &markings) {
  return std::all_of(markings.begin(), markings.end(),
                     [](const DerivedMarking &marking) {
                       return IsMarkingStyle(marking.style_id) &&
                              (marking.points.empty() ||
                               IsLinePaint(marking.paint));
                     })
             ? Result<bool>::Ok(true)
             : Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "derived marking has no paint");
}

} // namespace

Result<bool>
resolve_approach_marks(const SavedRoadGraph &graph,
                       const SegmentIndex &segments,
                       std::vector<ResolvedConnection> &connections) {
  struct marked_approach {
    ResolvedApproach *approach = nullptr;
    approach_marks marks{};
    const RoadLayoutTemplate *layout = nullptr;
    std::vector<std::uint64_t> edges_end{};
  };
  std::vector<marked_approach> marked{};
  std::unordered_map<RoadSegmentId, std::pair<double, double>> surfaces{};
  std::unordered_map<RoadSegmentId, std::vector<ResolvedApproach *>> mouths{};
  for (ResolvedConnection &connection : connections) {
    std::vector<const ResolvedApproach *> approaches{};
    std::vector<const RoadLayoutTemplate *> layouts{};
    for (const ApproachKey &key : connection.ordered_approaches) {
      const ResolvedApproach *approach =
          find_connection_approach(connection, key);
      const RoadLayoutTemplate *layout =
          approach == nullptr
              ? nullptr
              : find_template(graph, approach->endpoint_template_id);
      if (layout == nullptr) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "junction marking approach is missing");
      }
      const DerivedSegment *segment = segments.find(key.segment_id);
      if (segment == nullptr) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "junction marking approach is missing");
      }
      auto &surface =
          surfaces.try_emplace(key.segment_id, 0.0, segment->length_m)
              .first->second;
      (key.endpoint_role == EndpointRole::kStart ? surface.first
                                                 : surface.second) =
          approach->gate_segment_distance_m;
      approaches.push_back(approach);
      layouts.push_back(layout);
    }
    if (connection.kind != NodeConnectionKind::kJunction)
      continue;
    for (ResolvedApproach &approach : connection.approaches)
      mouths[approach.key.segment_id].push_back(&approach);
    const NodeConnectionPolicyOverride *asked =
        internal::find_policy_override(graph, connection.node_id);
    const std::vector<approach_marks> decided = decide_approach_marks(
        approaches, layouts, connection.node_id,
        asked == nullptr ? std::nullopt : std::optional{asked->policy});
    const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0,
                             connection.node_id, 0};
    for (std::size_t index = 0; index < approaches.size(); ++index) {
      approach_marks marks = decided[index];
      const ApproachKey &key = approaches[index]->key;
      marks.stop_line =
          marks.stop_line &&
          !suppressed(graph, AutoMarkingKey{owner, MarkingRole::kStopLine,
                                            std::nullopt, key});
      marks.crosswalk =
          marks.crosswalk &&
          !suppressed(graph, AutoMarkingKey{owner, MarkingRole::kCrosswalk,
                                            std::nullopt, key});
      const auto found = std::find_if(connection.approaches.begin(),
                                      connection.approaches.end(),
                                      [&key](const ResolvedApproach &approach) {
                                        return approach.key == key;
                                      });
      found->signalled = marks.signalled;
      found->gives_way = marks.gives_way;
      if (!marks.stop_line && !marks.crosswalk)
        continue;
      marked.push_back({&*found, marks, layouts[index],
                        edges_without_a_corner_line(graph, connection.ordered_approaches, layouts, index)});
    }
  }
  for (const auto &[id, ends] : mouths) {
    if (ends.size() != 2)
      continue;
    const double between_m = surfaces[id].second - surfaces[id].first;
    const bool near = std::ranges::any_of(ends, [&](const ResolvedApproach *end) {
      const JunctionPaint &paint =
          find_template(graph, end->endpoint_template_id)->junction_paint;
      return between_m < paint.crosswalk_from_mouth_m + paint.crosswalk_depth_m +
                             paint.stop_line_before_crosswalk_m +
                             paint.stop_line_width_m;
    });
    const bool passes_both =
        std::ranges::all_of(ends, &ResolvedApproach::runs_through);
    for (ResolvedApproach *end : ends)
      end->nearly_touches_next = near && !passes_both;
  }
  std::erase_if(marked, [](const marked_approach &item) {
    return item.approach->nearly_touches_next;
  });
  std::unordered_map<RoadSegmentId, int> marked_ends{};
  for (const marked_approach &item : marked)
    ++marked_ends[item.approach->key.segment_id];
  for (const marked_approach &item : marked) {
    ResolvedApproach &approach = *item.approach;
    const JunctionPaint &paint = item.layout->junction_paint;
    const double stop_half_m = 0.5 * paint.stop_line_width_m;
    const double crosswalk_end_m =
        paint.crosswalk_from_mouth_m + paint.crosswalk_depth_m;
    const RoadSegmentId id = approach.key.segment_id;
    const double room_m =
        (surfaces[id].second - surfaces[id].first) / marked_ends[id];
    const double inward =
        approach.key.endpoint_role == EndpointRole::kStart ? 1.0 : -1.0;
    const double least_m = item.marks.stop_line
                               ? crosswalk_end_m +
                                     kLeastStopLineBeforeCrosswalkM +
                                     2.0 * stop_half_m
                               : crosswalk_end_m;
    const bool crosswalk = item.marks.crosswalk && room_m >= least_m;
    if (crosswalk) {
      approach.crosswalk_distance_m =
          approach.gate_segment_distance_m +
          inward * (crosswalk_end_m - 0.5 * paint.crosswalk_depth_m);
      approach.crosswalk_half_length_m = 0.5 * paint.crosswalk_depth_m;
      approach.edges_end_at_crosswalk = item.edges_end;
    }
    const double stop_m =
        crosswalk ? std::min(crosswalk_end_m +
                                 paint.stop_line_before_crosswalk_m +
                                 stop_half_m,
                             room_m - stop_half_m)
                  : paint.stop_line_from_mouth_m + stop_half_m;
    if (item.marks.stop_line && stop_m + stop_half_m <= room_m) {
      approach.stop_line_distance_m =
          approach.gate_segment_distance_m + inward * stop_m;
      approach.stop_side =
          stopping_side(*item.layout, approach.key.endpoint_role);
      if (approach.signalled || approach.runs_through)
        continue;
      const std::uint64_t mouth = 2 * id + (approach.key.endpoint_role == EndpointRole::kEnd ? 1 : 0);
      const double least_from_m = stop_m + stop_half_m + 1.0;
      const double wanted_m = least_from_m + painted_chance(mouth, Painted::kLettersFrom);
      for (const double scale : {1.0, kSmallLetters}) {
        const double from_m = std::min(wanted_m, room_m - kStopLettersM * scale);
        if (from_m < least_from_m)
          continue;
        approach.stop_letters_distance_m = approach.gate_segment_distance_m + inward * from_m;
        approach.stop_letters_scale = scale;
        break;
      }
    }
  }
  for (ResolvedConnection &connection : connections) {
    const auto crossed = std::ranges::find_if(connection.approaches, [](const ResolvedApproach &approach) {
      return approach.runs_through && approach.crosswalk_distance_m.has_value();
    });
    if (crossed == connection.approaches.end())
      continue;
    const double crosswalk_m = std::abs(*crossed->crosswalk_distance_m - crossed->gate_segment_distance_m);
    for (ResolvedApproach &approach : connection.approaches) {
      if (!approach.runs_through)
        continue;
      const bool same = &approach == &*crossed;
      const double nearer_m = same ? crosswalk_m + crossed->crosswalk_half_length_m
                                   : crossed->crosswalk_half_length_m - crosswalk_m -
                                         std::hypot(crossed->position.x - approach.position.x,
                                                    crossed->position.y - approach.position.y);
      const auto &[from_m, to_m] = surfaces[approach.key.segment_id];
      for (const double before_m : {kFirstDiamondM, kSecondDiamondM}) {
        const double in_m = nearer_m + before_m;
        // Nobody warns of a crosswalk from beyond the next junction.
        if (in_m < 0.5 * kDiamondM + 1.0 || in_m + 0.5 * kDiamondM + 8.0 > to_m - from_m)
          continue;
        approach.crosswalk_ahead_m.push_back(approach.gate_segment_distance_m +
                                             (approach.key.endpoint_role == EndpointRole::kStart ? in_m : -in_m));
      }
    }
  }
  return Result<bool>::Ok(true);
}

// Classify the cases where a section transition cannot decide continuation by
// boundary ID. Never rebind automatically to a nearby boundary.
std::array<Vec2d, 4> area_corners(const ManualAreaMarking &area) {
  const double half_width = area.width_m * 0.5;
  const double half_length = area.length_m * 0.5;
  const double c = std::cos(area.rotation_rad);
  const double s = std::sin(area.rotation_rad);
  const auto rotate = [&](Vec2d local) {
    return Vec2d{area.frame_origin.x + local.x * c - local.y * s,
                 area.frame_origin.y + local.x * s + local.y * c};
  };
  return {rotate({-half_length, -half_width}), rotate({half_length, -half_width}),
          rotate({half_length, half_width}), rotate({-half_length, half_width})};
}

Result<bool>
validate_marking_mapping(const SavedRoadGraph &graph,
                         const RoadSegment &segment) {
  if (!segment.transition.has_value())
    return Result<bool>::Ok(true);
  const RoadLayoutTransition *transition =
      find_transition(graph, *segment.transition);
  if (transition == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road segment transition is missing");
  }
  const RoadLayoutTemplate *from =
      find_template(graph, transition->from_template);
  const RoadLayoutTemplate *to =
      find_template(graph, transition->to_template);
  if (from == nullptr || to == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road transition template is missing");
  }
  for (const BoundaryProfile &source_boundary : from->boundaries) {
    const auto target = std::find_if(
        to->boundaries.begin(), to->boundaries.end(),
        [&source_boundary](const BoundaryProfile &candidate) {
          return candidate.boundary_id == source_boundary.boundary_id;
        });
    if (target == to->boundaries.end())
      continue;
    if (target->role != source_boundary.role) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "transition boundary " +
              std::to_string(source_boundary.boundary_id) +
              " changes role and cannot continue markings");
    }
  }
  return Result<bool>::Ok(true);
}

Result<std::vector<DerivedMarking>>
derive_segment_markings(const SavedRoadGraph &graph,
                        const DerivedSegment &segment,
                        const std::vector<ResolvedApproach> &approaches) {
  using Out = Result<std::vector<DerivedMarking>>;
  std::vector<DerivedMarking> markings{};
  Result<bool> step =
      derive_segment_lines(graph, segment, approaches, markings);
  if (step.ok)
    step = derive_manual_markings(graph, segment, markings);
  if (step.ok)
    step = validate_marking_styles(markings);
  return step.ok ? Out::Ok(std::move(markings))
                 : Out::Fail(step.failure_category, step.error);
}

Result<std::vector<DerivedMarking>> derive_connection_markings(
    const SavedRoadGraph &graph, const ResolvedConnection &connection,
    const SegmentIndex &segments,
    const std::vector<DerivedBoundaryPath> &boundary_paths) {
  using Out = Result<std::vector<DerivedMarking>>;
  std::vector<DerivedMarking> markings{};
  Result<bool> step =
      derive_connection_boundary_markings(graph, connection, segments, markings);
  if (step.ok)
    step = derive_nose_markings(graph, connection, markings);
  if (step.ok)
    step = derive_boundary_continuation_markings(graph, connection,
                                                 boundary_paths, markings);
  if (step.ok)
    step = derive_through_markings(graph, connection, segments, markings);
  if (step.ok)
    step = derive_junction_markings(graph, connection, segments, markings);
  if (step.ok)
    step = derive_junction_override_markings(graph, connection, markings);
  if (step.ok)
    step = validate_marking_styles(markings);
  return step.ok ? Out::Ok(std::move(markings))
                 : Out::Fail(step.failure_category, step.error);
}

Result<bool> derive_crossing_mark(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                                  const SegmentIndex &segments, const std::vector<Mesh> &meshes,
                                  std::vector<DerivedMarking> &markings) {
  constexpr double kStraightRad = std::numbers::pi / 9.0;
  constexpr double kLeastTurn = 0.8;
  const std::size_t count = connection.ordered_approaches.size();
  const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0, connection.node_id, 0};
  if (connection.kind != NodeConnectionKind::kJunction || (count != 3 && count != 4) ||
      std::ranges::any_of(connection.approaches, [](const ResolvedApproach &approach) { return approach.stop_line_distance_m.has_value(); }) ||
      suppressed(graph, AutoMarkingKey{owner, MarkingRole::kCrossingMark, std::nullopt, std::nullopt}))
    return Result<bool>::Ok(true);
  std::vector<const ResolvedApproach *> mouths{};
  std::vector<Vec2d> middles{};
  std::vector<double> widths_m{};
  MarkingStyleId style{};
  for (const ApproachKey &key : connection.ordered_approaches) {
    const ResolvedApproach *approach = find_connection_approach(connection, key);
    const RoadLayoutTemplate *layout = approach == nullptr ? nullptr : find_template(graph, approach->endpoint_template_id);
    const DerivedSegment *segment = segments.find(key.segment_id);
    if (layout == nullptr || segment == nullptr)
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, "crossing mark approach is missing");
    if (layout->road_class != RoadClass::kLocal || has_role(*layout, MarkingRole::kCenterLine) || approach->nearly_touches_next)
      return Result<bool>::Ok(true);
    const SectionEvaluation *section = FindSectionAt(*segment, approach->gate_segment_distance_m);
    if (section == nullptr)
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, "crossing mark section is missing");
    const lateral_extent extent = carriageway_extent(*section);
    const Result<Vec3d> middle = segment_point(*segment, approach->gate_segment_distance_m, 0.5 * (extent.left_m + extent.right_m));
    if (!middle.ok)
      return Result<bool>::Fail(middle.failure_category, middle.error);
    mouths.push_back(approach);
    middles.push_back({middle.value.x, middle.value.y});
    widths_m.push_back(carriageway_width_m(*layout));
    style = layout->junction_paint.stop_line_style;
  }
  // The road the mark lies across, and the one its stem comes from.
  std::size_t stem = count;
  for (std::size_t index = 0; index < count; ++index) {
    const std::size_t a = (index + 1) % count;
    const std::size_t b = (index + count - 1) % count;
    if (through_bend_rad(*mouths[a], *mouths[b]) > kStraightRad)
      continue;
    if (count == 4 && through_bend_rad(*mouths[index], *mouths[(index + 2) % 4]) > kStraightRad)
      continue;
    stem = index;
    break;
  }
  if (stem == count)
    return Result<bool>::Ok(true);
  for (std::size_t index = 0; index < count; ++index) {
    const double least_m = count == 3 && index != stem ? kCarsPassEachOtherM : kStreetWithTrafficM;
    if (widths_m[index] < least_m - distance_epsilon)
      return Result<bool>::Ok(true);
  }
  const Vec2d from = middles[(stem + 1) % count];
  const Vec2d to = middles[(stem + count - 1) % count];
  const Vec2d across = internal::normalize({to.x - from.x, to.y - from.y});
  const Vec2d ahead = internal::normalize({-mouths[stem]->tangent.x, -mouths[stem]->tangent.y});
  const double turn = ahead.x * across.y - ahead.y * across.x;
  if (std::abs(turn) < kLeastTurn)
    return Result<bool>::Ok(true);
  const Vec2d apart{from.x - middles[stem].x, from.y - middles[stem].y};
  const double in_m = (apart.x * across.y - apart.y * across.x) / turn;
  const Vec2d centre{middles[stem].x + ahead.x * in_m, middles[stem].y + ahead.y * in_m};
  const double size = painted_chance(connection.node_id, Painted::kCrossingSize);
  const double long_m = std::lerp(1.5, 2.0, size);
  // Which way the bar runs, so that right stays right for who comes up the stem.
  const double right = turn < 0.0 ? 1.0 : -1.0;
  DerivedMarking piece{};
  piece.owner = owner;
  piece.role = MarkingRole::kCrossingMark;
  piece.style_id = style;
  std::vector<DerivedMarking> pieces{};
  for (const std::vector<Vec2d> &part :
       cut_up(crossing_mark(count == 3, long_m, count == 3 ? std::lerp(0.9, 1.15, size) : 0.5 * long_m + 0.15), kLargestPaintM)) {
    piece.polygon.clear();
    piece.beside_m.clear();
    for (const Vec2d corner : part) {
      const Vec2d at{centre.x + across.x * right * corner.x + ahead.x * corner.y,
                     centre.y + across.y * right * corner.x + ahead.y * corner.y};
      const std::optional<double> height_m = surface_height_at(meshes, at);
      if (!height_m.has_value())
        return Result<bool>::Ok(true);
      piece.polygon.push_back({at.x, at.y, *height_m + kMarkingElevationM});
      // Each arm lies across the middle of the other road.
      piece.beside_m.push_back(std::max(std::abs(corner.x), std::abs(corner.y)));
    }
    pieces.push_back(piece);
  }
  std::ranges::move(pieces, std::back_inserter(markings));
  return Result<bool>::Ok(true);
}

} // namespace city::road::generation
