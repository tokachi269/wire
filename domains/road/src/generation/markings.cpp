#include "generation.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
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
using internal::marking_width_m;
using internal::tangent_at;

constexpr double kMarkingElevationM = 0.025;
constexpr double kStopLineCenterM = 0.35;
constexpr double kStopLineBeforeCrosswalkM = 2.0;
constexpr double kLeastStopLineBeforeCrosswalkM = 0.3;
constexpr double kCrosswalkCenterM = 2.0;
constexpr double kCrosswalkStripeHalfWidthM = 0.175;
constexpr double kCrosswalkStripeStepM = 0.7;
constexpr std::size_t kSignalledApproaches = 3;
constexpr double kThroughRoadBendRad = std::numbers::pi / 4.0;
constexpr double kStraighterByRad = std::numbers::pi / 36.0;
// No boundary line is emitted where an adjacent strip is at most this wide.
// This is the single decision value for degenerate runs.
constexpr double kDegenerateStripWidthM = 0.05;

MarkingStyleId style_for_role(MarkingRole role) {
  if (role == MarkingRole::kCenterLine)
    return builtin_marking_styles::kCenterLine;
  if (role == MarkingRole::kStopLine)
    return builtin_marking_styles::kStopLine;
  if (role == MarkingRole::kCrosswalk)
    return builtin_marking_styles::kCrosswalk;
  return builtin_marking_styles::kWhiteSolid;
}

bool suppressed(const SavedRoadGraph &graph, const AutoMarkingKey &key) {
  return std::any_of(graph.auto_marking_overrides.begin(),
                     graph.auto_marking_overrides.end(),
                     [&key](const AutoMarkingOverride &value) {
                       return value.suppressed && value.key == key;
                     });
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

const DerivedSegment *segment_of(const std::vector<DerivedSegment> &segments,
                                 RoadSegmentId segment_id) {
  const auto found = std::find_if(segments.begin(), segments.end(),
                                  [segment_id](const DerivedSegment &segment) {
                                    return segment.id == segment_id;
                                  });
  return found == segments.end() ? nullptr : &*found;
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
                                              double right_lateral_m) {
  using Out = Result<std::vector<Vec3d>>;
  std::vector<double> laterals{left_lateral_m, right_lateral_m};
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

struct line_track {
  MarkingStyleId style_id{};
  MarkingRole role = MarkingRole::kLaneSeparator;
  std::vector<Vec3d> active_run{};
  std::vector<std::vector<Vec3d>> completed_runs{};
};

void finish_run(line_track &track) {
  if (track.active_run.size() >= 2) {
    track.completed_runs.push_back(std::move(track.active_run));
  }
  track.active_run.clear();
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

// Classify the cases where a section transition cannot decide continuation by
// boundary ID. Never rebind automatically to a nearby boundary.
Result<bool> validate_transition_marking_mapping(const SavedRoadGraph &graph) {
  for (const RoadSegment &segment : graph.segments) {
    if (!segment.transition.has_value())
      continue;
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
  }
  return Result<bool>::Ok(true);
}

struct approach_marks {
  bool stop_line = false;
  bool crosswalk = false;
};

// The bend a vehicle takes going straight on from one approach to the other.
double through_bend_rad(const ResolvedApproach &a, const ResolvedApproach &b) {
  const Vec2d from = internal::normalize({a.tangent.x, a.tangent.y});
  const Vec2d to = internal::normalize({b.tangent.x, b.tangent.y});
  return std::acos(std::clamp(-internal::dot(from, to), -1.0, 1.0));
}

// Approaches are in angular order, as are the returned marks.
std::vector<approach_marks>
decide_approach_marks(const std::vector<const ResolvedApproach *> &approaches,
                      const std::vector<const RoadLayoutTemplate *> &sections) {
  std::vector<approach_marks> marks(approaches.size());
  const auto local = [&sections](std::size_t index) {
    return sections[index]->road_class == RoadClass::kLocal;
  };
  std::size_t local_count = 0;
  for (std::size_t index = 0; index < approaches.size(); ++index)
    local_count += local(index) ? 1 : 0;
  if (local_count < approaches.size()) {
    const bool signalled =
        approaches.size() - local_count >= kSignalledApproaches;
    for (std::size_t index = 0; index < approaches.size(); ++index) {
      marks[index].stop_line = signalled || local(index);
      marks[index].crosswalk = signalled && !local(index);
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
    marks[stem].stop_line = straightest <= kThroughRoadBendRad &&
                            next_straightest - straightest >= kStraighterByRad;
  } else if (approaches.size() == 4) {
    const auto road_width = [&sections](std::size_t index) {
      return std::max(internal::layout_width_m(*sections[index]),
                      internal::layout_width_m(*sections[index + 2]));
    };
    const double difference = road_width(0) - road_width(1);
    if (std::abs(difference) > distance_epsilon) {
      const std::size_t narrow = difference < 0.0 ? 0 : 1;
      marks[narrow].stop_line = true;
      marks[narrow + 2].stop_line = true;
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
  return std::any_of(graph.junction_marking_overrides.begin(),
                     graph.junction_marking_overrides.end(),
                     [&line](const JunctionMarkingOverride &value) {
                       return value.action ==
                                  JunctionMarkingAction::kConnectToApproach &&
                              (value.source == line || value.target == line);
                     }) ||
         std::any_of(graph.boundary_continuations.begin(),
                     graph.boundary_continuations.end(),
                     [&boundary](const BoundaryContinuation &value) {
                       return value.source == boundary ||
                              value.target == boundary;
                     });
}

struct lateral_extent {
  double left_m = 0.0;
  double right_m = 0.0;
};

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

// Where a stop line goes: the lanes that enter the junction, or the whole
// carriageway when nothing on the road separates the two directions.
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
  if (!separated)
    return carriageway_extent(section);
  const LaneTravelDirection entering =
      endpoint_role == EndpointRole::kEnd ? LaneTravelDirection::kAlongSegment
                                          : LaneTravelDirection::kAgainstSegment;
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
Result<bool> derive_segment_markings(const SavedRoadGraph &graph,
                                     const std::vector<DerivedSegment> &segments,
                                     const std::vector<ResolvedConnection> &connections,
                                     std::vector<DerivedMarking> &markings) {
  for (const DerivedSegment &segment : segments) {
    std::vector<const ResolvedApproach *> marked{};
    for (const ResolvedConnection &connection : connections) {
      for (const ResolvedApproach &approach : connection.approaches) {
        if (approach.key.segment_id == segment.id &&
            (approach.stop_line_distance_m.has_value() ||
             approach.crosswalk_distance_m.has_value()))
          marked.push_back(&approach);
      }
    }
    const auto past_stop_line = [&](double distance_m,
                                    std::uint64_t boundary_id,
                                    MarkingRole role) {
      if (role != MarkingRole::kCenterLine &&
          role != MarkingRole::kLaneSeparator)
        return false;
      return std::any_of(
          marked.begin(), marked.end(), [&](const ResolvedApproach *approach) {
            const double from_gate =
                std::abs(distance_m - approach->gate_segment_distance_m);
            const double line_end =
                approach->stop_line_distance_m.has_value()
                    ? std::abs(*approach->stop_line_distance_m -
                               approach->gate_segment_distance_m)
                    : kCrosswalkCenterM + crosswalk_half_length_m;
            return from_gate < line_end - distance_epsilon &&
                   !is_joined_at_gate(graph, approach->key, boundary_id, role);
          });
    };
    std::map<std::pair<std::uint64_t, MarkingRole>, line_track> tracks{};
    for (const double distance : segment.surface_segment_distances_m) {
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
        const MarkingOwner owner{MarkingOwner::Kind::kRoadSegment, segment.id, 0,
                                 0};
        const MarkingTrackKey track_key{segment.id, boundary.boundary_id, role};
        if (suppressed(graph,
                       AutoMarkingKey{owner, role, track_key, std::nullopt})) {
          continue;
        }
        const auto group = std::pair{boundary.boundary_id, role};
        auto [it, inserted] = tracks.emplace(group, line_track{});
        if (inserted) {
          it->second.style_id = boundary.marking.style_id;
          it->second.role = role;
        } else if (it->second.style_id != boundary.marking.style_id) {
          return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                    "conflicting marking policy on boundary");
        }
        const bool degenerate_adjacent_strip =
            std::min(boundary.left_strip_width_m,
                     boundary.right_strip_width_m) <= kDegenerateStripWidthM;
        const bool visible_edge_boundary =
            role == MarkingRole::kCarriagewayEdge &&
            std::max(boundary.left_strip_width_m,
                     boundary.right_strip_width_m) > kDegenerateStripWidthM;
        if (degenerate_adjacent_strip && !visible_edge_boundary) {
          finish_run(it->second);
          continue;
        }
        Result<Vec3d> point =
            segment_point(segment, distance, boundary.marking_lateral_m);
        if (!point.ok)
          return Result<bool>::Fail(point.failure_category, point.error);
        it->second.active_run.push_back(point.value);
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
      for (std::vector<Vec3d> &run : track.completed_runs) {
        DerivedMarking marking{};
        marking.owner =
            MarkingOwner{MarkingOwner::Kind::kRoadSegment, segment.id, 0, 0};
        marking.boundary_id = group.first;
        marking.role = track.role;
        marking.style_id = track.style_id;
        marking.width_m = marking_width_m(track.style_id);
        marking.points = std::move(run);
        markings.push_back(std::move(marking));
      }
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_manual_markings(const SavedRoadGraph &graph,
                                    const std::vector<DerivedSegment> &segments,
                                    std::vector<DerivedMarking> &markings) {
  for (const ManualLineMarking &source : graph.manual_lines) {
    const DerivedSegment *segment =
        segment_of(segments, source.owner_segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "manual line owner alignment is missing");
    }
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kManual, 0, 0, source.id};
    marking.role = MarkingRole::kFree;
    marking.style_id = source.style_id;
    marking.width_m = marking_width_m(source.style_id);
    for (const Vec2d local : FlattenPath(source.path)) {
      Result<Vec3d> point = segment_point(*segment, local.x, local.y);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      marking.points.push_back(point.value);
    }
    if (marking.points.size() >= 2) {
      markings.push_back(std::move(marking));
    }
  }

  for (const ManualAreaMarking &source : graph.manual_areas) {
    const DerivedSegment *segment =
        segment_of(segments, source.owner_segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "manual area owner alignment is missing");
    }
    const double half_width = source.width_m * 0.5;
    const double half_length = source.length_m * 0.5;
    const double c = std::cos(source.rotation_rad);
    const double s = std::sin(source.rotation_rad);
    const auto rotate = [&](Vec2d local) {
      return Vec2d{source.frame_origin.x + local.x * c - local.y * s,
                   source.frame_origin.y + local.x * s + local.y * c};
    };
    const std::array<Vec2d, 4> locals{
        rotate({-half_length, -half_width}),
        rotate({half_length, -half_width}),
        rotate({half_length, half_width}),
        rotate({-half_length, half_width}),
    };
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kManual, 0, 0, source.id};
    marking.role = MarkingRole::kFree;
    marking.style_id = source.style_id;
    marking.width_m = marking_width_m(source.style_id);
    for (const Vec2d local : locals) {
      Result<Vec3d> point = segment_point(*segment, local.x, local.y);
      if (!point.ok)
        return Result<bool>::Fail(point.failure_category, point.error);
      marking.polygon.push_back(point.value);
    }
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool>
derive_connection_boundary_markings(
    const SavedRoadGraph &graph,
    const std::vector<ResolvedConnection> &connections,
    std::vector<DerivedMarking> &markings) {
  for (const ResolvedConnection &connection : connections) {
    const std::vector<ResolvedBoundaryCurve> *curves = nullptr;
    if (connection.kind == NodeConnectionKind::kCorner) {
      curves = &connection.connection_geometry.boundary_curves;
    } else if (connection.kind == NodeConnectionKind::kJunction) {
      curves = &connection.junction_geometry.perimeter_curves;
    } else {
      continue;
    }
    const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0,
                             connection.node_id, 0};
    for (const ResolvedBoundaryCurve &curve : *curves) {
      const BoundaryEndpointKey source_endpoint{
          curve.source_approach.segment_id, curve.source_boundary_id,
          curve.source_approach.endpoint_role};
      const BoundaryEndpointKey target_endpoint{
          curve.target_approach.segment_id, curve.target_boundary_id,
          curve.target_approach.endpoint_role};
      const bool explicitly_connected = std::any_of(
          graph.boundary_continuations.begin(),
          graph.boundary_continuations.end(),
          [&source_endpoint, &target_endpoint](const auto &continuation) {
            return (continuation.source == source_endpoint &&
                    continuation.target == target_endpoint) ||
                   (continuation.source == target_endpoint &&
                    continuation.target == source_endpoint);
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
          find_marked_gate_boundaries(source->gate,
                                      curve.source_boundary_id);
      const std::vector<const SectionBoundarySample *> target_boundaries =
          find_marked_gate_boundaries(target->gate,
                                      curve.target_boundary_id);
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
      if (source_role != target_role ||
          source_boundary->marking.style_id !=
              target_boundary->marking.style_id) {
        return Result<bool>::Fail(
            CommitFailureCategory::kNotImplemented,
            "connection marking role or style changes across the connection");
      }
      const MarkingTrackKey source_track{
          source->key.segment_id, curve.source_boundary_id, source_role};
      const MarkingTrackKey target_track{
          target->key.segment_id, curve.target_boundary_id, target_role};
      const MarkingOwner source_owner{MarkingOwner::Kind::kRoadSegment,
                                      source->key.segment_id, 0, 0};
      const MarkingOwner target_owner{MarkingOwner::Kind::kRoadSegment,
                                      target->key.segment_id, 0, 0};
      if (suppressed(graph,
                     AutoMarkingKey{source_owner, source_role, source_track,
                                    std::nullopt}) ||
          suppressed(graph,
                     AutoMarkingKey{target_owner, target_role, target_track,
                                    std::nullopt})) {
        continue;
      }
      DerivedMarking marking{};
      marking.owner = owner;
      marking.boundary_id = curve.source_boundary_id;
      marking.role = source_role;
      marking.style_id = source_boundary->marking.style_id;
      marking.width_m = marking_width_m(marking.style_id);
      marking.points = curve.marking_points;
      for (Vec3d &point : marking.points)
        point.z += kMarkingElevationM;
      if (marking.points.size() >= 2)
        markings.push_back(std::move(marking));
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_boundary_continuation_markings(
    const SavedRoadGraph &graph,
    const std::vector<ResolvedConnection> &connections,
    const std::vector<DerivedBoundaryPath> &boundary_paths,
    std::vector<DerivedMarking> &markings) {
  for (const BoundaryContinuation &continuation :
       graph.boundary_continuations) {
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
    const auto connection = std::find_if(
        connections.begin(), connections.end(),
        [&source_lookup](const ResolvedConnection &candidate) {
          return candidate.node_id == source_lookup.node_id;
        });
    if (source_lookup.boundary == nullptr || target_lookup.boundary == nullptr ||
        connection == connections.end()) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "boundary continuation marking endpoint is missing");
    }
    const ResolvedApproach *source = find_connection_approach(
        *connection,
        ApproachKey{source_lookup.node_id, continuation.source.segment_id,
                    continuation.source.endpoint_role});
    const ResolvedApproach *target = find_connection_approach(
        *connection,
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
    const double source_z =
        gate_point(source->gate, 0.0, source_boundary.marking_lateral_m).z;
    const double target_z =
        gate_point(target->gate, 0.0, target_boundary.marking_lateral_m).z;
    DerivedMarking marking{};
    marking.owner = MarkingOwner{MarkingOwner::Kind::kJunction, 0,
                                 source_lookup.node_id, 0};
    marking.boundary_id = continuation.source.boundary_id;
    marking.role = role;
    marking.style_id = policy_boundary.marking.style_id;
    marking.width_m = marking_width_m(marking.style_id);
    marking.points.reserve(points.size());
    for (std::size_t index = 0; index < points.size(); ++index) {
      const double t = static_cast<double>(index) /
                       static_cast<double>(points.size() - 1);
      marking.points.push_back(
          Vec3d{points[index].x, points[index].y,
                source_z + (target_z - source_z) * t});
    }
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

Result<bool> derive_junction_markings(const SavedRoadGraph &graph,
                                      const std::vector<DerivedSegment> &segments,
                                      const std::vector<ResolvedConnection> &connections,
                                      std::vector<DerivedMarking> &markings) {
  for (const ResolvedConnection &connection : connections) {
    const MarkingOwner owner{MarkingOwner::Kind::kJunction, 0,
                             connection.node_id, 0};
    for (const ApproachKey &key : connection.ordered_approaches) {
      const ResolvedApproach *approach =
          find_connection_approach(connection, key);
      if (approach == nullptr || (!approach->stop_line_distance_m.has_value() &&
                                  !approach->crosswalk_distance_m.has_value()))
        continue;
      const DerivedSegment *segment = segment_of(segments, key.segment_id);
      const RoadLayoutTemplate *layout =
          find_template(graph, approach->endpoint_template_id);
      if (segment == nullptr || layout == nullptr) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "junction marking approach is missing");
      }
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
          stop.style_id = builtin_marking_styles::kStopLine;
          stop.width_m = marking_width_m(stop.style_id);
          Result<std::vector<Vec3d>> points = cross_section_line(
              *segment, distance_m, *section, extent.left_m, extent.right_m);
          if (!points.ok)
            return Result<bool>::Fail(points.failure_category, points.error);
          stop.points = std::move(points.value);
          markings.push_back(std::move(stop));
        }
      }
      if (!approach->crosswalk_distance_m.has_value())
        continue;
      const double near_m =
          *approach->crosswalk_distance_m - crosswalk_half_length_m;
      const double far_m =
          *approach->crosswalk_distance_m + crosswalk_half_length_m;
      const SectionEvaluation *section = FindSectionAt(*segment, near_m);
      if (section == nullptr) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                  "crosswalk section is missing");
      }
      const lateral_extent extent = carriageway_extent(*section);
      for (double lateral = extent.left_m + kCrosswalkStripeHalfWidthM;
           lateral + kCrosswalkStripeHalfWidthM <= extent.right_m;
           lateral += kCrosswalkStripeStepM) {
        DerivedMarking stripe{};
        stripe.owner = owner;
        stripe.role = MarkingRole::kCrosswalk;
        stripe.style_id = builtin_marking_styles::kCrosswalk;
        stripe.width_m = marking_width_m(stripe.style_id);
        const double left_m = lateral - kCrosswalkStripeHalfWidthM;
        const double right_m = lateral + kCrosswalkStripeHalfWidthM;
        for (const Vec2d corner :
             {Vec2d{near_m, left_m}, Vec2d{far_m, left_m},
              Vec2d{far_m, right_m}, Vec2d{near_m, right_m}}) {
          const Result<Vec3d> point =
              segment_point(*segment, corner.x, corner.y);
          if (!point.ok)
            return Result<bool>::Fail(point.failure_category, point.error);
          stripe.polygon.push_back(point.value);
        }
        markings.push_back(std::move(stripe));
      }
    }
  }
  return Result<bool>::Ok(true);
}

// Lines only cross a junction when the user names both endpoints. Nothing is
// inferred from angles, distance or approach order.
Result<bool>
derive_junction_override_markings(const SavedRoadGraph &graph,
                                  const std::vector<ResolvedConnection> &connections,
                                  std::vector<DerivedMarking> &markings) {
  for (const JunctionMarkingOverride &override :
       graph.junction_marking_overrides) {
    if (override.action != JunctionMarkingAction::kConnectToApproach)
      continue;
    if (!override.target.has_value()) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "junction marking override target is missing");
    }
    const auto connection =
        std::find_if(connections.begin(), connections.end(),
                     [&override](const ResolvedConnection &candidate) {
                       return candidate.node_id == override.node_id &&
                              candidate.kind == NodeConnectionKind::kJunction;
                     });
    if (connection == connections.end()) {
      return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                "junction marking override has no junction");
    }
    const auto approach_of = [&connection](const ApproachKey &key) {
      return std::find_if(connection->approaches.begin(),
                          connection->approaches.end(),
                          [&key](const ResolvedApproach &approach) {
                            return approach.key == key;
                          });
    };
    const auto source = approach_of(override.source.approach);
    const auto target = approach_of(override.target->approach);
    if (source == connection->approaches.end() ||
        target == connection->approaches.end()) {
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
    marking.style_id = style_for_role(override.source.role);
    marking.width_m = marking_width_m(marking.style_id);
    marking.points = {
        gate_point(source->gate, 0.0, source_boundary->marking_lateral_m),
        gate_point(target->gate, 0.0, target_boundary->marking_lateral_m)};
    markings.push_back(std::move(marking));
  }
  return Result<bool>::Ok(true);
}

} // namespace

Result<bool>
resolve_approach_marks(const SavedRoadGraph &graph,
                       const std::vector<DerivedSegment> &segments,
                       std::vector<ResolvedConnection> &connections) {
  struct marked_approach {
    ResolvedApproach *approach = nullptr;
    approach_marks marks{};
  };
  std::vector<marked_approach> marked{};
  std::map<RoadSegmentId, std::pair<double, double>> surfaces{};
  for (const DerivedSegment &segment : segments)
    surfaces[segment.id] = {0.0, segment.length_m};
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
      auto &surface = surfaces[key.segment_id];
      (key.endpoint_role == EndpointRole::kStart ? surface.first
                                                 : surface.second) =
          approach->gate_segment_distance_m;
      approaches.push_back(approach);
      layouts.push_back(layout);
    }
    if (connection.kind != NodeConnectionKind::kJunction)
      continue;
    const std::vector<approach_marks> decided =
        decide_approach_marks(approaches, layouts);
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
      if (!marks.stop_line && !marks.crosswalk)
        continue;
      const auto found = std::find_if(
          connection.approaches.begin(), connection.approaches.end(),
          [&key](const ResolvedApproach &approach) {
            return approach.key == key;
          });
      marked.push_back({&*found, marks});
    }
  }
  const double stop_half_m =
      0.5 * marking_width_m(builtin_marking_styles::kStopLine);
  const double crosswalk_end_m = kCrosswalkCenterM + crosswalk_half_length_m;
  for (const marked_approach &item : marked) {
    ResolvedApproach &approach = *item.approach;
    const RoadSegmentId id = approach.key.segment_id;
    const auto sharing = std::count_if(
        marked.begin(), marked.end(), [id](const marked_approach &other) {
          return other.approach->key.segment_id == id;
        });
    const double room_m = (surfaces[id].second - surfaces[id].first) /
                          static_cast<double>(sharing);
    const double inward =
        approach.key.endpoint_role == EndpointRole::kStart ? 1.0 : -1.0;
    const double least_m =
        item.marks.stop_line
            ? crosswalk_end_m + kLeastStopLineBeforeCrosswalkM + 2.0 * stop_half_m
            : crosswalk_end_m;
    const bool crosswalk = item.marks.crosswalk && room_m >= least_m;
    if (crosswalk) {
      approach.crosswalk_distance_m =
          approach.gate_segment_distance_m + inward * kCrosswalkCenterM;
    }
    const double stop_m =
        crosswalk ? std::min(crosswalk_end_m + kStopLineBeforeCrosswalkM +
                                 stop_half_m,
                             room_m - stop_half_m)
                  : kStopLineCenterM;
    if (item.marks.stop_line && stop_m + stop_half_m <= room_m) {
      approach.stop_line_distance_m =
          approach.gate_segment_distance_m + inward * stop_m;
    }
  }
  return Result<bool>::Ok(true);
}

Result<std::vector<DerivedMarking>>
derive_markings(const SavedRoadGraph &graph,
                const std::vector<DerivedSegment> &segments,
                const std::vector<ResolvedConnection> &connections,
                const std::vector<DerivedBoundaryPath> &boundary_paths) {
  using Out = Result<std::vector<DerivedMarking>>;
  const Result<bool> mapping = validate_transition_marking_mapping(graph);
  if (!mapping.ok)
    return Out::Fail(mapping.failure_category, mapping.error);

  std::vector<DerivedMarking> markings{};
  Result<bool> step = derive_segment_markings(graph, segments, connections, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);
  step = derive_manual_markings(graph, segments, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);
  step = derive_connection_boundary_markings(graph, connections, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);
  step = derive_boundary_continuation_markings(
      graph, connections, boundary_paths, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);
  step = derive_junction_markings(graph, segments, connections, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);
  step = derive_junction_override_markings(graph, connections, markings);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);

  for (const DerivedMarking &marking : markings) {
    if (!IsKnownMarkingStyle(marking.style_id)) {
      return Out::Fail(CommitFailureCategory::kInternalError, "derived marking style is unknown");
    }
  }
  return Out::Ok(std::move(markings));
}

} // namespace city::road::generation
