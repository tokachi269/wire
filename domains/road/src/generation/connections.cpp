#include "generation.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/junction.hpp"
#include "../geometry/section.hpp"
#include "../geometry/side_profile.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <tuple>
#include <unordered_map>

namespace city::road::generation {
namespace {

using internal::cross;
using internal::dot;
using internal::find_approach_override;
using internal::find_node;
using internal::find_policy_override;
using internal::find_segment;
using internal::find_template;
using internal::find_transition;
using internal::inward_tangent;
using internal::is_finite;
using internal::magnitude;
using internal::normalize;
using internal::scale;
using internal::distance_epsilon;
using internal::surface_sample_step_m;
using internal::subtract;
using internal::tangent_at;
using internal::to3;

struct policy {
  double straight_tolerance_rad = 5.0 * std::numbers::pi / 180.0;
  double curve_control_factor = 0.45;
  double parallel_sine_tolerance = 1e-3;
  std::size_t maximum_approaches = 6;
  // Tokyo Building Safety Ordinance, article 2
  double corner_cut_m = 2.0;
  double corner_cut_road_width_m = 6.0;
  double corner_cut_angle_rad = 120.0 * std::numbers::pi / 180.0;
  // Lines folded at a sharper turn would run far past the road, and at a
  // blunter one hardly meet.
  double least_fold_angle_rad = 60.0 * std::numbers::pi / 180.0;
  double most_fold_angle_rad = 155.0 * std::numbers::pi / 180.0;
  double before_fold_m = 0.3;
  // Of a walkway's width, what the straight edge behind it may leave at a corner.
  double walkway_kept = 0.9;
  // Hokuriku Regional Bureau design manual, table 2.3
  double landing_m = 6.0;
  double crossing_through_cosine = 0.7;
  // As much as a road tilts for drainage anyway.
  double lesser_cross_slope = 0.02;
};

constexpr policy rules{};

struct ordered_approach {
  ApproachKey key{};
  Vec2d tangent{};
  Vec2d chord{};
  std::int64_t angle_key = 0;
};

std::int64_t angle_key(Vec2d tangent) {
  constexpr double scale_factor = 1.0e12;
  return static_cast<std::int64_t>(std::llround(
      (std::atan2(tangent.y, tangent.x) + std::numbers::pi) * scale_factor));
}

bool approach_key_less(const ApproachKey &a, const ApproachKey &b) {
  return std::tie(a.node_id, a.segment_id, a.endpoint_role) <
         std::tie(b.node_id, b.segment_id, b.endpoint_role);
}

RoadLayoutTemplateId endpoint_template_id(const SavedRoadGraph &graph,
                                            const RoadSegment &segment,
                                            const ApproachKey &key) {
  if (!segment.transition.has_value())
    return segment.layout_template;
  const RoadLayoutTransition *transition =
      find_transition(graph, *segment.transition);
  if (transition == nullptr)
    return 0;
  return key.endpoint_role == EndpointRole::kStart ? transition->from_template
                                                   : transition->to_template;
}

struct endpoint_side_reaches {
  double left_m = 0.0;
  double right_m = 0.0;
  double left_walkway_m = 0.0;
  double right_walkway_m = 0.0;
};

endpoint_side_reaches endpoint_reaches(const SavedRoadGraph &graph,
                                       const RoadSegment &segment,
                                       const ApproachKey &key) {
  const RoadLayoutTemplate *section =
      find_template(graph, endpoint_template_id(graph, segment, key));
  if (section == nullptr)
    return {};
  const double width = internal::layout_width_m(*section);
  const double offset = section->alignment_offset_from_left_m;
  // A layout lists its strips from the right of the way it is drawn.
  const endpoint_side_reaches along_segment{
      width - offset, offset, internal::walkway_behind_kerb_m(*section, RoadSide::kLeft),
      internal::walkway_behind_kerb_m(*section, RoadSide::kRight)};
  if (key.endpoint_role == EndpointRole::kStart)
    return along_segment;
  return endpoint_side_reaches{along_segment.right_m, along_segment.left_m,
                               along_segment.right_walkway_m,
                               along_segment.left_walkway_m};
}

struct signed_reach {
  double outer_m = 0.0;
  double kerb_m = 0.0;
};

signed_reach signed_endpoint_reach_toward(const SavedRoadGraph &graph,
                                          const RoadSegment &segment,
                                          const ordered_approach &from,
                                          const ordered_approach &toward) {
  const endpoint_side_reaches reaches =
      endpoint_reaches(graph, segment, from.key);
  if (cross(from.tangent, toward.tangent) > 0.0)
    return {reaches.left_m, reaches.left_m - reaches.left_walkway_m};
  return {-reaches.right_m, reaches.right_walkway_m - reaches.right_m};
}

bool takes_corner_cut(const SavedRoadGraph &graph, const RoadSegment &segment,
                      const ApproachKey &key) {
  const RoadLayoutTemplate *section =
      find_template(graph, endpoint_template_id(graph, segment, key));
  return section != nullptr && section->road_class == RoadClass::kLocal &&
         internal::layout_width_m(*section) <
             rules.corner_cut_road_width_m - distance_epsilon;
}

bool leaves_the_same_way(const ordered_approach &a, const ordered_approach &b) {
  return std::abs(cross(a.tangent, b.tangent)) <=
             rules.parallel_sine_tolerance &&
         dot(a.tangent, b.tangent) > 0.0;
}

// Tangents cannot order roads that leave together, so their chords do. The
// pass wraps around because the angle order breaks at its own zero.
void order_shared_tangents(std::vector<ordered_approach> &ordered) {
  const auto side_of = [](const ordered_approach &approach) {
    return std::atan2(cross(approach.tangent, approach.chord),
                      dot(approach.tangent, approach.chord));
  };
  for (std::size_t pass = 1; pass < ordered.size(); ++pass) {
    for (std::size_t index = 0; index < ordered.size(); ++index) {
      ordered_approach &right = ordered[index];
      ordered_approach &left = ordered[(index + 1) % ordered.size()];
      if (leaves_the_same_way(right, left) &&
          side_of(left) < side_of(right) - distance_epsilon)
        std::swap(right, left);
    }
  }
}

struct parting {
  double distance_m = 0.0;
  double gap_m = 0.0;
};

// Where the facing outer edges of two roads that leave together stand
// `wanted_gap_m` apart, or as far apart as they ever get.
Result<parting> find_parting(const DerivedSegment &right,
                             const ApproachKey &right_key, double right_reach_m,
                             const DerivedSegment &left,
                             const ApproachKey &left_key, double left_reach_m,
                             double wanted_gap_m) {
  using Out = Result<parting>;
  constexpr double step_m = 0.5;
  const auto gap_at = [&](double distance_m) -> Result<double> {
    const auto away_frame = [distance_m](const DerivedSegment &segment,
                                         const ApproachKey &key) {
      const bool starts = key.endpoint_role == EndpointRole::kStart;
      Result<RoadFrame> frame = road_frame_at(
          segment, starts ? distance_m : segment.length_m - distance_m);
      if (frame.ok && !starts) {
        frame.value.lateral.x = -frame.value.lateral.x;
        frame.value.lateral.y = -frame.value.lateral.y;
      }
      return frame;
    };
    const Result<RoadFrame> a = away_frame(right, right_key);
    const Result<RoadFrame> b = away_frame(left, left_key);
    if (!a.ok || !b.ok) {
      const auto &failed = a.ok ? b : a;
      return Result<double>::Fail(failed.failure_category, failed.error);
    }
    const Vec2d a_left{a.value.lateral.x, a.value.lateral.y};
    const Vec2d b_left{b.value.lateral.x, b.value.lateral.y};
    const Vec2d between{
        b.value.position.x - b_left.x * left_reach_m -
            (a.value.position.x + a_left.x * right_reach_m),
        b.value.position.y - b_left.y * left_reach_m -
            (a.value.position.y + a_left.y * right_reach_m)};
    return Result<double>::Ok(
        dot(between, normalize(internal::add(a_left, b_left))));
  };
  const double length_m = std::min(right.length_m, left.length_m);
  const int steps = std::max(1, static_cast<int>(std::ceil(length_m / step_m)));
  parting widest{0.0, -std::numeric_limits<double>::infinity()};
  double previous_m = 0.0;
  for (int step = 1; step <= steps; ++step) {
    const double distance_m = length_m * step / steps;
    const Result<double> gap = gap_at(distance_m);
    if (!gap.ok)
      return Out::Fail(gap.failure_category, gap.error);
    if (gap.value > widest.gap_m)
      widest = {distance_m, gap.value};
    if (gap.value >= wanted_gap_m) {
      double near_m = previous_m;
      double far_m = distance_m;
      for (int halving = 0; halving < 40; ++halving) {
        const double middle_m = 0.5 * (near_m + far_m);
        const Result<double> middle = gap_at(middle_m);
        if (!middle.ok)
          return Out::Fail(middle.failure_category, middle.error);
        (middle.value >= wanted_gap_m ? far_m : near_m) = middle_m;
      }
      return Out::Ok({far_m, wanted_gap_m});
    }
    previous_m = distance_m;
  }
  if (widest.gap_m <= distance_epsilon) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "roads that leave a junction the same way never part");
  }
  return Out::Ok(widest);
}

struct junction_corner_resolution {
  ResolvedJunctionCorner corner{};
  bool folds = false;
  double first_setback_m = 0.0;
  double second_setback_m = 0.0;
};

const DerivedSegment *segment_of(const SegmentIndex &segments,
                                 RoadSegmentId segment_id) {
  return segments.find(segment_id);
}

Result<junction_corner_resolution> resolve_junction_corner(
    const SavedRoadGraph &graph, const SegmentIndex &segments,
    const ordered_approach &first, const ordered_approach &second) {
  using Out = Result<junction_corner_resolution>;
  const RoadSegment *first_segment = find_segment(graph, first.key.segment_id);
  const RoadSegment *second_segment =
      find_segment(graph, second.key.segment_id);
  const DerivedSegment *first_derived =
      segment_of(segments, first.key.segment_id);
  const DerivedSegment *second_derived =
      segment_of(segments, second.key.segment_id);
  if (first_segment == nullptr || second_segment == nullptr ||
      first_derived == nullptr || second_derived == nullptr) {
    return Out::Fail(CommitFailureCategory::kInternalError,
                     "road junction corner source segment is missing");
  }
  junction_corner_resolution resolved{};
  resolved.corner.first_approach = first.key;
  resolved.corner.second_approach = second.key;
  resolved.corner.radius_m =
      std::min(first_segment->corner_radius_m, second_segment->corner_radius_m);

  if (leaves_the_same_way(first, second)) {
    const Result<parting> parted = find_parting(
        *first_derived, first.key,
        endpoint_reaches(graph, *first_segment, first.key).left_m,
        *second_derived, second.key,
        endpoint_reaches(graph, *second_segment, second.key).right_m,
        2.0 * resolved.corner.radius_m);
    if (!parted.ok)
      return Out::Fail(parted.failure_category, parted.error);
    resolved.corner.radius_m = 0.5 * parted.value.gap_m;
    resolved.first_setback_m = parted.value.distance_m;
    resolved.second_setback_m = parted.value.distance_m;
    return Out::Ok(resolved);
  }
  const double sine = cross(first.tangent, second.tangent);
  if (std::abs(sine) <= rules.parallel_sine_tolerance) {
    return Out::Ok(resolved);
  }
  resolved.corner.holds_a_site = sine > 0.0;
  const ApproachGeometryOverride *asked = find_approach_override(graph, first.key);
  const CornerCut choice = asked != nullptr && resolved.corner.holds_a_site
                               ? asked->left_corner
                               : CornerCut::kAuto;

  const Vec2d first_lateral{-first.tangent.y, first.tangent.x};
  const Vec2d second_lateral{-second.tangent.y, second.tangent.x};
  const signed_reach first_reach =
      signed_endpoint_reach_toward(graph, *first_segment, first, second);
  const signed_reach second_reach =
      signed_endpoint_reach_toward(graph, *second_segment, second, first);
  // How far along each road its line meets the other's.
  const auto meeting_m = [&](double first_reach_m, double second_reach_m) {
    const Vec2d delta = subtract(scale(second_lateral, second_reach_m),
                                 scale(first_lateral, first_reach_m));
    return std::pair{cross(delta, second.tangent) / sine,
                     cross(delta, first.tangent) / sine};
  };
  const auto [first_sharp_m, second_sharp_m] =
      meeting_m(first_reach.outer_m, second_reach.outer_m);
  if (!is_finite(first_sharp_m) || !is_finite(second_sharp_m)) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road junction side-line intersection is not finite");
  }

  const double angle =
      std::acos(std::clamp(dot(first.tangent, second.tangent), -1.0, 1.0));
  const double half_angle_tangent = std::tan(angle * 0.5);
  if (half_angle_tangent <= rules.parallel_sine_tolerance) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road junction corner angle is too small");
  }
  const bool cut_by_rule = angle < rules.corner_cut_angle_rad &&
                           takes_corner_cut(graph, *first_segment, first.key) &&
                           takes_corner_cut(graph, *second_segment, second.key);
  const double half_angle_sine = std::sin(angle * 0.5);
  const double first_walkway_m = std::abs(first_reach.outer_m - first_reach.kerb_m);
  const double second_walkway_m = std::abs(second_reach.outer_m - second_reach.kerb_m);
  // A lane between houses opens onto a street through a square corner. Only its
  // meeting with another lane is cut for cars to see round.
  const bool opens_onto_walkway =
      choice == CornerCut::kAuto &&
      (first_walkway_m > distance_epsilon) != (second_walkway_m > distance_epsilon) &&
      (first_walkway_m > distance_epsilon
           ? takes_corner_cut(graph, *second_segment, second.key)
           : takes_corner_cut(graph, *first_segment, first.key));
  const CornerCut wanted = opens_onto_walkway ? CornerCut::kNone : choice;
  if ((!cut_by_rule || choice != CornerCut::kAuto) && std::max(first_walkway_m, second_walkway_m) > distance_epsilon &&
      (first_sharp_m > 0.0 || second_sharp_m > 0.0)) {
    // The kerb is round, and the edge of the site runs straight behind it. Where
    // that would pinch the walkway it is cut, as short as the walkway allows.
    const auto [first_kerb_m, second_kerb_m] =
        meeting_m(first_reach.kerb_m, second_reach.kerb_m);
    // Between nearly straight roads the kerbs meet at infinity, so the kerb
    // then turns with what room there is.
    const double farthest_m = 2.0 * std::max(first_walkway_m, second_walkway_m);
    const double first_outer_m = std::max(0.0, first_sharp_m);
    const double second_outer_m = std::max(0.0, second_sharp_m);
    const double first_behind_m = std::min(first_kerb_m - first_outer_m, farthest_m);
    const double second_behind_m = std::min(second_kerb_m - second_outer_m, farthest_m);
    const double room_m =
        std::min(first_derived->length_m - first_outer_m - std::max(0.0, first_behind_m),
                 second_derived->length_m - second_outer_m - std::max(0.0, second_behind_m));
    if (std::min(first_derived->length_m - first_outer_m,
                 second_derived->length_m - second_outer_m) < -distance_epsilon) {
      return Out::Fail(CommitFailureCategory::kNotImplemented,
                       "road approach setback exceeds the segment length");
    }
    if (wanted == CornerCut::kNone) {
      // Nothing is taken off the site, so the kerb has to leave the walkway room.
      resolved.corner.radius_m = std::min(
          resolved.corner.radius_m,
          internal::kerb_radius_beside_square_site(first_walkway_m, second_walkway_m, angle));
    }
    const double turn_m = std::min(resolved.corner.radius_m / half_angle_tangent,
                                   std::max(0.0, room_m));
    const double radius_m = turn_m * half_angle_tangent;
    const auto cut_from_m = [&](double behind_m, double walkway_m) {
      if (radius_m <= walkway_m)
        return 0.0;
      const double kept_m = radius_m - rules.walkway_kept * walkway_m;
      const double off_m = radius_m - walkway_m;
      return behind_m + turn_m - std::sqrt(kept_m * kept_m - off_m * off_m);
    };
    double leg_m = 0.0;
    if (wanted != CornerCut::kNone) {
      leg_m = std::max({0.0, cut_from_m(first_behind_m, first_walkway_m),
                        cut_from_m(second_behind_m, second_walkway_m)});
    }
    if (wanted == CornerCut::kCut) {
      const double asked_m = rules.corner_cut_m / (2.0 * half_angle_sine);
      const double most_m = std::min(first_derived->length_m - first_outer_m,
                                     second_derived->length_m - second_outer_m);
      leg_m = std::max(leg_m, std::min(asked_m, most_m));
    }
    resolved.corner.radius_m = radius_m;
    resolved.corner.cut_m = leg_m * 2.0 * half_angle_sine;
    resolved.corner.first_has_walkway = first_walkway_m > distance_epsilon;
    resolved.corner.second_has_walkway = second_walkway_m > distance_epsilon;
    resolved.first_setback_m =
        first_outer_m + std::max({0.0, leg_m, first_behind_m + turn_m});
    resolved.second_setback_m =
        second_outer_m + std::max({0.0, leg_m, second_behind_m + turn_m});
    return Out::Ok(resolved);
  }
  const bool cut = choice == CornerCut::kCut ||
                   (choice == CornerCut::kAuto && cut_by_rule);
  if (choice == CornerCut::kNone)
    resolved.corner.radius_m = 0.0;
  double tangent_extension_m =
      cut ? rules.corner_cut_m / (2.0 * half_angle_sine)
          : resolved.corner.radius_m / half_angle_tangent;
  const double first_sharp_setback_m = std::max(0.0, first_sharp_m);
  const double second_sharp_setback_m = std::max(0.0, second_sharp_m);
  const double first_radius_room_m =
      first_derived->length_m - first_sharp_setback_m;
  const double second_radius_room_m =
      second_derived->length_m - second_sharp_setback_m;
  const double radius_room_m =
      std::min(first_radius_room_m, second_radius_room_m);
  if (radius_room_m < -distance_epsilon) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road approach setback exceeds the segment length");
  }
  tangent_extension_m =
      std::min(tangent_extension_m, std::max(0.0, radius_room_m));
  resolved.corner.radius_m =
      cut ? 0.0 : tangent_extension_m * half_angle_tangent;
  resolved.corner.cut_m =
      cut ? tangent_extension_m * 2.0 * half_angle_sine : 0.0;
  resolved.first_setback_m = first_sharp_setback_m + tangent_extension_m;
  resolved.second_setback_m = second_sharp_setback_m + tangent_extension_m;
  return Out::Ok(resolved);
}

Result<junction_corner_resolution> resolve_degree_two_corner(
    const SavedRoadGraph &graph, const SegmentIndex &segments,
    const ordered_approach &first, const ordered_approach &second) {
  using Out = Result<junction_corner_resolution>;
  const RoadSegment *first_segment = find_segment(graph, first.key.segment_id);
  const RoadSegment *second_segment = find_segment(graph, second.key.segment_id);
  const DerivedSegment *first_derived =
      segment_of(segments, first.key.segment_id);
  const DerivedSegment *second_derived =
      segment_of(segments, second.key.segment_id);
  if (first_segment == nullptr || second_segment == nullptr ||
      first_derived == nullptr || second_derived == nullptr) {
    return Out::Fail(CommitFailureCategory::kInternalError,
                     "road corner source segment is missing");
  }

  junction_corner_resolution resolved{};
  resolved.corner.first_approach = first.key;
  resolved.corner.second_approach = second.key;
  resolved.corner.radius_m =
      std::min(first_segment->corner_radius_m, second_segment->corner_radius_m);

  const double sine = cross(first.tangent, second.tangent);
  if (std::abs(sine) <= rules.parallel_sine_tolerance) {
    return Out::Ok(resolved);
  }
  const double angle = std::acos(
      std::clamp(dot(first.tangent, second.tangent), -1.0, 1.0));
  const endpoint_side_reaches first_reaches =
      endpoint_reaches(graph, *first_segment, first.key);
  const endpoint_side_reaches second_reaches =
      endpoint_reaches(graph, *second_segment, second.key);
  // A lane between houses follows the edges of their sites, which are straight.
  const bool folds = angle >= rules.least_fold_angle_rad &&
                     angle <= rules.most_fold_angle_rad &&
                     takes_corner_cut(graph, *first_segment, first.key) &&
                     takes_corner_cut(graph, *second_segment, second.key);
  if (folds)
    resolved.corner.radius_m = 0.0;
  const double turn_angle = std::numbers::pi - angle;
  const double turn_half_tangent = std::tan(turn_angle * 0.5);
  const double full_section_reach =
      std::max(std::max(first_reaches.left_m, first_reaches.right_m),
               std::max(second_reaches.left_m, second_reaches.right_m));
  double max_radius_m = resolved.corner.radius_m;
  const auto limit_radius = [&](double limit) {
    max_radius_m = std::min(max_radius_m, limit);
  };
  if (turn_half_tangent > rules.parallel_sine_tolerance) {
    limit_radius(first_derived->length_m / turn_half_tangent -
                 full_section_reach);
    limit_radius(second_derived->length_m / turn_half_tangent -
                 full_section_reach);
  }
  if (max_radius_m < -distance_epsilon) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road approach setback exceeds the segment length");
  }
  resolved.corner.radius_m = std::max(0.0, max_radius_m);

  const double full_section_setback =
      (resolved.corner.radius_m + full_section_reach) * turn_half_tangent;
  // Between roads of unlike width the lines meet farther along the narrow one.
  const auto setback_on = [&](const DerivedSegment &road, const endpoint_side_reaches &own,
                              const endpoint_side_reaches &other) {
    if (!folds)
      return full_section_setback;
    const double along = std::cos(turn_angle);
    const double own_m = along > 0.0 ? std::min(own.left_m, own.right_m) : std::max(own.left_m, own.right_m);
    const double meet_m = (std::max(other.left_m, other.right_m) - own_m * along) / std::sin(turn_angle);
    return std::min(std::max(full_section_setback, meet_m) + rules.before_fold_m, road.length_m);
  };
  resolved.folds = folds;
  resolved.first_setback_m = setback_on(*first_derived, first_reaches, second_reaches);
  resolved.second_setback_m = setback_on(*second_derived, second_reaches, first_reaches);
  return Out::Ok(resolved);
}

const ResolvedApproach *approach_of(const ResolvedConnection &connection,
                                   const ApproachKey &key) {
  const auto found =
      std::find_if(connection.approaches.begin(), connection.approaches.end(),
                   [&key](const ResolvedApproach &approach) {
                     return approach.key == key;
                   });
  return found == connection.approaches.end() ? nullptr : &*found;
}

Result<internal::LaneSectionPosition>
lane_section_position(const LaneBand &lane, const SectionEvaluation &section) {
  RoadLayoutTemplate resolved{};
  resolved.strips.push_back(RoadLayoutStrip{lane.surface_strip_id});
  const Result<internal::LaneSectionPosition> position =
      internal::lane_position(resolved, lane, section);
  return position.ok
             ? Result<internal::LaneSectionPosition>::Ok(position.value)
             : Result<internal::LaneSectionPosition>::Fail(
                   position.failure_category, position.error);
}

Result<double> lane_lateral(const LaneBand &lane,
                            const SectionEvaluation &section) {
  const Result<internal::LaneSectionPosition> position =
      lane_section_position(lane, section);
  return position.ok
             ? Result<double>::Ok(position.value.lateral_m)
             : Result<double>::Fail(position.failure_category, position.error);
}

Result<double> boundary_lateral(BoundaryId id,
                                const SectionEvaluation &section) {
  double minimum = std::numeric_limits<double>::infinity();
  double maximum = -std::numeric_limits<double>::infinity();
  for (const SectionBoundarySample &boundary : section.boundaries) {
    if (boundary.boundary_id != id)
      continue;
    minimum = std::min(minimum, boundary.lateral_m);
    maximum = std::max(maximum, boundary.lateral_m);
  }
  if (!std::isfinite(minimum) || !std::isfinite(maximum)) {
    return Result<double>::Fail(CommitFailureCategory::kInternalError,
                                "connected boundary sample is missing");
  }
  return Result<double>::Ok((minimum + maximum) * 0.5);
}

Vec2d endpoint_point(const ResolvedApproach &approach, double lateral_m) {
  const double section_sign =
      approach.key.endpoint_role == EndpointRole::kStart ? 1.0 : -1.0;
  return Vec2d{approach.gate.position.x +
                   approach.gate.lateral.x * lateral_m * section_sign,
               approach.gate.position.y +
               approach.gate.lateral.y * lateral_m * section_sign};
}

Vec3d endpoint_lane_point(const ResolvedApproach &approach,
                          const internal::LaneSectionPosition &position) {
  const double section_sign =
      approach.key.endpoint_role == EndpointRole::kStart ? 1.0 : -1.0;
  return Vec3d{
      approach.gate.position.x +
          approach.gate.lateral.x * position.lateral_m * section_sign +
          approach.gate.normal.x * position.height_m,
      approach.gate.position.y +
          approach.gate.lateral.y * position.lateral_m * section_sign +
          approach.gate.normal.y * position.height_m,
      approach.gate.position.z +
          approach.gate.lateral.z * position.lateral_m * section_sign +
          approach.gate.normal.z * position.height_m,
  };
}

Result<std::vector<Vec3d>>
sample_lane_path_points(const ResolvedConnection &connection, const Path &path,
                                                   double length_m,
                                                   Vec3d start,
                                                   Vec3d end) {
  constexpr int kLanePathSamples = 16;
  std::vector<Vec3d> points{};
  points.reserve(static_cast<std::size_t>(kLanePathSamples + 1));
  for (int index = 0; index <= kLanePathSamples; ++index) {
    const double t = static_cast<double>(index) /
                     static_cast<double>(kLanePathSamples);
    const double distance_m = length_m * t;
    const Result<Vec2d> xy = EvaluatePath(path, distance_m);
    if (!xy.ok) {
      return Result<std::vector<Vec3d>>::Fail(xy.failure_category, xy.error);
    }
    points.push_back(point_across(connection, start, end, xy.value, t));
  }
  return Result<std::vector<Vec3d>>::Ok(std::move(points));
}

Path connect_g1_endpoint_points(const ResolvedApproach &source,
                                double source_lateral_m,
                                const ResolvedApproach &target,
                                double target_lateral_m) {
  const Vec2d start = endpoint_point(source, source_lateral_m);
  const Vec2d end = endpoint_point(target, target_lateral_m);
  const Vec2d source_motion{-source.tangent.x, -source.tangent.y};
  const Vec2d target_motion{target.tangent.x, target.tangent.y};
  const double control = std::hypot(end.x - start.x, end.y - start.y) / 3.0;
  return MakePath({MakeBezier(
      start, internal::add(start, scale(source_motion, control)),
      subtract(end, scale(target_motion, control)), end)});
}

// The strips an island could stand on where a road ends.
std::vector<std::uint64_t> medians_of(const SavedRoadGraph &graph,
                                      const ApproachKey &key) {
  std::vector<std::uint64_t> ids{};
  const RoadSegment *segment = find_segment(graph, key.segment_id);
  const RoadLayoutTemplate *layout =
      segment == nullptr
          ? nullptr
          : find_template(graph, endpoint_template_id(graph, *segment, key));
  if (layout == nullptr)
    return ids;
  for (const auto &strip : layout->strips) {
    if (strip.function == StripFunction::kMedian)
      ids.push_back(strip.id);
  }
  std::ranges::sort(ids);
  return ids;
}

Path resolve_lane_transition_path(const ResolvedApproach &source,
                                  double source_lateral_m,
                                  const ResolvedApproach &target,
                                  double target_lateral_m) {
  return connect_g1_endpoint_points(source, source_lateral_m, target,
                                    target_lateral_m);
}

Result<Path> resolve_junction_movement_path(
    const ResolvedConnection &connection, const ResolvedApproach &source,
    double source_lateral_m, const ResolvedApproach &target,
    double target_lateral_m) {
  if (connection.kind != NodeConnectionKind::kJunction) {
    return Result<Path>::Fail(
        CommitFailureCategory::kNotImplemented,
        "lane junction movement requires a junction connection");
  }
  return Result<Path>::Ok(connect_g1_endpoint_points(
      source, source_lateral_m, target, target_lateral_m));
}

double minimum_radius(const Path &path) {
  if (path.spans.empty())
    return 0.0;
  const BezierSpan &span = path.spans.front();
  double minimum = std::numeric_limits<double>::infinity();
  for (int index = 0; index <= 24; ++index) {
    const double t = static_cast<double>(index) / 24.0;
    const double u = 1.0 - t;
    const Vec2d first{
        3.0 * u * u * (span.p1.x - span.p0.x) +
            6.0 * u * t * (span.p2.x - span.p1.x) +
            3.0 * t * t * (span.p3.x - span.p2.x),
        3.0 * u * u * (span.p1.y - span.p0.y) +
            6.0 * u * t * (span.p2.y - span.p1.y) +
            3.0 * t * t * (span.p3.y - span.p2.y)};
    const Vec2d second{
        6.0 * u * (span.p2.x - 2.0 * span.p1.x + span.p0.x) +
            6.0 * t * (span.p3.x - 2.0 * span.p2.x + span.p1.x),
        6.0 * u * (span.p2.y - 2.0 * span.p1.y + span.p0.y) +
            6.0 * t * (span.p3.y - 2.0 * span.p2.y + span.p1.y)};
    const double speed = std::hypot(first.x, first.y);
    const double bend = std::abs(cross(first, second));
    if (speed <= distance_epsilon || bend <= distance_epsilon)
      continue;
    minimum = std::min(minimum, speed * speed * speed / bend);
  }
  return std::isfinite(minimum) ? minimum
                                : std::numeric_limits<double>::infinity();
}

Vec2d evaluate_span(const BezierSpan &span, double t) {
  const double u = 1.0 - t;
  return Vec2d{
      u * u * u * span.p0.x + 3.0 * u * u * t * span.p1.x +
          3.0 * u * t * t * span.p2.x + t * t * t * span.p3.x,
      u * u * u * span.p0.y + 3.0 * u * u * t * span.p1.y +
          3.0 * u * t * t * span.p2.y + t * t * t * span.p3.y};
}

ConnectionGate gate_at(const ApproachKey &key, Vec3d position, Vec3d tangent,
                       Vec3d lateral, Vec3d normal) {
  ConnectionGate gate{};
  gate.approach = key;
  gate.segment_id = key.segment_id;
  gate.node_id = key.node_id;
  gate.position = position;
  gate.tangent = tangent;
  gate.lateral = lateral;
  gate.normal = normal;
  return gate;
}

struct ranked_approach {
  RoadClass road_class = RoadClass::kUnspecified;
  double width_m = 0.0;
  double grade = 0.0;
};

// The road that runs through keeps its grade, and the rest join its surface.
// Only what the nodes themselves hold is read, so moving one node reaches no
// further than the roads that meet at its neighbours.
void resolve_node_level(const SavedRoadGraph &graph,
                        const SegmentIndex &segments, const RoadNode &node,
                        const std::vector<ordered_approach> &ordered,
                        ResolvedConnection &connection,
                        std::vector<double> &landings_m) {
  std::vector<ranked_approach> ranked{};
  for (const ordered_approach &approach : ordered) {
    const RoadSegment *segment = find_segment(graph, approach.key.segment_id);
    const RoadLayoutTemplate *section = find_template(
        graph, endpoint_template_id(graph, *segment, approach.key));
    const double grade =
        grade_at_end(*segment_of(segments, approach.key.segment_id),
                     approach.key.endpoint_role);
    ranked.push_back(
        {section == nullptr ? RoadClass::kUnspecified : section->road_class,
         section == nullptr ? 0.0 : internal::layout_width_m(*section),
         approach.key.endpoint_role == EndpointRole::kStart ? grade : -grade});
  }
  landings_m.assign(ordered.size(), 0.0);
  if (connection.kind != NodeConnectionKind::kJunction && ordered.size() == 2) {
    connection.through_grade = 0.5 * (ranked[0].grade - ranked[1].grade);
    return;
  }
  JunctionPlane plane{};
  plane.origin = to3(node.position, node.elevation_m);
  if (ordered.size() < 2) {
    if (!ordered.empty())
      plane.gradient = scale(ordered[0].tangent, ranked[0].grade);
    connection.plane = plane;
    return;
  }
  std::array<std::size_t, 2> main{0, 1};
  const auto rank_of = [&](std::size_t a, std::size_t b) {
    return std::make_tuple(std::min(ranked[a].road_class, ranked[b].road_class),
                           std::min(ranked[a].width_m, ranked[b].width_m),
                           -dot(ordered[a].tangent, ordered[b].tangent));
  };
  for (std::size_t a = 0; a < ordered.size(); ++a) {
    for (std::size_t b = a + 1; b < ordered.size(); ++b) {
      if (rank_of(a, b) > rank_of(main[0], main[1]))
        main = {a, b};
    }
  }
  const auto direction_of = [&](std::size_t a, std::size_t b) {
    return normalize(subtract(ordered[a].tangent, ordered[b].tangent));
  };
  const auto grade_of = [&](std::size_t a, std::size_t b) {
    return 0.5 * (ranked[a].grade - ranked[b].grade);
  };
  const Vec2d along = direction_of(main[0], main[1]);
  const Vec2d across{-along.y, along.x};
  const double main_grade = grade_of(main[0], main[1]);
  plane.gradient = scale(along, main_grade);
  std::vector<std::size_t> others{};
  for (std::size_t index = 0; index < ordered.size(); ++index) {
    if (index != main[0] && index != main[1])
      others.push_back(index);
  }
  const bool crossed =
      others.size() == 2 &&
      dot(ordered[others[0]].tangent, ordered[others[1]].tangent) <
          -rules.crossing_through_cosine;
  const Vec2d crossing =
      crossed ? direction_of(others[0], others[1]) : Vec2d{};
  if (crossed && std::abs(dot(crossing, across)) >
                     1.0 - rules.crossing_through_cosine) {
    double tilt = (grade_of(others[0], others[1]) -
                   main_grade * dot(crossing, along)) /
                  dot(crossing, across);
    const RoadClass main_class = std::min(ranked[main[0]].road_class,
                                          ranked[main[1]].road_class);
    const bool lesser = std::min(ranked[others[0]].road_class,
                                 ranked[others[1]].road_class) < main_class;
    if (lesser) {
      tilt = std::clamp(tilt, -rules.lesser_cross_slope,
                        rules.lesser_cross_slope);
    }
    plane.gradient = internal::add(plane.gradient, scale(across, tilt));
    const double steepest = magnitude(plane.gradient);
    const double limit = grade_policy(main_class).maximum_slope;
    if (!lesser && steepest > limit)
      plane.gradient = scale(plane.gradient, limit / steepest);
  } else {
    for (const std::size_t index : others)
      landings_m[index] = rules.landing_m;
  }
  connection.plane = plane;
}

RoadLevel approach_level(const ResolvedConnection &connection,
                         const RoadNode &node, const ApproachKey &key,
                         const RoadFrame &flat, double setback_m) {
  if (connection.nose.has_value()) {
    const NoseLayout &nose = connection.nose->layout;
    if (key == connection.nose->ramp)
      return {nose.ramp_elevation_m, nose.ramp_grade, nose.ramp_cross_slope};
    const double leaving = key == connection.nose->main
                               ? connection.through_grade
                               : -connection.through_grade;
    return {node.elevation_m,
            key.endpoint_role == EndpointRole::kStart ? leaving : -leaving, 0.0};
  }
  if (connection.plane.has_value()) {
    const Vec2d gradient = connection.plane->gradient;
    const Vec2d lateral = normalize({flat.lateral.x, flat.lateral.y});
    return {plane_elevation(*connection.plane, flat.position.x,
                            flat.position.y),
            dot(gradient, {flat.tangent.x, flat.tangent.y}),
            dot(gradient, lateral)};
  }
  const double leaving = key == connection.ordered_approaches.front()
                             ? connection.through_grade
                             : -connection.through_grade;
  return {node.elevation_m + leaving * setback_m,
          key.endpoint_role == EndpointRole::kStart ? leaving : -leaving, 0.0};
}

// The auto value, the user override and the frame that follows from them are
// decided together so no second table has to be kept in step.
Result<ResolvedApproach> resolve_approach(const SavedRoadGraph &graph,
                                          const ResolvedConnection &connection,
                                          const DerivedSegment &segment,
                                          const ApproachKey &key,
                                          RoadLayoutTemplateId endpoint_section,
                                          double auto_setback_m,
                                          double auto_lateral_shift_m,
                                          double landing_m) {
  double setback = auto_setback_m;
  double lateral_shift = auto_lateral_shift_m;
  if (const ApproachGeometryOverride *override =
          find_approach_override(graph, key)) {
    if (override->setback_m.has_value)
      setback = override->setback_m.value;
    if (override->lateral_shift_m.has_value)
      lateral_shift = override->lateral_shift_m.value;
  }
  if (!is_finite(setback) || setback < 0.0 ||
      setback > segment.length_m + distance_epsilon ||
      !is_finite(lateral_shift)) {
    return Result<ResolvedApproach>::Fail(
        CommitFailureCategory::kNotImplemented,
        "road approach override exceeds supported layout range");
  }
  const double distance = key.endpoint_role == EndpointRole::kStart
                             ? setback
                             : segment.length_m - setback;
  const RoadNode *node = find_node(graph, key.node_id);
  const Result<RoadFrame> flat = road_frame_at(segment, distance, RoadLevel{});
  if (!flat.ok || node == nullptr) {
    return Result<ResolvedApproach>::Fail(
        flat.ok ? CommitFailureCategory::kInternalError : flat.failure_category,
        flat.ok ? "road approach node is missing" : flat.error);
  }
  const RoadLevel level =
      approach_level(connection, *node, key, flat.value, setback);
  const Result<RoadFrame> frame = road_frame_at(segment, distance, level);
  if (!frame.ok) {
    return Result<ResolvedApproach>::Fail(frame.failure_category, frame.error);
  }
  const Vec3d tangent = key.endpoint_role == EndpointRole::kStart
                            ? frame.value.tangent
                            : Vec3d{-frame.value.tangent.x,
                                    -frame.value.tangent.y,
                                    -frame.value.tangent.z};
  const Vec3d lateral = key.endpoint_role == EndpointRole::kStart
                            ? frame.value.lateral
                            : Vec3d{-frame.value.lateral.x,
                                    -frame.value.lateral.y,
                                    -frame.value.lateral.z};
  const Vec3d shifted{
      frame.value.position.x + lateral.x * lateral_shift,
      frame.value.position.y + lateral.y * lateral_shift,
      frame.value.position.z + lateral.z * lateral_shift};

  ResolvedApproach approach{};
  approach.key = key;
  approach.endpoint_template_id = endpoint_section;
  approach.position = shifted;
  approach.tangent = tangent;
  approach.lateral = lateral;
  approach.normal = frame.value.normal;
  approach.auto_setback_m = auto_setback_m;
  approach.resolved_setback_m = setback;
  approach.auto_lateral_shift_m = auto_lateral_shift_m;
  approach.resolved_lateral_shift_m = lateral_shift;
  approach.gate_segment_distance_m = distance;
  approach.gate_elevation_m = level.elevation_m;
  approach.gate_grade = level.grade;
  approach.gate_cross_slope = level.cross_slope;
  approach.landing_m = landing_m;
  approach.gate = gate_at(key, shifted, tangent, lateral, frame.value.normal);
  return Result<ResolvedApproach>::Ok(std::move(approach));
}

// What meets at a node lies on the ground unless all of it is carried the same
// way. A ramp parts from its road on whatever carries the road.
void resolve_structure(const SavedRoadGraph &graph, ResolvedConnection &connection) {
  const auto structure_of = [&graph](const ResolvedApproach &approach) {
    return graph.segments.find(approach.key.segment_id)->structure;
  };
  const auto is_ramp = [&connection](const ResolvedApproach &approach) {
    return connection.nose.has_value() && connection.nose->ramp == approach.key;
  };
  const RoadStructure *common = nullptr;
  bool same = true;
  for (const ResolvedApproach &approach : connection.approaches) {
    if (is_ramp(approach))
      continue;
    const RoadStructure *structure = graph.structures.find(structure_of(approach));
    same = same && structure != nullptr &&
           (common == nullptr || common->kind == structure->kind);
    if (common == nullptr || (structure != nullptr && structure->id < common->id))
      common = structure;
  }
  connection.structure = same && common != nullptr ? common->id : 0;
  for (ResolvedApproach &approach : connection.approaches) {
    approach.structure_beyond = connection.structure;
    if (is_ramp(approach) || (connection.kind != NodeConnectionKind::kPassThrough &&
                              !connection.nose.has_value()))
      continue;
    for (const ResolvedApproach &other : connection.approaches) {
      if (!is_ramp(other) && !(other.key == approach.key))
        approach.structure_beyond = structure_of(other);
    }
  }
}

// The through road of three that meet at a ramp: the pair of the highest class,
// then the widest, then the straightest.
Result<ResolvedNose>
resolve_nose(const SavedRoadGraph &graph, const SegmentIndex &segments,
             const RoadNode &node, const std::vector<ordered_approach> &ordered,
             double &through_grade) {
  using Out = Result<ResolvedNose>;
  struct road {
    const DerivedSegment *shape = nullptr;
    SectionEvaluation section{};
    ranked_approach rank{};
  };
  std::vector<road> roads{};
  for (const ordered_approach &approach : ordered) {
    const RoadSegment *segment = find_segment(graph, approach.key.segment_id);
    const DerivedSegment *shape = segment_of(segments, approach.key.segment_id);
    const RoadLayoutTemplate *layout = find_template(
        graph, endpoint_template_id(graph, *segment, approach.key));
    if (shape == nullptr || layout == nullptr)
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road ramp source is missing");
    const bool starts = approach.key.endpoint_role == EndpointRole::kStart;
    Result<SectionEvaluation> section = internal::section_at(
        graph, *segment, starts ? 0.0 : shape->length_m, shape->length_m);
    if (!section.ok)
      return Out::Fail(section.failure_category, section.error);
    const double grade = grade_at_end(*shape, approach.key.endpoint_role);
    roads.push_back({shape,
                     std::move(section.value),
                     {layout->road_class, internal::layout_width_m(*layout),
                      starts ? grade : -grade}});
  }
  std::size_t ramp = 0;
  const auto rank_without = [&](std::size_t left_out) {
    const std::size_t a = (left_out + 1) % 3;
    const std::size_t b = (left_out + 2) % 3;
    return std::make_tuple(
        std::min(roads[a].rank.road_class, roads[b].rank.road_class),
        std::min(roads[a].rank.width_m, roads[b].rank.width_m),
        -dot(ordered[a].tangent, ordered[b].tangent));
  };
  for (const std::size_t index : {1u, 2u}) {
    if (rank_without(index) > rank_without(ramp))
      ramp = index;
  }
  std::size_t main = (ramp + 1) % 3;
  std::size_t other = (ramp + 2) % 3;
  if (dot(ordered[other].tangent, ordered[ramp].tangent) >
      dot(ordered[main].tangent, ordered[ramp].tangent))
    std::swap(main, other);
  if (dot(ordered[main].tangent, ordered[other].tangent) >
      -std::cos(rules.straight_tolerance_rad))
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "the road has to run straight through where a ramp joins");
  through_grade = 0.5 * (roads[main].rank.grade - roads[other].rank.grade);
  ResolvedNose nose{ordered[main].key, ordered[ramp].key};
  Result<NoseLayout> layout = lay_out_nose(
      {roads[main].shape, ordered[main].key.endpoint_role,
       std::move(roads[main].section), roads[ramp].shape,
       ordered[ramp].key.endpoint_role, std::move(roads[ramp].section),
       node.elevation_m, through_grade});
  if (!layout.ok)
    return Out::Fail(layout.failure_category, layout.error);
  nose.layout = std::move(layout.value);
  return Out::Ok(std::move(nose));
}

struct approach_location {
  ResolvedConnection *connection = nullptr;
  std::size_t index = 0;
};

bool has_setback_override(const SavedRoadGraph &graph, ApproachKey key) {
  const ApproachGeometryOverride *override = find_approach_override(graph, key);
  return override != nullptr && override->setback_m.has_value;
}

Result<bool> refit_approach_setback(const SavedRoadGraph &graph,
                                    const SegmentIndex &segments,
                                    approach_location location,
                                    double setback_m) {
  if (location.connection == nullptr ||
      location.index >= location.connection->approaches.size()) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "road approach fit target is missing");
  }
  const ResolvedApproach &current =
      location.connection->approaches[location.index];
  const RoadSegment *source = find_segment(graph, current.key.segment_id);
  const DerivedSegment *derived = segment_of(segments, current.key.segment_id);
  if (source == nullptr || derived == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "road approach fit source is missing");
  }
  const RoadLayoutTemplateId endpoint_section =
      endpoint_template_id(graph, *source, current.key);
  if (endpoint_section == 0) {
    return Result<bool>::Fail(
        CommitFailureCategory::kInvalidInput,
        "road approach endpoint section template is missing");
  }
  Result<ResolvedApproach> resolved =
      resolve_approach(graph, *location.connection, *derived, current.key,
                       endpoint_section, setback_m,
                       current.auto_lateral_shift_m, current.landing_m);
  if (!resolved.ok) {
    return Result<bool>::Fail(resolved.failure_category, resolved.error);
  }
  location.connection->approaches[location.index] = std::move(resolved.value);
  return Result<bool>::Ok(true);
}

// A junction is shaped lying flat, where a height is only the section's own,
// and is then laid on its plane. Interpolating heights between tilted gates
// would leave the surface.
ConnectionGate laid_flat(ConnectionGate gate) {
  gate.position.z = 0.0;
  const Vec2d tangent = normalize({gate.tangent.x, gate.tangent.y});
  gate.tangent = to3(tangent);
  gate.lateral.z = 0.0;
  gate.normal = {0.0, 0.0, 1.0};
  return gate;
}

void lift_onto(const JunctionPlane &plane, JunctionGeometry &geometry) {
  const double steepness = std::sqrt(1.0 + dot(plane.gradient, plane.gradient));
  const Vec3d normal{-plane.gradient.x / steepness,
                     -plane.gradient.y / steepness, 1.0 / steepness};
  const auto lift = [&plane, normal](std::vector<Vec3d> &points) {
    for (Vec3d &point : points) {
      point = {point.x + normal.x * point.z, point.y + normal.y * point.z,
               plane_elevation(plane, point.x, point.y) + normal.z * point.z};
    }
  };
  for (ResolvedBoundaryCurve &curve : geometry.perimeter_curves) {
    lift(curve.points);
    lift(curve.marking_points);
  }
  for (ResolvedSurfaceRegion &region : geometry.surface_regions)
    lift(region.perimeter);
  for (ResolvedSurfaceStrip &strip : geometry.surface_strips) {
    lift(strip.left);
    lift(strip.right);
  }
}

} // namespace

Vec3d point_across(const ResolvedConnection &connection, Vec3d start, Vec3d end,
                   Vec2d point, double t) {
  if (!connection.plane.has_value())
    return to3(point, start.z + (end.z - start.z) * t);
  const auto above = [&connection](Vec3d value) {
    return value.z - plane_elevation(*connection.plane, value.x, value.y);
  };
  return to3(point, plane_elevation(*connection.plane, point.x, point.y) +
                        above(start) + (above(end) - above(start)) * t);
}

Result<std::optional<ResolvedConnection>>
resolve_connection(const SavedRoadGraph &graph, const NodeIncidence &topo,
                   const SegmentIndex &segments) {
  using Out = Result<std::optional<ResolvedConnection>>;
  const NodeConnectionPolicyOverride *policy_override =
      find_policy_override(graph, topo.node_id);
  // Endpoints and lone nodes carry no connection entity at all.
  if (topo.endpoints.size() <= 1 && policy_override == nullptr) {
    return Out::Ok(std::nullopt);
  }
  ResolvedConnection connection{};
  connection.node_id = topo.node_id;

  std::vector<ordered_approach> ordered{};
  ordered.reserve(topo.endpoints.size());
  for (const NodeEndpoint &incident : topo.endpoints) {
    const ApproachKey key{topo.node_id, incident.segment_id, incident.role};
    const RoadSegment *segment = find_segment(graph, key.segment_id);
    const DerivedSegment *derived = segment_of(segments, key.segment_id);
    if (segment == nullptr || derived == nullptr) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road approach read model is missing");
    }
    const Result<Vec2d> tangent =
        inward_tangent(*segment, derived->alignment, key);
    if (!tangent.ok)
      return Out::Fail(tangent.failure_category, tangent.error);
    const RoadNode *node = find_node(graph, key.node_id);
    const RoadNodeId other_id = key.endpoint_role == EndpointRole::kStart
                                    ? segment->node_b
                                    : segment->node_a;
    const RoadNode *other = find_node(graph, other_id);
    if (node == nullptr || other == nullptr) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road approach chord endpoint is missing");
    }
    const Vec2d chord = normalize(subtract(other->position, node->position));
    ordered.push_back(
        ordered_approach{key, tangent.value, chord, angle_key(tangent.value)});
  }
  std::sort(ordered.begin(), ordered.end(),
            [](const ordered_approach &a, const ordered_approach &b) {
              if (a.angle_key != b.angle_key)
                return a.angle_key < b.angle_key;
              return approach_key_less(a.key, b.key);
            });
  order_shared_tangents(ordered);
  for (const ordered_approach &approach : ordered) {
    connection.ordered_approaches.push_back(approach.key);
  }
  std::size_t motorways = 0;
  std::size_t ramps = 0;
  for (const ordered_approach &approach : ordered) {
    const RoadLayoutTemplate *section = find_template(
        graph,
        endpoint_template_id(graph, *find_segment(graph, approach.key.segment_id),
                             approach.key));
    motorways += section != nullptr && section->road_class == RoadClass::kMotorway;
    ramps += section != nullptr && section->road_class == RoadClass::kRamp;
  }
  if (policy_override != nullptr &&
      policy_override->policy <= NodeConnectionPolicy::kForceJunction) {
    connection.applied_policy_override_id = policy_override->id;
    if (policy_override->policy == NodeConnectionPolicy::kForcePassThrough) {
      connection.kind = NodeConnectionKind::kPassThrough;
    } else if (policy_override->policy == NodeConnectionPolicy::kForceCorner) {
      connection.kind = NodeConnectionKind::kCorner;
    } else {
      connection.kind = NodeConnectionKind::kJunction;
    }
    connection.reason = "explicit policy override";
  } else if (ordered.size() <= 1) {
    connection.kind = NodeConnectionKind::kPassThrough;
    connection.reason = "endpoint";
  } else if (ordered.size() == 2) {
    const bool straight = dot(ordered[0].tangent, ordered[1].tangent) <=
                          -std::cos(rules.straight_tolerance_rad);
    connection.kind = straight ? NodeConnectionKind::kPassThrough
                               : NodeConnectionKind::kCorner;
    connection.reason =
        straight ? "two aligned approaches" : "two turning approaches";
  } else if (ordered.size() == 3 && ramps > 0 && motorways + ramps == 3) {
    connection.kind = NodeConnectionKind::kNose;
    connection.reason = "a ramp beside a through road";
  } else if (motorways > 0 || ramps == ordered.size()) {
    connection.reason = "a motorway outside a ramp";
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "only one ramp can join a motorway or a ramp at a time");
  } else if (ordered.size() <= rules.maximum_approaches) {
    connection.kind = NodeConnectionKind::kJunction;
    connection.reason = "three to six approaches";
  } else {
    connection.kind = NodeConnectionKind::kUnsupported;
    connection.reason = "more than six approaches";
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road node has more than six approaches");
  }

  std::vector<junction_corner_resolution> junction_corners{};
  if (connection.kind == NodeConnectionKind::kCorner) {
    Result<junction_corner_resolution> resolved =
        resolve_degree_two_corner(graph, segments, ordered[0], ordered[1]);
    if (!resolved.ok) {
      return Out::Fail(resolved.failure_category, resolved.error);
    }
    connection.corner_radius_m = resolved.value.corner.radius_m;
    connection.folds = resolved.value.folds;
    junction_corners.push_back(std::move(resolved.value));
  } else if (connection.kind == NodeConnectionKind::kJunction) {
    junction_corners.reserve(ordered.size());
    connection.junction_corners.reserve(ordered.size());
    for (std::size_t index = 0; index < ordered.size(); ++index) {
      Result<junction_corner_resolution> resolved =
          resolve_junction_corner(graph, segments, ordered[index],
                                  ordered[(index + 1) % ordered.size()]);
      if (!resolved.ok) {
        return Out::Fail(resolved.failure_category, resolved.error);
      }
      connection.junction_corners.push_back(resolved.value.corner);
      junction_corners.push_back(std::move(resolved.value));
    }
  }

  std::vector<double> landings_m{};
  const RoadNode *node = find_node(graph, topo.node_id);
  if (node == nullptr) {
    return Out::Fail(CommitFailureCategory::kInternalError,
                     "road connection node is missing");
  }
  if (connection.kind == NodeConnectionKind::kNose) {
    Result<ResolvedNose> nose = resolve_nose(graph, segments, *node, ordered,
                                             connection.through_grade);
    if (!nose.ok)
      return Out::Fail(nose.failure_category, nose.error);
    connection.nose = std::move(nose.value);
    landings_m.assign(ordered.size(), 0.0);
  } else {
    resolve_node_level(graph, segments, *node, ordered, connection, landings_m);
  }

  double minimum_setback = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < ordered.size(); ++index) {
    const ordered_approach &approach = ordered[index];
    const RoadSegment *segment = find_segment(graph, approach.key.segment_id);
    const DerivedSegment *derived =
        segment_of(segments, approach.key.segment_id);
    if (segment == nullptr || derived == nullptr) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road approach source is missing");
    }

    double setback = 0.0;
    if (connection.kind == NodeConnectionKind::kCorner) {
      if (junction_corners.size() != 1) {
        return Out::Fail(CommitFailureCategory::kInternalError,
                         "road degree-two corner resolution is missing");
      }
      const junction_corner_resolution &corner = junction_corners.front();
      if (corner.corner.first_approach == approach.key) {
        setback = corner.first_setback_m;
      } else if (corner.corner.second_approach == approach.key) {
        setback = corner.second_setback_m;
      } else {
        return Out::Fail(CommitFailureCategory::kInternalError,
                         "road degree-two corner approach is missing");
      }
    } else if (connection.kind == NodeConnectionKind::kJunction) {
      setback = 0.0;
      for (const junction_corner_resolution &corner : junction_corners) {
        if (corner.corner.first_approach == approach.key) {
          setback = std::max(setback, corner.first_setback_m);
        } else if (corner.corner.second_approach == approach.key) {
          setback = std::max(setback, corner.second_setback_m);
        }
      }
    }
    if (connection.nose.has_value() && connection.nose->ramp == approach.key)
      setback = connection.nose->layout.setback_m;
    if (!is_finite(setback) || setback < 0.0 ||
        setback > derived->length_m + distance_epsilon) {
      return Out::Fail(CommitFailureCategory::kNotImplemented,
                       "road approach setback exceeds the segment length");
    }
    const RoadLayoutTemplateId endpoint_section =
        endpoint_template_id(graph, *segment, approach.key);
    if (endpoint_section == 0) {
      return Out::Fail(CommitFailureCategory::kInvalidInput,
                       "road approach endpoint section template is missing");
    }
    Result<ResolvedApproach> resolved = resolve_approach(
        graph, connection, *derived, approach.key, endpoint_section, setback,
        0.0, landings_m[index]);
    if (!resolved.ok)
      return Out::Fail(resolved.failure_category, resolved.error);
    resolved.value.section_continues =
        ordered.size() > 1 && connection.kind != NodeConnectionKind::kJunction &&
        (ordered.size() != 2 ||
         medians_of(graph, ordered.front().key) == medians_of(graph, ordered.back().key));
    if (connection.nose.has_value() && connection.nose->main == approach.key) {
      resolved.value.held_m = connection.nose->layout.main_held_m;
      resolved.value.opening = connection.nose->layout.opening;
    }
    connection.approaches.push_back(std::move(resolved.value));
    if (connection.kind == NodeConnectionKind::kCorner)
      minimum_setback = std::min(minimum_setback, setback);
  }
  resolve_structure(graph, connection);
  if (connection.kind == NodeConnectionKind::kCorner) {
    if (!std::isfinite(minimum_setback)) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road degree-two corner setback is missing");
    }
    connection.corner_control_m = minimum_setback * rules.curve_control_factor;
  }
  return Out::Ok(std::move(connection));
}

Result<bool>
fit_short_segment_gates(const SavedRoadGraph &graph,
                        const std::set<RoadSegmentId> &between,
                        const SegmentIndex &segments,
                        std::vector<ResolvedConnection> &connections) {
  std::unordered_map<RoadSegmentId, std::array<approach_location, 2>> gates{};
  for (ResolvedConnection &connection : connections) {
    for (std::size_t index = 0; index < connection.approaches.size(); ++index) {
      const ApproachKey &key = connection.approaches[index].key;
      gates[key.segment_id][key.endpoint_role == EndpointRole::kStart ? 0 : 1] =
          approach_location{&connection, index};
    }
  }
  for (const RoadSegmentId id : between) {
    const DerivedSegment &segment = *segments.find(id);
    const auto [start, end] = gates[id];

    const auto setback_of = [](approach_location location) {
      return location.connection->approaches[location.index].resolved_setback_m;
    };
    const auto can_refit = [&graph](approach_location location) {
      if (location.connection == nullptr)
        return false;
      const ResolvedApproach &approach =
          location.connection->approaches[location.index];
      return !has_setback_override(graph, approach.key);
    };

    if (start.connection != nullptr && end.connection != nullptr) {
      const double start_setback = setback_of(start);
      const double end_setback = setback_of(end);
      const double total = start_setback + end_setback;
      if (total > segment.length_m + distance_epsilon) {
        const bool both_junctions =
            start.connection->kind == NodeConnectionKind::kJunction &&
            end.connection->kind == NodeConnectionKind::kJunction;
        if (!both_junctions || !can_refit(start) || !can_refit(end)) {
          return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                    "road segment connection gates overlap");
        }
        const double usable_length_m = segment.length_m - surface_sample_step_m;
        if (usable_length_m < -distance_epsilon) {
          return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                    "road segment connection gates overlap");
        }
        const double scale =
            usable_length_m <= distance_epsilon ? 0.0 : usable_length_m / total;
        Result<bool> fitted = refit_approach_setback(graph, segments, start,
                                                     start_setback * scale);
        if (!fitted.ok)
          return fitted;
        fitted =
            refit_approach_setback(graph, segments, end, end_setback * scale);
        if (!fitted.ok)
          return fitted;
      }
    } else {
      const approach_location location =
          start.connection != nullptr ? start : end;
      if (location.connection == nullptr)
        continue;
      const double setback = setback_of(location);
      if (setback > segment.length_m + distance_epsilon) {
        if (!can_refit(location)) {
          return Result<bool>::Fail(
              CommitFailureCategory::kNotImplemented,
              "road approach setback exceeds the segment length");
        }
        Result<bool> fitted =
            refit_approach_setback(graph, segments, location, segment.length_m);
        if (!fitted.ok)
          return fitted;
      }
    }
  }

  for (ResolvedConnection &connection : connections) {
    if (connection.kind != NodeConnectionKind::kCorner)
      continue;
    double minimum_setback = std::numeric_limits<double>::infinity();
    for (const ResolvedApproach &approach : connection.approaches)
      minimum_setback = std::min(minimum_setback, approach.resolved_setback_m);
    if (std::isfinite(minimum_setback))
      connection.corner_control_m =
          minimum_setback * rules.curve_control_factor;
  }
  return Result<bool>::Ok(true);
}

Result<bool> resolve_connection_geometry(const SavedRoadGraph &graph,
                                         ResolvedConnection &connection,
                                         const SegmentIndex &segments) {
  for (ResolvedApproach &approach : connection.approaches) {
    const DerivedSegment *segment =
        segment_of(segments, approach.key.segment_id);
    const SectionEvaluation *section =
        segment == nullptr
            ? nullptr
            : FindSectionAt(*segment, approach.gate_segment_distance_m);
    if (section == nullptr) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "road connection gate has no unique section evaluation");
    }
    approach.gate.boundaries = section->boundaries;
  }

  if (connection.kind == NodeConnectionKind::kPassThrough)
    return Result<bool>::Ok(true);
  if (connection.kind == NodeConnectionKind::kCorner) {
    if (connection.approaches.size() != 2) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road corner approach order is invalid");
    }
    const ResolvedApproach *first =
        approach_of(connection, connection.ordered_approaches[0]);
    const ResolvedApproach *second =
        approach_of(connection, connection.ordered_approaches[1]);
    if (first == nullptr || second == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road corner approach is missing");
    }
    const DerivedSegment *first_segment =
        segment_of(segments, first->key.segment_id);
    const DerivedSegment *second_segment =
        segment_of(segments, second->key.segment_id);
    const SectionEvaluation *first_section =
        first_segment == nullptr
            ? nullptr
            : FindSectionAt(*first_segment, first->gate_segment_distance_m);
    const SectionEvaluation *second_section =
        second_segment == nullptr
            ? nullptr
            : FindSectionAt(*second_segment, second->gate_segment_distance_m);
    if (first_section == nullptr || second_section == nullptr) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "road connection section read model is missing");
    }
    Result<ConnectionGeometry> geometry =
        internal::generate_connection_geometry(
            connection.node_id, first->gate, second->gate, *first_section,
            *second_section, connection.corner_control_m, connection.folds);
    if (!geometry.ok)
      return Result<bool>::Fail(geometry.failure_category, geometry.error);
    connection.connection_geometry = std::move(geometry.value);
    return Result<bool>::Ok(true);
  }
  if (connection.nose.has_value()) {
    ResolvedNose &nose = *connection.nose;
    const DerivedSegment *main = segment_of(segments, nose.main.segment_id);
    const DerivedSegment *ramp = segment_of(segments, nose.ramp.segment_id);
    const RoadLayoutTemplate *layout = find_template(
        graph, approach_of(connection, nose.main)->endpoint_template_id);
    if (main == nullptr || ramp == nullptr || layout == nullptr)
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road ramp source is missing");
    Result<NoseGeometry> built =
        build_nose(nose.layout, *main, *ramp, layout->junction_paint);
    if (!built.ok)
      return Result<bool>::Fail(built.failure_category, built.error);
    nose.geometry = std::move(built.value);
    return Result<bool>::Ok(true);
  }
  if (connection.kind != NodeConnectionKind::kJunction) {
    return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                              "road connection decision is unsupported");
  }

  std::vector<ConnectionGate> gates{};
  std::vector<const SectionEvaluation *> sections{};
  std::vector<SectionEvaluation> level{};
  level.reserve(connection.ordered_approaches.size());
  for (const ApproachKey &key : connection.ordered_approaches) {
    const ResolvedApproach *approach = approach_of(connection, key);
    const DerivedSegment *segment = segment_of(segments, key.segment_id);
    if (approach == nullptr || segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road junction approach is missing");
    }
    gates.push_back(connection.plane.has_value() ? laid_flat(approach->gate)
                                                 : approach->gate);
    sections.push_back(
        FindSectionAt(*segment, approach->gate_segment_distance_m));
    if (!approach->runs_through)
      continue;
    // The surface lies under the island that goes on.
    level.push_back(*sections.back());
    for (const DerivedIsland &island : segment->islands)
      level_island(island, level.back());
    sections.back() = &level.back();
    gates.back().boundaries = level.back().boundaries;
  }
  Result<JunctionGeometry> geometry = internal::generate_junction_geometry(
      connection.node_id, connection.ordered_approaches, gates, sections,
      connection.junction_corners);
  if (!geometry.ok)
    return Result<bool>::Fail(geometry.failure_category, geometry.error);
  connection.junction_geometry = std::move(geometry.value);
  JunctionGeometry islands{};
  if (connection.through.has_value()) {
    const Result<bool> carried =
        run_through(*connection.through, gates, segments,
                    connection.junction_geometry.surface_regions);
    if (!carried.ok)
      return carried;
    islands.surface_strips = std::move(connection.through->island_strips);
  }
  if (connection.plane.has_value()) {
    lift_onto(*connection.plane, connection.junction_geometry);
    lift_onto(*connection.plane, islands);
  }
  if (connection.through.has_value())
    connection.through->island_strips = std::move(islands.surface_strips);
  return Result<bool>::Ok(true);
}

std::vector<const BoundaryContinuation *>
continuations_at(const SavedRoadGraph &graph,
                 const ResolvedConnection &connection) {
  std::vector<const BoundaryContinuation *> found{};
  for (const ResolvedApproach &approach : connection.approaches) {
    for (const BoundaryContinuation *row :
         graph.boundary_continuations.referring(approach.key.segment_id))
      found.push_back(row);
  }
  std::ranges::sort(found, {}, &BoundaryContinuation::id);
  found.erase(std::unique(found.begin(), found.end()), found.end());
  return found;
}

Result<TopologyPaths>
derive_topology_paths(const SavedRoadGraph &graph,
                      const ResolvedConnection &connection,
                      const SegmentIndex &segments) {
  using Out = Result<TopologyPaths>;
  TopologyPaths paths{};
  std::vector<DerivedLanePath> &lane_paths = paths.lane_paths;
  std::vector<DerivedBoundaryPath> &boundary_paths = paths.boundary_paths;
  const auto leaves_here = [&connection](RoadSegmentId segment_id,
                                         EndpointRole endpoint_role) {
    return approach_of(connection, ApproachKey{connection.node_id, segment_id,
                                               endpoint_role}) != nullptr;
  };
  std::vector<const LaneConnection *> lane_connections{};
  for (const ResolvedApproach &approach : connection.approaches) {
    for (const LaneConnection *row :
         graph.lane_connections.referring(approach.key.segment_id))
      lane_connections.push_back(row);
  }
  std::ranges::sort(lane_connections, {}, &LaneConnection::id);
  lane_connections.erase(
      std::unique(lane_connections.begin(), lane_connections.end()),
      lane_connections.end());
  const std::vector<const BoundaryContinuation *> continuations =
      continuations_at(graph, connection);
  for (const LaneConnection *row : lane_connections) {
    const LaneConnection &topology = *row;
    if (!leaves_here(topology.source.segment_id, topology.source.endpoint_role))
      continue;
    const internal::LaneEndpointLookup source_lookup =
        internal::find_lane_endpoint(graph, topology.source);
    const internal::LaneEndpointLookup target_lookup =
        internal::find_lane_endpoint(graph, topology.target);
    const ResolvedApproach *source =
        approach_of(connection, ApproachKey{source_lookup.node_id,
                                            topology.source.segment_id,
                                            topology.source.endpoint_role});
    const ResolvedApproach *target =
        approach_of(connection, ApproachKey{target_lookup.node_id,
                                            topology.target.segment_id,
                                            topology.target.endpoint_role});
    const DerivedSegment *source_segment =
        segment_of(segments, topology.source.segment_id);
    const DerivedSegment *target_segment =
        segment_of(segments, topology.target.segment_id);
    const SectionEvaluation *source_section =
        source_segment == nullptr || source == nullptr
            ? nullptr
            : FindSectionAt(*source_segment, source->gate_segment_distance_m);
    const SectionEvaluation *target_section =
        target_segment == nullptr || target == nullptr
            ? nullptr
            : FindSectionAt(*target_segment, target->gate_segment_distance_m);
    if (source_lookup.lane == nullptr || target_lookup.lane == nullptr ||
        source == nullptr || target == nullptr || source_section == nullptr ||
        target_section == nullptr) {
      return Out::Fail(
          CommitFailureCategory::kInternalError,
          "lane connection path input is missing from resolved road");
    }
    const Result<internal::LaneSectionPosition> source_position =
        lane_section_position(*source_lookup.lane, *source_section);
    const Result<internal::LaneSectionPosition> target_position =
        lane_section_position(*target_lookup.lane, *target_section);
    if (!source_position.ok || !target_position.ok) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "lane connection path cannot resolve a lane center");
    }
    Result<Path> resolved_path =
        topology.kind == LaneConnectionKind::kJunctionMovement
            ? resolve_junction_movement_path(
                  connection, *source, source_position.value.lateral_m, *target,
                  target_position.value.lateral_m)
            : Result<Path>::Ok(resolve_lane_transition_path(
                  *source, source_position.value.lateral_m, *target,
                  target_position.value.lateral_m));
    if (!resolved_path.ok) {
      return Out::Fail(resolved_path.failure_category, resolved_path.error);
    }
    Path path = std::move(resolved_path.value);
    if (std::hypot(path.spans.front().p3.x - path.spans.front().p0.x,
                   path.spans.front().p3.y - path.spans.front().p0.y) <=
        distance_epsilon) {
      lane_paths.push_back(
          DerivedLanePath{topology.id,
                          Path{},
                          {endpoint_lane_point(*source, source_position.value)},
                          0.0,
                          std::numeric_limits<double>::infinity()});
      continue;
    }
    const Result<double> length = PathLength(path);
    if (!length.ok) {
      return Out::Fail(length.failure_category, length.error);
    }
    const Result<std::vector<Vec3d>> points = sample_lane_path_points(
        connection, path, length.value,
        endpoint_lane_point(*source, source_position.value),
        endpoint_lane_point(*target, target_position.value));
    if (!points.ok) {
      return Out::Fail(points.failure_category, points.error);
    }
    lane_paths.push_back(DerivedLanePath{topology.id, std::move(path),
                                         std::move(points.value), length.value,
                                         0.0});
    lane_paths.back().minimum_radius_m =
        minimum_radius(lane_paths.back().centerline);
  }

  for (const BoundaryContinuation *row : continuations) {
    const BoundaryContinuation &topology = *row;
    if (!leaves_here(topology.source.segment_id, topology.source.endpoint_role))
      continue;
    const internal::BoundaryEndpointLookup source_lookup =
        internal::find_boundary_endpoint(graph, topology.source);
    const internal::BoundaryEndpointLookup target_lookup =
        internal::find_boundary_endpoint(graph, topology.target);
    const ResolvedApproach *source =
        approach_of(connection, ApproachKey{source_lookup.node_id,
                                            topology.source.segment_id,
                                            topology.source.endpoint_role});
    const ResolvedApproach *target =
        approach_of(connection, ApproachKey{target_lookup.node_id,
                                            topology.target.segment_id,
                                            topology.target.endpoint_role});
    const DerivedSegment *source_segment =
        segment_of(segments, topology.source.segment_id);
    const DerivedSegment *target_segment =
        segment_of(segments, topology.target.segment_id);
    const SectionEvaluation *source_section =
        source_segment == nullptr || source == nullptr
            ? nullptr
            : FindSectionAt(*source_segment, source->gate_segment_distance_m);
    const SectionEvaluation *target_section =
        target_segment == nullptr || target == nullptr
            ? nullptr
            : FindSectionAt(*target_segment, target->gate_segment_distance_m);
    if (source_lookup.boundary == nullptr ||
        target_lookup.boundary == nullptr || source == nullptr ||
        target == nullptr || source_section == nullptr ||
        target_section == nullptr) {
      return Out::Fail(
          CommitFailureCategory::kInternalError,
          "boundary continuation path input is missing from resolved road");
    }
    const Result<double> source_lateral =
        boundary_lateral(topology.source.boundary_id, *source_section);
    const Result<double> target_lateral =
        boundary_lateral(topology.target.boundary_id, *target_section);
    if (!source_lateral.ok || !target_lateral.ok) {
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "boundary continuation path cannot resolve a boundary");
    }
    Path path = resolve_lane_transition_path(*source, source_lateral.value,
                                             *target, target_lateral.value);
    if (std::hypot(path.spans.front().p3.x - path.spans.front().p0.x,
                   path.spans.front().p3.y - path.spans.front().p0.y) <=
        distance_epsilon) {
      boundary_paths.push_back(DerivedBoundaryPath{topology.id, Path{}, 0.0});
      continue;
    }
    const Result<double> length = PathLength(path);
    if (!length.ok) {
      return Out::Fail(length.failure_category, length.error);
    }
    boundary_paths.push_back(
        DerivedBoundaryPath{topology.id, std::move(path), length.value});
  }
  for (const LaneConnection *row : lane_connections) {
    const LaneConnection &split = *row;
    if (split.kind != LaneConnectionKind::kSplit ||
        !leaves_here(split.source.segment_id, split.source.endpoint_role))
      continue;
    std::vector<const DerivedBoundaryPath *> sides{};
    for (const BoundaryContinuation *side : continuations) {
      const BoundaryContinuation &boundary = *side;
      if (boundary.source.segment_id != split.source.segment_id ||
          boundary.target.segment_id != split.target.segment_id)
        continue;
      const auto path =
          std::find_if(boundary_paths.begin(), boundary_paths.end(),
                       [&boundary](const DerivedBoundaryPath &candidate) {
                         return candidate.continuation_id == boundary.id;
                       });
      if (path != boundary_paths.end() && path->path.spans.size() == 1)
        sides.push_back(&*path);
    }
    if (sides.size() != 2)
      continue;
    const auto gate_of = [&connection, &graph](const LaneEndpointKey &lane) {
      const ApproachKey key{internal::find_lane_endpoint(graph, lane).node_id,
                            lane.segment_id, lane.endpoint_role};
      return approach_of(connection, key)->gate.position;
    };
    const Vec3d source_gate = gate_of(split.source);
    const Vec3d target_gate = gate_of(split.target);
    DerivedSeparationArea area{};
    area.connection_id = split.id;
    constexpr int samples = 12;
    for (int index = 0; index <= samples; ++index) {
      const double t =
          static_cast<double>(index) / static_cast<double>(samples);
      area.perimeter.push_back(
          point_across(connection, source_gate, target_gate,
                       evaluate_span(sides[0]->path.spans.front(), t), t));
    }
    for (int index = samples; index >= 0; --index) {
      const double t =
          static_cast<double>(index) / static_cast<double>(samples);
      area.perimeter.push_back(
          point_across(connection, source_gate, target_gate,
                       evaluate_span(sides[1]->path.spans.front(), t), t));
    }
    paths.separation_areas.push_back(std::move(area));
  }
  return Out::Ok(std::move(paths));
}

} // namespace city::road::generation
