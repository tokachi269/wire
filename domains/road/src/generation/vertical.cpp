#include "vertical.hpp"

#include "../geometry/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace city::road::generation {
namespace {

[[nodiscard]] Vec3d add3(Vec3d a, Vec3d b) {
  return Vec3d{a.x + b.x, a.y + b.y, a.z + b.z};
}

[[nodiscard]] Vec3d scale3(Vec3d value, double factor) {
  return Vec3d{value.x * factor, value.y * factor, value.z * factor};
}

[[nodiscard]] Vec3d cross3(Vec3d a, Vec3d b) {
  return Vec3d{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
               a.x * b.y - a.y * b.x};
}

[[nodiscard]] double length3(Vec3d value) {
  return std::sqrt(value.x * value.x + value.y * value.y +
                   value.z * value.z);
}

[[nodiscard]] Vec3d normalize3(Vec3d value) {
  const double length = length3(value);
  if (length <= internal::distance_epsilon) return Vec3d{};
  return scale3(value, 1.0 / length);
}

// Chosen by eye; the standard ties the easing of a tilt to a table that has not
// been checked.
constexpr double kRollEasingMPerSlope = 100.0;

[[nodiscard]] double curve_length(double grade_change,
                                  const GradePolicy& policy, double room_m) {
  const double radius =
      grade_change < 0.0 ? policy.crest_radius_m : policy.sag_radius_m;
  return std::min(radius * std::abs(grade_change), room_m);
}

[[nodiscard]] double remaining_roll(const RollEasing& roll, double past_m) {
  if (roll.length_m <= internal::distance_epsilon) return 0.0;
  const double t = std::clamp(past_m / roll.length_m, 0.0, 1.0);
  return roll.cross_slope * (1.0 - t * t * (3.0 - 2.0 * t));
}

} // namespace

// Road Structure Ordinance, articles 20, 22 and 25, at 20, 40 and 60 km/h.
GradePolicy grade_policy(RoadClass road_class) {
  switch (road_class) {
  case RoadClass::kLocal:
    return {0.09, 100.0, 100.0, 0.115};
  case RoadClass::kArterial:
    return {0.05, 1400.0, 1000.0, 0.105};
  case RoadClass::kCollector:
  case RoadClass::kUnspecified:
    break;
  }
  return {0.07, 450.0, 450.0, 0.115};
}

double chord_grade(const DerivedSegment& segment) {
  return segment.length_m > internal::distance_epsilon
             ? (segment.end_elevation_m - segment.start_elevation_m) /
                   segment.length_m
             : 0.0;
}

VerticalProfile derive_vertical_profile(const DerivedSegment& shape,
                                        RoadClass road_class,
                                        const ResolvedApproach* start,
                                        const ResolvedApproach* end) {
  const GradePolicy policy = grade_policy(road_class);
  const double start_m =
      start == nullptr ? 0.0 : start->gate_segment_distance_m;
  const double end_m =
      end == nullptr ? shape.length_m : end->gate_segment_distance_m;
  const double start_z =
      start == nullptr ? shape.start_elevation_m : start->gate_elevation_m;
  const double end_z =
      end == nullptr ? shape.end_elevation_m : end->gate_elevation_m;
  const double start_grade = start == nullptr ? 0.0 : start->gate_grade;
  const double end_grade = end == nullptr ? 0.0 : end->gate_grade;
  const double length_m = std::max(0.0, end_m - start_m);

  VerticalProfile profile{};
  if (start != nullptr) {
    profile.start_roll = {start_m, start->gate_cross_slope,
                          std::min(std::abs(start->gate_cross_slope) *
                                       kRollEasingMPerSlope,
                                   length_m * 0.5)};
  }
  if (end != nullptr) {
    profile.end_roll = {
        end_m, end->gate_cross_slope,
        std::min(std::abs(end->gate_cross_slope) * kRollEasingMPerSlope,
                 length_m * 0.5)};
  }
  if (length_m <= internal::distance_epsilon) {
    profile.pieces.push_back(
        {0.0, start_z - start_grade * start_m, start_grade, 0.0});
    if (end != nullptr)
      profile.pieces.push_back({end_m, end_z, end_grade, 0.0});
    return profile;
  }

  // A landing gives way before the rest gets steeper than its class allows.
  double start_landing_m = start == nullptr ? 0.0 : start->landing_m;
  double end_landing_m = end == nullptr ? 0.0 : end->landing_m;
  const double wanted_m = start_landing_m + end_landing_m;
  if (wanted_m > internal::distance_epsilon) {
    const double slack_m =
        length_m - std::abs(end_z - start_z) / policy.maximum_grade;
    const double kept =
        std::clamp(std::min(slack_m, length_m * 0.5) / wanted_m, 0.0, 1.0);
    start_landing_m *= kept;
    end_landing_m *= kept;
  }
  const double from_m = start_m + start_landing_m;
  const double to_m = end_m - end_landing_m;
  const double from_z = start_z + start_grade * start_landing_m;
  const double to_z = end_z - end_grade * end_landing_m;
  const double run_m = to_m - from_m;
  double start_curve_m = 0.0;
  double end_curve_m = 0.0;
  double grade = (to_z - from_z) / run_m;
  // The curves steepen the grade between them, which lengthens the curves. A
  // quarter of the run each keeps that converging.
  for (int pass = 0; pass < 12; ++pass) {
    if (start != nullptr)
      start_curve_m = curve_length(grade - start_grade, policy, run_m * 0.25);
    if (end != nullptr)
      end_curve_m = curve_length(end_grade - grade, policy, run_m * 0.25);
    grade = (to_z - from_z -
             0.5 * (start_grade * start_curve_m + end_grade * end_curve_m)) /
            (run_m - 0.5 * (start_curve_m + end_curve_m));
  }

  if (start != nullptr) {
    profile.pieces.push_back(
        {0.0, start_z - start_grade * start_m, start_grade, 0.0});
  }
  if (start_curve_m > internal::distance_epsilon) {
    profile.pieces.push_back({from_m, from_z, start_grade,
                              (grade - start_grade) / start_curve_m});
  }
  profile.pieces.push_back(
      {from_m + start_curve_m,
       from_z + 0.5 * (start_grade + grade) * start_curve_m, grade, 0.0});
  if (end_curve_m > internal::distance_epsilon) {
    profile.pieces.push_back(
        {to_m - end_curve_m, to_z - 0.5 * (grade + end_grade) * end_curve_m,
         grade, (end_grade - grade) / end_curve_m});
  }
  if (end != nullptr)
    profile.pieces.push_back({to_m, to_z, end_grade, 0.0});
  return profile;
}

RoadLevel level_at(const DerivedSegment& segment, double segment_distance_m) {
  const double distance =
      std::clamp(segment_distance_m, 0.0, segment.length_m);
  const VerticalProfile& vertical = segment.vertical;
  if (vertical.pieces.empty()) {
    const double grade = chord_grade(segment);
    return {segment.start_elevation_m + grade * distance, grade, 0.0};
  }
  const GradePiece* piece = &vertical.pieces.front();
  for (const GradePiece& next : vertical.pieces) {
    if (next.start_m <= distance) piece = &next;
  }
  const double along = distance - piece->start_m;
  return {piece->elevation_m + piece->grade * along +
              0.5 * piece->grade_rate * along * along,
          piece->grade + piece->grade_rate * along,
          remaining_roll(vertical.start_roll,
                         distance - vertical.start_roll.gate_m) +
              remaining_roll(vertical.end_roll,
                             vertical.end_roll.gate_m - distance)};
}

double plane_elevation(const JunctionPlane& plane, double x, double y) {
  return plane.origin.z + plane.gradient.x * (x - plane.origin.x) +
         plane.gradient.y * (y - plane.origin.y);
}

Result<RoadFrame> road_frame_at(const DerivedSegment& segment,
                                double segment_distance_m) {
  return road_frame_at(segment, segment_distance_m,
                       level_at(segment, segment_distance_m));
}

Result<RoadFrame> road_frame_at(const DerivedSegment& segment,
                                double segment_distance_m,
                                const RoadLevel& level) {
  const Result<Vec2d> center =
      EvaluatePath(segment.alignment, segment_distance_m);
  const Result<Vec2d> lateral =
      internal::lateral_at(segment.alignment, segment_distance_m);
  if (!center.ok) {
    return Result<RoadFrame>::Fail(
        CommitFailureCategory::kInternalError,
        "road vertical frame alignment sample is missing");
  }
  if (!lateral.ok)
    return Result<RoadFrame>::Fail(lateral.failure_category, lateral.error);
  const Vec2d across = internal::normalize(lateral.value);
  RoadFrame frame{};
  frame.position = Vec3d{center.value.x, center.value.y, level.elevation_m};
  frame.tangent = normalize3(Vec3d{across.y, -across.x, level.grade});
  frame.lateral =
      Vec3d{lateral.value.x, lateral.value.y,
            level.cross_slope * std::hypot(lateral.value.x, lateral.value.y)};
  frame.normal = normalize3(cross3(frame.tangent, frame.lateral));
  if (length3(frame.tangent) <= internal::distance_epsilon ||
      length3(frame.lateral) <= internal::distance_epsilon ||
      length3(frame.normal) <= internal::distance_epsilon) {
    return Result<RoadFrame>::Fail(CommitFailureCategory::kInternalError,
                                   "road vertical frame is degenerate");
  }
  return Result<RoadFrame>::Ok(frame);
}

Vec3d place_on_frame(const RoadFrame& frame, double lateral_m,
                     double local_height_m) {
  return add3(add3(frame.position, scale3(frame.lateral, lateral_m)),
              scale3(frame.normal, local_height_m));
}

} // namespace city::road::generation

namespace city::road {

double EvaluateElevation(const DerivedSegment& segment,
                         double segment_distance_m) {
  return generation::level_at(segment, segment_distance_m).elevation_m;
}

} // namespace city::road
