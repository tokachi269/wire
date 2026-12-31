#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace city::road {

inline constexpr double kDefaultRoadCornerRadiusM = 4.0;

struct Vec2d { double x = 0.0; double y = 0.0; bool operator==(const Vec2d&) const = default; };
struct Vec3d { double x = 0.0; double y = 0.0; double z = 0.0; bool operator==(const Vec3d&) const = default; };

enum class CommitFailureCategory : std::uint8_t {
  kNone = 0,
  kRequirementConstraint = 1,
  kInvalidInput = 2,
  kNotImplemented = 3,
  kStateConflict = 4,
  kInternalError = 5,
};

[[nodiscard]] inline const char* DefaultReasonCode(CommitFailureCategory category) {
  switch (category) {
    case CommitFailureCategory::kNone: return "";
    case CommitFailureCategory::kRequirementConstraint: return "requirement_constraint";
    case CommitFailureCategory::kInvalidInput: return "invalid_input";
    case CommitFailureCategory::kNotImplemented: return "not_implemented";
    case CommitFailureCategory::kStateConflict: return "state_conflict";
    case CommitFailureCategory::kInternalError: return "internal_error";
  }
  return "internal_error";
}

template <typename T>
struct Result {
  bool ok = false;
  T value{};
  CommitFailureCategory failure_category = CommitFailureCategory::kNone;
  std::string error{};
  std::string reason_code{};

  [[nodiscard]] static Result<T> Ok(T value) {
    Result<T> result{};
    result.ok = true;
    result.value = std::move(value);
    return result;
  }
  [[nodiscard]] static Result<T> Fail(CommitFailureCategory kind,
                                      std::string error,
                                      std::string reason_code = {}) {
    Result<T> result{};
    result.failure_category = kind;
    result.error = std::move(error);
    result.reason_code = reason_code.empty() ? DefaultReasonCode(kind) : std::move(reason_code);
    return result;
  }
};

struct BezierSpan { Vec2d p0{}; Vec2d p1{}; Vec2d p2{}; Vec2d p3{}; bool operator==(const BezierSpan&) const = default; };
struct Path { std::vector<BezierSpan> spans{}; bool operator==(const Path&) const = default; };

using RoadNodeId = std::uint64_t;
using RoadSegmentId = std::uint64_t;
using RoadCorridorId = std::uint64_t;
using RoadLayoutStripId = std::uint64_t;
using LaneId = std::uint64_t;
using BoundaryId = std::uint64_t;
using LaneConnectionId = std::uint64_t;
using BoundaryContinuationId = std::uint64_t;
using RoadLayoutTemplateId = std::uint64_t;
using RoadLayoutTransitionId = std::uint64_t;
using ManualMarkingId = std::uint64_t;
using NodeConnectionPolicyOverrideId = std::uint64_t;
using JunctionMarkingOverrideId = std::uint64_t;
using SideOverrideId = std::uint64_t;
using RoadStructureId = std::uint64_t;
using RoadAreaId = std::uint64_t;

struct SurfaceStyleId {
  std::uint64_t value = 0;
  bool operator==(const SurfaceStyleId&) const = default;
  bool operator<(const SurfaceStyleId& other) const { return value < other.value; }
};

struct MarkingStyleId {
  std::uint64_t value = 0;
  bool operator==(const MarkingStyleId&) const = default;
  bool operator<(const MarkingStyleId& other) const { return value < other.value; }
};

namespace builtin_surface_styles {
inline constexpr SurfaceStyleId kAsphalt{1};
inline constexpr SurfaceStyleId kSidewalk{2};
inline constexpr SurfaceStyleId kCurb{3};
inline constexpr SurfaceStyleId kMedian{4};
inline constexpr SurfaceStyleId kConcrete{5};
} // namespace builtin_surface_styles

namespace builtin_marking_styles {
inline constexpr MarkingStyleId kWhiteSolid{1};
inline constexpr MarkingStyleId kCenterLine{2};
inline constexpr MarkingStyleId kStopLine{3};
inline constexpr MarkingStyleId kCrosswalk{4};
inline constexpr MarkingStyleId kWhiteDashed{5};
} // namespace builtin_marking_styles

[[nodiscard]] inline bool IsSurfaceStyle(SurfaceStyleId id) {
  return id.value != 0;
}

[[nodiscard]] inline bool IsMarkingStyle(MarkingStyleId id) {
  return id.value != 0;
}

enum class StripFunction { kCarriageway, kShoulder, kSidewalk, kMedian };
enum class BoundaryRole { kOuterEdge, kCurb, kLaneDivider, kMedianEdge };
enum class MarkingRole {
  kLaneSeparator,
  kCenterLine,
  kCarriagewayEdge,
  kStopLine,
  kCrosswalk,
  kFree,
  // Beside the stop line, before a crosswalk without lights, and where narrow roads cross.
  kStopLetters,
  kCrosswalkAhead,
  kCrossingMark,
};
// Inside and outside are toward and away from the carriageway. kUnspecified is
// rejected rather than defaulted.
enum class MarkingPlacement {
  kUnspecified,
  kCenter,
  kInside,
  kOutside,
};
struct LinePaint {
  double width_m = 0.0;
  // Both zero for a line without breaks.
  double dash_m = 0.0;
  double gap_m = 0.0;
  // Between the two lines of a pair, zero for one line.
  double pair_gap_m = 0.0;

  [[nodiscard]] double SpanM() const {
    return pair_gap_m > 0.0 ? 2.0 * width_m + pair_gap_m : width_m;
  }
  bool operator==(const LinePaint&) const = default;
};
[[nodiscard]] inline bool IsLinePaint(const LinePaint& paint) {
  return std::isfinite(paint.width_m) && std::isfinite(paint.dash_m) &&
         std::isfinite(paint.gap_m) && std::isfinite(paint.pair_gap_m) &&
         paint.width_m > 0.0 && paint.pair_gap_m >= 0.0 &&
         (paint.dash_m > 0.0) == (paint.gap_m > 0.0) && paint.dash_m >= 0.0 &&
         paint.gap_m >= 0.0;
}
// What a road paints where it enters a junction, measured from its mouth.
struct JunctionPaint {
  MarkingStyleId stop_line_style{};
  MarkingStyleId crosswalk_style{};
  double stop_line_width_m = 0.0;
  // To the near side of the line, where there is no crosswalk.
  double stop_line_from_mouth_m = 0.0;
  double stop_line_before_crosswalk_m = 0.0;
  double crosswalk_from_mouth_m = 0.0;
  double crosswalk_depth_m = 0.0;
  double stripe_width_m = 0.0;
  double stripe_gap_m = 0.0;

  bool operator==(const JunctionPaint&) const = default;
};
[[nodiscard]] inline bool IsJunctionPaint(const JunctionPaint& paint) {
  const auto size = [](double value) { return std::isfinite(value) && value > 0.0; };
  const auto offset = [](double value) { return std::isfinite(value) && value >= 0.0; };
  return IsMarkingStyle(paint.stop_line_style) &&
         IsMarkingStyle(paint.crosswalk_style) && size(paint.stop_line_width_m) &&
         offset(paint.stop_line_from_mouth_m) &&
         offset(paint.stop_line_before_crosswalk_m) &&
         offset(paint.crosswalk_from_mouth_m) && size(paint.crosswalk_depth_m) &&
         size(paint.stripe_width_m) && size(paint.stripe_gap_m);
}
struct AutoMarkingPolicy {
  bool enabled = false;
  MarkingRole role = MarkingRole::kLaneSeparator;
  MarkingStyleId style_id{};
  MarkingPlacement placement = MarkingPlacement::kUnspecified;
  LinePaint paint{};

  bool operator==(const AutoMarkingPolicy&) const = default;
};
// A lane requests a line on its own side. The request resolves to the
// BoundaryProfile adjacent in template element order; the boundary owns the line.
struct LaneSideMarkingPolicy {
  AutoMarkingPolicy left{};
  AutoMarkingPolicy right{};

  bool operator==(const LaneSideMarkingPolicy&) const = default;
};
enum class DistanceRefKind { kFromStart, kFromEnd, kRatio };
enum class TransitionAction { kContinue, kChangeWidthHeightOffset, kTaperOut, kTaperIn, kEndCap, kUnsupported };
enum class TransitionAnchor { kCenter, kLeftEdge, kRightEdge, kBoundary };
enum class EndpointRole {
  kStart,
  kEnd,
};
enum class LaneTravelDirection {
  kAlongSegment,
  kAgainstSegment,
};
enum class LaneConnectionKind {
  kContinuation,
  kTransition,
  kMerge,
  kSplit,
  kJunctionMovement,
};
enum class BoundaryContinuationKind {
  kContinuation,
  kMerge,
  kSplit,
};

struct LaneEndpointKey {
  RoadSegmentId segment_id = 0;
  LaneId lane_id = 0;
  EndpointRole endpoint_role = EndpointRole::kStart;

  bool operator==(const LaneEndpointKey&) const = default;
  bool operator<(const LaneEndpointKey& other) const {
    return std::tie(segment_id, lane_id, endpoint_role) <
           std::tie(other.segment_id, other.lane_id, other.endpoint_role);
  }
};

struct BoundaryEndpointKey {
  RoadSegmentId segment_id = 0;
  BoundaryId boundary_id = 0;
  EndpointRole endpoint_role = EndpointRole::kStart;

  bool operator==(const BoundaryEndpointKey&) const = default;
  bool operator<(const BoundaryEndpointKey& other) const {
    return std::tie(segment_id, boundary_id, endpoint_role) <
           std::tie(other.segment_id, other.boundary_id, other.endpoint_role);
  }
};

struct DirectedSegmentRef {
  RoadSegmentId segment_id = 0;
  bool reversed = false;

  bool operator==(const DirectedSegmentRef&) const = default;
};

struct CorridorDistanceRef {
  RoadCorridorId corridor_id = 0;
  double corridor_distance_m = 0.0;
};

struct ResolvedSegmentDistance {
  RoadSegmentId segment_id = 0;
  double segment_distance_m = 0.0;
  bool reversed = false;
};

struct SegmentPosition {
  RoadSegmentId segment_id = 0;
  double t = 0.0;
};

enum class RoadSide {
  kLeft,
  kRight,
};

struct ApproachKey {
  RoadNodeId node_id = 0;
  RoadSegmentId segment_id = 0;
  EndpointRole endpoint_role = EndpointRole::kStart;

  bool operator==(const ApproachKey&) const = default;
  bool operator<(const ApproachKey& other) const {
    return std::tie(node_id, segment_id, endpoint_role) <
           std::tie(other.node_id, other.segment_id, other.endpoint_role);
  }
};
struct MarkingOwner {
  enum class Kind {
    kRoadSegment,
    kJunction,
    kManual,
    kArea,
  };
  Kind kind = Kind::kRoadSegment;
  RoadSegmentId segment_id = 0;
  RoadNodeId node_id = 0;
  ManualMarkingId manual_id = 0;
  RoadAreaId area_id = 0;

  bool operator==(const MarkingOwner&) const = default;
  bool operator<(const MarkingOwner& other) const {
    return std::tie(kind, segment_id, node_id, manual_id, area_id) <
           std::tie(other.kind, other.segment_id, other.node_id, other.manual_id, other.area_id);
  }
};
struct MarkingTrackKey {
  RoadSegmentId segment_id = 0;
  BoundaryId boundary_id = 0;
  MarkingRole role = MarkingRole::kLaneSeparator;

  bool operator==(const MarkingTrackKey&) const = default;
  bool operator<(const MarkingTrackKey& other) const {
    return std::tie(segment_id, boundary_id, role) <
           std::tie(other.segment_id, other.boundary_id, other.role);
  }
};
struct AutoMarkingKey {
  MarkingOwner owner{};
  MarkingRole role = MarkingRole::kLaneSeparator;
  std::optional<MarkingTrackKey> track{};
  std::optional<ApproachKey> approach{};

  bool operator==(const AutoMarkingKey&) const = default;
  bool operator<(const AutoMarkingKey& other) const {
    return std::tie(owner, role, track, approach) <
           std::tie(other.owner, other.role, other.track, other.approach);
  }
};

struct RoadLayoutStrip {
  RoadLayoutStripId id = 0;
  StripFunction function = StripFunction::kCarriageway;
  double width_m = 0.0;
  double cross_slope = 0.0;
  SurfaceStyleId style_id{};
  LaneSideMarkingPolicy side_marking{};

  bool operator==(const RoadLayoutStrip&) const = default;
};
struct LaneBand {
  LaneId id = 0;
  RoadLayoutStripId surface_strip_id = 0;
  double lateral_start_m = 0.0;
  double lateral_end_m = 0.0;
  LaneTravelDirection direction = LaneTravelDirection::kAlongSegment;

  bool operator==(const LaneBand&) const = default;
};
// Measured from the edge datum, the road-facing vertical face of whatever sits
// there. Lateral runs the way the section does, left to right.
struct ProfilePoint {
  double lateral_m = 0.0;
  double height_m = 0.0;

  bool operator==(const ProfilePoint&) const = default;
};
// A boundary occupies no layout width: its contour reaches into the strips
// beside it, which is what lets a gutter's top face come out of the walkway's
// declared width instead of being added to it.
struct BoundaryProfile {
  BoundaryId boundary_id = 0;
  BoundaryRole role = BoundaryRole::kCurb;
  std::vector<ProfilePoint> contour{};
  std::vector<SurfaceStyleId> segment_styles{};
  AutoMarkingPolicy marking{};

  bool operator==(const BoundaryProfile&) const = default;
};
enum class RoadClass {
  kUnspecified,
  kLocal,
  kCollector,
  kArterial,
  // These two never meet each other in a junction.
  kRamp,
  kMotorway,
};
struct RoadLayoutTemplate {
  RoadLayoutTemplateId id = 0;
  // Never inferred from width or lane count: a 4 m alley and a 4 m ramp differ.
  RoadClass road_class = RoadClass::kUnspecified;
  std::vector<RoadLayoutStrip> strips{};
  std::vector<LaneBand> lane_bands{};
  // One per gap between strips, the two outer ends included, so there is always
  // one more boundary than strips.
  std::vector<BoundaryProfile> boundaries{};
  JunctionPaint junction_paint{};
  // Measured from the outer end of the first strip, which stands on the right
  // of the way the segment is drawn. NaN so a layout that never set it is rejected rather than silently centred.
  double alignment_offset_from_left_m =
      std::numeric_limits<double>::quiet_NaN();

  bool operator==(const RoadLayoutTemplate&) const = default;
};
struct DistanceRef { DistanceRefKind kind = DistanceRefKind::kFromStart; double value = 0.0; bool operator==(const DistanceRef&) const = default; };
struct RoadLayoutTransitionRule {
  RoadLayoutStripId strip_id = 0;
  TransitionAction action = TransitionAction::kContinue;

  bool operator==(const RoadLayoutTransitionRule&) const = default;
};

} // namespace city::road
