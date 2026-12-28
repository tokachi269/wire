#pragma once

#include "city/road/common_types.hpp"

#include <optional>
#include <tuple>

namespace city::road {

struct RoadLayoutTransition {
  RoadLayoutTransitionId id = 0;
  RoadLayoutTemplateId from_template = 0;
  RoadLayoutTemplateId to_template = 0;
  DistanceRef start{};
  DistanceRef end{};
  TransitionAnchor anchor = TransitionAnchor::kCenter;
  BoundaryId anchor_boundary_id = 0;
  std::vector<RoadLayoutTransitionRule> rules{};

  bool operator==(const RoadLayoutTransition&) const = default;
};
struct RoadNode {
  RoadNodeId id = 0;
  Vec2d position{};
  double elevation_m = 0.0;
  // Read from the ground, so moving the node reads it again. A height a person
  // set stays as it was set.
  bool follows_ground = false;

  bool operator==(const RoadNode&) const = default;
};
struct SegmentKnot { Vec2d position{}; Vec2d handle_in{}; Vec2d handle_out{}; bool operator==(const SegmentKnot&) const = default; };
enum class SegmentShapeIntent {
  kCurve,
  kStraight,
};
struct SegmentShape {
  Vec2d start_handle{};
  std::vector<SegmentKnot> internal_knots{};
  Vec2d end_handle{};
  SegmentShapeIntent intent = SegmentShapeIntent::kCurve;

  bool operator==(const SegmentShape&) const = default;
};
// Where a road changes grade between its nodes. Rounded off when generated.
struct GradeBreak {
  // Share of the segment's length.
  double along = 0.0;
  double elevation_m = 0.0;

  bool operator==(const GradeBreak&) const = default;
};
struct RoadSegment {
  RoadSegmentId id = 0;
  RoadNodeId node_a = 0;
  RoadNodeId node_b = 0;
  SegmentShape shape{};
  RoadLayoutTemplateId layout_template = 0;
  std::optional<RoadLayoutTransitionId> transition{};
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  std::vector<GradeBreak> grade_breaks{};

  bool operator==(const RoadSegment&) const = default;
};
struct RoadCorridor {
  RoadCorridorId id = 0;
  RoadLayoutTemplateId layout_template_id = 0;
  std::vector<DirectedSegmentRef> segments{};

  bool operator==(const RoadCorridor&) const = default;
};
enum class NodeConnectionPolicy { kForcePassThrough, kForceCorner, kForceJunction };
struct NodeConnectionPolicyOverride {
  NodeConnectionPolicyOverrideId id = 0;
  RoadNodeId node_id = 0;
  NodeConnectionPolicy policy = NodeConnectionPolicy::kForceJunction;

  bool operator==(const NodeConnectionPolicyOverride&) const = default;
};
struct ManualDoubleOverride {
  bool has_value = false;
  double value = 0.0;

  bool operator==(const ManualDoubleOverride&) const = default;
};
struct ApproachGeometryOverride {
  ApproachKey key{};
  ManualDoubleOverride setback_m{};
  ManualDoubleOverride lateral_shift_m{};

  bool operator==(const ApproachGeometryOverride&) const = default;
};
struct ManualLineMarking {
  ManualMarkingId id = 0;
  RoadSegmentId owner_segment_id = 0;
  Path path{};
  MarkingStyleId style_id{};
  LinePaint paint{};

  bool operator==(const ManualLineMarking&) const = default;
};
struct ManualAreaMarking {
  ManualMarkingId id = 0;
  RoadSegmentId owner_segment_id = 0;
  Vec2d frame_origin{};
  double rotation_rad = 0.0;
  double width_m = 0.0;
  double length_m = 0.0;
  MarkingStyleId style_id{};

  bool operator==(const ManualAreaMarking&) const = default;
};
struct AutoMarkingOverride {
  AutoMarkingKey key{};
  bool suppressed = false;

  bool operator==(const AutoMarkingOverride&) const = default;
};
struct LaneConnection {
  LaneConnectionId id = 0;
  LaneEndpointKey source{};
  LaneEndpointKey target{};
  LaneConnectionKind kind = LaneConnectionKind::kContinuation;

  bool operator==(const LaneConnection&) const = default;
};
struct BoundaryContinuation {
  BoundaryContinuationId id = 0;
  BoundaryEndpointKey source{};
  BoundaryEndpointKey target{};
  BoundaryContinuationKind kind = BoundaryContinuationKind::kContinuation;

  bool operator==(const BoundaryContinuation&) const = default;
};
struct JunctionMarkingEndpoint {
  ApproachKey approach{};
  BoundaryId boundary_id = 0;
  MarkingRole role = MarkingRole::kCenterLine;

  bool operator==(const JunctionMarkingEndpoint&) const = default;
};
enum class JunctionMarkingAction {
  kTerminateAtGate,
  kConnectToApproach,
  kSuppress,
};
struct JunctionMarkingOverride {
  JunctionMarkingOverrideId id = 0;
  RoadNodeId node_id = 0;
  JunctionMarkingEndpoint source{};
  JunctionMarkingAction action = JunctionMarkingAction::kTerminateAtGate;
  std::optional<JunctionMarkingEndpoint> target{};

  bool operator==(const JunctionMarkingOverride&) const = default;
};
struct SavedRoadGraph {
  std::vector<RoadNode> nodes{};
  std::vector<RoadSegment> segments{};
  std::vector<RoadCorridor> corridors{};
  std::vector<RoadLayoutTemplate> layout_templates{};
  std::vector<RoadLayoutTransition> transitions{};
  std::vector<LaneConnection> lane_connections{};
  std::vector<BoundaryContinuation> boundary_continuations{};
  std::vector<NodeConnectionPolicyOverride> connection_policy_overrides{};
  std::vector<ApproachGeometryOverride> approach_geometry_overrides{};
  std::vector<JunctionMarkingOverride> junction_marking_overrides{};
  std::vector<AutoMarkingOverride> auto_marking_overrides{};
  std::vector<ManualLineMarking> manual_lines{};
  std::vector<ManualAreaMarking> manual_areas{};
};

} // namespace city::road
