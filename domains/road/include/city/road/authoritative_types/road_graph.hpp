#pragma once

#include "city/road/common_types.hpp"
#include "city/road/keyed_rows.hpp"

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
// How a road that is not laid on the ground meets it.
enum class StructureKind { kElevated, kCutting, kTunnel };
// Nothing stands where the spacing is 0.
struct PierRule {
  double spacing_m = 0.0;
  double column_width_m = 0.0;
  // Between a column and the traffic below.
  double clear_m = 0.0;
  // How far beside the road the columns of a portal may stand.
  double reach_m = 0.0;

  bool operator==(const PierRule&) const = default;
};
// What a road carries with it where it leaves the ground, as registered by the
// product. docs/road/architecture.md says how the contour is read.
struct RoadStructure {
  RoadStructureId id = 0;
  StructureKind kind = StructureKind::kElevated;
  std::vector<ProfilePoint> contour{};
  SurfaceStyleId style_id{};
  double headroom_below_m = 0.0;
  PierRule piers{};

  bool operator==(const RoadStructure&) const = default;
};
// How the surface looks for its age. Without a value it follows from the place.
struct SurfaceCondition {
  std::optional<double> laid_years{};
  // 0 is swept, 1 is left alone.
  std::optional<double> dirt{};

  bool operator==(const SurfaceCondition&) const = default;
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
  // 0 on the ground.
  RoadStructureId structure = 0;
  SurfaceCondition condition{};

  bool operator==(const RoadSegment&) const = default;
};
struct RoadCorridor {
  RoadCorridorId id = 0;
  RoadLayoutTemplateId layout_template_id = 0;
  std::vector<DirectedSegmentRef> segments{};

  bool operator==(const RoadCorridor&) const = default;
};
enum class NodeConnectionPolicy {
  kForcePassThrough,
  kForceCorner,
  kForceJunction,
  // Of a junction as it is: who gives way.
  kOneRoadPasses,
  kAllStop
};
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
enum class CornerCut { kAuto, kNone, kCut };
struct ApproachGeometryOverride {
  ApproachKey key{};
  ManualDoubleOverride setback_m{};
  ManualDoubleOverride lateral_shift_m{};
  // Of the site on the left, looking out from the junction.
  CornerCut left_corner = CornerCut::kAuto;
  // The road that NodeConnectionPolicy::kOneRoadPasses is asked to carry.
  bool passes = false;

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
// Part of one side of a segment whose edge steps down lower than its section
// says. How it is drawn is in docs/road/operation_semantics.md.
struct SideOverride {
  SideOverrideId id = 0;
  RoadSegmentId segment_id = 0;
  RoadSide side = RoadSide::kRight;
  // The middle of the opening, from the nearer end.
  DistanceRef middle{};
  double length_m = 0.0;
  double edge_step_m = 0.0;
  // Over which either end of the opening comes back up, outside length_m.
  double ramp_m = 0.0;
  // Kept by SetGeneratedSideOverrides and replaced with the rest of its set.
  bool generated = false;

  bool operator==(const SideOverride&) const = default;
};
enum class AreaBayKind { kNone, kParallel, kAngled, kSawtooth };
// Places for vehicles to stand along one edge. docs/road/operation_semantics.md
// says how each kind is drawn.
struct AreaBays {
  AreaBayKind kind = AreaBayKind::kNone;
  std::uint32_t count = 0;
  // From the point the edge begins at.
  double start_m = 0.0;
  // Of one vehicle's place, along the vehicle and across it.
  double length_m = 0.0;
  double width_m = 0.0;
  // Between the vehicle and the edge.
  double angle_rad = 0.0;
  // Vehicles face the way the edge runs, or the other way.
  bool reversed = false;
  MarkingStyleId style_id{};
  LinePaint paint{};

  bool operator==(const AreaBays&) const = default;
};
// A corner, with what lies on the edge from here to the next one.
struct AreaPoint {
  Vec2d position{};
  double radius_m = 0.0;
  // Roads that end facing the edge and open into the area through it.
  std::vector<RoadNodeId> mouths{};
  AreaBays bays{};

  bool operator==(const AreaPoint&) const = default;
};
// Counterclockwise. The outline runs along the edge of the site, an island along
// the foot of its kerb.
struct AreaRing {
  std::vector<AreaPoint> points{};
  // The section and the side of it whose parts line the ring, from the edge of
  // the carriageway outward.
  RoadLayoutTemplateId edge_template = 0;
  RoadSide edge_side = RoadSide::kRight;

  bool operator==(const AreaRing&) const = default;
};
// A paved place that follows no line, such as a square with bus stands.
struct RoadArea {
  RoadAreaId id = 0;
  AreaRing outline{};
  std::vector<AreaRing> islands{};
  // Where no road opens into it.
  double elevation_m = 0.0;

  bool operator==(const RoadArea&) const = default;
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

// The other rows each kind of row names, by which it can be found. The section a
// segment uses is left out, and so is its structure: a whole town shares them.
struct RoadRefs {
  template <typename Visit>
  void operator()(const RoadSegment& row, Visit visit) const {
    visit(row.node_a);
    visit(row.node_b);
    visit(row.transition.value_or(0));
  }
  template <typename Visit>
  void operator()(const RoadCorridor& row, Visit visit) const {
    for (const DirectedSegmentRef& ref : row.segments) visit(ref.segment_id);
  }
  template <typename Visit>
  void operator()(const LaneConnection& row, Visit visit) const {
    visit(row.source.segment_id);
    visit(row.target.segment_id);
  }
  template <typename Visit>
  void operator()(const BoundaryContinuation& row, Visit visit) const {
    visit(row.source.segment_id);
    visit(row.target.segment_id);
  }
  template <typename Visit>
  void operator()(const NodeConnectionPolicyOverride& row, Visit visit) const {
    visit(row.node_id);
  }
  template <typename Visit>
  void operator()(const ApproachGeometryOverride& row, Visit visit) const {
    visit(row.key.node_id);
    visit(row.key.segment_id);
  }
  template <typename Visit>
  void operator()(const JunctionMarkingOverride& row, Visit visit) const {
    visit(row.node_id);
    visit(row.source.approach.segment_id);
    if (row.target.has_value()) visit(row.target->approach.segment_id);
  }
  template <typename Visit>
  void operator()(const AutoMarkingOverride& row, Visit visit) const {
    visit(row.key.owner.segment_id);
    visit(row.key.owner.node_id);
    if (row.key.track.has_value()) visit(row.key.track->segment_id);
    if (row.key.approach.has_value()) visit(row.key.approach->segment_id);
  }
  template <typename Visit>
  void operator()(const ManualLineMarking& row, Visit visit) const {
    visit(row.owner_segment_id);
  }
  template <typename Visit>
  void operator()(const ManualAreaMarking& row, Visit visit) const {
    visit(row.owner_segment_id);
  }
  template <typename Visit>
  void operator()(const SideOverride& row, Visit visit) const {
    visit(row.segment_id);
  }
  template <typename Visit>
  void operator()(const RoadArea& row, Visit visit) const {
    for (const AreaPoint& point : row.outline.points)
      for (const RoadNodeId node_id : point.mouths) visit(node_id);
  }
};
template <typename T, typename KeyOf = ById>
using RoadRows = LinkedRows<T, KeyOf, RoadRefs>;

struct SavedRoadGraph {
  KeyedRows<RoadNode, ById> nodes{};
  RoadRows<RoadSegment> segments{};
  RoadRows<RoadCorridor> corridors{};
  KeyedRows<RoadLayoutTemplate, ById> layout_templates{};
  KeyedRows<RoadLayoutTransition, ById> transitions{};
  KeyedRows<RoadStructure, ById> structures{};
  RoadRows<LaneConnection> lane_connections{};
  RoadRows<BoundaryContinuation> boundary_continuations{};
  RoadRows<NodeConnectionPolicyOverride> connection_policy_overrides{};
  RoadRows<ApproachGeometryOverride, ByKey> approach_geometry_overrides{};
  RoadRows<JunctionMarkingOverride> junction_marking_overrides{};
  RoadRows<AutoMarkingOverride, ByKey> auto_marking_overrides{};
  RoadRows<ManualLineMarking> manual_lines{};
  RoadRows<ManualAreaMarking> manual_areas{};
  RoadRows<SideOverride> side_overrides{};
  RoadRows<RoadArea> areas{};

  bool operator==(const SavedRoadGraph&) const = default;
};

} // namespace city::road
