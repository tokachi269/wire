#pragma once

#include "city/road/authoritative_types/road_graph.hpp"

#include <optional>

namespace city::road {

struct AddSegmentRequest {
  Path alignment{};
  RoadLayoutTemplateId layout_template = 0;
  // The drawing mode the user chose. Left empty the intent is read back from
  // the control points, which cannot tell a drawn curve from a drawn line.
  std::optional<SegmentShapeIntent> intent{};
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  std::optional<double> start_elevation_m{};
  std::optional<double> end_elevation_m{};
  // An end that follows the ground takes its height wherever the ground has
  // been decided, and the elevation above elsewhere.
  bool start_follows_ground = false;
  bool end_follows_ground = false;
  RoadStructureId structure = 0;
};
struct AddSegmentConnectedToRequest {
  Path alignment{};
  RoadLayoutTemplateId layout_template = 0;
  RoadNodeId start_node = 0;
  EndpointRole connected_endpoint = EndpointRole::kStart;
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  std::optional<double> free_endpoint_elevation_m{};
  bool free_endpoint_follows_ground = false;
  RoadStructureId structure = 0;
};
struct AddSegmentConnectedToSegmentRequest {
  Path alignment{};
  RoadLayoutTemplateId layout_template = 0;
  RoadSegmentId start_segment = 0;
  double segment_distance_m = 0.0;
  EndpointRole connected_endpoint = EndpointRole::kStart;
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  std::optional<double> free_endpoint_elevation_m{};
  bool free_endpoint_follows_ground = false;
  RoadStructureId structure = 0;
};
struct RoadConnectionTarget {
  RoadNodeId node_id = 0;
  RoadSegmentId segment_id = 0;
  double segment_distance_m = 0.0;
};
struct AddSegmentBetweenRequest {
  Path alignment{};
  RoadLayoutTemplateId layout_template = 0;
  RoadConnectionTarget start{};
  RoadConnectionTarget end{};
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  RoadStructureId structure = 0;
};
struct ExtendCorridorFromEndRequest {
  RoadCorridorId corridor_id = 0;
  RoadNodeId endpoint_node_id = 0;
  Path extension{};
  RoadLayoutTemplateId layout_template = 0;
  std::optional<SegmentShapeIntent> intent{};
  std::optional<double> end_elevation_m{};
  bool end_follows_ground = false;
  RoadStructureId structure = 0;
};
struct SplitSegmentAtDistanceRequest {
  RoadSegmentId segment_id = 0;
  double segment_distance_m = 0.0;
};
struct EditSegmentShapeRequest { RoadSegmentId segment_id = 0; SegmentShape shape{}; };
struct MoveNodeRequest {
  RoadNodeId node_id = 0;
  Vec2d position{};
  std::optional<double> elevation_m{};
};
struct FitToGroundRequest { std::vector<RoadSegmentId> segment_ids{}; };
struct DeleteSegmentRequest { RoadSegmentId segment_id = 0; };
struct AddSideOverrideRequest {
  RoadSegmentId segment_id = 0;
  RoadSide side = RoadSide::kRight;
  double middle_m = 0.0;
  double length_m = 0.0;
  double edge_step_m = 0.0;
  double ramp_m = 0.0;
};
struct RemoveSideOverrideRequest { SideOverrideId id = 0; };
enum class JunctionPriority { kAuto, kOneRoadPasses, kAllStop };
struct SetJunctionPriorityRequest {
  RoadNodeId node_id = 0;
  JunctionPriority priority = JunctionPriority::kAuto;
  // The road to carry on through. Left out, the roads themselves decide.
  std::optional<ApproachKey> passing{};
};
// The corner on the left of `approach`, looking out from the junction.
struct SetCornerCutRequest {
  ApproachKey approach{};
  CornerCut cut = CornerCut::kAuto;
};
// A ring may run either way round. An added area is given its id.
struct AddRoadAreaRequest { RoadArea area{}; };
struct EditRoadAreaRequest { RoadArea area{}; };
struct RemoveRoadAreaRequest { RoadAreaId id = 0; };
struct AddRoadStructureRequest { RoadStructure structure{}; };
struct SetSegmentStructureRequest {
  std::vector<RoadSegmentId> segment_ids{};
  RoadStructureId structure = 0;
};
struct SetSegmentConditionRequest {
  std::vector<RoadSegmentId> segment_ids{};
  SurfaceCondition condition{};
};
struct AddRoadLayoutTemplateRequest { RoadLayoutTemplate layout_template{}; };
struct EditRoadLayoutTemplateRequest { RoadLayoutTemplate layout_template{}; };
struct AddLaneRequest {
  RoadCorridorId corridor_id = 0;
  LaneTravelDirection direction = LaneTravelDirection::kAlongSegment;
  RoadSide side = RoadSide::kLeft;
  SegmentPosition transition_start{};
  SegmentPosition transition_complete{};
  double lane_width_m = 0.0;
  // Painted between the new lane and the one beside it.
  AutoMarkingPolicy divider{};
};
struct EndLaneRequest {
  RoadCorridorId corridor_id = 0;
  LaneTravelDirection direction = LaneTravelDirection::kAlongSegment;
  RoadSide side = RoadSide::kLeft;
  SegmentPosition transition_start{};
  SegmentPosition transition_complete{};
};
} // namespace city::road
