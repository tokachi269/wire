#pragma once

#include "city/road/authoritative_types/road_graph.hpp"
#include "city/road/derived_types/derived_road.hpp"
#include "city/road/input_types/requests.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace city::road {

namespace operations {
struct OperationPlan;
}
namespace generation {
struct RoadParts;
}

[[nodiscard]] BezierSpan MakeLine(Vec2d a, Vec2d b);
[[nodiscard]] BezierSpan MakeBezier(Vec2d p0, Vec2d p1, Vec2d p2, Vec2d p3);
[[nodiscard]] Path MakePath(std::vector<BezierSpan> spans);
[[nodiscard]] bool IsLinearSpan(const BezierSpan& span);
// The interval the draw tool would commit next. Preview and commit read the
// same rule, so the guide cannot disagree with the road it produces.
[[nodiscard]] Path PreviewDrawnInterval(const SavedRoadGraph& graph, RoadCorridorId corridor_id,
                                        RoadNodeId endpoint_node_id, Vec2d start, Vec2d end,
                                        SegmentShapeIntent intent);

// The height of the ground, or nothing where it has not been decided.
using Ground = std::function<std::optional<double>(Vec2d)>;

// The segment keeps its id up to `at_m`; the rest goes on as `rest_id`.
struct SegmentSplit {
  RoadSegmentId segment_id = 0;
  RoadSegmentId rest_id = 0;
  double at_m = 0.0;
  double length_m = 0.0;
};

class RoadState {
public:
  RoadState();

  // What later operations read the ground from. Not saved, and setting it
  // changes no road.
  void UseGround(Ground ground);

  [[nodiscard]] const SavedRoadGraph& graph() const;
  [[nodiscard]] const DerivedRoad& derived() const;
  // What the last operation parted, in order, for whoever keeps things by
  // segment id.
  [[nodiscard]] const std::vector<SegmentSplit>& last_splits() const { return splits_; }
  // The width of the walkway between the edge and the carriageway, 0 without one.
  [[nodiscard]] double WalkwayWidthM(RoadSegmentId segment_id, RoadSide side, double distance_m,
                                     double segment_length_m) const;

  [[nodiscard]] Result<RoadSegmentId> AddSegment(AddSegmentRequest request);
  [[nodiscard]] Result<RoadSegmentId> ExtendCorridorFromEnd(ExtendCorridorFromEndRequest request);
  [[nodiscard]] Result<RoadSegmentId> AddSegmentConnectedTo(AddSegmentConnectedToRequest request);
  [[nodiscard]] Result<RoadSegmentId> AddSegmentConnectedToSegment(AddSegmentConnectedToSegmentRequest request);
  [[nodiscard]] Result<RoadSegmentId> AddSegmentBetween(AddSegmentBetweenRequest request);
  [[nodiscard]] Result<RoadSegmentId> SplitSegmentAtDistance(SplitSegmentAtDistanceRequest request);
  [[nodiscard]] Result<bool> EditSegmentShape(EditSegmentShapeRequest request);
  [[nodiscard]] Result<bool> MoveNode(MoveNodeRequest request);
  [[nodiscard]] Result<bool> DeleteSegment(DeleteSegmentRequest request);
  [[nodiscard]] Result<bool> FitToGround(FitToGroundRequest request);
  [[nodiscard]] Result<SideOverrideId> AddSideOverride(AddSideOverrideRequest request);
  [[nodiscard]] Result<bool> RemoveSideOverride(RemoveSideOverrideRequest request);
  // How many of them no edge could take.
  [[nodiscard]] Result<std::size_t> SetGeneratedSideOverrides(const std::vector<AddSideOverrideRequest>& wanted);
  [[nodiscard]] Result<RoadAreaId> AddRoadArea(AddRoadAreaRequest request);
  [[nodiscard]] Result<bool> EditRoadArea(EditRoadAreaRequest request);
  [[nodiscard]] Result<bool> RemoveRoadArea(RemoveRoadAreaRequest request);
  [[nodiscard]] Result<bool> SetJunctionPriority(SetJunctionPriorityRequest request);
  [[nodiscard]] Result<bool> SetCornerCut(SetCornerCutRequest request);
  [[nodiscard]] Result<RoadLayoutTemplateId> AddRoadLayoutTemplate(AddRoadLayoutTemplateRequest request);
  [[nodiscard]] Result<bool> EditRoadLayoutTemplate(EditRoadLayoutTemplateRequest request);
  [[nodiscard]] Result<RoadStructureId> AddRoadStructure(AddRoadStructureRequest request);
  [[nodiscard]] Result<bool> SetSegmentStructure(SetSegmentStructureRequest request);
  [[nodiscard]] Result<bool> SetSegmentCondition(SetSegmentConditionRequest request);
  [[nodiscard]] Result<LaneId> AddLane(AddLaneRequest request);
  [[nodiscard]] Result<LaneId> EndLane(EndLaneRequest request);
  [[nodiscard]] Result<std::string> Save() const;
  [[nodiscard]] static Result<RoadState> Load(const std::string& text);

private:
  [[nodiscard]] Result<bool> Execute(const operations::OperationPlan& plan);
  // Executes a plan that adds `drawn`, and joins it to the roads it crosses.
  [[nodiscard]] Result<bool> Draw(const operations::OperationPlan& plan, RoadSegmentId drawn);

  SavedRoadGraph graph_{};
  DerivedRoad derived_{};
  std::shared_ptr<const generation::RoadParts> parts_{};
  std::vector<SegmentSplit> splits_{};
  std::uint64_t next_id_ = 1;
  Ground ground_{};
};

// Something round that stands on the ground, whoever owns it.
struct RoundThing {
  Vec3d at{};
  double radius_m = 0.0;

  bool operator==(const RoundThing&) const = default;
};

// The lines of one part, drawn again with room left round what stands on them.
struct BrokenLines {
  PartOwner owner{};
  std::vector<Mesh> meshes{};
};

// Only the parts whose lines something stands on. The road itself stays as it is.
[[nodiscard]] Result<std::vector<BrokenLines>> BreakLinesAround(const DerivedRoad& derived,
                                                                std::vector<RoundThing> things);

// Something set up through the paving, and the square that was opened for it.
struct SetThrough {
  RoundThing thing{};
  double beyond_m = 0.0;
  // As in WearMark.
  double share = 0.0;
  double strength = 0.0;

  bool operator==(const SetThrough&) const = default;
};

// What closing the paving round them left on one segment. Nothing where they
// stand beside its paving or on a kerb.
[[nodiscard]] Result<WearMesh> PatchesAround(const DerivedRoad& derived, RoadSegmentId segment_id,
                                             const std::vector<SetThrough>& things);

[[nodiscard]] Result<bool> ValidateGraphInvariants(const SavedRoadGraph& graph, const DerivedRoad& derived);
[[nodiscard]] Result<SegmentShape> SegmentShapeFromPath(const Path& path);
[[nodiscard]] Result<Path> DeriveCanonicalAlignment(Vec2d start, Vec2d end, const SegmentShape& shape);
[[nodiscard]] const Path* FindCanonicalAlignment(const DerivedRoad& derived, RoadSegmentId segment_id);
[[nodiscard]] const RoadCorridor* FindRoadCorridor(const SavedRoadGraph& graph,
                                                   RoadCorridorId corridor_id);
[[nodiscard]] const RoadCorridor* FindCorridorForSegment(const SavedRoadGraph& graph,
                                                         RoadSegmentId segment_id);
[[nodiscard]] Result<ResolvedSegmentDistance>
ResolveCorridorDistance(const SavedRoadGraph& graph, const DerivedRoad& derived,
                       CorridorDistanceRef distance);
[[nodiscard]] Result<bool> ValidatePath(const Path& path);
[[nodiscard]] Result<double> PathLength(const Path& path);
[[nodiscard]] Result<Vec2d> EvaluatePath(const Path& path,
                                         double distance_along_path_m);
[[nodiscard]] double EvaluateElevation(const DerivedSegment& segment,
                                       double segment_distance_m);
[[nodiscard]] std::vector<Vec2d> FlattenPath(const Path& path);

} // namespace city::road
