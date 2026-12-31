#pragma once

#include "city/road/common_types.hpp"
#include "city/road/derived_types/shared_list.hpp"

#include <array>
#include <optional>
#include <tuple>

namespace city::road {

struct SectionBoundarySample {
  std::uint64_t boundary_id = 0;
  BoundaryRole role = BoundaryRole::kCurb;
  double lateral_m = 0.0;
  double height_m = 0.0;
  // Effective marking policy: the boundary policy and the adjacent lane side
  // policies merged into one during section evaluation.
  AutoMarkingPolicy marking{};
  bool hard_edge = false;
  // 0 where the sample does not meet the carriageway.
  double carriageway_side = 0.0;
  // lateral_m with the boundary's marking placement applied.
  double marking_lateral_m = 0.0;
  // Strips adjacent in template order; used to decide marking begin and end.
  RoadLayoutStripId left_strip_id = 0;
  RoadLayoutStripId right_strip_id = 0;
  double left_strip_width_m = 0.0;
  double right_strip_width_m = 0.0;
  double profile_v_m = 0.0;

  bool operator==(const SectionBoundarySample&) const = default;
};
enum class RenderStyleDomain {
  kSurface,
  kMarking,
};
struct RenderStyleRef {
  RenderStyleDomain domain = RenderStyleDomain::kSurface;
  std::uint64_t value = 0;

  bool operator==(const RenderStyleRef&) const = default;
  bool operator<(const RenderStyleRef& other) const {
    return std::tie(domain, value) < std::tie(other.domain, other.value);
  }
};
[[nodiscard]] inline RenderStyleRef RenderStyleFromSurface(SurfaceStyleId id) {
  return RenderStyleRef{RenderStyleDomain::kSurface, id.value};
}
[[nodiscard]] inline RenderStyleRef RenderStyleFromMarking(MarkingStyleId id) {
  return RenderStyleRef{RenderStyleDomain::kMarking, id.value};
}
enum class MeshUvMapping {
  kWorld,
  kAlongProfile,
};
struct MeshMaterialGroup {
  RenderStyleRef style{};
  std::uint32_t index_start = 0;
  std::uint32_t index_count = 0;

  bool operator==(const MeshMaterialGroup&) const = default;
};
struct SectionEvaluation {
  RoadSegmentId segment_id = 0;
  double segment_distance_m = 0.0;
  RoadLayoutTemplateId resolved_template_id = 0;
  std::vector<SectionBoundarySample> boundaries{};
  std::vector<RenderStyleRef> surface_styles{};

  bool operator==(const SectionEvaluation&) const = default;
};
// One profile swept along a road, the outline the mesh of its faces was made
// from. Rows follow each other along the road and points run to its left.
struct ProfileRun {
  std::size_t points_per_row = 0;
  std::vector<Vec3d> points{};
  // One per row, as uv0 has it.
  std::vector<double> along_m{};

  bool operator==(const ProfileRun&) const = default;
};
// The length of kerb a vertex belongs to, for whoever fits whole blocks into it.
// uv0 outside from_m and to_m is the one piece that goes round the next corner.
struct LaidLength {
  double from_m = 0.0;
  double to_m = 0.0;
  // Where that corner, or the end of the run, is: a little way into the site, so
  // that the two sides of a narrow road are far apart.
  Vec2d start{};
  Vec2d end{};
  // On the profile, as uv0 has it: the edge of the kerb, and its foot.
  double edge_m = 0.0;
  double foot_m = 0.0;

  bool operator==(const LaidLength&) const = default;
};
struct Mesh {
  RoadSegmentId owner_segment_id = 0;
  RenderStyleRef style{};
  MeshUvMapping uv_mapping = MeshUvMapping::kWorld;
  std::vector<Vec3d> vertices{};
  std::vector<std::uint32_t> indices{};
  std::vector<Vec3d> normals{};
  std::vector<Vec2d> uv0{};
  std::vector<MeshMaterialGroup> material_groups{};
  // Only where uv0 runs along a profile.
  std::vector<ProfileRun> runs{};
  // One per vertex, only where a shape was laid along the runs.
  std::vector<LaidLength> laid{};
  // One per vertex, only for paint: DerivedMarking::beside_m, negative where
  // that has none.
  std::vector<double> beside_m{};

  bool operator==(const Mesh&) const = default;
};
// What use and repairs leave on the asphalt. docs/street_conditions.md says who
// decides how much of it is seen.
enum class WearKind : std::uint8_t {
  kDug,
  kDriven,
  // From one mouth of a junction to another. The strength is a part of kDriven's.
  kDrivenAcross,
  kRightEdge,
  kLeftEdge,
  // On the flat of a gutter, up to the foot of its kerb.
  kRightGutter,
  kLeftGutter,
  // Where the road ends against the lot beside it.
  kRightVerge,
  kLeftVerge,
  // A drain in the middle of what the water leaves before it.
  kDrain,
  kManhole,
  kLid,
  // Dug, and paved on to where the asphalt ends on the right, the left or both.
  kDugToRight,
  kDugToLeft,
  kDugAcross,
  // Closed again round what was set up there: on the asphalt with asphalt or
  // mortar as the share says, on any other paving with mortar.
  kRefilled,
  kMortared,
};
struct WearMark {
  WearKind kind = WearKind::kDug;
  // The lower, the sooner it is there on an ageing road.
  double share = 0.0;
  // How new a repair is, or how busy a lane.
  double strength = 0.0;
  double length_m = 0.0;
  double width_m = 0.0;
  std::uint32_t first_vertex = 0;
  std::uint32_t vertex_count = 0;

  bool operator==(const WearMark&) const = default;
};
struct WearMesh {
  RoadSegmentId owner_segment_id = 0;
  std::vector<Vec3d> vertices{};
  std::vector<std::uint32_t> indices{};
  // Along and across each mark, in metres from its corner.
  std::vector<Vec2d> uv0{};
  std::vector<WearMark> marks{};

  bool operator==(const WearMesh&) const = default;
};
// What one segment, connection or area asks of the ground: where it hides it, the
// edges the ground beside it has to meet, and what it has to stay below.
struct RoadFootprint {
  // One of the three; the others are 0.
  RoadSegmentId segment_id = 0;
  RoadNodeId node_id = 0;
  RoadAreaId area_id = 0;
  // Convex and counterclockwise.
  std::vector<std::vector<Vec2d>> pieces{};
  // With the outside to the right.
  std::vector<std::vector<Vec3d>> rims{};
  // The ground meets the rims with walls and no slopes.
  bool walled = false;
  // Counterclockwise.
  std::vector<std::array<Vec3d, 3>> ceilings{};

  bool operator==(const RoadFootprint&) const = default;
};

// The line where one side of a segment ends and the plot beside it begins,
// along the segment. Nothing is there across the mouth of a junction.
struct RoadEdge {
  RoadSegmentId segment_id = 0;
  RoadSide side = RoadSide::kLeft;
  std::vector<Vec3d> points{};
  // Along the centre line, one per point.
  std::vector<double> segment_distances_m{};
  double segment_length_m = 0.0;

  bool operator==(const RoadEdge&) const = default;
};

// The same line round the corner between two segments, with the outside to the
// right.
struct RoadCornerEdge {
  ApproachKey from{};
  RoadSide from_side = RoadSide::kRight;
  ApproachKey to{};
  RoadSide to_side = RoadSide::kRight;
  std::vector<Vec3d> points{};

  bool operator==(const RoadCornerEdge&) const = default;
};

enum class NodeConnectionKind {
  kPassThrough,
  kCorner,
  kJunction,
  // A ramp that comes away from the side of a road, or runs into it.
  kNose,
  kUnsupported,
};

struct ConnectionGate {
  ApproachKey approach{};
  RoadSegmentId segment_id = 0;
  RoadNodeId node_id = 0;
  Vec3d position{};
  Vec3d tangent{};
  Vec3d lateral{};
  Vec3d normal{0.0, 0.0, 1.0};
  std::vector<SectionBoundarySample> boundaries{};

  bool operator==(const ConnectionGate&) const = default;
};

struct ResolvedBoundaryCurve {
  std::uint64_t source_boundary_id = 0;
  std::uint64_t target_boundary_id = 0;
  BoundaryRole role = BoundaryRole::kOuterEdge;
  bool carries_marking = false;
  std::vector<Vec3d> points{};
  std::vector<Vec3d> marking_points{};
  ApproachKey source_approach{};
  ApproachKey target_approach{};

  bool operator==(const ResolvedBoundaryCurve&) const = default;
};

enum class SurfaceWinding {
  kLeftToRight,
  kRightToLeft,
};

struct ResolvedSurfaceStrip {
  RenderStyleRef style{};
  std::uint64_t left_boundary_id = 0;
  std::uint64_t right_boundary_id = 0;
  // The owner orders these rails so path direction crossed with left-to-right
  // is the front face. Emit preserves that winding for horizontal, sloped and
  // vertical faces instead of reinterpreting it against world up.
  std::vector<Vec3d> left{};
  std::vector<Vec3d> right{};
  SurfaceWinding winding = SurfaceWinding::kLeftToRight;
  // Closes the end of a profile instead of running along one.
  bool closes_end = false;

  bool operator==(const ResolvedSurfaceStrip&) const = default;
};

struct ResolvedSurfaceRegion {
  RenderStyleRef style{};
  std::vector<Vec3d> perimeter{};
  std::vector<std::vector<Vec3d>> holes{};

  bool operator==(const ResolvedSurfaceRegion&) const = default;
};

struct ConnectionGeometry {
  RoadNodeId node_id = 0;
  std::array<ApproachKey, 2> approaches{};
  std::vector<ResolvedBoundaryCurve> boundary_curves{};
  std::vector<ResolvedSurfaceStrip> surface_strips{};

  bool operator==(const ConnectionGeometry&) const = default;
};

struct JunctionGeometry {
  RoadNodeId node_id = 0;
  std::vector<ApproachKey> ordered_approaches{};
  std::vector<ResolvedBoundaryCurve> perimeter_curves{};
  std::vector<ResolvedSurfaceRegion> surface_regions{};
  std::vector<ResolvedSurfaceStrip> surface_strips{};

  bool operator==(const JunctionGeometry&) const = default;
};

// From `start_m` on: elevation + grade * d + grade_rate * d * d / 2.
struct GradePiece {
  double start_m = 0.0;
  double elevation_m = 0.0;
  double grade = 0.0;
  double grade_rate = 0.0;

  bool operator==(const GradePiece&) const = default;
};

// The sideways tilt a junction leaves at a gate, gone after `length_m`.
struct RollEasing {
  double gate_m = 0.0;
  double cross_slope = 0.0;
  double length_m = 0.0;

  bool operator==(const RollEasing&) const = default;
};

// A point the grade line of a segment passes through before it is rounded off.
struct GradePoint {
  double distance_m = 0.0;
  double elevation_m = 0.0;

  bool operator==(const GradePoint&) const = default;
};

struct VerticalProfile {
  // Empty until the nodes have decided how the ends sit; the road then runs
  // straight from one grade point to the next.
  std::vector<GradePiece> pieces{};
  RollEasing start_roll{};
  RollEasing end_roll{};

  bool operator==(const VerticalProfile&) const = default;
};

// The one flat surface everything inside a junction lies on.
struct JunctionPlane {
  Vec3d origin{};
  Vec2d gradient{};

  bool operator==(const JunctionPlane&) const = default;
};

// One segment resolved from the authoritative graph: canonical alignment, the
// distances every consumer shares, and the section evaluated at those distances.
// The opening as far as the surface has room for it. Nothing of it is drawn
// where it has none, or where the edge is no higher than it asks for.
struct DerivedSideOverride {
  SideOverrideId id = 0;
  RoadSide side = RoadSide::kRight;
  double from_m = 0.0;
  double to_m = 0.0;
  double ramp_m = 0.0;
  bool drawn = false;

  bool operator==(const DerivedSideOverride&) const = default;
};
// Where one side of a road is left open for a ramp.
struct SideOpening {
  RoadSide side = RoadSide::kRight;
  double from_m = 0.0;
  double to_m = 0.0;
  // The line along that side stops in between.
  double unlined_from_m = 0.0;
  double unlined_to_m = 0.0;
  // Where the ramp has points on the edge of the road.
  std::vector<double> stations_m{};

  bool operator==(const SideOpening&) const = default;
};
// A raised strip between carriageways. The samples run from the foot of one of
// its edges to the foot of the other. docs/road/architecture.md has the rules
// for its ends.
struct DerivedIsland {
  std::size_t first_sample = 0;
  std::size_t last_sample = 0;
  // Its straight sides; a rounded end lies outside them.
  double from_m = 0.0;
  double to_m = 0.0;
  bool drawn = false;
  bool closed_at_start = false;
  bool closed_at_end = false;

  bool operator==(const DerivedIsland&) const = default;
};
struct DerivedSegment {
  RoadSegmentId id = 0;
  Path alignment{};
  double length_m = 0.0;
  double start_elevation_m = 0.0;
  double end_elevation_m = 0.0;
  std::vector<GradePoint> grade_points{};
  VerticalProfile vertical{};
  double surface_start_m = 0.0;
  double surface_end_m = 0.0;
  std::vector<double> semantic_segment_distances_m{};
  std::vector<double> surface_segment_distances_m{};
  std::vector<SectionEvaluation> sections{};
  std::vector<DerivedSideOverride> side_overrides{};
  std::vector<DerivedIsland> islands{};
  std::vector<SideOpening> openings{};

  bool operator==(const DerivedSegment&) const = default;
};

// One approach of a connected node. Auto values and the values after user
// overrides live together so no second table is needed to compare them.
struct ResolvedApproach {
  ApproachKey key{};
  RoadLayoutTemplateId endpoint_template_id = 0;
  Vec3d position{};
  Vec3d tangent{};
  Vec3d lateral{};
  Vec3d normal{0.0, 0.0, 1.0};
  double auto_setback_m = 0.0;
  double resolved_setback_m = 0.0;
  double auto_lateral_shift_m = 0.0;
  double resolved_lateral_shift_m = 0.0;
  double gate_segment_distance_m = 0.0;
  // How the road sits at the gate, along the segment. `cross_slope` rises
  // toward the segment's left.
  double gate_elevation_m = 0.0;
  double gate_grade = 0.0;
  double gate_cross_slope = 0.0;
  // The gentle stretch a road that gives way keeps before the gate.
  double landing_m = 0.0;
  // Along the segment, at the centre of the paint.
  std::optional<double> stop_line_distance_m{};
  // The edge the lanes that stop there run along.
  RoadSide stop_side = RoadSide::kLeft;
  // Lights rather than a sign tell the traffic to stop.
  bool signalled = false;
  // Whoever comes out here waits for the other road, painted or not.
  bool gives_way = false;
  std::optional<double> crosswalk_distance_m{};
  double crosswalk_half_length_m = 0.0;
  // Boundaries whose line stops at the crosswalk, as none goes on round the corner.
  std::vector<std::uint64_t> edges_end_at_crosswalk{};
  // Along the segment, at the end of the letters next to the stop line.
  std::optional<double> stop_letters_distance_m{};
  double stop_letters_scale = 1.0;
  // Along the segment, at the middle of each sign painted before a crosswalk.
  std::vector<double> crosswalk_ahead_m{};
  // The junction at the other end is so near that the two read as one.
  bool nearly_touches_next = false;
  // Whether the road goes on through the node with the section it has here.
  bool section_continues = false;
  // Whether it is one of the two that a junction leaves unbroken.
  bool runs_through = false;
  // How far from the gate the road keeps the grade it has there.
  double held_m = 0.0;
  std::optional<SideOpening> opening{};
  // Of the road on the other side of the gate.
  RoadStructureId structure_beyond = 0;
  ConnectionGate gate{};

  bool operator==(const ResolvedApproach&) const = default;
};

struct DerivedArea {
  RoadAreaId id = 0;
  JunctionPlane plane{};

  bool operator==(const DerivedArea&) const = default;
};

struct ResolvedJunctionCorner {
  ApproachKey first_approach{};
  ApproachKey second_approach{};
  double radius_m = 0.0;
  // Length of the straight cut across the corner. Zero leaves it uncut.
  double cut_m = 0.0;
  bool first_has_walkway = false;
  bool second_has_walkway = false;
  // Whether a site stands between the two, so that there is a corner to cut.
  bool holds_a_site = false;

  // The site's edge runs straight behind a walkway, and only the kerb is round.
  bool walkway_behind() const { return first_has_walkway || second_has_walkway; }

  bool operator==(const ResolvedJunctionCorner&) const = default;
};

// One line across the ramp, by the distance along either road.
struct NoseRow {
  double ramp_m = 0.0;
  double main_m = 0.0;
  // From where on the ramp is not covered by the road.
  double from_lateral_m = 0.0;
  bool parted = false;

  bool operator==(const NoseRow&) const = default;
};
struct NoseLine {
  double lateral_m = 0.0;
  // Where it leaves the line of the road, along the ramp and along the road.
  double from_m = 0.0;
  double main_from_m = 0.0;

  bool operator==(const NoseLine&) const = default;
};
struct NoseLayout {
  RoadSide main_side = RoadSide::kRight;
  RoadSide ramp_outer = RoadSide::kRight;
  // Of the road's asphalt towards the ramp, where the two meet.
  double main_edge_m = 0.0;
  // From where the ramp shows beside the road to where the two stand apart.
  std::vector<NoseRow> rows{};
  SideOpening opening{};
  // Of the ramp, the outer one first. Empty where either road has none there.
  std::vector<NoseLine> lines{};
  double main_line_m = 0.0;
  double setback_m = 0.0;
  double main_held_m = 0.0;
  double ramp_elevation_m = 0.0;
  double ramp_grade = 0.0;
  double ramp_cross_slope = 0.0;

  bool operator==(const NoseLayout&) const = default;
};
struct ResolvedNoseLine {
  BoundaryId boundary_id = 0;
  std::vector<Vec3d> points{};

  bool operator==(const ResolvedNoseLine&) const = default;
};
struct NoseGeometry {
  std::vector<ResolvedSurfaceStrip> surface_strips{};
  std::vector<ResolvedNoseLine> lines{};
  std::vector<std::vector<Vec3d>> bars{};
  // The edge of the road the ramp's surface is sewn to.
  std::vector<Vec3d> seam{};

  bool operator==(const NoseGeometry&) const = default;
};
struct ResolvedNose {
  // The half of the through road the ramp runs beside.
  ApproachKey main{};
  ApproachKey ramp{};
  NoseLayout layout{};
  NoseGeometry geometry{};

  bool operator==(const ResolvedNose&) const = default;
};

// One connected node: what it is, the approaches after override resolution and
// the geometry that follows from them.
// The road that a junction leaves unbroken while the others give way.
struct ThroughRoad {
  ApproachKey from{};
  ApproachKey to{};
  // The two were drawn toward or away from each other.
  bool mirrored = false;
  std::vector<ResolvedSurfaceStrip> island_strips{};

  bool operator==(const ThroughRoad&) const = default;
};

struct ResolvedConnection {
  RoadNodeId node_id = 0;
  NodeConnectionKind kind = NodeConnectionKind::kUnsupported;
  NodeConnectionPolicyOverrideId applied_policy_override_id = 0;
  std::string reason{};
  RoadStructureId structure = 0;
  // Degree-two corners have one pair. Junction radii are resolved per adjacent
  // approach pair and never collapsed into a connection-wide value.
  double corner_radius_m = 0.0;
  double corner_control_m = 0.0;
  // The lines of a degree-two corner run straight until they meet.
  bool folds = false;
  std::optional<JunctionPlane> plane{};
  // Where two roads run on through a node: the grade they share, leaving along
  // the first ordered approach.
  double through_grade = 0.0;
  std::vector<ResolvedJunctionCorner> junction_corners{};
  std::vector<ApproachKey> ordered_approaches{};
  std::vector<ResolvedApproach> approaches{};
  ConnectionGeometry connection_geometry{};
  JunctionGeometry junction_geometry{};
  std::optional<ResolvedNose> nose{};
  std::optional<ThroughRoad> through{};

  bool operator==(const ResolvedConnection&) const = default;
};

struct DerivedLanePath {
  LaneConnectionId connection_id = 0;
  Path centerline{};
  std::vector<Vec3d> points{};
  double length_m = 0.0;
  double minimum_radius_m = 0.0;

  bool operator==(const DerivedLanePath&) const = default;
};

// A segment-owned lane centerline for inspection and editing. It reuses the
// segment section samples; it is not a render mesh or an authoritative path.
struct DerivedSegmentLanePath {
  RoadSegmentId segment_id = 0;
  LaneId lane_id = 0;
  LaneTravelDirection direction = LaneTravelDirection::kAlongSegment;
  RoadLayoutTemplateId start_template_id = 0;
  RoadLayoutTemplateId end_template_id = 0;
  double start_segment_distance_m = 0.0;
  double end_segment_distance_m = 0.0;
  std::vector<Vec3d> points{};

  bool operator==(const DerivedSegmentLanePath&) const = default;
};

struct DerivedBoundaryPath {
  BoundaryContinuationId continuation_id = 0;
  Path path{};
  double length_m = 0.0;

  bool operator==(const DerivedBoundaryPath&) const = default;
};

struct DerivedSeparationArea {
  LaneConnectionId connection_id = 0;
  std::vector<Vec3d> perimeter{};

  bool operator==(const DerivedSeparationArea&) const = default;
};

// One marking line or area, already placed in world space. The owner keeps
// identity explicit; emit only turns points into meshes.
struct DerivedMarking {
  MarkingOwner owner{};
  std::uint64_t boundary_id = 0;
  MarkingRole role = MarkingRole::kLaneSeparator;
  MarkingStyleId style_id{};
  LinePaint paint{};
  std::vector<Vec3d> points{};
  // Where the points lie along the road, and how long that is from node to node.
  // The broken lines of one road share its rhythm. Empty for a line by itself.
  std::vector<double> along_m{};
  double road_m = 0.0;
  // Whether the line goes on past its end, so that a dash there is only cut.
  bool goes_on_before = false;
  bool goes_on_after = false;
  std::vector<Vec3d> polygon{};
  // For each point of paint that wheels run over, how far it lies from the middle
  // of their lane. Empty for what lies along a lane.
  std::vector<double> beside_m{};

  bool operator==(const DerivedMarking&) const = default;
};

// What holds a raised road up at one place. docs/road/street_design.md says how
// the place is chosen.
struct DerivedPier {
  RoadSegmentId segment_id = 0;
  double distance_m = 0.0;
  // Of the middle of the road's underside.
  Vec3d position{};
  Vec2d left{};
  double deck_width_m = 0.0;
  double column_width_m = 0.0;
  SurfaceStyleId style_id{};
  // Of each column, from the middle towards the left. None where the road below
  // leaves no place for one.
  std::vector<double> columns_m{};

  bool operator==(const DerivedPier&) const = default;
};
// Where a raised road leaves less room above another than its structure asks.
struct DerivedHeadroom {
  PartOwner above{};
  PartOwner below{};
  // On the lower road, where the room is least.
  Vec3d at{};
  double clear_m = 0.0;
  double wanted_m = 0.0;

  bool operator==(const DerivedHeadroom&) const = default;
};

struct DerivedRoad {
  SharedList<DerivedSegment> segments{};
  SharedList<ResolvedConnection> connections{};
  SharedList<DerivedSegmentLanePath> segment_lane_paths{};
  SharedList<DerivedLanePath> lane_paths{};
  SharedList<DerivedBoundaryPath> boundary_paths{};
  SharedList<DerivedSeparationArea> separation_areas{};
  SharedList<DerivedMarking> markings{};
  SharedList<Mesh> segment_meshes{};
  SharedList<Mesh> connection_meshes{};
  SharedList<Mesh> junction_meshes{};
  SharedList<Mesh> marking_meshes{};
  SharedList<Mesh> structure_meshes{};
  SharedList<WearMesh> wear_meshes{};
  SharedList<DerivedArea> areas{};
  SharedList<Mesh> area_meshes{};
  SharedList<RoadFootprint> footprints{};
  SharedList<RoadEdge> edges{};
  SharedList<RoadCornerEdge> corner_edges{};
  SharedList<DerivedPier> piers{};
  SharedList<DerivedHeadroom> headrooms{};

  bool operator==(const DerivedRoad&) const = default;
};

[[nodiscard]] const DerivedSegment* FindDerivedSegment(const DerivedRoad& derived,
                                                       RoadSegmentId segment_id);
[[nodiscard]] const ResolvedConnection* FindResolvedConnection(const DerivedRoad& derived,
                                                               RoadNodeId node_id);
[[nodiscard]] const ResolvedApproach* FindResolvedApproach(const DerivedRoad& derived,
                                                           const ApproachKey& key);
[[nodiscard]] const SectionEvaluation* FindSectionAt(const DerivedSegment& segment,
                                                     double segment_distance_m);

} // namespace city::road
