#include "archive.hpp"

#include "../geometry/area_ring.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace city::road::persistence {
namespace {

bool finite(double value) {
  return std::isfinite(value);
}

bool finite(Vec2d value) {
  return finite(value.x) && finite(value.y);
}

bool finite(const BezierSpan& span) {
  return finite(span.p0) && finite(span.p1) && finite(span.p2) &&
         finite(span.p3);
}

bool finite(const SegmentShape& shape) {
  if (!finite(shape.start_handle) || !finite(shape.end_handle)) return false;
  return std::all_of(shape.internal_knots.begin(), shape.internal_knots.end(),
                     [](const SegmentKnot& knot) {
                       return finite(knot.position) && finite(knot.handle_in) &&
                              finite(knot.handle_out);
                     });
}

// Every table whose rows are handed an id.
template <typename Visit>
void for_each_id_table(Visit visit) {
  visit(&SavedRoadGraph::layout_templates);
  visit(&SavedRoadGraph::structures);
  visit(&SavedRoadGraph::nodes);
  visit(&SavedRoadGraph::transitions);
  visit(&SavedRoadGraph::segments);
  visit(&SavedRoadGraph::lane_connections);
  visit(&SavedRoadGraph::boundary_continuations);
  visit(&SavedRoadGraph::corridors);
  visit(&SavedRoadGraph::connection_policy_overrides);
  visit(&SavedRoadGraph::junction_marking_overrides);
  visit(&SavedRoadGraph::manual_lines);
  visit(&SavedRoadGraph::manual_areas);
  visit(&SavedRoadGraph::side_overrides);
  visit(&SavedRoadGraph::areas);
}
template <typename Visit>
void for_each_table(Visit visit) {
  for_each_id_table(visit);
  visit(&SavedRoadGraph::approach_geometry_overrides);
  visit(&SavedRoadGraph::auto_marking_overrides);
}

bool owns_id(const SavedRoadGraph& graph, std::uint64_t id) {
  int owners = 0;
  for_each_id_table([&](auto table) { owners += (graph.*table).contains(id) ? 1 : 0; });
  return id != 0 && owners == 1;
}

Result<bool> id_taken(std::string_view label) {
  return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                            std::string("road duplicate or zero ID: ") + std::string(label));
}

bool stands_at_its_node(const SavedRoadGraph& graph, const ApproachKey& key) {
  const RoadSegment* segment = graph.segments.find(key.segment_id);
  return segment != nullptr &&
         ((key.endpoint_role == EndpointRole::kStart && segment->node_a == key.node_id) ||
          (key.endpoint_role == EndpointRole::kEnd && segment->node_b == key.node_id));
}

Result<bool> check(const SavedRoadGraph& graph, const RoadLayoutTemplate& section) {
  if (!owns_id(graph, section.id)) return id_taken("section_template");
  if (section.strips.empty() ||
      section.boundaries.size() != section.strips.size() + 1) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "section template chain is incomplete");
  }
  std::set<RoadLayoutStripId> strips{};
  for (const RoadLayoutStrip& strip : section.strips) {
    if (strip.id == 0 || !strips.insert(strip.id).second ||
        !finite(strip.width_m) || !finite(strip.cross_slope) ||
        strip.width_m <= 0.0 ||
        static_cast<int>(strip.function) < 0 ||
        static_cast<int>(strip.function) > 3 ||
        !IsSurfaceStyle(strip.style_id)) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "section template strip is invalid");
    }
    for (const AutoMarkingPolicy& side :
         {strip.side_marking.left, strip.side_marking.right}) {
      if (static_cast<int>(side.role) < 0 || static_cast<int>(side.role) > 5 ||
          (side.enabled && (!IsMarkingStyle(side.style_id) ||
                            !IsLinePaint(side.paint)))) {
        return Result<bool>::Fail(
            CommitFailureCategory::kInvalidInput,
            "section template lane side marking is invalid");
      }
    }
  }
  std::set<LaneId> lane_ids{};
  for (const LaneBand& lane : section.lane_bands) {
    const auto strip = std::find_if(
        section.strips.begin(), section.strips.end(),
        [&lane](const RoadLayoutStrip& candidate) {
          return candidate.id == lane.surface_strip_id;
        });
    if (lane.id == 0 || !lane_ids.insert(lane.id).second ||
        strip == section.strips.end() ||
        strip->function != StripFunction::kCarriageway ||
        !finite(lane.lateral_start_m) || !finite(lane.lateral_end_m) ||
        static_cast<int>(lane.direction) < 0 ||
        static_cast<int>(lane.direction) > 1 ||
        lane.lateral_start_m < 0.0 ||
        lane.lateral_end_m <= lane.lateral_start_m ||
        lane.lateral_end_m > strip->width_m) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "section template lane allocation is invalid");
    }
  }
  for (std::size_t i = 0; i < section.lane_bands.size(); ++i) {
    for (std::size_t j = i + 1; j < section.lane_bands.size(); ++j) {
      const LaneBand& a = section.lane_bands[i];
      const LaneBand& b = section.lane_bands[j];
      if (a.surface_strip_id != b.surface_strip_id) continue;
      const bool overlaps =
          std::max(a.lateral_start_m, b.lateral_start_m) <
          std::min(a.lateral_end_m, b.lateral_end_m);
      if (overlaps) {
        return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                  "section template lane allocations overlap");
      }
    }
  }
  if (!IsJunctionPaint(section.junction_paint)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "section template junction paint is incomplete");
  }
  std::set<std::uint64_t> boundaries{};
  for (const BoundaryProfile& boundary : section.boundaries) {
    if (boundary.boundary_id == 0 ||
        !boundaries.insert(boundary.boundary_id).second ||
        boundary.contour.empty() ||
        boundary.segment_styles.size() + 1 != boundary.contour.size() ||
        static_cast<int>(boundary.role) < 0 ||
        static_cast<int>(boundary.role) > 3 ||
        static_cast<int>(boundary.marking.role) < 0 ||
        static_cast<int>(boundary.marking.role) > 5 ||
        (boundary.marking.enabled &&
         (!IsMarkingStyle(boundary.marking.style_id) ||
          !IsLinePaint(boundary.marking.paint)))) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "section template boundary is invalid");
    }
    double previous_lateral = -std::numeric_limits<double>::infinity();
    for (const ProfilePoint& point : boundary.contour) {
      if (!finite(point.lateral_m) || !finite(point.height_m) ||
          point.lateral_m < previous_lateral) {
        return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                  "section template boundary profile is invalid");
      }
      previous_lateral = point.lateral_m;
    }
    for (const SurfaceStyleId& style : boundary.segment_styles) {
      if (!IsSurfaceStyle(style)) {
        return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                  "section template boundary surface style is unknown");
      }
    }
  }
  double total_width = 0.0;
  for (const RoadLayoutStrip& strip : section.strips) total_width += strip.width_m;
  if (!finite(section.alignment_offset_from_left_m) ||
      section.alignment_offset_from_left_m < -internal::distance_epsilon ||
      section.alignment_offset_from_left_m >
          total_width + internal::distance_epsilon) {
    return Result<bool>::Fail(
        CommitFailureCategory::kInvalidInput,
        "section template alignment offset is outside the layout width");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const RoadNode& node) {
  if (!owns_id(graph, node.id)) return id_taken("node");
  if (!finite(node.position) || !finite(node.elevation_m)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road node position is non-finite");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const RoadLayoutTransition& transition) {
  if (!owns_id(graph, transition.id)) return id_taken("transition");
  if (!graph.layout_templates.contains(transition.from_template) ||
      !graph.layout_templates.contains(transition.to_template) ||
      !finite(transition.start.value) || !finite(transition.end.value) ||
      static_cast<int>(transition.start.kind) < 0 ||
      static_cast<int>(transition.start.kind) > 2 ||
      static_cast<int>(transition.end.kind) < 0 ||
      static_cast<int>(transition.end.kind) > 2 ||
      static_cast<int>(transition.anchor) < 0 ||
      static_cast<int>(transition.anchor) > 3 ||
      (transition.anchor == TransitionAnchor::kBoundary) !=
          (transition.anchor_boundary_id != 0)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "section transition is invalid");
  }
  if (transition.anchor == TransitionAnchor::kBoundary) {
    const auto has_anchor = [&graph, &transition](RoadLayoutTemplateId id) {
      const RoadLayoutTemplate* section = graph.layout_templates.find(id);
      return section != nullptr &&
             std::any_of(section->boundaries.begin(),
                         section->boundaries.end(),
                         [&transition](const BoundaryProfile& boundary) {
                           return boundary.boundary_id ==
                                  transition.anchor_boundary_id;
                         });
    };
    if (!has_anchor(transition.from_template) ||
        !has_anchor(transition.to_template)) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInvalidInput,
          "section transition anchor boundary reference is invalid");
    }
  }
  std::set<RoadLayoutStripId> rule_strips{};
  for (const RoadLayoutTransitionRule& rule : transition.rules) {
    if (rule.strip_id == 0 ||
        !rule_strips.insert(rule.strip_id).second ||
        static_cast<int>(rule.action) < 0 ||
        static_cast<int>(rule.action) > 5) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "section transition rule is invalid");
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const RoadStructure& structure) {
  if (!owns_id(graph, structure.id)) return id_taken("structure");
  const auto fail = [](const char* what) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, what);
  };
  if (static_cast<int>(structure.kind) < 0 || static_cast<int>(structure.kind) > 2 ||
      !IsSurfaceStyle(structure.style_id))
    return fail("road structure is of no known kind");
  const PierRule& piers = structure.piers;
  for (const double value : {structure.headroom_below_m, piers.spacing_m, piers.column_width_m, piers.clear_m,
                             piers.reach_m}) {
    if (!finite(value) || value < 0.0) return fail("road structure has a negative size");
  }
  if (piers.spacing_m > 0.0 && (structure.kind != StructureKind::kElevated || !(piers.column_width_m > 0.0)))
    return fail("road structure has piers that cannot stand");
  if (structure.contour.empty() && structure.kind == StructureKind::kCutting) return Result<bool>::Ok(true);
  if (structure.contour.size() < 2) return fail("road structure has no shape");
  for (const ProfilePoint& point : structure.contour) {
    if (!finite(point.lateral_m) || !finite(point.height_m) || point.lateral_m < 0.0)
      return fail("road structure reaches into the road");
  }
  const ProfilePoint& first = structure.contour.front();
  const ProfilePoint& last = structure.contour.back();
  const bool closes = structure.kind == StructureKind::kElevated ? last.height_m < 0.0 : last.height_m > 0.0;
  if (first.lateral_m != 0.0 || first.height_m != 0.0 || last.lateral_m != 0.0 || !closes)
    return fail("road structure does not begin and end at the edge of the road");
  return Result<bool>::Ok(true);
}

bool within(const std::optional<double>& value, double most) {
  return !value.has_value() || (*value >= 0.0 && *value <= most);
}

Result<bool> check(const SavedRoadGraph& graph, const RoadSegment& segment) {
  if (!owns_id(graph, segment.id)) return id_taken("segment");
  if (!graph.nodes.contains(segment.node_a) ||
      !graph.nodes.contains(segment.node_b) ||
      !graph.layout_templates.contains(segment.layout_template) ||
      (segment.structure != 0 && !graph.structures.contains(segment.structure)) ||
      (segment.transition.has_value() &&
       !graph.transitions.contains(*segment.transition)) ||
      !finite(segment.shape) || !finite(segment.corner_radius_m) ||
      segment.corner_radius_m < 0.0 ||
      static_cast<int>(segment.shape.intent) < 0 ||
      static_cast<int>(segment.shape.intent) > 1 ||
      !within(segment.condition.laid_years, 100.0) || !within(segment.condition.dirt, 1.0)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road segment is invalid");
  }
  const auto corridors = graph.corridors.referring(segment.id);
  if (corridors.size() != 1) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road segment does not belong to exactly one corridor");
  }
  double before = 0.0;
  for (const GradeBreak& at : segment.grade_breaks) {
    if (!finite(at.elevation_m) || !(at.along > before) || !(at.along < 1.0)) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road segment grade break is invalid");
    }
    before = at.along;
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const NodeConnectionPolicyOverride& policy) {
  if (!owns_id(graph, policy.id)) return id_taken("connection_policy");
  if (!graph.nodes.contains(policy.node_id) ||
      static_cast<int>(policy.policy) < 0 ||
      static_cast<int>(policy.policy) > 4) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "connection policy override is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const AutoMarkingOverride& override) {
  if (static_cast<int>(override.key.role) < 0 ||
      static_cast<int>(override.key.role) > 5) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "auto marking override is invalid");
  }
  if (override.key.owner.kind == MarkingOwner::Kind::kRoadSegment) {
    if (!graph.segments.contains(override.key.owner.segment_id) ||
        override.key.owner.node_id != 0 || override.key.owner.manual_id != 0 ||
        !override.key.track.has_value() || override.key.approach.has_value() ||
        override.key.track->segment_id != override.key.owner.segment_id ||
        override.key.track->role != override.key.role) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "auto marking segment override is invalid");
    }
  } else if (override.key.owner.kind == MarkingOwner::Kind::kJunction) {
    if (!graph.nodes.contains(override.key.owner.node_id) ||
        override.key.owner.segment_id != 0 || override.key.owner.manual_id != 0 ||
        override.key.track.has_value() || !override.key.approach.has_value()) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "auto marking junction override is invalid");
    }
  } else {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "auto marking manual override is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const JunctionMarkingOverride& override) {
  if (!owns_id(graph, override.id)) return id_taken("junction_marking_override");
  if (!graph.nodes.contains(override.node_id) ||
      static_cast<int>(override.action) < 0 ||
      static_cast<int>(override.action) > 2) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "junction marking override is invalid");
  }
  const auto valid_endpoint = [&](const JunctionMarkingEndpoint& endpoint) {
    return endpoint.approach.node_id == override.node_id &&
           stands_at_its_node(graph, endpoint.approach) &&
           endpoint.boundary_id != 0 &&
           static_cast<int>(endpoint.role) >= 0 &&
           static_cast<int>(endpoint.role) <= 5;
  };
  if (!valid_endpoint(override.source) ||
      (override.action == JunctionMarkingAction::kConnectToApproach &&
       (!override.target.has_value() || !valid_endpoint(*override.target))) ||
      (override.action != JunctionMarkingAction::kConnectToApproach &&
       override.target.has_value())) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "junction marking endpoint is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const ManualLineMarking& marking) {
  if (!owns_id(graph, marking.id)) return id_taken("manual_line");
  if (!graph.segments.contains(marking.owner_segment_id) ||
      !IsMarkingStyle(marking.style_id) || !IsLinePaint(marking.paint) ||
      marking.path.spans.empty() ||
      !std::all_of(marking.path.spans.begin(), marking.path.spans.end(),
                   [](const BezierSpan& span) { return finite(span); })) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "manual line marking is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const ManualAreaMarking& marking) {
  if (!owns_id(graph, marking.id)) return id_taken("manual_area");
  if (!graph.segments.contains(marking.owner_segment_id) ||
      !IsMarkingStyle(marking.style_id) ||
      !finite(marking.frame_origin) || !finite(marking.rotation_rad) ||
      !finite(marking.width_m) ||
      !finite(marking.length_m) || marking.width_m <= 0.0 ||
      marking.length_m <= 0.0) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "manual area marking is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const SideOverride& item) {
  constexpr double kLeastRampM = 0.05;
  if (!owns_id(graph, item.id)) return id_taken("side_override");
  if (!graph.segments.contains(item.segment_id) ||
      (item.side != RoadSide::kLeft && item.side != RoadSide::kRight) ||
      (item.middle.kind != DistanceRefKind::kFromStart && item.middle.kind != DistanceRefKind::kFromEnd) ||
      !finite(item.middle.value) || item.middle.value < 0.0 ||
      !finite(item.length_m) || item.length_m <= 0.0 ||
      !finite(item.edge_step_m) || item.edge_step_m < 0.0 ||
      !finite(item.ramp_m) || item.ramp_m < kLeastRampM) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "side override is invalid");
  }
  return Result<bool>::Ok(true);
}

bool stands_along(const AreaBays& bays, double edge_m, bool on_island) {
  constexpr double kSpareM = 1e-6;
  constexpr std::uint32_t kMostBays = 200;
  constexpr double kHalfTurn = 1.5707963267948966;
  if (bays.kind == AreaBayKind::kNone) return bays == AreaBays{};
  if (static_cast<int>(bays.kind) < 0 || static_cast<int>(bays.kind) > 3 || bays.count == 0 ||
      bays.count > kMostBays || !finite(bays.start_m) || bays.start_m < 0.0 || !finite(bays.length_m) ||
      bays.length_m <= 0.0 || !finite(bays.width_m) || bays.width_m <= 0.0 || !finite(bays.angle_rad) ||
      !IsMarkingStyle(bays.style_id) || !IsLinePaint(bays.paint))
    return false;
  if (bays.kind != AreaBayKind::kParallel && (bays.angle_rad <= 0.0 || bays.angle_rad >= kHalfTurn)) return false;
  // Cut into the outline, the teeth would cut the edge of the site as well.
  if (bays.kind == AreaBayKind::kSawtooth && !on_island) return false;
  return bays.start_m + internal::bays_length_m(bays) <= edge_m + kSpareM;
}

Result<bool> check(const SavedRoadGraph& graph, const RoadArea& area) {
  constexpr std::size_t kMostMouths = 2;
  constexpr double kLeastEdgeM = 0.1;
  constexpr double kLeastTurnBackCosine = -0.985;
  const auto fail = [](std::string_view why) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, std::string(why));
  };
  if (!owns_id(graph, area.id)) return id_taken("area");
  if (!finite(area.elevation_m)) return fail("the elevation of the area is invalid");
  std::vector<const AreaRing*> rings{&area.outline};
  for (const AreaRing& island : area.islands) rings.push_back(&island);
  std::vector<std::vector<Vec2d>> outlines{};
  std::set<RoadNodeId> mouths{};
  for (const AreaRing* ring : rings) {
    const bool on_island = ring != &area.outline;
    const RoadLayoutTemplate* edge = graph.layout_templates.find(ring->edge_template);
    if (edge == nullptr || (ring->edge_side != RoadSide::kLeft && ring->edge_side != RoadSide::kRight))
      return fail("the edge of the area has no section");
    if (on_island && internal::walkway_behind_kerb_m(*edge, ring->edge_side) <= 0.0)
      return fail("an island needs a kerb with a walkway behind it");
    if (ring->points.size() < 3) return fail("the edge of the area needs three points");
    std::vector<Vec2d>& corners = outlines.emplace_back();
    for (const AreaPoint& point : ring->points) {
      if (!finite(point.position) || !finite(point.radius_m) || point.radius_m < 0.0)
        return fail("a point of the area is invalid");
      corners.push_back(point.position);
    }
    for (std::size_t index = 0; index < corners.size(); ++index) {
      const Vec2d along = internal::subtract(corners[(index + 1) % corners.size()], corners[index]);
      const Vec2d next = internal::subtract(corners[(index + 2) % corners.size()], corners[(index + 1) % corners.size()]);
      const double edge_m = internal::magnitude(along);
      if (edge_m < kLeastEdgeM || internal::magnitude(next) < kLeastEdgeM ||
          internal::dot(internal::normalize(along), internal::normalize(next)) < kLeastTurnBackCosine)
        return fail("the edge of the area turns back on itself");
      const AreaPoint& point = ring->points[index];
      if (!stands_along(point.bays, edge_m, on_island)) return fail("vehicles do not fit along the edge of the area");
      if (on_island && !point.mouths.empty()) return fail("a road cannot open into an island");
      for (const RoadNodeId id : point.mouths) {
        if (!graph.nodes.contains(id) || !mouths.insert(id).second || graph.areas.referring(id).size() != 1)
          return fail("a road opens into more than one place of an area");
        const auto roads = graph.segments.referring(id);
        if (roads.size() != 1 || (*roads.begin())->node_a == (*roads.begin())->node_b ||
            !graph.connection_policy_overrides.referring(id).empty())
          return fail("a road has to end where it opens into an area");
        if ((*roads.begin())->structure != 0) return fail("only a road on the ground opens into an area");
      }
    }
    if (internal::ring_crosses_itself(corners) || internal::ring_area_m2(corners) <= 0.0)
      return fail("the edge of the area crosses itself");
  }
  if (mouths.size() > kMostMouths) return fail("at most two roads open into an area");
  for (std::size_t island = 1; island < outlines.size(); ++island) {
    if (internal::rings_cross(outlines.front(), outlines[island]) ||
        !internal::ring_holds(outlines.front(), outlines[island].front()))
      return fail("an island lies outside the area");
    for (std::size_t other = 1; other < island; ++other) {
      if (internal::rings_cross(outlines[other], outlines[island]) ||
          internal::ring_holds(outlines[other], outlines[island].front()) ||
          internal::ring_holds(outlines[island], outlines[other].front()))
        return fail("two islands of the area meet");
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const ApproachGeometryOverride& override) {
  if (!stands_at_its_node(graph, override.key) ||
      override == ApproachGeometryOverride{override.key} ||
      static_cast<int>(override.left_corner) < 0 || static_cast<int>(override.left_corner) > 2 ||
      (override.setback_m.has_value &&
       (!finite(override.setback_m.value) || override.setback_m.value < 0.0)) ||
      (override.lateral_shift_m.has_value &&
       !finite(override.lateral_shift_m.value))) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "approach geometry override is invalid");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const LaneConnection& connection) {
  if (!owns_id(graph, connection.id)) return id_taken("lane_connection");
  if (connection.source.segment_id == 0 || connection.source.lane_id == 0 ||
      connection.target.segment_id == 0 || connection.target.lane_id == 0 ||
      static_cast<int>(connection.source.endpoint_role) < 0 ||
      static_cast<int>(connection.source.endpoint_role) > 1 ||
      static_cast<int>(connection.target.endpoint_role) < 0 ||
      static_cast<int>(connection.target.endpoint_role) > 1 ||
      static_cast<int>(connection.kind) < 0 ||
      static_cast<int>(connection.kind) > 4) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "lane connection identity is invalid");
  }
  const auto leaves_from = [](const internal::LaneEndpointLookup& endpoint) {
    return endpoint.lane != nullptr &&
                   endpoint.lane->direction == LaneTravelDirection::kAlongSegment
               ? EndpointRole::kEnd
               : EndpointRole::kStart;
  };
  const internal::LaneEndpointLookup source =
      internal::find_lane_endpoint(graph, connection.source);
  const internal::LaneEndpointLookup target =
      internal::find_lane_endpoint(graph, connection.target);
  if (source.lane == nullptr || target.lane == nullptr ||
      connection.source.endpoint_role != leaves_from(source) ||
      connection.target.endpoint_role == leaves_from(target) ||
      source.node_id == 0 || source.node_id != target.node_id) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "lane connection endpoints are invalid");
  }
  for (const LaneConnection* other : graph.lane_connections.referring(connection.source.segment_id)) {
    if (other->id == connection.id || other->source != connection.source) continue;
    if (other->target == connection.target) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "lane connection endpoints are invalid");
    }
    if (other->kind != connection.kind ||
        (connection.kind != LaneConnectionKind::kSplit &&
         connection.kind != LaneConnectionKind::kJunctionMovement)) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "lane connection source is ambiguous");
    }
  }
  for (const LaneConnection* other : graph.lane_connections.referring(connection.target.segment_id)) {
    if (other->id == connection.id || other->target != connection.target) continue;
    if (other->kind != connection.kind ||
        (connection.kind != LaneConnectionKind::kMerge &&
         connection.kind != LaneConnectionKind::kJunctionMovement)) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "lane connection target is ambiguous");
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const BoundaryContinuation& continuation) {
  if (!owns_id(graph, continuation.id)) return id_taken("boundary_continuation");
  if (continuation.source.segment_id == 0 || continuation.source.boundary_id == 0 ||
      continuation.target.segment_id == 0 || continuation.target.boundary_id == 0 ||
      static_cast<int>(continuation.source.endpoint_role) < 0 ||
      static_cast<int>(continuation.source.endpoint_role) > 1 ||
      static_cast<int>(continuation.target.endpoint_role) < 0 ||
      static_cast<int>(continuation.target.endpoint_role) > 1 ||
      static_cast<int>(continuation.kind) < 0 ||
      static_cast<int>(continuation.kind) > 2) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "boundary continuation identity is invalid");
  }
  const internal::BoundaryEndpointLookup source =
      internal::find_boundary_endpoint(graph, continuation.source);
  const internal::BoundaryEndpointLookup target =
      internal::find_boundary_endpoint(graph, continuation.target);
  if (source.boundary == nullptr || target.boundary == nullptr ||
      source.node_id == 0 || source.node_id != target.node_id) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "boundary continuation endpoints are invalid");
  }
  for (const BoundaryContinuation* other :
       graph.boundary_continuations.referring(continuation.source.segment_id)) {
    if (other->id == continuation.id || other->source != continuation.source) continue;
    if (other->target == continuation.target) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "boundary continuation endpoints are invalid");
    }
    if (other->kind != continuation.kind ||
        continuation.kind != BoundaryContinuationKind::kSplit) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "boundary continuation source is ambiguous");
    }
  }
  for (const BoundaryContinuation* other :
       graph.boundary_continuations.referring(continuation.target.segment_id)) {
    if (other->id == continuation.id || other->target != continuation.target) continue;
    if (other->kind != continuation.kind ||
        continuation.kind != BoundaryContinuationKind::kMerge) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "boundary continuation target is ambiguous");
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check(const SavedRoadGraph& graph, const RoadCorridor& corridor) {
  if (!owns_id(graph, corridor.id)) return id_taken("corridor");
  if (corridor.layout_template_id == 0 || corridor.segments.empty()) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road corridor is empty or untyped");
  }
  std::vector<RoadSegmentId> named{};
  RoadNodeId expected_start = 0;
  for (const DirectedSegmentRef& ref : corridor.segments) {
    const RoadSegment* segment = graph.segments.find(ref.segment_id);
    if (segment == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road corridor segment reference is invalid or duplicated");
    }
    if (!named.empty() && (ref.reversed ? segment->node_b : segment->node_a) != expected_start) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road corridor segment references are not endpoint-continuous");
    }
    named.push_back(ref.segment_id);
    expected_start = ref.reversed ? segment->node_a : segment->node_b;
  }
  std::sort(named.begin(), named.end());
  if (std::adjacent_find(named.begin(), named.end()) != named.end()) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road corridor segment reference is invalid or duplicated");
  }
  return Result<bool>::Ok(true);
}

Result<bool> check_next_id(const SavedRoadGraph& graph, std::uint64_t next_id) {
  if (next_id == 0) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "road next_id is invalid");
  }
  std::uint64_t max_id = 0;
  for_each_id_table([&](auto table) {
    if (!(graph.*table).empty()) max_id = std::max<std::uint64_t>(max_id, (graph.*table).back().id);
  });
  if (next_id <= max_id) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road next_id does not exceed existing IDs");
  }
  return Result<bool>::Ok(true);
}

} // namespace

Result<bool> ValidateAuthoritativeGraph(const SavedRoadGraph& graph,
                                        std::uint64_t next_id) {
  Result<bool> result = check_next_id(graph, next_id);
  for_each_table([&](auto table) {
    for (const auto& row : graph.*table) {
      if (!result.ok) return;
      result = check(graph, row);
    }
  });
  return result;
}

Result<bool> ValidateAuthoritativeChange(const SavedRoadGraph& before,
                                         const SavedRoadGraph& after,
                                         std::uint64_t next_id) {
  bool section_changed = false;
  after.layout_templates.for_each_change(
      before.layout_templates, [&](const RoadLayoutTemplate* old, const RoadLayoutTemplate*) {
        section_changed = section_changed || old != nullptr;
      });
  if (section_changed) return ValidateAuthoritativeGraph(after, next_id);

  Result<bool> result = check_next_id(after, next_id);
  std::vector<std::uint64_t> named{};
  for_each_table([&](auto table) {
    (after.*table).for_each_change(before.*table, [&](const auto*, const auto* now) {
      if (result.ok && now != nullptr) result = check(after, *now);
    });
  });
  const auto name_id = [&named](const auto* old, const auto* now) {
    named.push_back(old != nullptr ? old->id : now->id);
  };
  after.nodes.for_each_change(before.nodes, name_id);
  after.segments.for_each_change(before.segments, [&](const RoadSegment* old, const RoadSegment* now) {
    name_id(old, now);
    for (const RoadSegment* segment : {old, now})
      if (segment != nullptr) named.insert(named.end(), {segment->node_a, segment->node_b});
  });
  after.connection_policy_overrides.for_each_change(
      before.connection_policy_overrides,
      [&named](const auto* old, const auto* now) { named.push_back((old != nullptr ? old : now)->node_id); });
  after.transitions.for_each_change(before.transitions, name_id);
  for_each_table([&](auto table) {
    if constexpr (requires { (after.*table).referring(std::uint64_t{}); }) {
      for (const std::uint64_t id : named) {
        for (const auto* row : (after.*table).referring(id)) {
          if (!result.ok) return;
          result = check(after, *row);
        }
      }
    }
  });
  // Which corridor a segment belongs to is the corridor's to say.
  after.corridors.for_each_change(before.corridors, [&](const RoadCorridor* old, const RoadCorridor* now) {
    std::vector<RoadSegmentId> had{};
    std::vector<RoadSegmentId> has{};
    if (old != nullptr) for (const DirectedSegmentRef& ref : old->segments) had.push_back(ref.segment_id);
    if (now != nullptr) for (const DirectedSegmentRef& ref : now->segments) has.push_back(ref.segment_id);
    std::sort(had.begin(), had.end());
    std::sort(has.begin(), has.end());
    std::vector<RoadSegmentId> moved{};
    std::set_symmetric_difference(had.begin(), had.end(), has.begin(), has.end(), std::back_inserter(moved));
    for (const RoadSegmentId id : moved) {
      const RoadSegment* segment = after.segments.find(id);
      if (result.ok && segment != nullptr) result = check(after, *segment);
    }
  });
  return result;
}

} // namespace city::road::persistence
