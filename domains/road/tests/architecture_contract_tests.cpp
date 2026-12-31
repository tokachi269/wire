#include "city/road/road.hpp"
#include "city/road/street_plan.hpp"

#include "derived_view.hpp"
#include "fixtures/layouts.hpp"
#include "graph_edits.hpp"
#include "run_tests.hpp"
#include "../src/generation/generation.hpp"
#include "../src/generation/vertical.hpp"
#include "../src/geometry/area_ring.hpp"
#include "../src/geometry/triangulate.hpp"
#include "../src/lookup.hpp"
#include "../src/persistence/archive.hpp"

#include <bit>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <locale>
#include <map>
#include <numbers>
#include <random>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_set>

namespace {

#define ROAD_CONTRACT_EXPECT(condition, message) \
  do {                                           \
    if (!(condition)) {                          \
      failure = (message);                       \
      return false;                              \
    }                                            \
  } while (false)

using namespace city::road;

void append_boundary(std::ostringstream& out, const SectionBoundarySample& value) {
  out << value.boundary_id << ',' << static_cast<int>(value.role) << ',' << value.lateral_m << ','
      << value.height_m << ',' << value.marking.enabled << ','
      << static_cast<int>(value.marking.role) << ',' << value.marking.style_id.value << ';';
}

void append_approach(std::ostringstream& out, const ApproachKey& value) {
  out << value.node_id << ',' << value.segment_id << ','
      << static_cast<int>(value.endpoint_role);
}

void append_gate(std::ostringstream& out, const ConnectionGate& value) {
  append_approach(out, value.approach);
  out << ':' << value.segment_id << ',' << value.node_id << ',' << value.position.x << ',' << value.position.y << ','
      << value.position.z << ',' << value.tangent.x << ',' << value.tangent.y << ',' << value.tangent.z << ','
      << value.lateral.x << ',' << value.lateral.y << ',' << value.lateral.z << ','
      << value.normal.x << ',' << value.normal.y << ',' << value.normal.z << ':';
  for (const auto& boundary : value.boundaries) append_boundary(out, boundary);
}

void append_meshes(std::ostringstream& out, const city::road::SharedList<Mesh>& meshes) {
  out << meshes.size() << ':';
  for (const auto& mesh : meshes) {
    out << mesh.owner_segment_id << ',' << static_cast<int>(mesh.style.domain)
        << ':' << mesh.style.value << ',' << mesh.vertices.size() << ','
        << mesh.indices.size() << ':';
    for (const auto& vertex : mesh.vertices) out << vertex.x << ',' << vertex.y << ',' << vertex.z << ';';
    for (const auto index : mesh.indices) out << index << ',';
  }
}

std::string path_observation(const Path& path) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::hexfloat;
  for (const BezierSpan& span : path.spans) {
    out << span.p0.x << ',' << span.p0.y << ',' << span.p1.x << ','
        << span.p1.y << ',' << span.p2.x << ',' << span.p2.y << ','
        << span.p3.x << ',' << span.p3.y << ';';
  }
  return out.str();
}

void append_owner(std::ostringstream& out, const MarkingOwner& owner) {
  out << static_cast<int>(owner.kind) << ',' << owner.segment_id << ','
      << owner.node_id << ',' << owner.manual_id;
}

std::string derived_observation(const DerivedRoad& derived) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::hexfloat;
  out << derived.segments.size() << ':';
  for (const DerivedSegment& segment : derived.segments) {
    out << segment.id << ',' << segment.length_m << ',' << segment.surface_start_m << ','
        << segment.surface_end_m << ',' << segment.alignment.spans.size() << ':';
    for (const auto& span : segment.alignment.spans) {
      out << span.p0.x << ',' << span.p0.y << ',' << span.p1.x << ',' << span.p1.y << ','
          << span.p2.x << ',' << span.p2.y << ',' << span.p3.x << ',' << span.p3.y << ';';
    }
    for (double distance : segment.semantic_segment_distances_m) out << distance << ',';
    out << ':';
    for (double distance : segment.surface_segment_distances_m) out << distance << ',';
    out << ':' << segment.sections.size() << ':';
    for (const SectionEvaluation& section : segment.sections) {
      out << section.segment_id << ',' << section.segment_distance_m << ','
          << section.resolved_template_id << ':';
      for (const auto& boundary : section.boundaries) append_boundary(out, boundary);
      for (const auto& style : section.surface_styles) {
        out << static_cast<int>(style.domain) << ':' << style.value << ';';
      }
    }
  }
  out << derived.connections.size() << ':';
  for (const ResolvedConnection& connection : derived.connections) {
    out << connection.node_id << ',' << static_cast<int>(connection.kind) << ','
        << connection.corner_radius_m << ',' << connection.corner_control_m << ','
        << connection.applied_policy_override_id << ':';
    for (const ApproachKey& key : connection.ordered_approaches) {
      append_approach(out, key);
      out << ';';
    }
    for (const ResolvedApproach& approach : connection.approaches) {
      append_approach(out, approach.key);
      out << ',' << approach.endpoint_template_id << ',' << approach.auto_setback_m << ','
          << approach.resolved_setback_m << ',' << approach.resolved_lateral_shift_m << ','
          << approach.gate_segment_distance_m << ';';
      append_gate(out, approach.gate);
    }
    for (const auto& corner : connection.junction_corners) {
      append_approach(out, corner.first_approach);
      append_approach(out, corner.second_approach);
      out << ',' << corner.radius_m << ';';
    }
    out << connection.connection_geometry.surface_strips.size() << ':';
    for (const ResolvedSurfaceStrip& strip : connection.connection_geometry.surface_strips) {
      out << static_cast<int>(strip.style.domain) << ':' << strip.style.value << ','
          << strip.left_boundary_id << ',' << strip.right_boundary_id << ':';
      for (const Vec3d& point : strip.left) {
        out << point.x << ',' << point.y << ',' << point.z << ';';
      }
      for (const Vec3d& point : strip.right) {
        out << point.x << ',' << point.y << ',' << point.z << ';';
      }
    }
    out << connection.junction_geometry.surface_regions.size() << ','
        << connection.junction_geometry.surface_strips.size() << ':';
    for (const ResolvedSurfaceRegion& region : connection.junction_geometry.surface_regions) {
      out << static_cast<int>(region.style.domain) << ':' << region.style.value << ':';
      for (const Vec3d& point : region.perimeter) {
        out << point.x << ',' << point.y << ',' << point.z << ';';
      }
    }
  }
  out << derived.markings.size() << ':';
  for (const DerivedMarking& marking : derived.markings) {
    append_owner(out, marking.owner);
    out << ':' << marking.boundary_id << ',' << static_cast<int>(marking.role) << ','
        << marking.style_id.value << ',' << marking.paint.width_m << ',' << marking.paint.dash_m << ':';
    for (const Vec3d& point : marking.points) {
      out << point.x << ',' << point.y << ',' << point.z << ';';
    }
    out << ':';
    for (const Vec3d& point : marking.polygon) {
      out << point.x << ',' << point.y << ',' << point.z << ';';
    }
  }
  out << derived.footprints.size() << ':';
  for (const RoadFootprint& footprint : derived.footprints) {
    for (const auto& piece : footprint.pieces) {
      for (const Vec2d& point : piece) out << point.x << ',' << point.y << ';';
      out << ':';
    }
    for (const auto& rim : footprint.rims) {
      for (const Vec3d& point : rim) out << point.x << ',' << point.y << ',' << point.z << ';';
      out << ':';
    }
  }
  const auto append_edge = [&out](const auto& edge) {
    for (const Vec3d& point : edge.points) out << point.x << ',' << point.y << ',' << point.z << ';';
    out << ':';
  };
  for (const RoadEdge& edge : derived.edges) append_edge(edge);
  for (const RoadCornerEdge& edge : derived.corner_edges) append_edge(edge);
  append_meshes(out, derived.segment_meshes);
  append_meshes(out, derived.marking_meshes);
  append_meshes(out, derived.connection_meshes);
  append_meshes(out, derived.junction_meshes);
  append_meshes(out, derived.structure_meshes);
  return out.str();
}

std::uint64_t next_id_observation(std::string_view authoritative) {
  const std::string_view key = "next_id=";
  const std::size_t begin = authoritative.find(key);
  if (begin == std::string_view::npos) return 0;
  const std::size_t value_begin = begin + key.size();
  const std::size_t end = authoritative.find('\n', value_begin);
  return static_cast<std::uint64_t>(std::stoull(std::string(authoritative.substr(value_begin, end - value_begin))));
}

std::string query_observation(const RoadState& state) {
  std::ostringstream out;
  out << state.graph().nodes.size() << ',' << state.graph().segments.size() << ','
      << state.graph().layout_templates.size() << ',' << state.graph().transitions.size() << ','
      << state.graph().connection_policy_overrides.size() << ',' << state.graph().manual_lines.size() << ','
      << state.graph().manual_areas.size() << ':';
  for (const auto& node : state.graph().nodes) out << 'n' << node.id << ';';
  for (const auto& segment : state.graph().segments) out << 's' << segment.id << ';';
  for (const auto& gate : road_test_view::gates(state.derived())) out << 'g' << gate.segment_id << ',' << gate.node_id << ';';
  return out.str();
}

struct StateObservation {
  std::string authoritative{};
  std::string derived{};
  std::uint64_t next_id = 0;
  std::string query{};

  bool operator==(const StateObservation&) const = default;
};

StateObservation observe(const RoadState& state) {
  const auto saved = state.Save();
  if (!saved.ok) return {};
  return StateObservation{saved.value, derived_observation(state.derived()), next_id_observation(saved.value),
                          query_observation(state)};
}

template <typename Operation>
bool expect_failed_unchanged(RoadState& state, Operation&& operation, std::string_view label, std::string& failure) {
  const StateObservation before = observe(state);
  const auto result = operation();
  if (result.ok) {
    failure = std::string(label) + " unexpectedly succeeded";
    return false;
  }
  if (!(observe(state) == before)) {
    failure = std::string(label) + " changed authoritative, derived, next ID, or query state after failure";
    return false;
  }
  return true;
}

bool all_public_operation_validation_failures_are_atomic(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.AddSegment(city::road::AddSegmentRequest{{}, section}); }, "AddSegment", failure),
                       failure);
  const Path line = MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})});
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state,
                           [&] {
                              return state.ExtendCorridorFromEnd(
                                  ExtendCorridorFromEndRequest{999999, 999998,
                                                               line, section});
                           },
                           "ExtendCorridorFromEnd", failure),
                       failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{line, section, 999999}); },
                           "AddSegmentConnectedTo", failure), failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{line, section, 999999, 10.0}); },
                           "AddSegmentConnectedToSegment", failure), failure);
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          state,
          [&] {
            return state.AddSegmentBetween(AddSegmentBetweenRequest{
                line, section, RoadConnectionTarget{999998, 0, 0.0},
                RoadConnectionTarget{999999, 0, 0.0}});
          },
          "AddSegmentBetween", failure),
      failure);
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          state,
          [&] {
            return state.SplitSegmentAtDistance(
                SplitSegmentAtDistanceRequest{999999, 10.0});
          },
          "SplitSegmentAtDistance", failure),
      failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.DeleteSegment(city::road::DeleteSegmentRequest{999999}); }, "DeleteSegment", failure), failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.EditSegmentShape(city::road::EditSegmentShapeRequest{999999, {}}); }, "EditSegmentShape", failure),
                       failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.MoveNode(city::road::MoveNodeRequest{999999, {0.0, 0.0}}); }, "MoveNode", failure), failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{{}}); }, "AddRoadLayoutTemplate", failure),
                       failure);
  RoadLayoutTemplate missing = road_fixture::BidirectionalLayout(999999);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.EditRoadLayoutTemplate(city::road::EditRoadLayoutTemplateRequest{missing}); }, "EditRoadLayoutTemplate", failure),
                       failure);
  AddLaneRequest lane{};
  lane.corridor_id = 999999;
  lane.transition_start = SegmentPosition{999998, 0.1};
  lane.transition_complete = SegmentPosition{999998, 0.9};
  lane.lane_width_m = 3.0;
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state, [&] { return state.AddLane(lane); }, "AddLane", failure),
                       failure);
  return true;
}

bool extension_leaves_the_existing_segment_bit_identical(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);

  const RoadSegment before = state.graph().segments.front();
  const Path* alignment_before = FindCanonicalAlignment(state.derived(), first.value);
  ROAD_CONTRACT_EXPECT(alignment_before != nullptr, "extension baseline alignment is missing");
  const std::string shape_before = path_observation(*alignment_before);
  const auto nodes_before = state.graph().nodes;
  const RoadCorridorId corridor_id = state.graph().corridors.front().id;

  const auto extended = state.ExtendCorridorFromEnd(ExtendCorridorFromEndRequest{
      corridor_id, before.node_b,
      MakePath({MakeLine({20.0, 0.0}, {44.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(extended.ok, extended.error);

  // Extending appends. It does not rewrite the segment or the nodes that were
  // already confirmed.
  ROAD_CONTRACT_EXPECT(state.graph().segments.size() == 2 &&
                           state.graph().nodes.size() == nodes_before.size() + 1 &&
                           state.graph().corridors.size() == 1,
                       "extension did not append exactly one segment and one node");
  const auto retained =
      std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                   [id = first.value](const RoadSegment& segment) {
                     return segment.id == id;
                   });
  ROAD_CONTRACT_EXPECT(retained != state.graph().segments.end(),
                       "extension removed the segment it extended from");
  ROAD_CONTRACT_EXPECT(retained->node_a == before.node_a &&
                           retained->node_b == before.node_b &&
                           retained->layout_template == before.layout_template,
                       "extension changed the endpoints of the existing segment");
  const Path* alignment_after = FindCanonicalAlignment(state.derived(), first.value);
  ROAD_CONTRACT_EXPECT(
      alignment_after != nullptr && path_observation(*alignment_after) == shape_before,
      "extension changed the shape of the existing segment");
  for (const RoadNode& node : nodes_before) {
    const auto same = std::find_if(state.graph().nodes.begin(), state.graph().nodes.end(),
                                   [&node](const RoadNode& candidate) {
                                     return candidate.id == node.id;
                                   });
    ROAD_CONTRACT_EXPECT(
        same != state.graph().nodes.end() &&
            std::bit_cast<std::uint64_t>(same->position.x) ==
                std::bit_cast<std::uint64_t>(node.position.x) &&
            std::bit_cast<std::uint64_t>(same->position.y) ==
                std::bit_cast<std::uint64_t>(node.position.y),
        "extension moved a node that already existed");
  }
  return true;
}

bool confirmation_boundaries_define_segment_units(std::string& failure) {
  const Path first =
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})});
  const Path second =
      MakePath({MakeLine({20.0, 0.0}, {23.0, 4.0})});
  const Path complete =
      MakePath({first.spans.front(), second.spans.front()});

  RoadState one_operation{};
  const auto one_operation_section = road_fixture::AddLayout(one_operation, road_fixture::BidirectionalLayout(0));
  const auto complete_added =
      one_operation.AddSegment(AddSegmentRequest{complete, one_operation_section});
  ROAD_CONTRACT_EXPECT(complete_added.ok, complete_added.error);

  RoadState incremental{};
  const auto incremental_section = road_fixture::AddLayout(incremental, road_fixture::BidirectionalLayout(0));
  const auto first_added =
      incremental.AddSegment(AddSegmentRequest{first, incremental_section});
  ROAD_CONTRACT_EXPECT(first_added.ok, first_added.error);
  const RoadSegment& segment = incremental.graph().segments.front();
  const RoadCorridor* corridor =
      FindCorridorForSegment(incremental.graph(), segment.id);
  ROAD_CONTRACT_EXPECT(corridor != nullptr,
                       "initial segment has no road corridor");
  const auto extended = incremental.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{corridor->id, segment.node_b, second, incremental_section});
  ROAD_CONTRACT_EXPECT(extended.ok, extended.error);
  ROAD_CONTRACT_EXPECT(extended.value != first_added.value,
                       "extension reused the existing segment identity");
  ROAD_CONTRACT_EXPECT(incremental.graph().segments.size() == 2 &&
                           incremental.graph().nodes.size() == 3 &&
                           incremental.graph().corridors.size() == 1,
                       "extension did not create a local segment chain");
  ROAD_CONTRACT_EXPECT(
      one_operation.graph().segments.size() == 1 &&
          one_operation.graph().nodes.size() == 2 &&
          one_operation.graph().segments.front().shape.internal_knots.size() == 1,
      "one confirmed multi-span path was not retained as one user segment");
  ROAD_CONTRACT_EXPECT(
      incremental.graph().segments.size() == 2 &&
          incremental.graph().nodes.size() == 3,
      "a later confirmed extension did not create a new user segment");

  const auto before_first = observe(incremental);
  const Path prepend =
      MakePath({MakeLine({0.0, 0.0}, {-12.0, 16.0})});
  const auto prepended = incremental.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{corridor->id, segment.node_a, prepend, incremental_section});
  ROAD_CONTRACT_EXPECT(!prepended.ok && observe(incremental) == before_first,
                       "corridor start extension was not atomic unsupported");
  return true;
}

RoadLayoutTemplate off_centre_layout() {
  RoadLayoutTemplate layout = road_fixture::BidirectionalLayout(0);
  layout.alignment_offset_from_left_m = 3.0;
  return layout;
}

bool layout_alignment_offset_failures_are_atomic(std::string& failure) {
  RoadState state{};
  const auto accepted = road_fixture::AddLayout(state, off_centre_layout());
  ROAD_CONTRACT_EXPECT(accepted != 0, "an off-centre layout was rejected");
  const auto added = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), accepted});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);

  // An alignment that falls outside the layout it belongs to has no meaning,
  // and neither adding nor editing such a layout may leave anything behind.
  for (const double offset : {-0.5, 11.0,
                              std::numeric_limits<double>::quiet_NaN()}) {
    RoadLayoutTemplate rejected = road_fixture::BidirectionalLayout(0);
    rejected.alignment_offset_from_left_m = offset;
    ROAD_CONTRACT_EXPECT(
        expect_failed_unchanged(
            state,
            [&] {
              return state.AddRoadLayoutTemplate(
                  AddRoadLayoutTemplateRequest{rejected});
            },
            "AddRoadLayoutTemplate with an out-of-range alignment", failure),
        failure);

    RoadLayoutTemplate edited = road_fixture::BidirectionalLayout(accepted);
    edited.alignment_offset_from_left_m = offset;
    ROAD_CONTRACT_EXPECT(
        expect_failed_unchanged(
            state,
            [&] {
              return state.EditRoadLayoutTemplate(
                  EditRoadLayoutTemplateRequest{edited});
            },
            "EditRoadLayoutTemplate with an out-of-range alignment", failure),
        failure);
  }

  // A layout that never said where its alignment runs is not a layout Core can
  // place, so it is rejected the same way.
  RoadLayoutTemplate unset = road_fixture::BidirectionalLayout(0);
  unset.alignment_offset_from_left_m = RoadLayoutTemplate{}.alignment_offset_from_left_m;
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          state,
          [&] {
            return state.AddRoadLayoutTemplate(AddRoadLayoutTemplateRequest{unset});
          },
          "AddRoadLayoutTemplate without an alignment offset", failure),
      failure);
  return true;
}

bool boundary_profile_failures_are_atomic(std::string& failure) {
  RoadState state{};
  const auto accepted = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  ROAD_CONTRACT_EXPECT(accepted != 0, "a guttered layout was rejected");
  ROAD_CONTRACT_EXPECT(
      state
          .AddSegment(AddSegmentRequest{
              MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), accepted})
          .ok,
      "a guttered road could not be drawn");

  // A profile reaching further than the strip it reaches into, one running
  // backwards, one with no face for a gap it spans, and one with a face style
  // that does not exist. None of them describes a section that can be built.
  std::vector<RoadLayoutTemplate> rejected{};
  RoadLayoutTemplate overruns = road_fixture::GutteredLayout(0);
  overruns.boundaries[1].contour.back().lateral_m = 9.0;
  rejected.push_back(overruns);
  RoadLayoutTemplate backwards = road_fixture::GutteredLayout(0);
  std::reverse(backwards.boundaries[1].contour.begin(),
               backwards.boundaries[1].contour.end());
  rejected.push_back(backwards);
  RoadLayoutTemplate unfaced = road_fixture::GutteredLayout(0);
  unfaced.boundaries[1].segment_styles.pop_back();
  rejected.push_back(unfaced);
  RoadLayoutTemplate unknown_face = road_fixture::GutteredLayout(0);
  unknown_face.boundaries[1].segment_styles.front() = SurfaceStyleId{0};
  rejected.push_back(unknown_face);

  for (RoadLayoutTemplate& candidate : rejected) {
    ROAD_CONTRACT_EXPECT(
        expect_failed_unchanged(
            state,
            [&] {
              return state.AddRoadLayoutTemplate(
                  AddRoadLayoutTemplateRequest{candidate});
            },
            "AddRoadLayoutTemplate with an unbuildable profile", failure),
        failure);
    candidate.id = accepted;
    ROAD_CONTRACT_EXPECT(
        expect_failed_unchanged(
            state,
            [&] {
              return state.EditRoadLayoutTemplate(
                  EditRoadLayoutTemplateRequest{candidate});
            },
            "EditRoadLayoutTemplate with an unbuildable profile", failure),
        failure);
  }
  return true;
}

bool off_centre_layout_survives_reverse_input_and_repeat(std::string& failure) {
  const auto build = [](bool reversed) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, off_centre_layout());
    const Path path =
        reversed ? MakePath({MakeLine({40.0, 0.0}, {0.0, 0.0})})
                 : MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})});
    const auto added = state.AddSegment(AddSegmentRequest{path, layout});
    return std::pair{added.ok, derived_observation(state.derived())};
  };
  const auto forward = build(false);
  const auto repeated = build(false);
  const auto reversed = build(true);
  ROAD_CONTRACT_EXPECT(forward.first && repeated.first && reversed.first,
                       "an off-centre road could not be drawn");
  ROAD_CONTRACT_EXPECT(forward.second == repeated.second,
                       "the same off-centre input produced different geometry");

  // Reversed input draws the same road the other way round, so the layout keeps
  // the same distances to the alignment, measured from its own left outer end.
  RoadState reverse_state{};
  const auto reverse_layout = road_fixture::AddLayout(reverse_state, off_centre_layout());
  ROAD_CONTRACT_EXPECT(
      reverse_state
          .AddSegment(AddSegmentRequest{
              MakePath({MakeLine({40.0, 0.0}, {0.0, 0.0})}), reverse_layout})
          .ok,
      "the reversed off-centre road could not be drawn");
  for (const SectionEvaluation* section :
       road_test_view::sections(reverse_state.derived())) {
    ROAD_CONTRACT_EXPECT(
        std::abs(section->boundaries.front().lateral_m + 3.0) < 1e-9 &&
            std::abs(section->boundaries.back().lateral_m - 7.0) < 1e-9,
        "reversed input changed what the layout measures from");
  }
  return true;
}

bool reverse_input_has_equivalent_geometry(std::string& failure) {
  const Path forward_path = MakePath({
      MakeLine({0.0, 0.0}, {20.0, 0.0}),
      MakeLine({20.0, 0.0}, {32.0, 16.0}),
  });
  Path reverse_path{};
  for (auto it = forward_path.spans.rbegin();
       it != forward_path.spans.rend(); ++it) {
    reverse_path.spans.push_back(
        BezierSpan{it->p3, it->p2, it->p1, it->p0});
  }
  RoadState forward{};
  const auto forward_section = road_fixture::AddLayout(forward, road_fixture::BidirectionalLayout(0));
  RoadState reverse{};
  const auto reverse_section = road_fixture::AddLayout(reverse, road_fixture::BidirectionalLayout(0));
  const auto forward_added =
      forward.AddSegment(AddSegmentRequest{forward_path, forward_section});
  const auto reverse_added =
      reverse.AddSegment(AddSegmentRequest{reverse_path, reverse_section});
  ROAD_CONTRACT_EXPECT(forward_added.ok && reverse_added.ok,
                       "reverse geometry setup failed");
  ROAD_CONTRACT_EXPECT(forward.graph().corridors.size() == 1 &&
                           reverse.graph().corridors.size() == 1,
                       "reverse corridor is missing");
  const RoadCorridor& forward_corridor = forward.graph().corridors.front();
  const RoadCorridor& reverse_corridor = reverse.graph().corridors.front();
  ROAD_CONTRACT_EXPECT(forward_corridor.segments.size() ==
                           reverse_corridor.segments.size(),
                       "reverse corridor segment count differs");
  const auto close = [](Vec2d a, Vec2d b) {
    return std::abs(a.x - b.x) <= 1e-9 &&
           std::abs(a.y - b.y) <= 1e-9;
  };
  const Path* forward_alignment = FindCanonicalAlignment(
      forward.derived(), forward_corridor.segments.front().segment_id);
  const Path* reverse_alignment = FindCanonicalAlignment(
      reverse.derived(), reverse_corridor.segments.front().segment_id);
  ROAD_CONTRACT_EXPECT(forward_alignment != nullptr &&
                           reverse_alignment != nullptr &&
                           forward_alignment->spans.size() ==
                               reverse_alignment->spans.size(),
                       "reverse canonical alignment is missing");
  for (std::size_t index = 0; index < forward_alignment->spans.size();
       ++index) {
    const BezierSpan& a = forward_alignment->spans[index];
    const BezierSpan& b =
        reverse_alignment->spans[reverse_alignment->spans.size() - 1 - index];
    ROAD_CONTRACT_EXPECT(
        close(a.p0, b.p3) && close(a.p1, b.p2) &&
            close(a.p2, b.p1) && close(a.p3, b.p0),
        "reverse canonical Bezier geometry differs");
  }
  const auto vertex_signature = [](const auto& meshes) {
    std::vector<std::string> signature{};
    for (const Mesh& mesh : meshes) {
      std::vector<std::array<long long, 3>> vertices{};
      vertices.reserve(mesh.vertices.size());
      for (const Vec3d& vertex : mesh.vertices) {
        vertices.push_back({
            std::llround(vertex.x * 1e6),
            std::llround(vertex.y * 1e6),
            std::llround(vertex.z * 1e6),
        });
      }
      std::sort(vertices.begin(), vertices.end());
      std::ostringstream row;
      row << static_cast<int>(mesh.style.domain) << ':' << mesh.style.value << ':';
      for (const auto& vertex : vertices) {
        row << vertex[0] << ',' << vertex[1] << ',' << vertex[2] << ';';
      }
      signature.push_back(row.str());
    }
    std::sort(signature.begin(), signature.end());
    return signature;
  };
  ROAD_CONTRACT_EXPECT(
      vertex_signature(forward.derived().segment_meshes) ==
          vertex_signature(reverse.derived().segment_meshes),
      "reverse surface mesh geometry differs");
  const auto equivalent_vertices = [](const std::vector<Mesh>& a,
                                      const std::vector<Mesh>& b,
                                      std::string& diagnostic) {
    if (a.size() != b.size()) {
      diagnostic = "mesh count";
      return false;
    }
    for (const Mesh& source : a) {
      const auto target = std::find_if(
          b.begin(), b.end(), [&source](const Mesh& candidate) {
            return candidate.style == source.style &&
                   candidate.vertices.size() == source.vertices.size();
          });
      if (target == b.end()) {
        diagnostic = "style or vertex count";
        return false;
      }
      std::vector<bool> matched(target->vertices.size(), false);
      for (const Vec3d& vertex : source.vertices) {
        bool found = false;
        for (std::size_t index = 0; index < target->vertices.size(); ++index) {
          if (matched[index]) continue;
          const Vec3d& candidate = target->vertices[index];
          if (std::abs(vertex.x - candidate.x) <= 1e-6 &&
              std::abs(vertex.y - candidate.y) <= 1e-6 &&
              std::abs(vertex.z - candidate.z) <= 1e-6) {
            matched[index] = true;
            found = true;
            break;
          }
        }
        if (!found) {
          double nearest = std::numeric_limits<double>::infinity();
          for (const Vec3d& candidate : target->vertices) {
            nearest = std::min(
                nearest,
                std::hypot(vertex.x - candidate.x,
                           vertex.y - candidate.y));
          }
          diagnostic = "unmatched " + std::to_string(vertex.x) + "," +
                       std::to_string(vertex.y) + " nearest=" +
                       std::to_string(nearest);
          return false;
        }
      }
    }
    return true;
  };
  const auto marking_centers = [](const auto& markings) {
    std::vector<Mesh> meshes{};
    for (const DerivedMarking& marking : markings) {
      Mesh mesh{};
      mesh.style = RenderStyleFromMarking(marking.style_id);
      mesh.vertices = marking.points;
      mesh.vertices.insert(mesh.vertices.end(), marking.polygon.begin(),
                           marking.polygon.end());
      meshes.push_back(std::move(mesh));
    }
    return meshes;
  };
  const std::vector<Mesh> forward_markings =
      marking_centers(forward.derived().markings);
  const std::vector<Mesh> reverse_markings =
      marking_centers(reverse.derived().markings);
  ROAD_CONTRACT_EXPECT(
      vertex_signature(forward_markings) == vertex_signature(reverse_markings),
      "reverse marking geometry differs");
  return true;
}

bool extension_semantic_boundaries_are_atomic(std::string& failure) {
  const Path base_path =
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})});
  const Path extension =
      MakePath({MakeLine({20.0, 0.0}, {32.0, 16.0})});

  RoadState connected{};
  const auto connected_section = road_fixture::AddLayout(connected, road_fixture::BidirectionalLayout(0));
  const auto connected_base =
      connected.AddSegment(AddSegmentRequest{base_path, connected_section});
  ROAD_CONTRACT_EXPECT(connected_base.ok, connected_base.error);
  const RoadSegment connected_segment = connected.graph().segments.front();
  const auto branch = connected.AddSegmentConnectedTo(
      AddSegmentConnectedToRequest{extension, connected_section, connected_segment.node_b});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          connected,
          [&] {
            const RoadCorridor* corridor =
                FindCorridorForSegment(connected.graph(),
                                       connected_segment.id);
            return connected.ExtendCorridorFromEnd(
                ExtendCorridorFromEndRequest{
                    corridor == nullptr ? 0 : corridor->id,
                    connected_segment.node_b, extension, connected_section});
          },
          "degree-two ExtendCorridorFromEnd", failure),
      failure);

  RoadState mixed_section{};
  const auto mixed_section_section = road_fixture::AddLayout(mixed_section, road_fixture::BidirectionalLayout(0));
  const auto section =
      mixed_section.AddRoadLayoutTemplate(
          AddRoadLayoutTemplateRequest{road_fixture::ExtraLaneLayout(0)});
  ROAD_CONTRACT_EXPECT(section.ok, section.error);
  const auto mixed_base =
      mixed_section.AddSegment(AddSegmentRequest{base_path, mixed_section_section});
  ROAD_CONTRACT_EXPECT(mixed_base.ok, mixed_base.error);
  const RoadSegment mixed_segment = mixed_section.graph().segments.front();
  const RoadCorridor* mixed_corridor =
      FindCorridorForSegment(mixed_section.graph(), mixed_segment.id);
  ROAD_CONTRACT_EXPECT(mixed_corridor != nullptr,
                       "mixed-section base has no corridor");
  const auto mixed_extension = mixed_section.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{mixed_corridor->id, mixed_segment.node_b,
                                   extension, section.value});
  ROAD_CONTRACT_EXPECT(mixed_extension.ok,
                       "mixed-section ExtendCorridorFromEnd failed: " +
                           mixed_extension.error);
  ROAD_CONTRACT_EXPECT(mixed_section.derived().connections.size() == 1,
                       "mixed-section extension did not create one connection");
  ROAD_CONTRACT_EXPECT(
      !mixed_section.derived().connections.front().connection_geometry
           .surface_strips.empty(),
      "mixed-section extension created no connector surface");

  RoadState from_start{};
  const auto from_start_section = road_fixture::AddLayout(from_start, road_fixture::BidirectionalLayout(0));
  const auto start_base =
      from_start.AddSegment(AddSegmentRequest{base_path, from_start_section});
  ROAD_CONTRACT_EXPECT(start_base.ok, start_base.error);
  const RoadSegment start_segment = from_start.graph().segments.front();
  const Path prepend =
      MakePath({MakeLine({0.0, 0.0}, {-12.0, 16.0})});
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          from_start,
          [&] {
            const RoadCorridor* corridor =
                FindCorridorForSegment(from_start.graph(), start_segment.id);
            return from_start.ExtendCorridorFromEnd(
                ExtendCorridorFromEndRequest{
                    corridor == nullptr ? 0 : corridor->id,
                    start_segment.node_a, prepend, from_start_section});
          },
          "corridor-start ExtendCorridorFromEnd", failure),
      failure);
  return true;
}

bool isolated_segment_uses_simple_path(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {30.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  ROAD_CONTRACT_EXPECT(state.derived().connections.empty(),
                       "isolated segment created a connection entity");
  ROAD_CONTRACT_EXPECT(road_test_view::gates(state.derived()).empty(),
                       "isolated segment created connection gates");
  ROAD_CONTRACT_EXPECT(state.derived().connection_meshes.empty() &&
                           state.derived().junction_meshes.empty(),
                       "isolated segment entered connection geometry");
  return true;
}

bool approach_override_resolves_and_persists_manual_fields(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 0.0}, {32.0, 24.0})}), section, base.value, 20.0});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  ROAD_CONTRACT_EXPECT(!state.derived().connections.empty(),
                       "T branch did not derive a resolved connection");
  const ResolvedConnection& connection = state.derived().connections.front();
  const ResolvedApproach& original = connection.approaches.front();
  const ApproachKey key = original.key;
  const double manual_setback = original.resolved_setback_m + 0.5;
  const auto state_saved = state.Save();
  ROAD_CONTRACT_EXPECT(state_saved.ok, state_saved.error);
  const std::uint64_t next_id = next_id_observation(state_saved.value);

  // The override is a saved row, not an operation. Connection resolution is the
  // only thing that reads it, so the fixture hands it straight to generation.
  SavedRoadGraph graph = state.graph();
  graph.approach_geometry_overrides.insert(ApproachGeometryOverride{
      key, ManualDoubleOverride{true, manual_setback},
      ManualDoubleOverride{true, 0.75}});
  const auto generated = generation::generate_road(graph);
  ROAD_CONTRACT_EXPECT(generated.ok, generated.error);
  const ResolvedApproach* resolved = FindResolvedApproach(generated.value, key);
  ROAD_CONTRACT_EXPECT(resolved != nullptr, "manual override lost the resolved approach");
  ROAD_CONTRACT_EXPECT(std::abs(resolved->resolved_setback_m - manual_setback) < 1e-9 &&
                           std::abs(resolved->resolved_lateral_shift_m - 0.75) < 1e-9,
                       "manual override was not consumed by the resolved approach");
  ROAD_CONTRACT_EXPECT(std::abs(resolved->auto_setback_m - (manual_setback - 0.5)) < 1e-9 &&
                           std::abs(resolved->auto_lateral_shift_m) < 1e-9,
                       "resolved approach lost the automatic values it overrode");
  ROAD_CONTRACT_EXPECT(resolved->gate.approach == key &&
                           resolved->gate.position.x == resolved->position.x &&
                           resolved->gate.position.y == resolved->position.y &&
                           resolved->gate.position.z == resolved->position.z,
                       "connection gate did not follow the resolved approach");
  const auto saved = persistence::SaveRoad(graph, next_id);
  ROAD_CONTRACT_EXPECT(saved.ok, saved.error);
  ROAD_CONTRACT_EXPECT(saved.value.find("approach_geometry_override.count=1\n") != std::string::npos &&
                           saved.value.find(".setback.value=") != std::string::npos &&
                           saved.value.find(".lateral_shift.value=") != std::string::npos,
                       "manual approach override fields were not persisted");
  const auto loaded = RoadState::Load(saved.value);
  ROAD_CONTRACT_EXPECT(loaded.ok, loaded.error);
  ROAD_CONTRACT_EXPECT(loaded.value.graph().approach_geometry_overrides.size() == 1,
                       "manual approach override did not survive load");
  const auto reloaded_resolved =
      FindResolvedApproach(loaded.value.derived(), key);
  ROAD_CONTRACT_EXPECT(reloaded_resolved != nullptr &&
                           std::abs(reloaded_resolved->resolved_setback_m - manual_setback) < 1e-9,
                       "loaded manual override was not consumed by the resolved approach");

  SavedRoadGraph negative = graph;
  change_row(negative.approach_geometry_overrides, negative.approach_geometry_overrides.front().key,
             [](auto& item) { item.setback_m = ManualDoubleOverride{true, -1.0}; });
  const auto rejected = persistence::SaveRoad(negative, next_id);
  ROAD_CONTRACT_EXPECT(!rejected.ok && rejected.failure_category ==
                                           CommitFailureCategory::kInvalidInput,
                       "a negative setback override was accepted as authoritative data");
  return true;
}

bool add_segment_build_failure_is_atomic(std::string& failure) {
  RoadState state{};
  RoadLayoutTemplate unusable{};
  unusable.junction_paint = road_fixture::PaintAtJunctions();
  unusable.road_class = city::road::RoadClass::kCollector;
  unusable.strips = {
      RoadLayoutStrip{10, StripFunction::kSidewalk, 1.0e308, 0.0, builtin_surface_styles::kSidewalk},
      RoadLayoutStrip{20, StripFunction::kCarriageway, 1.0e308, 0.0, builtin_surface_styles::kAsphalt},
      RoadLayoutStrip{30, StripFunction::kSidewalk, 1.0e308, 0.0, builtin_surface_styles::kSidewalk},
  };
  unusable.boundaries = road_fixture::WithPlainEnds({
      road_fixture::CurbBoundary(11, 0.0, 0.15, {}),
      road_fixture::CurbBoundary(21, 0.0, -0.15, {}),
  });
  // The widths overflow when they are summed, so the alignment sits at the left
  // outer end: the layout is accepted and the geometry build is what fails.
  unusable.alignment_offset_from_left_m = 0.0;
  const auto template_id = state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{std::move(unusable)});
  ROAD_CONTRACT_EXPECT(template_id.ok, template_id.error);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                           state,
                           [&] {
                             return state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}),
                                                     template_id.value});
                           },
                           "AddSegment build failure", failure),
                       failure);
  return true;
}

bool node_identity_does_not_come_from_position(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  const auto second = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {0.0, 20.0})}), section});
  const auto near = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0000001}, {-20.0, 0.0000001})}), section});
  ROAD_CONTRACT_EXPECT(first.ok && second.ok && near.ok, "independent segments could not be created");
  ROAD_CONTRACT_EXPECT(state.graph().nodes.size() == 6, "equal or near node positions were merged by geometry");
  ROAD_CONTRACT_EXPECT(state.graph().segments[0].node_a != state.graph().segments[1].node_a &&
                           state.graph().segments[0].node_a != state.graph().segments[2].node_a,
                       "node identity was inferred from equal or epsilon-near positions");
  return true;
}

bool segment_shape_edit_does_not_move_endpoint_authority(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const RoadNode before_a = state.graph().nodes[0];
  const RoadNode before_b = state.graph().nodes[1];
  const auto shape = SegmentShapeFromPath(
      MakePath({MakeBezier({3.0, 4.0}, {7.0, 10.0}, {16.0, -5.0}, {24.0, 2.0})}));
  ROAD_CONTRACT_EXPECT(shape.ok, shape.error);
  const auto edited = state.EditSegmentShape(city::road::EditSegmentShapeRequest{added.value, shape.value});
  ROAD_CONTRACT_EXPECT(edited.ok, edited.error);
  ROAD_CONTRACT_EXPECT(state.graph().nodes[0].id == before_a.id && state.graph().nodes[1].id == before_b.id &&
                           state.graph().nodes[0].position.x == before_a.position.x &&
                           state.graph().nodes[0].position.y == before_a.position.y &&
                           state.graph().nodes[1].position.x == before_b.position.x &&
                           state.graph().nodes[1].position.y == before_b.position.y,
                       "segment shape edit changed RoadNode endpoint authority");
  return true;
}

bool move_node_rederives_incident_alignment_endpoints(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);
  const RoadNodeId shared = state.graph().segments.front().node_b;
  const auto second = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{MakePath({MakeLine({20.0, 0.0}, {40.0, 0.0})}), section, shared});
  ROAD_CONTRACT_EXPECT(second.ok, second.error);
  const auto moved = state.MoveNode(city::road::MoveNodeRequest{shared, {20.0, 15.0}});
  ROAD_CONTRACT_EXPECT(moved.ok, moved.error);
  const Path* first_path = FindCanonicalAlignment(state.derived(), first.value);
  const Path* second_path = FindCanonicalAlignment(state.derived(), second.value);
  ROAD_CONTRACT_EXPECT(first_path != nullptr && second_path != nullptr, "incident canonical alignment is missing");
  ROAD_CONTRACT_EXPECT(first_path->spans.back().p3.x == 20.0 && first_path->spans.back().p3.y == 15.0 &&
                           second_path->spans.front().p0.x == 20.0 && second_path->spans.front().p0.y == 15.0,
                       "MoveNode did not rederive every incident canonical endpoint");
  ROAD_CONTRACT_EXPECT(IsLinearSpan(first_path->spans.back()) &&
                           IsLinearSpan(second_path->spans.front()),
                       "MoveNode did not preserve straight segment intent");
  ROAD_CONTRACT_EXPECT(state.graph().segments[0].node_b == shared && state.graph().segments[1].node_a == shared,
                       "MoveNode changed segment connectivity");
  return true;
}

bool generate_road_is_pure(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);

  const SavedRoadGraph graph = state.graph();
  const auto state_saved = state.Save();
  ROAD_CONTRACT_EXPECT(state_saved.ok, state_saved.error);
  const std::uint64_t graph_next_id = next_id_observation(state_saved.value);
  const auto before = persistence::SaveRoad(graph, graph_next_id);
  ROAD_CONTRACT_EXPECT(before.ok, before.error);
  const auto first = generation::generate_road(graph);
  const auto second = generation::generate_road(graph);
  ROAD_CONTRACT_EXPECT(first.ok && second.ok, "generate_road failed for a valid graph");
  ROAD_CONTRACT_EXPECT(derived_observation(first.value) == derived_observation(second.value),
                       "generate_road is not deterministic for the same graph");
  const auto after = persistence::SaveRoad(graph, graph_next_id);
  ROAD_CONTRACT_EXPECT(after.ok && after.value == before.value,
                       "generate_road changed its authoritative input");

  // Two roads of different width meeting at one node, with no transition
  // between them.
  SavedRoadGraph unsupported{};
  set_rows(unsupported.layout_templates,
           {road_fixture::BidirectionalLayout(1), road_fixture::ExtraLaneLayout(2)});
  set_rows(unsupported.nodes, {RoadNode{10, {0.0, 0.0}}, RoadNode{11, {20.0, 0.0}},
                               RoadNode{12, {40.0, 0.0}}});
  set_rows(unsupported.segments, {RoadSegment{20, 10, 11, {}, 1, std::nullopt},
                                  RoadSegment{21, 11, 12, {}, 2, std::nullopt}});
  set_rows(unsupported.corridors, {RoadCorridor{22, 1, {DirectedSegmentRef{20, false}}},
                                   RoadCorridor{23, 2, {DirectedSegmentRef{21, false}}}});
  const auto unsupported_before = persistence::SaveRoad(unsupported, 24);
  ROAD_CONTRACT_EXPECT(unsupported_before.ok, unsupported_before.error);
  const auto failed = generation::generate_road(unsupported);
  ROAD_CONTRACT_EXPECT(!failed.ok, "generate_road unexpectedly accepted an unsupported graph");
  const auto unsupported_after = persistence::SaveRoad(unsupported, 24);
  ROAD_CONTRACT_EXPECT(unsupported_after.ok && unsupported_after.value == unsupported_before.value,
                       "failed generate_road changed its authoritative input");
  return true;
}

const ResolvedApproach* approach_at(const ResolvedConnection& connection, RoadSegmentId segment_id) {
  const auto found = std::find_if(
      connection.approaches.begin(), connection.approaches.end(),
      [segment_id](const ResolvedApproach& item) { return item.key.segment_id == segment_id; });
  return found == connection.approaches.end() ? nullptr : &*found;
}

// Roads and junction must meet without a step, and every junction surface must
// stay within the section's own height of the plane.
bool lies_on_one_plane(const RoadState& state, const ResolvedConnection& connection, std::string& failure) {
  ROAD_CONTRACT_EXPECT(connection.plane.has_value(), "junction has no plane");
  std::vector<Vec3d> surface{};
  for (const Mesh& mesh : state.derived().junction_meshes) {
    for (const Vec3d& vertex : mesh.vertices) {
      const double above = vertex.z - generation::plane_elevation(*connection.plane, vertex.x, vertex.y);
      ROAD_CONTRACT_EXPECT(above > -0.2 && above < 0.3, "junction surface leaves its plane");
      surface.push_back(vertex);
    }
  }
  for (const ResolvedApproach& approach : connection.approaches) {
    const DerivedSegment* segment = FindDerivedSegment(state.derived(), approach.key.segment_id);
    const auto frame = generation::road_frame_at(*segment, approach.gate_segment_distance_m);
    ROAD_CONTRACT_EXPECT(frame.ok, frame.error);
    for (const SectionBoundarySample& boundary : approach.gate.boundaries) {
      const Vec3d edge = generation::place_on_frame(frame.value, boundary.lateral_m, boundary.height_m);
      ROAD_CONTRACT_EXPECT(
          std::any_of(surface.begin(), surface.end(),
                      [&edge](const Vec3d& vertex) {
                        return std::hypot(vertex.x - edge.x, vertex.y - edge.y, vertex.z - edge.z) < 1e-6;
                      }),
          "road edge and junction do not meet");
    }
  }
  return true;
}

bool junction_on_a_slope_is_one_plane(std::string& failure) {
  for (const bool crossing : {false, true}) {
    RoadState state{};
    const auto main_layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    const auto branch_layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
    AddSegmentRequest main{};
    main.alignment = MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})});
    main.layout_template = main_layout;
    main.start_elevation_m = 0.0;
    main.end_elevation_m = 12.0;
    const auto added = state.AddSegment(main);
    ROAD_CONTRACT_EXPECT(added.ok, added.error);
    AddSegmentConnectedToSegmentRequest branch{};
    branch.alignment = MakePath({MakeLine({50.0, 0.0}, {50.0, 40.0})});
    branch.layout_template = crossing ? main_layout : branch_layout;
    branch.start_segment = added.value;
    branch.segment_distance_m = 50.0;
    branch.free_endpoint_elevation_m = 8.0;
    const auto joined = state.AddSegmentConnectedToSegment(branch);
    ROAD_CONTRACT_EXPECT(joined.ok, joined.error);
    if (crossing) {
      AddSegmentConnectedToRequest opposite{};
      opposite.alignment = MakePath({MakeLine({50.0, 0.0}, {50.0, -40.0})});
      opposite.layout_template = main_layout;
      opposite.start_node = state.derived().connections.front().node_id;
      opposite.free_endpoint_elevation_m = 4.0;
      const auto crossed = state.AddSegmentConnectedTo(opposite);
      ROAD_CONTRACT_EXPECT(crossed.ok, crossed.error);
    }
    ROAD_CONTRACT_EXPECT(state.derived().connections.size() == 1, "expected one junction");
    const ResolvedConnection& connection = state.derived().connections.front();
    if (!lies_on_one_plane(state, connection, failure)) return false;
    const ResolvedApproach* through = approach_at(connection, added.value);
    const ResolvedApproach* side = approach_at(connection, joined.value);
    ROAD_CONTRACT_EXPECT(through != nullptr && side != nullptr, "junction approach is missing");
    if (crossing) {
      // 12% and 5% together pass the 11.5% limit, so both give a little.
      ROAD_CONTRACT_EXPECT(std::abs(std::hypot(through->gate_grade, through->gate_cross_slope) - 0.115) < 1e-9,
                           "crossing plane is steeper than allowed");
      ROAD_CONTRACT_EXPECT(side->gate_grade > 0.04 && side->landing_m == 0.0,
                           "a road that crosses the junction lost its grade");
    } else {
      ROAD_CONTRACT_EXPECT(std::abs(through->gate_grade - 0.12) < 1e-9 && through->gate_cross_slope == 0.0,
                           "the main road gave way to a side road");
      ROAD_CONTRACT_EXPECT(std::abs(std::abs(side->gate_cross_slope) - 0.12) < 1e-9 &&
                               std::abs(side->gate_grade) < 1e-9 && side->landing_m > 0.0,
                           "a side road does not sit on the main road's slope");
      const DerivedSegment* segment = FindDerivedSegment(state.derived(), joined.value);
      ROAD_CONTRACT_EXPECT(std::abs(generation::level_at(*segment, 30.0).cross_slope) < 1e-9,
                           "a side road never levels out");
    }
  }
  return true;
}

// Between two samples the road is drawn straight, so none may be left out where
// it is not.
bool samples_stand_where_the_road_changes(std::string& failure) {
  struct Case {
    const char* name;
    Path path;
    double end_m;
    std::vector<GradeBreak> breaks;
    std::size_t most_samples;
    double most_off_m;
  };
  const Path straight = MakePath({MakeLine({0.0, 0.0}, {400.0, 0.0})});
  const Case cases[] = {
      {"flat", straight, 0.0, {}, 2, 1e-9},
      {"one grade", straight, 12.0, {}, 2, 1e-9},
      {"over a crest", straight, 0.0, {{0.5, 10.0}}, 160, 2e-3},
      {"straight, a curve, straight",
       MakePath({MakeLine({0.0, 0.0}, {150.0, 0.0}), MakeBezier({150.0, 0.0}, {180.0, 0.0}, {200.0, 20.0}, {200.0, 50.0}),
                 MakeLine({200.0, 50.0}, {200.0, 200.0})}),
       0.0, {}, 50, 0.03},
  };
  for (const Case& item : cases) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    AddSegmentRequest request{item.path, layout};
    request.end_elevation_m = item.end_m;
    const auto added = state.AddSegment(request);
    ROAD_CONTRACT_EXPECT(added.ok, added.error);
    SavedRoadGraph graph = state.graph();
    change_row(graph.segments, added.value, [&item](RoadSegment& segment) { segment.grade_breaks = item.breaks; });
    const auto road = generation::generate_road(graph);
    ROAD_CONTRACT_EXPECT(road.ok, road.error);
    const DerivedSegment& segment = road.value.segments.front();
    const auto& at = segment.surface_segment_distances_m;
    ROAD_CONTRACT_EXPECT(at.size() >= 2 && at.size() <= item.most_samples,
                         std::string(item.name) + ": " + std::to_string(at.size()) + " samples");
    const auto edges = [&segment](double distance_m) {
      const auto frame = generation::road_frame_at(segment, distance_m).value;
      std::array<Vec3d, 2> points{};
      for (const int side : {0, 1}) {
        const double lateral_m = side == 0 ? -5.0 : 5.0;
        points[side] = {frame.position.x + frame.lateral.x * lateral_m, frame.position.y + frame.lateral.y * lateral_m,
                        frame.position.z + frame.lateral.z * lateral_m};
      }
      return points;
    };
    double most_off_m = 0.0;
    for (std::size_t index = 1; index < at.size(); ++index) {
      const auto from = edges(at[index - 1]);
      const auto to = edges(at[index]);
      for (int part = 1; part < 16; ++part) {
        const double t = part / 16.0;
        const auto on_road = edges(at[index - 1] + (at[index] - at[index - 1]) * t);
        for (const int side : {0, 1}) {
          const Vec3d along{to[side].x - from[side].x, to[side].y - from[side].y, to[side].z - from[side].z};
          const Vec3d off{on_road[side].x - from[side].x, on_road[side].y - from[side].y, on_road[side].z - from[side].z};
          const double share = (off.x * along.x + off.y * along.y + off.z * along.z) /
                               (along.x * along.x + along.y * along.y + along.z * along.z);
          most_off_m = std::max(most_off_m, std::hypot(off.x - along.x * share, off.y - along.y * share,
                                                       off.z - along.z * share));
        }
      }
    }
    ROAD_CONTRACT_EXPECT(most_off_m <= item.most_off_m,
                         std::string(item.name) + ": the road leaves its samples by " + std::to_string(most_off_m));
  }
  return true;
}

bool vertical_curve_joins_grades_smoothly(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  AddSegmentRequest first{};
  first.alignment = MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})});
  first.layout_template = layout;
  first.start_elevation_m = 0.0;
  first.end_elevation_m = 6.0;
  const auto added = state.AddSegment(first);
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  ExtendCorridorFromEndRequest next{};
  next.corridor_id = state.graph().corridors.front().id;
  next.endpoint_node_id = state.graph().segments.front().node_b;
  next.extension = MakePath({MakeLine({60.0, 0.0}, {120.0, 0.0})});
  next.layout_template = layout;
  next.end_elevation_m = 4.0;
  const auto extended = state.ExtendCorridorFromEnd(next);
  ROAD_CONTRACT_EXPECT(extended.ok, extended.error);
  const DerivedSegment* before = FindDerivedSegment(state.derived(), added.value);
  const DerivedSegment* after = FindDerivedSegment(state.derived(), extended.value);
  const auto end = generation::level_at(*before, before->length_m);
  const auto start = generation::level_at(*after, 0.0);
  ROAD_CONTRACT_EXPECT(std::abs(end.elevation_m - 6.0) < 1e-9 && std::abs(start.elevation_m - 6.0) < 1e-9,
                       "the road does not pass through its node");
  ROAD_CONTRACT_EXPECT(std::abs(end.grade - start.grade) < 1e-9, "the grade breaks at the node");
  for (const DerivedSegment* segment : {before, after}) {
    generation::RoadLevel previous = generation::level_at(*segment, 0.0);
    for (double distance = 0.1; distance <= segment->length_m; distance += 0.1) {
      const auto level = generation::level_at(*segment, distance);
      ROAD_CONTRACT_EXPECT(std::abs(level.grade - previous.grade) < 0.1 / 100.0 + 1e-6,
                           "the vertical curve is tighter than a local street allows");
      ROAD_CONTRACT_EXPECT(std::abs(level.elevation_m - previous.elevation_m -
                                    0.05 * (level.grade + previous.grade)) < 2e-5,
                           "elevation and grade disagree");
      previous = level;
    }
  }
  return true;
}

// A hill 9 m high whose sides reach 8 %, with bumps no road should follow.
std::optional<double> bumpy_hill(Vec2d at) {
  const double along = std::hypot(at.x, at.y * 0.3) / 180.0;
  const double hill = along >= 1.0 ? 0.0 : 4.5 * (1.0 + std::cos(along * 3.14159265358979));
  return hill + 0.12 * std::sin(at.x * 0.9) * std::cos(at.y * 0.7);
}

double steepest_grade(const DerivedSegment& segment) {
  double steepest = 0.0;
  for (double distance = 0.0; distance <= segment.length_m; distance += 0.25) {
    steepest = std::max(steepest, std::abs(generation::level_at(segment, distance).grade));
  }
  return steepest;
}

AddSegmentRequest ground_road(RoadLayoutTemplateId layout, Vec2d from, Vec2d to) {
  AddSegmentRequest request{};
  request.alignment = MakePath({MakeLine(from, to)});
  request.layout_template = layout;
  request.start_follows_ground = true;
  request.end_follows_ground = true;
  return request;
}

bool road_follows_the_ground_without_its_bumps(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  state.UseGround(bumpy_hill);
  const auto added = state.AddSegment(ground_road(layout, {-250.0, 0.0}, {250.0, 0.0}));
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const DerivedSegment& road = state.derived().segments.front();
  const std::size_t breaks = state.graph().segments.front().grade_breaks.size();
  ROAD_CONTRACT_EXPECT(breaks >= 3 && breaks <= 9, "the road has " + std::to_string(breaks) + " grade breaks");
  ROAD_CONTRACT_EXPECT(steepest_grade(road) <= 0.09 + 1e-9, "the road is steeper than its class allows");
  double farthest = 0.0;
  generation::RoadLevel previous = generation::level_at(road, 0.0);
  for (double distance = 0.1; distance <= road.length_m; distance += 0.1) {
    const auto level = generation::level_at(road, distance);
    farthest = std::max(farthest, std::abs(level.elevation_m - *bumpy_hill({distance - 250.0, 0.0})));
    ROAD_CONTRACT_EXPECT(std::abs(level.grade - previous.grade) < 0.1 / 100.0 + 1e-6,
                         "a grade break is rounded tighter than a local street allows");
    ROAD_CONTRACT_EXPECT(std::abs(level.elevation_m - previous.elevation_m -
                                  0.05 * (level.grade + previous.grade)) < 2e-5,
                         "elevation and grade disagree");
    previous = level;
  }
  ROAD_CONTRACT_EXPECT(farthest < 1.0, "the road leaves the ground by " + std::to_string(farthest) + " m");

  const auto split = state.SplitSegmentAtDistance({added.value, 180.0});
  ROAD_CONTRACT_EXPECT(split.ok, split.error);
  ROAD_CONTRACT_EXPECT(state.graph().segments[0].grade_breaks.size() + state.graph().segments[1].grade_breaks.size() == breaks,
                       "a split lost a grade break");
  const auto loaded = RoadState::Load(state.Save().value);
  ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.Save().value == state.Save().value &&
                           loaded.value.derived() == state.derived(),
                       "the loaded road differs from the saved one");
  return true;
}

bool road_cuts_through_a_cliff(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  state.UseGround([](Vec2d at) { return std::optional<double>{at.x < 100.0 ? 0.0 : 8.0}; });
  const auto added = state.AddSegment(ground_road(layout, {0.0, 0.0}, {200.0, 0.0}));
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const DerivedSegment& road = state.derived().segments.front();
  ROAD_CONTRACT_EXPECT(steepest_grade(road) <= 0.09 + 1e-9, "the road climbs the cliff");
  // As much cut above the cliff as fill below it.
  ROAD_CONTRACT_EXPECT(std::abs(generation::level_at(road, 100.0).elevation_m - 4.0) < 0.35,
                       "the cliff is not split between cut and fill");

  // Ends that nothing can bring closer leave a steep road rather than none.
  RoadState steep{};
  const auto steep_layout = road_fixture::AddLayout(steep, road_fixture::LocalStreetLayout(0));
  AddSegmentRequest fixed = ground_road(steep_layout, {0.0, 0.0}, {40.0, 0.0});
  fixed.start_follows_ground = fixed.end_follows_ground = false;
  fixed.start_elevation_m = 0.0;
  fixed.end_elevation_m = 8.0;
  ROAD_CONTRACT_EXPECT(steep.AddSegment(fixed).ok, "a steep road was refused");
  return true;
}

bool only_an_edit_moves_a_road_to_new_ground(std::string& failure) {
  double level_m = 2.0;
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  state.UseGround([&level_m](Vec2d at) {
    return at.x > 1000.0 ? std::nullopt : std::optional<double>{level_m};
  });
  const auto added = state.AddSegment(ground_road(layout, {0.0, 0.0}, {100.0, 0.0}));
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const auto elevation = [&state](std::size_t index) { return state.graph().nodes[index].elevation_m; };
  const RoadNodeId start = state.graph().nodes[0].id;
  const RoadNodeId end = state.graph().nodes[1].id;
  ROAD_CONTRACT_EXPECT(elevation(0) == 2.0 && elevation(1) == 2.0, "the road is not on the ground");
  level_m = 5.0;
  ROAD_CONTRACT_EXPECT(state.AddSegment(ground_road(layout, {0.0, 50.0}, {100.0, 50.0})).ok, "second road failed");
  ROAD_CONTRACT_EXPECT(elevation(0) == 2.0 && elevation(1) == 2.0, "new ground moved a road nobody touched");
  ROAD_CONTRACT_EXPECT(state.MoveNode({end, {110.0, 0.0}}).ok && elevation(0) == 2.0 && elevation(1) == 5.0,
                       "a moved node did not read the ground again");
  ROAD_CONTRACT_EXPECT(state.MoveNode({start, {0.0, 0.0}, 3.0}).ok && state.FitToGround({{added.value}}).ok,
                       "the road could not be fitted");
  ROAD_CONTRACT_EXPECT(elevation(0) == 3.0, "a height a person set was overwritten");
  level_m = 40.0;
  ROAD_CONTRACT_EXPECT(state.FitToGround({{added.value}}).ok &&
                           std::abs(elevation(1) - (3.0 + 0.09 * 110.0)) < 1e-9,
                       "the free end is steeper than the road allows");
  ROAD_CONTRACT_EXPECT(state.MoveNode({end, {1100.0, 0.0}}).ok && std::abs(elevation(1) - 12.9) < 1e-9,
                       "undecided ground changed a height");
  ROAD_CONTRACT_EXPECT(!state.FitToGround({{999999}}).ok, "a missing road was fitted");
  return true;
}

// Free ends, a bend and junctions of three and four roads, on slopes.
bool draw_sloped_network(RoadState& state) {
  const auto node_at = [](const RoadState& from, Vec2d at) {
    for (const RoadNode& node : from.graph().nodes) {
      if (std::hypot(node.position.x - at.x, node.position.y - at.y) < 1e-6) return node.id;
    }
    return RoadNodeId{0};
  };
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto add = [&](Vec2d from, Vec2d to, double from_m, double to_m) {
    const auto start = node_at(state, from);
    const auto end = node_at(state, to);
    const Path line = MakePath({MakeLine(from, to)});
    if (start != 0 && end != 0) return state.AddSegmentBetween({line, layout, {start}, {end}}).ok;
    if (start != 0) return state.AddSegmentConnectedTo({line, layout, start, EndpointRole::kStart, 4.0, to_m}).ok;
    if (end != 0) return state.AddSegmentConnectedTo({line, layout, end, EndpointRole::kEnd, 4.0, from_m}).ok;
    return state.AddSegment({line, layout, {}, 4.0, from_m, to_m}).ok;
  };
  return add({0, 0}, {80, 0}, 0.0, 4.0) && add({80, 0}, {160, 0}, 4.0, 8.0) &&
                           add({80, 0}, {90, 80}, 4.0, 6.0) && add({80, 0}, {80, -80}, 4.0, 2.0) &&
                           add({160, 0}, {200, 60}, 8.0, 9.0) && add({160, 0}, {200, -60}, 8.0, 9.0) &&
                           add({90, 80}, {150, 110}, 6.0, 6.0);
}

// The face of a kerb that stands up, at one end of a corner.
std::vector<std::size_t> steps_of(const ProfileRun& run, std::size_t row) {
  std::vector<std::size_t> steps{};
  for (std::size_t face = 0; face + 1 < run.points_per_row; ++face) {
    const Vec3d& a = run.points[row * run.points_per_row + face];
    const Vec3d& b = run.points[row * run.points_per_row + face + 1];
    if (std::abs(b.z - a.z) > 0.05 && std::hypot(b.x - a.x, b.y - a.y) < 0.05) steps.push_back(face);
  }
  return steps;
}

// The L gutter PL3 B500-H150: fewer faces than a street gutter has, and a walkway behind.
RoadLayoutTemplate with_walkway_gutters(RoadLayoutTemplate layout) {
  for (BoundaryProfile& boundary : layout.boundaries) {
    if (boundary.boundary_id == 100)
      boundary.contour = {{-0.15, 0.0}, {0.0, 0.0}, {0.015, -0.15}, {0.515, -0.12}};
    else if (boundary.boundary_id == 300)
      boundary.contour = {{-0.515, -0.12}, {-0.015, -0.15}, {0.0, 0.0}, {0.15, 0.0}};
    else
      continue;
    boundary.segment_styles.assign(3, builtin_surface_styles::kCurb);
  }
  return layout;
}

bool a_kerb_runs_into_the_kerb_round_the_corner(std::string& failure) {
  const std::array<std::pair<const char*, RoadLayoutTemplate>, 3> layouts{
      {{"walkway", with_walkway_gutters(road_fixture::BidirectionalLayout(0))},
       {"shoulder", with_walkway_gutters(road_fixture::ShoulderedLayout(0))},
       {"gutter", road_fixture::LocalStreetLayout(0)}}};
  for (const auto& [main_name, main_layout] : layouts) {
    for (const auto& [other_name, other_layout] : layouts) {
      for (const bool bend : {false, true}) {
        const std::string where = std::string(other_name) + (bend ? " round a bend from " : " into ") + main_name;
        RoadState state{};
        const auto main = road_fixture::AddLayout(state, main_layout);
        const auto other = road_fixture::AddLayout(state, other_layout);
        AddSegmentRequest through{};
        through.alignment = MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})});
        through.layout_template = main;
        const auto added = state.AddSegment(through);
        ROAD_CONTRACT_EXPECT(added.ok, where + ": " + added.error);
        const RoadNodeId corner = state.graph().segments.find(added.value)->node_b;
        AddSegmentConnectedToRequest next{};
        next.start_node = corner;
        next.layout_template = other;
        next.alignment = MakePath({MakeLine({0.0, 0.0}, {5.0, 60.0})});
        if (!bend) {
          AddSegmentConnectedToRequest onward = next;
          onward.layout_template = main;
          onward.alignment = MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})});
          const auto continued = state.AddSegmentConnectedTo(onward);
          ROAD_CONTRACT_EXPECT(continued.ok, where + ": " + continued.error);
        }
        const auto joined = state.AddSegmentConnectedTo(next);
        ROAD_CONTRACT_EXPECT(joined.ok, where + ": " + joined.error);
        const auto& meshes = bend ? state.derived().connection_meshes : state.derived().junction_meshes;
        ROAD_CONTRACT_EXPECT(!meshes.empty(), where + ": nothing was drawn");
        std::size_t kerbs = 0;
        for (const Mesh& mesh : meshes) {
          for (const ProfileRun& run : mesh.runs) {
            const auto from = steps_of(run, 0);
            const auto to = steps_of(run, run.along_m.size() - 1);
            kerbs += from.size();
            ROAD_CONTRACT_EXPECT(from == to, where + ": a kerb runs into the foot of another");
          }
          for (std::size_t at = 0; at < mesh.indices.size(); at += 3) {
            const Vec3d& a = mesh.vertices[mesh.indices[at]];
            const Vec3d& b = mesh.vertices[mesh.indices[at + 1]];
            const Vec3d& c = mesh.vertices[mesh.indices[at + 2]];
            const double up = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            ROAD_CONTRACT_EXPECT(up > -1e-3, where + ": a face leans over its road");
          }
        }
        ROAD_CONTRACT_EXPECT(kerbs >= 2, where + ": a kerb is missing");
        const auto lines = std::ranges::count_if(state.derived().markings, [corner](const DerivedMarking& marking) {
          return marking.role == MarkingRole::kCarriagewayEdge && marking.owner.segment_id == 0 &&
                 marking.owner.node_id == corner;
        });
        ROAD_CONTRACT_EXPECT(lines == (bend ? 2 : 3), where + ": lines round the corner: " + std::to_string(lines));
      }
    }
  }
  return true;
}

// Two side roads that miss each other by a few metres make one crossing to
// whoever drives through it, so nothing is painted between them.
bool nothing_is_painted_between_mouths_that_nearly_touch(std::string& failure) {
  for (const auto& [apart_m, painted] : {std::pair{16.0, false}, {40.0, true}}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto first = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})}), layout});
    ROAD_CONTRACT_EXPECT(first.ok, first.error);
    const RoadNodeId here = state.graph().segments.find(first.value)->node_b;
    const auto between =
        state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {apart_m, 0.0})}), layout, here});
    ROAD_CONTRACT_EXPECT(between.ok, between.error);
    const RoadNodeId there = state.graph().segments.find(between.value)->node_b;
    for (const auto& [from, end] : {std::pair{there, Vec2d{apart_m + 60.0, 0.0}}, {here, Vec2d{0.0, 60.0}},
                                    {there, Vec2d{apart_m, -60.0}}}) {
      const Vec2d start = from == here ? Vec2d{0.0, 0.0} : Vec2d{apart_m, 0.0};
      const auto joined = state.AddSegmentConnectedTo({MakePath({MakeLine(start, end)}), layout, from});
      ROAD_CONTRACT_EXPECT(joined.ok, joined.error);
    }
    std::size_t across = 0;
    std::size_t along = 0;
    for (const DerivedMarking& marking : state.derived().markings) {
      for (const Vec3d& at : marking.points.empty() ? marking.polygon : marking.points) {
        if (at.x < 0.5 || at.x > apart_m - 0.5 || std::abs(at.y) > 2.0) continue;
        across += marking.role == MarkingRole::kStopLine || marking.role == MarkingRole::kCrosswalk;
        along += marking.role == MarkingRole::kCenterLine;
      }
    }
    ROAD_CONTRACT_EXPECT((across > 0) == painted && (along > 0) == painted,
                         std::to_string(apart_m) + " m apart: " + std::to_string(across) + " across, " +
                             std::to_string(along) + " along");
  }
  return true;
}

// Seven roads at one place are a square, not a crossing.
bool up_to_six_roads_make_one_junction(std::string& failure) {
  RoadState state{};
  const auto wide = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto narrow = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  RoadNodeId middle = 0;
  for (int count = 1; count <= 7; ++count) {
    const double angle = 2.0 * std::numbers::pi * (count - 1) / 7.0;
    const Path path = MakePath({MakeLine({0.0, 0.0}, {60.0 * std::cos(angle), 60.0 * std::sin(angle)})});
    const auto layout = count % 3 == 1 ? wide : narrow;
    const auto added = count == 1 ? state.AddSegment({path, layout}) : state.AddSegmentConnectedTo({path, layout, middle});
    ROAD_CONTRACT_EXPECT(added.ok == (count < 7), std::to_string(count) + " roads: " + added.error);
    if (count == 1) middle = state.graph().segments.find(added.value)->node_a;
    if (count < 3 || count == 7) continue;
    const ResolvedConnection& connection = state.derived().connections.front();
    ROAD_CONTRACT_EXPECT(connection.kind == NodeConnectionKind::kJunction, "roads that meet are no junction");
    if (!lies_on_one_plane(state, connection, failure)) return false;
  }
  ROAD_CONTRACT_EXPECT(state.graph().segments.size() == 6, "a refused road was kept");
  return true;
}

bool road_edges_meet_round_every_corner(std::string& failure) {
  RoadState state{};
  ROAD_CONTRACT_EXPECT(draw_sloped_network(state), "the roads could not be drawn");
  const DerivedRoad& road = state.derived();
  ROAD_CONTRACT_EXPECT(road.edges.size() == 2 * state.graph().segments.size(), "a side of a road has no edge");
  const auto end_of = [&road](const ApproachKey& key, RoadSide side) {
    for (const RoadEdge& edge : road.edges) {
      if (edge.segment_id == key.segment_id && edge.side == side)
        return key.endpoint_role == EndpointRole::kStart ? edge.points.front() : edge.points.back();
    }
    return Vec3d{1e9, 1e9, 1e9};
  };
  const auto apart = [](const Vec3d& a, const Vec3d& b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); };
  for (const RoadCornerEdge& corner : road.corner_edges) {
    ROAD_CONTRACT_EXPECT(apart(corner.points.front(), end_of(corner.from, corner.from_side)) < 5e-3 &&
                             apart(corner.points.back(), end_of(corner.to, corner.to_side)) < 5e-3,
                         "a corner does not meet the edges beside it");
  }
  // Four roads at one node, three at another, two at the bend.
  ROAD_CONTRACT_EXPECT(road.corner_edges.size() == 9, "corners: " + std::to_string(road.corner_edges.size()));
  for (const RoadEdge& edge : road.edges) {
    const DerivedSegment& segment =
        *std::find_if(road.segments.begin(), road.segments.end(),
                      [&edge](const DerivedSegment& other) { return other.id == edge.segment_id; });
    ROAD_CONTRACT_EXPECT(edge.points.size() == edge.segment_distances_m.size() &&
                             edge.segment_length_m == segment.length_m,
                         "an edge is not measured along its road");
    const Vec3d& a = edge.points[0];
    const Vec3d& b = edge.points[1];
    const auto centre = EvaluatePath(segment.alignment, edge.segment_distances_m[0]);
    const double turn = (b.x - a.x) * (centre.value.y - a.y) - (b.y - a.y) * (centre.value.x - a.x);
    ROAD_CONTRACT_EXPECT(edge.side == RoadSide::kRight ? turn > 0.0 : turn < 0.0, "an edge is on the wrong side");
  }
  return true;
}

bool a_split_is_told_once(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto drawn = state.AddSegment({MakePath({MakeLine({0, 0}, {80, 0})}), layout, {}, 4.0, 0.0, 0.0});
  ROAD_CONTRACT_EXPECT(drawn.ok && state.last_splits().empty(), "a new road was told as a split");
  const auto rest = state.SplitSegmentAtDistance({drawn.value, 30.0});
  ROAD_CONTRACT_EXPECT(rest.ok && state.last_splits().size() == 1, "the split was not told");
  const SegmentSplit split = state.last_splits().front();
  ROAD_CONTRACT_EXPECT(split.segment_id == drawn.value && split.rest_id == rest.value &&
                           std::abs(split.at_m - 30.0) < 1e-9 && std::abs(split.length_m - 80.0) < 1e-6,
                       "the split was told wrongly");
  ROAD_CONTRACT_EXPECT(!state.DeleteSegment({12345}).ok && state.last_splits().size() == 1,
                       "a refused edit forgot the split");
  ROAD_CONTRACT_EXPECT(state.DeleteSegment({rest.value}).ok && state.last_splits().empty(), "the split was told twice");
  return true;
}

bool footprint_covers_the_road_and_its_rim_goes_all_round(std::string& failure) {
  const auto covers = [](const DerivedRoad& road, Vec2d point) {
    for (const RoadFootprint& footprint : road.footprints) {
      for (const auto& piece : footprint.pieces) {
        bool inside = true;
        for (std::size_t index = 0; index < piece.size(); ++index) {
          const Vec2d a = piece[index];
          const Vec2d b = piece[(index + 1) % piece.size()];
          inside = inside && (b.x - a.x) * (point.y - a.y) - (b.y - a.y) * (point.x - a.x) >= 0.0;
        }
        if (inside) return true;
      }
    }
    return false;
  };
  RoadState state{};
  ROAD_CONTRACT_EXPECT(draw_sloped_network(state), "the roads could not be drawn");
  const DerivedRoad& road = state.derived();
  std::vector<Vec3d> starts{};
  std::vector<Vec3d> ends{};
  for (const RoadFootprint& footprint : road.footprints) {
    for (const auto& rim : footprint.rims) {
      starts.push_back(rim.front());
      ends.push_back(rim.back());
      for (std::size_t index = 0; index + 1 < rim.size(); ++index) {
        const Vec2d along{rim[index + 1].x - rim[index].x, rim[index + 1].y - rim[index].y};
        const double length = std::hypot(along.x, along.y);
        if (length < 1e-3) continue;
        const Vec2d middle{0.5 * (rim[index].x + rim[index + 1].x), 0.5 * (rim[index].y + rim[index + 1].y)};
        const Vec2d out{0.02 * along.y / length, -0.02 * along.x / length};
        ROAD_CONTRACT_EXPECT(covers(road, {middle.x - out.x, middle.y - out.y}) &&
                                 !covers(road, {middle.x + out.x, middle.y + out.y}),
                             "a rim does not part the road from the outside at " + std::to_string(middle.x) + ", " +
                                 std::to_string(middle.y));
      }
    }
  }
  for (const Vec3d& end : ends) {
    ROAD_CONTRACT_EXPECT(std::any_of(starts.begin(), starts.end(), [&end](const Vec3d& start) {
                           return std::hypot(start.x - end.x, start.y - end.y, start.z - end.z) < 5e-3;
                         }),
                         "the rim stops at " + std::to_string(end.x) + ", " + std::to_string(end.y) + ", " +
                             std::to_string(end.z));
  }
  for (const auto* meshes : {&road.segment_meshes, &road.connection_meshes, &road.junction_meshes, &road.area_meshes}) {
    for (const Mesh& mesh : *meshes) {
      for (std::size_t index = 0; index < mesh.indices.size(); index += 3) {
        const Vec3d& a = mesh.vertices[mesh.indices[index]];
        const Vec3d& b = mesh.vertices[mesh.indices[index + 1]];
        const Vec3d& c = mesh.vertices[mesh.indices[index + 2]];
        if (std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) < 1e-3) continue;
        ROAD_CONTRACT_EXPECT(covers(road, {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0}),
                             "road surface is not covered");
      }
    }
  }
  return true;
}

// Every kind of edit on a street grid.
RoadLayoutTemplate of_class(RoadLayoutTemplate layout, RoadClass road_class) {
  layout.road_class = road_class;
  return layout;
}

RoadStructure bridge() {
  RoadStructure made{};
  made.kind = StructureKind::kElevated;
  made.contour = {{0.0, 0.0}, {0.0, 0.9}, {0.25, 0.9}, {0.45, 0.0}, {0.45, -0.3}, {0.0, -1.2}};
  made.style_id = builtin_surface_styles::kConcrete;
  made.headroom_below_m = 4.5;
  made.piers = {30.0, 2.0, 0.5, 15.0};
  return made;
}

RoadStructure tunnel() {
  RoadStructure made{};
  made.kind = StructureKind::kTunnel;
  made.contour = {{0.0, 0.0}, {0.0, 5.0}};
  made.style_id = builtin_surface_styles::kConcrete;
  return made;
}

RoadStructure cutting() {
  RoadStructure made{};
  made.kind = StructureKind::kCutting;
  made.style_id = builtin_surface_styles::kConcrete;
  return made;
}

double distance_to(const std::array<Vec3d, 3>& face, const Vec3d& at) {
  const auto minus = [](const Vec3d& a, const Vec3d& b) { return Vec3d{a.x - b.x, a.y - b.y, a.z - b.z}; };
  const auto dot = [](const Vec3d& a, const Vec3d& b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < 3; ++index) {
    const Vec3d along = minus(face[(index + 1) % 3], face[index]);
    const Vec3d off = minus(at, face[index]);
    const double t = std::clamp(dot(off, along) / std::max(dot(along, along), 1e-12), 0.0, 1.0);
    const Vec3d left = minus(off, {along.x * t, along.y * t, along.z * t});
    nearest = std::min(nearest, std::sqrt(dot(left, left)));
  }
  const Vec3d u = minus(face[1], face[0]);
  const Vec3d v = minus(face[2], face[0]);
  const Vec3d w = minus(at, face[0]);
  const Vec3d normal{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
  const double square = dot(normal, normal);
  if (square < 1e-12) return nearest;
  const Vec3d uw{u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
  const Vec3d wv{w.y * v.z - w.z * v.y, w.z * v.x - w.x * v.z, w.x * v.y - w.y * v.x};
  const double b = dot(wv, normal) / square;
  const double c = dot(uw, normal) / square;
  if (b >= 0.0 && c >= 0.0 && b + c <= 1.0) nearest = std::min(nearest, std::abs(dot(w, normal)) / std::sqrt(square));
  return nearest;
}

// A level network carried by one structure, as many ways as roads can meet.
bool a_structure_is_closed_along_the_road(std::string& failure) {
  constexpr double kLevelM = 6.0;
  constexpr double kSlackM = 0.02;
  for (const RoadStructure& kind : {bridge(), tunnel()}) {
    for (const std::string shape : {"alone", "bent", "straight on", "corner", "wide corner", "junction", "ramp", "ramp on the other side"}) {
      for (const bool reversed : {false, true}) {
        const std::string label = (kind.kind == StructureKind::kTunnel ? "tunnel " : "bridge ") + shape +
                                  (reversed ? " reversed: " : ": ");
        const auto expect = [&](bool held, const std::string& why) {
          if (!held) failure = label + why;
          return held;
        };
        const bool ramps = shape.starts_with("ramp");
        RoadState state{};
        const auto layout = road_fixture::AddLayout(
            state, ramps ? of_class(road_fixture::LocalStreetLayout(0, 8.0), RoadClass::kMotorway)
                         : road_fixture::BidirectionalLayout(0));
        const auto ramp = road_fixture::AddLayout(state, of_class(road_fixture::LocalStreetLayout(0, 4.0), RoadClass::kRamp));
        const auto wide = road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
        const auto structure = state.AddRoadStructure({kind});
        if (!expect(structure.ok, structure.error)) return false;
        std::vector<Vec2d> free_ends{};
        std::vector<Vec2d> facing{};
        const auto draw = [&](BezierSpan line, RoadLayoutTemplateId with, RoadNodeId from, RoadNodeId to) {
          if (reversed) {
            line = MakeBezier(line.p3, line.p2, line.p1, line.p0);
            std::swap(from, to);
          }
          const Path path = MakePath({line});
          if (from == 0 && to == 0) {
            AddSegmentRequest request{path, with};
            request.start_elevation_m = request.end_elevation_m = kLevelM;
            request.structure = structure.value;
            return state.AddSegment(request);
          }
          AddSegmentConnectedToRequest request{path, with, from != 0 ? from : to,
                                               from != 0 ? EndpointRole::kStart : EndpointRole::kEnd};
          request.free_endpoint_elevation_m = kLevelM;
          request.structure = structure.value;
          return state.AddSegmentConnectedTo(request);
        };
        const auto node_at = [&](Vec2d at) -> RoadNodeId {
          for (const RoadNode& node : state.graph().nodes)
            if (std::hypot(node.position.x - at.x, node.position.y - at.y) < 1e-6) return node.id;
          return 0;
        };
        const Vec2d west{-120.0, 0.0};
        const Vec2d middle{0.0, 0.0};
        const auto first = draw(shape == "bent" ? MakeBezier(west, {-70.0, 0.0}, {-30.0, 20.0}, {0.0, 70.0})
                                                : MakeLine(west, middle), layout, 0, 0);
        if (!expect(first.ok, first.error)) return false;
        if (shape == "straight on" || shape == "junction" || ramps) {
          const auto next = draw(MakeLine(middle, {120.0, 0.0}), layout, node_at(middle), 0);
          if (!expect(next.ok, next.error)) return false;
        }
        if (shape == "corner" || shape == "wide corner" || shape == "junction") {
          const auto next = draw(MakeLine(middle, {40.0, 80.0}), shape == "wide corner" ? wide : layout, node_at(middle), 0);
          if (!expect(next.ok, next.error)) return false;
        }
        if (ramps) {
          const auto next = draw(MakeLine(middle, {200.0, shape == "ramp" ? 45.0 : -45.0}), ramp, node_at(middle), 0);
          if (!expect(next.ok, next.error)) return false;
        }
        for (const DerivedSegment& segment : state.derived().segments) {
          for (const bool end : {false, true}) {
            const RoadSegment& source = *state.graph().segments.find(segment.id);
            if (state.graph().segments.count_referring(end ? source.node_b : source.node_a) != 1) continue;
            const Vec2d at = end ? segment.alignment.spans.back().p3 : segment.alignment.spans.front().p0;
            const Vec2d by = end ? segment.alignment.spans.back().p2 : segment.alignment.spans.front().p1;
            const double length = std::hypot(at.x - by.x, at.y - by.y);
            free_ends.push_back(at);
            facing.push_back({(at.x - by.x) / length, (at.y - by.y) / length});
          }
        }
        std::vector<std::array<Vec3d, 3>> faces{};
        std::map<std::array<long long, 6>, std::pair<int, std::array<Vec3d, 2>>> edges{};
        const auto place = [](const Vec3d& at) {
          return std::array{std::llround(at.x * 1e4), std::llround(at.y * 1e4), std::llround(at.z * 1e4)};
        };
        for (const Mesh& mesh : state.derived().structure_meshes) {
          for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
            const std::array face{mesh.vertices[mesh.indices[index]], mesh.vertices[mesh.indices[index + 1]],
                                  mesh.vertices[mesh.indices[index + 2]]};
            faces.push_back(face);
            for (std::size_t side = 0; side < 3; ++side) {
              auto a = place(face[side]);
              auto b = place(face[(side + 1) % 3]);
              if (a == b) continue;
              if (b < a) std::swap(a, b);
              auto& edge = edges[{a[0], a[1], a[2], b[0], b[1], b[2]}];
              ++edge.first;
              edge.second = {face[side], face[(side + 1) % 3]};
            }
          }
        }
        if (!expect(!faces.empty(), "nothing was made")) return false;
        for (const auto& [key, edge] : edges) {
          if (edge.first != 1) continue;
          const auto& [a, b] = edge.second;
          // The top of the deck is left open under the paving. A ramp leans
          // with the road it parts from.
          if (std::min(a.z, b.z) > kLevelM - 0.25 && std::max(a.z, b.z) < kLevelM + kSlackM) continue;
          // Two decks side by side meet inside. A missing face shows along its
          // other sides.
          if (std::hypot(a.x - b.x, a.y - b.y) < 1e-6) continue;
          bool at_mouth = false;
          for (std::size_t end = 0; end < free_ends.size(); ++end) {
            const auto beyond = [&](const Vec3d& at) {
              return (at.x - free_ends[end].x) * facing[end].x + (at.y - free_ends[end].y) * facing[end].y > -1e-3;
            };
            at_mouth = at_mouth || (beyond(a) && beyond(b));
          }
          if (kind.kind == StructureKind::kTunnel && at_mouth) continue;
          const Vec3d half{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5};
          int touching = 0;
          for (const auto& face : faces) touching += distance_to(face, half) < kSlackM ? 1 : 0;
          if (!expect(touching > 1, "open at " + std::to_string(half.x) + ", " + std::to_string(half.y) + ", " +
                                        std::to_string(half.z)))
            return false;
        }
        const RoadState carried = state;
        std::vector<RoadSegmentId> all{};
        for (const RoadSegment& segment : state.graph().segments) all.push_back(segment.id);
        if (!expect(state.SetSegmentStructure({all, 0}).ok && state.derived().structure_meshes.empty(),
                    "the structure stays without its road"))
          return false;
        if (!expect(state.derived().segment_meshes == carried.derived().segment_meshes &&
                        state.derived().junction_meshes == carried.derived().junction_meshes &&
                        state.derived().connection_meshes == carried.derived().connection_meshes,
                    "a structure changes the road it carries"))
          return false;
        if (!expect(!state.derived().footprints.empty() && !state.derived().edges.empty() &&
                        carried.derived().edges.empty() && carried.derived().corner_edges.empty(),
                    "the ground and the plots are told the wrong thing"))
          return false;
        for (const RoadFootprint& footprint : carried.derived().footprints) {
          if (!expect(footprint.pieces.empty() && footprint.rims.empty() &&
                          kind.kind == StructureKind::kElevated,
                      "a carried road shapes the ground"))
            return false;
          for (const auto& [a, b, c] : footprint.ceilings) {
            if (!expect((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > -1e-9 && a.z < kLevelM - 1.2,
                        "a ceiling faces the wrong way"))
              return false;
          }
        }
      }
    }
  }
  return true;
}

// docs/road/operation_semantics.md, the states of a pier.
bool a_column_stands_clear_of_the_road_below(std::string& failure) {
  const auto widened = [](RoadLayoutTemplate layout, StripFunction function, double width_m) {
    double all_m = 0.0;
    for (auto& strip : layout.strips) {
      if (strip.function == function) strip.width_m = width_m;
      all_m += strip.width_m;
    }
    for (auto& lane : layout.lane_bands) {
      if (function != StripFunction::kCarriageway) continue;
      lane.lateral_start_m *= width_m / 3.0;
      lane.lateral_end_m *= width_m / 3.0;
    }
    layout.alignment_offset_from_left_m = all_m * 0.5;
    return layout;
  };
  const RoadLayoutTemplate street = road_fixture::BidirectionalLayout(0);
  enum class Way { kNowhere, kAcross, kAlong };
  struct Case {
    const char* name;
    Way way;
    RoadLayoutTemplate layout;
    std::optional<RoadStructure> structure;
    double height_m;
    std::size_t columns;
    // Of the second pier, from its usual place and from the middle of the road.
    double least_shift_m;
    double most_shift_m;
    double tightest_m;
  };
  const std::array cases{
      Case{"nothing", Way::kNowhere, street, {}, 0.0, 1, 0.0, 0.0, 9.0},
      Case{"a street across", Way::kAcross, street, {}, 0.0, 1, 4.5, 6.0, 9.0},
      Case{"a bridge across", Way::kAcross, street, bridge(), 1.0, 1, 6.5, 8.0, 9.0},
      Case{"a cutting across", Way::kAcross, street, cutting(), 0.0, 1, 6.5, 8.0, 9.0},
      Case{"a tunnel across", Way::kAcross, street, tunnel(), -9.0, 1, 0.0, 0.0, 9.0},
      Case{"a street above", Way::kAcross, street, bridge(), 16.0, 1, 0.0, 0.0, 9.0},
      Case{"a low bridge", Way::kAcross, street, {}, 4.0, 1, 4.5, 6.0, 2.8},
      Case{"a wide median along", Way::kAlong,
           widened(road_fixture::MedianLayout(0), StripFunction::kMedian, 4.0), {}, 0.0, 1, 0.0, 0.0, 9.0},
      Case{"a street along", Way::kAlong, street, {}, 0.0, 2, 0.0, 0.0, 9.0},
      Case{"a wide road along", Way::kAlong, widened(street, StripFunction::kCarriageway, 25.0), {}, 0.0, 0, 0.0, 0.0,
           9.0},
  };
  for (const Case& each : cases) {
    const std::string name = std::string(each.name) + ": ";
    RoadState state{};
    const auto expect_whole = [&](const char* edit) {
      const auto whole = generation::generate_road(state.graph());
      if (whole.ok && state.derived() == whole.value) return true;
      failure = name + edit + " differs from the whole";
      return false;
    };
    const auto deck = road_fixture::AddLayout(state, street);
    AddSegmentRequest above{MakePath({MakeLine({0.0, 0.0}, {120.0, 0.0})}), deck};
    above.start_elevation_m = above.end_elevation_m = 8.0;
    above.structure = state.AddRoadStructure({bridge()}).value;
    const auto over = state.AddSegment(above);
    ROAD_CONTRACT_EXPECT(over.ok, name + over.error);
    const DerivedRoad alone = state.derived();
    ROAD_CONTRACT_EXPECT(alone.piers.size() == 4 && std::ranges::all_of(alone.piers, [](const DerivedPier& pier) {
                           return pier.columns_m == std::vector<double>{0.0} && std::abs(pier.position.z - 6.8) < 1e-6;
                         }),
                         name + "the piers of a road over nothing");
    if (each.way == Way::kNowhere) continue;

    const Path line = each.way == Way::kAcross ? MakePath({MakeLine({45.0, -40.0}, {45.0, 40.0})})
                                               : MakePath({MakeLine({-20.0, 0.0}, {140.0, 0.0})});
    AddSegmentRequest lower{line, road_fixture::AddLayout(state, each.layout)};
    lower.start_elevation_m = lower.end_elevation_m = each.height_m;
    if (each.structure.has_value()) lower.structure = state.AddRoadStructure({*each.structure}).value;
    const auto under = state.AddSegment(lower);
    ROAD_CONTRACT_EXPECT(under.ok, name + under.error);
    if (!expect_whole("adding it")) return false;
    const auto* piers = state.derived().piers.of({PartOwner::Kind::kSegment, over.value});
    ROAD_CONTRACT_EXPECT(piers != nullptr && piers->count == 4, name + "the piers were lost");
    const DerivedPier& pier = *std::next(piers->begin());
    const double shift_m = std::abs(pier.distance_m - 45.0);
    ROAD_CONTRACT_EXPECT(pier.columns_m.size() == each.columns && shift_m >= each.least_shift_m - 1e-6 &&
                             shift_m <= each.most_shift_m + 1e-6,
                         name + std::to_string(pier.columns_m.size()) + " columns, moved " + std::to_string(shift_m));
    for (const double column_m : pier.columns_m)
      ROAD_CONTRACT_EXPECT(each.columns == 1 ? column_m == 0.0 : std::abs(column_m) >= 6.0,
                           name + "a column stands at " + std::to_string(column_m));
    const auto* tight = state.derived().headrooms.of({PartOwner::Kind::kSegment, over.value});
    ROAD_CONTRACT_EXPECT((tight != nullptr) == (each.tightest_m < 4.5), name + "the room below was misjudged");
    if (tight != nullptr)
      ROAD_CONTRACT_EXPECT(tight->begin()->below.id == under.value && tight->begin()->wanted_m == 4.5 &&
                               std::abs(tight->begin()->clear_m - each.tightest_m) < 0.15,
                           name + "the room below is " + std::to_string(tight->begin()->clear_m));

    ROAD_CONTRACT_EXPECT(state.DeleteSegment({under.value}).ok && state.derived().piers == alone.piers &&
                             state.derived().headrooms.empty(),
                         name + "the piers remember a road that is gone");
    if (!expect_whole("deleting it")) return false;
  }
  return true;
}

// docs/road/operation_semantics.md, the table of structures.
bool a_road_keeps_its_age_and_dirt(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0, 6.0));
  const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {120.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  const auto of = [&](RoadSegmentId id) { return state.graph().segments.find(id)->condition; };
  ROAD_CONTRACT_EXPECT(of(road.value) == SurfaceCondition{}, "a new road has an age");
  const auto shape = state.derived();
  const SurfaceCondition old{40.0, 0.9};
  ROAD_CONTRACT_EXPECT(state.SetSegmentCondition({{road.value}, old}).ok && of(road.value) == old, "the age was not taken");
  ROAD_CONTRACT_EXPECT(state.derived().segment_meshes == shape.segment_meshes, "an age bends the road");
  const auto rest = state.SplitSegmentAtDistance({road.value, 60.0});
  ROAD_CONTRACT_EXPECT(rest.ok && of(road.value) == old && of(rest.value) == old, "half a road forgets its age");
  const RoadNodeId middle = state.graph().segments.find(rest.value)->node_a;
  ROAD_CONTRACT_EXPECT(state.MoveNode({middle, {60.0, 4.0}}).ok && of(rest.value) == old, "a moved road forgets its age");
  const auto side = state.AddSegmentConnectedTo({MakePath({MakeLine({60.0, 4.0}, {60.0, 60.0})}), layout, middle});
  ROAD_CONTRACT_EXPECT(side.ok && of(side.value) == SurfaceCondition{}, "a road takes over the age of what it joins");
  const auto across = state.AddSegment({MakePath({MakeLine({90.0, -40.0}, {90.0, 40.0})}), layout});
  ROAD_CONTRACT_EXPECT(across.ok, across.error);
  int aged = 0;
  for (const auto& segment : state.graph().segments) aged += segment.condition == old;
  ROAD_CONTRACT_EXPECT(aged == 3, "a road that is crossed forgets its age");
  const SurfaceCondition dirty{std::nullopt, 1.0};
  ROAD_CONTRACT_EXPECT(state.SetSegmentCondition({{road.value}, dirty}).ok && of(road.value) == dirty, "one of the two cannot be left open");
  const std::string saved = state.Save().value;
  const auto loaded = RoadState::Load(saved);
  ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.graph().segments == state.graph().segments, "a saved age does not open");
  std::string kept{};
  std::istringstream lines(saved);
  for (std::string line; std::getline(lines, line);)
    if (line.find(".laid_years=") == std::string::npos && line.find(".dirt=") == std::string::npos) kept += line + "\n";
  const auto before = RoadState::Load(kept);
  ROAD_CONTRACT_EXPECT(before.ok && before.value.graph().segments.find(road.value)->condition == SurfaceCondition{},
                       "a road saved before ages does not open: " + before.error);
  for (const auto& wrong : {SurfaceCondition{-1.0, 0.5}, SurfaceCondition{101.0, 0.5}, SurfaceCondition{10.0, -0.1}, SurfaceCondition{10.0, 1.1}})
    ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.SetSegmentCondition({{road.value}, wrong}); },
                                                 "an age out of range", failure), failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.SetSegmentCondition({{road.value, 999999}, old}); },
                                               "a missing road", failure), failure);
  ROAD_CONTRACT_EXPECT(state.SetSegmentCondition({{road.value}, {}}).ok && of(road.value) == SurfaceCondition{}, "an age cannot be given up");
  return true;
}

bool a_structure_goes_where_its_road_goes(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  state.UseGround([](Vec2d at) { return std::optional<double>(-8.0 * std::exp(-at.x * at.x / 900.0)); });
  const auto elevated = state.AddRoadStructure({bridge()});
  const auto below = state.AddRoadStructure({tunnel()});
  const auto cut = state.AddRoadStructure({cutting()});
  ROAD_CONTRACT_EXPECT(elevated.ok && below.ok && cut.ok, "a structure was not registered");
  AddSegmentRequest request{MakePath({MakeLine({-150.0, 0.0}, {150.0, 0.0})}), layout};
  request.start_follows_ground = request.end_follows_ground = true;
  const auto road = state.AddSegment(request);
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  const auto structure_of = [&](RoadSegmentId id) { return state.graph().segments.find(id)->structure; };
  const auto lowest = [&] {
    double z = 0.0;
    for (const Mesh& mesh : state.derived().segment_meshes)
      for (const Vec3d& at : mesh.vertices) z = std::min(z, at.z);
    return z;
  };
  ROAD_CONTRACT_EXPECT(structure_of(road.value) == 0 && !state.graph().segments.front().grade_breaks.empty() && lowest() < -4.0,
                       "a road on the ground does not follow it");
  const auto nodes = state.graph().nodes;
  ROAD_CONTRACT_EXPECT(state.SetSegmentStructure({{road.value}, elevated.value}).ok, "the road was not lifted");
  ROAD_CONTRACT_EXPECT(structure_of(road.value) == elevated.value && lowest() > -0.5 && state.graph().nodes == nodes &&
                           state.graph().segments.front().grade_breaks.empty(),
                       "a bridge dips into the valley");
  const RoadState whole = state;
  const auto rest = state.SplitSegmentAtDistance({road.value, 150.0});
  ROAD_CONTRACT_EXPECT(rest.ok && structure_of(road.value) == elevated.value && structure_of(rest.value) == elevated.value,
                       "half a bridge is not a bridge");
  const RoadNodeId middle = state.graph().segments.find(rest.value)->node_a;
  ROAD_CONTRACT_EXPECT(state.MoveNode({middle, {0.0, 5.0}}).ok && lowest() > -0.5,
                       "the middle of a bridge falls to the ground when it moves");
  AddSegmentConnectedToRequest branch{MakePath({MakeLine({0.0, 5.0}, {0.0, 80.0})}), layout, middle};
  branch.free_endpoint_elevation_m = 0.0;
  const auto joined = state.AddSegmentConnectedTo(branch);
  ROAD_CONTRACT_EXPECT(joined.ok && structure_of(joined.value) == 0, "a road takes over what it joins");
  ROAD_CONTRACT_EXPECT(FindResolvedConnection(state.derived(), middle)->structure == 0,
                       "a junction with the ground hangs in the air");
  ROAD_CONTRACT_EXPECT(state.SetSegmentStructure({{joined.value}, elevated.value}).ok &&
                           FindResolvedConnection(state.derived(), middle)->structure == elevated.value,
                       "a junction of bridges lies on the ground");
  ROAD_CONTRACT_EXPECT(state.SetSegmentStructure({{joined.value}, below.value}).ok &&
                           FindResolvedConnection(state.derived(), middle)->structure == 0,
                       "a bridge and a tunnel share a structure");
  ROAD_CONTRACT_EXPECT(state.SetSegmentStructure({{joined.value}, cut.value}).ok, "a cutting was refused");
  const auto* walled = state.derived().footprints.of({PartOwner::Kind::kSegment, joined.value});
  ROAD_CONTRACT_EXPECT(walled != nullptr && walled->begin()->walled && !walled->begin()->pieces.empty(),
                       "a cutting has slopes");
  const auto loaded = RoadState::Load(state.Save().value);
  ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.graph().structures == state.graph().structures &&
                           loaded.value.derived() == state.derived(),
                       "a saved structure does not open");
  std::string old = whole.Save().value;
  std::string kept{};
  std::istringstream lines(old);
  for (std::string line; std::getline(lines, line);)
    if (!line.starts_with("structure.") && line.find(".structure=") == std::string::npos) kept += line + "\n";
  const auto opened = RoadState::Load(kept);
  ROAD_CONTRACT_EXPECT(opened.ok && opened.value.graph().segments.front().structure == 0,
                       "a road saved before structures does not open: " + opened.error);
  ROAD_CONTRACT_EXPECT(state.DeleteSegment({joined.value}).ok &&
                           FindResolvedConnection(state.derived(), middle)->structure == elevated.value,
                       "a bridge stays cut where a road left it");
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.SetSegmentStructure({{road.value, 999999}, 0}); },
                                               "a missing road", failure), failure);
  ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.SetSegmentStructure({{road.value}, 999999}); },
                                               "a missing structure", failure), failure);
  for (const auto& spoil : std::vector<std::function<void(RoadStructure&)>>{
           [](RoadStructure& item) { item.contour.pop_back(); },
           [](RoadStructure& item) { item.contour.clear(); },
           [](RoadStructure& item) { item.contour[1].lateral_m = -0.1; },
           [](RoadStructure& item) { item.contour.back().height_m = 1.0; },
           [](RoadStructure& item) { item.style_id = {}; },
           [](RoadStructure& item) { item.piers.column_width_m = 0.0; },
           [](RoadStructure& item) { item.headroom_below_m = -1.0; }}) {
    RoadStructure broken = bridge();
    spoil(broken);
    ROAD_CONTRACT_EXPECT(expect_failed_unchanged(state, [&] { return state.AddRoadStructure({broken}); },
                                                 "a broken structure", failure), failure);
  }
  return true;
}

// Where a road enters a tunnel or runs onto a bridge the ground has a rim
// across it, and the road covers nothing past that rim.
bool the_ground_has_an_edge_where_a_road_leaves_it(std::string& failure) {
  for (const RoadStructure& kind : {bridge(), tunnel()}) {
    for (const bool reversed : {false, true}) {
      for (const bool crossed : {false, true}) {
        RoadState state{};
        const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
        const auto structure = state.AddRoadStructure({kind});
        AddSegmentRequest ground{MakePath({reversed ? MakeLine({0.0, 0.0}, {-80.0, 0.0}) : MakeLine({-80.0, 0.0}, {0.0, 0.0})}), layout};
        const auto road = state.AddSegment(ground);
        const auto* drawn = state.graph().segments.find(road.value);
        AddSegmentConnectedToRequest rest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), layout,
                                          reversed ? drawn->node_a : drawn->node_b};
        rest.structure = structure.value;
        const RoadNodeId node = rest.start_node;
        const auto carried = state.AddSegmentConnectedTo(rest);
        ROAD_CONTRACT_EXPECT(road.ok && carried.ok, road.error + carried.error);
        if (crossed)
          ROAD_CONTRACT_EXPECT(state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {0.0, 80.0})}), layout, node}).ok,
                               "a side road was refused");
        const double up_m = kind.kind == StructureKind::kTunnel ? kind.contour.back().height_m : 0.0;
        const double gate_x = FindResolvedConnection(state.derived(), node)->approaches.empty() ? 0.0 : [&] {
          for (const ResolvedApproach& approach : FindResolvedConnection(state.derived(), node)->approaches)
            if (approach.key.segment_id == carried.value) return approach.gate.position.x;
          return 0.0;
        }();
        double across_m = 0.0;
        for (const RoadFootprint& footprint : state.derived().footprints) {
          for (const auto& rim : footprint.rims) {
            for (std::size_t index = 1; index < rim.size(); ++index) {
              const Vec3d& a = rim[index - 1];
              const Vec3d& b = rim[index];
              if (std::abs(a.x - gate_x) > 1e-3 || std::abs(b.x - gate_x) > 1e-3 || std::abs(a.y - b.y) < 1e-6) continue;
              ROAD_CONTRACT_EXPECT(b.y > a.y, "the rim across the road faces back along it");
              if (std::abs(a.z - up_m) > 0.3 || std::abs(b.z - up_m) > 0.3) continue;
              across_m += b.y - a.y;
            }
          }
          for (const auto& piece : footprint.pieces)
            for (const Vec2d& at : piece)
              ROAD_CONTRACT_EXPECT(at.x < gate_x + 1e-3, "the road covers the ground past its end");
        }
        ROAD_CONTRACT_EXPECT(std::abs(across_m - 10.0) < 1e-3,
                             "the rim across the road is " + std::to_string(across_m) + " m long");
      }
    }
  }
  return true;
}

bool partial_generation_matches_the_whole(std::string& failure) {
  constexpr int kColumns = 5;
  constexpr int kRows = 4;
  for (const auto& [local, hilly] : {std::pair{true, false}, std::pair{false, false}, std::pair{false, true}}) {
    RoadState state{};
    if (hilly) state.UseGround(bumpy_hill);
    const bool follows = hilly;
    const auto layout = road_fixture::AddLayout(
        state, local ? road_fixture::LocalStreetLayout(0) : road_fixture::GutteredLayout(0));
    const double width_m = local ? 30.0 : 60.0;
    const double depth_m = local ? 13.0 : 40.0;
    std::size_t kept = 0;
    std::size_t made = 0;
    SharedList<DerivedSegment> before{};
    const auto matches = [&](std::string_view edit) {
      const auto whole = generation::generate_road(state.graph());
      if (!whole.ok || !(state.derived() == whole.value)) {
        failure = std::string(edit) + ": partial generation differs from the whole";
        return false;
      }
      for (const DerivedSegment& segment : state.derived().segments) {
        const bool shared = std::any_of(before.begin(), before.end(), [&](const DerivedSegment& old) {
          return &old == &segment;
        });
        ++(shared ? kept : made);
      }
      before = state.derived().segments;
      return true;
    };
    std::map<std::pair<int, int>, RoadNodeId> nodes{};
    const auto connect = [&](std::pair<int, int> a, std::pair<int, int> b) {
      AddSegmentBetweenRequest request{};
      const auto target = [&](std::pair<int, int> at) {
        const auto found = nodes.find(at);
        return RoadConnectionTarget{found == nodes.end() ? 0 : found->second, 0, 0.0};
      };
      const Path line = MakePath({MakeLine({a.first * width_m, a.second * depth_m},
                                           {b.first * width_m, b.second * depth_m})});
      const RoadConnectionTarget start = target(a);
      const RoadConnectionTarget end = target(b);
      AddSegmentConnectedToRequest joined{line, layout, start.node_id};
      joined.free_endpoint_follows_ground = follows;
      if (start.node_id == 0) {
        joined.start_node = end.node_id;
        joined.connected_endpoint = EndpointRole::kEnd;
      }
      AddSegmentRequest alone{line, layout};
      alone.start_follows_ground = alone.end_follows_ground = follows;
      const auto added = start.node_id != 0 && end.node_id != 0
                             ? state.AddSegmentBetween({line, layout, start, end})
                             : (joined.start_node != 0 ? state.AddSegmentConnectedTo(joined)
                                                       : state.AddSegment(alone));
      if (!added.ok) return added;
      for (const RoadSegment& segment : state.graph().segments) {
        if (segment.id != added.value) continue;
        nodes[a] = segment.node_a;
        nodes[b] = segment.node_b;
      }
      return added;
    };
    for (int row = 0; row < kRows; ++row) {
      for (int column = 0; column < kColumns; ++column) {
        for (const auto& [right, up] : {std::pair{1, 0}, std::pair{0, 1}}) {
          if (column + right >= kColumns || row + up >= kRows) continue;
          const auto added = connect({column, row}, {column + right, row + up});
          ROAD_CONTRACT_EXPECT(added.ok, "grid: " + added.error);
          ROAD_CONTRACT_EXPECT(matches("add"), failure);
        }
      }
    }
    kept = made = 0;
    for (const auto& [at, by] : {std::pair{std::pair{2, 1}, Vec2d{1.5, 0.7}},
                                 std::pair{std::pair{0, 0}, Vec2d{-2.0, 1.0}},
                                 std::pair{std::pair{3, 2}, Vec2d{0.4, -1.1}}}) {
      const auto moved = state.MoveNode(
          {nodes[at], {at.first * width_m + by.x, at.second * depth_m + by.y}});
      ROAD_CONTRACT_EXPECT(moved.ok, "move: " + moved.error);
      ROAD_CONTRACT_EXPECT(matches("move"), failure);
    }
    ROAD_CONTRACT_EXPECT(kept > made, "moving a node made most of the network again");
    for (const auto& [at, elevation_m] : {std::pair{std::pair{2, 1}, 1.2}, std::pair{std::pair{1, 2}, -0.8}}) {
      const auto raised = state.MoveNode(
          {nodes[at], {at.first * width_m, at.second * depth_m}, elevation_m});
      ROAD_CONTRACT_EXPECT(raised.ok, "raise: " + raised.error);
      ROAD_CONTRACT_EXPECT(matches("raise"), failure);
    }

    const auto lifted = state.AddRoadStructure({bridge()});
    const auto sunk = state.AddRoadStructure({tunnel()});
    ROAD_CONTRACT_EXPECT(lifted.ok && sunk.ok, "structures: " + lifted.error + sunk.error);
    for (const auto& [at, structure] : {std::pair{3, lifted.value}, std::pair{4, lifted.value}, std::pair{12, sunk.value},
                                        std::pair{3, RoadStructureId{0}}, std::pair{4, sunk.value}}) {
      const auto carried = state.SetSegmentStructure({{state.graph().segments[static_cast<std::size_t>(at)].id}, structure});
      ROAD_CONTRACT_EXPECT(carried.ok, "structure: " + carried.error);
      ROAD_CONTRACT_EXPECT(matches("structure"), failure);
    }

    const auto split = state.SplitSegmentAtDistance({state.graph().segments.front().id, width_m * 0.5});
    ROAD_CONTRACT_EXPECT(split.ok, "split: " + split.error);
    ROAD_CONTRACT_EXPECT(matches("split"), failure);
    const auto deleted = state.DeleteSegment({state.graph().segments[6].id});
    ROAD_CONTRACT_EXPECT(deleted.ok, "delete: " + deleted.error);
    ROAD_CONTRACT_EXPECT(matches("delete"), failure);
    const auto refused = state.MoveNode({nodes[{2, 1}], {2.0 * width_m, 0.01}});
    ROAD_CONTRACT_EXPECT(!refused.ok, "a node moved onto its neighbour was accepted");
    ROAD_CONTRACT_EXPECT(matches("refused move"), failure);

    RoadLayoutTemplate wider = state.graph().layout_templates.front();
    for (RoadLayoutStrip& strip : wider.strips) strip.width_m *= 1.02;
    for (LaneBand& lane : wider.lane_bands) {
      lane.lateral_start_m *= 1.02;
      lane.lateral_end_m *= 1.02;
    }
    wider.alignment_offset_from_left_m *= 1.02;
    const auto edited = state.EditRoadLayoutTemplate({wider});
    ROAD_CONTRACT_EXPECT(edited.ok, "layout: " + edited.error);
    ROAD_CONTRACT_EXPECT(matches("layout"), failure);
    const auto loaded = RoadState::Load(state.Save().value);
    ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.derived() == state.derived(),
                         "the loaded road differs from the edited one");
  }
  return true;
}

// An added lane keeps the lanes beside it in place for the rest of its
// corridor, so the far end depends on an edit it does not touch.
bool partial_generation_carries_an_added_lane(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto first = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {240.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);
  const auto matches = [&](std::string_view edit) {
    const auto whole = generation::generate_road(state.graph());
    if (whole.ok && state.derived() == whole.value) return true;
    failure = std::string(edit) + ": partial generation differs from the whole";
    return false;
  };
  AddLaneRequest lane{};
  lane.corridor_id = state.graph().corridors.front().id;
  lane.transition_start = SegmentPosition{first.value, 0.1};
  lane.transition_complete = SegmentPosition{first.value, 0.3};
  lane.lane_width_m = 3.0;
  const auto added = state.AddLane(lane);
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  ROAD_CONTRACT_EXPECT(matches("add lane"), failure);
  for (const double distance_m : {180.0, 120.0}) {
    const auto split = state.SplitSegmentAtDistance({first.value, distance_m});
    ROAD_CONTRACT_EXPECT(split.ok, split.error);
    ROAD_CONTRACT_EXPECT(matches("split"), failure);
  }
  const auto nodes = state.graph().nodes;
  for (const RoadNode& node : nodes) {
    const auto moved = state.MoveNode({node.id, {node.position.x + 1.0, node.position.y + 0.5}});
    ROAD_CONTRACT_EXPECT(moved.ok, moved.error);
    ROAD_CONTRACT_EXPECT(matches("move"), failure);
  }
  const auto deleted = state.DeleteSegment({state.graph().corridors.front().segments.back().segment_id});
  ROAD_CONTRACT_EXPECT(deleted.ok, deleted.error);
  ROAD_CONTRACT_EXPECT(matches("delete"), failure);
  return true;
}

struct TableRow {
  std::uint64_t id = 0;
  std::uint64_t owner = 0;
  int value = 0;
  bool operator==(const TableRow&) const = default;
};
struct TableRefs {
  template <typename Visit>
  void operator()(const TableRow& row, Visit visit) const { visit(row.owner); }
};

// Against a plain map, through sizes that split and empty the chunks.
bool row_tables_answer_as_a_map_does(std::string& failure) {
  using Table = LinkedRows<TableRow, ById, TableRefs>;
  std::mt19937_64 random{20260612};
  Table table{};
  std::map<std::uint64_t, TableRow> plain{};
  for (int round = 0; round < 60; ++round) {
    const Table before = table;
    const auto plain_before = plain;
    const bool growing = round < 30;
    for (int step = 0; step < 40; ++step) {
      const std::uint64_t id = 1 + random() % 900;
      const TableRow row{id, random() % 12, static_cast<int>(random() % 5)};
      const auto action = random() % 8;
      if (action < (growing ? 5U : 1U)) {
        ROAD_CONTRACT_EXPECT(table.insert(row) == plain.emplace(id, row).second, "insert answered wrongly");
      } else if (action < 6) {
        const std::uint64_t gone = plain.empty() ? id : std::next(plain.begin(), id % plain.size())->first;
        ROAD_CONTRACT_EXPECT(table.erase(gone) == (plain.erase(gone) == 1), "erase answered wrongly");
      } else {
        const bool held = plain.contains(id);
        if (held) plain[id] = row;
        ROAD_CONTRACT_EXPECT(table.replace(row) == held, "replace answered wrongly");
      }
    }
    ROAD_CONTRACT_EXPECT(std::equal(table.begin(), table.end(), plain.begin(), plain.end(),
                                    [](const TableRow& row, const auto& item) { return row == item.second; }),
                         "the rows differ or are out of order");
    std::size_t index = 0;
    for (const auto& [id, row] : plain) {
      ROAD_CONTRACT_EXPECT(table[index++] == row && *table.find(id) == row, "a row was not found where it is");
    }
    for (std::uint64_t owner = 1; owner < 12; ++owner) {
      std::vector<TableRow> expected{};
      for (const auto& [id, row] : plain) {
        if (row.owner == owner) expected.push_back(row);
      }
      const auto found = table.referring(owner);
      ROAD_CONTRACT_EXPECT(found.size() == table.count_referring(owner) &&
                               std::equal(found.begin(), found.end(), expected.begin(), expected.end(),
                                          [](const TableRow* a, const TableRow& b) { return *a == b; }),
                           "the rows naming an owner differ");
    }
    std::map<std::uint64_t, TableRow> replayed = plain_before;
    std::size_t visited = 0;
    bool real = true;
    table.for_each_change(before, [&](const TableRow* old, const TableRow* now) {
      ++visited;
      const auto held = plain_before.find((old != nullptr ? old : now)->id);
      real = real && (old == nullptr ? held == plain_before.end()
                                     : held != plain_before.end() && held->second == *old);
      if (now == nullptr) {
        replayed.erase(old->id);
      } else {
        replayed[now->id] = *now;
      }
    });
    ROAD_CONTRACT_EXPECT(real && replayed == plain && visited <= 40, "the changes do not lead from one to the other");
    ROAD_CONTRACT_EXPECT(std::equal(before.begin(), before.end(), plain_before.begin(), plain_before.end(),
                                    [](const TableRow& row, const auto& item) { return row == item.second; }),
                         "a copy changed with the table it was copied from");
  }
  return true;
}

// Every segment after a carried anchor has to let go of it with the anchor.
bool partial_generation_lets_go_of_an_anchor(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto first = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {240.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);
  AddLaneRequest lane{};
  lane.corridor_id = state.graph().corridors.front().id;
  lane.transition_start = SegmentPosition{first.value, 0.1};
  lane.transition_complete = SegmentPosition{first.value, 0.3};
  lane.lane_width_m = 3.0;
  const auto added = state.AddLane(lane);
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const auto split = state.SplitSegmentAtDistance({first.value, 180.0});
  ROAD_CONTRACT_EXPECT(split.ok, split.error);
  const auto anchored_by = [&state](TransitionAnchor anchor) {
    SavedRoadGraph graph = state.graph();
    change_row(graph.transitions, graph.transitions.front().id, [anchor](RoadLayoutTransition& item) {
      item.anchor = anchor;
      item.anchor_boundary_id = 0;
    });
    return graph;
  };
  const SavedRoadGraph centred = anchored_by(TransitionAnchor::kCenter);
  int moved = 0;
  for (const TransitionAnchor edge : {TransitionAnchor::kLeftEdge, TransitionAnchor::kRightEdge}) {
    const SavedRoadGraph anchored = anchored_by(edge);
    using Way = std::pair<const SavedRoadGraph*, const SavedRoadGraph*>;
    for (const auto& [from, to] : {Way{&anchored, &centred}, Way{&centred, &anchored}}) {
      const auto before = generation::generate_road(*from, nullptr);
      ROAD_CONTRACT_EXPECT(before.ok, before.error);
      const generation::PreviousRoad previous{*from, *before.value.parts, before.value.derived};
      const auto partial = generation::generate_road(*to, &previous);
      const auto whole = generation::generate_road(*to);
      ROAD_CONTRACT_EXPECT(partial.ok && whole.ok, partial.error + whole.error);
      ROAD_CONTRACT_EXPECT(partial.value.derived == whole.value, "partial generation differs from the whole");
      const RoadSegmentId last = to->corridors.front().segments.back().segment_id;
      moved += FindDerivedSegment(whole.value, last)->sections !=
                       FindDerivedSegment(before.value.derived, last)->sections
                   ? 1
                   : 0;
    }
  }
  ROAD_CONTRACT_EXPECT(moved > 0, "no anchor reaches the last segment here");
  return true;
}

// The heights across one side, from its outer end to the foot of its step.
std::vector<double> side_heights(const DerivedSegment& segment, double distance_m, RoadSide side) {
  const SectionEvaluation* section = FindSectionAt(segment, distance_m);
  if (section == nullptr) return {};
  std::vector<double> heights{};
  for (const SectionBoundarySample& sample : section->boundaries) heights.push_back(sample.height_m);
  if (side == RoadSide::kLeft) std::reverse(heights.begin(), heights.end());
  heights.erase(heights.begin() + static_cast<std::ptrdiff_t>(heights.size() / 2), heights.end());
  heights.erase(std::min_element(heights.begin(), heights.end()) + 1, heights.end());
  return heights;
}

// Crosses every kind of edge with where the opening lies and how low it asks to
// go, and expects each row of the table in operation_semantics.md to turn up.
bool a_side_override_lowers_the_edge_it_names(std::string& failure) {
  constexpr double kLengthM = 60.0;
  constexpr double kRampM = 0.6;
  std::map<std::string, int> seen{};
  struct Edge {
    RoadLayoutTemplate layout{};
    double step_m = 0.0;
    std::size_t beyond = 0;  // Samples behind the edge, which stay.
  };
  RoadLayoutTemplate flat = road_fixture::BidirectionalLayout(0);
  for (BoundaryProfile& boundary : flat.boundaries) {
    boundary.contour = {{0.0, 0.0}};
    boundary.segment_styles.clear();
  }
  const auto step_of = [](const RoadLayoutTemplate& layout, std::size_t boundary) {
    const auto& contour = layout.boundaries[boundary].contour;
    const auto low = std::ranges::min_element(contour, {}, &ProfilePoint::height_m);
    return contour.front().height_m - low->height_m;
  };
  const RoadLayoutTemplate walkway = road_fixture::GutteredLayout(0);
  const RoadLayoutTemplate street = road_fixture::LocalStreetLayout(0);
  for (const Edge& edge : {Edge{walkway, step_of(walkway, 1), 1}, Edge{street, step_of(street, 0), 0}, Edge{flat}}) {
    for (const RoadSide side : {RoadSide::kRight, RoadSide::kLeft}) {
      for (const double middle_m : {0.3, 2.0, 20.0, 45.0, 59.0}) {
        for (const double length_m : {0.4, 4.0}) {
          for (const double asked_m : {0.05, 1.0}) {
            RoadState state{};
            const auto layout = road_fixture::AddLayout(state, edge.layout);
            const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {kLengthM, 0.0})}), layout});
            ROAD_CONTRACT_EXPECT(road.ok, road.error);
            const DerivedSegment before = state.derived().segments.front();
            const auto added = state.AddSideOverride({road.value, side, middle_m, length_m, asked_m, kRampM});
            const double from_m = std::max(middle_m - length_m * 0.5, kRampM);
            const double to_m = std::min(middle_m + length_m * 0.5, kLengthM - kRampM);
            const bool steps = edge.step_m > asked_m;
            const bool room = to_m > from_m;
            if (!steps || !room) {
              ROAD_CONTRACT_EXPECT(!added.ok && state.graph().side_overrides.empty() &&
                                       state.derived().segments.front() == before,
                                   "an opening with nothing to lower was taken");
              ++seen[steps ? "no room" : "no step"];
              continue;
            }
            ROAD_CONTRACT_EXPECT(added.ok, added.error);
            const DerivedSegment& after = state.derived().segments.front();
            ROAD_CONTRACT_EXPECT(after.side_overrides.size() == 1 && after.side_overrides.front().drawn &&
                                     std::abs(after.side_overrides.front().from_m - from_m) < 1e-9 &&
                                     std::abs(after.side_overrides.front().to_m - to_m) < 1e-9,
                                 "the opening lies elsewhere");
            ++seen[to_m - from_m < length_m - 1e-9 ? "cut short" : "whole"];
            const RoadSide other = side == RoadSide::kLeft ? RoadSide::kRight : RoadSide::kLeft;
            const std::vector<double> untouched = side_heights(before, 0.0, side);
            for (const auto& [at_m, step_m] :
                 {std::pair{from_m - kRampM, edge.step_m}, {from_m, asked_m}, {to_m, asked_m},
                  {to_m + kRampM, edge.step_m}, {0.0, edge.step_m}, {kLengthM, edge.step_m}}) {
              const std::vector<double> heights = side_heights(after, at_m, side);
              ROAD_CONTRACT_EXPECT(heights.size() == untouched.size(), "no section where the edge turns");
              ROAD_CONTRACT_EXPECT(side_heights(after, at_m, other) == side_heights(before, 0.0, other),
                                   "the other side moved");
              ROAD_CONTRACT_EXPECT(heights.back() == untouched.back(), "the foot of the step moved");
              for (std::size_t index = 0; index + 1 < heights.size(); ++index) {
                const double expected =
                    index < edge.beyond ? untouched[index] : heights.back() + step_m;
                ROAD_CONTRACT_EXPECT(std::abs(heights[index] - expected) < 1e-9, "the edge stands at another height");
              }
            }
          }
        }
      }
    }
  }
  for (const char* state : {"whole", "cut short", "no room", "no step"})
    ROAD_CONTRACT_EXPECT(seen[state] > 0, std::string("no case came to: ") + state);
  return true;
}

// A viewer lays blocks from where uv0 is 0, so a sloping one must begin there.
bool blocks_are_counted_anew_where_an_edge_slopes(std::string& failure) {
  constexpr double kRampM = 0.6;
  for (const RoadSide side : {RoadSide::kRight, RoadSide::kLeft}) {
    for (const double middle_m : {2.0, 20.13, 45.0}) {
      RoadState state{};
      const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
      const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), layout});
      ROAD_CONTRACT_EXPECT(road.ok && state.AddSideOverride({road.value, side, middle_m, 4.0, 0.05, kRampM}).ok,
                           "nothing to lower");
      const auto above = [side](double y) { return side == RoadSide::kLeft ? y > 0.0 : y < 0.0; };
      std::size_t slopes = 0;
      for (const Mesh& mesh : state.derived().segment_meshes) {
        if (mesh.uv_mapping != MeshUvMapping::kAlongProfile) continue;
        for (std::size_t at = 0; at < mesh.indices.size(); at += 3) {
          const std::array corners{mesh.indices[at], mesh.indices[at + 1], mesh.indices[at + 2]};
          const auto [low, high] = std::ranges::minmax(corners, {}, [&](auto index) { return mesh.vertices[index].x; });
          const double from_m = mesh.vertices[low].x;
          const double grown_m = mesh.uv0[high].x - mesh.uv0[low].x;
          const bool ramp = std::abs(from_m - (middle_m - 2.0 - kRampM)) < 1e-6 ||
                            std::abs(from_m - (middle_m + 2.0)) < 1e-6;
          if (!above(mesh.vertices[low].y)) {
            ROAD_CONTRACT_EXPECT(std::abs(mesh.uv0[low].x - from_m) < 1e-6, "the other side was counted anew");
          } else if (ramp) {
            ++slopes;
            ROAD_CONTRACT_EXPECT(std::abs(mesh.uv0[low].x) < 1e-6 && grown_m < kRampM * 1.05,
                                 "a sloping block begins at " + std::to_string(mesh.uv0[low].x));
          }
          ROAD_CONTRACT_EXPECT(grown_m > 0.0, "the blocks run backwards");
        }
        for (const ProfileRun& run : mesh.runs)
          ROAD_CONTRACT_EXPECT(run.along_m.size() >= 2 && run.along_m.front() == 0.0 &&
                                   run.points.size() == run.along_m.size() * run.points_per_row,
                               "a run does not start at its first block");
      }
      ROAD_CONTRACT_EXPECT(slopes >= 4, "no slope was drawn");
    }
  }
  return true;
}

bool the_lower_of_two_openings_shows(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  for (const auto& [middle_m, step_m] : {std::pair{20.0, 0.02}, {22.0, 0.05}}) {
    const auto added = state.AddSideOverride({road.value, RoadSide::kLeft, middle_m, 4.0, step_m, 0.6});
    ROAD_CONTRACT_EXPECT(added.ok, added.error);
  }
  const DerivedSegment& segment = state.derived().segments.front();
  for (const auto& [at_m, step_m] : {std::pair{18.0, 0.02}, {20.0, 0.02}, {22.0, 0.02}, {24.0, 0.05}}) {
    const std::vector<double> heights = side_heights(segment, at_m, RoadSide::kLeft);
    ROAD_CONTRACT_EXPECT(heights.size() > 2, "no section where the edge turns");
    ROAD_CONTRACT_EXPECT(std::abs(heights[1] - heights.back() - step_m) < 1e-9, "overlapping openings add up");
  }
  return true;
}

bool generated_openings_are_replaced_as_a_set(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  const auto at = [&](double middle_m, RoadSide side = RoadSide::kLeft) {
    return AddSideOverrideRequest{road.value, side, middle_m, 4.0, 0.05, 0.6};
  };
  const auto by_hand = state.AddSideOverride(at(50.0));
  ROAD_CONTRACT_EXPECT(by_hand.ok, by_hand.error);
  // Where the generated ones lie, by ID.
  const auto generated = [](const RoadState& now) {
    std::map<SideOverrideId, double> found{};
    for (const SideOverride& item : now.graph().side_overrides)
      if (item.generated) found.emplace(item.id, item.middle.value);
    return found;
  };
  const auto set = [&](const std::vector<AddSideOverrideRequest>& wanted, std::size_t left_out) {
    const auto result = state.SetGeneratedSideOverrides(wanted);
    ROAD_CONTRACT_EXPECT(result.ok, result.error);
    ROAD_CONTRACT_EXPECT(result.value == left_out, "left out " + std::to_string(result.value));
    ROAD_CONTRACT_EXPECT(state.graph().side_overrides.contains(by_hand.value), "an opening made by hand went");
    const auto whole = generation::generate_road(state.graph());
    ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), "partial generation differs from the whole");
    const auto saved = state.Save();
    const auto loaded = RoadState::Load(saved.value);
    ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.graph().side_overrides == state.graph().side_overrides,
                         "what made an opening is lost with a save");
    return true;
  };
  if (!set({at(10.0), at(30.0)}, 0)) return false;
  const auto first = generated(state);
  ROAD_CONTRACT_EXPECT(first.size() == 2, "not every opening was made");

  // One stays, one goes, one comes; one lies on the one made by hand, one has
  // no road and one no room.
  AddSideOverrideRequest lost = at(20.0);
  lost.segment_id = road.value + 1000;
  AddSideOverrideRequest cramped = at(0.3);
  cramped.length_m = 0.4;
  if (!set({at(30.0), at(48.0), at(50.0, RoadSide::kRight), lost, cramped}, 3)) return false;
  const auto second = generated(state);
  ROAD_CONTRACT_EXPECT(second.size() == 2 && second.contains(first.rbegin()->first) &&
                           !second.contains(first.begin()->first),
                       "an unchanged opening was made anew or an old one stayed");

  const auto before = state.derived();
  if (!set({at(30.0), at(50.0, RoadSide::kRight)}, 0)) return false;
  ROAD_CONTRACT_EXPECT(generated(state) == second && state.derived() == before, "the same set changed something");
  if (!set({}, 0)) return false;
  ROAD_CONTRACT_EXPECT(state.graph().side_overrides.size() == 1, "generated openings stayed");
  return true;
}

// Follows openings through every edit in the table of operation_semantics.md.
bool a_side_override_stays_with_its_road(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  for (const double middle_m : {10.0, 40.0, 90.0}) {
    const auto added = state.AddSideOverride({road.value, RoadSide::kRight, middle_m, 4.0, 0.05, 0.6});
    ROAD_CONTRACT_EXPECT(added.ok, added.error);
  }
  const auto matches_whole = [&](const RoadState& now) {
    const auto whole = generation::generate_road(now.graph());
    ROAD_CONTRACT_EXPECT(whole.ok, whole.error);
    ROAD_CONTRACT_EXPECT(whole.value == now.derived(), "partial generation differs from the whole");
    const auto saved = now.Save();
    ROAD_CONTRACT_EXPECT(saved.ok, saved.error);
    const auto loaded = RoadState::Load(saved.value);
    ROAD_CONTRACT_EXPECT(loaded.ok, loaded.error);
    ROAD_CONTRACT_EXPECT(loaded.value.graph().side_overrides == now.graph().side_overrides &&
                             loaded.value.derived() == now.derived(),
                         "an opening changed through save and load");
    return true;
  };
  // Where the openings lie along the x axis, which every road here follows.
  const auto openings = [](const RoadState& now, bool drawn_only) {
    std::vector<std::pair<double, double>> found{};
    for (const DerivedSegment& segment : now.derived().segments) {
      const double start_m = segment.alignment.spans.front().p0.x;
      for (const DerivedSideOverride& item : segment.side_overrides) {
        if (item.drawn || !drawn_only) found.push_back({start_m + item.from_m, start_m + item.to_m});
      }
    }
    std::ranges::sort(found);
    return found;
  };
  using Places = std::vector<std::pair<double, double>>;
  const auto near = [](const Places& a, const Places& b) {
    return a.size() == b.size() && std::ranges::equal(a, b, [](const auto& x, const auto& y) {
      return std::abs(x.first - y.first) < 1e-6 && std::abs(x.second - y.second) < 1e-6;
    });
  };
  const Places placed{{8.0, 12.0}, {38.0, 42.0}, {88.0, 92.0}};
  ROAD_CONTRACT_EXPECT(near(openings(state, true), placed) && matches_whole(state), failure);
  const RoadNodeId end = state.graph().segments.front().node_b;

  RoadState moved = state;
  ROAD_CONTRACT_EXPECT(moved.MoveNode({end, {80.0, 0.0}}).ok, "the end does not move");
  ROAD_CONTRACT_EXPECT(near(openings(moved, true), {{8.0, 12.0}, {38.0, 42.0}, {68.0, 72.0}}) && matches_whole(moved),
                       "an opening left the end it is near");
  ROAD_CONTRACT_EXPECT(moved.MoveNode({end, {30.0, 0.0}}).ok, "the end does not move");
  ROAD_CONTRACT_EXPECT(moved.graph().side_overrides.size() == 3 && openings(moved, true).size() == 2 &&
                           openings(moved, false).size() == 3 && matches_whole(moved),
                       "an opening off the end is drawn or lost");
  ROAD_CONTRACT_EXPECT(moved.MoveNode({end, {100.0, 0.0}}).ok, "the end does not move");
  ROAD_CONTRACT_EXPECT(moved.Save().value == state.Save().value && moved.derived() == state.derived(),
                       "moving back does not bring the openings back");

  for (const auto& [at_m, cut] : {std::pair{25.0, false}, {40.5, true}, {60.0, false}}) {
    RoadState split = state;
    ROAD_CONTRACT_EXPECT(split.SplitSegmentAtDistance({road.value, at_m}).ok, "the road does not split");
    Places expected = placed;
    if (cut) expected = {{8.0, 12.0}, {38.0, 39.9}, {41.1, 42.0}, {88.0, 92.0}};
    ROAD_CONTRACT_EXPECT(near(openings(split, true), expected) && matches_whole(split),
                         "an opening moved when its road was split");
    for (const SideOverride& item : split.graph().side_overrides) {
      const DerivedSegment* owner = FindDerivedSegment(split.derived(), item.segment_id);
      ROAD_CONTRACT_EXPECT(item.middle.value <= owner->length_m * 0.5 + 1e-9, "an opening is held from the far end");
    }
  }

  RoadState joined = state;
  const auto branch = joined.AddSegmentConnectedToSegment(
      {MakePath({MakeLine({40.0, 0.0}, {40.0, 50.0})}), layout, road.value, 40.0});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  ROAD_CONTRACT_EXPECT(near(openings(joined, true), {{8.0, 12.0}, {88.0, 92.0}}) &&
                           joined.graph().side_overrides.size() == 4 && matches_whole(joined),
                       "an opening shows in the mouth of a junction");

  RoadState flattened = state;
  RoadLayoutTemplate flat = *flattened.graph().layout_templates.find(layout);
  for (BoundaryProfile& boundary : flat.boundaries) {
    if (boundary.contour.size() == 1) continue;
    boundary.contour = {{0.0, 0.0}};
    boundary.segment_styles.clear();
  }
  const auto edited = flattened.EditRoadLayoutTemplate({flat});
  ROAD_CONTRACT_EXPECT(edited.ok, edited.error);
  ROAD_CONTRACT_EXPECT(openings(flattened, true).empty() && flattened.graph().side_overrides.size() == 3 &&
                           matches_whole(flattened),
                       "an opening is drawn on a level edge or lost with it");

  RoadState removed = state;
  ROAD_CONTRACT_EXPECT(removed.RemoveSideOverride({removed.graph().side_overrides.front().id}).ok,
                       "an opening does not go");
  ROAD_CONTRACT_EXPECT(openings(removed, true).size() == 2 && matches_whole(removed), "the wrong opening went");
  ROAD_CONTRACT_EXPECT(!removed.RemoveSideOverride({999999}).ok, "an opening nobody made was removed");
  ROAD_CONTRACT_EXPECT(removed.DeleteSegment({road.value}).ok && removed.graph().side_overrides.empty(),
                       "an opening outlives its road");

  RoadState plain{};
  const auto plain_layout = road_fixture::AddLayout(plain, road_fixture::GutteredLayout(0));
  ROAD_CONTRACT_EXPECT(plain.AddSegment({MakePath({MakeLine({0.0, 0.0}, {50.0, 0.0})}), plain_layout}).ok, "no road");
  std::string text = plain.Save().value;
  const std::string key = "side_override.count=0\n";
  const std::size_t at = text.find(key);
  ROAD_CONTRACT_EXPECT(at != std::string::npos, "the archive has no table of openings");
  ROAD_CONTRACT_EXPECT(RoadState::Load(text.erase(at, key.size())).ok, "a road saved before openings does not open");
  return true;
}

// Edges of the surface that only one triangle has, with matching places taken
// as one.
std::vector<std::pair<Vec3d, Vec3d>> open_edges(const DerivedRoad& road) {
  using Place = std::array<long long, 3>;
  const auto place = [](const Vec3d& at) {
    return Place{std::llround(at.x * 1e5), std::llround(at.y * 1e5), std::llround(at.z * 1e5)};
  };
  std::map<std::pair<Place, Place>, std::pair<int, std::pair<Vec3d, Vec3d>>> edges{};
  for (const auto* list : {&road.segment_meshes, &road.connection_meshes, &road.junction_meshes, &road.area_meshes}) {
    for (const Mesh& mesh : *list) {
      for (std::size_t index = 0; index < mesh.indices.size(); ++index) {
        const std::size_t next = index % 3 == 2 ? index - 2 : index + 1;
        const Vec3d& a = mesh.vertices[mesh.indices[index]];
        const Vec3d& b = mesh.vertices[mesh.indices[next]];
        const Place from = place(a);
        const Place to = place(b);
        if (from == to) continue;
        auto& edge = edges[std::minmax(from, to)];
        edge.first += 1;
        edge.second = {a, b};
      }
    }
  }
  std::vector<std::pair<Vec3d, Vec3d>> open{};
  for (const auto& [places, edge] : edges) {
    if (edge.first == 1) open.push_back(edge.second);
  }
  return open;
}

// Crosses what a road is made of with what joins it and how, and expects the
// road to pass only where the table in architecture.md lets it.
std::vector<Vec3d> tears(const DerivedRoad& road, Vec2d around, double within_m);

bool a_road_passes_the_streets_that_give_way(std::string& failure) {
  constexpr double kPaintAboveM = 0.025;
  RoadLayoutTemplate narrow = road_fixture::BidirectionalLayout(0);
  narrow.strips.back().width_m -= 0.5;
  std::map<std::string, int> seen{};
  const auto height_at = [](const auto& meshes, Vec2d at) {
    double highest = -std::numeric_limits<double>::infinity();
    for (const Mesh& mesh : meshes) {
      if (mesh.uv_mapping != MeshUvMapping::kWorld) continue;
      for (std::size_t index = 0; index < mesh.indices.size(); index += 3) {
        const Vec3d& a = mesh.vertices[mesh.indices[index]];
        const Vec3d& b = mesh.vertices[mesh.indices[index + 1]];
        const Vec3d& c = mesh.vertices[mesh.indices[index + 2]];
        const double area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if (area < 1e-9) continue;
        const double v = ((at.x - a.x) * (c.y - a.y) - (at.y - a.y) * (c.x - a.x)) / area;
        const double w = ((b.x - a.x) * (at.y - a.y) - (b.y - a.y) * (at.x - a.x)) / area;
        if (v < -1e-6 || w < -1e-6 || v + w > 1.0 + 1e-6) continue;
        highest = std::max(highest, a.z + (b.z - a.z) * v + (c.z - a.z) * w);
      }
    }
    return highest;
  };
  for (const bool divided : {false, true}) {
    const RoadLayoutTemplate main = divided ? road_fixture::MedianLayout(0) : road_fixture::BidirectionalLayout(0);
    for (const bool toward : {false, true}) {
      for (const double bend_deg : {0.0, 30.0, 60.0}) {
        for (const double lean_m : {0.0, 25.0}) {
          for (const std::string_view beside : {"street", "streets", "road", "narrower"}) {
            for (const double rise_m : {0.0, 2.0}) {
              const std::string where = std::string(divided ? "divided" : "plain") + (toward ? ", toward" : ", along") +
                                        ", bend " + std::to_string(bend_deg) + ", lean " + std::to_string(lean_m) +
                                        ", " + std::string(beside) + ", rise " + std::to_string(rise_m) + ": ";
              RoadState state{};
              const auto id = road_fixture::AddLayout(state, main);
              const auto street = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
              const auto other = road_fixture::AddLayout(state, narrow);
              const auto first = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})}), id});
              ROAD_CONTRACT_EXPECT(first.ok, where + first.error);
              const RoadNodeId node = state.graph().segments.find(first.value)->node_b;
              const double bend = bend_deg * std::numbers::pi / 180.0;
              const Vec2d end{60.0 * std::cos(bend), 60.0 * std::sin(bend)};
              const auto onward = beside == "narrower" ? other : id;
              const auto arm = [&](Vec2d to, RoadLayoutTemplateId layout) {
                const auto added = state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, to)}), layout, node});
                return added.ok ? std::string{} : added.error;
              };
              std::string refused = arm({lean_m, -60.0}, beside == "road" ? id : street);
              ROAD_CONTRACT_EXPECT(refused.empty(), where + refused);
              const auto second =
                  toward ? state.AddSegmentConnectedTo(
                               {MakePath({MakeLine(end, {0.0, 0.0})}), onward, node, EndpointRole::kEnd})
                         : state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, end)}), onward, node});
              ROAD_CONTRACT_EXPECT(second.ok, where + second.error);
              if (beside == "streets") refused = arm({-lean_m, 60.0}, street);
              ROAD_CONTRACT_EXPECT(refused.empty(), where + refused);
              if (rise_m != 0.0) {
                const RoadNodeId far = toward ? state.graph().segments.find(second.value)->node_a
                                              : state.graph().segments.find(second.value)->node_b;
                const auto raised = state.MoveNode({far, end, rise_m});
                ROAD_CONTRACT_EXPECT(raised.ok, where + raised.error);
              }
              const ResolvedConnection& junction = *FindResolvedConnection(state.derived(), node);
              const bool passes = (beside == "street" || beside == "streets") && bend_deg <= 45.0;
              ROAD_CONTRACT_EXPECT(junction.through.has_value() == passes, where + "the wrong road gives way");
              ++seen[std::string(beside) + (bend_deg > 45.0 ? " on a bend" : "")];
              std::size_t lines = 0;
              for (const DerivedMarking& marking : state.derived().markings) {
                if (marking.role != MarkingRole::kCenterLine || marking.owner.kind != MarkingOwner::Kind::kJunction)
                  continue;
                ++lines;
                for (std::size_t point = 0; point + 1 < marking.points.size(); ++point) {
                  for (const double t : {0.01, 0.5, 0.99}) {
                    const Vec3d& a = marking.points[point];
                    const Vec3d& b = marking.points[point + 1];
                    const Vec3d at{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
                    const double above_m = at.z - height_at(state.derived().junction_meshes, Vec2d{at.x, at.y});
                    ROAD_CONTRACT_EXPECT(std::abs(above_m - kPaintAboveM) < 2e-3,
                                         where + "a line stands " + std::to_string(above_m) + " m above the road");
                  }
                }
              }
              ROAD_CONTRACT_EXPECT(lines == (passes && !divided ? 1 : 0), where + "the centre line was broken or doubled");
              bool carried = false;
              for (const Mesh& mesh : state.derived().junction_meshes)
                carried = carried || mesh.style == RenderStyleFromSurface(builtin_surface_styles::kMedian);
              ROAD_CONTRACT_EXPECT(carried == (passes && divided), where + "the island was opened or left standing");
              for (const RoadSegmentId side : {first.value, second.value}) {
                for (const DerivedIsland& island : FindDerivedSegment(state.derived(), side)->islands) {
                  const bool here = side == second.value && !toward ? island.closed_at_start : island.closed_at_end;
                  ROAD_CONTRACT_EXPECT(island.drawn && here == !passes, where + "the island ends in the wrong place");
                }
              }
              for (const ResolvedApproach& approach : junction.approaches) {
                if (approach.runs_through)
                  ROAD_CONTRACT_EXPECT(approach.stop_line_distance_m.has_value() == approach.crosswalk_distance_m.has_value(),
                                       where + "the road that passes has to stop");
              }
              for (const Mesh& mesh : state.derived().junction_meshes) {
                for (std::size_t at = 0; at < mesh.indices.size(); at += 3) {
                  const Vec3d& a = mesh.vertices[mesh.indices[at]];
                  const Vec3d& b = mesh.vertices[mesh.indices[at + 1]];
                  const Vec3d& c = mesh.vertices[mesh.indices[at + 2]];
                  ROAD_CONTRACT_EXPECT((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > -1e-2,
                                       where + "a face looks down");
                }
              }
              const auto whole = generation::generate_road(state.graph());
              ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(),
                                   where + "partial generation differs from the whole");
            }
          }
        }
      }
    }
  }
  ROAD_CONTRACT_EXPECT(seen.size() == 8, "a case did not come up");
  return true;
}

// Every choice at every kind of junction, against the table in
// operation_semantics.md.
bool the_choice_at_a_junction_decides_who_stops(std::string& failure) {
  const auto build = [](RoadState& state, bool divided, std::string_view kind, double onward_m) {
    const auto main = road_fixture::AddLayout(
        state, divided ? road_fixture::MedianLayout(0) : road_fixture::BidirectionalLayout(0));
    const auto plain = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto street = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
    const auto first = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})}), kind == "streets" ? street : main});
    const RoadNodeId node = state.graph().segments.find(first.value)->node_b;
    const auto arm = [&](Vec2d to, RoadLayoutTemplateId layout) {
      return state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, to)}), layout, node}).ok;
    };
    const bool made = arm({onward_m, 0.0}, kind == "streets" ? street : main) &&
                      arm({0.0, -60.0}, kind == "roads" ? plain : street);
    return made ? node : RoadNodeId{0};
  };
  const auto stops = [](const RoadState& state, RoadNodeId node) {
    std::pair<int, int> count{};
    for (const ResolvedApproach& approach : FindResolvedConnection(state.derived(), node)->approaches) {
      count.first += approach.stop_line_distance_m.has_value();
      count.second += approach.crosswalk_distance_m.has_value();
    }
    return count;
  };
  struct Expected {
    std::string_view kind;
    JunctionPriority priority;
    std::pair<int, int> marks;
    bool passes;
  };
  for (const bool divided : {false, true}) {
    // A crosswalk without lights takes a stop line with it, and no road with an island has one.
    const std::pair<int, int> passed = divided ? std::pair{1, 0} : std::pair{2, 1};
    for (const Expected& row :
         {Expected{"roads", JunctionPriority::kAuto, {3, 3}, false},
          {"roads", JunctionPriority::kOneRoadPasses, passed, true},
          {"roads", JunctionPriority::kAllStop, {3, 3}, false},
          {"street", JunctionPriority::kAuto, passed, true},
          {"street", JunctionPriority::kOneRoadPasses, passed, true},
          {"street", JunctionPriority::kAllStop, {3, 2}, false},
          {"streets", JunctionPriority::kAuto, {0, 0}, false},
          {"streets", JunctionPriority::kOneRoadPasses, {1, 0}, true},
          {"streets", JunctionPriority::kAllStop, {3, 3}, false}}) {
      const std::string where = std::string(divided ? "divided " : "") + std::string(row.kind) + ", choice " +
                                std::to_string(static_cast<int>(row.priority)) + ": ";
      RoadState state{};
      const RoadNodeId node = build(state, divided, row.kind, 60.0);
      ROAD_CONTRACT_EXPECT(node != 0, where + "no junction");
      const auto set = state.SetJunctionPriority({node, row.priority});
      ROAD_CONTRACT_EXPECT(set.ok, where + set.error);
      const auto expect = [&](const RoadState& now) {
        ROAD_CONTRACT_EXPECT(stops(now, node) == row.marks, where + "the wrong roads stop");
        ROAD_CONTRACT_EXPECT(FindResolvedConnection(now.derived(), node)->through.has_value() == row.passes,
                             where + "the wrong road passes");
        const auto whole = generation::generate_road(now.graph());
        ROAD_CONTRACT_EXPECT(whole.ok && whole.value == now.derived(), where + "partial generation differs from the whole");
        return true;
      };
      if (!expect(state)) return false;
      const auto saved = state.Save();
      const auto loaded = RoadState::Load(saved.value);
      ROAD_CONTRACT_EXPECT(loaded.ok, where + loaded.error);
      if (!expect(loaded.value)) return false;
      const auto again = state.SetJunctionPriority({node, row.priority});
      ROAD_CONTRACT_EXPECT(again.ok && state.Save().value == saved.value, where + "the same choice changed the road");
      ROAD_CONTRACT_EXPECT(state.SetJunctionPriority({node, JunctionPriority::kAuto}).ok &&
                               state.graph().connection_policy_overrides.empty(),
                           where + "the choice was left behind");
    }
  }

  // The choice waits while the road has turned too far to pass.
  RoadState state{};
  const RoadNodeId node = build(state, true, "roads", 60.0);
  ROAD_CONTRACT_EXPECT(state.SetJunctionPriority({node, JunctionPriority::kOneRoadPasses}).ok, "no choice was made");
  RoadNodeId far = 0;
  for (const RoadNode& item : state.graph().nodes) {
    if (item.position.x > 1.0) far = item.id;
  }
  ROAD_CONTRACT_EXPECT(state.MoveNode({far, {30.0, 52.0}}).ok, "the road did not turn");
  ROAD_CONTRACT_EXPECT(stops(state, node) == std::pair(3, 3), "a road passes round a sharp bend");
  ROAD_CONTRACT_EXPECT(state.MoveNode({far, {60.0, 0.0}}).ok && stops(state, node) == std::pair(1, 0),
                       "the choice was forgotten");
  const std::string before = state.Save().value;
  ROAD_CONTRACT_EXPECT(!state.SetJunctionPriority({far, JunctionPriority::kAllStop}).ok && state.Save().value == before,
                       "the end of a road was taken for a junction");
  RoadState bent{};
  const RoadNodeId sharp = build(bent, true, "roads", 60.0);
  ROAD_CONTRACT_EXPECT(bent.MoveNode({far, {30.0, 52.0}}).ok, "the road did not turn");
  const std::string kept = bent.Save().value;
  ROAD_CONTRACT_EXPECT(!bent.SetJunctionPriority({sharp, JunctionPriority::kOneRoadPasses}).ok && bent.Save().value == kept,
                       "a road was let through round a sharp bend");

  // Of two like roads, the one that is picked passes, also once it is split.
  for (const bool other : {false, true}) {
    RoadState cross{};
    const auto layout = road_fixture::AddLayout(cross, road_fixture::BidirectionalLayout(0));
    const auto east = cross.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), layout});
    ROAD_CONTRACT_EXPECT(cross.AddSegment({MakePath({MakeLine({0.0, -60.0}, {0.0, 60.0})}), layout}).ok && east.ok,
                         "the roads do not cross");
    RoadNodeId middle = 0;
    for (const RoadNode& item : cross.graph().nodes) {
      if (std::hypot(item.position.x, item.position.y) < 1e-9) middle = item.id;
    }
    const auto lies_across = [](const ResolvedApproach& approach) {
      return std::abs(approach.gate.tangent.y) > std::abs(approach.gate.tangent.x);
    };
    for (const ResolvedApproach& approach : FindResolvedConnection(cross.derived(), middle)->approaches) {
      if (lies_across(approach) != other) continue;
      RoadState picked = cross;
      const auto set = picked.SetJunctionPriority({middle, JunctionPriority::kOneRoadPasses, approach.key});
      ROAD_CONTRACT_EXPECT(set.ok, set.error);
      const auto passes = [&](const RoadState& now) {
        for (const ResolvedApproach& item : FindResolvedConnection(now.derived(), middle)->approaches) {
          if (item.runs_through != (lies_across(item) == other)) return false;
        }
        return true;
      };
      ROAD_CONTRACT_EXPECT(passes(picked), "the other road passes");
      ROAD_CONTRACT_EXPECT(picked.SplitSegmentAtDistance({approach.key.segment_id, 30.0}).ok && passes(picked),
                           "a split road lost its way");
      const auto loaded = RoadState::Load(picked.Save().value);
      ROAD_CONTRACT_EXPECT(loaded.ok, loaded.error);
      ROAD_CONTRACT_EXPECT(passes(loaded.value), "the road that passes was not saved");
      ROAD_CONTRACT_EXPECT(picked.SetJunctionPriority({middle, JunctionPriority::kAuto}).ok &&
                               picked.graph().approach_geometry_overrides.empty(),
                           "the pick was left behind");
    }
  }

  // Between two junctions there may be no room for an island, and the one that
  // comes from the other side then ends inside the junction.
  int carried = 0;
  int ended = 0;
  for (double onward_m = 9.0; onward_m <= 16.0; onward_m += 0.5) {
    const std::string where = std::to_string(onward_m) + " m on: ";
    RoadState brief{};
    const RoadNodeId side = build(brief, true, "street", onward_m);
    if (side == 0) continue;
    RoadNodeId next = 0;
    for (const RoadNode& item : brief.graph().nodes) {
      if (std::abs(item.position.x - onward_m) < 1e-9) next = item.id;
    }
    const auto main = brief.graph().corridors.front().layout_template_id;
    const auto go_on = [&](Vec2d to) {
      return brief.AddSegmentConnectedTo({MakePath({MakeLine({onward_m, 0.0}, to)}), main, next}).ok;
    };
    if (!go_on({onward_m + 60.0, 0.0}) || !go_on({onward_m, 60.0})) continue;
    const ResolvedConnection& passed = *FindResolvedConnection(brief.derived(), side);
    ROAD_CONTRACT_EXPECT(passed.through.has_value() && !passed.through->island_strips.empty(), where + "no island goes on");
    double farthest_m = -100.0;
    for (const ResolvedSurfaceStrip& strip : passed.through->island_strips) {
      for (const Vec3d& point : strip.left) farthest_m = std::max(farthest_m, point.x);
    }
    double mouth_m = 0.0;
    for (const ResolvedApproach& approach : passed.approaches) {
      if (approach.runs_through) mouth_m = std::max(mouth_m, approach.gate.position.x);
    }
    if (std::abs(mouth_m - farthest_m) < 1e-6) ++carried;
    else ++ended;
    ROAD_CONTRACT_EXPECT(farthest_m < mouth_m + 1e-6 && farthest_m > 0.0,
                         where + "the island ends at " + std::to_string(farthest_m) + ", the mouth at " + std::to_string(mouth_m));
  }
  ROAD_CONTRACT_EXPECT(carried > 0 && ended > 0,
                       std::to_string(carried) + " islands went on and " + std::to_string(ended) + " ended");
  return true;
}

bool any_simple_shape_can_be_filled(std::string& failure) {
  using Rings = std::vector<std::vector<Vec2d>>;
  const auto circle = [](Vec2d at, double radius_m, int points, bool hole) {
    std::vector<Vec2d> ring{};
    for (int index = 0; index < points; ++index) {
      const double turn = (hole ? -2.0 : 2.0) * std::numbers::pi * index / points;
      ring.push_back({at.x + radius_m * std::cos(turn), at.y + radius_m * std::sin(turn)});
    }
    return ring;
  };
  std::vector<Vec2d> comb{{0.0, 0.0}, {21.0, 0.0}};
  for (int tooth = 5; tooth >= 0; --tooth) {
    for (const Vec2d at : {Vec2d{4.0 * tooth + 1.0, 10.0}, Vec2d{4.0 * tooth, 10.0}, Vec2d{4.0 * tooth, 1.0}, Vec2d{4.0 * tooth - 3.0, 1.0}})
      if (tooth > 0 || at.y > 5.0) comb.push_back(at);
  }
  const std::vector<Vec2d> square{{0.0, 0.0}, {20.0, 0.0}, {20.0, 5.0}, {20.0, 9.0}, {20.0, 20.0}, {0.0, 20.0}};
  const std::map<std::string, std::pair<Rings, bool>> shapes{
      {"square with points along a side", {{square}, true}},
      {"ell", {{{{0.0, 0.0}, {20.0, 0.0}, {20.0, 5.0}, {5.0, 5.0}, {5.0, 20.0}, {0.0, 20.0}}}, true}},
      {"comb", {{comb}, true}},
      {"circle", {{circle({0.0, 0.0}, 9.0, 48, false)}, true}},
      {"one hole", {{square, circle({10.0, 10.0}, 6.0, 24, true)}, true}},
      {"two holes", {{square, circle({5.0, 5.0}, 3.0, 16, true), circle({14.0, 13.0}, 4.0, 16, true)}, true}},
      {"bow tie", {{{{0.0, 0.0}, {20.0, 0.0}, {0.0, 20.0}, {18.0, 24.0}}}, false}},
      {"clockwise", {{circle({0.0, 0.0}, 9.0, 12, true)}, false}},
      {"hole through the edge", {{square, circle({19.0, 10.0}, 6.0, 24, true)}, false}}};
  for (const auto& [name, shape] : shapes) {
    const auto& [rings, fills] = shape;
    std::vector<Vec2d> points{};
    double wanted_m2 = 0.0;
    // Every side is walked once each way, but for those of the rings.
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> sides{};
    const auto walk = [&sides](std::uint32_t from, std::uint32_t to, int times) {
      sides[std::minmax(from, to)] += from < to ? times : -times;
    };
    for (const auto& ring : rings) {
      const auto first = static_cast<std::uint32_t>(points.size());
      for (std::uint32_t index = 0; index < ring.size(); ++index) {
        const Vec2d& a = ring[index];
        const Vec2d& b = ring[(index + 1) % ring.size()];
        wanted_m2 += (a.x * b.y - b.x * a.y) * 0.5;
        walk(first + index, first + (index + 1) % static_cast<std::uint32_t>(ring.size()), -1);
      }
      points.insert(points.end(), ring.begin(), ring.end());
    }
    const auto triangles = city::road::internal::triangulate(rings);
    ROAD_CONTRACT_EXPECT(triangles.has_value() == fills, name + (fills ? " was not filled" : " was filled"));
    if (!fills) continue;
    double filled_m2 = 0.0;
    for (const auto& triangle : *triangles) {
      const Vec2d a = points[triangle[0]];
      const Vec2d b = points[triangle[1]];
      const Vec2d c = points[triangle[2]];
      const double area = ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) * 0.5;
      ROAD_CONTRACT_EXPECT(area > 0.0, name + " has a triangle that looks down");
      filled_m2 += area;
      for (int side = 0; side < 3; ++side)
        walk(triangle[side], triangle[(side + 1) % 3], 1);
    }
    ROAD_CONTRACT_EXPECT(std::abs(filled_m2 - wanted_m2) < 1e-6, name + " is not covered once");
    for (const auto& [side, left] : sides)
      ROAD_CONTRACT_EXPECT(left == 0, name + " has an open side inside");
  }
  return true;
}

AreaRing ring_of(const std::vector<Vec2d>& corners, double radius_m, RoadLayoutTemplateId edge, RoadSide side) {
  AreaRing ring{};
  for (const Vec2d& corner : corners) ring.points.push_back({corner, radius_m, {}, {}});
  ring.edge_template = edge;
  ring.edge_side = side;
  return ring;
}

// A road that ends at `end`, drawn from the other end or towards it.
Result<RoadNodeId> road_ending_at(RoadState& state, RoadLayoutTemplateId layout, Vec2d far, Vec2d end, bool towards,
                                  double elevation_m = 0.0) {
  AddSegmentRequest request{MakePath({towards ? MakeLine(far, end) : MakeLine(end, far)}), layout};
  request.corner_radius_m = 4.0;
  request.start_elevation_m = request.end_elevation_m = elevation_m;
  const auto road = state.AddSegment(request);
  if (!road.ok) return Result<RoadNodeId>::Fail(road.failure_category, road.error);
  const RoadSegment& segment = *state.graph().segments.find(road.value);
  return Result<RoadNodeId>::Ok(towards ? segment.node_b : segment.node_a);
}

std::size_t uncovered_places(const DerivedRoad& road, const std::vector<Vec2d>& outline,
                             double rounded_within_m = 0.0) {
  constexpr double kStepM = 1.07;
  constexpr double kFirstM = 0.137;
  std::map<std::pair<int, int>, bool> places{};
  const auto cell = [](double at_m) { return static_cast<int>(std::ceil((at_m - kFirstM) / kStepM)); };
  const auto spot = [](int x, int y) { return Vec2d{kFirstM + x * kStepM, kFirstM + y * kStepM}; };
  const auto [left, right] = std::ranges::minmax(outline, {}, &Vec2d::x);
  const auto [low, high] = std::ranges::minmax(outline, {}, &Vec2d::y);
  for (int x = cell(left.x); spot(x, 0).x < right.x; ++x) {
    for (int y = cell(low.y); spot(0, y).y < high.y; ++y) {
      const Vec2d at = spot(x, y);
      const bool in_corner = std::ranges::any_of(outline, [&](const Vec2d& corner) {
        return std::hypot(corner.x - at.x, corner.y - at.y) < rounded_within_m;
      });
      if (!in_corner && internal::ring_holds(outline, at)) places[{x, y}] = false;
    }
  }
  for (const Mesh& mesh : road.area_meshes) {
    for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
      const Vec3d& a = mesh.vertices[mesh.indices[index]];
      const Vec3d& b = mesh.vertices[mesh.indices[index + 1]];
      const Vec3d& c = mesh.vertices[mesh.indices[index + 2]];
      for (int x = cell(std::min({a.x, b.x, c.x})); spot(x, 0).x <= std::max({a.x, b.x, c.x}); ++x) {
        for (int y = cell(std::min({a.y, b.y, c.y})); spot(0, y).y <= std::max({a.y, b.y, c.y}); ++y) {
          const Vec2d at = spot(x, y);
          const auto side = [&at](const Vec3d& from, const Vec3d& to) {
            return (to.x - from.x) * (at.y - from.y) - (to.y - from.y) * (at.x - from.x);
          };
          const auto found = places.find({x, y});
          if (found != places.end() && side(a, b) >= -1e-9 && side(b, c) >= -1e-9 && side(c, a) >= -1e-9)
            found->second = true;
        }
      }
    }
  }
  return static_cast<std::size_t>(std::ranges::count_if(places, [](const auto& place) { return !place.second; }));
}

bool an_area_joins_the_roads_that_open_into_it(std::string& failure) {
  struct Edge {
    const char* name;
    RoadLayoutTemplate section;
    RoadSide side;
    bool has_walkway;
  };
  const Edge edges[] = {{"walkway", road_fixture::BidirectionalLayout(0), RoadSide::kRight, true},
                        {"walkway on the left", road_fixture::BidirectionalLayout(0), RoadSide::kLeft, true},
                        {"gutter", road_fixture::GutteredLayout(0), RoadSide::kLeft, true},
                        {"no walkway", road_fixture::LocalStreetLayout(0), RoadSide::kRight, false}};
  const std::pair<const char*, RoadLayoutTemplate> roads[] = {
      {"two lanes", road_fixture::BidirectionalLayout(0)},
      {"lane", road_fixture::LocalStreetLayout(0)},
      {"gutters", road_fixture::GutteredLayout(0)},
      {"shoulders", road_fixture::ShoulderedLayout(0)},
      {"median", road_fixture::MedianLayout(0)}};
  struct Shape {
    const char* name;
    std::vector<Vec2d> corners;
    // Where roads end, seen from below the first edge and above the third.
    std::vector<std::pair<std::size_t, std::pair<Vec2d, Vec2d>>> roads;
    double rise_m;
  };
  const std::vector<Vec2d> square{{0.0, 0.0}, {70.0, 0.0}, {70.0, 50.0}, {0.0, 50.0}};
  const std::vector<Vec2d> bent{{0.0, 0.0}, {70.0, 0.0}, {70.0, 50.0}, {40.0, 50.0}, {40.0, 35.0}, {0.0, 35.0}};
  const Shape shapes[] = {
      {"no road", square, {}, 0.0},
      {"one road", square, {{0, {{35.0, -60.0}, {35.0, -5.0}}}}, 0.0},
      {"one road aslant", square, {{0, {{0.0, -60.0}, {28.0, -9.0}}}}, 0.0},
      {"two on one edge", square, {{0, {{18.0, -60.0}, {18.0, -5.0}}}, {0, {{52.0, -60.0}, {52.0, -5.0}}}}, 0.0},
      {"through and up", bent, {{0, {{20.0, -60.0}, {20.0, -5.0}}}, {2, {{55.0, 110.0}, {55.0, 55.0}}}}, 1.5},
  };
  int drawn = 0;
  for (const Edge& edge : edges) {
    for (const auto& [road_name, road] : roads) {
      for (const Shape& shape : shapes) {
        if (shape.roads.empty() && road_name != roads[0].first) continue;
        // Every road is met from both of its ends on every edge.
        const bool towards = (&shape - shapes) % 2 == 0;
        const std::string where = std::string(edge.name) + ", " + road_name + ", " + shape.name +
                                  (towards ? ", drawn in: " : ", drawn out: ");
        RoadState state{};
        const auto edge_layout = road_fixture::AddLayout(state, edge.section);
        const auto road_layout = road_fixture::AddLayout(state, road);
        const auto kerb_layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
        RoadArea area{};
        area.outline = ring_of(shape.corners, 6.0, edge_layout, edge.side);
        area.islands.push_back(ring_of({{24.0, 14.0}, {48.0, 14.0}, {48.0, 24.0}, {24.0, 24.0}}, 3.0, kerb_layout,
                                       RoadSide::kRight));
        double elevation_m = 2.0;
        for (const auto& [on_edge, line] : shape.roads) {
          const auto end = road_ending_at(state, road_layout, line.first, line.second, towards, elevation_m);
          ROAD_CONTRACT_EXPECT(end.ok, where + end.error);
          area.outline.points[on_edge].mouths.push_back(end.value);
          elevation_m += shape.rise_m;
        }
        // The foot of a median has places of its own where the road ends.
        const auto torn_at_mouths = [&] {
          std::vector<Vec3d> torn{};
          for (const auto& [on_edge, line] : shape.roads) {
            const std::vector<Vec3d> here = tears(state.derived(), line.second, 14.0);
            torn.insert(torn.end(), here.begin(), here.end());
          }
          if (shape.roads.empty()) torn = tears(state.derived(), {24.0, 14.0}, 26.0);
          return torn;
        };
        const std::size_t torn_before = torn_at_mouths().size();
        const auto added = state.AddRoadArea({area});
        ROAD_CONTRACT_EXPECT(added.ok, where + added.error);
        ++drawn;
        // Without a walkway the edge of the site is rounded with its kerb.
        const std::size_t bare =
            uncovered_places(state.derived(), shape.corners, edge.has_walkway ? 0.0 : 7.0);
        ROAD_CONTRACT_EXPECT(bare == 0, where + std::to_string(bare) + " places in the area are bare");
        const auto torn = torn_at_mouths();
        ROAD_CONTRACT_EXPECT(torn.size() == torn_before, where + std::to_string(torn.size()) + " tears, one at " +
                                               std::to_string(torn.empty() ? 0.0 : torn.front().x) + ", " +
                                               std::to_string(torn.empty() ? 0.0 : torn.front().y));
        // Where a road runs in, neither has an edge towards the ground.
        for (const auto& [on_edge, line] : shape.roads) {
          for (const RoadFootprint& footprint : state.derived().footprints) {
            for (const std::vector<Vec3d>& rim : footprint.rims) {
              for (const Vec3d& at : rim)
                ROAD_CONTRACT_EXPECT(std::hypot(at.x - line.second.x, at.y - line.second.y) > 0.5,
                                     where + "the ground shows across the mouth of a road");
            }
          }
        }
        const auto whole = generation::generate_road(state.graph());
        ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), where + "partial generation differs");
        const auto loaded = RoadState::Load(state.Save().value);
        ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.derived() == state.derived() &&
                                 loaded.value.Save().value == state.Save().value,
                             where + "the area does not come back from its archive: " + loaded.error);
      }
    }
  }
  ROAD_CONTRACT_EXPECT(drawn == 84, "not every area was drawn");
  return true;
}

bool an_area_refuses_what_it_cannot_hold(std::string& failure) {
  RoadState state{};
  const auto walkway = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto bare = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  const auto end = road_ending_at(state, walkway, {35.0, -60.0}, {35.0, -5.0}, true);
  const auto beside = road_ending_at(state, bare, {60.0, -60.0}, {60.0, -5.0}, true);
  const auto third = road_ending_at(state, bare, {10.0, -60.0}, {10.0, -5.0}, true);
  const auto inside = road_ending_at(state, bare, {-60.0, 25.0}, {20.0, 25.0}, true);
  const auto along = road_ending_at(state, bare, {140.0, -4.0}, {80.0, -4.0}, true);
  const auto close = road_ending_at(state, bare, {40.0, -60.0}, {40.0, -5.0}, true);
  ROAD_CONTRACT_EXPECT(end.ok && beside.ok && third.ok && inside.ok && along.ok && close.ok, "no roads");
  const RoadSegmentId street = state.graph().segments.referring(end.value).front()->id;
  const RoadNodeId joint_at = state.graph().segments.find(street)->node_a;
  const auto joined = state.AddSegmentConnectedTo(
      {MakePath({MakeLine({35.0, -60.0}, {90.0, -80.0})}), walkway, joint_at});
  ROAD_CONTRACT_EXPECT(joined.ok, joined.error);
  const auto lifted = state.AddRoadStructure({bridge()});
  const auto raised = road_ending_at(state, bare, {50.0, 120.0}, {50.0, 55.0}, true);
  ROAD_CONTRACT_EXPECT(raised.ok && lifted.ok, raised.error + lifted.error);
  ROAD_CONTRACT_EXPECT(
      state.SetSegmentStructure({{state.graph().segments.referring(raised.value).front()->id}, lifted.value}).ok,
      "no bridge");

  RoadArea good{};
  good.outline = ring_of({{0.0, 0.0}, {70.0, 0.0}, {70.0, 50.0}, {0.0, 50.0}}, 6.0, walkway, RoadSide::kRight);
  good.outline.points[0].mouths = {end.value};
  good.islands = {ring_of({{24.0, 14.0}, {48.0, 14.0}, {48.0, 24.0}, {24.0, 24.0}}, 3.0, walkway, RoadSide::kRight)};
  const AreaBays bays{AreaBayKind::kParallel, 2, 2.0, 8.0, 3.0, 0.0, false, builtin_marking_styles::kWhiteSolid, {0.15}};
  struct Case {
    const char* name;
    std::function<void(RoadArea&)> spoil;
  };
  const Case cases[] = {
      {"two points", [](RoadArea& area) { area.outline.points.resize(2); }},
      {"an outline that crosses itself",
       [](RoadArea& area) { std::swap(area.outline.points[2].position, area.outline.points[3].position); }},
      {"an outline that turns back",
       [](RoadArea& area) { area.outline.points[2].position = {10.0, 0.01}; area.outline.points.pop_back(); }},
      {"an island outside", [](RoadArea& area) { for (AreaPoint& at : area.islands[0].points) at.position.x += 100.0; }},
      {"an island across the outline",
       [](RoadArea& area) { for (AreaPoint& at : area.islands[0].points) at.position.x += 40.0; }},
      {"an island on the walkway",
       [](RoadArea& area) { for (AreaPoint& at : area.islands[0].points) at.position.x += 21.0; }},
      {"two islands that meet", [](RoadArea& area) { area.islands.push_back(area.islands[0]); }},
      {"an island without a walkway", [&](RoadArea& area) { area.islands[0].edge_template = bare; }},
      {"an island thinner than its kerbs",
       [](RoadArea& area) { area.islands[0].points[2].position.y = area.islands[0].points[3].position.y = 14.2; }},
      {"an edge of no section", [](RoadArea& area) { area.outline.edge_template = 9999; }},
      {"a negative radius", [](RoadArea& area) { area.outline.points[1].radius_m = -1.0; }},
      {"a mouth at a node that is not there", [](RoadArea& area) { area.outline.points[0].mouths = {9999}; }},
      {"a mouth in the middle of a road", [&](RoadArea& area) { area.outline.points[0].mouths = {joint_at}; }},
      {"one mouth on two edges", [&](RoadArea& area) { area.outline.points[1].mouths = {end.value}; }},
      {"a mouth in an island", [&](RoadArea& area) { area.islands[0].points[0].mouths = {beside.value}; }},
      {"three mouths",
       [&](RoadArea& area) { area.outline.points[0].mouths = {end.value, beside.value, third.value}; }},
      {"a road that ends inside", [&](RoadArea& area) { area.outline.points[3].mouths = {inside.value}; }},
      {"a road that runs along the edge", [&](RoadArea& area) { area.outline.points[0].mouths = {along.value}; }},
      {"two mouths in one place", [&](RoadArea& area) { area.outline.points[0].mouths = {end.value, close.value}; }},
      {"a road on a bridge", [&](RoadArea& area) { area.outline.points[2].mouths = {raised.value}; }},
      {"vehicles longer than the edge",
       [&](RoadArea& area) { area.islands[0].points[0].bays = bays; area.islands[0].points[0].bays.count = 5; }},
      {"vehicles in a mouth",
       [&](RoadArea& area) { area.outline.points[0].bays = bays; area.outline.points[0].bays.start_m = 30.0; }},
      {"vehicles where a mouth widens",
       [&](RoadArea& area) { area.outline.points[0].bays = bays; area.outline.points[0].bays.start_m = 42.0; }},
      {"vehicles in a rounded corner", [&](RoadArea& area) { area.outline.points[1].bays = bays; }},
      {"teeth in the edge of the site",
       [&](RoadArea& area) {
         area.outline.points[1].bays = bays;
         area.outline.points[1].bays.kind = AreaBayKind::kSawtooth;
         area.outline.points[1].bays.angle_rad = 0.3;
       }},
  };
  const std::string before = state.Save().value;
  const DerivedRoad derived = state.derived();
  for (const Case& item : cases) {
    RoadArea area = good;
    item.spoil(area);
    ROAD_CONTRACT_EXPECT(!state.AddRoadArea({area}).ok, std::string(item.name) + " was accepted");
    ROAD_CONTRACT_EXPECT(state.Save().value == before && state.derived() == derived,
                         std::string(item.name) + " changed the road");
  }
  const auto added = state.AddRoadArea({good});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const std::string with_area = state.Save().value;
  for (const Case& item : cases) {
    RoadArea area = good;
    area.id = added.value;
    item.spoil(area);
    ROAD_CONTRACT_EXPECT(!state.EditRoadArea({area}).ok, std::string(item.name) + " was accepted as an edit");
    ROAD_CONTRACT_EXPECT(state.Save().value == with_area, std::string(item.name) + " changed the area");
  }
  RoadArea second = good;
  for (AreaPoint& point : second.outline.points) point.position.y -= 200.0;
  second.islands.clear();
  ROAD_CONTRACT_EXPECT(!state.AddRoadArea({second}).ok, "one road opens into two areas");
  RoadArea unknown = good;
  unknown.id = 9999;
  ROAD_CONTRACT_EXPECT(!state.EditRoadArea({unknown}).ok && !state.RemoveRoadArea({9999}).ok,
                       "an area that is not there was edited");
  ROAD_CONTRACT_EXPECT(
      !state.AddSegmentConnectedTo({MakePath({MakeLine({35.0, -5.0}, {-30.0, -30.0})}), bare, end.value}).ok,
      "a road was joined to the mouth of an area");
  ROAD_CONTRACT_EXPECT(
      !state.SetSegmentStructure({{street}, lifted.value}).ok, "the road into an area was lifted onto a bridge");
  ROAD_CONTRACT_EXPECT(state.Save().value == with_area, "a refused road changed the area");
  return true;
}

bool an_area_outlives_its_roads(std::string& failure) {
  RoadState state{};
  const auto walkway = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = road_ending_at(state, walkway, {20.0, -80.0}, {20.0, -5.0}, true, 3.0);
  const auto second = road_ending_at(state, walkway, {50.0, 130.0}, {50.0, 55.0}, false, 4.0);
  ROAD_CONTRACT_EXPECT(first.ok && second.ok, first.error + second.error);
  RoadArea area{};
  area.outline = ring_of({{0.0, 0.0}, {70.0, 0.0}, {70.0, 50.0}, {0.0, 50.0}}, 6.0, walkway, RoadSide::kRight);
  area.outline.points[0].mouths = {first.value};
  area.outline.points[2].mouths = {second.value};
  area.islands = {ring_of({{24.0, 14.0}, {48.0, 14.0}, {48.0, 24.0}, {24.0, 24.0}}, 3.0, walkway, RoadSide::kRight)};
  const auto added = state.AddRoadArea({area});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const auto row = [&]() -> const RoadArea& { return *state.graph().areas.find(added.value); };
  const RoadArea drawn = row();
  const auto matches = [&](const std::string& edit) {
    const auto whole = generation::generate_road(state.graph());
    if (whole.ok && whole.value == state.derived()) return true;
    failure = edit + ": partial generation differs from the whole";
    return false;
  };
  const RoadSegmentId street = state.graph().segments.referring(first.value).front()->id;
  for (const auto& [to, elevation_m, fits] :
       {std::tuple{Vec2d{32.0, -8.0}, 3.5, true}, std::tuple{Vec2d{12.0, -20.0}, 2.0, true},
        std::tuple{Vec2d{20.0, 6.0}, 3.0, false}, std::tuple{Vec2d{69.0, -5.0}, 3.0, false}}) {
    const std::string before = state.Save().value;
    const auto moved = state.MoveNode({first.value, to, elevation_m});
    const std::string where = "the end at " + std::to_string(to.x) + ", " + std::to_string(to.y) + ": ";
    ROAD_CONTRACT_EXPECT(moved.ok == fits, where + (moved.ok ? "accepted" : moved.error));
    ROAD_CONTRACT_EXPECT(fits || state.Save().value == before, where + "a refused move changed the road");
    ROAD_CONTRACT_EXPECT(row() == drawn, where + "the area moved with its road");
    ROAD_CONTRACT_EXPECT(uncovered_places(state.derived(), {{0.0, 0.0}, {70.0, 0.0}, {70.0, 50.0}, {0.0, 50.0}}) == 0,
                         where + "the area is torn");
    ROAD_CONTRACT_EXPECT(matches(where), failure);
  }
  const auto split = state.SplitSegmentAtDistance({street, 30.0});
  ROAD_CONTRACT_EXPECT(split.ok && row() == drawn && matches("split"), "split: " + split.error + failure);

  RoadLayoutTemplate wider = *state.graph().layout_templates.find(walkway);
  for (RoadLayoutStrip& strip : wider.strips) strip.width_m *= 1.1;
  for (LaneBand& lane : wider.lane_bands) {
    lane.lateral_start_m *= 1.1;
    lane.lateral_end_m *= 1.1;
  }
  wider.alignment_offset_from_left_m *= 1.1;
  const SharedList<Mesh> narrow = state.derived().area_meshes;
  const auto edited = state.EditRoadLayoutTemplate({wider});
  ROAD_CONTRACT_EXPECT(edited.ok && !(narrow == state.derived().area_meshes) && matches("layout"),
                       "layout: " + edited.error + failure);

  const RoadSegmentId last = state.graph().segments.referring(first.value).front()->id;
  ROAD_CONTRACT_EXPECT(state.DeleteSegment({last}).ok, "the first road was not deleted");
  ROAD_CONTRACT_EXPECT(row().outline.points[0].mouths.empty() && row().outline.points[2].mouths.size() == 1 &&
                           matches("first road gone"),
                       "the mouth of the deleted road is left");
  ROAD_CONTRACT_EXPECT(state.derived().areas.front().plane.gradient == (Vec2d{}), "one road leaves the area aslant");
  ROAD_CONTRACT_EXPECT(state.DeleteSegment({state.graph().segments.referring(second.value).front()->id}).ok,
                       "the second road was not deleted");
  ROAD_CONTRACT_EXPECT(row().outline.points[2].mouths.empty() && row().elevation_m == 4.0 &&
                           state.derived().areas.front().plane.origin.z == 4.0 && matches("second road gone"),
                       "the area did not stay at the height of its last road");
  ROAD_CONTRACT_EXPECT(state.RemoveRoadArea({added.value}).ok && state.derived().area_meshes.empty() &&
                           state.derived().areas.empty() && matches("area gone"),
                       "the area is left after its removal");

  std::string text = RoadState{}.Save().value;
  const std::string key = "area.count=0\n";
  const std::size_t at = text.find("\n" + key);
  ROAD_CONTRACT_EXPECT(at != std::string::npos, "the archive has no table of areas");
  ROAD_CONTRACT_EXPECT(RoadState::Load(text.erase(at + 1, key.size())).ok, "a road saved before areas does not open");
  return true;
}

bool vehicles_stand_along_an_area(std::string& failure) {
  const std::vector<Vec2d> corners{{0.0, 0.0}, {80.0, 0.0}, {80.0, 50.0}, {0.0, 50.0}};
  const std::vector<Vec2d> island{{15.0, 18.0}, {65.0, 18.0}, {65.0, 30.0}, {15.0, 30.0}};
  for (const AreaBayKind kind : {AreaBayKind::kParallel, AreaBayKind::kAngled, AreaBayKind::kSawtooth}) {
    for (const bool on_island : {true, false}) {
      for (const bool reversed : {true, false}) {
        for (const bool clockwise : {true, false}) {
          if (kind == AreaBayKind::kSawtooth && !on_island) continue;
          const std::string where = "kind " + std::to_string(static_cast<int>(kind)) +
                                    (on_island ? ", on an island" : ", on the outline") +
                                    (reversed ? ", reversed" : "") + (clockwise ? ", clockwise: " : ": ");
          RoadState state{};
          const auto walkway = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
          RoadArea area{};
          area.outline = ring_of(corners, 6.0, walkway, RoadSide::kLeft);
          // Rounder than nothing at the foot of the kerb, and square behind it.
          area.islands = {ring_of(island, 0.1, walkway, RoadSide::kLeft)};
          const double angle_rad =
              kind == AreaBayKind::kParallel ? 0.0 : kind == AreaBayKind::kAngled ? 0.6 : 0.2;
          const AreaBays bays{kind, 3, on_island ? 3.0 : 10.0, 12.0, 3.25, angle_rad,
                              reversed, builtin_marking_styles::kWhiteSolid, {0.15}};
          (on_island ? area.islands[0] : area.outline).points[0].bays = bays;
          const auto straight = state.AddRoadArea({area});
          ROAD_CONTRACT_EXPECT(straight.ok, where + straight.error);
          const DerivedRoad drawn = state.derived();
          if (clockwise) {
            // The same area told the other way round.
            RoadArea told = area;
            told.id = straight.value;
            for (AreaRing* ring : {&told.outline, &told.islands[0]}) {
              const std::vector<AreaPoint> before = ring->points;
              const std::size_t count = before.size();
              for (std::size_t index = 0; index < count; ++index) {
                ring->points[index] = before[count - 1 - index];
                ring->points[index].bays = before[(2 * count - 2 - index) % count].bays;
                AreaBays& turned = ring->points[index].bays;
                if (turned.kind == AreaBayKind::kNone) continue;
                const double edge_m = on_island ? 50.0 : 80.0;
                turned.start_m = edge_m - turned.start_m - internal::bays_length_m(turned);
                turned.reversed = !turned.reversed;
              }
            }
            ROAD_CONTRACT_EXPECT(state.EditRoadArea({told}).ok, where + "the area was refused the other way round");
            ROAD_CONTRACT_EXPECT(state.derived().markings.size() == drawn.markings.size(), where + "bays were lost");
          }
          ROAD_CONTRACT_EXPECT(uncovered_places(state.derived(), corners) == 0, where + "the area is torn");
          ROAD_CONTRACT_EXPECT(tears(state.derived(), {40.0, 25.0}, 60.0).empty(), where + "the surface is torn");
          const std::size_t lines = kind == AreaBayKind::kParallel ? 5 : kind == AreaBayKind::kAngled ? 4 : 9;
          ROAD_CONTRACT_EXPECT(state.derived().markings.size() == lines,
                               where + std::to_string(state.derived().markings.size()) + " lines");
          // A shape laid along a kerb leaves out what takes up no length.
          for (const Mesh& mesh : state.derived().area_meshes) {
            for (const ProfileRun& run : mesh.runs) {
              for (std::size_t row = 1; row < run.along_m.size(); ++row) {
                for (std::size_t line = 0; line < run.points_per_row; ++line) {
                  const Vec3d& a = run.points[(row - 1) * run.points_per_row + line];
                  const Vec3d& b = run.points[row * run.points_per_row + line];
                  ROAD_CONTRACT_EXPECT(std::hypot(b.x - a.x, b.y - a.y) < 1e-3 ||
                                           run.along_m[row] - run.along_m[row - 1] > 1e-6,
                                       where + "a kerb turns on the spot");
                }
              }
            }
          }
          const auto loaded = RoadState::Load(state.Save().value);
          ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.graph() == state.graph() &&
                                   loaded.value.derived() == state.derived(),
                               where + "the bays do not come back from the archive: " + loaded.error);
          // Each line lies on the carriageway, and none on a kerb or a walkway.
          for (const DerivedMarking& line : state.derived().markings) {
            for (const double t : {0.1, 0.5, 0.9}) {
              const Vec2d at{line.points[0].x + (line.points[1].x - line.points[0].x) * t,
                             line.points[0].y + (line.points[1].y - line.points[0].y) * t};
              bool paved = false;
              for (const Mesh& mesh : state.derived().area_meshes) {
                if (!(mesh.style == RenderStyleFromSurface(builtin_surface_styles::kAsphalt))) continue;
                for (std::size_t index = 0; !paved && index + 2 < mesh.indices.size(); index += 3) {
                  const Vec3d& a = mesh.vertices[mesh.indices[index]];
                  const Vec3d& b = mesh.vertices[mesh.indices[index + 1]];
                  const Vec3d& c = mesh.vertices[mesh.indices[index + 2]];
                  const auto side = [&at](const Vec3d& from, const Vec3d& to) {
                    return (to.x - from.x) * (at.y - from.y) - (to.y - from.y) * (at.x - from.x);
                  };
                  paved = side(a, b) >= -1e-6 && side(b, c) >= -1e-6 && side(c, a) >= -1e-6;
                }
              }
              ROAD_CONTRACT_EXPECT(paved, where + "a line is painted off the carriageway at " + std::to_string(at.x) +
                                              ", " + std::to_string(at.y));
            }
          }
        }
      }
    }
  }
  return true;
}

bool a_lane_opens_onto_a_street_through_square_corners(std::string& failure) {
  struct Case {
    const char* name;
    double side_width_m;
    bool side_has_walkway;
    bool square;
  };
  for (const Case& item : {Case{"lane", 4.0, false, true}, Case{"wider street", 7.0, false, false},
                           Case{"street with walkways", 0.0, true, false}}) {
    for (const bool reversed : {false, true}) {
      const std::string where = std::string(item.name) + (reversed ? ", drawn in: " : ", drawn out: ");
      RoadState state{};
      const auto main = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
      const auto side = road_fixture::AddLayout(state, item.side_has_walkway
                                                           ? road_fixture::BidirectionalLayout(0)
                                                           : road_fixture::LocalStreetLayout(0, item.side_width_m));
      AddSegmentRequest request{MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), main};
      request.corner_radius_m = 6.0;
      const auto base = state.AddSegment(request);
      const auto branch = state.AddSegmentConnectedToSegment(
          {reversed ? MakePath({MakeLine({0.0, 50.0}, {0.0, 0.0})}) : MakePath({MakeLine({0.0, 0.0}, {0.0, 50.0})}),
           side, base.value, 60.0, reversed ? EndpointRole::kEnd : EndpointRole::kStart, 6.0});
      ROAD_CONTRACT_EXPECT(base.ok && branch.ok, where + base.error + branch.error);
      int corners = 0;
      for (const ResolvedConnection& connection : state.derived().connections) {
        for (const ResolvedJunctionCorner& corner : connection.junction_corners) {
          if (!corner.holds_a_site) continue;
          ++corners;
          ROAD_CONTRACT_EXPECT((corner.cut_m == 0.0) == item.square,
                               where + "the site is cut by " + std::to_string(corner.cut_m) + " m");
          const auto asked = state.SetCornerCut({corner.first_approach, CornerCut::kCut});
          ROAD_CONTRACT_EXPECT(asked.ok, where + asked.error);
          break;
        }
      }
      ROAD_CONTRACT_EXPECT(corners > 0, where + "no corner was checked");
      const bool cut = std::ranges::any_of(state.derived().connections, [](const ResolvedConnection& connection) {
        return std::ranges::any_of(connection.junction_corners,
                                   [](const ResolvedJunctionCorner& corner) { return corner.cut_m >= 2.0 - 1e-6; });
      });
      ROAD_CONTRACT_EXPECT(cut, where + "a corner that is asked to be cut is not");
    }
  }
  return true;
}

bool a_road_may_bend_where_others_cross_it(std::string& failure) {
  for (const bool shouldered : {false, true}) {
    for (const bool both : {false, true}) {
      for (const double bend_m : {-3.0, -1.5, -0.7, -0.2, 0.2, 0.7, 1.5, 3.0}) {
        for (const double along_m : {-1.5, 0.0, 1.5}) {
          RoadState state{};
          const auto main = road_fixture::AddLayout(state, shouldered ? road_fixture::ShoulderedLayout(0)
                                                                      : road_fixture::MedianLayout(0));
          const auto side = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
          const auto first = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})}), main});
          const RoadNodeId node = state.graph().segments.find(first.value)->node_b;
          const auto beyond = state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), main, node});
          const auto left = state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {2.0, -50.0})}), side, node});
          ROAD_CONTRACT_EXPECT(beyond.ok && left.ok, beyond.error + left.error);
          if (both)
            ROAD_CONTRACT_EXPECT(state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {-2.0, 50.0})}), side, node}).ok,
                                 "the road could not be crossed");
          const auto moved = state.MoveNode({node, {along_m, bend_m}});
          ROAD_CONTRACT_EXPECT(moved.ok, std::string(shouldered ? "shouldered" : "divided") + (both ? " crossing" : " fork") +
                                             " moved by " + std::to_string(along_m) + ", " + std::to_string(bend_m) + ": " + moved.error);
        }
      }
    }
  }
  return true;
}

// The sites beside the road stay where they are, and the lane gives back what
// it took.
bool a_turning_lane_comes_out_of_the_median(std::string& failure) {
  int taken = 0;
  for (const double median_m : {5.0, 3.5}) {
    for (const auto direction : {LaneTravelDirection::kAlongSegment, LaneTravelDirection::kAgainstSegment}) {
      for (const RoadSide side : {RoadSide::kLeft, RoadSide::kRight}) {
        const bool inward = (direction == LaneTravelDirection::kAlongSegment) == (side == RoadSide::kRight);
        const bool narrows = inward && median_m > 4.0;
        const std::string where = "median " + std::to_string(median_m) + (inward ? ", beside it: " : ", outside: ");
        RoadState state{};
        RoadLayoutTemplate section = road_fixture::MedianLayout(0);
        for (RoadLayoutStrip& strip : section.strips)
          if (strip.function == StripFunction::kMedian) strip.width_m = median_m;
        section.alignment_offset_from_left_m = road_fixture::CentredAlignmentOffset(section);
        const auto id = road_fixture::AddLayout(state, section);
        const auto first = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), id});
        ROAD_CONTRACT_EXPECT(first.ok, where + first.error);
        const RoadCorridorId corridor = FindCorridorForSegment(state.graph(), first.value)->id;
        const auto second = state.ExtendCorridorFromEnd(
            {corridor, state.graph().segments.find(first.value)->node_b, MakePath({MakeLine({100.0, 0.0}, {200.0, 0.0})}), id});
        ROAD_CONTRACT_EXPECT(second.ok, where + second.error);
        const auto width_at = [&](RoadSegmentId segment, bool at_end) {
          const DerivedSegment& derived = *FindDerivedSegment(state.derived(), segment);
          const auto& ends = (at_end ? derived.sections.back() : derived.sections.front()).boundaries;
          return ends.back().lateral_m - ends.front().lateral_m;
        };
        const double before_m = width_at(first.value, false);
        const auto added = state.AddLane({corridor, direction, side, {first.value, 0.3}, {first.value, 0.6}, 3.0});
        ROAD_CONTRACT_EXPECT(added.ok, where + added.error);
        const double wider_m = narrows ? 0.0 : 3.0;
        ROAD_CONTRACT_EXPECT(std::abs(width_at(first.value, true) - before_m - wider_m) < 1e-9,
                             where + "the road went from " + std::to_string(before_m) + " to " +
                                 std::to_string(width_at(first.value, true)) + " m");
        taken += narrows;
        const auto torn = tears(state.derived(), {100.0, 0.0}, 90.0);
        ROAD_CONTRACT_EXPECT(torn.empty(), where + "torn beside the new lane");
        const auto ended = state.EndLane({corridor, direction, side, {second.value, 0.3}, {second.value, 0.6}});
        ROAD_CONTRACT_EXPECT(ended.ok, where + ended.error);
        ROAD_CONTRACT_EXPECT(std::abs(width_at(second.value, true) - before_m) < 1e-9 &&
                                 state.graph().corridors.find(corridor)->layout_template_id == id,
                             where + "the road did not go back to what it was");
        const auto whole = generation::generate_road(state.graph());
        ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), where + "partial generation differs from the whole");
      }
    }
  }
  ROAD_CONTRACT_EXPECT(taken == 2, "no lane was taken out of a median");
  return true;
}

// The same operations a hand uses, so nothing may tell the two apart after.
// A rectangle from its first corner, along `heading`.
std::vector<Vec2d> area_of(Vec2d corner, double heading, double length_m, double depth_m) {
  const Vec2d along{std::cos(heading) * length_m, std::sin(heading) * length_m};
  const Vec2d up{-std::sin(heading) * depth_m, std::cos(heading) * depth_m};
  return {corner, {corner.x + along.x, corner.y + along.y}, {corner.x + along.x + up.x, corner.y + along.y + up.y},
          {corner.x + up.x, corner.y + up.y}};
}

bool planned_streets_are_drawn_as_by_hand(std::string& failure) {
  std::vector<std::string> drawings{};
  for (const std::uint64_t seed : {1u, 2u, 3u, 4u}) {
    for (const double heading : {seed % 2 == 0 ? 0.7 : 0.0}) {
      const std::string where = "seed " + std::to_string(seed) + ", heading " + std::to_string(heading) + ": ";
      RoadState state{};
      const auto wide = road_fixture::AddLayout(state, road_fixture::MedianLayout(0));
      const auto middle = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
      const auto narrow = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
      const auto broad = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0, 6.0));
      StreetPlanRequest request{};
      request.outline = area_of({30.0, -20.0}, heading, 420.0, 260.0);
      request.ranks = {{400.0, 300.0, {{wide, 6.0, 1.0}}},
                       {200.0, 130.0, {{middle, 5.0, 1.0}}},
                       {90.0, 36.0, {{narrow, 3.0, 2.0}, {broad, 3.0, 1.0}}}};
      request.seed = seed;
      const auto plan = PlanStreets(request);
      ROAD_CONTRACT_EXPECT(plan.ok, where + plan.error);
      ROAD_CONTRACT_EXPECT(plan.value.streets.size() > 12, where + "only " + std::to_string(plan.value.streets.size()) + " streets");
      const LaidStreets laid = LayStreets(state, plan.value.streets);
      ROAD_CONTRACT_EXPECT(laid.refused.empty() && laid.laid == plan.value.streets.size(),
                           where + std::to_string(laid.refused.size()) + " of " + std::to_string(plan.value.streets.size()) +
                               " refused: " + laid.refused.front().why);
      std::map<RoadNodeId, int> met{};
      for (const RoadSegment& segment : state.graph().segments) {
        ++met[segment.node_a];
        ++met[segment.node_b];
      }
      int crossings = 0;
      int sides = 0;
      for (const auto& [node, roads] : met) {
        const Vec2d at = state.graph().nodes.find(node)->position;
        ROAD_CONTRACT_EXPECT(roads > 1, where + "a street ends loose at " + std::to_string(at.x) + ", " + std::to_string(at.y));
        crossings += roads == 4;
        sides += roads == 3;
      }
      ROAD_CONTRACT_EXPECT(crossings > 0 && sides > crossings / 2, where + std::to_string(crossings) + " crossings and " +
                                                                      std::to_string(sides) + " side streets");
      const auto whole = generation::generate_road(state.graph());
      ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), where + "partial generation differs from the whole");
      const auto saved = state.Save();
      const auto loaded = RoadState::Load(saved.value);
      ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.derived() == state.derived(), where + "the streets were not saved");
      drawings.push_back(saved.value);
      const auto again = PlanStreets(request);
      for (std::size_t index = 0; index < plan.value.streets.size(); ++index)
        ROAD_CONTRACT_EXPECT(again.value.streets[index].start.x == plan.value.streets[index].start.x &&
                                 again.value.streets[index].end.y == plan.value.streets[index].end.y,
                             where + "the plan changes from one time to the next");
      int moved = 0;
      int asked = 0;
      for (const auto& [node, roads] : met) {
        if (++asked > 12) break;
        const Vec2d at = state.graph().nodes.find(node)->position;
        moved += state.MoveNode({node, {at.x + 1.5, at.y - 1.0}}).ok;
      }
      ROAD_CONTRACT_EXPECT(moved >= 10, where + "only " + std::to_string(moved) + " junctions can be moved");
    }
  }
  std::ranges::sort(drawings);
  ROAD_CONTRACT_EXPECT(std::ranges::adjacent_find(drawings) == drawings.end(), "two seeds drew the same streets");
  StreetPlanRequest nothing{};
  ROAD_CONTRACT_EXPECT(!PlanStreets(nothing).ok, "streets were planned over no ground");
  return true;
}

bool streets_fill_an_area_of_any_convex_shape(std::string& failure) {
  const std::vector<std::vector<Vec2d>> outlines{
      {{0.0, 0.0}, {260.0, -40.0}, {330.0, 90.0}, {210.0, 230.0}, {30.0, 190.0}},
      {{0.0, 0.0}, {300.0, 0.0}, {140.0, 240.0}},
      {{0.0, 0.0}, {180.0, -60.0}, {320.0, 10.0}, {340.0, 150.0}, {190.0, 240.0}, {20.0, 160.0}}};
  for (std::size_t shape = 0; shape < outlines.size(); ++shape) {
    for (std::uint64_t seed = 1; seed <= 6; ++seed) {
      const std::string where = "shape " + std::to_string(shape) + ", seed " + std::to_string(seed) + ": ";
      RoadState state{};
      const auto middle = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
      const auto narrow = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
      StreetPlanRequest request{};
      request.outline = outlines[shape];
      request.beyond_m = 40.0;
      request.ranks = {{190.0, 130.0, {{middle, 5.0, 1.0}}, 0.2, 0.12}};
      request.quarters = {{1.0, {{80.0, 34.0, {{narrow, 3.0, 1.0}}, 0.12, 0.25,
                                  {{StreetForm::kCurved, 2.0}, {StreetForm::kTurned, 1.0}, {StreetForm::kBlind, 1.0}}}}}};
      request.seed = seed;
      const auto plan = PlanStreets(request);
      ROAD_CONTRACT_EXPECT(plan.ok, where + plan.error);
      const LaidStreets laid = LayStreets(state, plan.value.streets);
      const auto kept = [&](const auto& refused) {
        return std::to_string(refused.size()) + " of " + std::to_string(plan.value.streets.size()) + " refused, near " +
               std::to_string(refused.front().street.start.x) + ", " + std::to_string(refused.front().street.start.y) + ": " +
               refused.front().why;
      };
      ROAD_CONTRACT_EXPECT(laid.refused.empty(), where + kept(laid.refused));
      double most_m = 0.0;
      for (const RoadNode& node : state.graph().nodes) {
        double out_m = -1e9;
        for (std::size_t at = 0; at < request.outline.size(); ++at) {
          const Vec2d a = request.outline[at];
          const Vec2d b = request.outline[(at + 1) % request.outline.size()];
          out_m = std::max(out_m, -((b.x - a.x) * (node.position.y - a.y) - (b.y - a.y) * (node.position.x - a.x)) /
                                      std::hypot(b.x - a.x, b.y - a.y));
        }
        most_m = std::max(most_m, out_m);
      }
      ROAD_CONTRACT_EXPECT(most_m > 20.0 && most_m < 40.5, where + "streets reach " + std::to_string(most_m) + " m out");
      ROAD_CONTRACT_EXPECT(generation::generate_road(state.graph()).value == state.derived(),
                           where + "partial generation differs from the whole");
    }
  }
  StreetPlanRequest request{};
  request.ranks = {{80.0, 34.0, {{1, 3.0, 1.0}}}};
  const std::vector<std::pair<const char*, std::vector<Vec2d>>> wrong{
      {"a line", {{0.0, 0.0}, {200.0, 0.0}}},
      {"a clockwise area", {{0.0, 0.0}, {0.0, 200.0}, {200.0, 200.0}, {200.0, 0.0}}},
      {"an area with a corner that turns in", {{0.0, 0.0}, {200.0, 0.0}, {200.0, 200.0}, {100.0, 60.0}, {0.0, 200.0}}},
      {"a star", {{0.0, 100.0}, {190.0, 162.0}, {73.0, 0.0}, {73.0, 200.0}, {190.0, 38.0}}},
      {"a sliver", {{0.0, 0.0}, {200.0, 0.0}, {200.0, 29.0}, {0.0, 29.0}}}};
  for (const auto& [name, outline] : wrong) {
    request.outline = outline;
    ROAD_CONTRACT_EXPECT(!PlanStreets(request).ok, std::string("streets were planned over ") + name);
  }
  return true;
}

bool a_lane_turns_a_corner_without_a_curve(std::string& failure) {
  const auto turn = [](const RoadLayoutTemplate& first, const RoadLayoutTemplate& second, double turn_deg) {
    RoadState state{};
    const auto a = road_fixture::AddLayout(state, first);
    const auto b = road_fixture::AddLayout(state, second);
    AddSegmentRequest into{};
    into.alignment = MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})});
    into.layout_template = a;
    into.corner_radius_m = 3.0;
    const auto added = state.AddSegment(into);
    const double heading = turn_deg * std::numbers::pi / 180.0;
    AddSegmentConnectedToRequest out{};
    out.start_node = state.graph().segments.find(added.value)->node_b;
    out.alignment = MakePath({MakeLine({0.0, 0.0}, {40.0 * std::cos(heading), 40.0 * std::sin(heading)})});
    out.layout_template = b;
    out.corner_radius_m = 3.0;
    const auto joined = state.AddSegmentConnectedTo(out);
    return std::pair{std::move(state), joined.ok ? std::string{} : joined.error};
  };
  // Points between the ends of a line where it changes direction.
  const auto folds = [](const std::vector<Vec3d>& points) {
    int count = 0;
    for (std::size_t at = 1; at + 1 < points.size(); ++at) {
      const Vec2d in{points[at].x - points[at - 1].x, points[at].y - points[at - 1].y};
      const Vec2d out{points[at + 1].x - points[at].x, points[at + 1].y - points[at].y};
      count += std::abs(std::atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y)) > 1e-6;
    }
    return count;
  };
  const RoadLayoutTemplate lane = road_fixture::LocalStreetLayout(0, 3.0);
  const RoadLayoutTemplate street = road_fixture::LocalStreetLayout(0);
  for (const double turn_deg : {-120.0, -90.0, -45.0, 30.0, 60.0, 90.0, 115.0}) {
    for (const auto& [name, second] : {std::pair{"itself", lane}, std::pair{"a wider one", street}}) {
      const std::string where = "a lane into " + std::string(name) + " by " + std::to_string(turn_deg) + ": ";
      const auto [state, refused] = turn(lane, second, turn_deg);
      ROAD_CONTRACT_EXPECT(refused.empty(), where + refused);
      const auto& lines = state.derived().connections;
      const auto corner = std::ranges::find(lines, NodeConnectionKind::kCorner, &ResolvedConnection::kind);
      ROAD_CONTRACT_EXPECT(corner != lines.end(), where + "no corner");
      for (const auto& line : corner->connection_geometry.boundary_curves)
        ROAD_CONTRACT_EXPECT(folds(line.points) == 1, where + std::to_string(folds(line.points)) + " folds in a line");
      for (const Mesh& mesh : state.derived().connection_meshes) {
        for (std::size_t at = 0; at < mesh.indices.size(); at += 3) {
          const Vec3d& a = mesh.vertices[mesh.indices[at]];
          const Vec3d& b = mesh.vertices[mesh.indices[at + 1]];
          const Vec3d& c = mesh.vertices[mesh.indices[at + 2]];
          ROAD_CONTRACT_EXPECT((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > -1e-3, where + "a face is turned over");
        }
      }
      ROAD_CONTRACT_EXPECT(tears(state.derived(), {0.0, 0.0}, 12.0).empty(), where + "the surface is torn");
      ROAD_CONTRACT_EXPECT(generation::generate_road(state.graph()).value == state.derived(), where + "partial generation differs");
    }
  }
  const std::vector<std::tuple<std::string, RoadLayoutTemplate, double>> curved{
      {"a road with two lanes", road_fixture::BidirectionalLayout(0), 90.0},
      {"a lane nearly straight on", lane, 15.0},
      {"a lane turned back", lane, 135.0}};
  for (const auto& [name, layout, turn_deg] : curved) {
    const auto [state, refused] = turn(layout, layout, turn_deg);
    ROAD_CONTRACT_EXPECT(refused.empty(), name + ": " + refused);
    for (const auto& connection : state.derived().connections) {
      for (const auto& line : connection.connection_geometry.boundary_curves)
        ROAD_CONTRACT_EXPECT(folds(line.points) > 1, name + " turns without a curve");
    }
  }
  return true;
}

bool streets_turn_inside_the_blocks_they_part(std::string& failure) {
  constexpr double kMostBlindM = 35.0;
  constexpr double kSquareRad = 0.35;
  const std::vector<std::pair<std::string, StreetForm>> forms{
      {"straight", StreetForm::kStraight}, {"curved", StreetForm::kCurved}, {"crooked", StreetForm::kCrooked}, {"stepped", StreetForm::kStepped},
      {"turned", StreetForm::kTurned},     {"looped", StreetForm::kLooped},   {"blind", StreetForm::kBlind}};
  for (const auto& [name, form] : forms) {
    int bends = 0;
    int square = 0;
    int blind = 0;
    for (const std::uint64_t seed : {1u, 2u, 3u}) {
      const double heading = seed == 2 ? 0.7 : 0.0;
      const std::string where = name + ", seed " + std::to_string(seed) + ": ";
      RoadState state{};
      const auto middle = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
      const auto narrow = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
      const auto lane = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0, 3.0));
      StreetPlanRequest request{};
      request.outline = area_of({30.0, -20.0}, heading, 260.0, 180.0);
      request.ranks = {{130.0, 90.0, {{middle, 5.0, 1.0}}}};
      request.quarters = {{1.0, {{90.0, 36.0, {{narrow, 3.0, 1.0}}, 0.06, 0.1, {{form, 1.0, {{lane, 2.0, 1.0}}}}}}}};
      request.seed = seed;
      const auto plan = PlanStreets(request);
      ROAD_CONTRACT_EXPECT(plan.ok, where + plan.error);
      const LaidStreets laid = LayStreets(state, plan.value.streets);
      ROAD_CONTRACT_EXPECT(laid.refused.empty(), where + std::to_string(laid.refused.size()) + " of " +
                                                     std::to_string(plan.value.streets.size()) +
                                                     " refused: " + laid.refused.front().why);
      ROAD_CONTRACT_EXPECT(std::ranges::any_of(state.graph().segments, [&](const RoadSegment& segment) {
                             return segment.layout_template == lane;
                           }), where + "no street has the section of its form");
      std::map<RoadNodeId, std::vector<Vec2d>> ways{};
      for (const RoadSegment& segment : state.graph().segments) {
        const Vec2d a = state.graph().nodes.find(segment.node_a)->position;
        const Vec2d b = state.graph().nodes.find(segment.node_b)->position;
        const double length_m = std::hypot(b.x - a.x, b.y - a.y);
        ways[segment.node_a].push_back({(b.x - a.x) / length_m, (b.y - a.y) / length_m});
        ways[segment.node_b].push_back({(a.x - b.x) / length_m, (a.y - b.y) / length_m});
        if (form == StreetForm::kBlind && segment.layout_template == lane)
          ROAD_CONTRACT_EXPECT(length_m <= kMostBlindM + 1e-6, where + "a blind street is too long");
      }
      const auto corner_of_the_area = [&](RoadNodeId node) {
        const Vec2d at = state.graph().nodes.find(node)->position;
        return std::ranges::any_of(request.outline, [&](Vec2d corner) { return std::hypot(corner.x - at.x, corner.y - at.y) < 1.0; });
      };
      for (const auto& [node, out] : ways) {
        blind += out.size() == 1;
        if (out.size() != 2 || corner_of_the_area(node)) continue;
        ++bends;
        const double turn = std::acos(std::clamp(-(out[0].x * out[1].x + out[0].y * out[1].y), -1.0, 1.0));
        square += std::abs(turn - std::numbers::pi / 2.0) < kSquareRad;
      }
      ROAD_CONTRACT_EXPECT(generation::generate_road(state.graph()).value == state.derived(),
                           where + "partial generation differs from the whole");
    }
    const std::string counted = name + ": " + std::to_string(bends) + " bends, " + std::to_string(square) +
                                " of them square, and " + std::to_string(blind) + " blind ends";
    const bool turns_square = form == StreetForm::kStepped || form == StreetForm::kTurned || form == StreetForm::kLooped;
    ROAD_CONTRACT_EXPECT((bends > 0) == (turns_square || form == StreetForm::kCrooked), counted);
    ROAD_CONTRACT_EXPECT(square == (turns_square ? bends : 0), counted);
    ROAD_CONTRACT_EXPECT((blind > 0) == (form == StreetForm::kBlind), counted);
  }
  {
    StreetPlanRequest request{};
    request.outline = area_of({0.0, 0.0}, 0.0, 420.0, 300.0);
    const StreetRank wide{140.0, 100.0, {{1, 5.0, 1.0}}};
    const StreetRank old{80.0, 34.0, {{2, 2.0, 1.0}}, 0.12, 0.25};
    const StreetRank recent{100.0, 40.0, {{3, 3.0, 1.0}}};
    request.ranks = {wide};
    request.quarters = {{1.0, {old}}, {2.0, {recent}}, {0.0, {old}}};
    const auto plan = PlanStreets(request);
    ROAD_CONTRACT_EXPECT(plan.ok, plan.error);
    std::vector<int> dealt(request.quarters.size());
    double area_m2 = 0.0;
    for (const PlannedQuarter& quarter : plan.value.quarters) {
      ++dealt[quarter.kind];
      for (std::size_t index = 0; index < quarter.outline.size(); ++index) {
        const Vec2d a = quarter.outline[index];
        const Vec2d b = quarter.outline[(index + 1) % quarter.outline.size()];
        area_m2 += (a.x * b.y - a.y * b.x) * 0.5;
      }
    }
    ROAD_CONTRACT_EXPECT(plan.value.quarters.size() == 9 && dealt[0] >= 2 && dealt[1] > dealt[0] && dealt[2] == 0,
                         "quarters are not dealt by their shares: " + std::to_string(dealt[0]) + ", " +
                             std::to_string(dealt[1]) + ", " + std::to_string(dealt[2]));
    ROAD_CONTRACT_EXPECT(std::abs(area_m2 - 420.0 * 300.0) < 1e-3, "quarters leave ground between them");
    request.ranks = {{190.0, 130.0, {{1, 5.0, 1.0}}, 0.2, 0.12}};
    request.quarters = {{1.0, {{105.0, 35.0, {{3, 3.0, 1.0}}, 0.0, 0.06}}}};
    const std::vector<std::vector<Vec2d>> outlines{
        area_of({0.0, 0.0}, 0.0, 330.0, 230.0),
        {{-40.0, -135.0}, {120.0, -115.0}, {185.0, -10.0}, {130.0, 110.0}, {-60.0, 135.0}, {-175.0, -70.0}}};
    for (std::uint64_t run = 0; run < 120; ++run) {
      request.outline = outlines[run % 2];
      request.seed = run / 2 + 1;
      const auto regular = PlanStreets(request);
      for (const PlannedQuarter& quarter : regular.value.quarters) {
        double size_m2 = 0.0;
        for (std::size_t index = 0; index < quarter.outline.size(); ++index) {
          const Vec2d a = quarter.outline[index];
          const Vec2d b = quarter.outline[(index + 1) % quarter.outline.size()];
          size_m2 += (a.x * b.y - a.y * b.x) * 0.5;
        }
        // A corner of the area may hold no more than one block and a half.
        if (size_m2 < 1.5 * 105.0 * 35.0) continue;
        const bool parted = std::ranges::any_of(regular.value.streets, [&](const PlannedStreet& street) {
          const Vec2d middle{(street.start.x + street.end.x) * 0.5, (street.start.y + street.end.y) * 0.5};
          for (std::size_t index = 0; index < quarter.outline.size(); ++index) {
            const Vec2d a = quarter.outline[index];
            const Vec2d b = quarter.outline[(index + 1) % quarter.outline.size()];
            if ((b.x - a.x) * (middle.y - a.y) - (b.y - a.y) * (middle.x - a.x) < 1.0) return false;
          }
          return true;
        });
        ROAD_CONTRACT_EXPECT(parted, "a quarter of outline " + std::to_string(run % 2) + " was left whole with seed " +
                                         std::to_string(request.seed) + ": " + std::to_string(size_m2) + " m2");
      }
    }
    request.quarters = {{0.0, {old}}};
    ROAD_CONTRACT_EXPECT(!PlanStreets(request).ok, "streets were planned with no share for any quarter");
  }
  return true;
}

// Its islands go round with it.
bool a_divided_road_turns_a_corner(std::string& failure) {
  for (const double degrees : {0.0, 15.0, 45.0, 90.0, 120.0}) {
    for (const double way : {1.0, -1.0}) {
      for (const bool toward : {false, true}) {
        for (const double rise_m : {0.0, 2.0}) {
          for (const bool alike : {true, false}) {
            const std::string where = std::to_string(way * degrees) + " deg" + (toward ? ", toward" : ", along") + ", rise " +
                                      std::to_string(rise_m) + (alike ? "" : ", onto a plain road") + ": ";
            RoadState state{};
            const auto divided = road_fixture::AddLayout(state, road_fixture::MedianLayout(0));
            const auto onward = alike ? divided : road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
            const auto first = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {0.0, 0.0})}), divided});
            ROAD_CONTRACT_EXPECT(first.ok, where + first.error);
            const RoadNodeId node = state.graph().segments.find(first.value)->node_b;
            const double turn = way * degrees * std::numbers::pi / 180.0;
            const Vec2d end{60.0 * std::cos(turn), 60.0 * std::sin(turn)};
            const auto second = toward ? state.AddSegmentConnectedTo({MakePath({MakeLine(end, {0.0, 0.0})}), onward, node,
                                                                      EndpointRole::kEnd})
                                       : state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, end)}), onward, node});
            ROAD_CONTRACT_EXPECT(second.ok, where + second.error);
            if (rise_m != 0.0) {
              const RoadSegment& moved = *state.graph().segments.find(second.value);
              const auto raised = state.MoveNode({toward ? moved.node_a : moved.node_b, end, rise_m});
              ROAD_CONTRACT_EXPECT(raised.ok, where + raised.error);
            }
            auto torn = tears(state.derived(), {0.0, 0.0}, 40.0);
            const auto open = open_edges(state.derived());
            const DerivedIsland& ends = FindDerivedSegment(state.derived(), first.value)->islands.front();
            std::erase_if(torn, [&](const Vec3d& at) {
              const double past_m = at.x + 60.0 - ends.to_m;
              // The round tip stands on the road instead of parting it.
              if (!alike && past_m > -1e-3 && past_m < 1.0 + 1e-3 && std::abs(at.y) < 1.0 + 1e-3) return true;
              // Nothing parts where two edges lie on each other, however each is divided.
              return std::ranges::count_if(open, [&at](const auto& edge) {
                       const auto& [a, b] = edge;
                       const Vec3d along{b.x - a.x, b.y - a.y, b.z - a.z};
                       const double length2 = along.x * along.x + along.y * along.y + along.z * along.z;
                       const double t = std::clamp(((at.x - a.x) * along.x + (at.y - a.y) * along.y + (at.z - a.z) * along.z) /
                                                       length2, 0.0, 1.0);
                       return std::hypot(at.x - a.x - along.x * t, at.y - a.y - along.y * t, at.z - a.z - along.z * t) < 1e-4;
                     }) > 1;
            });
            // Unlike roads laid straight on keep their own widths up to the joint.
            const bool butts = !alike && degrees == 0.0;
            ROAD_CONTRACT_EXPECT(torn.empty() || butts, where + "the surface is torn at " + std::to_string(torn.front().x) + ", " +
                                                   std::to_string(torn.front().y) + ", " + std::to_string(torn.front().z));
            bool carried = false;
            for (const Mesh& mesh : state.derived().connection_meshes) {
              carried = carried || mesh.style == RenderStyleFromSurface(builtin_surface_styles::kMedian);
              for (std::size_t at = 0; at < mesh.indices.size(); at += 3) {
                const Vec3d& a = mesh.vertices[mesh.indices[at]];
                const Vec3d& b = mesh.vertices[mesh.indices[at + 1]];
                const Vec3d& c = mesh.vertices[mesh.indices[at + 2]];
                ROAD_CONTRACT_EXPECT((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > -1e-6,
                                     where + "a face looks down");
              }
            }
            ROAD_CONTRACT_EXPECT(carried == (alike && degrees > 0.0), where + "the island was dropped or left standing");
            for (const DerivedIsland& island : FindDerivedSegment(state.derived(), first.value)->islands)
              ROAD_CONTRACT_EXPECT(island.drawn && island.closed_at_end == !alike, where + "the island ends in the wrong place");
            const auto whole = generation::generate_road(state.graph());
            ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), where + "partial generation differs from the whole");
            const auto loaded = RoadState::Load(state.Save().value);
            ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.derived() == state.derived(), where + "the bend was not saved");
          }
        }
      }
    }
  }
  return true;
}

// Crosses what can stand at each end of a divided road, and expects every row
// of the table in architecture.md to turn up.
bool an_island_is_closed_all_round(std::string& failure) {
  enum class End { kDead, kJunction, kContinues };
  constexpr double kHalfWidthM = 1.0;
  RoadLayoutTemplate modelled = road_fixture::MedianLayout(0);
  for (BoundaryProfile& boundary : modelled.boundaries) {
    if (boundary.role != BoundaryRole::kMedianEdge) continue;
    const bool rises = boundary.contour.front().height_m < boundary.contour.back().height_m;
    boundary.contour.insert(boundary.contour.begin() + 1, {rises ? 0.02 : -0.02, 0.12});
    boundary.segment_styles.assign(2, builtin_surface_styles::kCurb);
  }
  std::map<std::string, int> seen{};
  for (const RoadLayoutTemplate& layout : {road_fixture::MedianLayout(0), modelled}) {
    for (const End at_start : {End::kDead, End::kJunction, End::kContinues}) {
      for (const End at_end : {End::kDead, End::kJunction, End::kContinues}) {
        for (const double length_m : {80.0, 18.0}) {
          RoadState state{};
          const auto id = road_fixture::AddLayout(state, layout);
          const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {length_m, 0.0})}), id});
          ROAD_CONTRACT_EXPECT(road.ok, road.error);
          const RoadNodeId nodes[] = {state.graph().segments.front().node_a, state.graph().segments.front().node_b};
          for (const auto& [kind, node, x, out] :
               {std::tuple{at_start, nodes[0], 0.0, -1.0}, {at_end, nodes[1], length_m, 1.0}}) {
            const auto arm = [&, node = node, x = x](Vec2d to) {
              return state.AddSegmentConnectedTo({MakePath({MakeLine({x, 0.0}, to)}), id, node});
            };
            if (kind == End::kDead) continue;
            const auto on = arm({x + out * 60.0, 0.0});
            ROAD_CONTRACT_EXPECT(on.ok, on.error);
            if (kind == End::kContinues) continue;
            const auto beside = arm({x, 60.0});
            ROAD_CONTRACT_EXPECT(beside.ok, beside.error);
          }
          const DerivedSegment& segment = *FindDerivedSegment(state.derived(), road.value);
          ROAD_CONTRACT_EXPECT(segment.islands.size() == 1, "the divided road has no island");
          const DerivedIsland& island = segment.islands.front();
          const auto tip = [&](End kind, RoadNodeId node, double end_m) {
            if (kind != End::kJunction) return 0.0;
            for (const ResolvedApproach& item : FindResolvedConnection(state.derived(), node)->approaches) {
              if (item.key.segment_id != road.value) continue;
              const double far_m = std::max(
                  item.stop_line_distance_m.has_value() ? std::abs(*item.stop_line_distance_m - end_m) : 0.0,
                  item.crosswalk_distance_m.has_value()
                      ? std::abs(*item.crosswalk_distance_m - end_m) + item.crosswalk_half_length_m
                      : 0.0);
              return std::max(far_m, std::abs(item.gate_segment_distance_m - end_m)) + 0.5;
            }
            return -1.0;
          };
          const double from_m = tip(at_start, nodes[0], 0.0) + (at_start == End::kContinues ? 0.0 : kHalfWidthM);
          const double to_m =
              length_m - tip(at_end, nodes[1], length_m) - (at_end == End::kContinues ? 0.0 : kHalfWidthM);
          ROAD_CONTRACT_EXPECT(island.drawn == (to_m > from_m), "an island is drawn where it has no room");
          if (island.drawn) {
            ROAD_CONTRACT_EXPECT(std::abs(island.from_m - from_m) < 1e-6 && std::abs(island.to_m - to_m) < 1e-6,
                                 "an island ends elsewhere: " + std::to_string(island.from_m) + " to " +
                                     std::to_string(island.to_m) + ", not " + std::to_string(from_m) + " to " +
                                     std::to_string(to_m));
            ROAD_CONTRACT_EXPECT(island.closed_at_start == (at_start != End::kContinues) &&
                                     island.closed_at_end == (at_end != End::kContinues),
                                 "an island is closed where the road goes on, or open where it ends");
          }
          for (const End kind : {at_start, at_end})
            ++seen[!island.drawn ? "no room" : kind == End::kDead ? "dead end" : kind == End::kJunction ? "junction" : "on"];
          for (const auto& [a, b] : open_edges(state.derived())) {
            const Vec2d middle{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5};
            if (std::abs(middle.y) > kHalfWidthM + 2.9 || middle.x < 0.5 || middle.x > length_m - 0.5) continue;
            // A rounded end stands on the road instead of parting it.
            const bool under_an_end = std::max(a.z, b.z) < 0.1 && std::abs(middle.y) < kHalfWidthM + 1e-6 &&
                                      island.drawn && (middle.x < island.from_m + 1e-6 || middle.x > island.to_m - 1e-6) &&
                                      middle.x > island.from_m - kHalfWidthM - 1e-6 &&
                                      middle.x < island.to_m + kHalfWidthM + 1e-6;
            ROAD_CONTRACT_EXPECT(under_an_end, "the road is open at " + std::to_string(middle.x) + ", " +
                                                   std::to_string(middle.y));
          }
          const auto whole = generation::generate_road(state.graph());
          ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), "partial generation differs from the whole");
        }
      }
    }
  }
  for (const char* row : {"dead end", "junction", "on", "no room"})
    ROAD_CONTRACT_EXPECT(seen[row] > 0, std::string("no case came to: ") + row);

  RoadLayoutTemplate uneven = modelled;
  for (BoundaryProfile& boundary : uneven.boundaries) {
    if (boundary.boundary_id != 220) continue;
    boundary.contour.erase(boundary.contour.begin() + 1);
    boundary.segment_styles.pop_back();
  }
  RoadState state{};
  const auto id = road_fixture::AddLayout(state, uneven);
  ROAD_CONTRACT_EXPECT(state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), id}).ok, "no road");
  ROAD_CONTRACT_EXPECT(state.derived().segments.front().islands.empty(), "edges unlike each other were joined");
  return true;
}

// Open edges with road at the same height on both sides of them: the surface is
// torn there.
std::vector<Vec3d> tears(const DerivedRoad& road, Vec2d around, double within_m) {
  std::vector<std::array<Vec3d, 3>> faces{};
  for (const auto* list : {&road.segment_meshes, &road.connection_meshes, &road.junction_meshes, &road.area_meshes}) {
    for (const Mesh& mesh : *list) {
      for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
        const std::array face{mesh.vertices[mesh.indices[index]], mesh.vertices[mesh.indices[index + 1]],
                              mesh.vertices[mesh.indices[index + 2]]};
        const auto [low_x, high_x] = std::minmax({face[0].x, face[1].x, face[2].x});
        const auto [low_y, high_y] = std::minmax({face[0].y, face[1].y, face[2].y});
        if (low_x < around.x + within_m + 1.0 && high_x > around.x - within_m - 1.0 &&
            low_y < around.y + within_m + 1.0 && high_y > around.y - within_m - 1.0)
          faces.push_back(face);
      }
    }
  }
  const auto covered = [&faces](Vec2d at, double z) {
    return std::ranges::any_of(faces, [&](const std::array<Vec3d, 3>& face) {
      const auto& [a, b, c] = face;
      const double area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (std::abs(area) < 1e-9) return false;
      const double u = ((at.x - a.x) * (c.y - a.y) - (at.y - a.y) * (c.x - a.x)) / area;
      const double v = ((b.x - a.x) * (at.y - a.y) - (b.y - a.y) * (at.x - a.x)) / area;
      if (u < 0.0 || v < 0.0 || u + v > 1.0) return false;
      return std::abs(a.z + (b.z - a.z) * u + (c.z - a.z) * v - z) < 0.03;
    });
  };
  std::vector<Vec3d> torn{};
  for (const auto& [a, b] : open_edges(road)) {
    const Vec3d middle{(a.x + b.x) * 0.5, (a.y + b.y) * 0.5, (a.z + b.z) * 0.5};
    const double length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < 0.02 || std::hypot(middle.x - around.x, middle.y - around.y) > within_m) continue;
    const Vec2d off{-(b.y - a.y) / length * 0.004, (b.x - a.x) / length * 0.004};
    if (covered({middle.x + off.x, middle.y + off.y}, middle.z) &&
        covered({middle.x - off.x, middle.y - off.y}, middle.z))
      torn.push_back(middle);
  }
  return torn;
}

// A ramp drawn every way it can be against the road it joins.
bool every_ramp_parts(const std::string& name, const RoadLayoutTemplate& main_layout,
                      const RoadLayoutTemplate& ramp_layout, std::string& failure) {
  int drawn = 0;
  for (const bool main_reversed : {false, true}) {
    for (const bool ramp_ends_here : {false, true}) {
      for (const double side : {1.0, -1.0}) {
        for (const bool curved : {false, true}) {
          for (const double grade : {0.0, 0.03}) {
            const std::string label = name + (main_reversed ? " reversed" : "") +
                                      (ramp_ends_here ? " arriving" : " leaving") + (side > 0 ? " left" : " right") +
                                      (curved ? " curved" : " straight") + (grade > 0 ? " graded" : " flat") + ": ";
            const auto expect = [&](bool held, const std::string& why) {
              if (!held) failure = label + why;
              return held;
            };
            RoadState state{};
            const auto main = road_fixture::AddLayout(state, of_class(main_layout, RoadClass::kMotorway));
            const auto ramp = road_fixture::AddLayout(state, of_class(ramp_layout, RoadClass::kRamp));
            const Vec2d west{-300.0, 0.0};
            const Vec2d east{300.0, 0.0};
            AddSegmentRequest road{MakePath({main_reversed ? MakeLine(east, west) : MakeLine(west, east)}), main};
            road.start_elevation_m = 10.0 + (main_reversed ? 300.0 : -300.0) * grade;
            road.end_elevation_m = 10.0 - (main_reversed ? 300.0 : -300.0) * grade;
            const auto through = state.AddSegment(road);
            ROAD_CONTRACT_EXPECT(through.ok, through.error);
            const Vec2d away{200.0, side * 45.0};
            BezierSpan line = curved ? MakeBezier({0.0, 0.0}, {60.0, 0.0}, {130.0, side * 20.0}, away)
                                     : MakeLine({0.0, 0.0}, away);
            if (ramp_ends_here) line = MakeBezier(line.p3, line.p2, line.p1, line.p0);
            AddSegmentConnectedToSegmentRequest join{MakePath({line}), ramp, through.value, 300.0};
            join.connected_endpoint = ramp_ends_here ? EndpointRole::kEnd : EndpointRole::kStart;
            join.free_endpoint_elevation_m = 6.0;
            const RoadState before = state;
            const auto joined = state.AddSegmentConnectedToSegment(join);
            if (!expect(joined.ok, joined.error)) return false;
            const ResolvedConnection* nose = nullptr;
            for (const ResolvedConnection& item : state.derived().connections)
              if (item.kind == NodeConnectionKind::kNose) nose = &item;
            if (!expect(nose != nullptr && nose->nose.has_value(), "no nose was made")) return false;
            const NoseLayout& layout = nose->nose->layout;
            for (const ResolvedApproach& item : nose->approaches) {
              if (!expect(!item.stop_line_distance_m && !item.crosswalk_distance_m, "a ramp has a stop line"))
                return false;
            }
            if (!expect((state.derived().markings.empty() || layout.lines.empty() || !nose->nose->geometry.bars.empty()),
                        "the gore is not painted"))
              return false;
            for (const ResolvedNoseLine& line : nose->nose->geometry.lines) {
              const auto starts_here = [&line](const Vec3d& at) {
                return std::hypot(at.x - line.points.front().x, at.y - line.points.front().y) < 0.002;
              };
              if (!expect(std::any_of(state.derived().markings.begin(), state.derived().markings.end(),
                                              [&](const DerivedMarking& marking) {
                                                return marking.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                                                       !marking.points.empty() &&
                                                       (starts_here(marking.points.front()) ||
                                                        starts_here(marking.points.back()));
                                              }),
                          "a line of the ramp does not start on the line of the road"))
                return false;
            }
            const auto torn = tears(state.derived(), {80.0, 0.0}, 130.0);
            if (!expect(torn.empty(), torn.empty() ? "" : "the surface is torn at " + std::to_string(torn[0].x) + ", " +
                                                             std::to_string(torn[0].y) + ", " + std::to_string(torn[0].z)))
              return false;
            for (const RoadFootprint& footprint : state.derived().footprints) {
              for (const std::vector<Vec3d>& rim : footprint.rims) {
                for (std::size_t index = 1; index < rim.size(); ++index) {
                  const double x = (rim[index - 1].x + rim[index].x) * 0.5;
                  const double y = (rim[index - 1].y + rim[index].y) * 0.5 * side;
                  const bool on_ramp = curved ? x > 12.0 && x < 40.0 && y > 0.0 && y < 0.09 * x - 1.0
                                              : x > 15.0 && y > 0.225 * x - 1.0 && y < 0.225 * x + 1.0;
                  if (!expect(!on_ramp || x > 190.0, "the ground is told the ramp has an edge at " +
                                                         std::to_string(x) + ", " + std::to_string(y)))
                    return false;
                }
              }
            }
            const auto whole = generation::generate_road(state.graph());
            if (!expect(whole.ok && whole.value == state.derived(), "partial generation differs from the whole"))
              return false;
            const auto kept = RoadState::Load(state.Save().value);
            if (!expect(kept.ok && kept.value.derived() == state.derived(), "a saved ramp does not open")) return false;
            if (!expect(state.DeleteSegment({joined.value}).ok, "the ramp does not go")) return false;
            for (const DerivedSegment& segment : state.derived().segments)
              if (!expect(segment.openings.empty(), "the side stays open without the ramp")) return false;
            ++drawn;
          }
        }
      }
    }
  }
  ROAD_CONTRACT_EXPECT(drawn == 32, "not every ramp was drawn");
  return true;
}

bool a_ramp_parts_from_a_road_with_shoulders(std::string& failure) {
  // Narrow enough to lie inside the road where it starts.
  RoadLayoutTemplate walked = road_fixture::AsymmetricLayout(0);
  walked.strips[0].width_m = walked.strips[1].width_m = 2.4;
  walked.lane_bands[0].lateral_end_m = walked.lane_bands[1].lateral_end_m = 2.4;
  walked.alignment_offset_from_left_m = 3.4;
  walked.boundaries.front().marking = walked.boundaries[walked.boundaries.size() - 2].marking;
  return every_ramp_parts("shouldered", road_fixture::ShoulderedLayout(0), walked, failure);
}

bool a_ramp_parts_from_a_plain_road(std::string& failure) {
  return every_ramp_parts("plain", road_fixture::BidirectionalLayout(0), road_fixture::LocalStreetLayout(0, 4.0),
                          failure);
}

bool a_ramp_parts_from_a_divided_road(std::string& failure) {
  return every_ramp_parts("divided", road_fixture::MedianLayout(0), road_fixture::LocalStreetLayout(0, 4.0), failure);
}

bool a_ramp_parts_from_a_bend(std::string& failure) {
  const BezierSpan into = MakeBezier({-250.0, -50.0}, {-160.0, -10.0}, {-80.0, 0.0}, {0.0, 0.0});
  const BezierSpan out = MakeBezier({0.0, 0.0}, {80.0, 0.0}, {160.0, -10.0}, {250.0, -50.0});
  for (const double side : {1.0, -1.0}) {
    RoadState state{};
    const auto main = road_fixture::AddLayout(state, of_class(road_fixture::ShoulderedLayout(0), RoadClass::kMotorway));
    const auto ramp =
        road_fixture::AddLayout(state, of_class(road_fixture::LocalStreetLayout(0, 4.0), RoadClass::kRamp));
    const auto through = state.AddSegment({MakePath({into, out}), main});
    ROAD_CONTRACT_EXPECT(through.ok, through.error);
    const auto joined = state.AddSegmentConnectedToSegment(
        {MakePath({MakeBezier({0.0, 0.0}, {60.0, 0.0}, {130.0, side * 30.0}, {200.0, side * 90.0})}), ramp,
         through.value, PathLength(MakePath({into})).value});
    ROAD_CONTRACT_EXPECT(joined.ok, joined.error);
    ROAD_CONTRACT_EXPECT(tears(state.derived(), {80.0, 0.0}, 130.0).empty(), "the surface is torn beside a bend");
    ROAD_CONTRACT_EXPECT(generation::generate_road(state.graph()).value == state.derived(),
                         "partial generation differs from the whole");
  }
  return true;
}

bool a_lane_is_added_on_the_side_asked_for(std::string& failure) {
  for (const RoadSide side : {RoadSide::kLeft, RoadSide::kRight}) {
    for (const LaneTravelDirection direction :
         {LaneTravelDirection::kAlongSegment, LaneTravelDirection::kAgainstSegment}) {
      RoadState state{};
      const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
      const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), layout});
      ROAD_CONTRACT_EXPECT(road.ok, road.error);
      AddLaneRequest lane{};
      lane.corridor_id = state.graph().corridors.front().id;
      lane.direction = direction;
      lane.side = side;
      lane.transition_start = {road.value, 0.3};
      lane.transition_complete = {road.value, 0.6};
      lane.lane_width_m = 3.0;
      const auto added = state.AddLane(lane);
      ROAD_CONTRACT_EXPECT(added.ok, added.error);
      const auto edge_at = [&](double distance_m) {
        for (const RoadEdge& edge : state.derived().edges)
          for (std::size_t index = 0; index < edge.points.size(); ++index)
            if (edge.side == side && std::abs(edge.segment_distances_m[index] - distance_m) < 1e-6)
              return std::abs(edge.points[index].y);
        return 0.0;
      };
      ROAD_CONTRACT_EXPECT(std::abs(edge_at(100.0) - edge_at(0.0) - 3.0) < 1e-6,
                           "the road widened from " + std::to_string(edge_at(0.0)) + " to " +
                               std::to_string(edge_at(100.0)) + " on the side asked for");
    }
  }
  return true;
}

// Both ways of drawing the road, both sides, both ways of going: a lane that is
// added and ended leaves the road as it was before it.
bool a_lane_ends_where_it_is_told_to(std::string& failure) {
  for (const bool reversed : {false, true}) {
    for (const RoadSide side : {RoadSide::kLeft, RoadSide::kRight}) {
      for (const bool against : {false, true}) {
        const std::string label = std::string(reversed ? "reversed" : "forward") +
                                  (side == RoadSide::kLeft ? " left" : " right") + (against ? " back: " : " on: ");
        RoadState state{};
        const auto layout = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
        const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {300.0, 0.0})}), layout});
        ROAD_CONTRACT_EXPECT(road.ok, road.error);
        ROAD_CONTRACT_EXPECT(state.SplitSegmentAtDistance({road.value, 200.0}).ok, "no second part");
        ROAD_CONTRACT_EXPECT(state.SplitSegmentAtDistance({road.value, 100.0}).ok, "no third part");
        std::vector<RoadSegmentId> parts{};
        for (const DirectedSegmentRef& ref : state.graph().corridors.front().segments) parts.push_back(ref.segment_id);
        if (against) std::ranges::reverse(parts);
        const auto at = [&](double t) { return against ? 1.0 - t : t; };
        const auto width_at = [&](RoadSegmentId id, double t) {
          const DerivedSegment* segment = FindDerivedSegment(state.derived(), id);
          const auto& section = t < 0.5 ? segment->sections.front() : segment->sections.back();
          return section.boundaries.back().lateral_m - section.boundaries.front().lateral_m;
        };
        const double plain_m = width_at(parts[0], 0.0);

        AddLaneRequest add{};
        add.corridor_id = state.graph().corridors.front().id;
        add.direction = reversed ? LaneTravelDirection::kAgainstSegment : LaneTravelDirection::kAlongSegment;
        add.side = side;
        add.transition_start = {parts[0], at(0.3)};
        add.transition_complete = {parts[0], at(0.6)};
        add.lane_width_m = 3.0;
        const auto added = state.AddLane(add);
        ROAD_CONTRACT_EXPECT(added.ok, label + added.error);
        EndLaneRequest end{add.corridor_id, add.direction, side, {parts[1], at(0.3)}, {parts[1], at(0.6)}};
        const auto ended = state.EndLane(end);
        ROAD_CONTRACT_EXPECT(ended.ok, label + ended.error);
        ROAD_CONTRACT_EXPECT(ended.value == added.value, label + "another lane ended");
        ROAD_CONTRACT_EXPECT(std::abs(width_at(parts[0], at(1.0)) - plain_m - 3.0) < 1e-9 &&
                                 std::abs(width_at(parts[1], at(0.0)) - plain_m - 3.0) < 1e-9,
                             label + "the lane is gone before its end");
        ROAD_CONTRACT_EXPECT(std::abs(width_at(parts[1], at(1.0)) - plain_m) < 1e-9 &&
                                 std::abs(width_at(parts[2], at(1.0)) - plain_m) < 1e-9,
                             label + "the lane goes on past its end");
        ROAD_CONTRACT_EXPECT(state.graph().segments.find(parts[2])->layout_template == layout,
                             label + "the road past the lane has a section of its own");
        const auto whole = generation::generate_road(state.graph());
        ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(),
                             label + "partial generation differs from the whole");
        const auto kept = RoadState::Load(state.Save().value);
        ROAD_CONTRACT_EXPECT(kept.ok && kept.value.derived() == state.derived(), label + "a saved lane does not open");

        const std::string saved = state.Save().value;
        ROAD_CONTRACT_EXPECT(!state.EndLane(end).ok, label + "a lane ended twice in one place");
        end.transition_start.segment_id = end.transition_complete.segment_id = parts[2];
        const auto only = state.EndLane(end);
        ROAD_CONTRACT_EXPECT(!only.ok, label + "the only lane of a direction ended");
        ROAD_CONTRACT_EXPECT(state.Save().value == saved, label + "a refusal changed the road");
      }
    }
  }
  return true;
}

// The surface peaks where the layout says, wherever the middle of the road goes
// as lanes come and go.
bool a_road_keeps_its_crown_as_lanes_come_and_go(std::string& failure) {
  for (const bool middle_lane : {false, true}) {
    for (const RoadSide side : {RoadSide::kLeft, RoadSide::kRight}) {
      const std::string label = std::string(middle_lane ? "three lanes" : "two lanes") +
                                (side == RoadSide::kLeft ? " left: " : " right: ");
      RoadState state{};
      const auto layout = road_fixture::AddLayout(
          state, middle_lane ? road_fixture::ExtraLaneLayout(0) : road_fixture::ShoulderedLayout(0));
      const auto road = state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {200.0, 0.0})}), layout});
      ROAD_CONTRACT_EXPECT(road.ok, road.error);
      const auto second = state.SplitSegmentAtDistance({road.value, 100.0});
      ROAD_CONTRACT_EXPECT(second.ok, second.error);
      const RoadCorridorId corridor = state.graph().corridors.front().id;
      const auto direction = side == RoadSide::kLeft ? LaneTravelDirection::kAlongSegment
                                                     : LaneTravelDirection::kAgainstSegment;
      const auto added = state.AddLane({corridor, direction, side, {road.value, 0.3}, {road.value, 0.6}, 3.5});
      ROAD_CONTRACT_EXPECT(added.ok, label + added.error);
      ROAD_CONTRACT_EXPECT(tears(state.derived(), {100.0, 0.0}, 90.0).empty(), label + "torn past the new lane");
      const auto ended = state.EndLane({corridor, direction, side, {second.value, 0.3}, {second.value, 0.6}});
      ROAD_CONTRACT_EXPECT(ended.ok, label + ended.error);
      ROAD_CONTRACT_EXPECT(tears(state.derived(), {100.0, 0.0}, 90.0).empty(), label + "torn where the lane ends");
    }
  }
  return true;
}

// A lane that opens beside the centre line on the way to a junction. The lanes
// that go straight on stay where they are.
bool a_turning_lane_opens_beside_the_centre_line(std::string& failure) {
  for (const bool crossing : {false, true}) {
    for (const bool arrives_at_end : {false, true}) {
      for (const bool keeps_left : {false, true}) {
        const std::string label = std::string(crossing ? "crossing" : "tee") + (arrives_at_end ? " end" : " start") +
                                  (keeps_left ? " left: " : " right: ");
        RoadState state{};
        RoadLayoutTemplate section = road_fixture::ShoulderedLayout(0);
        const bool first_along = std::ranges::min(section.lane_bands, {}, &LaneBand::id).direction ==
                                 LaneTravelDirection::kAlongSegment;
        // The first lane lies on the right of the road.
        if (first_along == keeps_left)
          for (LaneBand& lane : section.lane_bands)
            lane.direction = lane.direction == LaneTravelDirection::kAlongSegment
                                 ? LaneTravelDirection::kAgainstSegment
                                 : LaneTravelDirection::kAlongSegment;
        const auto layout = road_fixture::AddLayout(state, section);
        const auto through = state.AddSegment({MakePath({MakeLine({-100.0, 0.0}, {100.0, 0.0})}), layout});
        ROAD_CONTRACT_EXPECT(through.ok, label + through.error);
        const auto side_road =
            state.AddSegmentConnectedToSegment({MakePath({MakeLine({0.0, 0.0}, {0.0, 60.0})}), layout, through.value, 100.0});
        ROAD_CONTRACT_EXPECT(side_road.ok, label + side_road.error);
        const RoadNodeId junction = state.graph().segments.find(side_road.value)->node_a;
        if (crossing) {
          const auto other = state.AddSegmentConnectedTo({MakePath({MakeLine({0.0, 0.0}, {0.0, -60.0})}), layout, junction});
          ROAD_CONTRACT_EXPECT(other.ok, label + other.error);
        }
        RoadSegmentId arriving = 0;
        for (const RoadSegment* segment : state.graph().segments.referring(junction))
          if (segment->id != side_road.value && (segment->node_b == junction) == arrives_at_end &&
              std::abs(state.graph().nodes.find(segment->node_a)->position.y) < 1e-9 &&
              std::abs(state.graph().nodes.find(segment->node_b)->position.y) < 1e-9)
            arriving = segment->id;
        ROAD_CONTRACT_EXPECT(arriving != 0, label + "no road arrives");

        const auto direction = arrives_at_end ? LaneTravelDirection::kAlongSegment : LaneTravelDirection::kAgainstSegment;
        const LaneId straight_on = std::ranges::find(section.lane_bands, direction, &LaneBand::direction)->id;
        const auto lane_y = [&](LaneId lane) {
          const auto path = std::ranges::find_if(state.derived().segment_lane_paths, [&](const DerivedSegmentLanePath& item) {
            return item.segment_id == arriving && item.lane_id == lane;
          });
          return path == state.derived().segment_lane_paths.end()
                     ? std::pair{1e9, 1e9}
                     : std::pair{path->points.front().y, path->points.back().y};
        };
        const auto before = lane_y(straight_on);
        const auto to_centre = keeps_left == arrives_at_end ? RoadSide::kRight : RoadSide::kLeft;
        const auto at = [&](double t) { return arrives_at_end ? t : 1.0 - t; };
        const auto added = state.AddLane({FindCorridorForSegment(state.graph(), arriving)->id, direction, to_centre,
                                          {arriving, at(0.3)}, {arriving, at(0.6)}, 3.0});
        ROAD_CONTRACT_EXPECT(added.ok, label + added.error);
        const auto after = lane_y(straight_on);
        ROAD_CONTRACT_EXPECT(before.first < 1e8 && std::abs(after.first - before.first) < 1e-6 &&
                                 std::abs(after.second - before.second) < 1e-6,
                             label + "the lane that goes straight on moved");
        const auto turning = lane_y(added.value);
        const double near_junction = arrives_at_end ? turning.second : turning.first;
        const double towards_centre = before.first > 0.0 ? -3.0 : 3.0;
        ROAD_CONTRACT_EXPECT(std::abs(near_junction - before.first - towards_centre) < 1e-6,
                             label + "the new lane is not beside the centre line");
        ROAD_CONTRACT_EXPECT(tears(state.derived(), {0.0, 0.0}, 55.0).empty(), label + "the surface is torn");
        const auto whole = generation::generate_road(state.graph());
        ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), label + "partial generation differs from the whole");
        const auto kept = RoadState::Load(state.Save().value);
        ROAD_CONTRACT_EXPECT(kept.ok && kept.value.derived() == state.derived(), label + "a saved lane does not open");
      }
    }
  }
  return true;
}

// A lane that opens before a ramp and closes past it, both ways round.
bool a_ramp_has_a_lane_of_its_own(std::string& failure) {
  for (const bool merges : {false, true}) {
    const auto along = [merges](double x) { return merges ? 1.0 - x : x; };
    RoadState state{};
    RoadLayoutTemplate wide = of_class(road_fixture::ShoulderedLayout(0), RoadClass::kMotorway);
    for (LaneBand& lane : wide.lane_bands) lane.direction = LaneTravelDirection::kAlongSegment;
    const auto main = road_fixture::AddLayout(state, wide);
    const auto ramp = road_fixture::AddLayout(state, of_class(road_fixture::LocalStreetLayout(0, 4.0), RoadClass::kRamp));
    const auto through = state.AddSegment({MakePath({MakeLine({-300.0, 0.0}, {300.0, 0.0})}), main});
    ROAD_CONTRACT_EXPECT(through.ok, through.error);
    AddLaneRequest add{};
    add.corridor_id = state.graph().corridors.front().id;
    add.side = RoadSide::kLeft;
    add.transition_start = {through.value, along(0.1)};
    add.transition_complete = {through.value, along(0.2)};
    add.lane_width_m = 3.5;
    ROAD_CONTRACT_EXPECT(state.AddLane(add).ok, "no lane before the ramp");
    const Vec2d away{merges ? -200.0 : 200.0, 45.0};
    AddSegmentConnectedToSegmentRequest join{
        MakePath({merges ? MakeLine(away, {0.0, 0.0}) : MakeLine({0.0, 0.0}, away)}), ramp, through.value, 300.0};
    join.connected_endpoint = merges ? EndpointRole::kEnd : EndpointRole::kStart;
    const auto joined = state.AddSegmentConnectedToSegment(join);
    ROAD_CONTRACT_EXPECT(joined.ok, joined.error);
    const ResolvedConnection* nose = nullptr;
    for (const ResolvedConnection& item : state.derived().connections)
      if (item.nose.has_value()) nose = &item;
    ROAD_CONTRACT_EXPECT(nose != nullptr, "no nose");
    const RoadSegmentId beside = nose->nose->main.segment_id;
    EndLaneRequest end{add.corridor_id, add.direction, add.side, {beside, along(0.3)}, {beside, along(0.5)}};
    const auto ended = state.EndLane(end);
    ROAD_CONTRACT_EXPECT(ended.ok, ended.error);
    const auto torn = tears(state.derived(), {0.0, 0.0}, 290.0);
    std::string places{};
    for (const Vec3d& at : torn)
      places += " " + std::to_string(at.x) + "," + std::to_string(at.y) + "," + std::to_string(at.z);
    ROAD_CONTRACT_EXPECT(torn.empty(), "the surface is torn at" + places);
    const auto whole = generation::generate_road(state.graph());
    ROAD_CONTRACT_EXPECT(whole.ok && whole.value == state.derived(), "partial generation differs from the whole");
  }
  return true;
}

bool a_ramp_follows_edits_of_its_road(std::string& failure) {
  RoadState state{};
  const auto main = road_fixture::AddLayout(state, of_class(road_fixture::ShoulderedLayout(0), RoadClass::kMotorway));
  const auto ramp = road_fixture::AddLayout(state, of_class(road_fixture::LocalStreetLayout(0, 4.0), RoadClass::kRamp));
  const auto through = state.AddSegment({MakePath({MakeLine({-300.0, 0.0}, {300.0, 0.0})}), main});
  ROAD_CONTRACT_EXPECT(through.ok, through.error);
  ROAD_CONTRACT_EXPECT(
      state.AddSegmentConnectedToSegment({MakePath({MakeLine({0.0, 0.0}, {200.0, 45.0})}), ramp, through.value, 300.0})
          .ok,
      "no ramp");
  const auto nose_of = [](const RoadState& of) -> const ResolvedConnection* {
    for (const ResolvedConnection& item : of.derived().connections)
      if (item.nose.has_value()) return &item;
    return nullptr;
  };
  const ResolvedConnection* nose = nose_of(state);
  ROAD_CONTRACT_EXPECT(nose != nullptr, "no nose");
  const NoseLayout before = nose->nose->layout;
  const RoadSegmentId beside = nose->nose->main.segment_id;
  const RoadNodeId at = nose->node_id;
  const auto matches_whole = [](const RoadState& of) {
    const auto whole = generation::generate_road(of.graph());
    return whole.ok && whole.value == of.derived();
  };

  RoadState parted = state;
  ROAD_CONTRACT_EXPECT(!parted.SplitSegmentAtDistance({beside, before.opening.to_m - 5.0}).ok,
                       "a road was split where its side is open");
  ROAD_CONTRACT_EXPECT(parted.SplitSegmentAtDistance({beside, before.opening.to_m + 20.0}).ok,
                       "a road does not split past its ramp");
  ROAD_CONTRACT_EXPECT(nose_of(parted) != nullptr && matches_whole(parted), "a split past the ramp took it away");
  const NoseLayout& after = nose_of(parted)->nose->layout;
  ROAD_CONTRACT_EXPECT(after.rows.size() == before.rows.size() &&
                           std::abs(after.setback_m - before.setback_m) < 1e-7 &&
                           std::abs(after.opening.from_m - before.opening.from_m) < 1e-7 &&
                           std::abs(after.opening.to_m - before.opening.to_m) < 1e-7,
                       "a split past the ramp moved it");

  RoadState moved = state;
  const auto step = moved.MoveNode({at, {-20.0, 0.0}});
  ROAD_CONTRACT_EXPECT(step.ok, step.error);
  ROAD_CONTRACT_EXPECT(nose_of(moved) != nullptr && !(nose_of(moved)->nose->layout == before) && matches_whole(moved),
                       "the nose stayed behind its node");
  ROAD_CONTRACT_EXPECT(!moved.MoveNode({at, {-20.0, 120.0}}).ok, "a road bends where a ramp joins");

  AddLaneRequest lane{};
  for (const RoadCorridor& corridor : state.graph().corridors)
    for (const auto& part : corridor.segments)
      if (part.segment_id == beside) lane.corridor_id = corridor.id;
  lane.lane_width_m = 3.0;
  const std::string saved = state.Save().value;
  lane.transition_start = {beside, 0.02};
  lane.transition_complete = {beside, 0.5};
  const auto widened = state.AddLane(lane);
  ROAD_CONTRACT_EXPECT(!widened.ok && widened.error.find("beside the ramp") != std::string::npos, widened.error);
  ROAD_CONTRACT_EXPECT(state.Save().value == saved, "a refused lane changed the road");
  lane.transition_start = {beside, 0.5};
  lane.transition_complete = {beside, 0.6};
  const auto clear = state.AddLane(lane);
  ROAD_CONTRACT_EXPECT(clear.ok, clear.error);
  ROAD_CONTRACT_EXPECT(nose_of(state) != nullptr && matches_whole(state), "a lane past the ramp took it away");
  return true;
}

bool a_ramp_that_does_not_fit_is_refused(std::string& failure) {
  struct Refused {
    const char* why;
    Vec2d to;
    double road_half_m;
    RoadClass main;
    RoadClass branch;
    bool ok;
  };
  for (const Refused& row :
       {Refused{"too steep", {100.0, 100.0}, 300.0, RoadClass::kMotorway, RoadClass::kRamp, false},
        Refused{"too short to come clear", {20.0, 4.0}, 300.0, RoadClass::kMotorway, RoadClass::kRamp, false},
        Refused{"beside a short road", {200.0, 45.0}, 30.0, RoadClass::kMotorway, RoadClass::kRamp, false},
        Refused{"an ordinary road on a motorway", {0.0, 80.0}, 300.0, RoadClass::kMotorway, RoadClass::kLocal, false},
        Refused{"a motorway on a motorway", {0.0, 80.0}, 300.0, RoadClass::kMotorway, RoadClass::kMotorway, false},
        Refused{"a ramp off a ramp", {200.0, 45.0}, 300.0, RoadClass::kRamp, RoadClass::kRamp, true},
        Refused{"a ramp on an ordinary road", {0.0, 80.0}, 300.0, RoadClass::kArterial, RoadClass::kRamp, true}}) {
    RoadState state{};
    const auto main = road_fixture::AddLayout(state, of_class(road_fixture::ShoulderedLayout(0), row.main));
    const auto branch = road_fixture::AddLayout(state, of_class(road_fixture::LocalStreetLayout(0, 4.0), row.branch));
    const auto through =
        state.AddSegment({MakePath({MakeLine({-row.road_half_m, 0.0}, {row.road_half_m, 0.0})}), main});
    ROAD_CONTRACT_EXPECT(through.ok, through.error);
    const std::string saved = state.Save().value;
    const auto joined = state.AddSegmentConnectedToSegment(
        {MakePath({MakeLine({0.0, 0.0}, row.to)}), branch, through.value, row.road_half_m});
    ROAD_CONTRACT_EXPECT(joined.ok == row.ok, std::string(row.why) + ": " + joined.error);
    ROAD_CONTRACT_EXPECT(row.ok || (!joined.error.empty() && state.Save().value == saved),
                         std::string(row.why) + ": a refusal changed the road");
  }
  return true;
}

// Ladders of crossing streets, far enough apart that rungs meet no others.
bool lay_ladder(RoadState& state, RoadLayoutTemplateId layout, int rungs, std::vector<RoadNodeId>& nodes,
                std::string& failure) {
  RoadNodeId last = 0;
  for (int rung = 0; rung < rungs; ++rung) {
    const double x = 60.0 * rung;
    if (rung == 0) {
      const auto added = state.AddSegment({MakePath({MakeLine({x, 0.0}, {x, 40.0})}), layout});
      ROAD_CONTRACT_EXPECT(added.ok, added.error);
      last = state.graph().segments.front().node_a;
      nodes.push_back(last);
      continue;
    }
    const auto along = state.AddSegmentConnectedTo({MakePath({MakeLine({x - 60.0, 0.0}, {x, 0.0})}), layout, last});
    ROAD_CONTRACT_EXPECT(along.ok, along.error);
    last = state.graph().segments.find(along.value)->node_b;
    nodes.push_back(last);
    const auto across = state.AddSegmentConnectedTo({MakePath({MakeLine({x, 0.0}, {x, 40.0})}), layout, last});
    ROAD_CONTRACT_EXPECT(across.ok, across.error);
  }
  return true;
}

// Counted rather than timed: what an edit makes again in a long street is what
// it makes again in a short one.
struct WearPlace {
  WearKind kind{};
  double share = 0.0;
  Vec2d middle{};
};

std::vector<WearPlace> wear_places(const RoadState& state) {
  std::vector<WearPlace> places{};
  for (const WearMesh& mesh : state.derived().wear_meshes) {
    for (const WearMark& mark : mesh.marks) {
      if (mark.kind != WearKind::kManhole && mark.kind != WearKind::kLid && mark.kind != WearKind::kDrain) continue;
      const Vec3d& first = mesh.vertices[mark.first_vertex];
      const Vec3d& last = mesh.vertices[mark.first_vertex + mark.vertex_count - 1];
      places.push_back({mark.kind, mark.share, {(first.x + last.x) * 0.5, (first.y + last.y) * 0.5}});
    }
  }
  return places;
}

// How many of `before` are gone, or further off than `slack_m`.
std::size_t wear_lost(const std::vector<WearPlace>& before, const std::vector<WearPlace>& after, double slack_m) {
  return static_cast<std::size_t>(std::ranges::count_if(before, [&](const WearPlace& was) {
    return std::ranges::none_of(after, [&](const WearPlace& is) {
      return is.kind == was.kind && is.share == was.share &&
             std::hypot(is.middle.x - was.middle.x, is.middle.y - was.middle.y) <= slack_m;
    });
  }));
}

bool wear_stays_where_it_is(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({3.0, 1.0}, {603.0, 1.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  const std::vector<WearPlace> before = wear_places(state);
  ROAD_CONTRACT_EXPECT(before.size() > 20, "too little wear to tell");

  constexpr double too_small_to_see_m = 0.01;
  RoadState split = state;
  ROAD_CONTRACT_EXPECT(split.SplitSegmentAtDistance({road.value, 101.0}).ok, "the road was not split");
  ROAD_CONTRACT_EXPECT(wear_lost(before, wear_places(split), too_small_to_see_m) <= 2, "a split moved the wear");
  ROAD_CONTRACT_EXPECT(wear_lost(wear_places(split), before, too_small_to_see_m) == 0, "a split added wear");

  RoadState moved = state;
  const RoadSegment before_move = *moved.graph().segments.find(road.value);
  ROAD_CONTRACT_EXPECT(moved.MoveNode({before_move.node_b, {603.0, 1.4}}).ok, "the road was not moved");
  ROAD_CONTRACT_EXPECT(wear_lost(before, wear_places(moved), 0.5) <= before.size() / 10,
                       "a small move laid the wear anew");
  return true;
}

// A patch that stopped a hand's breadth short of the gutter would leave a strip
// that nobody lays.
bool dug_places_reach_the_edge_they_name(std::string& failure) {
  RoadState state{};
  const RoadLayoutTemplate section = road_fixture::BidirectionalLayout(0);
  const auto layout = road_fixture::AddLayout(state, section);
  ROAD_CONTRACT_EXPECT(state.AddSegment(AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {900.0, 0.0})}), layout}).ok,
                       "the road was not laid");
  double paved_low = std::numeric_limits<double>::infinity();
  double paved_high = -paved_low;
  for (const WearMesh& mesh : state.derived().wear_meshes)
    for (const WearMark& mark : mesh.marks)
      if (mark.kind == WearKind::kDugAcross)
        for (std::uint32_t at = 0; at < mark.vertex_count; ++at) {
          paved_low = std::min(paved_low, mesh.vertices[mark.first_vertex + at].y);
          paved_high = std::max(paved_high, mesh.vertices[mark.first_vertex + at].y);
        }
  ROAD_CONTRACT_EXPECT(paved_low < paved_high, "no length was paved from side to side");
  std::set<WearKind> seen{};
  for (const WearMesh& mesh : state.derived().wear_meshes) {
    for (const WearMark& mark : mesh.marks) {
      const bool to_right = mark.kind == WearKind::kDugToRight || mark.kind == WearKind::kDugAcross;
      const bool to_left = mark.kind == WearKind::kDugToLeft || mark.kind == WearKind::kDugAcross;
      if (!to_right && !to_left && mark.kind != WearKind::kDug) continue;
      seen.insert(mark.kind);
      double low = std::numeric_limits<double>::infinity();
      double high = -low;
      for (std::uint32_t at = 0; at < mark.vertex_count; ++at) {
        low = std::min(low, mesh.vertices[mark.first_vertex + at].y);
        high = std::max(high, mesh.vertices[mark.first_vertex + at].y);
      }
      ROAD_CONTRACT_EXPECT((std::abs(low - paved_low) < 0.001) == to_right, "the right edge is not as named");
      ROAD_CONTRACT_EXPECT((std::abs(high - paved_high) < 0.001) == to_left, "the left edge is not as named");
    }
  }
  ROAD_CONTRACT_EXPECT(seen.size() == 4, "too few kinds of dug places to tell");
  return true;
}

bool a_raised_road_is_not_dug_up(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {240.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(road.ok, road.error);
  const auto kinds = [&state] {
    std::set<WearKind> found{};
    for (const WearMesh& mesh : state.derived().wear_meshes) {
      for (const WearMark& mark : mesh.marks) found.insert(mark.kind);
    }
    return found;
  };
  const auto is_dug = [](WearKind kind) {
    return kind == WearKind::kDug || kind == WearKind::kDugToRight || kind == WearKind::kDugToLeft ||
           kind == WearKind::kDugAcross;
  };
  ROAD_CONTRACT_EXPECT(std::ranges::any_of(kinds(), is_dug) && kinds().contains(WearKind::kDriven),
                       "a road on the ground shows no wear");
  for (const RoadStructure& kind : {bridge(), tunnel()}) {
    const auto structure = state.AddRoadStructure({kind});
    ROAD_CONTRACT_EXPECT(structure.ok, structure.error);
    ROAD_CONTRACT_EXPECT(state.SetSegmentStructure({{road.value}, structure.value}).ok, "the road was not carried");
    const std::set<WearKind> now = kinds();
    ROAD_CONTRACT_EXPECT(now.contains(WearKind::kDriven), "nobody drives on a carried road");
    ROAD_CONTRACT_EXPECT(std::ranges::none_of(now, is_dug) && !now.contains(WearKind::kManhole),
                         "a carried road was dug up");
  }
  return true;
}

bool wheels_run_on_through_a_junction(std::string& failure) {
  struct Case {
    RoadLayoutTemplate layout{};
    std::vector<Vec2d> arms{};
    std::size_t bands = 0;
  };
  const std::vector<Vec2d> tee{{60.0, 0.0}, {-60.0, 0.0}, {6.0, 60.0}};
  const std::vector<Case> cases{
      {road_fixture::LocalStreetLayout(0, 3.6), tee, 3},
      {road_fixture::LocalStreetLayout(0, 3.6), {{60.0, 0.0}, {-60.0, 0.0}, {0.0, 60.0}, {0.0, -60.0}}, 6},
      {road_fixture::LocalStreetLayout(0, 3.6), {{60.0, 0.0}, {-50.0, 30.0}}, 1},
      {road_fixture::BidirectionalLayout(0), tee, 6},
  };
  for (std::size_t number = 0; number < cases.size(); ++number) {
    const std::string name = "case " + std::to_string(number) + ": ";
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, cases[number].layout);
    RoadNodeId node = 0;
    for (const Vec2d& arm : cases[number].arms) {
      const auto added = node == 0 ? state.AddSegment(AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, arm)}), layout})
                                   : state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{MakePath({MakeLine({0.0, 0.0}, arm)}), layout, node});
      ROAD_CONTRACT_EXPECT(added.ok, name + added.error);
      if (node == 0) node = state.graph().segments.find(added.value)->node_a;
    }
    std::vector<Vec2d> road_ends{};
    std::vector<Vec2d> band_ends{};
    double entering = 0.0;
    for (const WearMesh& mesh : state.derived().wear_meshes) {
      for (const WearMark& mark : mesh.marks) {
        if (mark.kind != WearKind::kDriven && mark.kind != WearKind::kDrivenAcross) continue;
        const auto middle_at = [&](double along_m) {
          Vec2d sum{};
          double count = 0.0;
          for (std::uint32_t at = mark.first_vertex; at < mark.first_vertex + mark.vertex_count; ++at) {
            if (std::abs(mesh.uv0[at].x - along_m) > 1e-6) continue;
            sum = {sum.x + mesh.vertices[at].x, sum.y + mesh.vertices[at].y};
            count += 1.0;
          }
          return Vec2d{sum.x / count, sum.y / count};
        };
        auto& ends = mark.kind == WearKind::kDriven ? road_ends : band_ends;
        for (const double along_m : {0.0, mark.length_m}) ends.push_back(middle_at(along_m));
        if (mark.kind == WearKind::kDrivenAcross) entering += 2.0 * mark.strength;
      }
    }
    ROAD_CONTRACT_EXPECT(band_ends.size() == 2 * cases[number].bands,
                         name + std::to_string(band_ends.size() / 2) + " bands cross the junction");
    for (const Vec2d& end : band_ends)
      ROAD_CONTRACT_EXPECT(std::ranges::any_of(road_ends, [&](const Vec2d& other) {
                             return std::hypot(other.x - end.x, other.y - end.y) < 0.02;
                           }), name + "a band does not go on from the wheels of a road");
    // As much goes in as comes along the roads.
    std::size_t mouths = 0;
    for (const Vec2d& end : road_ends) mouths += std::hypot(end.x, end.y) < 30.0 ? 1 : 0;
    const double each = entering / static_cast<double>(mouths);
    ROAD_CONTRACT_EXPECT(each > 0.45 && each < 1.0 + 1e-9, name + "the wheels in the junction are " + std::to_string(each) + " of those on the road");
    double above_m = 0.0;
    for (const WearMesh& mesh : state.derived().wear_meshes) {
      for (const WearMark& mark : mesh.marks) {
        if (mark.kind != WearKind::kDrivenAcross) continue;
        for (std::uint32_t at = mark.first_vertex; at < mark.first_vertex + mark.vertex_count; ++at)
          above_m = std::max(above_m, std::abs(mesh.vertices[at].z));
      }
    }
    ROAD_CONTRACT_EXPECT(above_m < 0.15, name + "a band leaves the surface");
  }
  return true;
}

bool gutter_dirt_lies_in_the_gutter(std::string& failure) {
  for (const RoadLayoutTemplate& kerbed : {road_fixture::LocalStreetLayout(0), road_fixture::GutteredLayout(0),
                                           with_walkway_gutters(road_fixture::BidirectionalLayout(0))}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, kerbed);
    std::vector<RoadNodeId> nodes{};
    if (!lay_ladder(state, layout, 3, nodes, failure)) return false;
    std::size_t along_roads = 0;
    std::size_t round_corners = 0;
    for (const WearMesh& mesh : state.derived().wear_meshes) {
      for (const WearMark& mark : mesh.marks) {
        if (mark.kind != WearKind::kRightGutter && mark.kind != WearKind::kLeftGutter) continue;
        ++(mesh.owner_segment_id == 0 ? round_corners : along_roads);
        const auto laid = std::span{mesh.vertices}.subspan(mark.first_vertex, mark.vertex_count);
        const auto [low, high] = std::ranges::minmax(laid, {}, &Vec3d::z);
        ROAD_CONTRACT_EXPECT(high.z - low.z < 0.06, "the gutter's dirt climbs the kerb");
      }
    }
    ROAD_CONTRACT_EXPECT(along_roads > 0, "a guttered road has no dirt in its gutter");
    ROAD_CONTRACT_EXPECT(round_corners > 0, "the gutter's dirt stops at the corner");
  }
  return true;
}

bool an_edit_reaches_as_far_in_a_town_of_any_size(std::string& failure) {
  std::vector<std::vector<std::size_t>> reached{};
  for (const int rungs : {8, 40}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    std::vector<RoadNodeId> nodes{};
    if (!lay_ladder(state, layout, rungs, nodes, failure)) return false;
    std::vector<std::size_t> counts{};
    DerivedRoad derived = state.derived();
    SavedRoadGraph graph = state.graph();
    const auto count = [&] {
      std::size_t parts = 0;
      std::size_t rows = 0;
      const auto each = [](std::size_t& total) { return [&total](const auto*, const auto*) { ++total; }; };
      state.derived().segments.parts().for_each_change(derived.segments.parts(), each(parts));
      state.derived().connections.parts().for_each_change(derived.connections.parts(), each(parts));
      state.graph().nodes.for_each_change(graph.nodes, each(rows));
      state.graph().segments.for_each_change(graph.segments, each(rows));
      state.graph().corridors.for_each_change(graph.corridors, each(rows));
      counts.push_back(parts);
      counts.push_back(rows);
      derived = state.derived();
      graph = state.graph();
    };
    const auto moved = state.MoveNode({nodes[3], {181.0, 0.5}});
    ROAD_CONTRACT_EXPECT(moved.ok, moved.error);
    count();
    const RoadSegmentId along = state.graph().segments.referring(nodes[4]).front()->id;
    const auto split = state.SplitSegmentAtDistance({along, 30.0});
    ROAD_CONTRACT_EXPECT(split.ok, split.error);
    count();
    const auto deleted = state.DeleteSegment({state.graph().segments.referring(nodes[5]).back()->id});
    ROAD_CONTRACT_EXPECT(deleted.ok, deleted.error);
    count();
    ROAD_CONTRACT_EXPECT(std::ranges::none_of(counts, [](std::size_t each) { return each == 0; }),
                         "an edit is counted as changing nothing");
    reached.push_back(std::move(counts));
  }
  ROAD_CONTRACT_EXPECT(reached[0] == reached[1], "an edit made more again in the longer street");
  return true;
}

// Whatever checking everything refuses after a change, checking the change does.
bool checking_a_change_answers_as_checking_everything(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  std::vector<RoadNodeId> nodes{};
  if (!lay_ladder(state, layout, 6, nodes, failure)) return false;
  constexpr std::uint64_t kNext = 5000;
  const RoadSegment street = *state.graph().segments.referring(nodes[2]).front();
  const RoadCorridorId corridor = state.graph().corridors.referring(street.id).front()->id;
  SavedRoadGraph marked = state.graph();
  marked.manual_lines.insert(ManualLineMarking{
      4000, street.id, MakePath({MakeLine({5.0, 0.5}, {15.0, 0.5})}), {1}, {0.15}});
  ROAD_CONTRACT_EXPECT(persistence::ValidateAuthoritativeGraph(marked, kNext).ok,
                       persistence::ValidateAuthoritativeGraph(marked, kNext).error);

  struct Change {
    const char* name;
    bool accepted;
    std::function<void(SavedRoadGraph&)> make;
  };
  const Change changes[] = {
      {"nothing", true, [](SavedRoadGraph&) {}},
      {"a node moves", true,
       [&](auto& graph) { change_row(graph.nodes, nodes[1], [](RoadNode& node) { node.position.x += 1.0; }); }},
      {"a used node goes", false, [&](auto& graph) { graph.nodes.erase(nodes[1]); }},
      {"a used layout goes", false, [&](auto& graph) { graph.layout_templates.erase(layout); }},
      {"a used segment goes", false, [&](auto& graph) { graph.segments.erase(street.id); }},
      {"a corridor of a segment goes", false, [&](auto& graph) { graph.corridors.erase(corridor); }},
      {"a corridor forgets its segments", false,
       [&](auto& graph) { change_row(graph.corridors, corridor, [](RoadCorridor& item) { item.segments.clear(); }); }},
      {"two corridors claim a segment", false,
       [&](auto& graph) { graph.corridors.insert(RoadCorridor{4001, layout, {{street.id, false}}}); }},
      {"a segment starts nowhere", false,
       [&](auto& graph) { change_row(graph.segments, street.id, [](RoadSegment& item) { item.node_a = 4900; }); }},
      {"a segment ends where it starts", true,
       [&](auto& graph) {
         change_row(graph.segments, street.id, [](RoadSegment& item) { item.node_b = item.node_a; });
       }},
      {"a segment names no layout", false,
       [&](auto& graph) { change_row(graph.segments, street.id, [](RoadSegment& item) { item.layout_template = 4900; }); }},
      {"an id is used twice", false, [&](auto& graph) { graph.nodes.insert(RoadNode{street.id, {500.0, 500.0}}); }},
      {"an id is still to be handed out", false, [&](auto& graph) { graph.nodes.insert(RoadNode{kNext, {500.0, 500.0}}); }},
      {"the owner of a line goes", false,
       [&](auto& graph) {
         graph.segments.erase(street.id);
         graph.corridors.erase(corridor);
       }},
      {"a line has no owner", false,
       [&](auto& graph) {
         change_row(graph.manual_lines, 4000, [](ManualLineMarking& line) { line.owner_segment_id = 4900; });
       }},
      {"an unknown lane is connected", false,
       [&](auto& graph) {
         graph.lane_connections.insert(LaneConnection{4002, {street.id, 777, EndpointRole::kEnd},
                                                      {street.id, 1000, EndpointRole::kEnd},
                                                      LaneConnectionKind::kJunctionMovement});
       }},
  };
  for (const Change& change : changes) {
    SavedRoadGraph after = marked;
    change.make(after);
    const auto everything = persistence::ValidateAuthoritativeGraph(after, kNext);
    const auto changed = persistence::ValidateAuthoritativeChange(marked, after, kNext);
    ROAD_CONTRACT_EXPECT(everything.ok == change.accepted,
                         std::string(change.name) + ": checking everything answered " + everything.error);
    ROAD_CONTRACT_EXPECT(changed.ok == everything.ok,
                         std::string(change.name) + ": checking the change answered " + changed.error);
  }
  return true;
}

bool corridor_layout_template_is_extension_default_only(std::string& failure) {
  RoadState state{};
  const auto first_section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto second_section =
      road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto segment = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), first_section});
  ROAD_CONTRACT_EXPECT(segment.ok, segment.error);
  SavedRoadGraph graph = state.graph();
  ROAD_CONTRACT_EXPECT(!graph.corridors.empty() &&
                           graph.corridors.front().layout_template_id ==
                               first_section,
                       "corridor default template fixture is incomplete");
  const auto baseline = generation::generate_road(graph);
  ROAD_CONTRACT_EXPECT(baseline.ok, baseline.error);
  change_row(graph.corridors, graph.corridors.front().id,
             [second_section](auto& item) { item.layout_template_id = second_section; });
  const auto changed_default = generation::generate_road(graph);
  ROAD_CONTRACT_EXPECT(changed_default.ok, changed_default.error);
  ROAD_CONTRACT_EXPECT(
      derived_observation(changed_default.value) ==
          derived_observation(baseline.value),
      "corridor layout_template_id reinterpreted existing segment geometry");
  const auto source = std::find_if(
      graph.segments.begin(), graph.segments.end(),
      [id = segment.value](const RoadSegment& item) { return item.id == id; });
  ROAD_CONTRACT_EXPECT(source != graph.segments.end() &&
                           source->layout_template == first_section,
                       "test changed the segment template instead of the corridor default");
  return true;
}

bool generate_is_deterministic(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 0.0}, {32.0, 24.0})}), section, base.value, 20.0});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  const std::string first = derived_observation(state.derived());
  const auto saved = state.Save();
  ROAD_CONTRACT_EXPECT(saved.ok, saved.error);
  const auto reloaded = RoadState::Load(saved.value);
  ROAD_CONTRACT_EXPECT(reloaded.ok, reloaded.error);
  ROAD_CONTRACT_EXPECT(derived_observation(reloaded.value.derived()) == first,
                       "generate from the same authoritative state was not deterministic");
  return true;
}

bool same_boundaries(const std::vector<SectionBoundarySample>& a,
                     const std::vector<SectionBoundarySample>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t index = 0; index < a.size(); ++index) {
    if (a[index].boundary_id != b[index].boundary_id ||
        a[index].role != b[index].role ||
        a[index].lateral_m != b[index].lateral_m ||
        a[index].height_m != b[index].height_m ||
        a[index].marking != b[index].marking) {
      return false;
    }
  }
  return true;
}

bool connection_section_and_gate_have_single_owners(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 0.0}, {32.0, 24.0})}), section, base.value, 20.0});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);

  const DerivedRoad& derived = state.derived();
  for (const ResolvedConnection& connection : derived.connections) {
    ROAD_CONTRACT_EXPECT(connection.approaches.size() == connection.ordered_approaches.size(),
                         "resolved approaches and deterministic order differ in size");
    for (const ResolvedApproach& approach : connection.approaches) {
      ROAD_CONTRACT_EXPECT(
          std::count_if(connection.approaches.begin(), connection.approaches.end(),
                        [&approach](const ResolvedApproach& candidate) {
                          return candidate.key == approach.key;
                        }) == 1,
          "ApproachKey has more than one resolved row");
    }
  }
  for (const ResolvedConnection& connection : derived.connections) {
    for (const ResolvedApproach& approach : connection.approaches) {
      const DerivedSegment* segment = FindDerivedSegment(derived, approach.key.segment_id);
      ROAD_CONTRACT_EXPECT(segment != nullptr, "approach segment is missing");
      ROAD_CONTRACT_EXPECT(
          std::count(segment->semantic_segment_distances_m.begin(),
                     segment->semantic_segment_distances_m.end(),
                     approach.gate_segment_distance_m) == 1,
          "gate distance is not a unique semantic distance");
      ROAD_CONTRACT_EXPECT(
          std::count_if(segment->sections.begin(), segment->sections.end(),
                        [&approach](const SectionEvaluation& section) {
                          return section.segment_distance_m == approach.gate_segment_distance_m;
                        }) == 1,
          "gate distance has no unique section evaluation");
      const SectionEvaluation* section = FindSectionAt(*segment, approach.gate_segment_distance_m);
      ROAD_CONTRACT_EXPECT(section != nullptr, "gate section evaluation is missing");
      ROAD_CONTRACT_EXPECT(same_boundaries(approach.gate.boundaries, section->boundaries),
                           "gate boundaries differ from their section evaluation");
    }
  }
  return true;
}

std::vector<ApproachKey> sorted_gate_keys(const DerivedRoad& derived) {
  std::vector<ApproachKey> keys{};
  for (const ConnectionGate& gate : road_test_view::gates(derived)) keys.push_back(gate.approach);
  std::sort(keys.begin(), keys.end(), [](const ApproachKey& a, const ApproachKey& b) {
    if (a.node_id != b.node_id) return a.node_id < b.node_id;
    if (a.segment_id != b.segment_id) return a.segment_id < b.segment_id;
    return static_cast<int>(a.endpoint_role) < static_cast<int>(b.endpoint_role);
  });
  return keys;
}

bool approach_identity_survives_geometry_changes(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);
  const RoadNodeId shared = state.graph().segments.front().node_b;
  const auto second = state.AddSegmentConnectedTo(
      AddSegmentConnectedToRequest{
          MakePath({MakeLine({20.0, 0.0}, {32.0, 16.0})}), section, shared});
  ROAD_CONTRACT_EXPECT(second.ok, second.error);
  const std::vector<ApproachKey> before = sorted_gate_keys(state.derived());
  ROAD_CONTRACT_EXPECT(before.size() == 2 && before[0] != before[1],
                       "connected approaches collapsed to one identity");

  const RoadSegment& segment = state.graph().segments.front();
  const auto moved = state.MoveNode(MoveNodeRequest{segment.node_a, {-1.0, 1.0}});
  ROAD_CONTRACT_EXPECT(moved.ok, moved.error);
  ROAD_CONTRACT_EXPECT(sorted_gate_keys(state.derived()) == before,
                       "MoveNode changed ApproachKey identity");
  const Path* alignment = FindCanonicalAlignment(state.derived(), first.value);
  ROAD_CONTRACT_EXPECT(alignment != nullptr, "edited approach alignment is missing");
  const auto shape = SegmentShapeFromPath(*alignment);
  ROAD_CONTRACT_EXPECT(shape.ok, shape.error);
  SegmentShape edited = shape.value;
  edited.start_handle.y += 0.25;
  const auto changed = state.EditSegmentShape(EditSegmentShapeRequest{first.value, edited});
  ROAD_CONTRACT_EXPECT(changed.ok, changed.error);
  ROAD_CONTRACT_EXPECT(sorted_gate_keys(state.derived()) == before,
                       "EditSegmentShape changed ApproachKey identity");
  return true;
}

bool same_angle_approaches_part_by_side(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({-20.0, 0.0}, {0.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(base.ok, base.error);
  const RoadNodeId shared = state.graph().segments.front().node_b;
  const auto upper = state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
      MakePath({MakeBezier({0.0, 0.0}, {5.0, 0.0}, {15.0, 10.0}, {20.0, 20.0})}),
      section, shared});
  ROAD_CONTRACT_EXPECT(upper.ok, upper.error);
  const auto lower = state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
      MakePath({MakeBezier({0.0, 0.0}, {5.0, 0.0}, {15.0, -10.0}, {20.0, -20.0})}),
      section, shared});
  ROAD_CONTRACT_EXPECT(lower.ok, lower.error);
  const ResolvedConnection* decision = FindResolvedConnection(state.derived(), shared);
  ROAD_CONTRACT_EXPECT(decision != nullptr && decision->ordered_approaches.size() == 3,
                       "same-angle junction decision is missing");
  const auto upper_position =
      std::find(decision->ordered_approaches.begin(), decision->ordered_approaches.end(),
                ApproachKey{shared, upper.value, EndpointRole::kStart});
  const auto lower_position =
      std::find(decision->ordered_approaches.begin(), decision->ordered_approaches.end(),
                ApproachKey{shared, lower.value, EndpointRole::kStart});
  ROAD_CONTRACT_EXPECT(upper_position != decision->ordered_approaches.end() &&
                           lower_position != decision->ordered_approaches.end(),
                       "same-angle approaches are absent from the order");
  const auto next = upper_position + 1 == decision->ordered_approaches.end()
                        ? decision->ordered_approaches.begin()
                        : upper_position + 1;
  ROAD_CONTRACT_EXPECT(next != lower_position,
                       "the road that parts to the left is ordered as the right one");
  for (const Mesh& mesh : state.derived().junction_meshes) {
    for (std::size_t face = 0; face + 2 < mesh.indices.size(); face += 3) {
      const Vec3d& a = mesh.vertices[mesh.indices[face]];
      const Vec3d& b = mesh.vertices[mesh.indices[face + 1]];
      const Vec3d& c = mesh.vertices[mesh.indices[face + 2]];
      ROAD_CONTRACT_EXPECT(
          (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) >= -1e-9,
          "the surface where same-angle roads part is folded");
    }
  }
  RoadState swapped{};
  const auto swapped_section =
      road_fixture::AddLayout(swapped, road_fixture::BidirectionalLayout(0));
  const auto swapped_base = swapped.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({-20.0, 0.0}, {0.0, 0.0})}), swapped_section});
  ROAD_CONTRACT_EXPECT(swapped_base.ok, swapped_base.error);
  const RoadNodeId swapped_node = swapped.graph().segments.front().node_b;
  for (const double side : {-1.0, 1.0}) {
    const auto branch = swapped.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
        MakePath({MakeBezier({0.0, 0.0}, {5.0, 0.0}, {15.0, 10.0 * side},
                             {20.0, 20.0 * side})}),
        swapped_section, swapped_node});
    ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  }
  const auto area = [](const RoadState& value) {
    double total = 0.0;
    for (const Mesh& mesh : value.derived().junction_meshes) {
      for (std::size_t face = 0; face + 2 < mesh.indices.size(); face += 3) {
        const Vec3d& a = mesh.vertices[mesh.indices[face]];
        const Vec3d& b = mesh.vertices[mesh.indices[face + 1]];
        const Vec3d& c = mesh.vertices[mesh.indices[face + 2]];
        total += 0.5 * std::abs((b.x - a.x) * (c.y - a.y) -
                                (b.y - a.y) * (c.x - a.x));
      }
    }
    return total;
  };
  ROAD_CONTRACT_EXPECT(area(state) > 1.0 &&
                           std::abs(area(state) - area(swapped)) <= 1e-6,
                       "the drawing order changes where same-angle roads part");
  const auto covering = state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
      MakePath({MakeLine({0.0, 0.0}, {-15.0, 0.0})}), section, shared});
  ROAD_CONTRACT_EXPECT(!covering.ok && covering.failure_category ==
                                           CommitFailureCategory::kNotImplemented,
                       "a road drawn over another one was accepted");
  const auto saved = state.Save();
  const auto loaded = saved.ok ? RoadState::Load(saved.value) : Result<RoadState>{};
  ROAD_CONTRACT_EXPECT(loaded.ok, "same-angle state did not round-trip");
  const ResolvedConnection* loaded_decision =
      FindResolvedConnection(loaded.value.derived(), shared);
  ROAD_CONTRACT_EXPECT(loaded_decision != nullptr &&
                           loaded_decision->ordered_approaches ==
                               decision->ordered_approaches,
                       "same-angle approach order is not deterministic");

  std::istringstream archive(saved.value);
  std::vector<std::string> prefix{};
  std::vector<std::vector<std::string>> segment_blocks{};
  std::vector<std::string> suffix{};
  std::string line;
  bool in_segments = false;
  bool after_segments = false;
  while (std::getline(archive, line)) {
    if (line.starts_with("segment=")) {
      in_segments = true;
      segment_blocks.push_back({line});
    } else if (in_segments &&
               (line.starts_with("segment_shape=") ||
                line.starts_with("segment_knot="))) {
      segment_blocks.back().push_back(line);
    } else if (!in_segments) {
      prefix.push_back(line);
    } else {
      after_segments = true;
      suffix.push_back(line);
    }
    if (after_segments) in_segments = true;
  }
  std::ostringstream reordered_archive;
  for (const std::string& value : prefix) reordered_archive << value << '\n';
  for (auto block = segment_blocks.rbegin(); block != segment_blocks.rend(); ++block) {
    for (const std::string& value : *block) reordered_archive << value << '\n';
  }
  for (const std::string& value : suffix) reordered_archive << value << '\n';
  const auto reordered = RoadState::Load(reordered_archive.str());
  ROAD_CONTRACT_EXPECT(reordered.ok, "reordered segment archive did not load");
  const ResolvedConnection* reordered_decision =
      FindResolvedConnection(reordered.value.derived(), shared);
  ROAD_CONTRACT_EXPECT(reordered_decision != nullptr &&
                           reordered_decision->ordered_approaches ==
                               decision->ordered_approaches,
                       "segment storage order changed deterministic approach order");
  return true;
}

bool unsupported_connection_section_is_atomic(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  RoadLayoutTemplate walkway_only{};
  walkway_only.junction_paint = road_fixture::PaintAtJunctions();
  walkway_only.road_class = city::road::RoadClass::kCollector;
  walkway_only.strips = {
      RoadLayoutStrip{10, StripFunction::kSidewalk, 2.0, 0.01,
                      builtin_surface_styles::kSidewalk},
      RoadLayoutStrip{20, StripFunction::kSidewalk, 2.0, -0.01,
                      builtin_surface_styles::kSidewalk},
  };
  walkway_only.boundaries = road_fixture::WithPlainEnds({
      road_fixture::PaintedLineBoundary(160, BoundaryRole::kOuterEdge, {})});
  walkway_only.alignment_offset_from_left_m =
      road_fixture::CentredAlignmentOffset(walkway_only);
  const auto template_id = state.AddRoadLayoutTemplate(
      AddRoadLayoutTemplateRequest{std::move(walkway_only)});
  ROAD_CONTRACT_EXPECT(template_id.ok,
                       "walkway-only junction fixture could not be created");
  const auto base = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({-20.0, 0.0}, {0.0, 0.0})}),
                        template_id.value});
  ROAD_CONTRACT_EXPECT(base.ok, base.error);
  const RoadNodeId shared = state.graph().segments.front().node_b;
  ROAD_CONTRACT_EXPECT(
      expect_failed_unchanged(
          state,
          [&] {
            return state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
                MakePath({MakeLine({0.0, 0.0}, {20.0, 20.0})}),
                template_id.value, shared});
          },
          "unsupported degree-two section", failure),
      failure);
  return true;
}

bool derived_segment_owns_all_semantic_distances(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto three_lane = road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
  const Path alignment = MakePath({
      MakeLine({0.0, 0.0}, {20.0, 0.0}),
      MakeLine({20.0, 0.0}, {50.0, 0.0}),
  });
  const auto segment = state.AddSegment(AddSegmentRequest{alignment, section});
  ROAD_CONTRACT_EXPECT(segment.ok, segment.error);
  // A transition anywhere inside a segment is saved data, so the fixture writes
  // one and asks generation for the distances it must carry.
  SavedRoadGraph graph = state.graph();
  change_row(graph.segments, segment.value, [](RoadSegment& item) { item.transition = 9001; });
  graph.transitions.insert(RoadLayoutTransition{
      9001, section, three_lane, DistanceRef{DistanceRefKind::kFromStart, 5.0},
      DistanceRef{DistanceRefKind::kFromStart, 20.0}, TransitionAnchor::kCenter,
      0, {RoadLayoutTransitionRule{35, TransitionAction::kTaperIn}}});
  const auto generated = generation::generate_road(graph);
  ROAD_CONTRACT_EXPECT(generated.ok, generated.error);
  const DerivedSegment* derived_segment =
      FindDerivedSegment(generated.value, segment.value);
  ROAD_CONTRACT_EXPECT(derived_segment != nullptr, "derived segment is missing");
  for (const double distance : std::array<double, 4>{0.0, 5.0, 20.0, 50.0}) {
    ROAD_CONTRACT_EXPECT(
        std::count(derived_segment->semantic_segment_distances_m.begin(),
                   derived_segment->semantic_segment_distances_m.end(), distance) == 1,
        "required endpoint/span/transition semantic distance is missing or duplicated");
    ROAD_CONTRACT_EXPECT(
        std::count_if(derived_segment->sections.begin(),
                      derived_segment->sections.end(),
                      [distance](const SectionEvaluation& section) {
                        return section.segment_distance_m == distance;
                      }) == 1,
        "semantic distance has no unique section evaluation");
  }
  ROAD_CONTRACT_EXPECT(
      std::is_sorted(derived_segment->semantic_segment_distances_m.begin(),
                     derived_segment->semantic_segment_distances_m.end()),
      "semantic distances are not sorted");
  return true;
}

// Distances along a corridor. What these tests fix is that a corridor distance
// keeps its world position across edits, not how the samples are produced.
std::vector<double> corridor_sample_distances(const DerivedRoad& derived,
                                              const RoadCorridor& corridor,
                                              double step_m) {
  double total = 0.0;
  for (const DirectedSegmentRef& ref : corridor.segments) {
    const DerivedSegment* segment = FindDerivedSegment(derived, ref.segment_id);
    if (segment == nullptr) return {};
    total += segment->length_m;
  }
  std::vector<double> distances{};
  for (double value = 0.0; value <= total + 1e-9; value += step_m) {
    distances.push_back(std::min(value, total));
  }
  return distances;
}

// Editing one road must not move a road that shares nothing with it. The far
// corridor is compared bit-for-bit, not within a tolerance.
// Bit-for-bit comparison of two alignments. Locality is not a tolerance.
bool same_alignment_bits(const Path& before, const Path& after) {
  if (before.spans.size() != after.spans.size()) return false;
  for (std::size_t index = 0; index < before.spans.size(); ++index) {
    const BezierSpan& a = before.spans[index];
    const BezierSpan& b = after.spans[index];
    const std::array<double, 8> lhs{a.p0.x, a.p0.y, a.p1.x, a.p1.y, a.p2.x, a.p2.y, a.p3.x, a.p3.y};
    const std::array<double, 8> rhs{b.p0.x, b.p0.y, b.p1.x, b.p1.y, b.p2.x, b.p2.y, b.p3.x, b.p3.y};
    for (std::size_t i = 0; i < lhs.size(); ++i) {
      if (std::bit_cast<std::uint64_t>(lhs[i]) != std::bit_cast<std::uint64_t>(rhs[i])) return false;
    }
  }
  return true;
}

bool add_lane_leaves_unrelated_corridors_bit_identical(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto widened = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(widened.ok, widened.error);
  const RoadCorridor* corridor = FindCorridorForSegment(state.graph(), widened.value);
  ROAD_CONTRACT_EXPECT(corridor != nullptr, "widened corridor is missing");
  const RoadCorridorId corridor_id = corridor->id;

  const auto far_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({500.0, 500.0}, {540.0, 500.0})}), section});
  ROAD_CONTRACT_EXPECT(far_road.ok, far_road.error);
  const Path* far_before = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_before != nullptr, "unrelated alignment is missing");
  const Path snapshot = *far_before;

  AddLaneRequest request{};
  request.corridor_id = corridor_id;
  request.direction = LaneTravelDirection::kAlongSegment;
  request.side = RoadSide::kLeft;
  request.transition_start = SegmentPosition{widened.value, 0.25};
  request.transition_complete = SegmentPosition{widened.value, 0.75};
  const RoadSegment* widened_segment = nullptr;
  for (const RoadSegment& segment : state.graph().segments) {
    if (segment.id == widened.value) widened_segment = &segment;
  }
  ROAD_CONTRACT_EXPECT(widened_segment != nullptr, "widened segment is missing");
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_CONTRACT_EXPECT(added.ok, added.error);

  const Path* far_after = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_after != nullptr, "unrelated alignment disappeared");
  ROAD_CONTRACT_EXPECT(same_alignment_bits(snapshot, *far_after),
                       "adding a lane moved an unrelated corridor");
  return true;
}

bool template_edit_reaches_only_roads_using_that_template(std::string& failure) {
  RoadState state{};
  const auto three_lane = road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto edited_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(edited_road.ok, edited_road.error);
  const auto other_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({500.0, 500.0}, {540.0, 500.0})}), three_lane});
  ROAD_CONTRACT_EXPECT(other_road.ok, other_road.error);

  const auto section_width = [&state](RoadSegmentId id) {
    const DerivedSegment* segment = FindDerivedSegment(state.derived(), id);
    if (segment == nullptr || segment->sections.empty()) return 0.0;
    const auto& boundaries = segment->sections.front().boundaries;
    if (boundaries.size() < 2) return 0.0;
    return boundaries.back().lateral_m - boundaries.front().lateral_m;
  };
  const double edited_before = section_width(edited_road.value);
  const double other_before = section_width(other_road.value);
  ROAD_CONTRACT_EXPECT(edited_before > 0.0 && other_before > 0.0,
                       "section widths were not derived");

  RoadLayoutTemplate wider = road_fixture::BidirectionalLayout(section);
  for (auto& strip : wider.strips) strip.width_m += 0.5;
  const auto applied = state.EditRoadLayoutTemplate(EditRoadLayoutTemplateRequest{wider});
  ROAD_CONTRACT_EXPECT(applied.ok, applied.error);

  ROAD_CONTRACT_EXPECT(section_width(edited_road.value) > edited_before,
                       "shared template edit did not reach the road using it");
  ROAD_CONTRACT_EXPECT(
      std::bit_cast<std::uint64_t>(section_width(other_road.value)) ==
          std::bit_cast<std::uint64_t>(other_before),
      "shared template edit changed a road using another template");
  return true;
}

bool segment_delete_leaves_unrelated_corridors_bit_identical(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto doomed = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(doomed.ok, doomed.error);
  const auto far_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({500.0, 500.0}, {540.0, 500.0})}), section});
  ROAD_CONTRACT_EXPECT(far_road.ok, far_road.error);
  const Path* far_before = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_before != nullptr, "unrelated alignment is missing");
  const Path snapshot = *far_before;

  const auto deleted = state.DeleteSegment(DeleteSegmentRequest{doomed.value});
  ROAD_CONTRACT_EXPECT(deleted.ok, deleted.error);

  const Path* far_after = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_after != nullptr, "unrelated alignment disappeared");
  ROAD_CONTRACT_EXPECT(same_alignment_bits(snapshot, *far_after),
                       "deleting a road moved an unrelated corridor");
  return true;
}

bool node_move_leaves_unrelated_corridors_bit_identical(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto near_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(near_road.ok, near_road.error);
  const auto far_road = state.AddSegment(
      AddSegmentRequest{MakePath({MakeLine({500.0, 500.0}, {540.0, 500.0})}), section});
  ROAD_CONTRACT_EXPECT(far_road.ok, far_road.error);

  const Path* far_before_path = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_before_path != nullptr, "unrelated alignment is missing");
  const Path far_before = *far_before_path;

  const RoadSegment* near_segment = nullptr;
  for (const RoadSegment& segment : state.graph().segments) {
    if (segment.id == near_road.value) near_segment = &segment;
  }
  ROAD_CONTRACT_EXPECT(near_segment != nullptr, "edited segment is missing");
  const auto moved = state.MoveNode(MoveNodeRequest{near_segment->node_b, {40.0, 12.0}});
  ROAD_CONTRACT_EXPECT(moved.ok, moved.error);

  const Path* far_after = FindCanonicalAlignment(state.derived(), far_road.value);
  ROAD_CONTRACT_EXPECT(far_after != nullptr, "unrelated alignment disappeared");
  ROAD_CONTRACT_EXPECT(far_after->spans.size() == far_before.spans.size(),
                       "unrelated corridor changed its span count");
  for (std::size_t index = 0; index < far_before.spans.size(); ++index) {
    const BezierSpan& before = far_before.spans[index];
    const BezierSpan& after = far_after->spans[index];
    ROAD_CONTRACT_EXPECT(
        std::bit_cast<std::uint64_t>(before.p0.x) == std::bit_cast<std::uint64_t>(after.p0.x) &&
            std::bit_cast<std::uint64_t>(before.p0.y) == std::bit_cast<std::uint64_t>(after.p0.y) &&
            std::bit_cast<std::uint64_t>(before.p1.x) == std::bit_cast<std::uint64_t>(after.p1.x) &&
            std::bit_cast<std::uint64_t>(before.p1.y) == std::bit_cast<std::uint64_t>(after.p1.y) &&
            std::bit_cast<std::uint64_t>(before.p2.x) == std::bit_cast<std::uint64_t>(after.p2.x) &&
            std::bit_cast<std::uint64_t>(before.p2.y) == std::bit_cast<std::uint64_t>(after.p2.y) &&
            std::bit_cast<std::uint64_t>(before.p3.x) == std::bit_cast<std::uint64_t>(after.p3.x) &&
            std::bit_cast<std::uint64_t>(before.p3.y) == std::bit_cast<std::uint64_t>(after.p3.y),
        "moving a node moved an unrelated corridor");
  }
  return true;
}

bool corridor_distance_crosses_segment_boundaries(
    std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const Path path = MakePath({
      MakeLine({0.0, 0.0}, {15.0, 0.0}),
  });
  const auto added = state.AddSegment(AddSegmentRequest{path, section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const RoadSegment first_segment = state.graph().segments.front();
  const RoadCorridorId corridor_id = state.graph().corridors.front().id;
  const auto extended = state.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{
          corridor_id, first_segment.node_b,
          MakePath({MakeLine({15.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(extended.ok, extended.error);
  ROAD_CONTRACT_EXPECT(state.graph().corridors.size() == 1 &&
                           state.graph().corridors.front().segments.size() == 2,
                       "confirmed extension did not create one two-segment corridor");
  const RoadCorridor& corridor = state.graph().corridors.front();
  const auto boundary = ResolveCorridorDistance(
      state.graph(), state.derived(),
      CorridorDistanceRef{corridor.id, 15.0});
  ROAD_CONTRACT_EXPECT(
      boundary.ok &&
          boundary.value.segment_id == corridor.segments[1].segment_id &&
          std::abs(boundary.value.segment_distance_m) <= 1e-9,
      "internal corridor boundary did not resolve to following local zero");
  SavedRoadGraph reversed_graph = state.graph();
  change_row(reversed_graph.corridors, corridor.id, [](auto& item) {
    std::reverse(item.segments.begin(), item.segments.end());
    for (DirectedSegmentRef& ref : item.segments) ref.reversed = true;
  });
  const auto reversed_derived = city::road::generation::generate_road(reversed_graph);
  ROAD_CONTRACT_EXPECT(reversed_derived.ok, reversed_derived.error);
  const auto reversed_start = ResolveCorridorDistance(
      reversed_graph, reversed_derived.value,
      CorridorDistanceRef{corridor.id, 0.0});
  const DerivedSegment* original_last =
      FindDerivedSegment(reversed_derived.value,
                         reversed_graph.corridors.front().segments.front().segment_id);
  ROAD_CONTRACT_EXPECT(
      reversed_start.ok && original_last != nullptr &&
          reversed_start.value.reversed &&
          std::abs(reversed_start.value.segment_distance_m -
                   original_last->length_m) <= 1e-9,
      "reversed corridor start did not resolve to segment end");
  return true;
}

bool branch_and_tail_extension_preserve_existing_corridor(
    std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {15.0, 0.0})}),
      section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const RoadSegment initial_segment = state.graph().segments.front();
  const RoadCorridorId initial_corridor_id =
      state.graph().corridors.front().id;
  const auto initial_extension = state.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{
          initial_corridor_id, initial_segment.node_b,
          MakePath({MakeLine({15.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(initial_extension.ok, initial_extension.error);
  const RoadCorridor main_before = state.graph().corridors.front();
  std::map<RoadSegmentId, std::string> alignments_before{};
  for (const DirectedSegmentRef& ref : main_before.segments) {
    const Path* path = FindCanonicalAlignment(state.derived(), ref.segment_id);
    ROAD_CONTRACT_EXPECT(path != nullptr, "main alignment is missing");
    alignments_before.emplace(ref.segment_id, path_observation(*path));
  }
  const auto periodic_before = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), main_before.id), 10.0);
  ROAD_CONTRACT_EXPECT(!periodic_before.empty(), "main corridor produced no sample distances");

  const RoadSegment& first =
      *std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                    [id = main_before.segments.front().segment_id](
                        const RoadSegment& segment) { return segment.id == id; });
  const auto branch = state.AddSegmentConnectedTo(AddSegmentConnectedToRequest{
      MakePath({MakeLine({15.0, 0.0}, {15.0, 20.0})}), section, first.node_b});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  const RoadCorridor* main_after_branch =
      FindRoadCorridor(state.graph(), main_before.id);
  ROAD_CONTRACT_EXPECT(
      main_after_branch != nullptr &&
          main_after_branch->segments == main_before.segments &&
          state.graph().corridors.size() == 2,
      "branch changed the main corridor or was inserted into it");
  const auto periodic_after_branch = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), main_before.id), 10.0);
  ROAD_CONTRACT_EXPECT(
      periodic_after_branch == periodic_before,
      "branch changed main corridor periodic placement");

  const DirectedSegmentRef tail_ref = main_after_branch->segments.back();
  const RoadSegment& tail =
      *std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                    [id = tail_ref.segment_id](const RoadSegment& segment) {
                      return segment.id == id;
                    });
  const RoadNodeId tail_node = tail_ref.reversed ? tail.node_a : tail.node_b;
  const auto extended = state.ExtendCorridorFromEnd(
      ExtendCorridorFromEndRequest{
          main_before.id, tail_node,
          MakePath({MakeLine({40.0, 0.0}, {60.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(extended.ok, extended.error);
  for (const auto& [segment_id, observation] : alignments_before) {
    const Path* path = FindCanonicalAlignment(state.derived(), segment_id);
    ROAD_CONTRACT_EXPECT(
        path != nullptr && path_observation(*path) == observation,
        "tail extension changed an existing segment alignment");
  }
  const auto periodic_after_extension = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), main_before.id), 10.0);
  ROAD_CONTRACT_EXPECT(
      periodic_after_extension.size() >= periodic_before.size() &&
          std::equal(periodic_before.begin(), periodic_before.end(),
                     periodic_after_extension.begin()),
      "tail extension moved existing periodic placement distances");
  const RoadCorridor main_before_branch_delete =
      *FindRoadCorridor(state.graph(), main_before.id);
  const auto periodic_before_branch_delete = periodic_after_extension;
  const auto deleted_branch =
      state.DeleteSegment(DeleteSegmentRequest{branch.value});
  ROAD_CONTRACT_EXPECT(deleted_branch.ok, deleted_branch.error);
  const RoadCorridor* main_after_branch_delete =
      FindRoadCorridor(state.graph(), main_before.id);
  const auto periodic_after_branch_delete = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), main_before.id), 10.0);
  ROAD_CONTRACT_EXPECT(
      main_after_branch_delete != nullptr &&
          main_after_branch_delete->segments ==
              main_before_branch_delete.segments &&
          periodic_after_branch_delete == periodic_before_branch_delete,
      "branch deletion changed the main corridor or its periodic placement");
  return true;
}

bool split_preserves_corridor_distance_and_world_position(
    std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(AddSegmentRequest{
      MakePath({MakeBezier({0.0, 0.0}, {12.0, 8.0}, {28.0, -8.0},
                           {40.0, 0.0})}),
      1});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const RoadCorridor& before_corridor = state.graph().corridors.front();
  const RoadCorridorId corridor_id = before_corridor.id;
  const auto distances_before = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), before_corridor.id), 5.0);
  ROAD_CONTRACT_EXPECT(!distances_before.empty(), "corridor produced no sample distances");
  std::vector<Vec2d> world_before{};
  for (const double distance : distances_before) {
    const auto resolved = ResolveCorridorDistance(
        state.graph(), state.derived(),
        CorridorDistanceRef{corridor_id, distance});
    ROAD_CONTRACT_EXPECT(resolved.ok, resolved.error);
    const Path* alignment =
        FindCanonicalAlignment(state.derived(), resolved.value.segment_id);
    ROAD_CONTRACT_EXPECT(alignment != nullptr,
                         "split baseline alignment is missing");
    const auto point =
        EvaluatePath(*alignment, resolved.value.segment_distance_m);
    ROAD_CONTRACT_EXPECT(point.ok, point.error);
    world_before.push_back(point.value);
  }
  const auto split =
      state.SplitSegmentAtDistance(SplitSegmentAtDistanceRequest{added.value,
                                                               17.0});
  ROAD_CONTRACT_EXPECT(split.ok, split.error);
  const RoadCorridor& after_corridor = state.graph().corridors.front();
  ROAD_CONTRACT_EXPECT(after_corridor.id == corridor_id &&
                           after_corridor.segments.size() == 2,
                       "split changed corridor identity or segment count");
  const auto distances_after = corridor_sample_distances(state.derived(), *FindRoadCorridor(state.graph(), after_corridor.id), 5.0);
  ROAD_CONTRACT_EXPECT(distances_after == distances_before,
                       "split changed corridor periodic distances");
  for (std::size_t index = 0; index < distances_after.size(); ++index) {
    const auto resolved = ResolveCorridorDistance(
        state.graph(), state.derived(),
        CorridorDistanceRef{after_corridor.id, distances_after[index]});
    ROAD_CONTRACT_EXPECT(resolved.ok, resolved.error);
    const Path* alignment =
        FindCanonicalAlignment(state.derived(), resolved.value.segment_id);
    ROAD_CONTRACT_EXPECT(alignment != nullptr,
                         "split result alignment is missing");
    const auto point =
        EvaluatePath(*alignment, resolved.value.segment_distance_m);
    const double drift =
        point.ok ? std::hypot(point.value.x - world_before[index].x,
                              point.value.y - world_before[index].y)
                 : std::numeric_limits<double>::infinity();
    ROAD_CONTRACT_EXPECT(
        point.ok && drift <= 1e-6,
        "split changed a corridor-distance world position by " +
            std::to_string(drift));
  }
  return true;
}

bool standard_delete_removes_only_requested_segment(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(first.ok, first.error);
  const RoadCorridorId corridor_id = state.graph().corridors.front().id;
  const RoadNodeId first_end = state.graph().segments.front().node_b;
  const auto middle = state.ExtendCorridorFromEnd(ExtendCorridorFromEndRequest{
      corridor_id, first_end,
      MakePath({MakeLine({20.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(middle.ok, middle.error);
  const RoadNodeId middle_end =
      std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                   [id = middle.value](const RoadSegment& segment) {
                     return segment.id == id;
                   })
          ->node_b;
  const auto last = state.ExtendCorridorFromEnd(ExtendCorridorFromEndRequest{
      corridor_id, middle_end,
      MakePath({MakeLine({40.0, 0.0}, {60.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(last.ok, last.error);
  const Path* first_before =
      FindCanonicalAlignment(state.derived(), first.value);
  const Path* last_before =
      FindCanonicalAlignment(state.derived(), last.value);
  ROAD_CONTRACT_EXPECT(first_before != nullptr && last_before != nullptr,
                       "standard deletion baseline alignment is missing");
  const std::string first_shape = path_observation(*first_before);
  const std::string last_shape = path_observation(*last_before);

  const auto deleted =
      state.DeleteSegment(DeleteSegmentRequest{middle.value});
  ROAD_CONTRACT_EXPECT(deleted.ok, deleted.error);
  ROAD_CONTRACT_EXPECT(
      state.graph().segments.size() == 2 &&
          std::none_of(state.graph().segments.begin(),
                       state.graph().segments.end(),
                       [id = middle.value](const RoadSegment& segment) {
                         return segment.id == id;
                       }),
      "standard deletion removed more or less than the requested RoadSegment");
  ROAD_CONTRACT_EXPECT(
      state.graph().corridors.size() == 2 &&
          state.graph().corridors.front().id == corridor_id,
      "middle segment deletion did not deterministically split its corridor");
  const Path* first_after =
      FindCanonicalAlignment(state.derived(), first.value);
  const Path* last_after =
      FindCanonicalAlignment(state.derived(), last.value);
  ROAD_CONTRACT_EXPECT(
      first_after != nullptr && last_after != nullptr &&
          path_observation(*first_after) == first_shape &&
          path_observation(*last_after) == last_shape,
      "standard deletion changed an unrelated segment shape");
  return true;
}

bool standard_delete_preserves_unrelated_approach_override(
    std::string& failure) {
  RoadState authored{};
  const auto authored_section = road_fixture::AddLayout(authored, road_fixture::BidirectionalLayout(0));
  const auto main = authored.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), authored_section});
  ROAD_CONTRACT_EXPECT(main.ok, main.error);
  const auto branch = authored.AddSegmentConnectedToSegment(
      AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 0.0}, {20.0, 24.0})}), authored_section,
          main.value, 20.0});
  ROAD_CONTRACT_EXPECT(branch.ok, branch.error);
  const auto branch_segment =
      std::find_if(authored.graph().segments.begin(), authored.graph().segments.end(),
                   [id = branch.value](const RoadSegment& segment) {
                     return segment.id == id;
                   });
  ROAD_CONTRACT_EXPECT(branch_segment != authored.graph().segments.end(),
                       "branch segment is missing before standard deletion");
  const auto connection =
      std::find_if(authored.derived().connections.begin(),
                   authored.derived().connections.end(),
                   [node_id = branch_segment->node_a](
                       const ResolvedConnection& value) {
                     return value.node_id == node_id;
                   });
  ROAD_CONTRACT_EXPECT(connection != authored.derived().connections.end(),
                       "branch connection is missing before standard deletion");
  const auto retained_approach =
      std::find_if(connection->approaches.begin(), connection->approaches.end(),
                   [branch_id = branch.value](const ResolvedApproach& value) {
                     return value.key.segment_id != branch_id;
                   });
  ROAD_CONTRACT_EXPECT(retained_approach != connection->approaches.end(),
                       "main-road approach is missing before branch deletion");
  const ApproachKey retained_key = retained_approach->key;
  const auto authored_saved = authored.Save();
  ROAD_CONTRACT_EXPECT(authored_saved.ok, authored_saved.error);
  SavedRoadGraph graph = authored.graph();
  graph.approach_geometry_overrides.insert(ApproachGeometryOverride{
      retained_key, {}, ManualDoubleOverride{true, 0.1}});
  const auto archived =
      persistence::SaveRoad(graph, next_id_observation(authored_saved.value));
  ROAD_CONTRACT_EXPECT(archived.ok, archived.error);
  auto loaded = RoadState::Load(archived.value);
  ROAD_CONTRACT_EXPECT(loaded.ok, loaded.error);
  RoadState& state = loaded.value;

  const auto deleted = state.DeleteSegment(DeleteSegmentRequest{branch.value});
  ROAD_CONTRACT_EXPECT(deleted.ok, deleted.error);
  ROAD_CONTRACT_EXPECT(
      state.graph().approach_geometry_overrides.size() == 1 &&
          state.graph().approach_geometry_overrides.front().key == retained_key,
      "standard deletion removed an unrelated approach override");
  return true;
}
bool marking_invalid_interval_splits_polyline_runs(std::string& failure) {
  DerivedSegment segment{};
  segment.id = 77;
  segment.alignment =
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})});
  segment.length_m = 40.0;
  segment.surface_segment_distances_m = {0.0, 10.0, 20.0, 30.0, 40.0};
  for (const double distance : segment.surface_segment_distances_m) {
    SectionBoundarySample boundary{};
    boundary.boundary_id = 200;
    boundary.role = BoundaryRole::kLaneDivider;
    boundary.marking = AutoMarkingPolicy{
        true, MarkingRole::kCenterLine,
        builtin_marking_styles::kCenterLine, MarkingPlacement::kCenter, {0.20}};
    boundary.left_strip_id = 20;
    boundary.right_strip_id = 30;
    boundary.left_strip_width_m = distance == 20.0 ? 0.0 : 3.0;
    boundary.right_strip_width_m = 3.0;
    segment.sections.push_back(
        SectionEvaluation{77, distance, 1, {boundary}, {}});
  }
  const auto markings = city::road::generation::derive_segment_markings(
      SavedRoadGraph{}, segment, {});
  std::ostringstream diagnostic;
  diagnostic << "ok=" << markings.ok << " runs=" << markings.value.size();
  for (std::size_t index = 0; index < markings.value.size(); ++index) {
    const auto& points = markings.value[index].points;
    diagnostic << " run[" << index << "]=" << points.size();
    if (!points.empty()) {
      diagnostic << ':' << points.front().x << "->" << points.back().x;
    }
  }
  ROAD_CONTRACT_EXPECT(
      markings.ok && markings.value.size() == 2 &&
          markings.value[0].points.size() == 2 &&
          markings.value[1].points.size() == 2 &&
          std::abs(markings.value[0].points.back().x - 10.0) <= 1e-6 &&
          std::abs(markings.value[1].points.front().x - 30.0) <= 1e-6,
      "marking polyline bridged a degenerate interval: " + diagnostic.str());
  return true;
}

bool lane_endpoint_identity_ignores_template_order(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_CONTRACT_EXPECT(added.ok, added.error);
  const RoadSegment& segment = state.graph().segments.front();
  SavedRoadGraph reordered = state.graph();
  ROAD_CONTRACT_EXPECT(change_row(reordered.layout_templates, segment.layout_template,
                                  [](RoadLayoutTemplate& item) {
                                    std::reverse(item.lane_bands.begin(), item.lane_bands.end());
                                  }),
                       "lane endpoint template is missing");

  const LaneEndpointKey lane_key{
      segment.id, 1010, EndpointRole::kEnd};
  const auto lane = city::road::internal::find_lane_endpoint(reordered, lane_key);
  ROAD_CONTRACT_EXPECT(
      lane.segment != nullptr && lane.section != nullptr &&
          lane.lane != nullptr && lane.lane->id == 1010 &&
          lane.node_id == segment.node_b &&
          lane.lane->direction == LaneTravelDirection::kAlongSegment,
      "lane endpoint lookup depended on lane array order");

  const BoundaryEndpointKey boundary_key{
      segment.id, 200, EndpointRole::kEnd};
  const auto boundary =
      city::road::internal::find_boundary_endpoint(reordered, boundary_key);
  ROAD_CONTRACT_EXPECT(
      boundary.boundary != nullptr && boundary.boundary->boundary_id == 200 &&
          boundary.node_id == segment.node_b,
      "boundary endpoint lookup did not use stable boundary identity");
  ROAD_CONTRACT_EXPECT(
      city::road::internal::find_lane_endpoint(
          reordered, LaneEndpointKey{segment.id, 999999, EndpointRole::kEnd})
              .lane == nullptr,
      "lane endpoint lookup guessed a missing lane");
  return true;
}

bool seeded_operation_sequences_preserve_contracts(std::string& failure) {
  for (std::uint32_t seed = 1; seed <= 4; ++seed) {
    std::mt19937 random(seed);
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    for (int step = 0; step < 8; ++step) {
      const double x = static_cast<double>(step * 30);
      const double y = static_cast<double>(random() % 21) - 10.0;
      const auto added = state.AddSegment(AddSegmentRequest{
          MakePath({MakeLine({x, y}, {x + 20.0, y + static_cast<double>(random() % 5)})}), section});
      ROAD_CONTRACT_EXPECT(added.ok, "seed " + std::to_string(seed) + " AddSegment: " + added.error);
      const RoadSegment& segment = state.graph().segments.back();
      if (step % 3 == 0) {
        const auto node = std::find_if(state.graph().nodes.begin(), state.graph().nodes.end(),
                                       [&segment](const auto& item) { return item.id == segment.node_b; });
        ROAD_CONTRACT_EXPECT(node != state.graph().nodes.end(), "seed node lookup failed");
        const auto moved = state.MoveNode(MoveNodeRequest{node->id, {node->position.x, node->position.y + 0.5}});
        ROAD_CONTRACT_EXPECT(moved.ok, "seed " + std::to_string(seed) + " MoveNode: " + moved.error);
      }
      if (step % 4 == 0) {
        const Path* path = FindCanonicalAlignment(state.derived(), added.value);
        ROAD_CONTRACT_EXPECT(path != nullptr, "seed canonical alignment lookup failed");
        const auto shape = SegmentShapeFromPath(*path);
        ROAD_CONTRACT_EXPECT(shape.ok, "seed shape conversion failed");
        SegmentShape edited_shape = shape.value;
        edited_shape.start_handle.y += 0.25;
        edited_shape.end_handle.y -= 0.25;
        const auto edited = state.EditSegmentShape(EditSegmentShapeRequest{added.value, edited_shape});
        ROAD_CONTRACT_EXPECT(edited.ok, "seed " + std::to_string(seed) + " EditSegmentShape: " + edited.error);
      }
      ROAD_CONTRACT_EXPECT(ValidateGraphInvariants(state.graph(), state.derived()).ok,
                           "seed " + std::to_string(seed) + " invariant failed at step " + std::to_string(step));
      const auto saved = state.Save();
      ROAD_CONTRACT_EXPECT(saved.ok, "seed save failed");
      const auto loaded = RoadState::Load(saved.value);
      ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.Save().value == saved.value,
                           "seed " + std::to_string(seed) + " round-trip failed at step " + std::to_string(step));
      ROAD_CONTRACT_EXPECT(expect_failed_unchanged(
                               state, [&state] { return state.MoveNode(MoveNodeRequest{999999, {0.0, 0.0}}); },
                               "seed invalid MoveNode", failure),
                           failure);
    }
  }
  return true;
}

// docs/road/operation_semantics.md, drawing across another road.
bool a_road_drawn_across_another_joins_it(std::string& failure) {
  enum class Draw { kAlone, kExtend, kFromNode, kFromSegment, kBetween };
  struct Other {
    std::vector<double> at_x;
    double height_m;
    double node_y;  // Where the other roads are parted beforehand, or 0.
    std::size_t joins;
  };
  constexpr std::array draws{Draw::kAlone, Draw::kExtend, Draw::kFromNode, Draw::kFromSegment, Draw::kBetween};
  const std::array others{
      Other{{100.0}, 0.0, 0.0, 1},         Other{{100.0}, 0.9, 0.0, 1},
      Other{{100.0}, 1.1, 0.0, 0},         Other{{100.0}, 7.0, 0.0, 0},
      Other{{100.0}, 0.0, 2.0, 1},         Other{{70.0, 130.0}, 0.0, 0.0, 2},
      Other{{60.0, 100.0, 140.0}, 0.0, 2.0, 3},
  };
  std::size_t index = 0;
  for (const Draw draw : draws) {
    for (const Other& other : others) {
      for (const bool downwards : {false, true}) {
        // Straight and curved each meet every other road, both ways up.
        const bool curved = downwards == (draw == Draw::kExtend || draw == Draw::kFromSegment);
        const std::string name = "case " + std::to_string(index++) + ": ";
        RoadState state{};
        const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
        const auto add_line = [&](Vec2d a, Vec2d b, double height_m) {
          AddSegmentRequest request{MakePath({MakeLine(a, b)}), layout};
          request.start_elevation_m = request.end_elevation_m = height_m;
          return state.AddSegment(request);
        };
        const Vec2d start{0.0, 0.0};
        const Vec2d end{200.0, 0.0};
        RoadConnectionTarget from{};
        RoadConnectionTarget to{};
        if (draw == Draw::kExtend || draw == Draw::kFromNode || draw == Draw::kBetween) {
          const auto before = add_line({-60.0, 0.0}, start, 0.0);
          ROAD_CONTRACT_EXPECT(before.ok, name + before.error);
          from.node_id = state.graph().segments.find(before.value)->node_b;
        } else if (draw == Draw::kFromSegment) {
          const auto before = add_line({0.0, -60.0}, {0.0, 60.0}, 0.0);
          ROAD_CONTRACT_EXPECT(before.ok, name + before.error);
          from.segment_id = before.value;
          from.segment_distance_m = 60.0;
        }
        if (draw == Draw::kBetween) {
          const auto after = add_line({200.0, -60.0}, {200.0, 60.0}, 0.0);
          ROAD_CONTRACT_EXPECT(after.ok, name + after.error);
          to.segment_id = after.value;
          to.segment_distance_m = 60.0;
        }
        std::set<RoadSegmentId> crossed{};
        for (const double x : other.at_x) {
          const double y = downwards ? 70.0 : -70.0;
          const auto across = add_line({x, y}, {x, -y}, other.height_m);
          ROAD_CONTRACT_EXPECT(across.ok, name + across.error);
          crossed.insert(across.value);
          if (other.node_y == 0.0) continue;
          const auto rest = state.SplitSegmentAtDistance({across.value, std::abs(other.node_y - y)});
          ROAD_CONTRACT_EXPECT(rest.ok, name + rest.error);
          crossed.insert(rest.value);
        }
        const RoadState before = state;

        const Path path = MakePath({curved ? MakeBezier(start, {70.0, 6.0}, {130.0, -6.0}, end) : MakeLine(start, end)});
        const auto drawn = [&] {
          switch (draw) {
            case Draw::kAlone: return state.AddSegment({path, layout});
            case Draw::kExtend:
              return state.ExtendCorridorFromEnd(
                  {FindCorridorForSegment(state.graph(), state.graph().segments.front().id)->id, from.node_id, path,
                   layout});
            case Draw::kFromNode: return state.AddSegmentConnectedTo({path, layout, from.node_id});
            case Draw::kFromSegment:
              return state.AddSegmentConnectedToSegment({path, layout, from.segment_id, from.segment_distance_m});
            default: return state.AddSegmentBetween({path, layout, from, to});
          }
        }();
        ROAD_CONTRACT_EXPECT(drawn.ok, name + drawn.error);

        std::vector<const RoadNode*> junctions{};
        for (const RoadNode& node : state.graph().nodes)
          if (state.graph().segments.referring(node.id).size() == 4) junctions.push_back(&node);
        ROAD_CONTRACT_EXPECT(junctions.size() == other.joins,
                             name + std::to_string(junctions.size()) + " junctions");
        std::ranges::sort(junctions, {}, [](const RoadNode* node) { return node->position.x; });
        for (std::size_t each = 0; each < junctions.size(); ++each) {
          // The curve strays less than 2 m from the straight line.
          const RoadNode& node = *junctions[each];
          ROAD_CONTRACT_EXPECT(std::abs(node.position.x - other.at_x[each]) < 1e-6 &&
                                   node.elevation_m == other.height_m &&
                                   (other.node_y != 0.0 ? std::abs(node.position.y - other.node_y) < 1e-6
                                                        : std::abs(node.position.y) < (curved ? 2.0 : 1e-6)),
                               name + "joined at " + std::to_string(node.position.x) + ", " +
                                   std::to_string(node.position.y));
        }
        const RoadCorridor* corridor = FindCorridorForSegment(state.graph(), drawn.value);
        const std::size_t earlier = draw == Draw::kExtend ? 1 : 0;
        ROAD_CONTRACT_EXPECT(corridor != nullptr && corridor->segments.size() == earlier + other.joins + 1 &&
                                 corridor->segments[earlier].segment_id == drawn.value,
                             name + "the pieces are not one road");
        for (std::size_t each = earlier; each + 1 < corridor->segments.size(); ++each) {
          const RoadSegment& piece = *state.graph().segments.find(corridor->segments[each].segment_id);
          const RoadSegment& next = *state.graph().segments.find(corridor->segments[each + 1].segment_id);
          ROAD_CONTRACT_EXPECT(piece.node_b == next.node_a && piece.node_b == junctions[each - earlier]->id,
                               name + "the pieces are out of order");
        }
        const std::size_t parted = other.node_y == 0.0 ? other.joins : 0;
        ROAD_CONTRACT_EXPECT(
            static_cast<std::size_t>(std::ranges::count_if(state.last_splits(), [&](const SegmentSplit& split) {
              return crossed.contains(split.segment_id);
            })) == parted &&
                std::ranges::none_of(state.last_splits(),
                                     [&](const SegmentSplit& split) { return split.segment_id == drawn.value; }),
            name + "the splits were told wrongly");
        for (const double x : other.at_x)
          ROAD_CONTRACT_EXPECT(tears(state.derived(), {x, 0.0}, 25.0).empty() || other.joins == 0,
                               name + "the junction is torn");
        // Each holds for a state, however it was reached.
        if (index % 2 == 0) {
          const auto whole = generation::generate_road(state.graph());
          ROAD_CONTRACT_EXPECT(whole.ok && state.derived() == whole.value, name + "differs from the whole");
        } else {
          const auto loaded = RoadState::Load(state.Save().value);
          ROAD_CONTRACT_EXPECT(loaded.ok && loaded.value.derived() == state.derived(), name + "changes when opened");
        }
        if (other.joins == 0) {
          for (const RoadSegmentId id : crossed)
            ROAD_CONTRACT_EXPECT(*state.graph().segments.find(id) == *before.graph().segments.find(id),
                                 name + "a road at another height was touched");
        }
      }
    }
  }
  return true;
}

bool crossing_one_road_twice_is_one_operation(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto main = state.AddSegment({MakePath({MakeLine({-150.0, 0.0}, {150.0, 0.0})}), layout});
  ROAD_CONTRACT_EXPECT(main.ok, main.error);
  const auto drawn = state.AddSegment(
      {MakePath({MakeBezier({-60.0, -70.0}, {-60.0, 110.0}, {60.0, 110.0}, {60.0, -70.0})}), layout});
  ROAD_CONTRACT_EXPECT(drawn.ok, drawn.error);
  std::size_t junctions = 0;
  for (const RoadNode& node : state.graph().nodes) {
    if (state.graph().segments.referring(node.id).size() != 4) continue;
    ++junctions;
    ROAD_CONTRACT_EXPECT(std::abs(node.position.y) < 1e-6, "joined off the main road");
  }
  ROAD_CONTRACT_EXPECT(junctions == 2 && state.graph().segments.size() == 6 && state.last_splits().size() == 2,
                       std::to_string(junctions) + " junctions, " + std::to_string(state.last_splits().size()) + " splits");
  const auto whole = generation::generate_road(state.graph());
  ROAD_CONTRACT_EXPECT(whole.ok && state.derived() == whole.value, "differs from the whole");
  return true;
}

bool a_crossing_without_room_refuses_the_road(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  ROAD_CONTRACT_EXPECT(state.AddSegment({MakePath({MakeLine({0.0, 0.0}, {200.0, 0.0})}), layout}).ok, "no main road");
  const auto refused = [&](const char* name, Vec2d a, Vec2d b) {
    return expect_failed_unchanged(
        state, [&] { return state.AddSegment({MakePath({MakeLine(a, b)}), layout}); }, name, failure);
  };
  if (!refused("a crossing at a slight angle", {40.0, -4.0}, {160.0, 4.0})) return false;
  if (!refused("a road shorter than the other is wide", {100.0, -2.0}, {100.0, 2.0})) return false;

  // An end that only pokes out over the other road stops at it.
  for (const double past_m : {0.01, 1.0, 3.0}) {
    for (const bool at_start : {false, true}) {
      RoadState drawn = state;
      const Vec2d far{100.0, -60.0};
      const Vec2d past{100.0, past_m};
      const auto road = drawn.AddSegment({MakePath({at_start ? MakeLine(past, far) : MakeLine(far, past)}), layout});
      ROAD_CONTRACT_EXPECT(road.ok, road.error);
      const RoadSegment& piece = *drawn.graph().segments.find(road.value);
      const RoadNode& met = *drawn.graph().nodes.find(at_start ? piece.node_a : piece.node_b);
      ROAD_CONTRACT_EXPECT(drawn.graph().nodes.size() == 4 && drawn.graph().segments.size() == 3 &&
                               drawn.graph().segments.referring(met.id).size() == 3 &&
                               std::abs(met.position.x - 100.0) < 1e-6 && std::abs(met.position.y) < 1e-6,
                           "the road did not stop at the one it met");
      const auto whole = generation::generate_road(drawn.graph());
      ROAD_CONTRACT_EXPECT(whole.ok && drawn.derived() == whole.value, "stopping differs from the whole");
    }
  }
  return true;
}

// Roads that follow the ground lie on the same ground, even when a gentle class
// keeps one of them well off it.
bool roads_that_follow_the_ground_always_meet(std::string& failure) {
  for (const bool on_ground : {true, false}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    state.UseGround([](Vec2d at) { return std::optional<double>(0.02 * at.y); });
    AddSegmentRequest first{MakePath({MakeLine({0.0, 0.0}, {200.0, 0.0})}), layout};
    first.start_follows_ground = first.end_follows_ground = true;
    ROAD_CONTRACT_EXPECT(state.AddSegment(first).ok, "no first road");
    state.UseGround([](Vec2d at) { return std::optional<double>(3.0 + 0.02 * at.y); });
    AddSegmentRequest second{MakePath({MakeLine({100.0, -100.0}, {100.0, 100.0})}), layout};
    second.start_elevation_m = second.end_elevation_m = 3.0;
    second.start_follows_ground = second.end_follows_ground = on_ground;
    const auto drawn = state.AddSegment(second);
    ROAD_CONTRACT_EXPECT(drawn.ok, drawn.error);
    ROAD_CONTRACT_EXPECT(state.graph().segments.size() == (on_ground ? 4u : 2u),
                         on_ground ? "two roads on the ground were left apart" : "a raised road was pulled down");
  }
  return true;
}

struct Test {
  const char* name;
  bool (*run)(std::string&);
};

} // namespace

int main(int argc, char** argv) {
  const Test tests[] = {
      {"all_public_operation_validation_failures_are_atomic", all_public_operation_validation_failures_are_atomic},
      {"add_segment_build_failure_is_atomic", add_segment_build_failure_is_atomic},
      {"node_identity_does_not_come_from_position", node_identity_does_not_come_from_position},
      {"segment_shape_edit_does_not_move_endpoint_authority", segment_shape_edit_does_not_move_endpoint_authority},
      {"move_node_rederives_incident_alignment_endpoints", move_node_rederives_incident_alignment_endpoints},
      {"generate_road_is_pure", generate_road_is_pure},
      {"junction_on_a_slope_is_one_plane", junction_on_a_slope_is_one_plane},
      {"samples_stand_where_the_road_changes", samples_stand_where_the_road_changes},
      {"vertical_curve_joins_grades_smoothly", vertical_curve_joins_grades_smoothly},
      {"road_follows_the_ground_without_its_bumps", road_follows_the_ground_without_its_bumps},
      {"footprint_covers_the_road_and_its_rim_goes_all_round", footprint_covers_the_road_and_its_rim_goes_all_round},
      {"road_edges_meet_round_every_corner", road_edges_meet_round_every_corner},
      {"a_kerb_runs_into_the_kerb_round_the_corner", a_kerb_runs_into_the_kerb_round_the_corner},
      {"nothing_is_painted_between_mouths_that_nearly_touch", nothing_is_painted_between_mouths_that_nearly_touch},
      {"up_to_six_roads_make_one_junction", up_to_six_roads_make_one_junction},
      {"a_split_is_told_once", a_split_is_told_once},
      {"road_cuts_through_a_cliff", road_cuts_through_a_cliff},
      {"only_an_edit_moves_a_road_to_new_ground", only_an_edit_moves_a_road_to_new_ground},
      {"partial_generation_matches_the_whole", partial_generation_matches_the_whole},
      {"a_structure_is_closed_along_the_road", a_structure_is_closed_along_the_road},
      {"a_structure_goes_where_its_road_goes", a_structure_goes_where_its_road_goes},
      {"a_road_keeps_its_age_and_dirt", a_road_keeps_its_age_and_dirt},
      {"a_column_stands_clear_of_the_road_below", a_column_stands_clear_of_the_road_below},
      {"a_road_drawn_across_another_joins_it", a_road_drawn_across_another_joins_it},
      {"crossing_one_road_twice_is_one_operation", crossing_one_road_twice_is_one_operation},
      {"a_crossing_without_room_refuses_the_road", a_crossing_without_room_refuses_the_road},
      {"roads_that_follow_the_ground_always_meet", roads_that_follow_the_ground_always_meet},
      {"the_ground_has_an_edge_where_a_road_leaves_it", the_ground_has_an_edge_where_a_road_leaves_it},
      {"a_side_override_lowers_the_edge_it_names", a_side_override_lowers_the_edge_it_names},
      {"blocks_are_counted_anew_where_an_edge_slopes", blocks_are_counted_anew_where_an_edge_slopes},
      {"the_lower_of_two_openings_shows", the_lower_of_two_openings_shows},
      {"generated_openings_are_replaced_as_a_set", generated_openings_are_replaced_as_a_set},
      {"a_side_override_stays_with_its_road", a_side_override_stays_with_its_road},
      {"an_island_is_closed_all_round", an_island_is_closed_all_round},
      {"a_road_passes_the_streets_that_give_way", a_road_passes_the_streets_that_give_way},
      {"the_choice_at_a_junction_decides_who_stops", the_choice_at_a_junction_decides_who_stops},
      {"a_divided_road_turns_a_corner", a_divided_road_turns_a_corner},
      {"planned_streets_are_drawn_as_by_hand", planned_streets_are_drawn_as_by_hand},
      {"streets_turn_inside_the_blocks_they_part", streets_turn_inside_the_blocks_they_part},
      {"streets_fill_an_area_of_any_convex_shape", streets_fill_an_area_of_any_convex_shape},
      {"an_area_joins_the_roads_that_open_into_it", an_area_joins_the_roads_that_open_into_it},
      {"an_area_refuses_what_it_cannot_hold", an_area_refuses_what_it_cannot_hold},
      {"an_area_outlives_its_roads", an_area_outlives_its_roads},
      {"vehicles_stand_along_an_area", vehicles_stand_along_an_area},
      {"a_lane_opens_onto_a_street_through_square_corners", a_lane_opens_onto_a_street_through_square_corners},
      {"a_lane_turns_a_corner_without_a_curve", a_lane_turns_a_corner_without_a_curve},
      {"a_road_may_bend_where_others_cross_it", a_road_may_bend_where_others_cross_it},
      {"any_simple_shape_can_be_filled", any_simple_shape_can_be_filled},
      {"a_turning_lane_comes_out_of_the_median", a_turning_lane_comes_out_of_the_median},
      {"a_ramp_parts_from_a_road_with_shoulders", a_ramp_parts_from_a_road_with_shoulders},
      {"a_ramp_parts_from_a_plain_road", a_ramp_parts_from_a_plain_road},
      {"a_ramp_parts_from_a_divided_road", a_ramp_parts_from_a_divided_road},
      {"a_ramp_parts_from_a_bend", a_ramp_parts_from_a_bend},
      {"a_lane_is_added_on_the_side_asked_for", a_lane_is_added_on_the_side_asked_for},
      {"a_lane_ends_where_it_is_told_to", a_lane_ends_where_it_is_told_to},
      {"a_road_keeps_its_crown_as_lanes_come_and_go", a_road_keeps_its_crown_as_lanes_come_and_go},
      {"a_turning_lane_opens_beside_the_centre_line", a_turning_lane_opens_beside_the_centre_line},
      {"a_ramp_has_a_lane_of_its_own", a_ramp_has_a_lane_of_its_own},
      {"a_ramp_follows_edits_of_its_road", a_ramp_follows_edits_of_its_road},
      {"a_ramp_that_does_not_fit_is_refused", a_ramp_that_does_not_fit_is_refused},
      {"partial_generation_carries_an_added_lane", partial_generation_carries_an_added_lane},
      {"partial_generation_lets_go_of_an_anchor", partial_generation_lets_go_of_an_anchor},
      {"row_tables_answer_as_a_map_does", row_tables_answer_as_a_map_does},
      {"wear_stays_where_it_is", wear_stays_where_it_is},
      {"wheels_run_on_through_a_junction", wheels_run_on_through_a_junction},
      {"gutter_dirt_lies_in_the_gutter", gutter_dirt_lies_in_the_gutter},
      {"dug_places_reach_the_edge_they_name", dug_places_reach_the_edge_they_name},
      {"a_raised_road_is_not_dug_up", a_raised_road_is_not_dug_up},
      {"an_edit_reaches_as_far_in_a_town_of_any_size", an_edit_reaches_as_far_in_a_town_of_any_size},
      {"checking_a_change_answers_as_checking_everything", checking_a_change_answers_as_checking_everything},
      {"corridor_layout_template_is_extension_default_only",
       corridor_layout_template_is_extension_default_only},
      {"generate_is_deterministic", generate_is_deterministic},
      {"confirmation_boundaries_define_segment_units",
       confirmation_boundaries_define_segment_units},
      {"extension_leaves_the_existing_segment_bit_identical",
       extension_leaves_the_existing_segment_bit_identical},
      {"reverse_input_has_equivalent_geometry",
       reverse_input_has_equivalent_geometry},
      {"layout_alignment_offset_failures_are_atomic",
       layout_alignment_offset_failures_are_atomic},
      {"boundary_profile_failures_are_atomic",
       boundary_profile_failures_are_atomic},
      {"off_centre_layout_survives_reverse_input_and_repeat",
       off_centre_layout_survives_reverse_input_and_repeat},
      {"extension_semantic_boundaries_are_atomic",
       extension_semantic_boundaries_are_atomic},
      {"isolated_segment_uses_simple_path", isolated_segment_uses_simple_path},
      {"approach_override_resolves_and_persists_manual_fields",
       approach_override_resolves_and_persists_manual_fields},
      {"connection_section_and_gate_have_single_owners",
       connection_section_and_gate_have_single_owners},
      {"approach_identity_survives_geometry_changes",
       approach_identity_survives_geometry_changes},
      {"same_angle_approaches_part_by_side",
       same_angle_approaches_part_by_side},
      {"unsupported_connection_section_is_atomic",
       unsupported_connection_section_is_atomic},
      {"derived_segment_owns_all_semantic_distances",
       derived_segment_owns_all_semantic_distances},
      {"add_lane_leaves_unrelated_corridors_bit_identical",
       add_lane_leaves_unrelated_corridors_bit_identical},
      {"template_edit_reaches_only_roads_using_that_template",
       template_edit_reaches_only_roads_using_that_template},
      {"segment_delete_leaves_unrelated_corridors_bit_identical",
       segment_delete_leaves_unrelated_corridors_bit_identical},
      {"node_move_leaves_unrelated_corridors_bit_identical",
       node_move_leaves_unrelated_corridors_bit_identical},
      {"corridor_distance_crosses_segment_boundaries",
       corridor_distance_crosses_segment_boundaries},
      {"branch_and_tail_extension_preserve_existing_corridor",
       branch_and_tail_extension_preserve_existing_corridor},
      {"split_preserves_corridor_distance_and_world_position",
       split_preserves_corridor_distance_and_world_position},
      {"standard_delete_removes_only_requested_segment",
       standard_delete_removes_only_requested_segment},
      {"standard_delete_preserves_unrelated_approach_override",
       standard_delete_preserves_unrelated_approach_override},
      {"marking_invalid_interval_splits_polyline_runs",
       marking_invalid_interval_splits_polyline_runs},
      {"lane_endpoint_identity_ignores_template_order",
       lane_endpoint_identity_ignores_template_order},
      {"seeded_operation_sequences_preserve_contracts", seeded_operation_sequences_preserve_contracts},
  };
  return road_fixture::RunTests<Test>(tests, "road architecture contract tests", argc, argv);
}
