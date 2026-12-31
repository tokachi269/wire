#include "city/road/road.hpp"
#include "city/road/run_shape.hpp"

#include "derived_view.hpp"
#include "fixtures/layouts.hpp"
#include "graph_edits.hpp"
#include "run_tests.hpp"
#include "../src/generation/generation.hpp"
#include "../src/generation/emit.hpp"
#include "../src/geometry/geometry.hpp"
#include "../src/geometry/section.hpp"
#include "../src/persistence/archive.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <numbers>
#include <optional>
#include <sstream>
#include <set>
#include <string>
#include <tuple>

namespace {

#define ROAD_TEST_EXPECT(condition, message) \
  do {                                       \
    if (!(condition)) {                      \
      failure = (message);                   \
      return false;                          \
    }                                        \
  } while (false)

using city::road::CommitFailureCategory;
using city::road::BoundaryRole;
using city::road::BoundaryId;
using city::road::AutoMarkingKey;
using city::road::AutoMarkingPolicy;
using city::road::EndpointRole;
using city::road::JunctionMarkingAction;
using city::road::JunctionMarkingEndpoint;
using city::road::JunctionMarkingOverride;
using city::road::LaneId;
using city::road::MarkingPlacement;
using city::road::MarkingRole;
using city::road::MarkingOwner;
using city::road::MarkingTrackKey;
using city::road::MakeBezier;
using city::road::MakeLine;
using city::road::MakePath;
using city::road::Mesh;
using city::road::MeshUvMapping;
using city::road::EvaluatePath;
using city::road::Path;
using city::road::PathLength;
using city::road::RenderStyleFromMarking;
using city::road::RenderStyleFromSurface;
using city::road::RenderStyleRef;
using city::road::RoadClass;
using city::road::RoadState;
using city::road::RoadCorridorId;
using city::road::RoadCorridor;
using city::road::RoadNodeId;
using city::road::RoadLayoutTemplateId;
using city::road::RoadSegment;
using city::road::RoadSegmentId;
using city::road::RoadLayoutTransitionRule;
using city::road::DistanceRef;
using city::road::DistanceRefKind;
using city::road::DerivedMarking;
using city::road::StripFunction;
using city::road::TransitionAnchor;
using city::road::TransitionAction;
using city::road::ValidateGraphInvariants;
using city::road::Vec2d;
using city::road::Vec3d;
namespace builtin_marking_styles = city::road::builtin_marking_styles;
namespace builtin_surface_styles = city::road::builtin_surface_styles;

// Section transitions, saved lane topology and manual markings are authoritative
// data that no public operation authors. Tests that need such a graph build it
// directly and enter through the same generate and load entries RoadState uses.
constexpr std::uint64_t kFixtureNextId = 100000;

using city::road::SavedRoadGraph;
using city::road::RoadLayoutTransition;

void attach_transition(SavedRoadGraph& graph, RoadSegmentId segment_id,
                       RoadLayoutTransition transition) {
  change_row(graph.segments, segment_id,
             [&transition](RoadSegment& segment) { segment.transition = transition.id; });
  graph.transitions.insert(std::move(transition));
}

[[nodiscard]] city::road::Result<RoadState> load_fixture(const SavedRoadGraph& graph) {
  const auto text = city::road::persistence::SaveRoad(graph, kFixtureNextId);
  if (!text.ok) {
    return city::road::Result<RoadState>::Fail(text.failure_category, text.error);
  }
  return RoadState::Load(text.value);
}

bool SetAddLaneRange(RoadState& state, city::road::AddLaneRequest& request,
                     double start_distance_m, double complete_distance_m) {
  request.divider = {true, MarkingRole::kLaneSeparator,
                     builtin_marking_styles::kWhiteDashed,
                     MarkingPlacement::kCenter, {0.15, 6.0, 9.0}};
  const auto start = city::road::ResolveCorridorDistance(
      state.graph(), state.derived(),
      city::road::CorridorDistanceRef{request.corridor_id, start_distance_m});
  const auto complete = city::road::ResolveCorridorDistance(
      state.graph(), state.derived(), city::road::CorridorDistanceRef{
                                          request.corridor_id,
                                          complete_distance_m});
  const auto* start_segment = start.ok
                                  ? city::road::FindDerivedSegment(
                                        state.derived(), start.value.segment_id)
                                  : nullptr;
  const auto* complete_segment = complete.ok
                                     ? city::road::FindDerivedSegment(
                                           state.derived(),
                                           complete.value.segment_id)
                                     : nullptr;
  const auto* corridor =
      city::road::FindRoadCorridor(state.graph(), request.corridor_id);
  if (!start.ok || !complete.ok || start_segment == nullptr ||
      complete_segment == nullptr || corridor == nullptr ||
      corridor->segments.empty()) return false;
  request.transition_start = {
      start.value.segment_id,
      start.value.segment_distance_m / start_segment->length_m};
  request.transition_complete = {
      complete.value.segment_id,
      complete.value.segment_distance_m / complete_segment->length_m};
  return true;
}

bool SetAddLanePositions(RoadState& state, city::road::AddLaneRequest& request,
                         double start_distance_m, double complete_distance_m) {
  const auto set_position = [&](double corridor_distance_m,
                                city::road::SegmentPosition& out) {
    const auto resolved = city::road::ResolveCorridorDistance(
        state.graph(), state.derived(),
        city::road::CorridorDistanceRef{request.corridor_id,
                                        corridor_distance_m});
    const auto* segment =
        resolved.ok ? city::road::FindDerivedSegment(state.derived(),
                                                     resolved.value.segment_id)
                    : nullptr;
    if (!resolved.ok || segment == nullptr || segment->length_m <= 1e-9) {
      return false;
    }
    out = {resolved.value.segment_id,
           resolved.value.segment_distance_m / segment->length_m};
    return true;
  };
  return set_position(start_distance_m, request.transition_start) &&
         set_position(complete_distance_m, request.transition_complete);
}

bool mesh_faces_up(const Mesh& mesh) {
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const auto& a = mesh.vertices[mesh.indices[i]];
    const auto& b = mesh.vertices[mesh.indices[i + 1]];
    const auto& c = mesh.vertices[mesh.indices[i + 2]];
    const double ux = b.x - a.x;
    const double uy = b.y - a.y;
    const double uz = b.z - a.z;
    const double vx = c.x - a.x;
    const double vy = c.y - a.y;
    const double vz = c.z - a.z;
    const double nx = uy * vz - uz * vy;
    const double ny = uz * vx - ux * vz;
    const double nz = ux * vy - uy * vx;
    if (nz < -1e-9 && std::abs(nz) >= std::hypot(nx, ny)) {
      return false;
    }
  }
  return true;
}

double orient_2d(const Vec3d& a, const Vec3d& b, const Vec3d& c) {
  return (b.x - a.x) * (c.y - a.y) -
         (b.y - a.y) * (c.x - a.x);
}

bool point_inside_triangle_2d(const Vec3d& point, const Vec3d& a,
                              const Vec3d& b, const Vec3d& c) {
  constexpr double epsilon = 1e-9;
  const double ab = orient_2d(a, b, point);
  const double bc = orient_2d(b, c, point);
  const double ca = orient_2d(c, a, point);
  return (ab > epsilon && bc > epsilon && ca > epsilon) ||
         (ab < -epsilon && bc < -epsilon && ca < -epsilon);
}

bool point_inside_or_on_polygon_2d(const Vec3d& point,
                                   const std::vector<Vec3d>& polygon) {
  constexpr double epsilon = 1e-9;
  bool inside = false;
  for (std::size_t index = 0, previous = polygon.size() - 1;
       index < polygon.size(); previous = index++) {
    const Vec3d& a = polygon[previous];
    const Vec3d& b = polygon[index];
    const double edge = orient_2d(a, b, point);
    if (std::abs(edge) <= epsilon &&
        point.x >= std::min(a.x, b.x) - epsilon &&
        point.x <= std::max(a.x, b.x) + epsilon &&
        point.y >= std::min(a.y, b.y) - epsilon &&
        point.y <= std::max(a.y, b.y) + epsilon) {
      return true;
    }
    const bool crosses =
        ((a.y > point.y) != (b.y > point.y)) &&
        (point.x < (b.x - a.x) * (point.y - a.y) /
                           ((b.y - a.y) == 0.0 ? 1.0 : b.y - a.y) +
                       a.x);
    if (crosses)
      inside = !inside;
  }
  return inside;
}

bool segments_cross_2d(const Vec3d& a, const Vec3d& b, const Vec3d& c,
                       const Vec3d& d) {
  constexpr double epsilon = 1e-9;
  const double ab_c = orient_2d(a, b, c);
  const double ab_d = orient_2d(a, b, d);
  const double cd_a = orient_2d(c, d, a);
  const double cd_b = orient_2d(c, d, b);
  return ab_c * ab_d < -epsilon && cd_a * cd_b < -epsilon;
}

std::optional<std::pair<std::size_t, std::size_t>>
polygon_self_intersection_2d(const std::vector<Vec3d>& polygon) {
  for (std::size_t first = 0; first < polygon.size(); ++first) {
    const std::size_t first_next = (first + 1) % polygon.size();
    for (std::size_t second = first + 1; second < polygon.size(); ++second) {
      const std::size_t second_next = (second + 1) % polygon.size();
      if (first == second || first_next == second || second_next == first)
        continue;
      if (segments_cross_2d(polygon[first], polygon[first_next],
                            polygon[second], polygon[second_next]))
        return std::pair{first, second};
    }
  }
  return std::nullopt;
}

bool triangles_overlap_2d(const Vec3d& a, const Vec3d& b, const Vec3d& c,
                          const Vec3d& d, const Vec3d& e, const Vec3d& f) {
  const std::array<std::pair<Vec3d, Vec3d>, 3> first_edges{
      std::pair{a, b}, std::pair{b, c}, std::pair{c, a}};
  const std::array<std::pair<Vec3d, Vec3d>, 3> second_edges{
      std::pair{d, e}, std::pair{e, f}, std::pair{f, d}};
  for (const auto& first : first_edges) {
    for (const auto& second : second_edges) {
      if (segments_cross_2d(first.first, first.second, second.first,
                            second.second)) {
        return true;
      }
    }
  }
  const Vec3d first_center{(a.x + b.x + c.x) / 3.0,
                           (a.y + b.y + c.y) / 3.0, 0.0};
  const Vec3d second_center{(d.x + e.x + f.x) / 3.0,
                            (d.y + e.y + f.y) / 3.0, 0.0};
  return point_inside_triangle_2d(first_center, d, e, f) ||
         point_inside_triangle_2d(second_center, a, b, c);
}

std::optional<std::pair<std::size_t, std::size_t>>
overlapping_face_pair(const Mesh& mesh) {
  for (std::size_t first = 0; first + 2 < mesh.indices.size(); first += 3) {
    const Vec3d& a = mesh.vertices[mesh.indices[first]];
    const Vec3d& b = mesh.vertices[mesh.indices[first + 1]];
    const Vec3d& c = mesh.vertices[mesh.indices[first + 2]];
    if (std::abs(orient_2d(a, b, c)) <= 1e-9)
      continue;
    const auto [left, right] = std::minmax({a.x, b.x, c.x});
    const auto [bottom, top] = std::minmax({a.y, b.y, c.y});
    for (std::size_t second = first + 3; second + 2 < mesh.indices.size();
         second += 3) {
      const Vec3d& d = mesh.vertices[mesh.indices[second]];
      const Vec3d& e = mesh.vertices[mesh.indices[second + 1]];
      const Vec3d& f = mesh.vertices[mesh.indices[second + 2]];
      if (std::max({d.x, e.x, f.x}) < left || std::min({d.x, e.x, f.x}) > right ||
          std::max({d.y, e.y, f.y}) < bottom || std::min({d.y, e.y, f.y}) > top)
        continue;
      if (std::abs(orient_2d(d, e, f)) <= 1e-9)
        continue;
      if (triangles_overlap_2d(a, b, c, d, e, f))
        return std::pair{first / 3, second / 3};
    }
  }
  return std::nullopt;
}

std::string face_points(const Mesh& mesh, std::size_t face) {
  std::ostringstream text;
  for (std::size_t corner = 0; corner < 3; ++corner) {
    const Vec3d& point = mesh.vertices[mesh.indices[face * 3 + corner]];
    if (corner != 0)
      text << ';';
    text << point.x << ',' << point.y;
  }
  return text.str();
}

bool junction_fan_is_valid(const RoadState& state, const std::string& label,
                           std::string& failure) {
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1 &&
                       !junctions.front()->junction_geometry.surface_regions.empty(),
                   label + " junction geometry is missing");
  // A road that passes unbroken cuts the surface along its lines.
  for (const auto& region : junctions.front()->junction_geometry.surface_regions) {
    const auto& road_region = region.perimeter;
    const auto perimeter_crossing = polygon_self_intersection_2d(road_region);
    ROAD_TEST_EXPECT(
        !perimeter_crossing.has_value(),
        label + " central road perimeter self-intersects between edges " +
            (perimeter_crossing.has_value()
                 ? std::to_string(perimeter_crossing->first) + " and " +
                       std::to_string(perimeter_crossing->second)
                 : "unknown"));
    double perimeter_area = 0.0;
    for (std::size_t index = 0; index < road_region.size(); ++index) {
      const Vec3d& a = road_region[index];
      const Vec3d& b = road_region[(index + 1) % road_region.size()];
      perimeter_area += a.x * b.y - b.x * a.y;
    }
    perimeter_area = std::abs(perimeter_area * 0.5);
    bool checked_fan = false;
    for (const Mesh& mesh : state.derived().junction_meshes) {
      if (mesh.style == RenderStyleFromSurface(builtin_surface_styles::kAsphalt) &&
          mesh.uv_mapping == MeshUvMapping::kWorld &&
          mesh.vertices.size() == road_region.size() + 1 &&
          mesh.indices.size() == road_region.size() * 3 &&
          point_inside_or_on_polygon_2d(mesh.vertices.front(), road_region)) {
        double triangle_area_sum = 0.0;
        for (std::size_t face = 0; face + 2 < mesh.indices.size(); face += 3) {
          const Vec3d& a = mesh.vertices[mesh.indices[face]];
          const Vec3d& b = mesh.vertices[mesh.indices[face + 1]];
          const Vec3d& c = mesh.vertices[mesh.indices[face + 2]];
          const double area = orient_2d(a, b, c) * 0.5;
          ROAD_TEST_EXPECT(area > 1e-9,
                           label + " junction fan triangle has inconsistent winding");
          const Vec2d& uva = mesh.uv0[mesh.indices[face]];
          const Vec2d& uvb = mesh.uv0[mesh.indices[face + 1]];
          const Vec2d& uvc = mesh.uv0[mesh.indices[face + 2]];
          const double uv_area =
              std::abs(((uvb.x - uva.x) * (uvc.y - uva.y) -
                        (uvc.x - uva.x) * (uvb.y - uva.y)) *
                       0.5);
          ROAD_TEST_EXPECT(uv_area > 1e-12,
                           label + " junction fan triangle has collapsed UV");
          const Vec3d centroid{(a.x + b.x + c.x) / 3.0,
                               (a.y + b.y + c.y) / 3.0,
                               (a.z + b.z + c.z) / 3.0};
          ROAD_TEST_EXPECT(point_inside_or_on_polygon_2d(centroid, road_region),
                           label + " junction fan triangle centroid is outside the perimeter");
          triangle_area_sum += area;
        }
        ROAD_TEST_EXPECT(
            std::abs(triangle_area_sum - perimeter_area) <=
                std::max(1e-6, perimeter_area * 1e-6),
            label + " junction fan triangle area does not match the perimeter");
        checked_fan = true;
      }
    }
    ROAD_TEST_EXPECT(checked_fan, label + " junction fan mesh was not found");
  }
  return true;
}

bool junction_mesh_is_non_overlapping(const RoadState& state,
                                      const std::string& label,
                                      std::string& failure) {
  ROAD_TEST_EXPECT(junction_fan_is_valid(state, label, failure), failure);
  for (const Mesh& mesh : state.derived().junction_meshes) {
    const auto overlap = overlapping_face_pair(mesh);
    ROAD_TEST_EXPECT(
        !overlap.has_value(),
        label + " junction mesh overlaps in style " +
            std::to_string(mesh.style.value) +
            (overlap.has_value()
                 ? " between triangles " + std::to_string(overlap->first) +
                       " [" + face_points(mesh, overlap->first) + "] and " +
                       std::to_string(overlap->second) + " [" +
                       face_points(mesh, overlap->second) + "]"
                 : ""));
  }
  return true;
}

// Many of one junction, apart from each other, as some paint is not at every one.
struct PaintedJunctions {
  RoadState state{};
  std::vector<Vec2d> centers{};
  std::string error{};

  PaintedJunctions(const std::vector<std::pair<Vec2d, city::road::RoadLayoutTemplate>>& arms, std::size_t count) {
    std::vector<city::road::RoadLayoutTemplateId> layouts{};
    for (const auto& [end, layout] : arms) layouts.push_back(road_fixture::AddLayout(state, layout));
    for (std::size_t junction = 0; junction < count; ++junction) {
      const Vec2d at{static_cast<double>(junction % 8) * 400.0, static_cast<double>(junction / 8) * 400.0};
      centers.push_back(at);
      RoadNodeId node = 0;
      for (std::size_t arm = 0; arm < arms.size(); ++arm) {
        const Path path = MakePath({MakeLine(at, {at.x + arms[arm].first.x, at.y + arms[arm].first.y})});
        const auto added = node == 0 ? state.AddSegment(city::road::AddSegmentRequest{path, layouts[arm]})
                                     : state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{path, layouts[arm], node});
        if (!added.ok) error = added.error;
        if (node == 0 && added.ok) node = state.graph().segments.find(added.value)->node_a;
      }
    }
  }

  // What is painted in one role at one junction, from its middle.
  [[nodiscard]] std::vector<std::vector<Vec3d>> painted(std::size_t junction, MarkingRole role) const {
    std::vector<std::vector<Vec3d>> pieces{};
    for (const auto& marking : state.derived().markings) {
      if (marking.role != role) continue;
      std::vector<Vec3d> points = marking.points.empty() ? marking.polygon : marking.points;
      if (std::hypot(points.front().x - centers[junction].x, points.front().y - centers[junction].y) > 180.0) continue;
      for (Vec3d& point : points) point = {point.x - centers[junction].x, point.y - centers[junction].y, point.z};
      pieces.push_back(std::move(points));
    }
    return pieces;
  }
};

struct PaintBounds {
  Vec2d low{1e9, 1e9};
  Vec2d high{-1e9, -1e9};
  double area_m2 = 0.0;

  explicit PaintBounds(const std::vector<std::vector<Vec3d>>& pieces) {
    for (const auto& piece : pieces) {
      double twice_m2 = 0.0;
      for (std::size_t index = 0; index < piece.size(); ++index) {
        const Vec3d& a = piece[index];
        const Vec3d& b = piece[(index + 1) % piece.size()];
        twice_m2 += a.x * b.y - a.y * b.x;
        low = {std::min(low.x, a.x), std::min(low.y, a.y)};
        high = {std::max(high.x, a.x), std::max(high.y, a.y)};
      }
      area_m2 += twice_m2 * 0.5;
    }
  }
  [[nodiscard]] bool spans(double width_m, double height_m) const {
    return std::abs(high.x - low.x - width_m) < 0.02 && std::abs(high.y - low.y - height_m) < 0.02;
  }
};

bool stop_is_written_before_every_stop_line_with_room(std::string& failure) {
  constexpr std::size_t kCount = 40;
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto collector = road_fixture::BidirectionalLayout(0);
  const struct {
    const char* name;
    city::road::RoadLayoutTemplate through;
    double side_m;
    double scale;
    std::size_t written;
  } scenarios[] = {{"onto a collector", collector, 40.0, 1.0, kCount},
                   {"between streets", street, 40.0, 1.0, 0},
                   {"on a short street", collector, 13.5, 0.7, kCount},
                   {"on a very short street", collector, 9.0, 0.0, 0}};
  for (const auto& scenario : scenarios) {
    const std::string where = std::string(scenario.name) + ": ";
    const PaintedJunctions made{{{{-60.0, 0.0}, scenario.through}, {{60.0, 0.0}, scenario.through}, {{0.0, scenario.side_m}, street}}, kCount};
    ROAD_TEST_EXPECT(made.error.empty(), where + made.error);
    std::size_t written = 0;
    for (std::size_t junction = 0; junction < kCount; ++junction) {
      const auto letters = made.painted(junction, MarkingRole::kStopLetters);
      if (letters.empty()) continue;
      ++written;
      const PaintBounds all{letters};
      ROAD_TEST_EXPECT(all.spans(0.8 * scenario.scale, 9.2 * scenario.scale),
                       where + "the letters are " + std::to_string(all.high.x - all.low.x) + " by " + std::to_string(all.high.y - all.low.y) + " m");
      double line_m = 0.0;
      double middle_m = 0.0;
      for (const auto& line : made.painted(junction, MarkingRole::kStopLine)) {
        if (line.front().y < 2.0 || std::abs(line.front().y - line.back().y) > 0.1) continue;
        line_m = line.front().y;
        middle_m = 0.5 * (line.front().x + line.back().x);
      }
      const double gap_m = all.low.y - line_m - 0.5 * street.junction_paint.stop_line_width_m;
      ROAD_TEST_EXPECT(gap_m > 0.99 && gap_m < 2.01, where + "the letters begin " + std::to_string(gap_m) + " m from the line");
      ROAD_TEST_EXPECT(std::abs(0.5 * (all.low.x + all.high.x) - middle_m) < 0.01, where + "the letters are beside the lane");
      // The first letter is the one next to the line, with its wide foot away from it.
      const double first_m = all.low.y + 2.4 * scenario.scale;
      double foot_m = 0.0;
      for (const auto& piece : letters)
        for (const auto& point : piece)
          if (point.y > first_m - 0.31 * scenario.scale && point.y < first_m + 1e-3) foot_m = std::max(foot_m, std::abs(point.x - middle_m));
      ROAD_TEST_EXPECT(std::abs(foot_m - 0.4 * scenario.scale) < 0.01, where + "the letters are upside down");
      ROAD_TEST_EXPECT(all.area_m2 > 2.6 * scenario.scale * scenario.scale && all.area_m2 < 3.6 * scenario.scale * scenario.scale,
                       where + std::to_string(all.area_m2) + " m2 of paint");
    }
    ROAD_TEST_EXPECT(written == scenario.written, where + "written at " + std::to_string(written) + " junctions");
  }
  const PaintedJunctions lights{{{{-60.0, 0.0}, collector}, {{60.0, 0.0}, collector}, {{0.0, 60.0}, collector}}, 8};
  for (std::size_t junction = 0; junction < 8; ++junction)
    ROAD_TEST_EXPECT(lights.painted(junction, MarkingRole::kStopLetters).empty(), "STOP is written where lights say when to");
  return true;
}

bool crosswalks_without_lights_are_warned_of(std::string& failure) {
  constexpr std::size_t kCount = 32;
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto collector = road_fixture::BidirectionalLayout(0);
  for (const double main_m : {120.0, 40.0}) {
    const PaintedJunctions made{{{{-main_m, 0.0}, collector}, {{main_m, 0.0}, collector}, {{0.0, 40.0}, street}}, kCount};
    ROAD_TEST_EXPECT(made.error.empty(), made.error);
    std::size_t crossed = 0;
    std::set<bool> sides{};
    for (std::size_t junction = 0; junction < kCount; ++junction) {
      const auto stripes = made.painted(junction, MarkingRole::kCrosswalk);
      const auto diamonds = made.painted(junction, MarkingRole::kCrosswalkAhead);
      if (stripes.empty()) {
        ROAD_TEST_EXPECT(diamonds.empty(), "a crosswalk that is not there is warned of");
        continue;
      }
      ++crossed;
      const PaintBounds walk{stripes};
      const bool east = walk.low.x > 0.0;
      sides.insert(east);
      ROAD_TEST_EXPECT(east || walk.high.x < 0.0, "both sides of one junction are crossed");
      std::size_t lines = 0;
      double stops_y = 0.0;
      for (const auto& line : made.painted(junction, MarkingRole::kStopLine)) {
        if (std::abs(line.front().x - line.back().x) > 0.1 || (line.front().x > 0.0) != east ||
            std::abs(line.front().x) < std::abs(east ? walk.high.x : walk.low.x))
          continue;
        ++lines;
        stops_y = 0.5 * (line.front().y + line.back().y);
      }
      ROAD_TEST_EXPECT(lines == 1 && std::abs(stops_y) > 0.5, "nobody is told to stop at a crosswalk");
      // From both sides, each in the lane of who comes that way.
      std::map<bool, std::vector<double>> apart_m{};
      for (const auto& piece : diamonds) {
        const bool from_east = piece.front().x > 0.5 * (walk.low.x + walk.high.x);
        for (const auto& point : piece) {
          ROAD_TEST_EXPECT((point.y > 0.0) == ((stops_y > 0.0) == (from_east == east)), "a diamond lies in the lane of who leaves");
          apart_m[from_east].push_back(from_east ? point.x - walk.high.x : walk.low.x - point.x);
        }
      }
      ROAD_TEST_EXPECT(apart_m.size() == (main_m > 100.0 ? 2U : 0U) || main_m < 100.0, "who comes from one side is not warned");
      for (const auto& [side, all] : apart_m) {
        const auto [least, most] = std::ranges::minmax(all);
        ROAD_TEST_EXPECT(std::abs(least - 27.5) < 0.05, "the nearest diamond is " + std::to_string(least) + " m from the crosswalk");
        ROAD_TEST_EXPECT(main_m < 100.0 || std::abs(most - 47.5) < 0.05, "the furthest diamond is " + std::to_string(most) + " m from the crosswalk");
      }
    }
    ROAD_TEST_EXPECT(crossed == kCount && sides.size() == 2,
                     std::to_string(crossed) + " junctions are crossed");
  }
  const auto narrow = road_fixture::LocalStreetLayout(0, 3.6);
  const auto alley = road_fixture::LocalStreetLayout(0, 2.7);
  const Vec2d west{-60.0, 0.0}, east{60.0, 0.0}, north{0.0, 40.0}, south{0.0, -40.0};
  const struct {
    const char* name;
    std::vector<std::pair<Vec2d, city::road::RoadLayoutTemplate>> arms;
    bool crossed;
  } scenarios[] = {{"a narrow street comes out", {{west, collector}, {east, collector}, {north, narrow}}, false},
                   {"an alley comes out", {{west, collector}, {east, collector}, {north, alley}}, false},
                   {"alleys lie across", {{west, collector}, {north, alley}, {east, collector}, {south, alley}}, false},
                   {"an alley faces a street", {{west, collector}, {north, narrow}, {east, collector}, {south, alley}}, false},
                   {"a narrow street goes across", {{west, collector}, {north, narrow}, {east, collector}, {south, narrow}}, true}};
  for (const auto& scenario : scenarios) {
    const PaintedJunctions made{scenario.arms, 4};
    ROAD_TEST_EXPECT(made.error.empty(), std::string(scenario.name) + ": " + made.error);
    for (std::size_t junction = 0; junction < 4; ++junction)
      ROAD_TEST_EXPECT(made.painted(junction, MarkingRole::kCrosswalk).empty() != scenario.crossed,
                       std::string(scenario.name) + ": wrong crosswalk");
  }
  return true;
}

bool edge_lines_end_at_a_crosswalk_unless_they_turn_the_corner(std::string& failure) {
  auto narrow = road_fixture::LocalStreetLayout(0, 3.6);
  for (auto& boundary : narrow.boundaries) boundary.marking.enabled = false;
  const auto collector = road_fixture::BidirectionalLayout(0);
  const Vec2d west{-60.0, 0.0}, east{60.0, 0.0}, north{0.0, 40.0}, south{0.0, -40.0};
  const struct {
    const char* name;
    std::vector<std::pair<Vec2d, city::road::RoadLayoutTemplate>> arms;
    bool turns;
  } scenarios[] = {{"a street without edge lines goes across", {{west, collector}, {north, narrow}, {east, collector}, {south, narrow}}, false},
                   {"every road has edge lines", {{west, collector}, {north, collector}, {east, collector}, {south, collector}}, true}};
  for (const auto& scenario : scenarios) {
    const std::string where = std::string(scenario.name) + ": ";
    const PaintedJunctions made{scenario.arms, 1};
    ROAD_TEST_EXPECT(made.error.empty(), where + made.error);
    int crosswalks = 0;
    int between = 0;
    for (const auto& approach : road_test_view::junctions(made.state.derived()).front()->approaches) {
      if (!approach.crosswalk_distance_m.has_value()) continue;
      ++crosswalks;
      const double nearest_m = std::abs(*approach.crosswalk_distance_m - approach.gate_segment_distance_m) - approach.crosswalk_half_length_m;
      int before = 0;
      for (const auto& marking : made.state.derived().markings) {
        if (marking.role != MarkingRole::kCarriagewayEdge || marking.owner.segment_id != approach.key.segment_id) continue;
        const auto [least, most] = std::ranges::minmax(marking.along_m, {}, [&](double along_m) {
          return std::abs(along_m - approach.gate_segment_distance_m);
        });
        if (std::abs(most - approach.gate_segment_distance_m) < nearest_m + 0.01) ++between;
        else ++before;
      }
      ROAD_TEST_EXPECT(before == 2, where + "the lines before the crosswalk are gone");
    }
    ROAD_TEST_EXPECT(crosswalks > 0, where + "there is no crosswalk");
    ROAD_TEST_EXPECT(between == (scenario.turns ? 2 * crosswalks : 0),
                     where + std::to_string(between) + " lines between the crosswalks and the junction");
  }
  return true;
}

bool a_road_gives_way_with_or_without_paint(std::string& failure) {
  const auto wide = road_fixture::LocalStreetLayout(0, 5.0);
  const auto alley = road_fixture::LocalStreetLayout(0, 2.7);
  const auto collector = road_fixture::BidirectionalLayout(0);
  const Vec2d west{-40.0, 0.0}, east{40.0, 0.0}, north{0.0, 40.0}, south{0.0, -40.0};
  const struct {
    const char* name;
    std::vector<std::pair<Vec2d, city::road::RoadLayoutTemplate>> arms;
    std::vector<bool> gives_way;
  } scenarios[] = {{"T", {{west, alley}, {east, alley}, {north, alley}}, {false, false, true}},
                   {"Y", {{{-34.64, -20.0}, alley}, {{34.64, -20.0}, alley}, {north, alley}}, {false, false, false}},
                   {"alley across a wide street", {{west, wide}, {north, alley}, {east, wide}, {south, alley}}, {false, true, false, true}},
                   {"equal cross", {{west, alley}, {north, alley}, {east, alley}, {south, alley}}, {false, false, false, false}},
                   {"onto a collector", {{west, collector}, {east, collector}, {north, alley}}, {false, false, true}},
                   {"lights", {{west, collector}, {east, collector}, {north, collector}}, {false, false, false}}};
  for (const auto& scenario : scenarios) {
    const PaintedJunctions made{scenario.arms, 1};
    ROAD_TEST_EXPECT(made.error.empty(), std::string(scenario.name) + ": " + made.error);
    for (const auto& approach : road_test_view::junctions(made.state.derived()).front()->approaches) {
      std::size_t arm = 0;
      for (std::size_t index = 1; index < scenario.arms.size(); ++index) {
        const auto along = [&](std::size_t which) {
          const Vec2d end = scenario.arms[which].first;
          return approach.gate.position.x * end.x + approach.gate.position.y * end.y;
        };
        if (along(index) > along(arm)) arm = index;
      }
      ROAD_TEST_EXPECT(approach.gives_way == scenario.gives_way[arm],
                       std::string(scenario.name) + ": arm " + std::to_string(arm) + " is wrong");
    }
  }
  return true;
}

bool narrow_roads_show_where_they_cross(std::string& failure) {
  constexpr std::size_t kCount = 32;
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto collector = road_fixture::BidirectionalLayout(0);
  const auto narrow = road_fixture::LocalStreetLayout(0, 3.6);
  const auto alley = road_fixture::LocalStreetLayout(0, 2.7);
  const struct {
    const char* name;
    std::vector<std::pair<Vec2d, city::road::RoadLayoutTemplate>> arms;
    bool marked;
  } scenarios[] = {
      {"T", {{{-40.0, 0.0}, street}, {{40.0, 0.0}, street}, {{0.0, 40.0}, street}}, true},
      {"cross", {{{-40.0, 0.0}, street}, {{0.0, 40.0}, street}, {{40.0, 0.0}, street}, {{0.0, -40.0}, street}}, true},
      {"Y", {{{-34.64, -20.0}, street}, {{34.64, -20.0}, street}, {{0.0, 40.0}, street}}, false},
      {"T of narrow streets", {{{-40.0, 0.0}, narrow}, {{40.0, 0.0}, narrow}, {{0.0, 40.0}, narrow}}, false},
      {"alley onto a street", {{{-40.0, 0.0}, street}, {{40.0, 0.0}, street}, {{0.0, 40.0}, alley}}, false},
      {"cross where one stops", {{{-40.0, 0.0}, street}, {{0.0, 40.0}, narrow}, {{40.0, 0.0}, street}, {{0.0, -40.0}, narrow}}, false},
      {"cross of alleys", {{{-40.0, 0.0}, alley}, {{0.0, 40.0}, alley}, {{40.0, 0.0}, alley}, {{0.0, -40.0}, alley}}, false},
      {"onto a collector", {{{-60.0, 0.0}, collector}, {{60.0, 0.0}, collector}, {{0.0, 40.0}, street}}, false},
  };
  for (const auto& scenario : scenarios) {
    const std::string where = std::string(scenario.name) + ": ";
    const PaintedJunctions made{scenario.arms, kCount};
    ROAD_TEST_EXPECT(made.error.empty(), where + made.error);
    std::size_t marked = 0;
    for (std::size_t junction = 0; junction < kCount; ++junction) {
      const auto pieces = made.painted(junction, MarkingRole::kCrossingMark);
      if (pieces.empty()) continue;
      ++marked;
      const PaintBounds all{pieces};
      const double long_m = all.high.x - all.low.x;
      ROAD_TEST_EXPECT(long_m > 1.499 && long_m < 2.001 && std::abs(all.low.x + all.high.x) < 0.02,
                       where + "the bar is " + std::to_string(long_m) + " m long");
      if (scenario.arms.size() == 3) {
        ROAD_TEST_EXPECT(std::abs(all.low.y + 0.15) < 0.02 && all.high.y > 0.74 && all.high.y < 1.01,
                         where + "the stem reaches from " + std::to_string(all.low.y) + " to " + std::to_string(all.high.y) + " m");
      } else {
        ROAD_TEST_EXPECT(all.spans(long_m, long_m) && std::abs(all.low.y + all.high.y) < 0.02, where + "the arms are not alike");
      }
      const double stem_m = all.high.y - all.low.y - 0.3;
      ROAD_TEST_EXPECT(std::abs(all.area_m2 - 0.3 * (long_m + stem_m)) < 0.02, where + "the pieces lie over each other");
    }
    ROAD_TEST_EXPECT(marked == (scenario.marked ? kCount : 0),
                     where + std::to_string(marked) + " are marked");
  }
  return true;
}

bool paint_across_a_lane_knows_where_wheels_run(std::string& failure) {
  const auto collector = road_fixture::BidirectionalLayout(0);
  const PaintedJunctions made{{{{-60.0, 0.0}, collector}, {{60.0, 0.0}, collector}, {{0.0, 60.0}, collector}}, 1};
  ROAD_TEST_EXPECT(made.error.empty(), made.error);
  const auto& layout = made.state.graph().layout_templates.front();
  const auto* section = road_test_view::sections(made.state.derived()).front();
  std::vector<double> middles{};
  for (const auto& lane : layout.lane_bands)
    middles.push_back(city::road::internal::lane_position(layout, lane, *section).value.lateral_m);
  std::size_t seen = 0;
  for (const auto& marking : made.state.derived().markings) {
    const bool across = marking.role == MarkingRole::kStopLine || marking.role == MarkingRole::kCrosswalk;
    ROAD_TEST_EXPECT(marking.beside_m.empty() == !across, "the wrong lines are driven over");
    const auto& points = marking.points.empty() ? marking.polygon : marking.points;
    for (std::size_t index = 0; index < marking.beside_m.size(); ++index) {
      if (std::abs(points[index].x) < std::abs(points[index].y)) continue;
      ++seen;
      double least_m = 1e9;
      for (const double middle_m : middles) least_m = std::min(least_m, std::abs(std::abs(points[index].y) - std::abs(middle_m)));
      ROAD_TEST_EXPECT(std::abs(marking.beside_m[index] - least_m) < 0.01, "a point is said to be " + std::to_string(marking.beside_m[index]) + " m from its lane");
    }
  }
  ROAD_TEST_EXPECT(seen > 20, "nothing crosses the road");
  std::size_t driven = 0;
  for (const auto& mesh : made.state.derived().marking_meshes) {
    ROAD_TEST_EXPECT(mesh.beside_m.empty() || mesh.beside_m.size() == mesh.vertices.size(), "a mesh lost count of its paint");
    driven += mesh.beside_m.size();
  }
  ROAD_TEST_EXPECT(driven > 20, "the meshes do not say where wheels run");
  return true;
}

city::road::RoadLayoutTemplate OneWayLaneTemplate(
    city::road::RoadLayoutTemplateId id, std::size_t lane_count,
    city::road::LaneTravelDirection direction =
        city::road::LaneTravelDirection::kAlongSegment) {
  const AutoMarkingPolicy edge{
      true, MarkingRole::kCarriagewayEdge,
      builtin_marking_styles::kWhiteSolid, MarkingPlacement::kInside, {0.15}};
  const AutoMarkingPolicy divider{
      true, MarkingRole::kLaneSeparator,
      builtin_marking_styles::kWhiteDashed, MarkingPlacement::kCenter, {0.15, 6.0, 9.0}};
  city::road::RoadLayoutTemplate section{};
  section.junction_paint = road_fixture::PaintAtJunctions();
  section.id = id;
  section.road_class = city::road::RoadClass::kCollector;
  section.strips.push_back({10, StripFunction::kShoulder, 0.75, 0.0,
                            builtin_surface_styles::kAsphalt});
  for (std::size_t index = 0; index < lane_count; ++index) {
    const auto strip_id = static_cast<city::road::RoadLayoutStripId>(20 + index * 10);
    const auto lane_id = static_cast<city::road::LaneId>(1000 + index * 10);
    section.strips.push_back({strip_id, StripFunction::kCarriageway, 3.0,
                              0.0, builtin_surface_styles::kAsphalt});
    section.lane_bands.push_back(
        {lane_id, strip_id, 0.0, 3.0,
         direction});
  }
  section.strips.push_back({90, StripFunction::kShoulder, 0.75, 0.0,
                            builtin_surface_styles::kAsphalt});
  section.boundaries.push_back(
      road_fixture::PaintedLineBoundary(100, BoundaryRole::kOuterEdge, edge));
  for (std::size_t index = 1; index < lane_count; ++index) {
    section.boundaries.push_back(road_fixture::PaintedLineBoundary(
        static_cast<city::road::BoundaryId>(100 + index * 100),
        BoundaryRole::kLaneDivider, divider));
  }
  section.boundaries.push_back(
      road_fixture::PaintedLineBoundary(900, BoundaryRole::kOuterEdge, edge));
  section.boundaries = road_fixture::WithPlainEnds(std::move(section.boundaries));
  section.alignment_offset_from_left_m =
      road_fixture::CentredAlignmentOffset(section);
  return section;
}

city::road::RoadLayoutTemplate SharedCarriagewayLaneTemplate(
    city::road::RoadLayoutTemplateId id) {
  city::road::RoadLayoutTemplate section{};
  section.junction_paint = road_fixture::PaintAtJunctions();
  section.id = id;
  section.road_class = city::road::RoadClass::kCollector;
  section.strips = {
      {10, StripFunction::kShoulder, 0.75, 0.0,
       builtin_surface_styles::kAsphalt},
      {20, StripFunction::kCarriageway, 6.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {30, StripFunction::kShoulder, 0.75, 0.0,
       builtin_surface_styles::kAsphalt},
  };
  section.lane_bands = {
      {1000, 20, 0.0, 3.0,
       city::road::LaneTravelDirection::kAlongSegment},
      {1010, 20, 3.0, 6.0,
       city::road::LaneTravelDirection::kAlongSegment},
  };
  section.boundaries = road_fixture::WithPlainEnds({
      road_fixture::PaintedLineBoundary(100, BoundaryRole::kOuterEdge, {}),
      road_fixture::PaintedLineBoundary(900, BoundaryRole::kOuterEdge, {}),
  });
  section.alignment_offset_from_left_m =
      road_fixture::CentredAlignmentOffset(section);
  return section;
}

city::road::RoadLayoutTemplate OpposingFourLaneTemplate(
    city::road::RoadLayoutTemplateId id) {
  const AutoMarkingPolicy edge{
      true, MarkingRole::kCarriagewayEdge,
      builtin_marking_styles::kWhiteSolid, MarkingPlacement::kInside, {0.15}};
  const AutoMarkingPolicy divider{
      true, MarkingRole::kLaneSeparator,
      builtin_marking_styles::kWhiteDashed, MarkingPlacement::kCenter, {0.15, 6.0, 9.0}};
  city::road::RoadLayoutTemplate section{};
  section.junction_paint = road_fixture::PaintAtJunctions();
  section.id = id;
  section.road_class = city::road::RoadClass::kCollector;
  section.strips = {
      {10, StripFunction::kShoulder, 0.75, 0.0,
       builtin_surface_styles::kAsphalt},
      {20, StripFunction::kCarriageway, 3.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {30, StripFunction::kCarriageway, 3.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {40, StripFunction::kMedian, 2.0, 0.0,
       builtin_surface_styles::kMedian},
      {50, StripFunction::kCarriageway, 3.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {60, StripFunction::kCarriageway, 3.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {70, StripFunction::kShoulder, 0.75, 0.0,
       builtin_surface_styles::kAsphalt},
  };
  section.lane_bands = {
      {1000, 20, 0.0, 3.0,
       city::road::LaneTravelDirection::kAgainstSegment},
      {1010, 30, 0.0, 3.0,
       city::road::LaneTravelDirection::kAgainstSegment},
      {2000, 50, 0.0, 3.0,
       city::road::LaneTravelDirection::kAlongSegment},
      {2010, 60, 0.0, 3.0,
       city::road::LaneTravelDirection::kAlongSegment},
  };
  section.boundaries = road_fixture::WithPlainEnds({
      road_fixture::PaintedLineBoundary(100, BoundaryRole::kOuterEdge, edge),
      road_fixture::PaintedLineBoundary(150, BoundaryRole::kLaneDivider, divider),
      road_fixture::CurbBoundary(200, 0.0, 0.0, {}),
      road_fixture::CurbBoundary(210, 0.0, 0.0, {}),
      road_fixture::PaintedLineBoundary(250, BoundaryRole::kLaneDivider, divider),
      road_fixture::PaintedLineBoundary(300, BoundaryRole::kOuterEdge, edge),
  });
  return section;
}

bool P0_generates_two_lane_segment(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 1, "P0 did not save one authoritative segment");
  ROAD_TEST_EXPECT(road_test_view::sections(state.derived()).size() == 2, "a straight road was not told by its two ends");
  ROAD_TEST_EXPECT(!state.derived().segment_meshes.empty(), "P0 did not derive a surface mesh");
  ROAD_TEST_EXPECT(!state.derived().footprints.empty(), "P0 did not derive a footprint");
  const auto registered = std::find_if(
      state.graph().layout_templates.begin(), state.graph().layout_templates.end(),
      [section](const auto& item) { return item.id == section; });
  ROAD_TEST_EXPECT(registered != state.graph().layout_templates.end(),
                   "P0 did not save the registered section template");
  ROAD_TEST_EXPECT(registered->strips.size() == 4, "bidirectional layout should have sidewalk/lane/lane/sidewalk");
  ROAD_TEST_EXPECT(std::abs(registered->strips[1].width_m - 3.0) < 1e-9, "lane width is not 3.0m");
  ROAD_TEST_EXPECT(ValidateGraphInvariants(state.graph(), state.derived()).ok, "P0 invariants failed");
  return true;
}

bool P0_two_lane_mesh_shows_sidewalks_curbs_and_markings(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  ROAD_TEST_EXPECT(!road_test_view::sections(state.derived()).empty(), "P0 did not evaluate the section");
  const auto& boundaries = road_test_view::sections(state.derived()).front()->boundaries;
  ROAD_TEST_EXPECT(boundaries.size() >= 7, "P0 section does not expose sidewalk/curb/carriageway edges");
  ROAD_TEST_EXPECT(std::abs(boundaries.front().height_m - 0.132) < 1e-9,
                   "left sidewalk outer edge does not slope across the 1.8m its curb leaves it");
  ROAD_TEST_EXPECT(std::abs(boundaries[1].height_m - 0.15) < 1e-9,
                   "left curb top is not 0.15m above the carriageway edge");
  ROAD_TEST_EXPECT(std::abs(boundaries.back().height_m - 0.132) < 1e-9,
                   "right sidewalk outer edge does not slope across the 1.8m its curb leaves it");
  ROAD_TEST_EXPECT(std::abs(boundaries[5].height_m - 0.15) < 1e-9,
                   "right curb top is not 0.15m above the carriageway edge");
  ROAD_TEST_EXPECT(std::abs(boundaries[2].height_m) < 1e-9, "left carriageway edge is not at road height");
  ROAD_TEST_EXPECT(std::abs(boundaries[4].height_m) < 1e-9, "right carriageway edge is not at road height");
  ROAD_TEST_EXPECT(std::abs(boundaries[3].height_m - 0.06) < 1e-9,
                   "two-lane carriageway does not have a 2% center crown");
  ROAD_TEST_EXPECT(std::abs((boundaries[2].lateral_m - boundaries[1].lateral_m) - 0.2) < 1e-9,
                   "left curb width is not 0.2m");
  ROAD_TEST_EXPECT(std::abs((boundaries[5].lateral_m - boundaries[4].lateral_m) - 0.2) < 1e-9,
                   "right curb width is not 0.2m");
  ROAD_TEST_EXPECT(!state.derived().marking_meshes.empty(), "P0 did not derive marking meshes");
  std::vector<double> outer_line_laterals{};
  for (const auto& boundary : boundaries) {
    if (boundary.marking.enabled &&
        boundary.marking.role == MarkingRole::kCarriagewayEdge) {
      outer_line_laterals.push_back(boundary.lateral_m);
    }
  }
  ROAD_TEST_EXPECT(
      outer_line_laterals.size() == 2 &&
          std::abs(outer_line_laterals[0] + 3.0) < 1e-9 &&
          std::abs(outer_line_laterals[1] - 3.0) < 1e-9,
      "outer lines are not on both carriageway-adjacent curb edges");
  const auto& marking = state.derived().marking_meshes.front();
  ROAD_TEST_EXPECT(!marking.vertices.empty(), "P0 marking mesh has no vertices");
  ROAD_TEST_EXPECT(!marking.indices.empty(), "P0 marking mesh has no triangles");
  std::set<RenderStyleRef> styles{};
  for (const auto& mesh : state.derived().segment_meshes) styles.insert(mesh.style);
  ROAD_TEST_EXPECT(styles.contains(RenderStyleFromSurface(builtin_surface_styles::kAsphalt)) &&
                       styles.contains(RenderStyleFromSurface(builtin_surface_styles::kSidewalk)) &&
                       styles.contains(RenderStyleFromSurface(builtin_surface_styles::kCurb)),
                   "P0 surface meshes are not separated by core style semantics");
  return true;
}

bool mesh_attributes_are_complete(const Mesh& mesh, std::string& failure) {
  ROAD_TEST_EXPECT(mesh.normals.size() == mesh.vertices.size(),
                   "mesh normal count does not match vertex count");
  ROAD_TEST_EXPECT(mesh.uv0.size() == mesh.vertices.size(),
                   "mesh uv count does not match vertex count");
  ROAD_TEST_EXPECT(mesh.material_groups.size() == 1,
                   "mesh does not expose its material group");
  ROAD_TEST_EXPECT(mesh.material_groups.front().style == mesh.style,
                   "mesh material group style does not match mesh style");
  ROAD_TEST_EXPECT(mesh.material_groups.front().index_start == 0,
                   "mesh material group starts after the first index");
  ROAD_TEST_EXPECT(mesh.material_groups.front().index_count == mesh.indices.size(),
                   "mesh material group does not cover every index");
  for (const Vec3d& normal : mesh.normals) {
    ROAD_TEST_EXPECT(std::isfinite(normal.x) && std::isfinite(normal.y) &&
                         std::isfinite(normal.z),
                     "mesh normal is not finite");
  }
  for (const Vec2d& uv : mesh.uv0) {
    ROAD_TEST_EXPECT(std::isfinite(uv.x) && std::isfinite(uv.y),
                     "mesh uv is not finite");
  }
  return true;
}

const Mesh* first_asphalt_mesh_for_segment(const RoadState& state,
                                           RoadSegmentId segment_id) {
  const RenderStyleRef asphalt =
      RenderStyleFromSurface(builtin_surface_styles::kAsphalt);
  const auto found = std::find_if(
      state.derived().segment_meshes.begin(),
      state.derived().segment_meshes.end(),
      [&](const Mesh& mesh) {
        return mesh.owner_segment_id == segment_id && mesh.style == asphalt;
      });
  return found == state.derived().segment_meshes.end() ? nullptr : &*found;
}

double max_u(const Mesh& mesh) {
  double value = -std::numeric_limits<double>::infinity();
  for (const Vec2d& uv : mesh.uv0)
    value = std::max(value, uv.x);
  return value;
}

double indexed_uv_v_span(const Mesh& mesh) {
  double min_v = std::numeric_limits<double>::infinity();
  double max_v = -std::numeric_limits<double>::infinity();
  for (const std::uint32_t index : mesh.indices) {
    if (index >= mesh.uv0.size()) continue;
    min_v = std::min(min_v, mesh.uv0[index].y);
    max_v = std::max(max_v, mesh.uv0[index].y);
  }
  return std::isfinite(min_v) && std::isfinite(max_v) ? max_v - min_v : 0.0;
}

std::vector<Vec2d> uvs_at_yz(const Mesh& mesh, double y, double z) {
  std::vector<Vec2d> out{};
  for (std::size_t index = 0; index < mesh.vertices.size(); ++index) {
    const Vec3d& vertex = mesh.vertices[index];
    if (std::abs(vertex.y - y) <= 1e-9 &&
        std::abs(vertex.z - z) <= 1e-9) {
      out.push_back(mesh.uv0[index]);
    }
  }
  return out;
}

bool has_u_at_x(const Mesh& mesh, double x, double expected_u) {
  for (std::size_t index = 0; index < mesh.vertices.size(); ++index) {
    if (std::abs(mesh.vertices[index].x - x) <= 1e-9 &&
        std::abs(mesh.uv0[index].x - expected_u) <= 1e-9) {
      return true;
    }
  }
  return false;
}

bool has_u_near_segment_distance(const Mesh& mesh, const Path& path,
                                 double segment_distance_m,
                                 double expected_u) {
  const auto center = EvaluatePath(path, segment_distance_m);
  if (!center.ok)
    return false;
  for (std::size_t index = 0; index < mesh.vertices.size(); ++index) {
    const Vec3d& vertex = mesh.vertices[index];
    if (std::hypot(vertex.x - center.value.x, vertex.y - center.value.y) <= 8.0 &&
        std::abs(mesh.uv0[index].x - expected_u) <= 1e-9) {
      return true;
    }
  }
  return false;
}

std::string u_values_at_x(const Mesh& mesh, double x) {
  std::ostringstream out{};
  for (std::size_t index = 0; index < mesh.vertices.size(); ++index) {
    if (std::abs(mesh.vertices[index].x - x) <= 1e-9)
      out << mesh.uv0[index].x << ",";
  }
  return out.str();
}

std::optional<double> nearest_z(const std::vector<Vec3d>& points, Vec2d xy,
                                double max_distance_m) {
  std::optional<double> z{};
  double best = max_distance_m;
  for (const Vec3d& point : points) {
    const double distance = std::hypot(point.x - xy.x, point.y - xy.y);
    if (distance <= best) {
      best = distance;
      z = point.z;
    }
  }
  return z;
}

bool mesh_uv_normals_and_material_groups_are_local(std::string& failure) {
  RoadState short_state{};
  const auto section =
      road_fixture::AddLayout(short_state, road_fixture::BidirectionalLayout(0));
  const auto short_segment = short_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {2.0, 0.0})}), section});
  ROAD_TEST_EXPECT(short_segment.ok, short_segment.error);
  const Mesh* short_mesh =
      first_asphalt_mesh_for_segment(short_state, short_segment.value);
  ROAD_TEST_EXPECT(short_mesh != nullptr, "short segment asphalt mesh is missing");
  ROAD_TEST_EXPECT(mesh_attributes_are_complete(*short_mesh, failure), failure);
  ROAD_TEST_EXPECT(short_mesh->uv_mapping == MeshUvMapping::kWorld,
                   "planar asphalt surface does not use metric UV");
  ROAD_TEST_EXPECT(std::abs(max_u(*short_mesh) - 2.0) < 1e-9,
                   "short asphalt segment U is not measured in meters");
  ROAD_TEST_EXPECT(!short_state.derived().marking_meshes.empty(),
                   "short segment marking mesh is missing");
  ROAD_TEST_EXPECT(mesh_attributes_are_complete(
                        short_state.derived().marking_meshes.front(), failure),
                   failure);
  ROAD_TEST_EXPECT(short_state.derived().marking_meshes.front().uv_mapping ==
                       MeshUvMapping::kWorld,
                   "marking ribbon does not use metric local UV");
  ROAD_TEST_EXPECT(max_u(short_state.derived().marking_meshes.front()) > 0.0,
                   "marking ribbon U does not progress along the line");
  ROAD_TEST_EXPECT(indexed_uv_v_span(short_state.derived().marking_meshes.front()) >
                       0.0,
                   "marking ribbon V does not span the line width");

  RoadState long_state{};
  const auto long_section =
      road_fixture::AddLayout(long_state, road_fixture::BidirectionalLayout(0));
  const auto long_segment = long_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {78.0, 0.0})}), long_section});
  ROAD_TEST_EXPECT(long_segment.ok, long_segment.error);
  const Mesh* long_mesh =
      first_asphalt_mesh_for_segment(long_state, long_segment.value);
  ROAD_TEST_EXPECT(long_mesh != nullptr, "long segment asphalt mesh is missing");
  ROAD_TEST_EXPECT(mesh_attributes_are_complete(*long_mesh, failure), failure);
  ROAD_TEST_EXPECT(std::abs(max_u(*long_mesh) - 78.0) < 1e-9,
                   "long asphalt segment U is not measured in meters");
  ROAD_TEST_EXPECT(std::abs(indexed_uv_v_span(*short_mesh) - 6.0) < 1e-9,
                   "two-lane asphalt V is not measured in lateral meters");
  RoadState wide_state{};
  const auto wide_section =
      road_fixture::AddLayout(wide_state, road_fixture::ExtraLaneLayout(0));
  const auto wide_segment = wide_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {2.0, 0.0})}), wide_section});
  ROAD_TEST_EXPECT(wide_segment.ok, wide_segment.error);
  const Mesh* wide_mesh =
      first_asphalt_mesh_for_segment(wide_state, wide_segment.value);
  ROAD_TEST_EXPECT(wide_mesh != nullptr, "wide asphalt UV fixture is missing");
  ROAD_TEST_EXPECT(indexed_uv_v_span(*wide_mesh) >
                       indexed_uv_v_span(*short_mesh),
                   "wider asphalt section was normalized to the same V span");

  auto branch_segment_u = [](double upstream_length_m) {
    RoadState state{};
    const auto layout =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto upstream = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {upstream_length_m, 0.0})}), layout});
    const auto branch = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 40.0}, {25.0, 40.0})}), layout});
    if (!upstream.ok || !branch.ok) return -1.0;
    const Mesh* mesh = first_asphalt_mesh_for_segment(state, branch.value);
    return mesh == nullptr ? -1.0 : max_u(*mesh);
  };
  const double short_upstream = branch_segment_u(20.0);
  const double long_upstream = branch_segment_u(40.0);
  ROAD_TEST_EXPECT(short_upstream >= 0.0 && long_upstream >= 0.0,
                   "branch UV fixture did not generate asphalt meshes");
  ROAD_TEST_EXPECT(std::abs(short_upstream - long_upstream) < 1e-9,
                   "unrelated upstream segment length changed another segment UV");

  RoadState junction_state{};
  const auto junction_section = road_fixture::AddLayout(
      junction_state, road_fixture::BidirectionalLayout(0));
  const auto base = junction_state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})}), junction_section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = junction_state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 20.0})}), junction_section,
          base.value, 20.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(junction_state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1, "junction UV fixture did not create one junction");
  ROAD_TEST_EXPECT(
      !junctions.front()->junction_geometry.surface_regions.empty(),
      "junction UV fixture has no interior surface region");
  const auto& perimeter =
      junctions.front()->junction_geometry.surface_regions.front().perimeter;
  const Mesh* junction_interior = nullptr;
  for (const Mesh& mesh : junction_state.derived().junction_meshes) {
    ROAD_TEST_EXPECT(mesh_attributes_are_complete(mesh, failure), failure);
    if (mesh.style == RenderStyleFromSurface(builtin_surface_styles::kAsphalt) &&
        mesh.uv_mapping == MeshUvMapping::kWorld &&
        mesh.vertices.size() == perimeter.size() + 1) {
      junction_interior = &mesh;
    }
  }
  ROAD_TEST_EXPECT(junction_interior != nullptr,
                   "junction interior is not emitted as a center fan over the resolved perimeter");
  return true;
}

bool junction_fan_uv_covers_basic_and_asymmetric_cases(
    std::string& failure) {
  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 20.0})}), section,
            base.value, 20.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    ROAD_TEST_EXPECT(junction_fan_is_valid(state, "normal T", failure),
                     failure);
  }
  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto north = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({20.0, 0.0}, {20.0, 24.0})}), section,
            base.value, 20.0});
    ROAD_TEST_EXPECT(north.ok, north.error);
    const auto junctions = road_test_view::junctions(state.derived());
    ROAD_TEST_EXPECT(junctions.size() == 1,
                     "normal cross fixture did not create a T junction");
    const auto south = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({20.0, 0.0}, {20.0, -24.0})}), section,
            junctions.front()->node_id});
    ROAD_TEST_EXPECT(south.ok, south.error);
    ROAD_TEST_EXPECT(junction_fan_is_valid(state, "normal cross", failure),
                     failure);
  }
  {
    RoadState state{};
    auto asymmetric = road_fixture::BidirectionalLayout(0);
    asymmetric.alignment_offset_from_left_m = 2.0;
    const auto base_section = road_fixture::AddLayout(state, asymmetric);
    const auto branch_section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), base_section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), branch_section,
            base.value, 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    ROAD_TEST_EXPECT(junction_fan_is_valid(state, "asymmetric width T", failure),
                     failure);
  }
  return true;
}

// How much picture one square metre of face carries, least and most.
std::pair<double, double> picture_scale(const Mesh& mesh) {
  std::pair<double, double> scale{std::numeric_limits<double>::max(), 0.0};
  for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
    const auto a = mesh.indices[index];
    const auto b = mesh.indices[index + 1];
    const auto c = mesh.indices[index + 2];
    const Vec3d& p = mesh.vertices[a];
    const Vec3d ab{mesh.vertices[b].x - p.x, mesh.vertices[b].y - p.y, mesh.vertices[b].z - p.z};
    const Vec3d ac{mesh.vertices[c].x - p.x, mesh.vertices[c].y - p.y, mesh.vertices[c].z - p.z};
    const double area = std::hypot(ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z,
                                   ab.x * ac.y - ab.y * ac.x);
    if (area < 1e-6) continue;
    const Vec2d ub{mesh.uv0[b].x - mesh.uv0[a].x, mesh.uv0[b].y - mesh.uv0[a].y};
    const Vec2d uc{mesh.uv0[c].x - mesh.uv0[a].x, mesh.uv0[c].y - mesh.uv0[a].y};
    const double ratio = std::abs(ub.x * uc.y - ub.y * uc.x) / area;
    scale.first = std::min(scale.first, ratio);
    scale.second = std::max(scale.second, ratio);
  }
  return scale;
}

bool a_kerb_of_any_height_carries_its_picture_unstretched(std::string& failure) {
  for (const double height_m : {0.02, 0.05, 0.15, 0.25}) {
    RoadState state{};
    auto section = road_fixture::BidirectionalLayout(0);
    for (auto& boundary : section.boundaries) {
      if (boundary.role != BoundaryRole::kCurb) continue;
      for (auto& point : boundary.contour) {
        if (point.height_m > 0.0) point.height_m = height_m;
      }
    }
    const auto layout = road_fixture::AddLayout(state, section);
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value, 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    std::size_t kerbs = 0;
    for (const auto* meshes : {&state.derived().segment_meshes, &state.derived().junction_meshes}) {
      // Round a corner the outside is longer than the middle the joints follow.
      const double slack = meshes == &state.derived().segment_meshes ? 1e-6 : 0.15;
      for (const Mesh& mesh : *meshes) {
        if (mesh.uv_mapping != MeshUvMapping::kAlongProfile) continue;
        ++kerbs;
        const auto [least, most] = picture_scale(mesh);
        ROAD_TEST_EXPECT(least > 1.0 - slack && most < 1.0 + slack,
                         "a kerb " + std::to_string(height_m) + " m high stretches its picture " +
                             std::to_string(least) + " to " + std::to_string(most));
      }
    }
    ROAD_TEST_EXPECT(kerbs >= 4, "the kerbs of the segments and the junction were not checked");
  }
  return true;
}

struct Facet {
  Vec3d middle{};
  Vec3d normal{};
  double area = 0.0;
};

Vec3d minus(const Vec3d& a, const Vec3d& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
double dot(const Vec3d& a, const Vec3d& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Facet facet_of(const Mesh& mesh, std::size_t first) {
  const Vec3d& a = mesh.vertices[mesh.indices[first]];
  const Vec3d& b = mesh.vertices[mesh.indices[first + 1]];
  const Vec3d& c = mesh.vertices[mesh.indices[first + 2]];
  const Vec3d u = minus(b, a);
  const Vec3d v = minus(c, a);
  const Vec3d n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
  const double twice = std::sqrt(dot(n, n));
  if (twice < 1e-12) return {};
  return {{(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0, (a.z + b.z + c.z) / 3.0},
          {n.x / twice, n.y / twice, n.z / twice},
          twice * 0.5};
}

// How far `at` is from the triangle, or infinity where it is not over it.
double height_over(const Mesh& mesh, std::size_t first, const Facet& facet, const Vec3d& at) {
  for (std::size_t corner = 0; corner < 3; ++corner) {
    const Vec3d& a = mesh.vertices[mesh.indices[first + corner]];
    const Vec3d& b = mesh.vertices[mesh.indices[first + (corner + 1) % 3]];
    const Vec3d side = minus(b, a);
    const Vec3d to = minus(at, a);
    const Vec3d turn{side.y * to.z - side.z * to.y, side.z * to.x - side.x * to.z, side.x * to.y - side.y * to.x};
    if (dot(turn, facet.normal) < -0.003 * std::sqrt(dot(side, side))) return std::numeric_limits<double>::infinity();
  }
  return std::abs(dot(minus(at, facet.middle), facet.normal));
}

// The faces of `contour` themselves, cut short enough to follow a bend.
city::road::RunShape plain_shape(std::vector<city::road::ProfilePoint> contour, double length_m) {
  city::road::RunShape shape{length_m, std::move(contour), 0.0, {}, {}, {}, {}};
  const auto cuts = static_cast<std::uint32_t>(std::ceil(length_m / 0.1));
  double v = 0.0;
  for (std::size_t face = 0; face + 1 < shape.contour.size(); ++face) {
    const auto& a = shape.contour[face];
    const auto& b = shape.contour[face + 1];
    const double dy = b.lateral_m - a.lateral_m;
    const double dz = b.height_m - a.height_m;
    const double width = std::hypot(dy, dz);
    const auto base = static_cast<std::uint32_t>(shape.vertices.size());
    for (std::uint32_t cut = 0; cut <= cuts; ++cut) {
      const double x = length_m * cut / cuts;
      for (const auto& [point, at_v] : {std::pair{a, v}, {b, v + width}}) {
        shape.vertices.push_back({x, point.lateral_m, point.height_m});
        shape.normals.push_back({0.0, -dz / width, dy / width});
        shape.uv0.push_back({x, at_v});
      }
      if (cut == cuts) break;
      const std::uint32_t p = base + cut * 2;
      shape.indices.insert(shape.indices.end(), {p, p + 2, p + 1, p + 1, p + 2, p + 3});
    }
    v += width;
  }
  return shape;
}

bool a_shape_is_laid_along_every_kind_of_run(std::string& failure) {
  const std::vector<city::road::ProfilePoint> gutter{{-0.1, 0.0}, {0.0, 0.0}, {0.0, -0.1}, {0.25, -0.075}, {0.35, -0.07}};
  std::map<std::string, std::size_t> cells{};
  for (const std::string line : {"straight", "curve", "slope"}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    const double rise = line == "slope" ? 4.0 : 0.0;
    const auto span = line == "curve" ? MakeBezier({-40.0, 0.0}, {-15.0, 0.0}, {15.0, 12.0}, {40.0, 12.0})
                                      : MakeLine({-40.0, 0.0}, {40.0, 0.0});
    city::road::AddSegmentRequest request{MakePath({span}), layout};
    request.start_elevation_m = 0.0;
    request.end_elevation_m = rise;
    const auto base = state.AddSegment(request);
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto end = state.graph().segments.front().node_b;
    const double end_y = span.p3.y;
    city::road::AddSegmentConnectedToRequest bend{
        MakePath({MakeLine({40.0, end_y}, {60.0, end_y + 35.0})}), layout, end};
    const auto bent = state.AddSegmentConnectedTo(bend);
    ROAD_TEST_EXPECT(bent.ok, bent.error);
    const auto middle = line == "curve" ? Vec2d{0.0, 6.0} : Vec2d{0.0, 0.0};
    const auto branch = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
        MakePath({MakeLine(middle, {middle.x, middle.y - 40.0})}), layout, base.value,
        line == "curve" ? state.derived().segments.front().length_m * 0.5 : 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);

    for (const auto& [place, meshes] : {std::pair{std::string{"segment"}, &state.derived().segment_meshes},
                                        {std::string{"bend"}, &state.derived().connection_meshes},
                                        {std::string{"corner"}, &state.derived().junction_meshes}}) {
      for (const Mesh& mesh : *meshes) {
        ROAD_TEST_EXPECT(mesh.runs.empty() == (mesh.uv_mapping == MeshUvMapping::kWorld),
                         "only what is swept along a profile has runs");
        double face_area = 0.0;
        double run_area = 0.0;
        std::vector<Facet> faces{};
        for (std::size_t first = 0; first < mesh.indices.size(); first += 3) {
          faces.push_back(facet_of(mesh, first));
          face_area += faces.back().area;
        }
        for (const auto& run : mesh.runs) {
          const double run_m = run.along_m.back();
          for (const std::string piece : {"multiple", "remainder", "shorter"}) {
            const double length_m = piece == "multiple"    ? run_m / std::max(1.0, std::floor(run_m / 0.6))
                                    : piece == "remainder" ? std::min(0.7, run_m * 0.61)
                                                           : run_m * 1.7;
            if (length_m < 0.1 || (place == "segment" && piece == "shorter")) continue;
            const std::string where = line + "/" + place + "/" + piece;
            const auto shape = plain_shape(gutter, length_m);
            Mesh laid{};
            ROAD_TEST_EXPECT(city::road::LayAlong(run, shape, laid), where + ": the gutter does not fit its own road");
            const bool mirrored = run.points[0].z < run.points[run.points_per_row - 1].z;
            ++cells[where + (mirrored ? "/mirrored" : "/as is")];
            double farthest_u = 0.0;
            for (const Vec2d& uv : laid.uv0) farthest_u = std::max(farthest_u, uv.x);
            ROAD_TEST_EXPECT(std::abs(farthest_u - run_m) < 0.002, where + ": it does not end where the run does");
            for (std::size_t first = 0; first < laid.indices.size(); first += 3) {
              const Facet facet = facet_of(laid, first);
              if (piece == "multiple") run_area += facet.area;
              if (first % 21 != 0 || facet.area < 1e-6) continue;
              double nearest = std::numeric_limits<double>::infinity();
              double agrees = -1.0;
              for (std::size_t index = 0; index < faces.size(); ++index) {
                const double off = height_over(mesh, index * 3, faces[index], facet.middle);
                if (off < 0.01) agrees = std::max(agrees, dot(faces[index].normal, facet.normal));
                nearest = std::min(nearest, off);
              }
              ROAD_TEST_EXPECT(nearest < 0.01, where + ": it is " + std::to_string(nearest) + " m off the profile");
              ROAD_TEST_EXPECT(agrees > 0.98, where + ": a face is turned away");
              for (std::size_t corner = 0; corner < 3; ++corner)
                ROAD_TEST_EXPECT(dot(laid.normals[laid.indices[first + corner]], facet.normal) > 0.97,
                                 where + ": a normal does not stand on its face");
            }
          }
          auto fewer = gutter;
          fewer.pop_back();
          Mesh none{};
          ROAD_TEST_EXPECT(!city::road::LayAlong(run, plain_shape(fewer, 0.6), none) && none == Mesh{},
                           line + "/" + place + ": a shape with fewer corners was laid");
        }
        if (!mesh.runs.empty())
          ROAD_TEST_EXPECT(std::abs(run_area / face_area - 1.0) < 0.02,
                           line + "/" + place + ": the runs cover " + std::to_string(run_area / face_area) +
                               " of the faces");
      }
      for (const std::string piece : {"multiple", "remainder", "shorter"}) {
        if (place == "segment" && piece == "shorter") continue;
        for (const std::string side : {"as is", "mirrored"}) {
          // Whatever turns a junction corner has the site on the same hand.
          if (place == "corner" && side == "mirrored") continue;
          ROAD_TEST_EXPECT(cells[line + "/" + place + "/" + piece + "/" + side] > 0,
                           "not reached: " + line + "/" + place + "/" + piece + "/" + side);
        }
      }
    }
  }
  return true;
}

bool blocks_stay_square_to_a_road_that_folds(std::string& failure) {
  const std::vector<city::road::ProfilePoint> gutter{{-0.1, 0.0}, {0.0, 0.0}, {0.0, -0.1}, {0.25, -0.075}, {0.35, -0.07}};
  const auto shape = plain_shape(gutter, 0.6);
  for (const double turn_deg : {-110.0, -90.0, -40.0, 40.0, 90.0, 110.0}) {
    const std::string where = "a turn of " + std::to_string(turn_deg);
    const double turn = turn_deg * 3.14159265358979 / 180.0;
    const std::array<Vec2d, 2> ahead{Vec2d{1.0, 0.0}, Vec2d{std::cos(turn), std::sin(turn)}};
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
    const auto base = state.AddSegment({MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto bent = state.AddSegmentConnectedTo(
        {MakePath({MakeLine({0.0, 0.0}, {ahead[1].x * 40.0, ahead[1].y * 40.0})}), layout,
         state.graph().segments.front().node_b});
    ROAD_TEST_EXPECT(bent.ok, bent.error);
    std::size_t joints = 0;
    for (const Mesh& mesh : state.derived().connection_meshes) {
      double laid_area = 0.0;
      double swept_area = 0.0;
      if (mesh.runs.empty()) continue;
      for (std::size_t first = 0; first < mesh.indices.size(); first += 3) swept_area += facet_of(mesh, first).area;
      for (const auto& run : mesh.runs) {
        Mesh laid{};
        ROAD_TEST_EXPECT(city::road::LayAlong(run, shape, laid), where + ": the gutter was not laid");
        for (std::size_t first = 0; first < laid.indices.size(); first += 3) {
          laid_area += facet_of(laid, first).area;
          for (std::size_t corner = 0; corner < 3; ++corner) {
            const std::uint32_t a = laid.indices[first + corner];
            const std::uint32_t b = laid.indices[first + (corner + 1) % 3];
            const double block = laid.uv0[a].x / 0.6;
            const Vec2d across{laid.vertices[b].x - laid.vertices[a].x, laid.vertices[b].y - laid.vertices[a].y};
            const double width = std::hypot(across.x, across.y);
            if (std::abs(block - std::round(block)) > 1e-6 || std::abs(laid.uv0[a].x - laid.uv0[b].x) > 1e-6 || width < 0.02)
              continue;
            ++joints;
            const auto off = [&](Vec2d way) { return std::abs(across.x * way.x + across.y * way.y) / width; };
            ROAD_TEST_EXPECT(std::min(off(ahead[0]), off(ahead[1])) < 0.02,
                             where + ": a joint leans by " + std::to_string(std::min(off(ahead[0]), off(ahead[1]))));
          }
        }
      }
      ROAD_TEST_EXPECT(std::abs(laid_area / swept_area - 1.0) < 0.02,
                       where + ": the blocks cover " + std::to_string(laid_area / swept_area) + " of the gutter");
    }
    ROAD_TEST_EXPECT(joints > 0, where + ": there are no joints to look at");
  }
  return true;
}

// A material that fits its blocks into these lengths has whole ones, and one
// piece for each corner that was cut square.
bool a_laid_gutter_tells_its_lengths(std::string& failure) {
  const std::vector<city::road::ProfilePoint> gutter{{-0.1, 0.0}, {0.0, 0.0}, {0.0, -0.1}, {0.25, -0.075}, {0.35, -0.07}};
  const auto shape = plain_shape(gutter, 0.6);
  for (const double turn_deg : {-90.0, 90.0}) {
    const double turn = turn_deg * 3.14159265358979 / 180.0;
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
    const auto base = state.AddSegment({MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto bent = state.AddSegmentConnectedTo(
        {MakePath({MakeLine({0.0, 0.0}, {std::cos(turn) * 40.0, std::sin(turn) * 40.0})}), layout,
         state.graph().segments.front().node_b});
    ROAD_TEST_EXPECT(bent.ok, bent.error);
    std::size_t corners = 0;
    for (const auto* meshes : {&state.derived().segment_meshes, &state.derived().connection_meshes}) {
      for (const Mesh& mesh : *meshes) {
        for (const auto& run : mesh.runs) {
          Mesh laid{};
          ROAD_TEST_EXPECT(city::road::LayAlong(run, shape, laid) && laid.laid.size() == laid.vertices.size(),
                           "a vertex does not know its length");
          std::vector<city::road::LaidLength> lengths{};
          for (const auto& length : laid.laid) {
            if (lengths.empty() || !(lengths.back().start == length.start)) lengths.push_back(length);
          }
          ROAD_TEST_EXPECT(std::abs(lengths.front().from_m) < 1e-9 && std::abs(lengths.back().to_m - run.along_m.back()) < 1e-9,
                           "the lengths do not cover the run");
          for (const auto& length : laid.laid)
            ROAD_TEST_EXPECT(std::abs(length.edge_m - 0.1) < 1e-6 && std::abs(length.foot_m - 0.2) < 1e-6,
                             "the kerb stands somewhere else");
          if (lengths.size() == 1) continue;
          ++corners;
          ROAD_TEST_EXPECT(lengths.size() == 2 && lengths[0].end == lengths[1].start,
                           "the two sides of a corner disagree about where it is");
          double fold_m = 0.0;
          for (std::size_t at = 0; at < laid.vertices.size(); ++at) {
            if (laid.laid[at].start == lengths[0].start) fold_m = std::max(fold_m, laid.uv0[at].x);
          }
          ROAD_TEST_EXPECT(lengths[0].to_m < fold_m - 0.3 || lengths[0].to_m == lengths[0].from_m,
                           "a joint runs into the fold");
        }
      }
    }
    ROAD_TEST_EXPECT(corners > 0, "no gutter was cut square");
  }
  return true;
}

// An L gutter whose upper edge is turned with a 20 mm radius, in blocks with a
// groove between them.
city::road::RunShape rounded_shape() {
  const std::vector<city::road::ProfilePoint> gutter{{-0.1, 0.0}, {0.0, 0.0}, {0.0, -0.1}, {0.25, -0.075}, {0.35, -0.07}};
  std::vector<Vec2d> outline{{-0.1, 0.0}};
  for (int step = 0; step <= 4; ++step) {
    const double angle = 0.5 * 3.14159265358979 * step / 4;
    outline.push_back({-0.02 + 0.02 * std::sin(angle), -0.02 + 0.02 * std::cos(angle)});
  }
  outline.insert(outline.end(), {{0.0, -0.1}, {0.25, -0.075}, {0.35, -0.07}});
  city::road::RunShape shape{0.6, gutter, 0.02, {}, {}, {}, {}};
  double v = 0.0;
  for (std::size_t face = 0; face + 1 < outline.size(); ++face) {
    const Vec2d a = outline[face];
    const Vec2d b = outline[face + 1];
    const double width = std::hypot(b.x - a.x, b.y - a.y);
    const auto base = static_cast<std::uint32_t>(shape.vertices.size());
    for (const double x : {0.0, 0.6}) {
      for (const auto& [at, at_v] : {std::pair{a, v}, {b, v + width}}) {
        shape.vertices.push_back({x, at.x, at.y});
        shape.normals.push_back({0.0, (a.y - b.y) / width, (b.x - a.x) / width});
        shape.uv0.push_back({x, at_v});
      }
    }
    shape.indices.insert(shape.indices.end(), {base, base + 2, base + 1, base + 1, base + 2, base + 3});
    v += width;
  }
  return shape;
}

bool a_rounded_kerb_keeps_its_rounding_at_every_height(std::string& failure) {
  const auto shape = rounded_shape();
  // How high the step stands at either end of the run.
  for (const auto& [from_m, to_m] : {std::pair{0.1, 0.1}, {0.25, 0.25}, {0.05, 0.05}, {0.02, 0.02}, {0.0, 0.0},
                                     {0.1, 0.02}, {0.25, 0.0}, {0.0, 0.15}}) {
    for (const bool mirrored : {false, true}) {
      const std::string where = std::to_string(from_m) + " to " + std::to_string(to_m) + (mirrored ? " mirrored" : "");
      city::road::ProfileRun run{5, {}, {}};
      std::array<std::vector<Vec3d>, 5> rails{};
      std::vector<Vec3d> rounding_centre{};
      for (int row = 0; row <= 4; ++row) {
        // A quarter turn, so the blocks have to bend as well.
        const double angle = 0.4 * row;
        const double step_m = from_m + (to_m - from_m) * row / 4;
        std::vector<Vec3d> points{};
        for (const auto& [lateral, height] : {std::pair{-0.1, 0.0}, {0.0, 0.0}, {0.0, -step_m}, {0.25, 0.025 - step_m}, {0.35, 0.03 - step_m}}) {
          const double radius = 3.0 + (mirrored ? lateral : -lateral);
          points.push_back({radius * std::sin(angle), 3.0 - radius * std::cos(angle), height});
        }
        for (std::size_t index = 0; index < 5; ++index) rails[index].push_back(points[index]);
        const double centre_m = 3.0 + (mirrored ? -0.02 : 0.02);
        rounding_centre.push_back({centre_m * std::sin(angle), 3.0 - centre_m * std::cos(angle), -0.02});
        if (mirrored) std::reverse(points.begin(), points.end());
        run.points.insert(run.points.end(), points.begin(), points.end());
        run.along_m.push_back(row == 0 ? 0.0 : run.along_m.back() + 3.0 * 2.0 * std::sin(0.2));
      }
      Mesh laid{};
      ROAD_TEST_EXPECT(city::road::LayAlong(run, shape, laid), where + ": the kerb was not laid");
      for (std::size_t index = 0; index < laid.vertices.size(); ++index)
        ROAD_TEST_EXPECT(std::isfinite(laid.vertices[index].z) && std::isfinite(laid.normals[index].z) &&
                             std::isfinite(laid.uv0[index].y), where + ": a vertex has no place");

      const auto off_line = [](const std::vector<Vec3d>& line, const Vec3d& at) {
        double nearest = std::numeric_limits<double>::infinity();
        for (std::size_t index = 0; index + 1 < line.size(); ++index) {
          const Vec3d run_to = minus(line[index + 1], line[index]);
          const double t = std::clamp(dot(minus(at, line[index]), run_to) / dot(run_to, run_to), 0.0, 1.0);
          const Vec3d off = minus(at, {line[index].x + run_to.x * t, line[index].y + run_to.y * t, line[index].z + run_to.z * t});
          nearest = std::min(nearest, std::sqrt(dot(off, off)));
        }
        return nearest;
      };
      // Each edge of the mesh that has no face on its other side.
      std::map<std::array<long long, 6>, int> sides{};
      const auto key = [](const Vec3d& a, const Vec3d& b) {
        const auto round = [](double value) { return std::llround(value * 1e6); };
        std::array<long long, 3> from{round(a.x), round(a.y), round(a.z)};
        std::array<long long, 3> to{round(b.x), round(b.y), round(b.z)};
        if (to < from) std::swap(from, to);
        return std::array<long long, 6>{from[0], from[1], from[2], to[0], to[1], to[2]};
      };
      for (std::size_t first = 0; first < laid.indices.size(); first += 3) {
        for (std::size_t corner = 0; corner < 3; ++corner)
          ++sides[key(laid.vertices[laid.indices[first + corner]], laid.vertices[laid.indices[first + (corner + 1) % 3]])];
      }
      double walkway_m = 0.0;
      double road_m = 0.0;
      for (const auto& [side, count] : sides) {
        if (count % 2 == 0) continue;
        const Vec3d a{side[0] * 1e-6, side[1] * 1e-6, side[2] * 1e-6};
        const Vec3d b{side[3] * 1e-6, side[4] * 1e-6, side[5] * 1e-6};
        const Vec3d run_to = minus(b, a);
        const double length = std::sqrt(dot(run_to, run_to));
        if (length < 1e-5) continue;
        const bool walkway = off_line(rails[0], a) < 1e-5 && off_line(rails[0], b) < 1e-5;
        const bool road = off_line(rails[4], a) < 1e-5 && off_line(rails[4], b) < 1e-5;
        const auto at_end = [&](std::size_t row) {
          const Vec3d along = minus(rails[4][row], rails[0][row]);
          const Vec3d way{-along.y, along.x, 0.0};
          return std::abs(dot(minus(a, rails[0][row]), way)) < 1e-5 && std::abs(dot(minus(b, rails[0][row]), way)) < 1e-5;
        };
        ROAD_TEST_EXPECT(walkway || road || at_end(0) || at_end(4), where + ": there is a gap in the kerb");
        if (at_end(0) || at_end(4)) continue;
        (walkway ? walkway_m : road_m) += length;
      }
      const auto length_of_line = [](const std::vector<Vec3d>& line) {
        double sum = 0.0;
        for (std::size_t index = 1; index < line.size(); ++index) {
          const Vec3d run_to = minus(line[index], line[index - 1]);
          sum += std::sqrt(dot(run_to, run_to));
        }
        return sum;
      };
      ROAD_TEST_EXPECT(std::abs(walkway_m - length_of_line(rails[0])) < 1e-3 &&
                           std::abs(road_m - length_of_line(rails[4])) < 1e-3,
                       where + ": the kerb leaves the edge of what is beside it");

      if (from_m != to_m || from_m < 0.04) continue;
      std::size_t rounded = 0;
      for (const Vec3d& at : laid.vertices) {
        if (at.z < -0.02 || at.z > -1e-4) continue;
        ++rounded;
        const double radius_m = off_line(rounding_centre, at);
        ROAD_TEST_EXPECT(radius_m > 0.019 && radius_m < 0.0203,
                         where + ": the rounding was stretched to " + std::to_string(radius_m));
      }
      ROAD_TEST_EXPECT(rounded > 0, where + ": the rounding is not there");
    }
  }
  return true;
}

bool gutter_uv_runs_along_the_road_and_the_contour(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto sections = road_test_view::sections(state.derived());
  ROAD_TEST_EXPECT(!sections.empty(), "gutter UV fixture has no section");
  const auto& boundaries = sections.front()->boundaries;
  ROAD_TEST_EXPECT(boundaries.size() >= 4, "gutter UV fixture has no vertical gutter face");
  ROAD_TEST_EXPECT(std::abs(boundaries[2].lateral_m - boundaries[3].lateral_m) < 1e-9 &&
                       std::abs(boundaries[2].height_m - boundaries[3].height_m) > 1e-9,
                   "gutter UV fixture no longer has a vertical profile face");

  const auto curb_mesh = std::find_if(
      state.derived().segment_meshes.begin(), state.derived().segment_meshes.end(),
      [](const Mesh& mesh) {
        return mesh.style == RenderStyleFromSurface(builtin_surface_styles::kCurb);
      });
  ROAD_TEST_EXPECT(curb_mesh != state.derived().segment_meshes.end(),
                   "gutter UV fixture has no curb mesh");
  ROAD_TEST_EXPECT(curb_mesh->uv_mapping == MeshUvMapping::kAlongProfile,
                   "gutter sweep is not measured along its profile");
  ROAD_TEST_EXPECT(std::abs(max_u(*curb_mesh) - 80.0) < 1e-9,
                   "gutter U is not the length of the road in metres");
  const std::vector<Vec2d> top =
      uvs_at_yz(*curb_mesh, boundaries[2].lateral_m, boundaries[2].height_m);
  const std::vector<Vec2d> bottom =
      uvs_at_yz(*curb_mesh, boundaries[3].lateral_m, boundaries[3].height_m);
  ROAD_TEST_EXPECT(!top.empty() && !bottom.empty(),
                   "gutter vertical face vertices were not emitted");
  ROAD_TEST_EXPECT(std::abs(top.front().y - bottom.front().y) > 1e-9,
                   "gutter vertical face collapsed to one V coordinate");
  ROAD_TEST_EXPECT(std::abs(top.front().y - boundaries[2].profile_v_m) < 1e-9 &&
                       std::abs(bottom.front().y - boundaries[3].profile_v_m) < 1e-9,
                   "gutter V is not the profile-local contour distance");
  ROAD_TEST_EXPECT(boundaries[1].profile_v_m < boundaries[2].profile_v_m &&
                       boundaries[2].profile_v_m < boundaries[3].profile_v_m &&
                       boundaries[3].profile_v_m < boundaries[4].profile_v_m,
                   "default profile V does not progress along the gutter contour");

  const auto* corridor =
      city::road::FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "gutter transition UV fixture has no corridor");
  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  request.lane_width_m = 3.0;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "gutter transition UV range could not be resolved");
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, added.error);
  const Mesh* asphalt =
      first_asphalt_mesh_for_segment(state, segment.value);
  ROAD_TEST_EXPECT(asphalt != nullptr, "transition UV fixture has no asphalt mesh");
  ROAD_TEST_EXPECT(asphalt->uv_mapping == MeshUvMapping::kWorld,
                   "transition asphalt did not keep metric planar UV");
  ROAD_TEST_EXPECT(has_u_at_x(*asphalt, 20.0, 20.0) &&
                       !has_u_at_x(*asphalt, 20.0, 0.0),
                   "U starts again where the transition starts");
  ROAD_TEST_EXPECT(has_u_at_x(*asphalt, 60.0, 60.0) &&
                       !has_u_at_x(*asphalt, 60.0, 0.0),
                   "U starts again where the transition ends: " +
                       u_values_at_x(*asphalt, 60.0));

  RoadState short_state{};
  const auto short_layout =
      road_fixture::AddLayout(short_state, road_fixture::BidirectionalLayout(0));
  const auto short_segment = short_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {10.0, 0.0})}), short_layout});
  ROAD_TEST_EXPECT(short_segment.ok, short_segment.error);
  const auto* short_corridor =
      city::road::FindCorridorForSegment(short_state.graph(), short_segment.value);
  ROAD_TEST_EXPECT(short_corridor != nullptr, "short transition UV fixture has no corridor");
  city::road::AddLaneRequest short_request{};
  short_request.corridor_id = short_corridor->id;
  short_request.direction = city::road::LaneTravelDirection::kAlongSegment;
  short_request.side = city::road::RoadSide::kLeft;
  short_request.lane_width_m = 3.0;
  ROAD_TEST_EXPECT(SetAddLaneRange(short_state, short_request, 2.0, 4.0),
                   "short transition UV range could not be resolved");
  const auto short_added = short_state.AddLane(short_request);
  ROAD_TEST_EXPECT(short_added.ok, short_added.error);
  const Mesh* short_asphalt =
      first_asphalt_mesh_for_segment(short_state, short_segment.value);
  ROAD_TEST_EXPECT(short_asphalt != nullptr, "short transition UV fixture has no asphalt mesh");
  ROAD_TEST_EXPECT(has_u_at_x(*short_asphalt, 2.0, 2.0) &&
                       has_u_at_x(*short_asphalt, 4.0, 4.0),
                   "short transition asphalt did not keep meter-scaled local U");

  RoadState curve_state{};
  const auto curve_layout =
      road_fixture::AddLayout(curve_state, road_fixture::BidirectionalLayout(0));
  const Path curve_path = MakePath({MakeBezier({0.0, 0.0}, {30.0, 0.0},
                                               {30.0, 40.0}, {60.0, 40.0})});
  const auto curve_segment = curve_state.AddSegment(
      city::road::AddSegmentRequest{curve_path, curve_layout});
  ROAD_TEST_EXPECT(curve_segment.ok, curve_segment.error);
  const auto* curve_corridor =
      city::road::FindCorridorForSegment(curve_state.graph(), curve_segment.value);
  ROAD_TEST_EXPECT(curve_corridor != nullptr, "curve transition UV fixture has no corridor");
  city::road::AddLaneRequest curve_request{};
  curve_request.corridor_id = curve_corridor->id;
  curve_request.direction = city::road::LaneTravelDirection::kAgainstSegment;
  curve_request.side = city::road::RoadSide::kRight;
  curve_request.lane_width_m = 3.0;
  ROAD_TEST_EXPECT(SetAddLaneRange(curve_state, curve_request, 20.0, 40.0),
                   "curve transition UV range could not be resolved");
  const auto curve_added = curve_state.AddLane(curve_request);
  ROAD_TEST_EXPECT(curve_added.ok, curve_added.error);
  const Mesh* curve_asphalt =
      first_asphalt_mesh_for_segment(curve_state, curve_segment.value);
  ROAD_TEST_EXPECT(curve_asphalt != nullptr, "curve transition UV fixture has no asphalt mesh");
  ROAD_TEST_EXPECT(has_u_near_segment_distance(*curve_asphalt, curve_path, 20.0, 20.0) &&
                       has_u_near_segment_distance(*curve_asphalt, curve_path, 40.0, 40.0),
                   "curve transition asphalt did not keep meter-scaled local U");

  const auto saved = short_state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  std::string reversed_archive = saved.value;
  const std::string old_value = "corridor.0.segment.0.reversed=0";
  const std::string new_value = "corridor.0.segment.0.reversed=1";
  const std::size_t position = reversed_archive.find(old_value);
  ROAD_TEST_EXPECT(position != std::string::npos,
                   "reversed UV fixture archive field is missing");
  reversed_archive.replace(position, old_value.size(), new_value);
  const auto reversed = RoadState::Load(reversed_archive);
  ROAD_TEST_EXPECT(reversed.ok, reversed.error);
  const Mesh* reversed_asphalt =
      first_asphalt_mesh_for_segment(reversed.value, short_segment.value);
  ROAD_TEST_EXPECT(reversed_asphalt != nullptr,
                   "reversed transition UV fixture has no asphalt mesh");
  ROAD_TEST_EXPECT(has_u_at_x(*reversed_asphalt, 2.0, 2.0) &&
                       has_u_at_x(*reversed_asphalt, 4.0, 4.0),
                   "reversed corridor changed segment-local metric UV lengths");
  return true;
}

bool road_elevation_profile_drives_derived_geometry(std::string& failure) {
  RoadState state{};
  const auto layout =
      road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  city::road::AddSegmentRequest request{};
  request.alignment = MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})});
  request.layout_template = layout;
  request.start_elevation_m = 0.0;
  request.end_elevation_m = 10.0;
  const auto segment = state.AddSegment(request);
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  ROAD_TEST_EXPECT(state.graph().nodes.size() == 2 &&
                       state.graph().nodes.front().elevation_m == 0.0 &&
                       state.graph().nodes.back().elevation_m == 10.0,
                   "road node elevation is not authoritative");
  const auto derived_segment = std::find_if(
      state.derived().segments.begin(), state.derived().segments.end(),
      [id = segment.value](const auto& item) { return item.id == id; });
  ROAD_TEST_EXPECT(derived_segment != state.derived().segments.end(),
                   "elevated segment was not derived");
  ROAD_TEST_EXPECT(derived_segment->start_elevation_m == 0.0 &&
                       derived_segment->end_elevation_m == 10.0,
                   "derived segment did not keep endpoint elevations");

  const Mesh* asphalt = first_asphalt_mesh_for_segment(state, segment.value);
  ROAD_TEST_EXPECT(asphalt != nullptr, "elevated asphalt mesh is missing");
  // One in ten all the way, with the section's own heights on top.
  const auto follows_the_grade = [](const std::vector<Vec3d>& points) {
    double least_x = 100.0;
    double most_x = 0.0;
    for (const Vec3d& point : points) {
      if (std::abs(point.z - point.x * 0.1) > 0.2) return false;
      least_x = std::min(least_x, point.x);
      most_x = std::max(most_x, point.x);
    }
    return most_x - least_x > 90.0;
  };
  ROAD_TEST_EXPECT(follows_the_grade(asphalt->vertices),
                   "asphalt surface does not follow the vertical profile");
  const auto curb = std::find_if(
      state.derived().segment_meshes.begin(), state.derived().segment_meshes.end(),
      [](const Mesh& mesh) {
        return mesh.style == RenderStyleFromSurface(builtin_surface_styles::kCurb);
      });
  ROAD_TEST_EXPECT(curb != state.derived().segment_meshes.end(),
                   "elevated gutter mesh is missing");
  double gutter_min = std::numeric_limits<double>::infinity();
  double gutter_max = -std::numeric_limits<double>::infinity();
  for (const Vec3d& vertex : curb->vertices) {
    if (vertex.x > 99.0) {
      gutter_min = std::min(gutter_min, vertex.z);
      gutter_max = std::max(gutter_max, vertex.z);
    }
  }
  ROAD_TEST_EXPECT(gutter_max - gutter_min > 0.05,
                   "gutter profile local height collapsed on a grade");

  bool marking_on_grade = false;
  for (const DerivedMarking& marking : state.derived().markings) {
    if (follows_the_grade(marking.points)) {
      marking_on_grade = true;
      break;
    }
  }
  ROAD_TEST_EXPECT(marking_on_grade, "road marking does not follow the grade");
  ROAD_TEST_EXPECT(!state.derived().segment_lane_paths.empty(),
                   "elevated lane path is missing");
  bool lane_path_on_grade = false;
  for (const auto& lane_path : state.derived().segment_lane_paths) {
    if (follows_the_grade(lane_path.points)) {
      lane_path_on_grade = true;
      break;
    }
  }
  ROAD_TEST_EXPECT(lane_path_on_grade,
                   "segment lane path does not follow the grade");

  RoadState curve_state{};
  const auto curve_layout =
      road_fixture::AddLayout(curve_state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest curve_request{};
  curve_request.alignment =
      MakePath({MakeBezier({0.0, 0.0}, {30.0, 40.0}, {70.0, -40.0},
                           {100.0, 0.0})});
  curve_request.layout_template = curve_layout;
  curve_request.start_elevation_m = 0.0;
  curve_request.end_elevation_m = 10.0;
  const auto curve = curve_state.AddSegment(curve_request);
  ROAD_TEST_EXPECT(curve.ok, curve.error);
  const auto& curve_segment = curve_state.derived().segments.front();
  const double mid_distance = curve_segment.length_m * 0.5;
  const auto mid_xy = EvaluatePath(curve_segment.alignment, mid_distance);
  ROAD_TEST_EXPECT(mid_xy.ok, mid_xy.error);
  const Mesh* curve_asphalt =
      first_asphalt_mesh_for_segment(curve_state, curve.value);
  ROAD_TEST_EXPECT(curve_asphalt != nullptr, "elevated curve mesh is missing");
  const auto curve_mid_z = nearest_z(curve_asphalt->vertices, mid_xy.value, 6.0);
  ROAD_TEST_EXPECT(curve_mid_z.has_value() && *curve_mid_z > 4.8 &&
                       *curve_mid_z < 5.3,
                   "curved horizontal alignment did not use distance-based elevation");

  RoadState add_lane_state{};
  const auto add_lane_layout = road_fixture::AddLayout(
      add_lane_state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest add_lane_base{};
  add_lane_base.alignment =
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})});
  add_lane_base.layout_template = add_lane_layout;
  add_lane_base.start_elevation_m = 0.0;
  add_lane_base.end_elevation_m = 10.0;
  const auto add_lane_segment = add_lane_state.AddSegment(add_lane_base);
  ROAD_TEST_EXPECT(add_lane_segment.ok, add_lane_segment.error);
  city::road::AddLaneRequest add_lane{};
  add_lane.corridor_id = add_lane_state.graph().corridors.front().id;
  add_lane.direction = city::road::LaneTravelDirection::kAlongSegment;
  add_lane.side = city::road::RoadSide::kLeft;
  add_lane.lane_width_m = 3.0;
  ROAD_TEST_EXPECT(SetAddLanePositions(add_lane_state, add_lane, 20.0, 40.0),
                   "elevated ADD LANE positions could not be resolved");
  const auto added_lane = add_lane_state.AddLane(add_lane);
  ROAD_TEST_EXPECT(added_lane.ok, added_lane.error);
  ROAD_TEST_EXPECT(add_lane_state.graph().nodes.front().elevation_m == 0.0 &&
                       add_lane_state.graph().nodes.back().elevation_m == 10.0,
                   "ADD LANE changed endpoint elevations");
  bool added_lane_path_on_grade = !add_lane_state.derived().segment_lane_paths.empty();
  for (const auto& lane_path : add_lane_state.derived().segment_lane_paths) {
    for (const Vec3d& point : lane_path.points)
      added_lane_path_on_grade = added_lane_path_on_grade && std::abs(point.z - point.x * 0.1) <= 0.2;
  }
  ROAD_TEST_EXPECT(added_lane_path_on_grade,
                   "ADD LANE lane paths do not follow the grade");

  const auto split = state.SplitSegmentAtDistance(
      city::road::SplitSegmentAtDistanceRequest{segment.value, 50.0});
  ROAD_TEST_EXPECT(split.ok, split.error);
  const auto split_node = std::find_if(
      state.graph().nodes.begin(), state.graph().nodes.end(),
      [](const auto& node) {
        return std::abs(node.position.x - 50.0) <= 1e-9 &&
               std::abs(node.position.y) <= 1e-9;
      });
  ROAD_TEST_EXPECT(split_node != state.graph().nodes.end() &&
                       std::abs(split_node->elevation_m - 5.0) <= 1e-9,
                   "split node did not inherit evaluated elevation");

  RoadState branch_state{};
  const auto branch_layout =
      road_fixture::AddLayout(branch_state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest base_request{};
  base_request.alignment = MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})});
  base_request.layout_template = branch_layout;
  base_request.start_elevation_m = 0.0;
  base_request.end_elevation_m = 10.0;
  const auto base = branch_state.AddSegment(base_request);
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = branch_state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({50.0, 0.0}, {50.0, 30.0})}), branch_layout,
          base.value, 50.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  std::size_t elevated_branch_nodes = 0;
  for (const auto& node : branch_state.graph().nodes) {
    if (std::abs(node.elevation_m - 5.0) <= 1e-9) ++elevated_branch_nodes;
  }
  ROAD_TEST_EXPECT(elevated_branch_nodes >= 2,
                   "branch split/free nodes did not inherit source elevation");
  bool junction_surface_on_grade = false;
  for (const Mesh& mesh : branch_state.derived().junction_meshes) {
    for (const Vec3d& vertex : mesh.vertices) {
      if (vertex.z > 4.5) {
        junction_surface_on_grade = true;
        break;
      }
    }
  }
  ROAD_TEST_EXPECT(junction_surface_on_grade,
                   "junction mesh fell back to a world-Z plane");

  RoadNodeId split_node_id = 0;
  RoadSegmentId west_segment = 0;
  RoadSegmentId east_segment = 0;
  for (const auto& node : branch_state.graph().nodes) {
    if (std::abs(node.position.x - 50.0) <= 1e-9 &&
        std::abs(node.position.y) <= 1e-9) {
      split_node_id = node.id;
    }
  }
  ROAD_TEST_EXPECT(split_node_id != 0,
                   "elevated branch split node is missing");
  for (const auto& candidate : branch_state.graph().segments) {
    if (candidate.id == branch.value)
      continue;
    if (candidate.node_a != split_node_id && candidate.node_b != split_node_id)
      continue;
    const RoadNodeId other_id = candidate.node_a == split_node_id
                                    ? candidate.node_b
                                    : candidate.node_a;
    const auto other = std::find_if(
        branch_state.graph().nodes.begin(), branch_state.graph().nodes.end(),
        [other_id](const auto& node) { return node.id == other_id; });
    ROAD_TEST_EXPECT(other != branch_state.graph().nodes.end(),
                     "elevated lane connection endpoint is missing");
    if (other->position.x < 50.0)
      west_segment = candidate.id;
    if (other->position.x > 50.0)
      east_segment = candidate.id;
  }
  ROAD_TEST_EXPECT(west_segment != 0 && east_segment != 0,
                   "elevated lane connection fixture did not find base approaches");
  const auto endpoint_role_at = [&](RoadSegmentId id) {
    const auto found = std::find_if(
        branch_state.graph().segments.begin(), branch_state.graph().segments.end(),
        [id](const auto& candidate) { return candidate.id == id; });
    return found->node_a == split_node_id ? EndpointRole::kStart
                                          : EndpointRole::kEnd;
  };
  SavedRoadGraph lane_connection_seed = branch_state.graph();
  lane_connection_seed.lane_connections.insert(city::road::LaneConnection{
      9601,
      city::road::LaneEndpointKey{west_segment, 1010,
                                  endpoint_role_at(west_segment)},
      city::road::LaneEndpointKey{east_segment, 1010,
                                  endpoint_role_at(east_segment)},
      city::road::LaneConnectionKind::kJunctionMovement});
  const auto lane_archive =
      city::road::persistence::SaveRoad(lane_connection_seed, kFixtureNextId);
  ROAD_TEST_EXPECT(lane_archive.ok, lane_archive.error);
  const auto lane_loaded = RoadState::Load(lane_archive.value);
  ROAD_TEST_EXPECT(lane_loaded.ok, lane_loaded.error);
  ROAD_TEST_EXPECT(!lane_loaded.value.derived().lane_paths.empty(),
                   "elevated connection lane path was not derived");
  bool connection_lane_path_on_grade = false;
  for (const auto& lane_path : lane_loaded.value.derived().lane_paths) {
    for (const Vec3d& point : lane_path.points) {
      if (point.z > 4.5) {
        connection_lane_path_on_grade = true;
        break;
      }
    }
  }
  ROAD_TEST_EXPECT(connection_lane_path_on_grade,
                   "connection lane path remained at world Z zero");

  const auto corridor_id = branch_state.graph().corridors.front().id;
  const auto terminal_ref = branch_state.graph().corridors.front().segments.back();
  const auto terminal_segment = std::find_if(
      branch_state.graph().segments.begin(), branch_state.graph().segments.end(),
      [&terminal_ref](const auto& candidate) {
        return candidate.id == terminal_ref.segment_id;
      });
  ROAD_TEST_EXPECT(terminal_segment != branch_state.graph().segments.end(),
                   "extension fixture terminal segment is missing");
  const RoadNodeId endpoint = terminal_ref.reversed ? terminal_segment->node_a
                                                    : terminal_segment->node_b;
  const auto extension = branch_state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, endpoint,
          MakePath({MakeLine({100.0, 0.0}, {130.0, 0.0})}), branch_layout});
  ROAD_TEST_EXPECT(extension.ok, extension.error);
  const auto extension_node = std::find_if(
      branch_state.graph().nodes.begin(), branch_state.graph().nodes.end(),
      [](const auto& node) {
        return std::abs(node.position.x - 130.0) <= 1e-9 &&
               std::abs(node.position.y) <= 1e-9;
      });
  ROAD_TEST_EXPECT(extension_node != branch_state.graph().nodes.end() &&
                       std::abs(extension_node->elevation_m - 10.0) <= 1e-9,
                   "corridor extension did not keep endpoint elevation");

  const auto saved = branch_state.Save();
  ROAD_TEST_EXPECT(saved.ok && saved.value.find("node.0.elevation_m=") !=
                                  std::string::npos,
                   "node elevation is not saved");
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto saved_again = loaded.value.Save();
  ROAD_TEST_EXPECT(saved_again.ok && saved_again.value == saved.value,
                   "elevated road save/load is not bit stable");

  RoadState crossing{};
  const auto crossing_layout =
      road_fixture::AddLayout(crossing, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest low{};
  low.alignment = MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})});
  low.layout_template = crossing_layout;
  low.start_elevation_m = 0.0;
  low.end_elevation_m = 0.0;
  city::road::AddSegmentRequest high{};
  high.alignment = MakePath({MakeLine({0.0, -20.0}, {0.0, 20.0})});
  high.layout_template = crossing_layout;
  high.start_elevation_m = 5.0;
  high.end_elevation_m = 5.0;
  ROAD_TEST_EXPECT(crossing.AddSegment(low).ok, "low road could not be drawn");
  ROAD_TEST_EXPECT(crossing.AddSegment(high).ok, "high road could not be drawn");
  ROAD_TEST_EXPECT(crossing.graph().nodes.size() == 4 &&
                       road_test_view::junctions(crossing.derived()).empty(),
                   "XY crossing with different elevations became a junction");
  return true;
}

bool P0_odd_lane_carriageway_mesh_has_drainage_crown(std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto sections = road_test_view::sections(state.derived());
  ROAD_TEST_EXPECT(!sections.empty(), "three-lane section was not evaluated");
  const auto center_line = std::find_if(
      sections.front()->boundaries.begin(), sections.front()->boundaries.end(),
      [](const auto& boundary) { return boundary.boundary_id == 200; });
  ROAD_TEST_EXPECT(center_line != sections.front()->boundaries.end(),
                   "three-lane center line boundary is missing");

  const Mesh* asphalt = nullptr;
  for (const Mesh& mesh : state.derived().segment_meshes) {
    if (mesh.style == RenderStyleFromSurface(builtin_surface_styles::kAsphalt)) {
      asphalt = &mesh;
      break;
    }
  }
  ROAD_TEST_EXPECT(asphalt != nullptr, "three-lane asphalt mesh is missing");
  double crown_z = -1.0;
  for (const Vec3d& vertex : asphalt->vertices) {
    if (std::abs(vertex.y) <= 1e-9) {
      crown_z = std::max(crown_z, vertex.z);
    }
  }
  ROAD_TEST_EXPECT(crown_z > center_line->height_m + 0.02,
                   "odd-lane carriageway mesh kept the painted center line as "
                   "the highest road point");
  return true;
}

bool P0_angled_segment_keeps_final_section_perpendicular(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const Vec2d start{0.0, 0.0};
  const Vec2d end{24.0, 12.0};
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine(start, end)}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto& vertices = state.derived().segment_meshes.front().vertices;
  const std::size_t row_count = 2;
  ROAD_TEST_EXPECT(vertices.size() % row_count == 0, "surface mesh rows are not stable");
  const std::size_t row_width = vertices.size() / row_count;
  const auto& left = vertices[(row_count - 1) * row_width];
  const auto& right = vertices[row_count * row_width - 1];
  const double tangent_length = std::hypot(end.x - start.x, end.y - start.y);
  const double dot = (right.x - left.x) * (end.x - start.x) / tangent_length +
                     (right.y - left.y) * (end.y - start.y) / tangent_length;
  ROAD_TEST_EXPECT(std::abs(dot) < 1e-9, "final cross section is not perpendicular to the road tangent");
  return true;
}

bool P0_rejects_self_intersection_without_mutation(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const std::size_t before_segments = state.graph().segments.size();
  const auto bad = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {10.0, 10.0}), MakeLine({10.0, 10.0}, {0.0, 10.0}),
                MakeLine({0.0, 10.0}, {10.0, 0.0})}),
      1});
  ROAD_TEST_EXPECT(!bad.ok &&
                       bad.failure_category == CommitFailureCategory::kRequirementConstraint &&
                       bad.reason_code == "road_path_self_intersection",
                   "self-intersection was not classified as a documented requirement constraint");
  ROAD_TEST_EXPECT(state.graph().segments.size() == before_segments, "failed preflight mutated authoritative graph");
  return true;
}

bool P0_save_load_is_authoritative_and_bit_stable(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeBezier({0.0, 0.0}, {10.0, 12.0}, {30.0, -12.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  ROAD_TEST_EXPECT(saved.value.starts_with("next_id=") &&
                       saved.value.find("road_graph_version=") == std::string::npos &&
                       saved.value.find("primitive=") == std::string::npos &&
                       saved.value.find("section_template.0.alignment_offset_from_left_m=") !=
                           std::string::npos &&
                       saved.value.find("section_template.0.lane_band.0.direction=") != std::string::npos &&
                       saved.value.find("lane_connection.count=0") != std::string::npos &&
                       saved.value.find("boundary_continuation.count=0") != std::string::npos &&
                       saved.value.find("segment.0.shape.intent=0") != std::string::npos &&
                       saved.value.find("segment.0.shape.start_handle.x=") != std::string::npos &&
                       saved.value.find("corridor.0.segment.0.segment_id=") != std::string::npos,
                   "road save did not use named canonical Bezier shape authority");
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto saved_again = loaded.value.Save();
  ROAD_TEST_EXPECT(saved_again.ok, saved_again.error);
  ROAD_TEST_EXPECT(saved.value == saved_again.value, "road save/load was not bit stable");
  auto archive_with = [&failure](std::string archive, const std::string& key, const std::string& value) {
    const std::string prefix = key + "=";
    const auto pos = archive.find(prefix);
    if (pos == std::string::npos) {
      failure = "test archive key is missing: " + key;
      return archive;
    }
    const auto end = archive.find('\n', pos);
    archive.replace(pos, end == std::string::npos ? std::string::npos : end - pos, prefix + value);
    return archive;
  };
  const auto versioned = RoadState::Load("road_graph_version=16\n" + saved.value);
  ROAD_TEST_EXPECT(!versioned.ok &&
                       versioned.failure_category == CommitFailureCategory::kInvalidInput,
                   "versioned road archive was accepted by the current-schema-only reader");
  std::string truncated = saved.value;
  const std::size_t shape_row = truncated.find("segment.0.shape.start_handle.x=");
  ROAD_TEST_EXPECT(shape_row != std::string::npos, "road archive has no segment shape field");
  truncated.erase(shape_row, truncated.find('\n', shape_row) - shape_row + 1);
  ROAD_TEST_EXPECT(!RoadState::Load(truncated).ok, "truncated road archive was accepted");
  std::string duplicate = saved.value;
  const std::size_t node_row = duplicate.find("node.0.id=");
  const std::size_t node_end = duplicate.find('\n', node_row);
  duplicate.append(duplicate.substr(node_row, node_end - node_row + 1));
  ROAD_TEST_EXPECT(!RoadState::Load(duplicate).ok, "duplicate road archive key was accepted");
  std::string unknown = saved.value;
  unknown += "unknown.field=1\n";
  ROAD_TEST_EXPECT(!RoadState::Load(unknown).ok, "unknown road archive key was accepted");
  const auto archive_without = [](std::string archive, const std::string& key) {
    const std::string prefix = key + "=";
    const std::size_t begin = archive.find(prefix);
    if (begin == std::string::npos) return archive;
    const std::size_t end = archive.find('\n', begin);
    archive.erase(begin, end == std::string::npos ? std::string::npos : end - begin + 1);
    return archive;
  };
  for (const std::string& required_key : {
           std::string{"section_template.0.strip.0.side_marking.left.placement"},
           std::string{"node.0.elevation_m"},
           std::string{"node.0.follows_ground"},
           std::string{"segment.0.grade_break.count"},
           std::string{"segment.0.corner_radius_m"},
       }) {
    ROAD_TEST_EXPECT(!RoadState::Load(archive_without(saved.value, required_key)).ok,
                     "current road archive accepted missing field: " + required_key);
  }
  ROAD_TEST_EXPECT(!RoadState::Load(archive_with(saved.value, "node.0.position.x", "nan")).ok,
                   "non-finite road archive double was accepted");
  ROAD_TEST_EXPECT(!RoadState::Load(archive_with(saved.value, "section_template.0.strip.0.style_id", "0")).ok,
                   "unknown road archive surface style was accepted");
  ROAD_TEST_EXPECT(failure.empty(), failure);
  return true;
}

bool lane_topology_validation_and_round_trip(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const RoadCorridorId corridor = state.graph().corridors.front().id;
  const RoadNodeId endpoint = state.graph().segments.front().node_b;
  const auto second = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor, endpoint,
          MakePath({MakeLine({20.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(second.ok, second.error);

  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  std::uint64_t maximum_id = 0;
  for (const auto& node : state.graph().nodes) maximum_id = std::max(maximum_id, node.id);
  for (const auto& segment : state.graph().segments) maximum_id = std::max(maximum_id, segment.id);
  for (const auto& road_corridor : state.graph().corridors) {
    maximum_id = std::max(maximum_id, road_corridor.id);
  }
  for (const auto& section : state.graph().layout_templates) {
    maximum_id = std::max(maximum_id, section.id);
  }

  auto replace_value = [&failure](std::string* archive, const std::string& key,
                                  const std::string& value) {
    const std::string prefix = key + "=";
    const std::size_t begin = archive->find(prefix);
    if (begin == std::string::npos) {
      failure = "test archive key is missing: " + key;
      return;
    }
    const std::size_t end = archive->find('\n', begin);
    archive->replace(begin, end - begin, prefix + value);
  };

  std::string with_topology = saved.value;
  replace_value(&with_topology, "next_id", std::to_string(maximum_id + 3));
  replace_value(&with_topology, "lane_connection.count", "1");
  replace_value(&with_topology, "boundary_continuation.count", "1");
  ROAD_TEST_EXPECT(failure.empty(), failure);
  with_topology +=
      "lane_connection.0.id=" + std::to_string(maximum_id + 1) + "\n" +
      "lane_connection.0.source.segment_id=" + std::to_string(first.value) + "\n" +
      "lane_connection.0.source.lane_id=1010\n"
      "lane_connection.0.source.endpoint_role=1\n" +
      "lane_connection.0.target.segment_id=" + std::to_string(second.value) + "\n" +
      "lane_connection.0.target.lane_id=1010\n"
      "lane_connection.0.target.endpoint_role=0\n"
      "lane_connection.0.kind=0\n" +
      "boundary_continuation.0.id=" + std::to_string(maximum_id + 2) + "\n" +
      "boundary_continuation.0.source.segment_id=" + std::to_string(first.value) + "\n" +
      "boundary_continuation.0.source.boundary_id=200\n"
      "boundary_continuation.0.source.endpoint_role=1\n" +
      "boundary_continuation.0.target.segment_id=" + std::to_string(second.value) + "\n" +
      "boundary_continuation.0.target.boundary_id=200\n"
      "boundary_continuation.0.target.endpoint_role=0\n"
      "boundary_continuation.0.kind=0\n";

  const auto loaded = RoadState::Load(with_topology);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  ROAD_TEST_EXPECT(loaded.value.graph().lane_connections.size() == 1,
                   "lane connection was not restored");
  ROAD_TEST_EXPECT(loaded.value.graph().boundary_continuations.size() == 1,
                   "boundary continuation was not restored");
  const auto& lane = loaded.value.graph().lane_connections.front();
  ROAD_TEST_EXPECT(lane.source.segment_id == first.value &&
                       lane.source.lane_id == 1010 &&
                       lane.target.segment_id == second.value &&
                       lane.target.lane_id == 1010 &&
                       lane.kind == city::road::LaneConnectionKind::kContinuation,
                   "lane connection identity changed during load");
  const auto& boundary = loaded.value.graph().boundary_continuations.front();
  ROAD_TEST_EXPECT(boundary.source.boundary_id == 200 &&
                       boundary.target.boundary_id == 200,
                   "boundary continuation identity changed during load");
  const auto canonical = loaded.value.Save();
  ROAD_TEST_EXPECT(canonical.ok, canonical.error);
  const auto loaded_again = RoadState::Load(canonical.value);
  ROAD_TEST_EXPECT(loaded_again.ok, loaded_again.error);
  const auto canonical_again = loaded_again.value.Save();
  ROAD_TEST_EXPECT(canonical_again.ok, canonical_again.error);
  ROAD_TEST_EXPECT(canonical.value == canonical_again.value,
                   "lane topology archive was not canonical");

  std::string missing_lane = canonical.value;
  replace_value(&missing_lane, "lane_connection.0.target.lane_id", "999999");
  ROAD_TEST_EXPECT(!RoadState::Load(missing_lane).ok,
                   "lane connection accepted a missing target lane");

  std::string wrong_direction = canonical.value;
  replace_value(&wrong_direction,
                "lane_connection.0.source.endpoint_role", "0");
  ROAD_TEST_EXPECT(!RoadState::Load(wrong_direction).ok,
                   "lane connection accepted a non-exit source endpoint");

  std::string missing_boundary = canonical.value;
  replace_value(&missing_boundary,
                "boundary_continuation.0.target.boundary_id", "999999");
  ROAD_TEST_EXPECT(!RoadState::Load(missing_boundary).ok,
                   "boundary continuation accepted a missing target boundary");

  std::string duplicate_connection = canonical.value;
  replace_value(&duplicate_connection, "next_id",
                std::to_string(maximum_id + 4));
  replace_value(&duplicate_connection, "lane_connection.count", "2");
  duplicate_connection +=
      "lane_connection.1.id=" + std::to_string(maximum_id + 3) + "\n" +
      "lane_connection.1.source.segment_id=" + std::to_string(first.value) + "\n" +
      "lane_connection.1.source.lane_id=1010\n"
      "lane_connection.1.source.endpoint_role=1\n" +
      "lane_connection.1.target.segment_id=" + std::to_string(second.value) + "\n" +
      "lane_connection.1.target.lane_id=1010\n"
      "lane_connection.1.target.endpoint_role=0\n"
      "lane_connection.1.kind=0\n";
  ROAD_TEST_EXPECT(!RoadState::Load(duplicate_connection).ok,
                   "duplicate lane connection was accepted");

  std::string overlapping_lanes = saved.value;
  replace_value(&overlapping_lanes,
                "section_template.0.lane_band.1.surface_strip_id", "20");
  ROAD_TEST_EXPECT(!RoadState::Load(overlapping_lanes).ok,
                   "overlapping lane allocations were accepted");
  return true;
}

bool P0_tool_preview_matches_the_committed_interval(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest first{};
  first.alignment = MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})});
  first.layout_template = section;
  first.intent = city::road::SegmentShapeIntent::kCurve;
  const auto added = state.AddSegment(first);
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), added.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "preview corridor is missing");
  const auto segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&added](const auto& item) { return item.id == added.value; });
  ROAD_TEST_EXPECT(segment != state.graph().segments.end(), "preview segment is missing");

  const Vec2d start{40.0, 0.0};
  const Vec2d end{70.0, 22.0};
  const Path preview = city::road::PreviewDrawnInterval(
      state.graph(), corridor->id, segment->node_b, start, end,
      city::road::SegmentShapeIntent::kCurve);
  ROAD_TEST_EXPECT(preview.spans.size() == 1, "preview did not produce one interval");
  ROAD_TEST_EXPECT(!IsLinearSpan(preview.spans.front()),
                   "curve preview stayed straight");

  city::road::ExtendCorridorFromEndRequest extension{};
  extension.corridor_id = corridor->id;
  extension.endpoint_node_id = segment->node_b;
  extension.extension = preview;
  extension.layout_template = section;
  extension.intent = city::road::SegmentShapeIntent::kCurve;
  const auto extended = state.ExtendCorridorFromEnd(extension);
  ROAD_TEST_EXPECT(extended.ok, extended.error);
  const Path* committed = FindCanonicalAlignment(state.derived(), extended.value);
  ROAD_TEST_EXPECT(committed != nullptr && committed->spans.size() == 1,
                   "committed interval is missing");
  const auto& a = preview.spans.front();
  const auto& b = committed->spans.front();
  ROAD_TEST_EXPECT(std::abs(a.p1.x - b.p1.x) < 1e-9 && std::abs(a.p1.y - b.p1.y) < 1e-9 &&
                       std::abs(a.p2.x - b.p2.x) < 1e-9 && std::abs(a.p2.y - b.p2.y) < 1e-9,
                   "preview and committed interval disagree");
  return true;
}

bool P0_straight_segments_stay_linear_after_snap_and_move(std::string& failure) {
  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(
        city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadSegmentId source = base.value;
    const RoadNodeId endpoint = state.graph().segments.front().node_b;
    const auto connected = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({20.2, 0.0}, {20.0, 20.0})}), section, endpoint});
    ROAD_TEST_EXPECT(connected.ok, connected.error);
    const Path* source_alignment = FindCanonicalAlignment(state.derived(), source);
    const Path* connected_alignment = FindCanonicalAlignment(state.derived(), connected.value);
    ROAD_TEST_EXPECT(source_alignment != nullptr && connected_alignment != nullptr,
                     "connected straight alignment is missing");
    ROAD_TEST_EXPECT(IsLinearSpan(source_alignment->spans.front()),
                     "connecting a straight segment changed the previous segment");
    ROAD_TEST_EXPECT(IsLinearSpan(connected_alignment->spans.front()),
                     "snapped straight segment is no longer a linear Bezier");
  }

  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto first = state.AddSegment(
        city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(first.ok, first.error);
    const RoadSegment& segment = state.graph().segments.front();
    const RoadNodeId endpoint = segment.node_b;
    const RoadCorridorId corridor = state.graph().corridors.front().id;
    const auto extended = state.ExtendCorridorFromEnd(
        city::road::ExtendCorridorFromEndRequest{
            corridor, endpoint,
            MakePath({MakeLine({20.2, 0.0}, {20.0, 20.0})}), section});
    ROAD_TEST_EXPECT(extended.ok, extended.error);
    const Path* extension_alignment = FindCanonicalAlignment(state.derived(), extended.value);
    ROAD_TEST_EXPECT(extension_alignment != nullptr,
                     "extended straight alignment is missing");
    ROAD_TEST_EXPECT(IsLinearSpan(extension_alignment->spans.front()),
                     "extended straight segment is no longer a linear Bezier");
  }

  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto added = state.AddSegment(
        city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {30.0, 0.0})}), section});
    ROAD_TEST_EXPECT(added.ok, added.error);
    const auto saved = state.Save();
    ROAD_TEST_EXPECT(saved.ok, saved.error);
    ROAD_TEST_EXPECT(saved.value.find("segment.0.shape.intent=1") != std::string::npos,
                     "straight segment intent was not saved");
    const RoadNodeId end_node = state.graph().segments.front().node_b;
    const auto moved = state.MoveNode(city::road::MoveNodeRequest{end_node, {30.0, 10.0}});
    ROAD_TEST_EXPECT(moved.ok, moved.error);
    const Path* alignment = FindCanonicalAlignment(state.derived(), added.value);
    ROAD_TEST_EXPECT(alignment != nullptr, "moved straight alignment is missing");
    ROAD_TEST_EXPECT(IsLinearSpan(alignment->spans.front()),
                     "moving a straight segment endpoint did not rederive linear Bezier controls");
  }
  return true;
}

bool P0_edit_and_delete_preserve_graph_ownership(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto isolated = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_TEST_EXPECT(isolated.ok, isolated.error);
  const auto moved = state.MoveNode(city::road::MoveNodeRequest{state.graph().segments.front().node_a, {2.0, 3.0}});
  ROAD_TEST_EXPECT(moved.ok, moved.error);
  ROAD_TEST_EXPECT(std::abs(state.graph().nodes[0].position.x - 2.0) < 1e-9,
                   "MoveNode did not move endpoint authority");

  const auto shared_node = state.graph().segments.front().node_a;
  const auto branch = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{MakePath({MakeLine({2.0, 3.0}, {2.0, 23.0})}), section, shared_node});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto shape = SegmentShapeFromPath(MakePath({MakeBezier({2.0, 3.0}, {8.0, 8.0}, {16.0, -2.0}, {20.0, 0.0})}));
  ROAD_TEST_EXPECT(shape.ok, shape.error);
  const auto edited = state.EditSegmentShape(city::road::EditSegmentShapeRequest{isolated.value, shape.value});
  ROAD_TEST_EXPECT(edited.ok, edited.error);
  ROAD_TEST_EXPECT(state.graph().nodes[0].position.x == 2.0 && state.graph().nodes[0].position.y == 3.0,
                   "shape edit changed shared endpoint authority");

  const auto deleted = state.DeleteSegment(city::road::DeleteSegmentRequest{branch.value});
  ROAD_TEST_EXPECT(deleted.ok, deleted.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 1, "road delete removed the wrong segment");
  ROAD_TEST_EXPECT(state.graph().nodes.size() == 2, "road delete left an orphan endpoint node");
  ROAD_TEST_EXPECT(state.graph().connection_policy_overrides.empty(), "road delete left a connection policy override");
  return true;
}

bool P0_multispan_segment_is_one_user_deletion_unit(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const Path input = MakePath({
      MakeBezier({0.0, 0.0}, {5.0, 0.0}, {10.0, 5.0}, {15.0, 5.0}),
      MakeBezier({15.0, 5.0}, {20.0, 5.0}, {25.0, 0.0}, {30.0, 0.0}),
  });
  const auto added =
      state.AddSegment(city::road::AddSegmentRequest{input, section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  ROAD_TEST_EXPECT(
      state.graph().segments.size() == 1 &&
          state.graph().corridors.size() == 1 &&
          state.graph().corridors.front().segments.size() == 1,
      "one confirmed multi-span path was split into multiple RoadSegments");
  const Path* alignment = FindCanonicalAlignment(state.derived(), added.value);
  ROAD_TEST_EXPECT(alignment != nullptr && alignment->spans.size() == 2,
                   "multi-span RoadSegment did not preserve both Bezier spans");

  const auto deleted =
      state.DeleteSegment(city::road::DeleteSegmentRequest{added.value});
  ROAD_TEST_EXPECT(deleted.ok, deleted.error);
  ROAD_TEST_EXPECT(state.graph().segments.empty() &&
                       state.graph().corridors.empty() &&
                       state.graph().nodes.empty(),
                   "deleting a multi-span RoadSegment left part of the user unit");
  return true;
}

bool P1_degree_two_corner_uses_a_curve_without_a_junction(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto node = state.graph().segments.front().node_a;
  const auto branch = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{MakePath({MakeLine({0.0, 0.0}, {0.0, 30.0})}), section, node});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().connection_policy_overrides.empty(), "degree-two connection saved an automatic decision");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).empty(), "degree-two connection derived a JunctionArea");
  ROAD_TEST_EXPECT(0 == road_test_view::count_marking_areas(state.derived(), [](const auto& area) {
                                  return area.owner.kind == city::road::MarkingOwner::Kind::kJunction;
                                }),
                   "degree-two connection derived stop or crosswalk markings");
  ROAD_TEST_EXPECT(road_test_view::corners(state.derived()).size() == 1,
                   "degree-two corner did not derive a separate connection area");
  const auto& corner = *road_test_view::corners(state.derived()).front();
  ROAD_TEST_EXPECT(corner.corner_control_m > 0.0,
                   "degree-two corner did not derive a curve control");
  std::set<RenderStyleRef> connection_styles{};
  bool has_curved_vertex = false;
  for (const auto& mesh : state.derived().connection_meshes) {
    connection_styles.insert(mesh.style);
    has_curved_vertex = has_curved_vertex || std::any_of(mesh.vertices.begin(), mesh.vertices.end(), [](const auto& p) {
      return p.x > 0.1 && p.y > 0.1;
    });
  }
  ROAD_TEST_EXPECT(connection_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kAsphalt)) &&
                       connection_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kSidewalk)) &&
                       connection_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kCurb)),
                   "degree-two corner does not preserve the road section styles");
  ROAD_TEST_EXPECT(has_curved_vertex, "degree-two corner connector is not curved between its gates");
  return true;
}

bool P1_common_skew_angles_are_resolved_from_geometry(std::string& failure) {
  for (const double degrees : {30.0, 45.0, 60.0}) {
    RoadState corner_state{};
    const auto corner_state_section = road_fixture::AddLayout(corner_state, road_fixture::BidirectionalLayout(0));
    const auto base = corner_state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), corner_state_section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto node = corner_state.graph().segments.front().node_a;
    const double radians = degrees * std::numbers::pi / 180.0;
    const auto branch = corner_state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({0.0, 0.0},
                               {40.0 * std::cos(radians),
                                40.0 * std::sin(radians)})}),
            1, node});
    ROAD_TEST_EXPECT(branch.ok,
                     "degree-two skew angle was rejected: " + branch.error);
    ROAD_TEST_EXPECT(road_test_view::corners(corner_state.derived()).size() == 1,
                     "degree-two skew angle did not produce one corner");
    ROAD_TEST_EXPECT(ValidateGraphInvariants(corner_state.graph(),
                                             corner_state.derived()).ok,
                     "degree-two skew angle violated derived invariants");
  }

  RoadState junction_state{};
  const auto junction_state_section = road_fixture::AddLayout(junction_state, road_fixture::BidirectionalLayout(0));
  const auto base = junction_state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), junction_state_section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const double radians = 30.0 * std::numbers::pi / 180.0;
  const auto branch = junction_state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0},
                             {40.0 * std::cos(radians),
                              40.0 * std::sin(radians)})}),
          junction_state_section, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, "skew T junction was rejected: " + branch.error);
  ROAD_TEST_EXPECT(road_test_view::junctions(junction_state.derived()).size() == 1,
                   "skew T junction did not produce one junction");
  const auto junction_node =
      road_test_view::junctions(junction_state.derived()).front()->node_id;
  const auto opposite = junction_state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0},
                             {-40.0 * std::cos(radians),
                              -40.0 * std::sin(radians)})}),
          1, junction_node});
  ROAD_TEST_EXPECT(opposite.ok,
                   "skew cross junction was rejected: " + opposite.error);
  ROAD_TEST_EXPECT(
      road_test_view::gates_of(
          *road_test_view::junctions(junction_state.derived()).front())
              .size() == 4,
      "skew cross junction does not have four approaches");
  ROAD_TEST_EXPECT(ValidateGraphInvariants(junction_state.graph(),
                                           junction_state.derived()).ok,
                   "skew cross junction violated derived invariants");
  return true;
}

bool P1_corner_preserves_endpoint_section_sides(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto node = state.graph().segments.front().node_b;
  const auto branch = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({40.0, 0.0}, {40.0, 30.0})}), section, node});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto corners = road_test_view::corners(state.derived());
  ROAD_TEST_EXPECT(corners.size() == 1, "end-start corner did not derive one connection");
  const auto& corner = *corners.front();
  const auto base_gate = std::find_if(
      corner.approaches.begin(), corner.approaches.end(), [base](const auto& approach) {
        return approach.key.segment_id == base.value &&
               approach.key.endpoint_role == EndpointRole::kEnd;
      });
  ROAD_TEST_EXPECT(base_gate != corner.approaches.end(),
                   "corner source end approach is missing");
  const auto curb = std::find_if(
      corner.connection_geometry.boundary_curves.begin(),
      corner.connection_geometry.boundary_curves.end(), [](const auto& curve) {
        return curve.source_boundary_id == 100 && curve.target_boundary_id == 100 &&
               !curve.points.empty();
      });
  ROAD_TEST_EXPECT(curb != corner.connection_geometry.boundary_curves.end(),
                   "corner left curb boundary curve is missing");
  const bool base_is_source =
      corner.connection_geometry.approaches[0] == base_gate->key;
  const auto base_point = base_is_source ? curb->points.front() : curb->points.back();
  ROAD_TEST_EXPECT(base_point.y < base_gate->gate.position.y,
                   "segment end approach mirrored the left curb to the opposite side");
  for (const auto& strip : corner.connection_geometry.surface_strips) {
    ROAD_TEST_EXPECT(strip.left.size() == strip.right.size() &&
                         strip.left.size() >= 2,
                     "corner strip boundaries are incomplete");
    const double expected_width =
        std::hypot(strip.left.front().x - strip.right.front().x,
                   strip.left.front().y - strip.right.front().y);
    for (std::size_t index = 1; index < strip.left.size(); ++index) {
      const double width =
          std::hypot(strip.left[index].x - strip.right[index].x,
                     strip.left[index].y - strip.right[index].y);
      ROAD_TEST_EXPECT(std::abs(width - expected_width) <= 1e-6,
                       "corner section width changed along its curve");
    }
  }
  ROAD_TEST_EXPECT(
      std::any_of(
          state.derived().markings.begin(), state.derived().markings.end(),
          [node](const auto& marking) {
            return marking.owner.kind ==
                       city::road::MarkingOwner::Kind::kJunction &&
                   marking.owner.node_id == node &&
                   marking.role == city::road::MarkingRole::kCenterLine &&
                   marking.points.size() >= 2;
          }),
      "corner center line does not continue through the connection");
  for (const auto& mesh : state.derived().connection_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                     "corner connection mesh has downward-facing triangles");
  }
  return true;
}

bool P1_straight_connection_has_no_junction_area(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto node = state.graph().segments.front().node_b;
  const auto continued = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{MakePath({MakeLine({20.0, 0.0}, {40.0, 0.0})}), section, node});
  ROAD_TEST_EXPECT(continued.ok, continued.error);
  ROAD_TEST_EXPECT(state.graph().connection_policy_overrides.empty(), "straight connection saved an automatic decision");
  ROAD_TEST_EXPECT(road_test_view::corners(state.derived()).empty() && road_test_view::junctions(state.derived()).empty(),
                   "straight connection derived an area with artificial width");
  ROAD_TEST_EXPECT(0 == road_test_view::count_marking_areas(state.derived(), [](const auto& area) {
                                  return area.owner.kind == city::road::MarkingOwner::Kind::kJunction;
                                }),
                   "straight connection derived stop or crosswalk markings");
  return true;
}

bool P1_short_connections_use_required_setback(std::string& failure) {
  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadNodeId endpoint = state.graph().segments.front().node_b;
    const auto connected = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({20.0, 0.0}, {24.0, 0.0})}), section,
            endpoint});
    ROAD_TEST_EXPECT(
        connected.ok,
        "a 4m aligned connection with zero required setback was rejected: " +
            connected.error);
    const auto* derived = FindDerivedSegment(state.derived(), connected.value);
    ROAD_TEST_EXPECT(derived != nullptr &&
                         std::abs(derived->surface_end_m -
                                  derived->surface_start_m - 4.0) < 1e-6,
                     "the short aligned connection lost usable road surface");
  }

  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadNodeId endpoint = state.graph().segments.front().node_b;
    const auto before = state.Save();
    ROAD_TEST_EXPECT(before.ok, before.error);
    const auto connected = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({20.0, 0.0}, {20.0, 2.0})}), section,
            endpoint});
    ROAD_TEST_EXPECT(!connected.ok &&
                         connected.failure_category ==
                             CommitFailureCategory::kNotImplemented &&
                         connected.error.find("setback exceeds") !=
                             std::string::npos,
                     "an unfit short corner was not rejected by its required setback");
    const auto after = state.Save();
    ROAD_TEST_EXPECT(after.ok && before.value == after.value,
                     "a rejected short corner changed authoritative state");
  }
  return true;
}

bool P1_short_junctions_shrink_auto_gate_setbacks(std::string& failure) {
  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 6.0})}), section,
            base.value, 20.0});
    ROAD_TEST_EXPECT(
        branch.ok,
        "a 6m T branch rejected a corner that fits by shrinking radius: " +
            branch.error);
    const auto junctions = road_test_view::junctions(state.derived());
    ROAD_TEST_EXPECT(junctions.size() == 1,
                     "short T branch did not form one junction");
    const auto branch_approach = std::find_if(
        junctions.front()->approaches.begin(), junctions.front()->approaches.end(),
        [id = branch.value](const auto& approach) {
          return approach.key.segment_id == id;
        });
    ROAD_TEST_EXPECT(branch_approach != junctions.front()->approaches.end(),
                     "short T branch approach is missing");
    ROAD_TEST_EXPECT(
        branch_approach->resolved_setback_m <= 6.0 + 1e-6,
        "short T branch gate remained beyond the segment length");
  }

  {
    RoadState state{};
    const auto section =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto lower = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})}), section});
    const auto upper = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-20.0, 10.0}, {20.0, 10.0})}), section});
    ROAD_TEST_EXPECT(lower.ok && upper.ok,
                     "short two-junction fixture could not be created");
    const auto connected = state.AddSegmentBetween(
        city::road::AddSegmentBetweenRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 10.0})}), section,
            city::road::RoadConnectionTarget{0, lower.value, 20.0},
            city::road::RoadConnectionTarget{0, upper.value, 20.0}});
    ROAD_TEST_EXPECT(
        connected.ok,
        "a short two-ended connection rejected overlapping auto gates: " +
            connected.error);
    const auto* derived = FindDerivedSegment(state.derived(), connected.value);
    ROAD_TEST_EXPECT(derived != nullptr, "short connector was not derived");
    ROAD_TEST_EXPECT(derived->surface_end_m + 1e-6 >= derived->surface_start_m,
                     "short connector gates still overlap after fitting");
  }
  return true;
}

bool P1_segment_snap_splits_straight_road_for_t_junction(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{MakePath({MakeLine({20.0, 0.0}, {32.0, 24.0})}), section,
                                                         base.value, 20.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 3, "T junction did not split base road and add branch");
  ROAD_TEST_EXPECT(state.graph().nodes.size() == 4, "T junction did not create one shared middle node");
  ROAD_TEST_EXPECT(state.graph().connection_policy_overrides.empty(), "T junction saved an automatic decision");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).size() == 1, "T junction did not derive one JunctionArea");
  const auto& junction = *road_test_view::junctions(state.derived()).front();
  ROAD_TEST_EXPECT(junction.junction_corners.size() == 3,
                   "T junction did not resolve one radius per adjacent side pair");
  ROAD_TEST_EXPECT(road_test_view::gates_of(junction).size() == 3, "T junction does not have three gates");
  ROAD_TEST_EXPECT(state.derived().junction_meshes.size() >= 3,
                   "T junction did not derive material-separated junction surface meshes");
  ROAD_TEST_EXPECT(!state.derived().junction_meshes.front().indices.empty(),
                   "T junction surface mesh has no triangles");
  const auto junction_area_count = road_test_view::count_marking_areas(state.derived(), [](const auto& area) {
        return area.owner.kind == city::road::MarkingOwner::Kind::kJunction;
      });
  ROAD_TEST_EXPECT(junction_area_count >= 6,
                   "T junction did not resolve stop line and crosswalk markings for every approach");
  std::set<RenderStyleRef> junction_styles{};
  for (const auto& mesh : state.derived().junction_meshes) junction_styles.insert(mesh.style);
  ROAD_TEST_EXPECT(junction_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kAsphalt)) &&
                       junction_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kSidewalk)) &&
                       junction_styles.contains(RenderStyleFromSurface(builtin_surface_styles::kCurb)),
                   "T junction does not connect carriageway, sidewalks, and curbs by style authority");
  for (const auto& strip : junction.junction_geometry.surface_strips) {
    ROAD_TEST_EXPECT(strip.left.size() == strip.right.size(),
                     "T junction strip boundaries have different sample counts");
    for (std::size_t index = 0; index < strip.left.size(); ++index) {
      const double width = std::hypot(strip.left[index].x - strip.right[index].x,
                                      strip.left[index].y - strip.right[index].y);
      ROAD_TEST_EXPECT(width <= 2.2,
                       "T junction connected a strip to a non-adjacent boundary");
    }
  }
  for (const auto& mesh : state.derived().junction_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                     "T junction mesh has downward-facing triangles");
  }
  // Kerbs 3.2 m from their alignments turn over a radius of 4 m, and the
  // widest corner needs the least room for it.
  const double widest = std::numbers::pi - std::atan2(24.0, 12.0);
  const double least_m = 3.2 / std::tan(widest * 0.5) + 4.0 / std::tan(widest * 0.5);
  for (const auto& gate : road_test_view::gates_of(junction)) {
    ROAD_TEST_EXPECT(std::hypot(gate.position.x - 20.0, gate.position.y) >= least_m - 1e-6,
                     "T junction gate setback did not adapt to the approach width");
  }
  const auto& gate = road_test_view::gates_of(junction).front();
  const auto stop_line = std::find_if(
      state.derived().markings.begin(), state.derived().markings.end(),
      [](const auto& marking) {
        return marking.owner.kind == MarkingOwner::Kind::kJunction &&
               marking.role == MarkingRole::kStopLine;
      });
  ROAD_TEST_EXPECT(stop_line != state.derived().markings.end(),
                   "T junction has no stop line");
  const Vec3d& stop_from = stop_line->points.front();
  const Vec3d& stop_to = stop_line->points.back();
  ROAD_TEST_EXPECT(
      std::abs(std::abs(stop_to.z - stop_from.z) -
               0.02 * std::hypot(stop_to.x - stop_from.x,
                                 stop_to.y - stop_from.y)) <= 1e-6,
      "stop line does not lie on the lane's cross slope");
  const auto zebra_areas = road_test_view::marking_areas(state.derived());
  for (const auto& mesh : state.derived().marking_meshes) {
    if (mesh.style ==
        RenderStyleFromMarking(builtin_marking_styles::kCrosswalk)) {
      ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                       "T junction crosswalk mesh faces downward");
    }
  }
  for (const auto& approach_gate : road_test_view::gates_of(junction)) {
    const bool has_crosswalk = std::any_of(
        zebra_areas.begin(), zebra_areas.end(),
        [&approach_gate](const auto* area) {
          if (area->owner.kind !=
                  city::road::MarkingOwner::Kind::kJunction ||
              area->role != MarkingRole::kCrosswalk ||
              area->polygon.empty()) {
            return false;
          }
          Vec2d center{};
          for (const auto& point : area->polygon) {
            center.x += point.x;
            center.y += point.y;
          }
          center.x /= static_cast<double>(area->polygon.size());
          center.y /= static_cast<double>(area->polygon.size());
          const double expected_x =
              approach_gate.position.x + approach_gate.tangent.x * 2.0;
          const double expected_y =
              approach_gate.position.y + approach_gate.tangent.y * 2.0;
          return std::hypot(center.x - expected_x, center.y - expected_y) <
                 0.5;
        });
    ROAD_TEST_EXPECT(has_crosswalk,
                     "T junction approach has no crosswalk geometry");
    const bool has_crosswalk_mesh = std::any_of(
        state.derived().marking_meshes.begin(),
        state.derived().marking_meshes.end(),
        [&approach_gate](const auto& mesh) {
          if (mesh.style != RenderStyleFromMarking(
                                builtin_marking_styles::kCrosswalk) ||
              mesh.vertices.empty()) {
            return false;
          }
          Vec2d center{};
          for (const auto& point : mesh.vertices) {
            center.x += point.x;
            center.y += point.y;
          }
          center.x /= static_cast<double>(mesh.vertices.size());
          center.y /= static_cast<double>(mesh.vertices.size());
          const double expected_x =
              approach_gate.position.x + approach_gate.tangent.x * 2.0;
          const double expected_y =
              approach_gate.position.y + approach_gate.tangent.y * 2.0;
          return std::hypot(center.x - expected_x, center.y - expected_y) <
                 0.5;
        });
    ROAD_TEST_EXPECT(has_crosswalk_mesh,
                     "T junction approach crosswalk was not emitted");
  }
  const auto zebra_it = std::find_if(
      zebra_areas.begin(), zebra_areas.end(), [](const auto* area) {
        return area->owner.kind == city::road::MarkingOwner::Kind::kJunction &&
               area->role == MarkingRole::kCrosswalk && !area->polygon.empty();
      });
  ROAD_TEST_EXPECT(zebra_it != zebra_areas.end(),
                   "T junction crosswalk has no resolved geometry");
  const auto& zebra = (*zebra_it)->polygon;
  ROAD_TEST_EXPECT(zebra.size() >= 4, "T junction crosswalk has no stripe geometry");
  const Vec2d tangent{gate.tangent.x, gate.tangent.y};
  const Vec2d lateral{-tangent.y, tangent.x};
  const Vec2d stripe_edge_a{zebra[1].x - zebra[0].x,
                            zebra[1].y - zebra[0].y};
  const Vec2d stripe_edge_b{zebra[2].x - zebra[0].x,
                            zebra[2].y - zebra[0].y};
  const double tangent_extent = std::max(std::abs(stripe_edge_a.x * tangent.x + stripe_edge_a.y * tangent.y),
                                         std::abs(stripe_edge_b.x * tangent.x + stripe_edge_b.y * tangent.y));
  const double lateral_extent = std::max(std::abs(stripe_edge_a.x * lateral.x + stripe_edge_a.y * lateral.y),
                                         std::abs(stripe_edge_b.x * lateral.x + stripe_edge_b.y * lateral.y));
  ROAD_TEST_EXPECT(tangent_extent > lateral_extent, "T junction zebra stripes are rotated by 90 degrees");
  const auto [min_z, max_z] = std::minmax_element(
      zebra.begin(), zebra.end(), [](const auto& a, const auto& b) { return a.z < b.z; });
  // 0.45 wide at the carriageway's 2%.
  ROAD_TEST_EXPECT(std::abs((max_z->z - min_z->z) - 0.45 * 0.02) < 1e-6,
                   "T junction zebra does not follow the road cross slope");
  ROAD_TEST_EXPECT(ValidateGraphInvariants(state.graph(), state.derived()).ok, "T junction invariants failed");
  return true;
}

bool P1_junction_setback_uses_the_facing_section_side(std::string& failure) {
  RoadState state{};
  auto asymmetric = road_fixture::BidirectionalLayout(0);
  asymmetric.alignment_offset_from_left_m = 2.0;
  const auto section = road_fixture::AddLayout(state, asymmetric);
  const auto branch_section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), branch_section,
          base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);

  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "asymmetric T did not produce one junction");
  const auto approach = std::find_if(
      junctions.front()->approaches.begin(),
      junctions.front()->approaches.end(),
      [id = branch.value](const auto& candidate) {
        return candidate.key.segment_id == id;
      });
  ROAD_TEST_EXPECT(approach != junctions.front()->approaches.end(),
                   "asymmetric T branch approach is missing");
  // The branch leaves on the side where the road reaches 8 m from its
  // alignment, the last 1.8 m of it walkway behind the kerb. At 90 degrees the
  // kerb needs 6.2/sin(90) + 4/tan(45) = 10.2 m to turn.
  double facing_reach_m = 0.0;
  for (const auto& edge : state.derived().edges) {
    if (edge.segment_id == branch.value) continue;
    for (const Vec3d& point : edge.points) facing_reach_m = std::max(facing_reach_m, point.y);
  }
  ROAD_TEST_EXPECT(std::abs(facing_reach_m - 8.0) < 1e-6, "the road does not reach where this test expects");
  ROAD_TEST_EXPECT(
      std::abs(approach->resolved_setback_m - 10.2) <= 1e-6,
      "junction used the far section side; resolved setback=" +
          std::to_string(approach->resolved_setback_m));
  ROAD_TEST_EXPECT(
      std::abs(std::hypot(approach->gate.position.x,
                          approach->gate.position.y) -
               approach->resolved_setback_m) <= 1e-6,
      "junction gate does not match its resolved setback");

  const auto zebra = road_test_view::find_marking_area(
      state.derived(), [&approach](const auto& marking) {
        if (marking.owner.kind != MarkingOwner::Kind::kJunction ||
            marking.role != MarkingRole::kCrosswalk ||
            marking.polygon.empty()) {
          return false;
        }
        Vec2d center{};
        for (const Vec3d& point : marking.polygon) {
          center.x += point.x;
          center.y += point.y;
        }
        center.x /= static_cast<double>(marking.polygon.size());
        center.y /= static_cast<double>(marking.polygon.size());
        const double expected_x =
            approach->gate.position.x + approach->gate.tangent.x * 2.0;
        const double expected_y =
            approach->gate.position.y + approach->gate.tangent.y * 2.0;
        return std::hypot(center.x - expected_x, center.y - expected_y) < 0.5;
      });
  ROAD_TEST_EXPECT(zebra != nullptr,
                   "asymmetric T crosswalk did not follow its resolved gate");

  for (const double degrees : {60.0, 15.0}) {
    RoadState angled{};
    auto angled_layout = road_fixture::BidirectionalLayout(0);
    angled_layout.alignment_offset_from_left_m = 2.0;
    const auto angled_section =
        road_fixture::AddLayout(angled, angled_layout);
    const auto angled_branch_section =
        road_fixture::AddLayout(angled, road_fixture::BidirectionalLayout(0));
    const auto angled_base = angled.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-120.0, 0.0}, {120.0, 0.0})}),
        angled_section});
    ROAD_TEST_EXPECT(angled_base.ok, angled_base.error);
    const double radians = degrees * std::numbers::pi / 180.0;
    const auto angled_branch = angled.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0},
                               {120.0 * std::cos(radians),
                                120.0 * std::sin(radians)})}),
            angled_branch_section, angled_base.value, 120.0});
    ROAD_TEST_EXPECT(angled_branch.ok, angled_branch.error);
    const auto angled_junctions = road_test_view::junctions(angled.derived());
    ROAD_TEST_EXPECT(angled_junctions.size() == 1,
                     "angled asymmetric T did not produce one junction");
    const auto angled_approach = std::find_if(
        angled_junctions.front()->approaches.begin(),
        angled_junctions.front()->approaches.end(),
        [id = angled_branch.value](const auto& candidate) {
          return candidate.key.segment_id == id;
        });
    ROAD_TEST_EXPECT(
        angled_approach != angled_junctions.front()->approaches.end(),
        "angled asymmetric T branch approach is missing");
    // Intersect the actual kerbs. The branch's lies 3.2 m from its alignment,
    // which contributes when the approach is not perpendicular.
    const double side_clearance =
        (6.2 + 3.2 * std::cos(radians)) / std::sin(radians);
    const double radius_clearance = 4.0 / std::tan(radians * 0.5);
    const double expected = side_clearance + radius_clearance;
    ROAD_TEST_EXPECT(
        std::abs(angled_approach->resolved_setback_m - expected) <= 1e-6,
        "angled junction setback does not equal facing-side clearance " +
            std::to_string(side_clearance) + " + radius clearance " +
            std::to_string(radius_clearance) + "; actual=" +
            std::to_string(angled_approach->resolved_setback_m));
    if (degrees == 15.0) {
      ROAD_TEST_EXPECT(side_clearance > 20.0 && radius_clearance > 30.0,
                       "acute diagnostic did not expose both long-distance terms");
    }
  }

  RoadState reordered{};
  auto reordered_layout = road_fixture::BidirectionalLayout(0);
  reordered_layout.alignment_offset_from_left_m = 2.0;
  const auto reordered_section =
      road_fixture::AddLayout(reordered, reordered_layout);
  const auto reordered_branch_section = road_fixture::AddLayout(
      reordered, road_fixture::BidirectionalLayout(0));
  const auto north = reordered.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}),
      reordered_branch_section});
  ROAD_TEST_EXPECT(north.ok, north.error);
  const RoadNodeId reordered_node = reordered.graph().segments.front().node_a;
  const auto west = reordered.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}),
          reordered_section, reordered_node, EndpointRole::kEnd});
  ROAD_TEST_EXPECT(west.ok, west.error);
  const auto east = reordered.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}),
          reordered_section, reordered_node, EndpointRole::kStart});
  ROAD_TEST_EXPECT(east.ok, east.error);
  const auto reordered_junctions =
      road_test_view::junctions(reordered.derived());
  ROAD_TEST_EXPECT(reordered_junctions.size() == 1,
                   "reordered asymmetric T did not produce one junction");
  const auto reordered_north = std::find_if(
      reordered_junctions.front()->approaches.begin(),
      reordered_junctions.front()->approaches.end(),
      [id = north.value](const auto& candidate) {
        return candidate.key.segment_id == id;
      });
  ROAD_TEST_EXPECT(
      reordered_north != reordered_junctions.front()->approaches.end() &&
          std::abs(reordered_north->resolved_setback_m -
                   approach->resolved_setback_m) <= 1e-6,
      "junction setback changed with approach creation order");
  return true;
}

bool P1_junction_setback_uses_only_adjacent_approaches(
    std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto ray = [](double degrees) {
    const double radians = degrees * std::numbers::pi / 180.0;
    return MakePath({MakeLine({0.0, 0.0},
                              {100.0 * std::cos(radians),
                               100.0 * std::sin(radians)})});
  };
  const auto first = state.AddSegment(
      city::road::AddSegmentRequest{ray(0.0), section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const RoadNodeId node = state.graph().segments.front().node_a;
  for (const double degrees : {80.0, 170.0, 260.0}) {
    const auto added = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            ray(degrees), section, node, EndpointRole::kStart});
    ROAD_TEST_EXPECT(added.ok,
                     "skew cross approach was rejected: " + added.error);
  }
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "skew cross did not produce one junction");
  const auto approach = std::find_if(
      junctions.front()->approaches.begin(),
      junctions.front()->approaches.end(),
      [id = first.value](const auto& candidate) {
        return candidate.key.segment_id == id;
      });
  ROAD_TEST_EXPECT(approach != junctions.front()->approaches.end(),
                   "skew cross reference approach is missing");
  const double adjacent_angle = 80.0 * std::numbers::pi / 180.0;
  const double expected =
      (3.2 + 4.0) / std::tan(adjacent_angle * 0.5);
  ROAD_TEST_EXPECT(
      std::abs(approach->resolved_setback_m - expected) <= 1e-6,
      "non-adjacent approach extended the junction; expected=" +
          std::to_string(expected) + " actual=" +
          std::to_string(approach->resolved_setback_m));
  return true;
}

bool P1_one_interval_connects_two_existing_roads_atomically(
    std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto lower = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-20.0, 0.0}, {20.0, 0.0})}), section});
  const auto upper = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-20.0, 40.0}, {20.0, 40.0})}), section});
  ROAD_TEST_EXPECT(lower.ok && upper.ok,
                   "two-road fixture could not be created");

  const auto connected = state.AddSegmentBetween(
      city::road::AddSegmentBetweenRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), section,
          city::road::RoadConnectionTarget{0, lower.value, 20.0},
          city::road::RoadConnectionTarget{0, upper.value, 20.0}});
  ROAD_TEST_EXPECT(connected.ok,
                   "one interval did not connect two roads: " + connected.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 5 &&
                       state.graph().nodes.size() == 6 &&
                       state.graph().corridors.size() == 3,
                   "two-ended connection did not atomically split both roads");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).size() == 2,
                   "two-ended connection did not resolve both junctions");

  const auto before = state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto rejected = state.AddSegmentBetween(
      city::road::AddSegmentBetweenRequest{
          MakePath({MakeLine({-10.0, 0.0}, {-10.0, 40.0})}), section,
          city::road::RoadConnectionTarget{0, lower.value, 10.0},
          city::road::RoadConnectionTarget{0, upper.value, 1000.0}});
  ROAD_TEST_EXPECT(!rejected.ok, "an invalid second endpoint was accepted");
  const auto after = state.Save();
  ROAD_TEST_EXPECT(after.ok && before.value == after.value,
                   "a failed second endpoint left the first road split");
  return true;
}

bool P1_endpoint_to_segment_middle_connection_does_not_twist(
    std::string& failure) {
  const auto strip_rails_keep_direction = [&failure](
                                             const auto& strip,
                                             const char* label) {
    ROAD_TEST_EXPECT(strip.left.size() == strip.right.size() &&
                         strip.left.size() >= 2,
                     std::string(label) + " strip rails are incomplete");
    const Vec3d first{
        strip.right.front().x - strip.left.front().x,
        strip.right.front().y - strip.left.front().y,
        strip.right.front().z - strip.left.front().z};
    const double first_length =
        std::hypot(std::hypot(first.x, first.y), first.z);
    ROAD_TEST_EXPECT(first_length > 1e-6,
                     std::string(label) + " strip starts with zero width");
    for (std::size_t index = 1; index < strip.left.size(); ++index) {
      const Vec3d current{
          strip.right[index].x - strip.left[index].x,
          strip.right[index].y - strip.left[index].y,
          strip.right[index].z - strip.left[index].z};
      const double current_length =
          std::hypot(std::hypot(current.x, current.y), current.z);
      ROAD_TEST_EXPECT(current_length > 1e-6,
                       std::string(label) + " strip collapses to zero width");
      ROAD_TEST_EXPECT(
          first.x * current.x + first.y * current.y + first.z * current.z >
              0.0,
          std::string(label) + " strip left/right rails swapped along the curve");
    }
    return true;
  };

  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto source = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section});
  const auto target = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 24.0}, {40.0, 24.0})}), section});
  ROAD_TEST_EXPECT(source.ok && target.ok,
                   "endpoint-to-middle fixture could not be created");
  const RoadNodeId source_endpoint = state.graph().segments.front().node_b;
  const auto connected = state.AddSegmentBetween(
      city::road::AddSegmentBetweenRequest{
          MakePath({MakeLine({20.0, 0.0}, {20.0, 24.0})}), section,
          city::road::RoadConnectionTarget{source_endpoint, 0, 0.0},
          city::road::RoadConnectionTarget{0, target.value, 20.0}});
  ROAD_TEST_EXPECT(connected.ok,
                   "endpoint-to-middle connection was rejected: " +
                       connected.error);
  ROAD_TEST_EXPECT(road_test_view::corners(state.derived()).size() == 1,
                   "endpoint-to-middle connection did not create one corner");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).size() == 1,
                   "endpoint-to-middle connection did not create one junction");
  for (const auto* corner : road_test_view::corners(state.derived())) {
    for (const auto& strip : corner->connection_geometry.surface_strips) {
      ROAD_TEST_EXPECT(strip_rails_keep_direction(strip, "corner"), failure);
    }
  }
  for (const auto* junction : road_test_view::junctions(state.derived())) {
    for (const auto& strip : junction->junction_geometry.surface_strips) {
      ROAD_TEST_EXPECT(strip_rails_keep_direction(strip, "junction"), failure);
    }
  }
  for (const auto* corner : road_test_view::corners(state.derived())) {
    for (const auto& strip : corner->connection_geometry.surface_strips) {
      city::road::ConnectionGeometry one{};
      one.surface_strips.push_back(strip);
      const auto emitted = city::road::generation::emit_connection(one);
      ROAD_TEST_EXPECT(emitted.ok && emitted.value.size() == 1,
                       "endpoint-to-middle strip could not be emitted");
      if (!mesh_faces_up(emitted.value.front())) {
        double ltr_normal_z = 0.0;
        if (strip.left.size() >= 2 && strip.left.size() == strip.right.size()) {
          const Vec3d tangent{strip.left[1].x - strip.left[0].x,
                              strip.left[1].y - strip.left[0].y,
                              strip.left[1].z - strip.left[0].z};
          const Vec3d lateral{strip.right[0].x - strip.left[0].x,
                              strip.right[0].y - strip.left[0].y,
                              strip.right[0].z - strip.left[0].z};
          ltr_normal_z = tangent.x * lateral.y - tangent.y * lateral.x;
        }
        failure = "endpoint-to-middle inverted strip " +
                  std::to_string(strip.left_boundary_id) + "/" +
                  std::to_string(strip.right_boundary_id) + " style " +
                  std::to_string(strip.style.value) + " winding " +
                  std::to_string(static_cast<int>(strip.winding)) +
                  " ltr_normal_z " + std::to_string(ltr_normal_z);
        return false;
      }
    }
  }
  for (const auto& mesh : state.derived().connection_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                     "endpoint-to-middle corner mesh has downward triangles");
  }
  for (const auto& mesh : state.derived().junction_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                     "endpoint-to-middle junction mesh has downward triangles");
  }

  RoadState short_state{};
  const auto short_section =
      road_fixture::AddLayout(short_state, road_fixture::BidirectionalLayout(0));
  const auto short_source = short_state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), short_section});
  const auto short_target = short_state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 12.0}, {40.0, 12.0})}), short_section});
  ROAD_TEST_EXPECT(short_source.ok && short_target.ok,
                   "short endpoint-to-middle fixture could not be created");
  const auto saved = short_state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const RoadNodeId short_endpoint = short_state.graph().segments.front().node_b;
  const auto short_connected = short_state.AddSegmentBetween(
      city::road::AddSegmentBetweenRequest{
          MakePath({MakeLine({20.0, 0.0}, {20.0, 12.0})}), short_section,
          city::road::RoadConnectionTarget{short_endpoint, 0, 0.0},
          city::road::RoadConnectionTarget{0, short_target.value, 20.0}});
  ROAD_TEST_EXPECT(
      !short_connected.ok &&
          short_connected.error.find("connection gates overlap") !=
              std::string::npos,
      "a short corner-to-junction connector was accepted and can twist");
  const auto after = short_state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value == saved.value,
                   "rejected short corner-to-junction connector mutated state");
  return true;
}

bool P1_end_segment_snap_splits_straight_road_for_t_junction(
    std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 24.0}, {20.0, 0.0})}), section,
          base.value, 20.0, EndpointRole::kEnd});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 3,
                   "end-snapped T junction did not split the base road");
  const auto branch_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [branch](const auto& segment) { return segment.id == branch.value; });
  ROAD_TEST_EXPECT(branch_segment != state.graph().segments.end(),
                   "end-snapped branch segment is missing");
  ROAD_TEST_EXPECT(
      state.graph().nodes.end() != std::find_if(
          state.graph().nodes.begin(), state.graph().nodes.end(),
          [&branch_segment](const auto& node) {
            return node.id == branch_segment->node_b &&
                   std::hypot(node.position.x - 20.0, node.position.y) < 1e-9;
          }),
      "end-snapped branch did not preserve its input direction to the junction");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).size() == 1,
                   "end-snapped T junction did not derive one junction");
  ROAD_TEST_EXPECT(
      road_test_view::gates_of(*road_test_view::junctions(state.derived()).front()).size() == 3,
      "end-snapped T junction does not have three approaches");
  return true;
}

bool P1_every_edge_section_forms_a_t_junction(std::string& failure) {
  const std::array<city::road::RoadLayoutTemplate, 5> sections{
      road_fixture::BidirectionalLayout(0), road_fixture::ExtraLaneLayout(0),
      road_fixture::AsymmetricLayout(0), road_fixture::MedianLayout(0),
      road_fixture::ShoulderedLayout(0)};
  for (const city::road::RoadLayoutTemplate& section : sections) {
    RoadState state{};
    const auto template_id = road_fixture::AddLayout(state, section);
    ROAD_TEST_EXPECT(template_id != 0, "edge-section fixture was rejected");
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-30.0, 0.0}, {30.0, 0.0})}), template_id});
    ROAD_TEST_EXPECT(base.ok,
                     "edge-section base road could not be created");
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 30.0})}), template_id,
            base.value, 30.0});
    ROAD_TEST_EXPECT(
        branch.ok,
        "edge-section T junction was rejected: " + branch.error);
    ROAD_TEST_EXPECT(
        road_test_view::junctions(state.derived()).size() == 1 &&
            !state.derived().junction_meshes.empty(),
        "edge-section T junction geometry is missing");
  }
  return true;
}

bool P1_skew_shoulder_junction_connects_outer_lines(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const double radians = 30.0 * std::numbers::pi / 180.0;
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0},
                             {40.0 * std::cos(radians),
                              40.0 * std::sin(radians)})}),
          shouldered, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const std::size_t junction_outer_lines = std::count_if(
      state.derived().markings.begin(), state.derived().markings.end(),
      [](const DerivedMarking& marking) {
        return marking.owner.kind == MarkingOwner::Kind::kJunction &&
               marking.role == MarkingRole::kCarriagewayEdge &&
               marking.points.size() >= 2;
      });
  ROAD_TEST_EXPECT(junction_outer_lines == 3,
                   "skew shoulder T junction does not connect all three "
                   "adjacent outer-line pairs");
  return true;
}

bool P1_skew_shoulder_junction_mesh_does_not_overlap(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const double radians = 30.0 * std::numbers::pi / 180.0;
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0},
                             {40.0 * std::cos(radians),
                              40.0 * std::sin(radians)})}),
          shouldered, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  return junction_mesh_is_non_overlapping(state, "skew shoulder T", failure);
}

bool P1_segment_snap_splits_bezier_road_for_t_junction(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const Path curve = MakePath({MakeBezier({0.0, 0.0}, {20.0, 10.0}, {60.0, 10.0}, {80.0, 0.0})});
  const auto base = state.AddSegment(city::road::AddSegmentRequest{curve, section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto curve_length = PathLength(curve);
  ROAD_TEST_EXPECT(curve_length.ok, curve_length.error);
  const auto split_point = EvaluatePath(curve, curve_length.value * 0.5);
  ROAD_TEST_EXPECT(split_point.ok, split_point.error);
  const auto branch = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
      MakePath({MakeLine(split_point.value, {split_point.value.x, split_point.value.y + 30.0})}), section, base.value,
      curve_length.value * 0.5});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 3, "Bezier T junction did not split base road and add branch");
  ROAD_TEST_EXPECT(state.graph().connection_policy_overrides.empty(), "Bezier T junction saved an automatic decision");
  ROAD_TEST_EXPECT(road_test_view::junctions(state.derived()).size() == 1 &&
                       road_test_view::gates_of(*road_test_view::junctions(state.derived()).front()).size() == 3,
                   "Bezier T junction did not derive three connection gates");
  const auto first = std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                                  [base](const auto& segment) { return segment.id == base.value; });
  const auto second = std::find_if(state.graph().segments.begin(), state.graph().segments.end(),
                                   [base, branch](const auto& segment) {
                                     return segment.id != base.value && segment.id != branch.value;
                                   });
  ROAD_TEST_EXPECT(first != state.graph().segments.end() && second != state.graph().segments.end(),
                   "Bezier split segments are missing");
  const Path* first_path = FindCanonicalAlignment(state.derived(), first->id);
  const Path* second_path = FindCanonicalAlignment(state.derived(), second->id);
  ROAD_TEST_EXPECT(first_path != nullptr && second_path != nullptr, "Bezier split alignments are missing");
  const auto& left = first_path->spans.back();
  const auto& right = second_path->spans.front();
  const Vec2d left_tangent{left.p3.x - left.p2.x, left.p3.y - left.p2.y};
  const Vec2d right_tangent{right.p1.x - right.p0.x, right.p1.y - right.p0.y};
  ROAD_TEST_EXPECT(std::hypot(left.p3.x - right.p0.x, left.p3.y - right.p0.y) < 1e-9,
                   "Bezier split produced a positional gap");
  ROAD_TEST_EXPECT(std::abs(left_tangent.x * right_tangent.y - left_tangent.y * right_tangent.x) < 1e-9 &&
                       left_tangent.x * right_tangent.x + left_tangent.y * right_tangent.y > 0.0,
                   "Bezier split did not preserve tangent continuity");
  ROAD_TEST_EXPECT(ValidateGraphInvariants(state.graph(), state.derived()).ok,
                   "Bezier T junction invariants failed");
  return true;
}

bool P1_segment_snap_splits_at_internal_bezier_span_boundary(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first_span = MakeBezier({0.0, 0.0}, {10.0, 10.0}, {30.0, 10.0}, {40.0, 0.0});
  const auto second_span = MakeBezier({40.0, 0.0}, {50.0, -10.0}, {70.0, -10.0}, {80.0, 0.0});
  const Path alignment = MakePath({first_span, second_span});
  const auto base = state.AddSegment(city::road::AddSegmentRequest{alignment, section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 1,
                   "one multi-span draw was split before an explicit edit");
  const auto first_length = PathLength(MakePath({first_span}));
  ROAD_TEST_EXPECT(first_length.ok, first_length.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({40.0, 0.0}, {40.0, 30.0})}), section,
          base.value, first_length.value});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 3,
                   "explicit connection at an internal span boundary did not split once and add a branch");
  for (const auto& segment : state.graph().segments) {
    const Path* path = FindCanonicalAlignment(state.derived(), segment.id);
    ROAD_TEST_EXPECT(path != nullptr, "span-boundary split alignment is missing");
    const auto length = PathLength(*path);
    ROAD_TEST_EXPECT(length.ok && length.value > 0.0, "span-boundary split created a zero-length span");
  }
  return true;
}

bool P1_cross_junction_accepts_opposite_approaches(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto north = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{MakePath({MakeLine({20.0, 0.0}, {20.0, 24.0})}), section,
                                                        base.value, 20.0});
  ROAD_TEST_EXPECT(north.ok, north.error);
  ROAD_TEST_EXPECT(!road_test_view::junctions(state.derived()).empty(), "T junction area is missing");
  const auto junction_node = road_test_view::junctions(state.derived()).front()->node_id;
  const auto south = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{MakePath({MakeLine({20.0, 0.0}, {20.0, -24.0})}), section,
                                                 junction_node});
  ROAD_TEST_EXPECT(south.ok, south.error);
  ROAD_TEST_EXPECT(road_test_view::gates_of(*road_test_view::junctions(state.derived()).front()).size() == 4,
                   "cross junction does not have four approaches");
  ROAD_TEST_EXPECT(state.derived().junction_meshes.size() >= 3,
                   "cross junction did not derive material-separated shared surfaces");
  return true;
}

bool P1_incremental_skew_cross_accepts_ordered_approaches(
    std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto north = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({20.0, 0.0}, {25.0, 24.0})}), section, base.value,
          20.0});
  ROAD_TEST_EXPECT(north.ok, north.error);
  const auto junction_node =
      road_test_view::junctions(state.derived()).front()->node_id;
  const auto south = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({20.0, 0.0}, {25.0, -24.0})}), section,
          junction_node});
  ROAD_TEST_EXPECT(south.ok, south.error);
  ROAD_TEST_EXPECT(
      road_test_view::gates_of(
          *road_test_view::junctions(state.derived()).front())
              .size() == 4,
      "incremental skew cross does not have four approaches");
  return true;
}

bool P1_skew_shoulder_cross_has_connected_lines_without_overlap(
    std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto first_diagonal = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {35.0, 20.0})}), shouldered, base.value,
          40.0});
  ROAD_TEST_EXPECT(first_diagonal.ok, first_diagonal.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "skew shoulder cross T state has no junction");
  const auto second_diagonal = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {-35.0, -20.0})}), shouldered,
          junctions.front()->node_id});
  ROAD_TEST_EXPECT(second_diagonal.ok, second_diagonal.error);
  const std::size_t junction_outer_lines = std::count_if(
      state.derived().markings.begin(), state.derived().markings.end(),
      [](const DerivedMarking& marking) {
        return marking.owner.kind == MarkingOwner::Kind::kJunction &&
               marking.role == MarkingRole::kCarriagewayEdge &&
               marking.points.size() >= 2;
      });
  ROAD_TEST_EXPECT(junction_outer_lines == 4,
                   "skew shoulder cross does not connect all four adjacent "
                   "outer-line pairs");
  return junction_mesh_is_non_overlapping(state, "skew shoulder cross",
                                          failure);
}

bool section_transition_widens_one_side_from_its_anchor(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({100.0, 50.0}, {160.0, 50.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto template_id = state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{road_fixture::ExtraLaneLayout(0)});
  ROAD_TEST_EXPECT(template_id.ok, template_id.error);
  SavedRoadGraph graph = state.graph();
  attach_transition(
      graph, added.value,
      RoadLayoutTransition{9001, section, template_id.value,
                        DistanceRef{DistanceRefKind::kFromEnd, 25.0},
                        DistanceRef{DistanceRefKind::kFromEnd, 5.0},
                        TransitionAnchor::kLeftEdge, 0,
                        {RoadLayoutTransitionRule{35, TransitionAction::kTaperIn},
                         RoadLayoutTransitionRule{10, TransitionAction::kContinue}}});
  const auto generated = city::road::generation::generate_road(graph);
  ROAD_TEST_EXPECT(generated.ok, generated.error);

  const auto sections = road_test_view::sections(generated.value);
  const auto at_distance = [&sections](double distance) -> const city::road::SectionEvaluation* {
    const auto it = std::find_if(sections.begin(), sections.end(), [distance](const auto* item) {
      return std::abs(item->segment_distance_m - distance) < 1e-6;
    });
    return it == sections.end() ? nullptr : *it;
  };
  const auto* before = at_distance(0.0);
  const auto* after = at_distance(60.0);
  ROAD_TEST_EXPECT(before != nullptr && after != nullptr, "P2 transition endpoints were not evaluated");
  const double before_width = before->boundaries.back().lateral_m - before->boundaries.front().lateral_m;
  const double after_width = after->boundaries.back().lateral_m - after->boundaries.front().lateral_m;
  ROAD_TEST_EXPECT(std::abs(before_width - 10.0) < 1e-6, "P2 transition changed the from-section before its start");
  ROAD_TEST_EXPECT(std::abs(after_width - 13.0) < 1e-6, "P2 transition did not reach the extra-lane layout");
  ROAD_TEST_EXPECT(std::abs(before->boundaries.front().lateral_m - after->boundaries.front().lateral_m) < 1e-6,
                   "P2 left-edge anchor moved during one-sided widening");

  const auto loaded = load_fixture(graph);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  ROAD_TEST_EXPECT(loaded.value.graph().transitions.size() == 1 &&
                       loaded.value.graph().segments.front().transition == 9001,
                   "P2 transition authority did not survive save/load");
  return true;
}

bool lane_allocation_transition_uses_lane_identity(std::string& failure) {
  RoadState state{};
  city::road::RoadLayoutTemplate from{};
  from.junction_paint = road_fixture::PaintAtJunctions();
  from.road_class = city::road::RoadClass::kCollector;
  from.alignment_offset_from_left_m = 2.0;
  from.strips = {
      {10, StripFunction::kShoulder, 2.0, 0.0,
       builtin_surface_styles::kAsphalt},
      {20, StripFunction::kCarriageway, 6.0, 0.0,
       builtin_surface_styles::kAsphalt},
  };
  from.boundaries = road_fixture::WithPlainEnds({
      road_fixture::PaintedLineBoundary(100, BoundaryRole::kOuterEdge, {})});
  from.lane_bands = {
      {10, 20, 0.0, 3.0, city::road::LaneTravelDirection::kAlongSegment},
      {20, 20, 3.0, 6.0, city::road::LaneTravelDirection::kAlongSegment},
  };
  const auto from_id = road_fixture::AddLayout(state, from);
  ROAD_TEST_EXPECT(from_id != 0, "source lane allocation was rejected");

  city::road::RoadLayoutTemplate to = from;
  to.strips[0].width_m = 0.5;
  to.strips[1].width_m = 7.5;
  to.lane_bands = {
      {10, 20, 0.0, 2.5, city::road::LaneTravelDirection::kAlongSegment},
      {20, 20, 2.5, 5.0, city::road::LaneTravelDirection::kAlongSegment},
      {30, 20, 5.0, 7.5, city::road::LaneTravelDirection::kAlongSegment},
  };
  const auto to_id = road_fixture::AddLayout(state, to);
  ROAD_TEST_EXPECT(to_id != 0, "target lane allocation was rejected");
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), from_id});
  ROAD_TEST_EXPECT(segment.ok, segment.error);

  const auto transition_graph = [&](city::road::RoadLayoutTemplateId source,
                                    city::road::RoadLayoutTemplateId target) {
    SavedRoadGraph graph = state.graph();
    change_row(graph.segments, segment.value,
               [source](RoadSegment& item) { item.layout_template = source; });
    attach_transition(
        graph, segment.value,
        RoadLayoutTransition{
            9001, source, target,
            DistanceRef{DistanceRefKind::kFromStart, 10.0},
            DistanceRef{DistanceRefKind::kFromStart, 50.0},
            TransitionAnchor::kLeftEdge, 0,
            {RoadLayoutTransitionRule{
                 10, TransitionAction::kChangeWidthHeightOffset},
             RoadLayoutTransitionRule{
                 20, TransitionAction::kChangeWidthHeightOffset}}});
    return graph;
  };
  const SavedRoadGraph graph = transition_graph(from_id, to_id);
  const auto halfway = city::road::internal::template_at(
      graph, graph.segments.front(), 30.0, 60.0);
  ROAD_TEST_EXPECT(halfway.ok, halfway.error);
  const double width = std::accumulate(
      halfway.value.strips.begin(), halfway.value.strips.end(), 0.0,
      [](double sum, const city::road::RoadLayoutStrip& strip) {
        return sum + strip.width_m;
      });
  ROAD_TEST_EXPECT(std::abs(width - 8.0) < 1e-9,
                   "lane birth changed the fixed road outer width");
  const auto lane = [](const city::road::RoadLayoutTemplate& layout,
                       LaneId id) -> const city::road::LaneBand* {
    const auto found = std::find_if(
        layout.lane_bands.begin(), layout.lane_bands.end(),
        [id](const city::road::LaneBand& item) { return item.id == id; });
    return found == layout.lane_bands.end() ? nullptr : &*found;
  };
  const auto* first = lane(halfway.value, 10);
  const auto* second = lane(halfway.value, 20);
  const auto* born = lane(halfway.value, 30);
  ROAD_TEST_EXPECT(first != nullptr && second != nullptr && born != nullptr,
                   "lane identity transition lost a lane");
  ROAD_TEST_EXPECT(std::abs(first->lateral_end_m - 2.75) < 1e-9 &&
                       std::abs(second->lateral_start_m - 2.75) < 1e-9 &&
                       std::abs(second->lateral_end_m - 5.5) < 1e-9 &&
                       std::abs(born->lateral_start_m - 5.5) < 1e-9 &&
                       std::abs(born->lateral_end_m - 6.75) < 1e-9,
                   "lane ranges did not interpolate by LaneId");

  const SavedRoadGraph reverse = transition_graph(to_id, from_id);
  const auto reverse_halfway = city::road::internal::template_at(
      reverse, reverse.segments.front(), 30.0, 60.0);
  ROAD_TEST_EXPECT(reverse_halfway.ok, reverse_halfway.error);
  for (const auto& expected : halfway.value.lane_bands) {
    const auto* actual = lane(reverse_halfway.value, expected.id);
    ROAD_TEST_EXPECT(actual != nullptr &&
                         actual->lateral_start_m == expected.lateral_start_m &&
                         actual->lateral_end_m == expected.lateral_end_m,
                     "lane birth and death differ when reversed");
  }

  auto changed_marking = from;
  changed_marking.boundaries[1].marking = {
      true, MarkingRole::kCarriagewayEdge,
      builtin_marking_styles::kCrosswalk, MarkingPlacement::kInside, {0.35}};
  const auto base_center = city::road::internal::lane_template_lateral(
      from, from.lane_bands.front());
  const auto marked_center = city::road::internal::lane_template_lateral(
      changed_marking, changed_marking.lane_bands.front());
  ROAD_TEST_EXPECT(base_center.ok && marked_center.ok &&
                       base_center.value == marked_center.value,
                   "marking width changed lane allocation center");

  const auto archived = city::road::persistence::SaveRoad(graph, kFixtureNextId);
  ROAD_TEST_EXPECT(archived.ok, archived.error);
  const auto loaded = RoadState::Load(archived.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto resaved = loaded.value.Save();
  ROAD_TEST_EXPECT(resaved.ok && resaved.value == archived.value,
                   "lane transition was not byte-stable after load");

  city::road::RoadLayoutTemplate crossing = from;
  crossing.lane_bands = {
      {10, 20, 3.0, 6.0, city::road::LaneTravelDirection::kAlongSegment},
      {20, 20, 0.0, 3.0, city::road::LaneTravelDirection::kAlongSegment},
  };
  const auto crossing_id = road_fixture::AddLayout(state, crossing);
  ROAD_TEST_EXPECT(crossing_id != 0, "crossing target was rejected early");
  const auto crossing_result = city::road::generation::generate_road(
      transition_graph(from_id, crossing_id));
  ROAD_TEST_EXPECT(!crossing_result.ok &&
                       crossing_result.failure_category ==
                           CommitFailureCategory::kNotImplemented,
                   "crossing LaneIds were rebound by lateral order");
  return true;
}

struct PaintedLine {
  // Where paint lies along the line, joined where it touches.
  std::vector<std::pair<double, double>> along{};
  double area_m2 = 0.0;
  double length_m = 0.0;
};

std::optional<PaintedLine> painted_line(const city::road::DerivedMarking& marking) {
  const auto meshes = city::road::generation::emit_markings({marking});
  if (!meshes.ok || meshes.value.size() != 1) return std::nullopt;
  const Mesh& mesh = meshes.value.front();
  PaintedLine line{};
  for (std::size_t index = 1; index < marking.points.size(); ++index) {
    const Vec3d& a = marking.points[index - 1];
    const Vec3d& b = marking.points[index];
    line.length_m += std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
  }
  for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
    const auto a = mesh.indices[index];
    const auto b = mesh.indices[index + 1];
    const auto c = mesh.indices[index + 2];
    line.along.push_back(std::minmax({mesh.uv0[a].x, mesh.uv0[b].x, mesh.uv0[c].x}));
    line.area_m2 += 0.5 * std::abs((mesh.vertices[b].x - mesh.vertices[a].x) *
                                       (mesh.vertices[c].y - mesh.vertices[a].y) -
                                   (mesh.vertices[b].y - mesh.vertices[a].y) *
                                       (mesh.vertices[c].x - mesh.vertices[a].x));
  }
  std::sort(line.along.begin(), line.along.end());
  std::vector<std::pair<double, double>> joined{};
  for (const auto& stretch : line.along) {
    if (joined.empty() || stretch.first > joined.back().second + 1e-6)
      joined.push_back(stretch);
    else
      joined.back().second = std::max(joined.back().second, stretch.second);
  }
  line.along = std::move(joined);
  return line;
}

bool every_line_state_is_painted(std::string& failure) {
  using city::road::LinePaint;
  const LinePaint solid{0.20};
  const LinePaint pair{0.15, 0.0, 0.0, 0.15};
  const LinePaint dashed{0.15, 5.0, 5.0};
  const LinePaint paints[] = {{}, solid, pair, dashed};

  const auto line = [](Vec2d from, Vec2d to) { return MakePath({MakeLine(from, to)}); };
  using Build = std::function<bool(RoadState&, RoadLayoutTemplateId)>;
  const auto drawn = [&line](double length_m) -> Build {
    return [&line, length_m](RoadState& state, RoadLayoutTemplateId layout) {
      return state.AddSegment(city::road::AddSegmentRequest{
          line({0.0, 0.0}, {length_m, 0.0}), layout}).ok;
    };
  };
  const auto then_saved = [&drawn](RoadState& state, RoadLayoutTemplateId layout) {
    if (!drawn(34.0)(state, layout)) return false;
    const auto text = state.Save();
    auto loaded = text.ok ? RoadState::Load(text.value)
                          : city::road::Result<RoadState>::Fail(text.failure_category, text.error);
    if (!loaded.ok) return false;
    state = std::move(loaded.value);
    return true;
  };
  const std::pair<const char*, Build> roads[] = {
      {"shorter than a dash and a gap", drawn(6.0)},
      {"exactly a dash and a gap", drawn(10.0)},
      {"just short of two", drawn(19.9)},
      {"long", drawn(80.0)},
      {"curved", [](RoadState& state, RoadLayoutTemplateId layout) {
         return state.AddSegment(city::road::AddSegmentRequest{
             MakePath({MakeBezier({0.0, 0.0}, {30.0, 0.0}, {30.0, 40.0}, {60.0, 40.0})}),
             layout}).ok;
       }},
      {"bending into the next road", [&line](RoadState& state, RoadLayoutTemplateId layout) {
         const auto first = state.AddSegment(city::road::AddSegmentRequest{
             line({0.0, 0.0}, {40.0, 0.0}), layout});
         return first.ok && state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{
             line({40.0, 0.0}, {70.0, 30.0}), layout,
             state.graph().segments.front().node_b}).ok;
       }},
      {"split by a junction", [&line](RoadState& state, RoadLayoutTemplateId layout) {
         const auto base = state.AddSegment(city::road::AddSegmentRequest{
             line({0.0, 0.0}, {90.0, 0.0}), layout});
         return base.ok && state.AddSegmentConnectedToSegment(
             city::road::AddSegmentConnectedToSegmentRequest{
                 line({45.0, 0.0}, {45.0, 40.0}), layout, base.value, 45.0}).ok;
       }},
      {"saved and opened", then_saved},
  };

  std::set<std::string> reached{};
  for (std::size_t kind = 0; kind < std::size(paints); ++kind) {
    const LinePaint& paint = paints[kind];
    for (const auto& [name, build] : roads) {
      const std::string where = "line kind " + std::to_string(kind) + ", " + name + ": ";
      RoadState state{};
      auto section = road_fixture::BidirectionalLayout(0);
      for (auto& boundary : section.boundaries) {
        if (boundary.role != BoundaryRole::kLaneDivider) continue;
        boundary.marking = kind == 0
            ? AutoMarkingPolicy{}
            : AutoMarkingPolicy{true, MarkingRole::kCenterLine,
                                builtin_marking_styles::kWhiteSolid,
                                MarkingPlacement::kCenter, paint};
      }
      ROAD_TEST_EXPECT(build(state, road_fixture::AddLayout(state, section)),
                       where + "the road was not built");
      std::size_t lines = 0;
      for (const auto& marking : state.derived().markings) {
        if (marking.role != MarkingRole::kCenterLine) continue;
        ++lines;
        ROAD_TEST_EXPECT(marking.paint == paint, where + "the shape of the line changed");
        const auto painted = painted_line(marking);
        if (paint.dash_m > 0.0 && marking.goes_on_before && marking.goes_on_after &&
            !painted.has_value()) {
          ROAD_TEST_EXPECT(marking.owner.segment_id == 0, where + "a road between two others has no dash");
          continue;
        }
        ROAD_TEST_EXPECT(painted.has_value() && !painted->along.empty(),
                         where + "nothing was painted");
        const double length_m = painted->length_m;
        double painted_m = 0.0;
        for (const auto& [from, to] : painted->along) painted_m += to - from;
        const double across_m = paint.pair_gap_m > 0.0 ? 2.0 * paint.width_m : paint.width_m;
        ROAD_TEST_EXPECT(std::abs(painted->area_m2 - painted_m * across_m) <
                             0.01 * painted_m * across_m,
                         where + "the painted width is wrong");
        const double before_m = painted->along.front().first;
        const double after_m = length_m - painted->along.back().second;
        if (paint.dash_m == 0.0) {
          ROAD_TEST_EXPECT(painted->along.size() == 1 && before_m < 1e-6 && after_m < 1e-6,
                           where + "an unbroken line has a break");
          reached.insert("L" + std::to_string(kind) + " " + name);
          continue;
        }
        const double period_m = paint.dash_m + paint.gap_m;
        // A curve is drawn as a chain of straight lines, a little shorter than it is.
        const double close_m = name == std::string("curved") ? 0.05 : 1e-6;
        const double road_m = marking.along_m.empty() ? length_m : marking.road_m;
        const double begins_m = marking.along_m.empty() ? 0.0 : marking.along_m.front();
        const double step_m = road_m / std::max(1.0, std::round(road_m / period_m));
        const double dash_m = std::min(paint.dash_m, step_m * 0.6);
        const bool too_short = dash_m < paint.dash_m;
        const bool cut_only = marking.goes_on_before || marking.goes_on_after;
        // Round a bend the line is as long as it is, but its rhythm is the road's.
        const double run_m = marking.along_m.empty() ? length_m : marking.along_m.back() - begins_m;
        const double scale = run_m / length_m;
        const double first = std::round(((painted->along.front().first > 1e-6
                                              ? painted->along.front().first * scale + dash_m * 0.5
                                              : painted->along.front().second * scale - dash_m * 0.5) +
                                         begins_m) / step_m - 0.5);
        for (std::size_t index = 0; index < painted->along.size(); ++index) {
          const double from = painted->along[index].first * scale;
          const double to = painted->along[index].second * scale;
          const double middle_m = (first + static_cast<double>(index) + 0.5) * step_m - begins_m;
          ROAD_TEST_EXPECT(std::abs(from - std::max(0.0, middle_m - dash_m * 0.5)) < close_m &&
                               std::abs(to - std::min(run_m, middle_m + dash_m * 0.5)) < close_m,
                           where + "a dash is off its place");
          ROAD_TEST_EXPECT(cut_only || to - from >= dash_m * 0.5 - close_m, where + "a stump of a dash was painted");
        }
        for (const double left_m : {before_m, after_m})
          ROAD_TEST_EXPECT(left_m < step_m - dash_m * 0.5 + close_m, where + "a dash is missing");
        reached.insert((too_short ? "L4 " : "L3 ") + std::string(name));
      }
      ROAD_TEST_EXPECT((lines == 0) == (kind == 0), where + "the wrong lines were painted");
      if (kind == 0) reached.insert("L0 " + std::string(name));
    }
  }
  for (const auto& [name, build] : roads) {
    for (const char* state : {"L0 ", "L1 ", "L2 "}) {
      ROAD_TEST_EXPECT(reached.contains(state + std::string(name)),
                       std::string("not checked: ") + state + name);
    }
    ROAD_TEST_EXPECT(reached.contains("L3 " + std::string(name)) ||
                         reached.contains("L4 " + std::string(name)),
                     std::string("no broken line was checked: ") + name);
  }
  ROAD_TEST_EXPECT(reached.contains("L4 shorter than a dash and a gap") &&
                       reached.contains("L3 exactly a dash and a gap"),
                   "the change from one shortened dash to whole dashes was not checked");
  return true;
}

bool broken_lines_run_on_past_side_streets(std::string& failure) {
  using city::road::LinePaint;
  using city::road::RoadClass;
  const LinePaint dashed{0.15, 6.0, 9.0};
  const auto lay = [&](RoadState& state, RoadClass main_class) {
    auto section = road_fixture::BidirectionalLayout(0);
    section.road_class = main_class;
    for (auto& boundary : section.boundaries) {
      if (boundary.role == BoundaryRole::kLaneDivider)
        boundary.marking = AutoMarkingPolicy{true, MarkingRole::kCenterLine, builtin_marking_styles::kWhiteDashed,
                                             MarkingPlacement::kCenter, dashed};
    }
    return road_fixture::AddLayout(state, section);
  };
  // Side streets one after another, near and far, and a bend with no junction.
  const std::vector<std::vector<double>> streets{{}, {60.0}, {40.0, 80.0, 120.0}, {31.0, 55.0, 101.0, 149.0}};
  for (const auto& at_m : streets) {
    for (const bool drawn_back : {false, true}) {
      const std::string where = std::to_string(at_m.size()) + " side streets" + (drawn_back ? ", drawn back: " : ": ");
      RoadState state{};
      const auto main = lay(state, RoadClass::kArterial);
      const auto side = lay(state, RoadClass::kLocal);
      const auto base = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({drawn_back ? MakeLine({200.0, 0.0}, {0.0, 0.0}) : MakeLine({0.0, 0.0}, {200.0, 0.0})}), main});
      ROAD_TEST_EXPECT(base.ok, where + base.error);
      for (const double x : at_m) {
        const auto* on = std::ranges::find_if(state.graph().segments, [&](const auto& segment) {
          const double a = state.graph().nodes.find(segment.node_a)->position.x;
          const double b = state.graph().nodes.find(segment.node_b)->position.x;
          return std::min(a, b) < x && x < std::max(a, b) &&
                 state.graph().nodes.find(segment.node_a)->position.y == 0.0 &&
                 state.graph().nodes.find(segment.node_b)->position.y == 0.0;
        }).operator->();
        const double a = state.graph().nodes.find(on->node_a)->position.x;
        const auto joined = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({x, 0.0}, {x, 40.0})}), side, on->id, std::abs(x - a)});
        ROAD_TEST_EXPECT(joined.ok, where + joined.error);
      }
      std::vector<std::pair<double, double>> dashes{};
      for (const auto& marking : state.derived().markings) {
        if (marking.role != MarkingRole::kCenterLine || std::abs(marking.points.front().y) > 1.0 ||
            std::abs(marking.points.back().y) > 1.0)
          continue;
        const auto painted = painted_line(marking);
        if (!painted.has_value()) continue;
        const double from_x = marking.points.front().x;
        const double ahead = marking.points.back().x > from_x ? 1.0 : -1.0;
        for (const auto& [from, to] : painted->along)
          dashes.push_back(std::minmax(from_x + ahead * from, from_x + ahead * to));
      }
      std::sort(dashes.begin(), dashes.end());
      std::vector<std::pair<double, double>> whole{};
      for (const auto& dash : dashes) {
        if (!whole.empty() && dash.first < whole.back().second + 1e-6)
          whole.back().second = std::max(whole.back().second, dash.second);
        else
          whole.push_back(dash);
      }
      ROAD_TEST_EXPECT(whole.size() >= 11, where + "only " + std::to_string(whole.size()) + " dashes");
      for (std::size_t index = 0; index < whole.size(); ++index) {
        const auto [from, to] = whole[index];
        ROAD_TEST_EXPECT(std::abs(to - from - dashed.dash_m) < 1e-6,
                         where + "the dash at " + std::to_string(from) + " m is " + std::to_string(to - from) + " m long");
        if (index == 0) continue;
        const double gap_m = from - whole[index - 1].second;
        ROAD_TEST_EXPECT(gap_m > dashed.gap_m * 0.5 && gap_m < dashed.gap_m * 1.5,
                         where + "the gap before " + std::to_string(from) + " m is " + std::to_string(gap_m) + " m");
      }
    }
  }
  return true;
}

bool lines_stop_short_of_what_stands_on_them(std::string& failure) {
  using city::road::LinePaint;
  using city::road::RoundThing;
  const auto touches = [](const std::vector<city::road::Mesh>& meshes, const RoundThing& thing, double reach_m) {
    for (const auto& mesh : meshes) {
      for (std::size_t at = 0; at + 2 < mesh.indices.size(); at += 3) {
        const auto& a = mesh.vertices[mesh.indices[at]];
        const auto& b = mesh.vertices[mesh.indices[at + 1]];
        const auto& c = mesh.vertices[mesh.indices[at + 2]];
        for (int i = 0; i <= 40; ++i) {
          for (int j = 0; i + j <= 40; ++j) {
            const double u = i / 40.0, v = j / 40.0;
            if (std::hypot(a.x + (b.x - a.x) * u + (c.x - a.x) * v - thing.at.x,
                           a.y + (b.y - a.y) * u + (c.y - a.y) * v - thing.at.y) < reach_m)
              return true;
          }
        }
      }
    }
    return false;
  };
  const auto area = [](const auto& meshes) {
    double sum = 0.0;
    for (const auto& mesh : meshes)
      for (std::size_t at = 0; at + 2 < mesh.indices.size(); at += 3) {
        const auto& a = mesh.vertices[mesh.indices[at]];
        const auto& b = mesh.vertices[mesh.indices[at + 1]];
        const auto& c = mesh.vertices[mesh.indices[at + 2]];
        sum += 0.5 * std::abs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
      }
    return sum;
  };
  struct kind {
    std::string name;
    LinePaint paint;
  };
  for (const kind& line : {kind{"one line", {0.15}}, kind{"two lines", {0.15, 0.0, 0.0, 0.15}}, kind{"broken line", {0.15, 6.0, 9.0}}}) {
    RoadState state{};
    auto section = road_fixture::BidirectionalLayout(0);
    for (auto& boundary : section.boundaries)
      if (boundary.role == BoundaryRole::kLaneDivider)
        boundary.marking = AutoMarkingPolicy{true, MarkingRole::kCenterLine, builtin_marking_styles::kWhiteSolid,
                                             MarkingPlacement::kCenter, line.paint};
    const auto added = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), road_fixture::AddLayout(state, section)});
    ROAD_TEST_EXPECT(added.ok, line.name + ": " + added.error);
    const auto& derived = state.derived();
    const auto* part = derived.marking_meshes.of({city::road::PartOwner::Kind::kSegment, added.value});
    ROAD_TEST_EXPECT(part != nullptr, line.name + ": the road has no lines");
    const double whole = area(*part);
    const auto centre = std::ranges::find(derived.markings, MarkingRole::kCenterLine, &city::road::DerivedMarking::role);
    const auto painted = painted_line(*centre);
    ROAD_TEST_EXPECT(painted.has_value() && !painted->along.empty(), line.name + ": nothing is painted");
    const auto [from, to] = painted->along[painted->along.size() / 2];
    const Vec3d start = centre->points.front();
    const double ahead = centre->points.back().x > start.x ? 1.0 : -1.0;
    const Vec3d on{start.x + ahead * (from + to) * 0.5, start.y, start.z};

    const auto broken = [&](std::vector<RoundThing> things) {
      return city::road::BreakLinesAround(derived, std::move(things));
    };
    const RoundThing pole{on, 0.19};
    ROAD_TEST_EXPECT(touches({part->begin(), part->end()}, pole, 0.19) || line.name == "two lines",
                     line.name + ": the line does not pass under the pole to begin with");
    const auto cut = broken({pole});
    ROAD_TEST_EXPECT(cut.ok && cut.value.size() == 1, line.name + ": the line under a pole goes on");
    ROAD_TEST_EXPECT(cut.value.front().owner == part->key, line.name + ": the lines of another part are broken");
    ROAD_TEST_EXPECT(!touches(cut.value.front().meshes, pole, 0.28), line.name + ": paint is left at the pole");
    const double strips = line.paint.pair_gap_m > 0.0 ? 2.0 : 1.0;
    const double gone = whole - area(cut.value.front().meshes);
    ROAD_TEST_EXPECT(gone > 0.15 * strips * 0.5 && gone < 0.15 * strips * 1.1,
                     line.name + ": " + std::to_string(gone) + " m2 of paint went for one pole");

    ROAD_TEST_EXPECT(broken({}).value.empty(), line.name + ": lines are broken by nothing");
    ROAD_TEST_EXPECT(broken({{{on.x, on.y + 0.7, on.z}, 0.19}}).value.empty(), line.name + ": a pole beside the line breaks it");
    ROAD_TEST_EXPECT(broken({{{on.x, on.y, on.z + 5.0}, 0.19}}).value.empty(), line.name + ": a thing above the road breaks its line");
    const auto two = broken({{{on.x + 0.42, on.y, on.z}, 0.19}, {{on.x - 0.42, on.y, on.z}, 0.19}});
    ROAD_TEST_EXPECT(two.ok && two.value.size() == 1 && !touches(two.value.front().meshes, pole, 0.4),
                     line.name + ": a scrap of paint is left between two poles");
    ROAD_TEST_EXPECT(area(*part) == whole, line.name + ": the road itself changed");
  }

  // The bend of a line round a corner belongs to the junction.
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section});
  const auto side = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
      MakePath({MakeLine({40.0, 0.0}, {40.0, 40.0})}), section, base.value, 40.0});
  ROAD_TEST_EXPECT(base.ok && side.ok, side.error);
  for (const auto& part : state.derived().markings.parts()) {
    if (part.key.kind != city::road::PartOwner::Kind::kConnection) continue;
    const auto bend = std::ranges::find(part, MarkingRole::kCarriagewayEdge, &city::road::DerivedMarking::role);
    if (bend == part.end()) continue;
    const auto cut = city::road::BreakLinesAround(state.derived(), {{bend->points[bend->points.size() / 2], 0.19}});
    ROAD_TEST_EXPECT(cut.ok && cut.value.size() == 1 && cut.value.front().owner == part.key,
                     "the line round a corner goes on under a pole");
    return true;
  }
  failure = "no line goes round the corner";
  return false;
}

bool paving_is_closed_round_what_stands_in_it(std::string& failure) {
  using city::road::SetThrough;
  using city::road::WearKind;
  RoadState state{};
  auto layout = road_fixture::BidirectionalLayout(0);
  const auto section = road_fixture::AddLayout(state, layout);
  const auto road = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section});
  ROAD_TEST_EXPECT(road.ok, road.error);
  const auto* segment = city::road::FindDerivedSegment(state.derived(), road.value);
  const auto& across = segment->sections.front().boundaries;
  const auto closed = [&](double x, double y, double z = 0.0) {
    return city::road::PatchesAround(state.derived(), road.value, {SetThrough{{{x, y, z}, 0.17}, 0.2, 0.3, 0.7}});
  };
  const auto width = [](const city::road::WearMesh& mesh) { return mesh.marks.empty() ? 0.0 : mesh.marks.front().width_m; };

  const auto middle = closed(40.0, 0.5);
  ROAD_TEST_EXPECT(middle.ok && middle.value.marks.size() == 1, "nothing is closed round a pole on the asphalt");
  const auto& mark = middle.value.marks.front();
  ROAD_TEST_EXPECT(mark.kind == WearKind::kRefilled && std::abs(mark.length_m - 0.74) < 1e-6 && std::abs(mark.width_m - 0.74) < 1e-6 &&
                       mark.share == 0.3 && mark.strength == 0.7 && middle.value.owner_segment_id == road.value,
                   "the square is " + std::to_string(mark.length_m) + " by " + std::to_string(mark.width_m) + " m");
  for (const auto& vertex : middle.value.vertices)
    ROAD_TEST_EXPECT(std::abs(vertex.x - 40.0) < 0.3701 && std::abs(vertex.y - 0.5) < 0.3701 && std::abs(vertex.z) < 0.1,
                     "the square is not round the pole");

  // Asphalt ends where the boundaries of its faces do.
  double left_m = 0.0;
  for (std::size_t index = 0; index + 1 < across.size(); ++index)
    if (segment->sections.front().surface_styles[index] ==
        city::road::RenderStyleFromSurface(city::road::builtin_surface_styles::kAsphalt))
      left_m = std::max(left_m, across[index + 1].lateral_m);
  const auto edge = closed(40.0, left_m - 0.1);
  ROAD_TEST_EXPECT(edge.ok && std::abs(width(edge.value) - 0.47) < 1e-6, "asphalt is laid beyond its edge");
  const auto beside = closed(40.0, left_m + 0.02);
  ROAD_TEST_EXPECT(beside.ok && !beside.value.marks.empty() && beside.value.marks.front().kind == WearKind::kRefilled &&
                       std::abs(width(beside.value) - 0.35) < 1e-6,
                   "the asphalt beside a pole at its edge stays whole");
  const double outer_m = across.back().lateral_m;
  ROAD_TEST_EXPECT(outer_m > left_m + 1.0, "the road has no footway to try");
  const auto footway = closed(40.0, outer_m - 0.5);
  ROAD_TEST_EXPECT(footway.ok && footway.value.marks.size() == 1 && footway.value.marks.front().kind == WearKind::kMortared,
                   "a footway is not closed with mortar");
  ROAD_TEST_EXPECT(closed(40.0, outer_m + 1.0).value.marks.empty(), "a plot is paved");
  ROAD_TEST_EXPECT(closed(40.0, 0.5, 5.0).value.marks.empty(), "the road under a bridge is closed round its pole");
  ROAD_TEST_EXPECT(closed(-3.0, 0.5).value.marks.empty(), "the end of a road is closed round a pole beyond it");
  ROAD_TEST_EXPECT(!city::road::PatchesAround(state.derived(), road.value + 1000, {}).ok, "a road that is not there is paved");
  return true;
}

bool broken_lines_of_a_road_keep_one_rhythm(std::string& failure) {
  for (const bool drawn_back : {false, true}) {
    RoadState state{};
    auto section = road_fixture::ExtraLaneLayout(0);
    for (auto& boundary : section.boundaries) {
      if (boundary.role == city::road::BoundaryRole::kLaneDivider)
        boundary.marking = {true, MarkingRole::kLaneSeparator, builtin_marking_styles::kWhiteDashed,
                                 MarkingPlacement::kCenter, {0.15, 6.0, 9.0}};
    }
    const auto main = road_fixture::AddLayout(state, section);
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({drawn_back ? MakeBezier({200.0, 40.0}, {140.0, 40.0}, {70.0, 0.0}, {0.0, 0.0})
                             : MakeBezier({0.0, 0.0}, {70.0, 0.0}, {140.0, 40.0}, {200.0, 40.0})}), main});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const Vec2d meets = city::road::EvaluatePath(*city::road::FindCanonicalAlignment(state.derived(), base.value), 103.0).value;
    const auto side = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
        MakePath({MakeLine(meets, {meets.x - 10.0, meets.y + 70.0})}), main, base.value, 103.0});
    ROAD_TEST_EXPECT(side.ok, side.error);
    city::road::AddLaneRequest widened{};
    widened.corridor_id = city::road::FindCorridorForSegment(state.graph(), base.value)->id;
    widened.direction = city::road::LaneTravelDirection::kAlongSegment;
    widened.side = city::road::RoadSide::kLeft;
    widened.lane_width_m = 3.0;
    ROAD_TEST_EXPECT(SetAddLaneRange(state, widened, 20.0, 60.0), "the range of the new lane was not found");
    const auto lane = state.AddLane(widened);
    ROAD_TEST_EXPECT(lane.ok, lane.error);

    struct Line {
      const city::road::DerivedMarking* marking;
      std::vector<double> middles;
    };
    std::map<city::road::RoadSegmentId, std::vector<Line>> lines{};
    for (const auto& marking : state.derived().markings) {
      if (marking.paint.dash_m == 0.0 || marking.along_m.empty()) continue;
      const auto painted = painted_line(marking);
      ROAD_TEST_EXPECT(painted.has_value(), "a broken line was not painted");
      Line line{&marking, {}};
      const double run_m = marking.along_m.back() - marking.along_m.front();
      for (const auto& [from, to] : painted->along)
        line.middles.push_back(marking.along_m.front() + (from + to) * 0.5 * run_m / painted->length_m);
      lines[marking.owner.segment_id].push_back(std::move(line));
    }
    std::size_t compared = 0;
    bool one_begins_later = false;
    for (const auto& [segment, beside] : lines) {
      for (const Line& one : beside) {
        for (const Line& other : beside) {
          if (&one == &other || one.marking->paint != other.marking->paint) continue;
          one_begins_later = one_begins_later ||
                             one.marking->along_m.front() > other.marking->along_m.front() + 1.0;
          // A dash cut by the end of its line is shorter, so its middle is elsewhere.
          const double room_m = one.marking->paint.dash_m + 1.0;
          const double from_m = std::max(one.marking->along_m.front(), other.marking->along_m.front()) + room_m;
          const double to_m = std::min(one.marking->along_m.back(), other.marking->along_m.back()) - room_m;
          for (const double place : one.middles) {
            if (place < from_m || place > to_m) continue;
            ++compared;
            ROAD_TEST_EXPECT(std::ranges::any_of(other.middles, [place](double at) { return std::abs(at - place) < 0.5; }),
                             "a dash at " + std::to_string(place) + " m has none beside it");
          }
        }
      }
    }
    ROAD_TEST_EXPECT(one_begins_later, "no line begins part way along its road");
    ROAD_TEST_EXPECT(compared >= 6, "only " + std::to_string(compared) + " dashes lie beside another");
  }
  return true;
}

bool a_stop_line_without_a_centre_line_is_as_long_as_a_car_is_wide(std::string& failure) {
  using city::road::LaneBand;
  using city::road::LaneTravelDirection;
  struct Case {
    double width_m = 0.0;
    bool both_ways = true;
    bool keep_left = true;
    // Both lanes on one strip.
    bool shared = false;
  };
  for (const Case& item : {Case{2.4}, Case{3.3}, Case{3.3, true, false}, Case{5.0}, Case{5.0, true, false}, Case{3.3, false},
                           Case{1.6, true, true, true}, Case{2.4, true, true, true}, Case{3.3, true, true, true},
                           Case{3.3, true, false, true}, Case{5.0, true, false, true}, Case{3.3, false, true, true}}) {
    const std::string where = std::to_string(item.width_m) + (item.both_ways ? " both ways" : " one way") +
                              (item.keep_left ? ", keep left" : ", keep right") + (item.shared ? ", one strip: " : ": ");
    auto section = road_fixture::LocalStreetLayout(0, item.width_m);
    const double half_m = 0.5 * item.width_m;
    if (item.shared) {
      const auto strip = section.strips.front().id;
      section.strips.pop_back();
      section.strips.front().width_m = item.width_m;
      section.boundaries.erase(section.boundaries.begin() + 1);
      section.lane_bands = {LaneBand{1000, strip, 0.0, half_m, LaneTravelDirection::kAgainstSegment},
                            LaneBand{1010, strip, half_m, item.width_m, LaneTravelDirection::kAlongSegment}};
    }
    if (!item.keep_left) std::swap(section.lane_bands[0].direction, section.lane_bands[1].direction);
    if (!item.both_ways) section.lane_bands[0].direction = section.lane_bands[1].direction = LaneTravelDirection::kAgainstSegment;
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, section);
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(base.ok, where + base.error);
    // Drawn away from the junction, so what stops comes against the segment.
    const auto branch = state.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {0.0, 60.0})}), layout, base.value, 60.0});
    ROAD_TEST_EXPECT(branch.ok, where + branch.error);
    // Some of these are too narrow to be told to stop unless somebody asks for it.
    ROAD_TEST_EXPECT(state.SetJunctionPriority({state.graph().segments.find(branch.value)->node_a,
                                                city::road::JunctionPriority::kOneRoadPasses}).ok,
                     where + "no road was let pass");
    double edge_m = 0.0;
    for (const auto& boundary : city::road::FindDerivedSegment(state.derived(), branch.value)->sections.front().boundaries) {
      if (boundary.carriageway_side != 0.0) edge_m = std::max(edge_m, std::abs(boundary.lateral_m));
    }
    std::size_t stops = 0;
    for (const auto& marking : state.derived().markings) {
      if (marking.role != MarkingRole::kStopLine) continue;
      ++stops;
      const auto [low, high] = std::minmax(marking.points.front().x, marking.points.back().x);
      const double wanted_m = item.both_ways ? std::min(2.0 * edge_m, std::max(edge_m, 1.8)) : 2.0 * edge_m;
      ROAD_TEST_EXPECT(std::abs(high - low - wanted_m) < 1e-6, where + "the stop line is " + std::to_string(high - low) + " m long, not " +
                                                       std::to_string(wanted_m));
      // Southbound traffic has its left in the east.
      ROAD_TEST_EXPECT(std::abs((item.keep_left ? high : -low) - edge_m) < 1e-6, where + "the stop line starts away from the edge");
    }
    ROAD_TEST_EXPECT(stops == 1, where + std::to_string(stops) + " stop lines");
  }
  return true;
}

bool traffic_on_either_side_stops_on_its_own_half(std::string& failure) {
  using city::road::LaneTravelDirection;
  const std::pair<const char*, city::road::RoadLayoutTemplate> sections[] = {
      {"two lanes", road_fixture::BidirectionalLayout(0)},
      {"two lanes one way and one the other", road_fixture::ExtraLaneLayout(0)},
      {"shoulders", road_fixture::ShoulderedLayout(0)},
      {"median", road_fixture::MedianLayout(0)}};
  for (const auto& [name, keep_left] : sections) {
    for (const bool left : {true, false}) {
      const std::string where = std::string(name) + (left ? ", keep left: " : ", keep right: ");
      auto section = keep_left;
      if (!left) {
        for (auto& lane : section.lane_bands) {
          lane.direction = lane.direction == LaneTravelDirection::kAlongSegment
                               ? LaneTravelDirection::kAgainstSegment
                               : LaneTravelDirection::kAlongSegment;
        }
      }
      // The line between the two directions, which the lanes keep to one side of.
      double divide_m = 0.0;
      double at_m = -section.alignment_offset_from_left_m;
      double last_against_m = 0.0;
      double first_along_m = 0.0;
      bool along_seen = false;
      for (const auto& strip : section.strips) {
        for (const auto& lane : keep_left.lane_bands) {
          if (lane.surface_strip_id != strip.id) continue;
          if (lane.direction == LaneTravelDirection::kAgainstSegment) {
            last_against_m = at_m + strip.width_m;
          } else if (!along_seen) {
            first_along_m = at_m;
            along_seen = true;
          }
        }
        at_m += strip.width_m;
      }
      divide_m = (last_against_m + first_along_m) * 0.5;

      RoadState state{};
      const auto layout = road_fixture::AddLayout(state, section);
      const auto base = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), layout});
      ROAD_TEST_EXPECT(base.ok, where + base.error);
      const auto branch = state.AddSegmentConnectedToSegment(
          city::road::AddSegmentConnectedToSegmentRequest{
              MakePath({MakeLine({0.0, 0.0}, {0.0, 60.0})}), layout, base.value, 60.0});
      ROAD_TEST_EXPECT(branch.ok, where + branch.error);
      std::size_t stops = 0;
      for (const auto& marking : state.derived().markings) {
        if (marking.role != MarkingRole::kStopLine) continue;
        ++stops;
        const Vec3d& from = marking.points.front();
        const Vec3d& to = marking.points.back();
        const Vec2d middle{(from.x + to.x) * 0.5, (from.y + to.y) * 0.5};
        const bool on_base = std::abs(middle.x) > std::abs(middle.y);
        const Vec2d drawn = on_base ? Vec2d{1.0, 0.0} : Vec2d{0.0, 1.0};
        const double outwards = middle.x * drawn.x + middle.y * drawn.y > 0.0 ? -1.0 : 1.0;
        for (const Vec3d& point : {from, to}) {
          const double lateral = drawn.x * point.y - drawn.y * point.x - divide_m;
          const double to_the_left = lateral * outwards;
          ROAD_TEST_EXPECT(left ? to_the_left > -1e-6 : to_the_left < 1e-6,
                           where + "a stop line crosses to the other direction");
        }
      }
      ROAD_TEST_EXPECT(stops > 0, where + "no stop line was painted");
      for (const auto* junction : road_test_view::junctions(state.derived())) {
        for (const auto& approach : junction->approaches) {
          if (!approach.stop_line_distance_m.has_value()) continue;
          const bool on_left = (approach.stop_side == city::road::RoadSide::kLeft) ==
                               (approach.key.endpoint_role == city::road::EndpointRole::kEnd);
          ROAD_TEST_EXPECT(on_left == left, where + "traffic stops beside the wrong edge");
        }
      }
      const auto centres = std::count_if(
          state.derived().markings.begin(), state.derived().markings.end(),
          [](const auto& marking) { return marking.role == MarkingRole::kCenterLine; });
      ROAD_TEST_EXPECT((centres > 0) == (std::string(name) != "median"),
                       where + "the centre line depends on the side of traffic");
    }
  }
  return true;
}

bool lines_saved_without_sizes_open_as_drawn(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(added.ok, added.error);
  SavedRoadGraph graph = state.graph();
  graph.manual_lines.insert(city::road::ManualLineMarking{
      9001, added.value, MakePath({MakeLine({5.0, 0.5}, {20.0, 0.5})}),
      builtin_marking_styles::kWhiteSolid, {0.45}});
  const auto text = city::road::persistence::SaveRoad(graph, kFixtureNextId);
  ROAD_TEST_EXPECT(text.ok, text.error);

  const auto key_of = [](const std::string& row) { return row.substr(0, row.find('=')); };
  const auto without = [&](const std::function<bool(const std::string&)>& dropped) {
    std::istringstream rows(text.value);
    std::string kept{};
    for (std::string row; std::getline(rows, row);) {
      if (!dropped(key_of(row))) kept += row + "\n";
    }
    return kept;
  };
  const auto sizes = [&](const std::string& key) {
    const auto dot = key.rfind('.');
    return key.find(".junction_paint.") != std::string::npos ||
           (dot != std::string::npos &&
            (text.value.find("\n" + key.substr(0, dot) + ".dash_m=") != std::string::npos) &&
            (key.ends_with(".width_m") || key.ends_with(".dash_m") ||
             key.ends_with(".gap_m") || key.ends_with(".pair_gap_m")));
  };
  const auto opened = RoadState::Load(without(sizes));
  ROAD_TEST_EXPECT(opened.ok, "a road saved before line sizes does not open: " + opened.error);
  const auto& section = opened.value.graph().layout_templates.front();
  for (const auto& boundary : section.boundaries) {
    if (!boundary.marking.enabled) continue;
    const double drawn_m = boundary.marking.role == MarkingRole::kCenterLine ? 0.20 : 0.15;
    ROAD_TEST_EXPECT(boundary.marking.paint == city::road::LinePaint{drawn_m},
                     "an old line opened with another size");
  }
  ROAD_TEST_EXPECT(section.junction_paint.stop_line_width_m == 0.16 &&
                       section.junction_paint.stripe_width_m == 0.35,
                   "old junction paint opened with another size");
  ROAD_TEST_EXPECT(opened.value.graph().manual_lines.front().paint ==
                       city::road::LinePaint{0.15},
                   "an old line drawn by hand opened with another size");

  for (const char* part : {".marking.dash_m", ".junction_paint.stripe_gap_m"}) {
    const auto damaged = RoadState::Load(
        without([part](const std::string& key) { return key.ends_with(part); }));
    ROAD_TEST_EXPECT(!damaged.ok, std::string("a size missing on its own was guessed: ") + part);
  }
  return true;
}

bool saved_manual_markings_load_and_draw(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto added = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({100.0, 50.0}, {160.0, 50.0})}), section});
  ROAD_TEST_EXPECT(added.ok, added.error);
  const double rotation = std::acos(-1.0) * 0.5;
  SavedRoadGraph graph = state.graph();
  graph.manual_lines.insert(city::road::ManualLineMarking{
      9001, added.value, MakePath({MakeLine({5.0, 0.5}, {20.0, 0.5})}),
      builtin_marking_styles::kWhiteSolid, {0.15}});
  graph.manual_areas.insert(city::road::ManualAreaMarking{
      9002, added.value, {30.0, 0.0}, rotation, 4.0, 8.0,
      builtin_marking_styles::kCrosswalk});
  for (const double turned : {0.0, 0.3, 1.1, -2.4}) {
    SavedRoadGraph at_an_angle = graph;
    change_row(at_an_angle.manual_areas, 9002, [turned](auto& area) { area.rotation_rad = turned; });
    const auto drawn = load_fixture(at_an_angle);
    ROAD_TEST_EXPECT(drawn.ok, "a manual area at an angle: " + drawn.error);
  }

  const auto archived = city::road::persistence::SaveRoad(graph, kFixtureNextId);
  ROAD_TEST_EXPECT(archived.ok, archived.error);
  const auto loaded = RoadState::Load(archived.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const RoadState& restored = loaded.value;
  ROAD_TEST_EXPECT(restored.graph().manual_lines.size() == 1 &&
                       restored.graph().manual_areas.size() == 1,
                   "manual marking authority did not survive load");
  ROAD_TEST_EXPECT(restored.graph().manual_areas.front().rotation_rad == rotation,
                   "manual area rotation did not survive load");
  const auto round_trip = restored.Save();
  ROAD_TEST_EXPECT(round_trip.ok && round_trip.value == archived.value,
                   "loaded manual markings did not re-save bit-identically");

  const auto manual_path_count = road_test_view::count_marking_lines(restored.derived(), [](const auto& path) {
        return path.owner.kind == city::road::MarkingOwner::Kind::kManual;
      });
  const auto manual_area_count = road_test_view::count_marking_areas(restored.derived(), [](const auto& area) {
        return area.owner.kind == city::road::MarkingOwner::Kind::kManual;
      });
  ROAD_TEST_EXPECT(manual_path_count == 1 && manual_area_count == 1,
                   "loaded manual markings were not resolved");

  const auto manual_lines = road_test_view::marking_lines(restored.derived());
  const auto manual_line_it = std::find_if(
      manual_lines.begin(), manual_lines.end(), [](const auto* path) {
        return path->owner.kind == city::road::MarkingOwner::Kind::kManual &&
               path->style_id == builtin_marking_styles::kWhiteSolid;
      });
  ROAD_TEST_EXPECT(manual_line_it != manual_lines.end(),
                   "loaded manual line was not resolved");
  ROAD_TEST_EXPECT((*manual_line_it)->points.size() >= 2,
                   "loaded manual line is not a drawable path");
  ROAD_TEST_EXPECT(std::abs((*manual_line_it)->points.front().x - 105.0) < 1e-6 &&
                       std::abs((*manual_line_it)->points.front().y - 50.5) < 0.1,
                   "loaded manual line was not transformed from owner-local coordinates");
  ROAD_TEST_EXPECT((*manual_line_it)->points.front().z > 0.02,
                   "loaded manual line does not follow the owner section cross slope");
  const auto area_mesh_it = std::find_if(
      restored.derived().marking_meshes.begin(), restored.derived().marking_meshes.end(),
      [](const auto& mesh) {
        return mesh.style == RenderStyleFromMarking(builtin_marking_styles::kCrosswalk);
      });
  ROAD_TEST_EXPECT(area_mesh_it != restored.derived().marking_meshes.end(),
                   "loaded manual area mesh was not materialized");
  ROAD_TEST_EXPECT(std::abs(area_mesh_it->vertices.front().x - 132.0) < 1e-6 &&
                       std::abs(area_mesh_it->vertices.front().y - 46.0) < 1e-6,
                   "loaded manual area rotation was not transformed from owner-local coordinates");
  ROAD_TEST_EXPECT((*manual_line_it)->style_id != builtin_marking_styles::kCrosswalk,
                   "distinct manual marking styles collapsed to one mesh style");

  SavedRoadGraph no_paint = graph;
  change_row(no_paint.manual_lines, no_paint.manual_lines.front().id,
             [](auto& line) { line.style_id = {}; });
  SavedRoadGraph no_size = graph;
  change_row(no_size.manual_lines, no_size.manual_lines.front().id,
             [](auto& line) { line.paint = {}; });
  for (const SavedRoadGraph& incomplete : {no_paint, no_size}) {
    const auto rejected = city::road::persistence::SaveRoad(incomplete, kFixtureNextId);
    ROAD_TEST_EXPECT(!rejected.ok && rejected.failure_category == CommitFailureCategory::kInvalidInput,
                     "a manual line without paint or size was accepted as authoritative data");
  }
  return true;
}

bool add_lane_preserves_existing_lanes(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto corridor = city::road::FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "LAN3 fixture corridor is missing");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added_lane = state.AddLane(request);
  ROAD_TEST_EXPECT(added_lane.ok, added_lane.error);

  const auto sections = road_test_view::sections(state.derived());
  const auto lateral = [](const city::road::SectionEvaluation& section,
                          city::road::BoundaryId id) -> std::optional<double> {
    const auto found = std::find_if(
        section.boundaries.begin(), section.boundaries.end(),
        [id](const auto& boundary) { return boundary.boundary_id == id; });
    return found == section.boundaries.end()
               ? std::nullopt
               : std::optional<double>(found->lateral_m);
  };
  ROAD_TEST_EXPECT(sections.size() >= 3, "LAN3 transition samples are missing");
  const auto* before = sections.front();
  const auto* after = sections.back();
  for (const city::road::BoundaryId id : {150ULL, 200ULL}) {
    const auto a = lateral(*before, id);
    const auto c = lateral(*after, id);
    ROAD_TEST_EXPECT(a.has_value() && c.has_value(),
                     "LAN3 existing boundary is missing");
    for (const auto* section : sections) {
      const auto current = lateral(*section, id);
      ROAD_TEST_EXPECT(
          current.has_value() && *current == *a,
          "LAN3 moved boundary " + std::to_string(id) + " from " +
              std::to_string(*a) + " to " +
              (current.has_value() ? std::to_string(*current) : "missing") +
              " on segment " + std::to_string(section->segment_id));
    }
  }
  const auto outer_before = lateral(*before, 250);
  const auto outer_after = lateral(*after, 250);
  ROAD_TEST_EXPECT(outer_before && outer_after,
                   "LAN3 shoulder boundary is missing");
  double previous = *outer_before;
  for (const auto* section : sections) {
    const auto current = lateral(*section, 250);
    ROAD_TEST_EXPECT(current.has_value() && *current + 1e-9 >= previous,
                     "LAN3 added lane width is not monotonic");
    previous = *current;
  }
  ROAD_TEST_EXPECT(std::abs((*outer_after - *outer_before) - 3.0) < 1e-6,
                   "LAN3 added lane did not reach its requested width");
  const auto outer_line = std::find_if(
      state.derived().markings.begin(), state.derived().markings.end(),
      [segment](const city::road::DerivedMarking& marking) {
        return marking.owner.kind ==
                   city::road::MarkingOwner::Kind::kRoadSegment &&
               marking.owner.segment_id == segment.value &&
               marking.boundary_id == 250 &&
               marking.role == city::road::MarkingRole::kCarriagewayEdge;
      });
  ROAD_TEST_EXPECT(outer_line != state.derived().markings.end(),
                   "LAN3 removed the existing shoulder edge line");
  ROAD_TEST_EXPECT(!outer_line->points.empty() &&
                       outer_line->points.front().x < 1.0,
                   "LAN3 shoulder edge line does not start before the added lane");
  const auto target_template = std::max_element(
      state.graph().layout_templates.begin(),
      state.graph().layout_templates.end(), [](const auto& a, const auto& b) {
        return a.id < b.id;
      });
  ROAD_TEST_EXPECT(target_template != state.graph().layout_templates.end(),
                   "LAN3 target template is missing");
  const auto added = std::find_if(
      target_template->lane_bands.begin(), target_template->lane_bands.end(),
      [&added_lane](const auto& lane) { return lane.id == added_lane.value; });
  ROAD_TEST_EXPECT(added != target_template->lane_bands.end() &&
                       added->direction ==
                           city::road::LaneTravelDirection::kAlongSegment,
                   "LAN3 added lane lost its identity or direction");
  const auto shoulder = std::find_if(
      target_template->strips.begin(), target_template->strips.end(),
      [](const auto& strip) { return strip.id == 35; });
  ROAD_TEST_EXPECT(shoulder != target_template->strips.end() &&
                       shoulder->function == city::road::StripFunction::kShoulder &&
                       shoulder->width_m == 0.75,
                   "LAN3 changed the existing shoulder width");

  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  request.lane_width_m = 0.0;
  const auto rejected = state.AddLane(request);
  ROAD_TEST_EXPECT(!rejected.ok &&
                       rejected.failure_category == city::road::CommitFailureCategory::kInvalidInput,
                   "LAN3 accepted an invalid lane width");
  const auto after_reject = state.Save();
  ROAD_TEST_EXPECT(after_reject.ok && after_reject.value == saved.value,
                   "LAN3 invalid request mutated authoritative state");
  return true;
}

bool add_lane_stores_one_segment_local_transition(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest segment_request{
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), shouldered};
  segment_request.corner_radius_m = 6.0;
  const auto segment = state.AddSegment(std::move(segment_request));
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor =
      city::road::FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr,
                   "LANE0 fixture corridor is missing");
  const auto source = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = segment.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(source != state.graph().segments.end(),
                   "LANE0 source segment is missing");
  const std::size_t segment_count = state.graph().segments.size();
  const std::size_t section_count = state.graph().layout_templates.size();
  const RoadNodeId segment_end_node = source->node_b;

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  request.transition_start = {segment.value, 0.2};
  request.transition_complete = {segment.value, 0.6};
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, added.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == segment_count,
                   "LANE0 Add Lane split the selected RoadSegment");
  const auto updated = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = segment.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(updated != state.graph().segments.end() &&
                       updated->transition.has_value() &&
                       updated->corner_radius_m == 6.0,
                   "LANE0 segment identity or transition was lost");
  const auto transition = std::find_if(
      state.graph().transitions.begin(), state.graph().transitions.end(),
      [id = *updated->transition](const auto& item) { return item.id == id; });
  ROAD_TEST_EXPECT(
      transition != state.graph().transitions.end() &&
          transition->start.kind == DistanceRefKind::kRatio &&
          transition->start.value == 0.2 &&
          transition->end.kind == DistanceRefKind::kRatio &&
          transition->end.value == 0.6,
      "LANE0 transition did not preserve segment-local t");
  const auto transition_id = transition->id;
  ROAD_TEST_EXPECT(state.graph().layout_templates.size() == section_count + 1,
                   "LANE0 stored an intermediate section template");
  const auto moved = state.MoveNode(
      city::road::MoveNodeRequest{segment_end_node, {150.0, 0.0}});
  ROAD_TEST_EXPECT(moved.ok, moved.error);
  const auto moved_transition = std::find_if(
      state.graph().transitions.begin(), state.graph().transitions.end(),
      [id = transition_id](const auto& item) { return item.id == id; });
  ROAD_TEST_EXPECT(moved_transition != state.graph().transitions.end() &&
                       moved_transition->start.value == 0.2 &&
                       moved_transition->end.value == 0.6,
                   "segment resize rewrote segment-local transition t");
  const auto curved_shape = city::road::SegmentShapeFromPath(MakePath({
      MakeBezier({0.0, 0.0}, {35.0, 30.0}, {110.0, 30.0},
                 {150.0, 0.0})}));
  ROAD_TEST_EXPECT(curved_shape.ok, curved_shape.error);
  const auto edited = state.EditSegmentShape(
      city::road::EditSegmentShapeRequest{segment.value, curved_shape.value});
  ROAD_TEST_EXPECT(edited.ok, edited.error);
  const auto edited_transition = std::find_if(
      state.graph().transitions.begin(), state.graph().transitions.end(),
      [id = transition_id](const auto& item) { return item.id == id; });
  ROAD_TEST_EXPECT(edited_transition != state.graph().transitions.end() &&
                       edited_transition->start.value == 0.2 &&
                       edited_transition->end.value == 0.6,
                   "segment shape editing rewrote segment-local transition t");
  const auto* edited_segment =
      city::road::FindDerivedSegment(state.derived(), segment.value);
  ROAD_TEST_EXPECT(edited_segment != nullptr,
                   "edited transition segment is missing from derived road");
  const auto has_semantic_distance = [edited_segment](double expected) {
    return std::any_of(
        edited_segment->semantic_segment_distances_m.begin(),
        edited_segment->semantic_segment_distances_m.end(),
        [expected](double actual) { return std::abs(actual - expected) < 1e-8; });
  };
  ROAD_TEST_EXPECT(
      has_semantic_distance(edited_segment->length_m * 0.2) &&
          has_semantic_distance(edited_segment->length_m * 0.6),
      "segment shape editing did not re-evaluate transition t on the new curve");
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto loaded_transition = std::find_if(
      loaded.value.graph().transitions.begin(),
      loaded.value.graph().transitions.end(),
      [id = transition_id](const auto& item) { return item.id == id; });
  ROAD_TEST_EXPECT(loaded_transition != loaded.value.graph().transitions.end() &&
                       loaded_transition->start.value == 0.2 &&
                       loaded_transition->end.value == 0.6,
                   "save/load rewrote segment-local transition t");
  return true;
}

bool add_lane_preserves_unrelated_corridor_geometry(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto affected = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), shouldered});
  const auto unrelated = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeBezier({0.0, 80.0}, {30.0, 95.0}, {70.0, 95.0},
                           {100.0, 80.0})}), shouldered});
  ROAD_TEST_EXPECT(affected.ok && unrelated.ok,
                   affected.ok ? unrelated.error : affected.error);
  const auto* corridor =
      FindCorridorForSegment(state.graph(), affected.value);
  const auto affected_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = affected.value](const RoadSegment& item) { return item.id == id; });
  const auto unrelated_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = unrelated.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(corridor != nullptr &&
                       affected_segment != state.graph().segments.end() &&
                       unrelated_segment != state.graph().segments.end(),
                   "locality fixture is incomplete");
  const RoadSegment unrelated_authoritative = *unrelated_segment;
  std::vector<Mesh> unrelated_meshes{};
  for (const Mesh& mesh : state.derived().segment_meshes) {
    if (mesh.owner_segment_id == unrelated.value) unrelated_meshes.push_back(mesh);
  }
  std::vector<city::road::DerivedMarking> unrelated_markings{};
  for (const auto& marking : state.derived().markings) {
    if (marking.owner.kind == MarkingOwner::Kind::kRoadSegment &&
        marking.owner.segment_id == unrelated.value) {
      unrelated_markings.push_back(marking);
    }
  }

  city::road::AddLaneRequest request{
      corridor->id, city::road::LaneTravelDirection::kAlongSegment,
      city::road::RoadSide::kRight, {affected.value, 0.3},
      {affected.value, 0.7}, 3.0};
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto unrelated_after = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = unrelated.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(unrelated_after != state.graph().segments.end() &&
                       unrelated_after->node_a == unrelated_authoritative.node_a &&
                       unrelated_after->node_b == unrelated_authoritative.node_b &&
                       unrelated_after->layout_template ==
                           unrelated_authoritative.layout_template &&
                       unrelated_after->transition == unrelated_authoritative.transition &&
                       unrelated_after->shape.start_handle.x ==
                           unrelated_authoritative.shape.start_handle.x &&
                       unrelated_after->shape.start_handle.y ==
                           unrelated_authoritative.shape.start_handle.y &&
                       unrelated_after->shape.end_handle.x ==
                           unrelated_authoritative.shape.end_handle.x &&
                       unrelated_after->shape.end_handle.y ==
                           unrelated_authoritative.shape.end_handle.y,
                   "ADD LANE changed unrelated authoritative segment data");

  std::vector<Mesh> meshes_after{};
  for (const Mesh& mesh : state.derived().segment_meshes) {
    if (mesh.owner_segment_id == unrelated.value) meshes_after.push_back(mesh);
  }
  ROAD_TEST_EXPECT(meshes_after.size() == unrelated_meshes.size(),
                   "ADD LANE changed unrelated surface mesh count");
  for (std::size_t index = 0; index < unrelated_meshes.size(); ++index) {
    const Mesh& before = unrelated_meshes[index];
    const Mesh& after = meshes_after[index];
    ROAD_TEST_EXPECT(before.style == after.style &&
                         before.indices == after.indices &&
                         before.vertices.size() == after.vertices.size(),
                     "ADD LANE changed unrelated surface mesh structure");
    for (std::size_t vertex = 0; vertex < before.vertices.size(); ++vertex) {
      ROAD_TEST_EXPECT(before.vertices[vertex].x == after.vertices[vertex].x &&
                           before.vertices[vertex].y == after.vertices[vertex].y &&
                           before.vertices[vertex].z == after.vertices[vertex].z,
                       "ADD LANE changed unrelated surface mesh geometry");
    }
  }
  std::vector<city::road::DerivedMarking> markings_after{};
  for (const auto& marking : state.derived().markings) {
    if (marking.owner.kind == MarkingOwner::Kind::kRoadSegment &&
        marking.owner.segment_id == unrelated.value) {
      markings_after.push_back(marking);
    }
  }
  ROAD_TEST_EXPECT(markings_after.size() == unrelated_markings.size(),
                   "ADD LANE changed unrelated marking count");
  for (std::size_t index = 0; index < unrelated_markings.size(); ++index) {
    const auto& before = unrelated_markings[index];
    const auto& after = markings_after[index];
    ROAD_TEST_EXPECT(before.owner == after.owner &&
                         before.boundary_id == after.boundary_id &&
                         before.role == after.role &&
                         before.style_id == after.style_id &&
                         before.paint == after.paint &&
                         before.points.size() == after.points.size(),
                     "ADD LANE changed unrelated marking semantics");
    for (std::size_t point = 0; point < before.points.size(); ++point) {
      ROAD_TEST_EXPECT(before.points[point].x == after.points[point].x &&
                           before.points[point].y == after.points[point].y &&
                           before.points[point].z == after.points[point].z,
                       "ADD LANE changed unrelated marking geometry");
    }
  }
  return true;
}

bool add_lane_continues_to_the_operation_direction_terminal(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), first.value);
  const RoadSegment* first_segment = corridor == nullptr
      ? nullptr
      : &state.graph().segments.front();
  ROAD_TEST_EXPECT(corridor != nullptr && first_segment != nullptr,
                   "explicit endpoint fixture corridor is missing");
  const RoadCorridorId corridor_id = corridor->id;
  const auto second = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, first_segment->node_b,
          MakePath({MakeLine({60.0, 0.0}, {120.0, 0.0})}), section});
  ROAD_TEST_EXPECT(second.ok, second.error);
  const auto second_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = second.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(second_segment != state.graph().segments.end(),
                   "explicit endpoint fixture second segment is missing");
  const RoadNodeId terminal_node = second_segment->node_b;
  const auto third = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, terminal_node,
          MakePath({MakeLine({120.0, 0.0}, {180.0, 0.0})}), section});
  ROAD_TEST_EXPECT(third.ok, third.error);
  const auto branch = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({120.0, 0.0}, {120.0, 60.0})}), section,
          terminal_node});
  ROAD_TEST_EXPECT(branch.ok, branch.error);

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor_id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  request.transition_start = {first.value, 0.25};
  request.transition_complete = {first.value, 0.75};
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto find_by_id = [&state](RoadSegmentId id) {
    return std::find_if(state.graph().segments.begin(),
                        state.graph().segments.end(),
                        [id](const RoadSegment& item) { return item.id == id; });
  };
  const auto updated_first = find_by_id(first.value);
  const auto updated_second = find_by_id(second.value);
  const auto updated_third = find_by_id(third.value);
  ROAD_TEST_EXPECT(updated_first->transition.has_value() &&
                       updated_second->layout_template != 1 &&
                       updated_third->layout_template != 1,
                   "ADD LANE did not continue the completed section to the corridor terminal");
  return true;
}

bool add_lane_rejects_taper_across_segment_boundaries(std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), first.value);
  const auto find_segment_by_id = [&state](RoadSegmentId id) {
    const auto item = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [id](const RoadSegment& segment) { return segment.id == id; });
    return item == state.graph().segments.end() ? nullptr : &*item;
  };
  const RoadSegment* first_segment = find_segment_by_id(first.value);
  ROAD_TEST_EXPECT(corridor != nullptr && first_segment != nullptr,
                   "cross-segment lane fixture is incomplete");
  const RoadCorridorId corridor_id = corridor->id;
  const auto second = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, first_segment->node_b,
          MakePath({MakeLine({60.0, 0.0}, {120.0, 0.0})}), section});
  ROAD_TEST_EXPECT(second.ok, second.error);
  const RoadSegment* second_segment = find_segment_by_id(second.value);
  ROAD_TEST_EXPECT(second_segment != nullptr,
                   "cross-segment lane second segment is missing");
  city::road::AddLaneRequest request{};
  request.corridor_id = corridor_id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  request.transition_start = {first.value, 0.5};
  request.transition_complete = {second.value, 0.5};
  request.lane_width_m = 3.0;
  const auto before = state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(!added.ok &&
                       added.failure_category ==
                           CommitFailureCategory::kNotImplemented &&
                       added.reason_code ==
                           "road_add_lane_taper_crosses_segment_boundary" &&
                       added.error.find("taper must stay within one road segment") !=
                           std::string::npos,
                   "ADD LANE accepted a cross-segment taper");
  const auto after = state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value == before.value,
                   "rejected cross-segment taper mutated authoritative state");
  return true;
}

bool add_lane_conflict_is_specific_and_atomic(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), segment.value);
  const auto source = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [id = segment.value](const RoadSegment& item) { return item.id == id; });
  ROAD_TEST_EXPECT(corridor != nullptr && source != state.graph().segments.end(),
                   "conflict fixture is incomplete");
  city::road::AddLaneRequest request{
      corridor->id, city::road::LaneTravelDirection::kAlongSegment,
      city::road::RoadSide::kRight, {segment.value, 0.2},
      {segment.value, 0.6}, 3.0};
  const auto first = state.AddLane(request);
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto before = state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto rejected = state.AddLane(request);
  ROAD_TEST_EXPECT(!rejected.ok &&
                       rejected.failure_category ==
                           CommitFailureCategory::kInvalidInput &&
                       rejected.reason_code ==
                           "road_add_lane_transition_conflict" &&
                       rejected.error.find("already has a section transition") !=
                           std::string::npos,
                   "overlapping transition did not return a specific input error");
  const auto after = state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value == before.value,
                   "rejected overlapping transition mutated state");
  return true;
}

bool transitioning_segment_split_respects_transition_bounds(std::string& failure) {
  const auto make_state = [](double split_distance, bool expect_success,
                             bool expect_transition_on_second,
                             std::string& error) {
    RoadState state{};
    const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), shouldered});
    if (!segment.ok) { error = segment.error; return false; }
    const auto* corridor = FindCorridorForSegment(state.graph(), segment.value);
    const auto source = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [id = segment.value](const RoadSegment& item) { return item.id == id; });
    if (corridor == nullptr || source == state.graph().segments.end()) {
      error = "split fixture is incomplete";
      return false;
    }
    city::road::AddLaneRequest request{
        corridor->id, city::road::LaneTravelDirection::kAlongSegment,
        city::road::RoadSide::kRight, {segment.value, 0.2},
        {segment.value, 0.6}, 3.0};
    const auto added = state.AddLane(request);
    if (!added.ok) { error = added.error; return false; }
    const auto before = state.Save();
    const auto split = state.SplitSegmentAtDistance({segment.value, split_distance});
    if (split.ok != expect_success) {
      error = split.ok ? "split unexpectedly succeeded" : split.error;
      return false;
    }
    if (!expect_success) {
      const auto after = state.Save();
      if (!before.ok || !after.ok || before.value != after.value ||
          split.error.find("inside its section transition") == std::string::npos) {
        error = "inside-transition split was not specific and atomic";
        return false;
      }
      return true;
    }
    const auto first = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [id = segment.value](const RoadSegment& item) { return item.id == id; });
    const auto second = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [id = split.value](const RoadSegment& item) { return item.id == id; });
    if (first == state.graph().segments.end() ||
        second == state.graph().segments.end() ||
        first->transition.has_value() == expect_transition_on_second ||
        second->transition.has_value() != expect_transition_on_second) {
      error = "transition was assigned to the wrong split segment";
      return false;
    }
    const city::road::RoadLayoutTransitionId transition_id =
        expect_transition_on_second ? *second->transition
                                    : *first->transition;
    const auto transition = std::find_if(
        state.graph().transitions.begin(), state.graph().transitions.end(),
        [transition_id](const auto& item) { return item.id == transition_id; });
    if (transition == state.graph().transitions.end() ||
        transition->start.kind != DistanceRefKind::kRatio ||
        transition->end.kind != DistanceRefKind::kRatio) {
      error = "split transition lost ratio authority";
      return false;
    }
    const double expected_start = expect_transition_on_second
        ? (0.2 - 0.1) / 0.9 : 0.2 / 0.8;
    const double expected_end = expect_transition_on_second
        ? (0.6 - 0.1) / 0.9 : 0.6 / 0.8;
    if (std::abs(transition->start.value - expected_start) > 1e-9 ||
        std::abs(transition->end.value - expected_end) > 1e-9) {
      error = "split transition t was not re-normalized";
      return false;
    }
    return true;
  };
  ROAD_TEST_EXPECT(make_state(10.0, true, true, failure), failure);
  ROAD_TEST_EXPECT(make_state(80.0, true, false, failure), failure);
  ROAD_TEST_EXPECT(make_state(40.0, false, false, failure), failure);
  return true;
}

bool segment_split_remaps_saved_lane_topology(std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest first_request{
      MakePath({MakeLine({0.0, 0.0}, {20.0, 0.0})}), section};
  first_request.corner_radius_m = 7.0;
  const auto first = state.AddSegment(first_request);
  ROAD_TEST_EXPECT(first.ok, first.error);
  const RoadCorridorId corridor = state.graph().corridors.front().id;
  const RoadNodeId endpoint = state.graph().segments.front().node_b;
  const auto second = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor, endpoint,
          MakePath({MakeLine({20.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(second.ok, second.error);
  SavedRoadGraph seeded = state.graph();
  seeded.lane_connections.insert(city::road::LaneConnection{
      9001, {first.value, 1010, EndpointRole::kEnd},
      {second.value, 1010, EndpointRole::kStart},
      city::road::LaneConnectionKind::kContinuation});
  seeded.boundary_continuations.insert(city::road::BoundaryContinuation{
      9002, {first.value, 200, EndpointRole::kEnd},
      {second.value, 200, EndpointRole::kStart},
      city::road::BoundaryContinuationKind::kContinuation});
  const auto loaded = load_fixture(seeded);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  RoadState split_state = loaded.value;
  const auto split = split_state.SplitSegmentAtDistance({first.value, 10.0});
  ROAD_TEST_EXPECT(split.ok, split.error);
  const auto end_side = std::find_if(
      split_state.graph().segments.begin(), split_state.graph().segments.end(),
      [id = split.value](const RoadSegment& segment) {
        return segment.id == id;
      });
  ROAD_TEST_EXPECT(end_side != split_state.graph().segments.end(),
                   "split endpoint segment is missing");
  ROAD_TEST_EXPECT(std::abs(end_side->corner_radius_m - 7.0) < 1e-9,
                   "split endpoint segment did not inherit corner radius");
  ROAD_TEST_EXPECT(split_state.graph().lane_connections.size() == 1 &&
                       split_state.graph().lane_connections.front().source.segment_id ==
                           split.value &&
                       split_state.graph().lane_connections.front().source.endpoint_role ==
                           EndpointRole::kEnd &&
                       split_state.graph().lane_connections.front().target.segment_id ==
                           second.value,
                   "split did not remap saved lane topology to the end-side segment");
  ROAD_TEST_EXPECT(
      split_state.graph().boundary_continuations.size() == 1 &&
          split_state.graph().boundary_continuations.front().source.segment_id ==
              split.value &&
          split_state.graph().boundary_continuations.front().source.endpoint_role ==
              EndpointRole::kEnd &&
          split_state.graph().boundary_continuations.front().target.segment_id ==
              second.value,
      "split did not remap saved boundary topology to the end-side segment");

  RoadState delete_state = loaded.value;
  const auto before = delete_state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto deleted = delete_state.DeleteSegment({first.value});
  ROAD_TEST_EXPECT(deleted.ok, deleted.error);
  ROAD_TEST_EXPECT(delete_state.graph().lane_connections.empty() &&
                       delete_state.graph().boundary_continuations.empty(),
                   "segment delete left saved lane or boundary topology orphaned");
  const auto saved = delete_state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  return true;
}

bool add_lane_position_rejections_are_specific_and_atomic(std::string& failure) {
  RoadState state{};
  const auto section =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto selected = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
  const auto other = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 20.0}, {60.0, 20.0})}), section});
  ROAD_TEST_EXPECT(selected.ok && other.ok, "ADD LANE position fixture failed");
  const auto* corridor = FindCorridorForSegment(state.graph(), selected.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "selected ADD LANE corridor is missing");
  city::road::AddLaneRequest request{
      corridor->id, city::road::LaneTravelDirection::kAlongSegment,
      city::road::RoadSide::kRight, {selected.value, 0.25},
      {selected.value, 0.25}, 3.0};
  const auto before = state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto identical = state.AddLane(request);
  ROAD_TEST_EXPECT(!identical.ok &&
                       identical.reason_code ==
                           "road_add_lane_positions_identical",
                   "identical ADD LANE positions lacked the Core reason");
  request.transition_complete = {other.value, 0.5};
  const auto outside = state.AddLane(request);
  ROAD_TEST_EXPECT(!outside.ok &&
                       outside.reason_code ==
                           "road_add_lane_position_not_on_selected_corridor",
                   "outside-corridor ADD LANE position lacked the Core reason");
  const auto after = state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value == before.value,
                   "rejected ADD LANE positions mutated authoritative state");
  return true;
}

struct SplitSemanticsFixture {
  RoadState state{};
  RoadSegmentId source_id = 0;
  RoadNodeId old_end_node_id = 0;
  RoadNodeId connector_target_node_id = 0;
  double elevation_at_split_m = 0.0;
};

city::road::Result<SplitSemanticsFixture> make_split_semantics_fixture(
    bool create_connector_target_first, bool crossing_owner = false) {
  RoadState authored{};
  const auto section = road_fixture::AddLayout(
      authored, road_fixture::BidirectionalLayout(0));
  if (section == 0) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics fixture layout is missing");
  }
  city::road::Result<RoadSegmentId> connector_target{};
  if (create_connector_target_first) {
    connector_target = authored.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({40.0, 50.0}, {80.0, 50.0})}), section});
  }
  city::road::AddSegmentRequest source_request{
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), section};
  source_request.start_elevation_m = 3.0;
  source_request.end_elevation_m = 13.0;
  source_request.corner_radius_m = 7.0;
  const auto source = authored.AddSegment(source_request);
  if (!source.ok) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        source.failure_category, source.error);
  }
  if (!create_connector_target_first) {
    connector_target = authored.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({40.0, 50.0}, {80.0, 50.0})}), section});
  }
  if (!connector_target.ok) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        connector_target.failure_category, connector_target.error);
  }
  const auto source_segment_it = std::find_if(
      authored.graph().segments.begin(), authored.graph().segments.end(),
      [id = source.value](const RoadSegment& item) { return item.id == id; });
  const RoadSegment* source_segment =
      source_segment_it == authored.graph().segments.end()
          ? nullptr
          : &*source_segment_it;
  const auto* source_corridor =
      FindCorridorForSegment(authored.graph(), source.value);
  if (source_segment == nullptr || source_corridor == nullptr) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics fixture source is incomplete");
  }
  const RoadNodeId old_end_node_id = source_segment->node_b;
  const RoadCorridorId corridor_id = source_corridor->id;
  const auto tail = authored.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, old_end_node_id,
          MakePath({MakeLine({100.0, 0.0}, {140.0, 0.0})}), section});
  if (!tail.ok) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        tail.failure_category, tail.error);
  }
  const auto old_end_branch = authored.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({100.0, 0.0}, {100.0, 40.0})}), section,
          old_end_node_id});
  if (!old_end_branch.ok) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        old_end_branch.failure_category, old_end_branch.error);
  }
  const auto connector_segment_it = std::find_if(
      authored.graph().segments.begin(), authored.graph().segments.end(),
      [id = connector_target.value](const RoadSegment& item) {
        return item.id == id;
      });
  const RoadSegment* connector_segment =
      connector_segment_it == authored.graph().segments.end()
          ? nullptr
          : &*connector_segment_it;
  if (connector_segment == nullptr) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics connector target is missing");
  }

  SavedRoadGraph graph = authored.graph();
  if (!change_row(graph.corridors, corridor_id, [&](auto& corridor) {
        corridor.segments = {{tail.value, true}, {source.value, true}};
      })) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics corridor is missing");
  }
  graph.manual_lines.insert(city::road::ManualLineMarking{
      9001, source.value,
      MakePath({MakeLine(crossing_owner ? Vec2d{35.0, 0.4}
                                         : Vec2d{5.0, 0.4},
                         crossing_owner ? Vec2d{45.0, 0.4}
                                         : Vec2d{15.0, 0.4})}),
      builtin_marking_styles::kWhiteSolid, {0.15}});
  graph.manual_lines.insert(city::road::ManualLineMarking{
      9002, source.value, MakePath({MakeLine({60.0, 0.6}, {70.0, 0.6})}),
      builtin_marking_styles::kWhiteSolid, {0.15}});
  graph.manual_areas.insert(city::road::ManualAreaMarking{
      9003, source.value, {20.0, 0.0}, 0.0, 2.0, 5.0,
      builtin_marking_styles::kCrosswalk});
  graph.manual_areas.insert(city::road::ManualAreaMarking{
      9004, source.value, crossing_owner ? Vec2d{38.0, 0.0}
                                          : Vec2d{75.0, 0.0},
      0.0, 2.0, 5.0, builtin_marking_styles::kCrosswalk});
  graph.auto_marking_overrides.insert(city::road::AutoMarkingOverride{
      AutoMarkingKey{
          MarkingOwner{MarkingOwner::Kind::kRoadSegment, source.value, 0, 0},
          MarkingRole::kCenterLine,
          MarkingTrackKey{source.value, 200, MarkingRole::kCenterLine},
          std::nullopt},
      true});
  graph.approach_geometry_overrides.insert(
      city::road::ApproachGeometryOverride{
          {old_end_node_id, source.value, EndpointRole::kEnd},
          city::road::ManualDoubleOverride{true, 1.0}, {}});
  graph.lane_connections.insert(city::road::LaneConnection{
      9005, {source.value, 1010, EndpointRole::kEnd},
      {tail.value, 1010, EndpointRole::kStart},
      city::road::LaneConnectionKind::kContinuation});
  graph.boundary_continuations.insert(city::road::BoundaryContinuation{
      9006, {source.value, 200, EndpointRole::kEnd},
      {tail.value, 200, EndpointRole::kStart},
      city::road::BoundaryContinuationKind::kContinuation});
  graph.junction_marking_overrides.insert(JunctionMarkingOverride{
      9007, old_end_node_id,
      {{old_end_node_id, source.value, EndpointRole::kEnd}, 200,
       MarkingRole::kCenterLine},
      JunctionMarkingAction::kConnectToApproach,
      JunctionMarkingEndpoint{
          {old_end_node_id, tail.value, EndpointRole::kStart}, 200,
          MarkingRole::kCenterLine}});

  const auto loaded = load_fixture(graph);
  if (!loaded.ok) {
    return city::road::Result<SplitSemanticsFixture>::Fail(
        loaded.failure_category, loaded.error);
  }
  return city::road::Result<SplitSemanticsFixture>::Ok(
      SplitSemanticsFixture{loaded.value, source.value, old_end_node_id,
                            connector_segment->node_a,
                            EvaluateElevation(*FindDerivedSegment(
                                                  loaded.value.derived(),
                                                  source.value),
                                              40.0)});
}

city::road::Result<std::string> normalized_split_semantics(
    const SplitSemanticsFixture& fixture) {
  const SavedRoadGraph& graph = fixture.state.graph();
  const auto first_it = std::find_if(
      graph.segments.begin(), graph.segments.end(),
      [id = fixture.source_id](const RoadSegment& item) {
        return item.id == id;
      });
  const RoadSegment* first =
      first_it == graph.segments.end() ? nullptr : &*first_it;
  if (first == nullptr) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics retained segment is missing");
  }
  const auto second = std::find_if(
      graph.segments.begin(), graph.segments.end(), [&](const RoadSegment& item) {
        return item.id != fixture.source_id &&
               item.node_b == fixture.old_end_node_id;
      });
  if (second == graph.segments.end() || first->node_b != second->node_a) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics end-side segment is missing");
  }
  const auto split_node = std::find_if(
      graph.nodes.begin(), graph.nodes.end(),
      [id = first->node_b](const auto& item) { return item.id == id; });
  const Path* second_path =
      FindCanonicalAlignment(fixture.state.derived(), second->id);
  const RoadCorridor* corridor =
      FindCorridorForSegment(graph, fixture.source_id);
  if (split_node == graph.nodes.end() || second_path == nullptr ||
      corridor == nullptr) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics derived state is incomplete");
  }
  if (std::abs(split_node->position.x - 40.0) > 1e-6 ||
      std::abs(split_node->position.y) > 1e-9 ||
      std::abs(split_node->elevation_m - fixture.elevation_at_split_m) > 1e-9 ||
      std::abs(second_path->spans.front().p0.x - 40.0) > 1e-6 ||
      std::abs(second_path->spans.front().p0.y) > 1e-9 ||
      std::abs(second_path->spans.back().p3.x - 100.0) > 1e-9 ||
      std::abs(second_path->spans.back().p3.y) > 1e-9) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "split semantics position, elevation, or second alignment drifted");
  }
  const auto segment_label = [&](RoadSegmentId id) {
    if (id == fixture.source_id) return std::string{"first"};
    if (id == second->id) return std::string{"second"};
    return std::string{"other"};
  };
  std::ostringstream out;
  out << std::setprecision(17) << "split=" << split_node->position.x << ','
      << split_node->position.y << ',' << split_node->elevation_m
      << ";second_path=" << second_path->spans.front().p0.x << ','
      << second_path->spans.front().p0.y << '>'
      << second_path->spans.back().p3.x << ','
      << second_path->spans.back().p3.y << ";layout=" << first->layout_template << ','
      << second->layout_template << ";radius=" << first->corner_radius_m << ','
      << second->corner_radius_m << ";corridor=";
  for (const auto& ref : corridor->segments) {
    out << segment_label(ref.segment_id) << ':' << ref.reversed << ',';
  }
  out << ";manual_lines=";
  for (const auto& marking : graph.manual_lines) {
    if (marking.id == 9001 || marking.id == 9002) {
      out << marking.id << ':' << segment_label(marking.owner_segment_id)
          << ':' << marking.path.spans.front().p0.x << ',';
    }
  }
  out << ";manual_areas=";
  for (const auto& marking : graph.manual_areas) {
    if (marking.id == 9003 || marking.id == 9004) {
      out << marking.id << ':' << segment_label(marking.owner_segment_id)
          << ':' << marking.frame_origin.x << ',';
    }
  }
  out << ";approach=";
  for (const auto& value : graph.approach_geometry_overrides) {
    if (value.key.node_id == fixture.old_end_node_id) {
      out << segment_label(value.key.segment_id) << ':'
          << static_cast<int>(value.key.endpoint_role) << ',';
    }
  }
  out << ";auto=";
  for (const auto& value : graph.auto_marking_overrides) {
    if (value.key.owner.kind == MarkingOwner::Kind::kRoadSegment &&
        (value.key.owner.segment_id == fixture.source_id ||
         value.key.owner.segment_id == second->id)) {
      out << segment_label(value.key.owner.segment_id) << ':'
          << segment_label(value.key.track->segment_id) << ',';
    }
  }
  out << ";junction=";
  for (const auto& value : graph.junction_marking_overrides) {
    if (value.id == 9007) {
      out << segment_label(value.source.approach.segment_id) << ':'
          << (value.target.has_value()
                  ? segment_label(value.target->approach.segment_id)
                  : "none");
    }
  }
  out << ";lane=";
  for (const auto& value : graph.lane_connections) {
    if (value.id == 9005) {
      out << segment_label(value.source.segment_id) << ':'
          << static_cast<int>(value.source.endpoint_role) << ">"
          << segment_label(value.target.segment_id) << ':'
          << static_cast<int>(value.target.endpoint_role);
    }
  }
  out << ";boundary=";
  for (const auto& value : graph.boundary_continuations) {
    if (value.id == 9006) {
      out << segment_label(value.source.segment_id) << ':'
          << static_cast<int>(value.source.endpoint_role) << ">"
          << segment_label(value.target.segment_id) << ':'
          << static_cast<int>(value.target.endpoint_role);
    }
  }
  return city::road::Result<std::string>::Ok(out.str());
}

bool split_public_operations_share_normalized_semantics(std::string& failure) {
  const auto run = [](int operation, bool target_first) {
    auto fixture = make_split_semantics_fixture(target_first);
    if (!fixture.ok) {
      return city::road::Result<std::string>::Fail(
          fixture.failure_category, fixture.error);
    }
    city::road::Result<RoadSegmentId> result{};
    if (operation == 0) {
      result = fixture.value.state.SplitSegmentAtDistance(
          {fixture.value.source_id, 40.0});
    } else if (operation == 1) {
      result = fixture.value.state.AddSegmentConnectedToSegment(
          city::road::AddSegmentConnectedToSegmentRequest{
              MakePath({MakeLine({40.0, 0.0}, {40.0, -50.0})}),
              fixture.value.state.graph().layout_templates.front().id,
              fixture.value.source_id, 40.0});
    } else {
      result = fixture.value.state.AddSegmentBetween(
          city::road::AddSegmentBetweenRequest{
              MakePath({MakeLine({40.0, 0.0}, {40.0, 50.0})}),
              fixture.value.state.graph().layout_templates.front().id,
              {0, fixture.value.source_id, 40.0},
              {fixture.value.connector_target_node_id, 0, 0.0}});
    }
    if (!result.ok) {
      return city::road::Result<std::string>::Fail(
          result.failure_category, result.error);
    }
    return normalized_split_semantics(fixture.value);
  };

  const auto direct = run(0, false);
  const auto branch = run(1, false);
  const auto between = run(2, false);
  const auto reordered = run(0, true);
  ROAD_TEST_EXPECT(direct.ok, direct.error);
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(between.ok, between.error);
  ROAD_TEST_EXPECT(reordered.ok, reordered.error);
  ROAD_TEST_EXPECT(direct.value == branch.value &&
                       direct.value == between.value,
                   "public operations drifted in normalized split semantics\n" +
                       direct.value + "\n" + branch.value + "\n" +
                       between.value);
  ROAD_TEST_EXPECT(direct.value == reordered.value,
                   "split semantics depend on creation order or source IDs\n" +
                       direct.value + "\n" + reordered.value);
  const std::array<std::string_view, 11> required{
      "layout=1,1", "radius=7,7",
      "corridor=other:1,second:1,first:1", "9001:first:5",
      "9002:second:20", "9003:first:20", "9004:second:35",
      "approach=second:1", "auto=first:first,second:second",
      "junction=second:other", "lane=second:1>other:0;boundary=second:1>other:0"};
  for (const std::string_view expected : required) {
    ROAD_TEST_EXPECT(direct.value.find(expected) != std::string::npos,
                     "normalized split snapshot is missing " +
                         std::string(expected) + "\n" + direct.value);
  }
  return true;
}

bool split_crossing_owners_are_rejected_atomically(std::string& failure) {
  for (int operation = 0; operation != 3; ++operation) {
    auto fixture = make_split_semantics_fixture(false, true);
    ROAD_TEST_EXPECT(fixture.ok, fixture.error);
    const auto before = fixture.value.state.Save();
    ROAD_TEST_EXPECT(before.ok, before.error);
    city::road::Result<RoadSegmentId> result{};
    if (operation == 0) {
      result = fixture.value.state.SplitSegmentAtDistance(
          {fixture.value.source_id, 40.0});
    } else if (operation == 1) {
      result = fixture.value.state.AddSegmentConnectedToSegment(
          {MakePath({MakeLine({40.0, 0.0}, {40.0, -50.0})}),
           fixture.value.state.graph().layout_templates.front().id,
           fixture.value.source_id, 40.0});
    } else {
      result = fixture.value.state.AddSegmentBetween(
          {MakePath({MakeLine({40.0, 0.0}, {40.0, 50.0})}),
           fixture.value.state.graph().layout_templates.front().id,
           {0, fixture.value.source_id, 40.0},
           {fixture.value.connector_target_node_id, 0, 0.0}});
    }
    ROAD_TEST_EXPECT(!result.ok &&
                         result.failure_category ==
                             CommitFailureCategory::kNotImplemented,
                     "crossing split owner was not explicitly rejected");
    const auto after = fixture.value.state.Save();
    ROAD_TEST_EXPECT(after.ok && after.value == before.value,
                     "rejected crossing split mutated authoritative state");
  }
  return true;
}

bool split_semantics_have_one_internal_planner(std::string& failure) {
  std::string text{};
  for (const char* file : {"create.cpp", "split.cpp"}) {
    const std::filesystem::path source =
        std::filesystem::current_path() / "domains" / "road" / "src" / "operations" / file;
    if (!std::filesystem::exists(source)) return true;
    std::ifstream in(source);
    text.append(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const auto occurrences = [&text](std::string_view needle) {
    std::size_t count = 0;
    for (std::size_t at = text.find(needle); at != std::string::npos;
         at = text.find(needle, at + needle.size())) {
      ++count;
    }
    return count;
  };
  ROAD_TEST_EXPECT(occurrences("split_path_at_distance(") == 1,
                   "Road split primitive has more than one operation owner");
  ROAD_TEST_EXPECT(occurrences("plan_segment_split(") == 4,
                   "the three public split operations do not share one planner");
  return true;
}

bool roads_join_beside_a_lane_change_but_not_inside_it(std::string& failure) {
  for (const bool between : {false, true}) {
    for (const double at_m : {10.0, 40.0, 90.0}) {
      const std::string label = std::string(between ? "between " : "from the side ") +
                                std::to_string(at_m) + ": ";
      RoadState state{};
      const auto section = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
      const auto source = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), section});
      const auto target = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({MakeLine({at_m, -40.0}, {at_m, -80.0})}), section});
      ROAD_TEST_EXPECT(source.ok && target.ok, source.ok ? target.error : source.error);
      const RoadNodeId target_node_id = state.graph().segments.find(target.value)->node_a;
      const auto lane_added = state.AddLane(city::road::AddLaneRequest{
          FindCorridorForSegment(state.graph(), source.value)->id,
          city::road::LaneTravelDirection::kAlongSegment, city::road::RoadSide::kLeft,
          {source.value, 0.2}, {source.value, 0.6}, 3.0});
      ROAD_TEST_EXPECT(lane_added.ok, lane_added.error);
      const auto before = state.Save();
      ROAD_TEST_EXPECT(before.ok, before.error);
      const auto width_at_ends = [&] {
        std::pair<double, double> widths{};
        for (const auto* evaluated : road_test_view::sections(state.derived())) {
          const auto& ends = evaluated->boundaries;
          const double width = ends.back().lateral_m - ends.front().lateral_m;
          if (evaluated->segment_id == source.value && evaluated->segment_distance_m < 1e-6)
            widths.first = width;
          widths.second = std::max(widths.second, width);
        }
        return widths;
      };
      const auto widths = width_at_ends();
      const Path side = MakePath({MakeLine({at_m, 0.0}, {at_m, -40.0})});
      const auto joined =
          between ? state.AddSegmentBetween(
                        {side, section, {0, source.value, at_m}, {target_node_id, 0, 0.0}})
                  : state.AddSegmentConnectedToSegment({side, section, source.value, at_m});
      if (at_m == 40.0) {
        ROAD_TEST_EXPECT(!joined.ok &&
                             joined.failure_category == CommitFailureCategory::kNotImplemented,
                         label + "a road joined where the width is changing");
        ROAD_TEST_EXPECT(state.Save().value == before.value, label + "a refusal changed the road");
        continue;
      }
      ROAD_TEST_EXPECT(joined.ok, label + joined.error);
      const auto after = width_at_ends();
      ROAD_TEST_EXPECT(std::abs(after.first - widths.first) < 1e-9 &&
                           std::abs(after.second - widths.second) < 1e-9,
                       label + "joining changed the widths of the road");
      const auto whole = city::road::generation::generate_road(state.graph());
      ROAD_TEST_EXPECT(whole.ok && whole.value == state.derived(),
                       label + "partial generation differs from the whole");
    }
  }
  return true;
}

struct MultiSplitRelationFixture {
  RoadState state{};
  RoadLayoutTemplateId section_id = 0;
  RoadSegmentId segment_a = 0;
  RoadSegmentId segment_b = 0;
  RoadNodeId common_end_node = 0;
};

city::road::Result<MultiSplitRelationFixture>
make_multi_split_relation_fixture() {
  RoadState authored{};
  const RoadLayoutTemplateId section = road_fixture::AddLayout(
      authored, road_fixture::BidirectionalLayout(0));
  const auto a = authored.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-100.0, 0.0}, {0.0, 0.0})}), section});
  const auto b = authored.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, -100.0}, {0.0, 0.0})}), section});
  if (!a.ok || !b.ok) {
    return city::road::Result<MultiSplitRelationFixture>::Fail(
        a.ok ? b.failure_category : a.failure_category,
        a.ok ? b.error : a.error);
  }
  const auto a_segment = std::find_if(
      authored.graph().segments.begin(), authored.graph().segments.end(),
      [id = a.value](const RoadSegment& item) { return item.id == id; });
  const auto b_segment = std::find_if(
      authored.graph().segments.begin(), authored.graph().segments.end(),
      [id = b.value](const RoadSegment& item) { return item.id == id; });
  if (a_segment == authored.graph().segments.end() ||
      b_segment == authored.graph().segments.end()) {
    return city::road::Result<MultiSplitRelationFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split relation fixture segments are missing");
  }
  const RoadNodeId common_end = a_segment->node_b;
  const RoadNodeId duplicate_b_end = b_segment->node_b;
  const auto third = authored.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {70.0, 70.0})}), section,
          common_end});
  if (!third.ok) {
    return city::road::Result<MultiSplitRelationFixture>::Fail(
        third.failure_category, third.error);
  }

  SavedRoadGraph graph = authored.graph();
  if (!change_row(graph.segments, b.value,
                  [common_end](RoadSegment& item) { item.node_b = common_end; })) {
    return city::road::Result<MultiSplitRelationFixture>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split relation fixture B is missing");
  }
  graph.nodes.erase(duplicate_b_end);
  graph.lane_connections.insert(city::road::LaneConnection{
      9101, {a.value, 1010, EndpointRole::kEnd},
      {b.value, 1000, EndpointRole::kEnd},
      city::road::LaneConnectionKind::kJunctionMovement});
  graph.boundary_continuations.insert(city::road::BoundaryContinuation{
      9102, {a.value, 200, EndpointRole::kEnd},
      {b.value, 200, EndpointRole::kEnd},
      city::road::BoundaryContinuationKind::kContinuation});
  graph.junction_marking_overrides.insert(JunctionMarkingOverride{
      9103, common_end,
      {{common_end, a.value, EndpointRole::kEnd}, 200,
       MarkingRole::kCenterLine},
      JunctionMarkingAction::kConnectToApproach,
      JunctionMarkingEndpoint{
          {common_end, b.value, EndpointRole::kEnd}, 200,
          MarkingRole::kCenterLine}});
  const auto loaded = load_fixture(graph);
  if (!loaded.ok) {
    return city::road::Result<MultiSplitRelationFixture>::Fail(
        loaded.failure_category, loaded.error);
  }
  return city::road::Result<MultiSplitRelationFixture>::Ok(
      {loaded.value, section, a.value, b.value, common_end});
}

city::road::Result<std::string> observe_multi_split_relations(
    const MultiSplitRelationFixture& fixture) {
  const SavedRoadGraph& graph = fixture.state.graph();
  if (graph.lane_connections.size() != 1 ||
      graph.boundary_continuations.size() != 1 ||
      graph.junction_marking_overrides.size() != 1) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split relations are not exactly one each");
  }
  const auto& lane = graph.lane_connections.front();
  const auto& boundary = graph.boundary_continuations.front();
  const auto& marking = graph.junction_marking_overrides.front();
  const RoadSegmentId a2_id = lane.source.segment_id;
  const RoadSegmentId b2_id = lane.target.segment_id;
  if (lane.id != 9101 || boundary.id != 9102 || marking.id != 9103 ||
      a2_id == fixture.segment_a || b2_id == fixture.segment_b ||
      lane.source != city::road::LaneEndpointKey{
                         a2_id, 1010, EndpointRole::kEnd} ||
      lane.target != city::road::LaneEndpointKey{
                         b2_id, 1000, EndpointRole::kEnd} ||
      boundary.source != city::road::BoundaryEndpointKey{
                              a2_id, 200, EndpointRole::kEnd} ||
      boundary.target != city::road::BoundaryEndpointKey{
                              b2_id, 200, EndpointRole::kEnd} ||
      marking.source.approach != city::road::ApproachKey{
                                     fixture.common_end_node, a2_id,
                                     EndpointRole::kEnd} ||
      !marking.target.has_value() ||
      marking.target->approach != city::road::ApproachKey{
                                      fixture.common_end_node, b2_id,
                                      EndpointRole::kEnd}) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split endpoint substitutions were not composed");
  }
  const auto segment = [&](RoadSegmentId id) {
    return std::find_if(graph.segments.begin(), graph.segments.end(),
                        [id](const RoadSegment& item) {
                          return item.id == id;
                        });
  };
  const auto node = [&](RoadNodeId id) {
    return std::find_if(graph.nodes.begin(), graph.nodes.end(),
                        [id](const auto& item) { return item.id == id; });
  };
  const auto a1 = segment(fixture.segment_a);
  const auto b1 = segment(fixture.segment_b);
  const auto a2 = segment(a2_id);
  const auto b2 = segment(b2_id);
  if (a1 == graph.segments.end() || b1 == graph.segments.end() ||
      a2 == graph.segments.end() || b2 == graph.segments.end() ||
      a1->node_b == fixture.common_end_node ||
      b1->node_b == fixture.common_end_node ||
      a2->node_a != a1->node_b || b2->node_a != b1->node_b ||
      a2->node_b != fixture.common_end_node ||
      b2->node_b != fixture.common_end_node) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split segment identity or half ownership drifted");
  }
  const auto a_split = node(a1->node_b);
  const auto b_split = node(b1->node_b);
  if (a_split == graph.nodes.end() || b_split == graph.nodes.end() ||
      std::abs(a_split->position.x + 50.0) > 1e-6 ||
      std::abs(a_split->position.y) > 1e-9 ||
      std::abs(b_split->position.x) > 1e-9 ||
      std::abs(b_split->position.y + 50.0) > 1e-6) {
    return city::road::Result<std::string>::Fail(
        CommitFailureCategory::kInternalError,
        "multi-split positions drifted");
  }
  const auto invariant =
      ValidateGraphInvariants(graph, fixture.state.derived());
  const auto lane_path = std::find_if(
      fixture.state.derived().lane_paths.begin(),
      fixture.state.derived().lane_paths.end(),
      [](const auto& path) { return path.connection_id == 9101; });
  const auto boundary_path = std::find_if(
      fixture.state.derived().boundary_paths.begin(),
      fixture.state.derived().boundary_paths.end(),
      [](const auto& path) { return path.continuation_id == 9102; });
  const bool junction_marking_derived =
      0 < road_test_view::count_marking_lines(
              fixture.state.derived(), [&fixture](const auto& path) {
                return path.owner.kind == MarkingOwner::Kind::kJunction &&
                       path.owner.node_id == fixture.common_end_node &&
                       path.role == MarkingRole::kCenterLine;
              });
  if (!invariant.ok || lane_path == fixture.state.derived().lane_paths.end() ||
      boundary_path == fixture.state.derived().boundary_paths.end() ||
      !junction_marking_derived) {
    return city::road::Result<std::string>::Fail(
        invariant.ok ? CommitFailureCategory::kInternalError
                     : invariant.failure_category,
        invariant.ok ? "multi-split derived topology is missing"
                     : invariant.error);
  }
  return city::road::Result<std::string>::Ok(
      "lane=A2.End>B2.End;boundary=A2.End>B2.End;marking=A2.End>B2.End");
}

bool multi_split_composes_cross_source_relations(std::string& failure) {
  const auto run = [](bool reverse_request) {
    auto fixture = make_multi_split_relation_fixture();
    if (!fixture.ok) {
      return city::road::Result<std::string>::Fail(
          fixture.failure_category, fixture.error);
    }
    const auto connected = fixture.value.state.AddSegmentBetween(
        city::road::AddSegmentBetweenRequest{
            reverse_request
                ? MakePath({MakeLine({0.0, -50.0}, {-50.0, 0.0})})
                : MakePath({MakeLine({-50.0, 0.0}, {0.0, -50.0})}),
            fixture.value.section_id,
            reverse_request
                ? city::road::RoadConnectionTarget{
                      0, fixture.value.segment_b, 50.0}
                : city::road::RoadConnectionTarget{
                      0, fixture.value.segment_a, 50.0},
            reverse_request
                ? city::road::RoadConnectionTarget{
                      0, fixture.value.segment_a, 50.0}
                : city::road::RoadConnectionTarget{
                      0, fixture.value.segment_b, 50.0}});
    if (!connected.ok) {
      return city::road::Result<std::string>::Fail(
          connected.failure_category, connected.error);
    }
    const auto observed = observe_multi_split_relations(fixture.value);
    if (!observed.ok) return observed;
    const auto saved = fixture.value.state.Save();
    if (!saved.ok) {
      return city::road::Result<std::string>::Fail(
          saved.failure_category, saved.error);
    }
    const auto loaded = RoadState::Load(saved.value);
    if (!loaded.ok) {
      return city::road::Result<std::string>::Fail(
          loaded.failure_category, loaded.error);
    }
    MultiSplitRelationFixture reloaded{
        loaded.value, fixture.value.section_id, fixture.value.segment_a,
        fixture.value.segment_b, fixture.value.common_end_node};
    const auto round_trip = observe_multi_split_relations(reloaded);
    if (!round_trip.ok) return round_trip;
    if (round_trip.value != observed.value) {
      return city::road::Result<std::string>::Fail(
          CommitFailureCategory::kInternalError,
          "multi-split relation semantics changed after save/load");
    }
    return observed;
  };

  const auto forward = run(false);
  const auto reverse = run(true);
  ROAD_TEST_EXPECT(forward.ok, forward.error);
  ROAD_TEST_EXPECT(reverse.ok, reverse.error);
  ROAD_TEST_EXPECT(forward.value == reverse.value,
                   "multi-split relation semantics depend on split order");
  return true;
}

bool multi_split_second_target_failure_is_atomic(std::string& failure) {
  auto fixture = make_multi_split_relation_fixture();
  ROAD_TEST_EXPECT(fixture.ok, fixture.error);
  const auto before = fixture.value.state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto rejected = fixture.value.state.AddSegmentBetween(
      city::road::AddSegmentBetweenRequest{
          MakePath({MakeLine({-50.0, 0.0}, {0.0, -50.0})}),
          fixture.value.section_id,
          {0, fixture.value.segment_a, 50.0},
          {0, fixture.value.segment_b, 1000.0}});
  ROAD_TEST_EXPECT(!rejected.ok,
                   "multi-split invalid second target was accepted");
  const auto after = fixture.value.state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value == before.value,
                   "multi-split failure retained a split or relation remap");
  return true;
}

bool add_lane_propagates_from_middle_corridor_segment(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto first_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&first](const auto& segment) { return segment.id == first.value; });
  ROAD_TEST_EXPECT(first_segment != state.graph().segments.end(),
                   "ADD1 first segment is missing");
  const auto* corridor = FindCorridorForSegment(state.graph(), first.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "ADD1 corridor is missing");
  const city::road::RoadCorridorId corridor_id = corridor->id;
  const auto second = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, first_segment->node_b,
          MakePath({MakeLine({80.0, 0.0}, {160.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(second.ok, second.error);
  const auto second_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&second](const auto& segment) { return segment.id == second.value; });
  ROAD_TEST_EXPECT(second_segment != state.graph().segments.end(),
                   "ADD1 second segment is missing");
  const auto third = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, second_segment->node_b,
          MakePath({MakeLine({160.0, 0.0}, {240.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(third.ok, third.error);

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor_id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, added.error);

  const auto segment_by_id = [&state](city::road::RoadSegmentId id) {
    return std::find_if(state.graph().segments.begin(),
                        state.graph().segments.end(),
                        [id](const auto& segment) { return segment.id == id; });
  };
  const auto updated_first = segment_by_id(first.value);
  const auto updated_second = segment_by_id(second.value);
  const auto updated_third = segment_by_id(third.value);
  const auto* updated_corridor =
      FindCorridorForSegment(state.graph(), first.value);
  ROAD_TEST_EXPECT(
      updated_corridor != nullptr &&
          std::any_of(updated_corridor->segments.begin(),
                      updated_corridor->segments.end(),
                      [&state](const auto& ref) {
                        const auto segment = std::find_if(
                            state.graph().segments.begin(),
                            state.graph().segments.end(),
                            [&ref](const auto& item) {
                              return item.id == ref.segment_id;
                            });
                        return segment != state.graph().segments.end() &&
                               segment->transition.has_value();
                      }),
      "ADD1 taper segment has no transition");
  ROAD_TEST_EXPECT(updated_second->layout_template ==
                       updated_third->layout_template &&
                       updated_second->layout_template != 5,
                   "ADD1 added section did not propagate to following segments");
  ROAD_TEST_EXPECT(updated_corridor != nullptr &&
                       updated_corridor->layout_template_id ==
                           updated_third->layout_template,
                   "ADD1 corridor terminal section was not updated");
  const auto target = std::find_if(
      state.graph().layout_templates.begin(),
      state.graph().layout_templates.end(),
      [updated_second](const auto& section) {
        return section.id == updated_second->layout_template;
      });
  ROAD_TEST_EXPECT(target != state.graph().layout_templates.end() &&
                       target->lane_bands.size() == 3 &&
                       std::any_of(target->lane_bands.begin(),
                                   target->lane_bands.end(),
                                   [](const auto& lane) {
                                     return lane.id == 1000;
                                   }) &&
                       std::any_of(target->lane_bands.begin(),
                                   target->lane_bands.end(),
                                   [](const auto& lane) {
                                     return lane.id == 1010;
                                   }),
                   "ADD1 did not preserve existing lane identity");
  return true;
}

bool add_lane_degree_two_terminal_preserves_existing_identity(
    std::string& failure) {
  struct Scenario {
    const char* name;
    bool operation_forward;
    bool reversed_ref;
    city::road::RoadSide side;
    bool seed_claimed_relations;
  };
  const std::array scenarios{
      Scenario{"forward", true, false, city::road::RoadSide::kRight, false},
      Scenario{"backward", false, false, city::road::RoadSide::kRight, false},
      Scenario{"reversed_ref", true, true, city::road::RoadSide::kRight,
               false},
      Scenario{"left_side", true, false, city::road::RoadSide::kLeft, false},
      Scenario{"claimed", true, false, city::road::RoadSide::kRight, true},
  };
  const auto topology_observation = [](const SavedRoadGraph& graph) {
    std::vector<std::tuple<std::uint64_t, RoadSegmentId, LaneId, int,
                           RoadSegmentId, LaneId, int, int>> lanes{};
    for (const auto& relation : graph.lane_connections) {
      lanes.emplace_back(
          relation.id, relation.source.segment_id, relation.source.lane_id,
          static_cast<int>(relation.source.endpoint_role),
          relation.target.segment_id, relation.target.lane_id,
          static_cast<int>(relation.target.endpoint_role),
          static_cast<int>(relation.kind));
    }
    std::vector<std::tuple<std::uint64_t, RoadSegmentId, BoundaryId, int,
                           RoadSegmentId, BoundaryId, int, int>> boundaries{};
    for (const auto& relation : graph.boundary_continuations) {
      boundaries.emplace_back(
          relation.id, relation.source.segment_id,
          relation.source.boundary_id,
          static_cast<int>(relation.source.endpoint_role),
          relation.target.segment_id, relation.target.boundary_id,
          static_cast<int>(relation.target.endpoint_role),
          static_cast<int>(relation.kind));
    }
    std::sort(lanes.begin(), lanes.end());
    std::sort(boundaries.begin(), boundaries.end());
    return std::pair{std::move(lanes), std::move(boundaries)};
  };

  for (const Scenario& scenario : scenarios) {
    RoadState authored{};
    const auto section = road_fixture::AddLayout(
        authored, road_fixture::BidirectionalLayout(0));
    const auto source = authored.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section});
    ROAD_TEST_EXPECT(source.ok,
                     std::string(scenario.name) + ": " + source.error);
    const auto source_segment = std::find_if(
        authored.graph().segments.begin(), authored.graph().segments.end(),
        [&source](const auto& segment) { return segment.id == source.value; });
    ROAD_TEST_EXPECT(source_segment != authored.graph().segments.end(),
                     std::string(scenario.name) +
                         ": source segment is missing");
    const EndpointRole source_role =
        scenario.operation_forward
            ? (scenario.reversed_ref ? EndpointRole::kStart
                                     : EndpointRole::kEnd)
            : (scenario.reversed_ref ? EndpointRole::kEnd
                                     : EndpointRole::kStart);
    const EndpointRole target_role = source_role == EndpointRole::kStart
                                         ? EndpointRole::kEnd
                                         : EndpointRole::kStart;
    const RoadNodeId terminal_node = source_role == EndpointRole::kStart
                                         ? source_segment->node_a
                                         : source_segment->node_b;
    const auto node = std::find_if(
        authored.graph().nodes.begin(), authored.graph().nodes.end(),
        [terminal_node](const auto& item) { return item.id == terminal_node; });
    ROAD_TEST_EXPECT(node != authored.graph().nodes.end(),
                     std::string(scenario.name) +
                         ": terminal node is missing");
    const Vec2d before = {node->position.x - 80.0, node->position.y};
    const Vec2d after = {node->position.x + 80.0, node->position.y};
    const auto target = authored.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine(target_role == EndpointRole::kStart
                                   ? node->position
                                   : before,
                               target_role == EndpointRole::kStart
                                   ? after
                                   : node->position)}),
            section, terminal_node, target_role});
    ROAD_TEST_EXPECT(target.ok,
                     std::string(scenario.name) + ": " + target.error);
    const auto* authored_corridor =
        FindCorridorForSegment(authored.graph(), source.value);
    ROAD_TEST_EXPECT(authored_corridor != nullptr &&
                         authored_corridor->segments.size() == 1,
                     std::string(scenario.name) +
                         ": source corridor is missing");

    SavedRoadGraph seeded = authored.graph();
    ROAD_TEST_EXPECT(change_row(seeded.corridors, authored_corridor->id,
                                [&scenario](auto& corridor) {
                                  corridor.segments.front().reversed = scenario.reversed_ref;
                                }),
                     std::string(scenario.name) +
                         ": saved source corridor is missing");
    const LaneId crossing_lane =
        source_role == EndpointRole::kEnd ? 1010 : 1000;
    if (scenario.seed_claimed_relations) {
      seeded.lane_connections.insert(city::road::LaneConnection{
          9001,
          {source.value, crossing_lane, source_role},
          {target.value, crossing_lane, target_role},
          city::road::LaneConnectionKind::kContinuation});
      seeded.boundary_continuations.insert(
          city::road::BoundaryContinuation{
              9002,
              {source.value, 100, source_role},
              {target.value, 100, target_role},
              city::road::BoundaryContinuationKind::kContinuation});
    }
    auto loaded = load_fixture(seeded);
    ROAD_TEST_EXPECT(loaded.ok,
                     std::string(scenario.name) +
                         ": fixture load failed: " + loaded.error);
    RoadState& state = loaded.value;
    city::road::AddLaneRequest request{};
    request.corridor_id = authored_corridor->id;
    request.direction = city::road::LaneTravelDirection::kAlongSegment;
    request.side = scenario.side;
    ROAD_TEST_EXPECT(
        SetAddLaneRange(state, request,
                        scenario.operation_forward ? 20.0 : 60.0,
                        scenario.operation_forward ? 60.0 : 20.0),
        std::string(scenario.name) + ": lane range could not be resolved");
    request.lane_width_m = 3.0;
    const auto added = state.AddLane(request);
    ROAD_TEST_EXPECT(added.ok,
                     std::string(scenario.name) +
                         ": AddLane failed: " + added.error);

    const auto lane_pair = [&](const auto& relation) {
      return relation.source == city::road::LaneEndpointKey{
                                    source.value, crossing_lane, source_role} &&
             relation.target == city::road::LaneEndpointKey{
                                    target.value, crossing_lane, target_role};
    };
    ROAD_TEST_EXPECT(
        std::count_if(state.graph().lane_connections.begin(),
                      state.graph().lane_connections.end(), lane_pair) == 1,
        std::string(scenario.name) +
            ": existing lane identity did not cross the terminal exactly once");
    ROAD_TEST_EXPECT(
        std::none_of(state.graph().lane_connections.begin(),
                     state.graph().lane_connections.end(),
                     [&added, &source](const auto& relation) {
                       return relation.source.segment_id == source.value &&
                              relation.source.lane_id == added.value;
                     }),
        std::string(scenario.name) +
            ": newly added lane crossed the terminal");

    for (const BoundaryId boundary_id :
         std::array<BoundaryId, 3>{100, 200, 300}) {
      const auto boundary_pair = [&](const auto& relation) {
        return relation.source == city::road::BoundaryEndpointKey{
                                      source.value, boundary_id, source_role} &&
               relation.target == city::road::BoundaryEndpointKey{
                                      target.value, boundary_id, target_role};
      };
      ROAD_TEST_EXPECT(
          std::count_if(state.graph().boundary_continuations.begin(),
                        state.graph().boundary_continuations.end(),
                        boundary_pair) == 1,
          std::string(scenario.name) + ": existing boundary " +
              std::to_string(boundary_id) +
              " did not cross the terminal exactly once");
    }
    std::set<BoundaryId> new_boundaries{};
    for (const auto& layout : state.graph().layout_templates) {
      const bool owns_added_lane = std::any_of(
          layout.lane_bands.begin(), layout.lane_bands.end(),
          [&added](const auto& lane) { return lane.id == added.value; });
      if (!owns_added_lane) continue;
      for (const auto& boundary : layout.boundaries) {
        if (boundary.boundary_id != 1 && boundary.boundary_id != 100 &&
            boundary.boundary_id != 200 && boundary.boundary_id != 300 &&
            boundary.boundary_id != 999) {
          new_boundaries.insert(boundary.boundary_id);
        }
      }
    }
    ROAD_TEST_EXPECT(new_boundaries.size() == 1,
                     std::string(scenario.name) +
                         ": added divider identity is ambiguous");
    ROAD_TEST_EXPECT(
        std::none_of(state.graph().boundary_continuations.begin(),
                     state.graph().boundary_continuations.end(),
                     [&source, source_role,
                      divider = *new_boundaries.begin()](const auto& relation) {
                       return relation.source ==
                              city::road::BoundaryEndpointKey{
                                  source.value, divider, source_role};
                     }),
        std::string(scenario.name) +
            ": newly added divider crossed the terminal");

    std::set<std::uint64_t> relation_ids{};
    for (const auto& relation : state.graph().lane_connections) {
      ROAD_TEST_EXPECT(relation_ids.insert(relation.id).second,
                       std::string(scenario.name) +
                           ": duplicate relation ID");
    }
    for (const auto& relation : state.graph().boundary_continuations) {
      ROAD_TEST_EXPECT(relation_ids.insert(relation.id).second,
                       std::string(scenario.name) +
                           ": duplicate relation ID");
    }
    std::set<std::pair<city::road::LaneEndpointKey,
                       city::road::LaneEndpointKey>> lane_pairs{};
    for (const auto& relation : state.graph().lane_connections) {
      ROAD_TEST_EXPECT(
          lane_pairs.insert({relation.source, relation.target}).second,
          std::string(scenario.name) + ": duplicate lane relation");
    }
    std::set<std::pair<city::road::BoundaryEndpointKey,
                       city::road::BoundaryEndpointKey>> boundary_pairs{};
    for (const auto& relation : state.graph().boundary_continuations) {
      ROAD_TEST_EXPECT(
          boundary_pairs.insert({relation.source, relation.target}).second,
          std::string(scenario.name) + ": duplicate boundary relation");
    }
    if (scenario.seed_claimed_relations) {
      ROAD_TEST_EXPECT(
          std::any_of(state.graph().lane_connections.begin(),
                      state.graph().lane_connections.end(),
                      [](const auto& relation) { return relation.id == 9001; }) &&
              std::any_of(state.graph().boundary_continuations.begin(),
                          state.graph().boundary_continuations.end(),
                          [](const auto& relation) {
                            return relation.id == 9002;
                          }),
          "claimed relation identities were replaced");
    }
    const auto invariant =
        ValidateGraphInvariants(state.graph(), state.derived());
    ROAD_TEST_EXPECT(invariant.ok,
                     std::string(scenario.name) +
                         ": graph invariant failed: " + invariant.error);
    const auto before_round_trip = topology_observation(state.graph());
    const auto saved = state.Save();
    ROAD_TEST_EXPECT(saved.ok,
                     std::string(scenario.name) + ": " + saved.error);
    const auto restored = RoadState::Load(saved.value);
    ROAD_TEST_EXPECT(restored.ok,
                     std::string(scenario.name) +
                         ": round-trip load failed: " + restored.error);
    ROAD_TEST_EXPECT(topology_observation(restored.value.graph()) ==
                         before_round_trip,
                     std::string(scenario.name) +
                         ": terminal topology changed after save/load");
  }
  return true;
}

bool add_lane_normalizes_reversed_corridor_direction(std::string& failure) {
  RoadState forward{};
  const auto shouldered = road_fixture::AddLayout(forward, road_fixture::ShoulderedLayout(0));
  const auto segment = forward.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto saved = forward.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  std::string reversed_archive = saved.value;
  const std::string old_value = "corridor.0.segment.0.reversed=0";
  const std::string new_value = "corridor.0.segment.0.reversed=1";
  const std::size_t position = reversed_archive.find(old_value);
  ROAD_TEST_EXPECT(position != std::string::npos,
                   "ADD3 reversed corridor archive field is missing");
  reversed_archive.replace(position, old_value.size(), new_value);
  auto loaded = RoadState::Load(reversed_archive);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto* corridor =
      FindCorridorForSegment(loaded.value.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr &&
                       corridor->segments.front().reversed,
                   "ADD3 reversed corridor did not load");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(loaded.value, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = loaded.value.AddLane(request);
  ROAD_TEST_EXPECT(added.ok,
                   "ADD3 reversed corridor lane addition failed: " +
                       added.error);
  const auto lane = std::find_if(
      loaded.value.graph().layout_templates.begin(),
      loaded.value.graph().layout_templates.end(),
      [&added](const auto& section) {
        return std::any_of(section.lane_bands.begin(),
                           section.lane_bands.end(),
                           [&added](const auto& candidate) {
                             return candidate.id == added.value;
                           });
      });
  ROAD_TEST_EXPECT(lane != loaded.value.graph().layout_templates.end(),
                   "ADD3 generated lane section is missing");
  ROAD_TEST_EXPECT(loaded.value.graph().segments.size() == 1,
                   "ADD3 Add Lane split a segment to create a maintained end");
  const auto added_lane = std::find_if(
      lane->lane_bands.begin(), lane->lane_bands.end(),
      [&added](const auto& candidate) { return candidate.id == added.value; });
  ROAD_TEST_EXPECT(
      added_lane != lane->lane_bands.end() &&
          added_lane->direction ==
              city::road::LaneTravelDirection::kAgainstSegment,
      "ADD3 corridor direction was not normalized to segment direction");
  return true;
}

bool add_lane_reaches_mixed_section_junction(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto incoming = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-80.0, 0.0}, {0.0, 0.0})}), section});
  ROAD_TEST_EXPECT(incoming.ok, incoming.error);
  const auto incoming_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&incoming](const auto& segment) { return segment.id == incoming.value; });
  ROAD_TEST_EXPECT(incoming_segment != state.graph().segments.end(),
                   "ADD4 incoming segment is missing");
  const RoadNodeId junction_node = incoming_segment->node_b;
  const auto straight = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section,
          junction_node});
  const auto branch = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 80.0})}), section,
          junction_node});
  ROAD_TEST_EXPECT(straight.ok && branch.ok,
                   straight.ok ? branch.error : straight.error);
  const auto* corridor =
      FindCorridorForSegment(state.graph(), incoming.value);
  ROAD_TEST_EXPECT(corridor != nullptr,
                   "ADD4 incoming corridor is missing");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok,
                   "ADD4 lane could not reach a mixed-section junction: " +
                       added.error);
  const auto* junction =
      city::road::FindResolvedConnection(state.derived(), junction_node);
  ROAD_TEST_EXPECT(junction != nullptr &&
                       junction->kind ==
                           city::road::NodeConnectionKind::kJunction &&
                       junction->approaches.size() == 3,
                   "ADD4 junction approaches were not regenerated");
  ROAD_TEST_EXPECT(!junction->junction_geometry.surface_regions.empty(),
                   "ADD4 mixed-section junction surface is missing");
  const auto* updated_corridor =
      FindCorridorForSegment(state.graph(), incoming.value);
  ROAD_TEST_EXPECT(updated_corridor != nullptr &&
                       !updated_corridor->segments.empty(),
                   "ADD4 updated corridor is missing");
  const RoadSegmentId terminal_segment_id =
      updated_corridor->segments.back().segment_id;
  const auto incoming_approach = std::find_if(
      junction->approaches.begin(), junction->approaches.end(),
      [terminal_segment_id](const auto& approach) {
        return approach.key.segment_id == terminal_segment_id;
      });
  ROAD_TEST_EXPECT(incoming_approach != junction->approaches.end() &&
                       incoming_approach->endpoint_template_id != 1,
                   "ADD4 junction did not consume the added-lane endpoint section");
  ROAD_TEST_EXPECT(state.graph().lane_connections.empty() &&
                       state.graph().boundary_continuations.empty(),
                   "ADD4 inferred a junction destination where no unique lane-count match exists");
  return true;
}

bool add_lane_connects_the_only_matching_junction_approach(
    std::string& failure) {
  RoadState authored{};
  const auto two_lane = authored.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{OneWayLaneTemplate(0, 2)});
  const auto three_lane = authored.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{OneWayLaneTemplate(0, 3)});
  ROAD_TEST_EXPECT(two_lane.ok && three_lane.ok,
                   "ADD9 fixture templates could not be created");
  const auto incoming = authored.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-80.0, 0.0}, {0.0, 0.0})}), two_lane.value});
  ROAD_TEST_EXPECT(incoming.ok, incoming.error);
  const auto incoming_segment = std::find_if(
      authored.graph().segments.begin(), authored.graph().segments.end(),
      [&incoming](const auto& segment) { return segment.id == incoming.value; });
  ROAD_TEST_EXPECT(incoming_segment != authored.graph().segments.end(),
                   "ADD9 incoming segment is missing");
  const RoadNodeId junction_node = incoming_segment->node_b;
  const auto branch = authored.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 80.0})}), two_lane.value,
          junction_node});
  const auto straight = authored.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), three_lane.value,
          junction_node});
  ROAD_TEST_EXPECT(branch.ok && straight.ok,
                   branch.ok ? straight.error : branch.error);
  // The junction already carries the movements a two-lane approach resolves to.
  // Only a load can produce that, so the fixture goes in as saved topology.
  SavedRoadGraph seeded = authored.graph();
  std::uint64_t topology_id = 9001;
  for (const auto& pair :
       std::array<std::pair<LaneId, LaneId>, 2>{{{1000, 1020},
                                                 {1010, 1010}}}) {
    seeded.lane_connections.insert(city::road::LaneConnection{
        topology_id++,
        {incoming.value, pair.first, EndpointRole::kEnd},
        {straight.value, pair.second, EndpointRole::kStart},
        city::road::LaneConnectionKind::kJunctionMovement});
  }
  for (const auto& pair :
       std::array<std::pair<BoundaryId, BoundaryId>, 3>{{{900, 100},
                                                         {200, 300},
                                                         {100, 900}}}) {
    seeded.boundary_continuations.insert(city::road::BoundaryContinuation{
        topology_id++,
        {incoming.value, pair.first, EndpointRole::kEnd},
        {straight.value, pair.second, EndpointRole::kStart},
        city::road::BoundaryContinuationKind::kContinuation});
  }
  auto loaded = load_fixture(seeded);
  ROAD_TEST_EXPECT(loaded.ok, "ADD9 saved junction topology failed: " + loaded.error);
  RoadState& state = loaded.value;
  ROAD_TEST_EXPECT(state.graph().lane_connections.size() == 2 &&
                       state.graph().boundary_continuations.size() == 3,
                   "ADD9 saved junction topology did not survive load");
  const auto* corridor = FindCorridorForSegment(state.graph(), incoming.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "ADD9 incoming corridor is missing");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok, "ADD9 lane addition failed: " + added.error);

  const auto* updated_corridor =
      FindRoadCorridor(state.graph(), request.corridor_id);
  ROAD_TEST_EXPECT(updated_corridor != nullptr &&
                       !updated_corridor->segments.empty(),
                   "ADD9 updated corridor is missing");
  const RoadSegmentId source_segment =
      updated_corridor->segments.back().segment_id;
  const auto added_connection = std::find_if(
      state.graph().lane_connections.begin(),
      state.graph().lane_connections.end(),
      [source_segment, &added, &straight](const auto& connection) {
        return connection.source.segment_id == source_segment &&
               connection.source.lane_id == added.value &&
               connection.target.segment_id == straight.value &&
               connection.kind ==
                   city::road::LaneConnectionKind::kJunctionMovement;
      });
  ROAD_TEST_EXPECT(added_connection == state.graph().lane_connections.end(),
                   "ADD9 inferred a junction destination for the added lane");
  ROAD_TEST_EXPECT(state.graph().lane_connections.size() == 2,
                   "ADD9 changed explicit saved junction lane topology");
  ROAD_TEST_EXPECT(state.graph().boundary_continuations.size() == 3,
                   "ADD9 changed explicit saved junction boundary topology");
  ROAD_TEST_EXPECT(state.derived().lane_paths.size() == 2 &&
                       state.derived().boundary_paths.size() == 3,
                   "ADD9 did not preserve explicit junction topology");
  return true;
}

bool add_lane_terminates_at_ambiguous_junction_destinations(
    std::string& failure) {
  RoadState state{};
  const auto two_lane = state.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{OneWayLaneTemplate(0, 2)});
  const auto three_lane = state.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{OneWayLaneTemplate(0, 3)});
  ROAD_TEST_EXPECT(two_lane.ok && three_lane.ok,
                   "ADD10 fixture templates could not be created");
  const auto incoming = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-80.0, 0.0}, {0.0, 0.0})}), two_lane.value});
  ROAD_TEST_EXPECT(incoming.ok, incoming.error);
  const auto incoming_segment = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&incoming](const auto& segment) { return segment.id == incoming.value; });
  ROAD_TEST_EXPECT(incoming_segment != state.graph().segments.end(),
                   "ADD10 incoming segment is missing");
  const RoadNodeId node = incoming_segment->node_b;
  const auto narrow = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 80.0})}), two_lane.value,
          node});
  const auto first_wide = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), three_lane.value,
          node});
  const auto second_wide = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, -80.0})}), three_lane.value,
          node});
  ROAD_TEST_EXPECT(narrow.ok && first_wide.ok && second_wide.ok,
                   !narrow.ok ? narrow.error
                              : (!first_wide.ok ? first_wide.error
                                                : second_wide.error));
  const auto* corridor = FindCorridorForSegment(state.graph(), incoming.value);
  ROAD_TEST_EXPECT(corridor != nullptr,
                   "ADD10 preflight state is missing");
  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto before = state.Save();
  ROAD_TEST_EXPECT(before.ok, before.error);
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok,
                   "ADD10 ambiguous junction destination should terminate the added lane: " +
                       added.error);
  ROAD_TEST_EXPECT(state.graph().lane_connections.empty() &&
                       state.graph().boundary_continuations.empty(),
                   "ADD10 inferred topology for an ambiguous junction destination");
  const auto after = state.Save();
  ROAD_TEST_EXPECT(after.ok && after.value != before.value,
                   "ADD10 successful Add Lane did not change authoritative state");
  return true;
}

bool add_lane_allows_a_later_non_overlapping_addition(std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {160.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "ADD5 corridor is missing");

  city::road::AddLaneRequest first{};
  first.corridor_id = corridor->id;
  first.direction = city::road::LaneTravelDirection::kAlongSegment;
  first.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, first, 20.0, 50.0),
                   "ADD LANE test range could not be resolved");
  first.lane_width_m = 3.0;
  const auto first_lane = state.AddLane(first);
  ROAD_TEST_EXPECT(first_lane.ok, first_lane.error);

  city::road::AddLaneRequest second = first;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, second, 80.0, 110.0),
                   "ADD LANE test range could not be resolved");
  const auto second_lane = state.AddLane(second);
  ROAD_TEST_EXPECT(
      second_lane.ok,
      "ADD5 non-overlapping lane addition was rejected: " + second_lane.error);
  ROAD_TEST_EXPECT(first_lane.value != second_lane.value,
                   "ADD5 reused the first lane identity");
  const auto terminal = std::find_if(
      state.graph().layout_templates.begin(),
      state.graph().layout_templates.end(),
      [&state, &second_lane](const auto& section) {
        return std::any_of(section.lane_bands.begin(),
                           section.lane_bands.end(),
                           [&second_lane](const auto& lane) {
                             return lane.id == second_lane.value;
                           });
      });
  ROAD_TEST_EXPECT(terminal != state.graph().layout_templates.end() &&
                       terminal->lane_bands.size() == 4,
                   "ADD5 second lane did not reach the terminal section");
  return true;
}

bool add_lane_allows_an_earlier_non_overlapping_addition(
    std::string& failure) {
  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto first_segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(first_segment.ok, first_segment.error);
  const auto first = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&first_segment](const auto& segment) {
        return segment.id == first_segment.value;
      });
  const auto* initial_corridor =
      FindCorridorForSegment(state.graph(), first_segment.value);
  ROAD_TEST_EXPECT(first != state.graph().segments.end() &&
                       initial_corridor != nullptr,
                   "ADD7 initial corridor is missing");
  const RoadCorridorId corridor_id = initial_corridor->id;
  const auto second_segment = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor_id, first->node_b,
          MakePath({MakeLine({80.0, 0.0}, {180.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(second_segment.ok, second_segment.error);

  city::road::AddLaneRequest first_add{};
  first_add.corridor_id = corridor_id;
  first_add.direction = city::road::LaneTravelDirection::kAlongSegment;
  first_add.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, first_add, 60.0, 100.0),
                   "ADD LANE test range could not be resolved");
  first_add.lane_width_m = 3.0;
  const auto first_lane = state.AddLane(first_add);
  ROAD_TEST_EXPECT(first_lane.ok, first_lane.error);

  city::road::AddLaneRequest second_add = first_add;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, second_add, 10.0, 40.0),
                   "ADD LANE test range could not be resolved");
  const auto second_lane = state.AddLane(second_add);
  ROAD_TEST_EXPECT(
      second_lane.ok,
      "ADD8 earlier non-overlapping lane addition was rejected: " +
          second_lane.error);
  return true;
}

bool add_lane_accepts_multiple_lanes_on_one_carriageway_strip(
    std::string& failure) {
  RoadState state{};
  const auto section = state.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{
          SharedCarriagewayLaneTemplate(0)});
  ROAD_TEST_EXPECT(section.ok, section.error);
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), section.value});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "ADD7 corridor is missing");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = state.AddLane(request);
  ROAD_TEST_EXPECT(
      added.ok,
      "ADD7 shared carriageway lane addition was rejected: " + added.error);
  return true;
}

bool add_lane_supports_every_section_outer_side(
    std::string& failure) {
  const std::array<city::road::RoadLayoutTemplate, 5> sections{
      road_fixture::BidirectionalLayout(0), road_fixture::ExtraLaneLayout(0),
      road_fixture::AsymmetricLayout(0), road_fixture::MedianLayout(0),
      road_fixture::ShoulderedLayout(0)};
  for (std::size_t index = 0; index < sections.size(); ++index) {
    for (const auto [direction, side] : {
             std::pair{city::road::LaneTravelDirection::kAgainstSegment,
                       city::road::RoadSide::kLeft},
             std::pair{city::road::LaneTravelDirection::kAlongSegment,
                       city::road::RoadSide::kRight}}) {
      RoadState state{};
      const auto template_id = road_fixture::AddLayout(state, sections[index]);
      ROAD_TEST_EXPECT(template_id != 0, "ADD11 section fixture was rejected");
      const auto segment = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), template_id});
      ROAD_TEST_EXPECT(segment.ok, segment.error);
      const auto* corridor =
          city::road::FindCorridorForSegment(state.graph(), segment.value);
      ROAD_TEST_EXPECT(corridor != nullptr,
                       "ADD11 corridor is missing");

      city::road::AddLaneRequest request{};
      request.corridor_id = corridor->id;
      request.direction = direction;
      request.side = side;
      ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                       "ADD LANE test range could not be resolved");
      request.lane_width_m = 3.0;
      const auto added = state.AddLane(request);
      ROAD_TEST_EXPECT(
          added.ok,
          "ADD11 section " + std::to_string(index) +
              " rejected an outer lane: " + added.error);
    }
  }

  RoadState single_strip_state{};
  city::road::RoadLayoutTemplate single_strip{};
  single_strip.junction_paint = road_fixture::PaintAtJunctions();
  single_strip.road_class = city::road::RoadClass::kLocal;
  single_strip.boundaries = road_fixture::WithPlainEnds({});
  single_strip.strips = {
      {10, StripFunction::kCarriageway, 3.0, 0.0,
       builtin_surface_styles::kAsphalt}};
  single_strip.lane_bands = {
      {1000, 10, 0.0, 3.0,
       city::road::LaneTravelDirection::kAlongSegment}};
  single_strip.alignment_offset_from_left_m =
      road_fixture::CentredAlignmentOffset(single_strip);
  const auto section = single_strip_state.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{single_strip});
  ROAD_TEST_EXPECT(section.ok, section.error);
  const auto segment = single_strip_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), section.value});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor = city::road::FindCorridorForSegment(
      single_strip_state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr,
                   "ADD11 single-strip corridor is missing");
  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(single_strip_state, request, 20.0, 60.0),
                   "ADD LANE test range could not be resolved");
  request.lane_width_m = 3.0;
  const auto added = single_strip_state.AddLane(request);
  ROAD_TEST_EXPECT(added.ok,
                   "ADD11 single-strip lane addition was rejected: " +
                       added.error);
  return true;
}

bool add_lane_uses_user_pick_direction_on_a_corridor(std::string& failure) {
  for (const bool reverse_operation : {false, true}) {
    for (const auto direction : {city::road::LaneTravelDirection::kAlongSegment,
                                 city::road::LaneTravelDirection::kAgainstSegment}) {
      for (const auto side : {city::road::RoadSide::kLeft,
                              city::road::RoadSide::kRight}) {
        RoadState state{};
        const auto section =
            road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
        ROAD_TEST_EXPECT(section != 0,
                         "ADD12 section fixture could not be registered");
        const auto segment = state.AddSegment(city::road::AddSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {100.0, 0.0})}), section});
        ROAD_TEST_EXPECT(segment.ok, segment.error);
        const auto* corridor =
            city::road::FindCorridorForSegment(state.graph(), segment.value);
        ROAD_TEST_EXPECT(corridor != nullptr, "ADD12 corridor is missing");

        city::road::AddLaneRequest request{};
        request.corridor_id = corridor->id;
        request.direction = direction;
        request.side = side;
        request.lane_width_m = 3.0;
        const bool positioned =
            reverse_operation
                ? SetAddLanePositions(state, request, 80.0, 60.0)
                : SetAddLanePositions(state, request, 20.0, 40.0);
        ROAD_TEST_EXPECT(positioned,
                         "ADD12 corridor positions could not be resolved");
        const auto before = state.Save();
        ROAD_TEST_EXPECT(before.ok, before.error);
        const auto added = state.AddLane(request);
        ROAD_TEST_EXPECT(
            added.ok,
            std::string("ADD12 ") + (reverse_operation ? "reverse" : "forward") +
                " Add Lane was rejected: " + added.error);
        const auto saved = state.Save();
        ROAD_TEST_EXPECT(saved.ok, saved.error);
        const auto loaded = RoadState::Load(saved.value);
        ROAD_TEST_EXPECT(loaded.ok,
                         "ADD12 saved lane transition failed to load: " +
                             loaded.error);

        city::road::AddLaneRequest invalid = request;
        ROAD_TEST_EXPECT(
            SetAddLanePositions(state, invalid,
                                reverse_operation ? 80.0 : 20.0,
                                reverse_operation ? 80.0 : 20.0),
            "ADD12 invalid positions could not resolve");
        const auto after_valid = state.Save();
        ROAD_TEST_EXPECT(after_valid.ok, after_valid.error);
        const auto rejected = state.AddLane(invalid);
        ROAD_TEST_EXPECT(!rejected.ok &&
                             rejected.failure_category ==
                                 CommitFailureCategory::kInvalidInput,
                         "ADD12 accepted identical start and completion points");
        const auto after_reject = state.Save();
        ROAD_TEST_EXPECT(after_reject.ok &&
                             after_reject.value == after_valid.value,
                         "ADD12 invalid request mutated authoritative state");
        ROAD_TEST_EXPECT(after_valid.value != before.value,
                         "ADD12 valid Add Lane did not change the graph");
      }
    }
  }
  return true;
}




bool saved_junction_movements_derive_lane_paths(std::string& failure) {
  RoadState authored{};
  const auto authored_section = road_fixture::AddLayout(authored, road_fixture::BidirectionalLayout(0));
  const auto base = authored.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), authored_section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto north = authored.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({30.0, 0.0}, {30.0, 30.0})}), authored_section,
          base.value, 30.0});
  ROAD_TEST_EXPECT(north.ok, north.error);
  ROAD_TEST_EXPECT(!road_test_view::junctions(authored.derived()).empty(),
                   "LAN7 T junction was not generated");
  const RoadNodeId node =
      road_test_view::junctions(authored.derived()).front()->node_id;
  const auto south = authored.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({30.0, 0.0}, {30.0, -30.0})}), authored_section, node});
  ROAD_TEST_EXPECT(south.ok, south.error);

  RoadSegmentId west_segment = 0;
  RoadSegmentId east_segment = 0;
  for (const auto& segment : authored.graph().segments) {
    if (segment.id == north.value || segment.id == south.value)
      continue;
    const RoadNodeId other_id = segment.node_a == node ? segment.node_b
                                                       : segment.node_a;
    const auto other = std::find_if(
        authored.graph().nodes.begin(), authored.graph().nodes.end(),
        [other_id](const auto& candidate) { return candidate.id == other_id; });
    ROAD_TEST_EXPECT(other != authored.graph().nodes.end(),
                     "LAN7 cross approach endpoint is missing");
    if (other->position.x < 30.0)
      west_segment = segment.id;
    if (other->position.x > 30.0)
      east_segment = segment.id;
  }
  ROAD_TEST_EXPECT(west_segment != 0 && east_segment != 0,
                   "LAN7 could not identify west/east approaches by fixture IDs");
  const auto role_at = [&](RoadSegmentId id) {
    const auto segment = std::find_if(
        authored.graph().segments.begin(), authored.graph().segments.end(),
        [id](const auto& candidate) { return candidate.id == id; });
    return segment->node_a == node ? EndpointRole::kStart
                                   : EndpointRole::kEnd;
  };
  const city::road::LaneEndpointKey source{
      west_segment, 1010, role_at(west_segment)};
  const std::array<city::road::LaneEndpointKey, 3> targets{
      city::road::LaneEndpointKey{east_segment, 1010,
                                  role_at(east_segment)},
      city::road::LaneEndpointKey{north.value, 1010,
                                  role_at(north.value)},
      city::road::LaneEndpointKey{south.value, 1010,
                                  role_at(south.value)},
  };
  // Junction movements are saved lane topology. Loading a workspace that
  // already holds them must reproduce one drivable path per movement.
  SavedRoadGraph seeded = authored.graph();
  std::vector<city::road::LaneConnectionId> movement_ids{};
  for (const auto& target : targets) {
    const city::road::LaneConnectionId id = 9001 + movement_ids.size();
    seeded.lane_connections.insert(city::road::LaneConnection{
        id, source, target,
        city::road::LaneConnectionKind::kJunctionMovement});
    movement_ids.push_back(id);
  }
  const auto archived = city::road::persistence::SaveRoad(seeded, kFixtureNextId);
  ROAD_TEST_EXPECT(archived.ok, archived.error);
  const auto loaded = RoadState::Load(archived.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const RoadState& state = loaded.value;
  ROAD_TEST_EXPECT(state.derived().lane_paths.size() == 3,
                   "LAN7 did not derive all saved junction movements");
  for (const auto id : movement_ids) {
    const auto movement = std::find_if(
        state.graph().lane_connections.begin(),
        state.graph().lane_connections.end(),
        [id](const auto& candidate) { return candidate.id == id; });
    const auto path = std::find_if(
        state.derived().lane_paths.begin(), state.derived().lane_paths.end(),
        [id](const auto& candidate) { return candidate.connection_id == id; });
    ROAD_TEST_EXPECT(movement != state.graph().lane_connections.end() &&
                         movement->kind ==
                             city::road::LaneConnectionKind::kJunctionMovement &&
                         path != state.derived().lane_paths.end() &&
                         path->centerline.spans.size() == 1 &&
                         std::isfinite(path->length_m) && path->length_m > 0.0 &&
                         !std::isnan(path->minimum_radius_m) &&
                         path->minimum_radius_m > 0.0,
                     "LAN7 junction movement is missing or degenerate");
    const auto& span = path->centerline.spans.front();
    const Vec2d start_tangent{span.p1.x - span.p0.x,
                              span.p1.y - span.p0.y};
    ROAD_TEST_EXPECT(start_tangent.x > 0.0 &&
                         std::abs(start_tangent.y) < 1e-9,
                     "LAN7 movement is not G1 with the incoming west lane");
  }
  const auto round_trip = state.Save();
  ROAD_TEST_EXPECT(round_trip.ok && round_trip.value == archived.value,
                   "LAN7 junction movements did not re-save bit-identically");

  SavedRoadGraph wrong_way = seeded;
  change_row(wrong_way.lane_connections, wrong_way.lane_connections.front().id,
             [](auto& connection) { connection.source.lane_id = 1000; });
  const auto rejected =
      city::road::persistence::SaveRoad(wrong_way, kFixtureNextId);
  ROAD_TEST_EXPECT(!rejected.ok && rejected.failure_category ==
                                       CommitFailureCategory::kInvalidInput,
                   "LAN7 accepted a wrong-way junction movement");

  RoadState pass_through{};
  const auto pass_through_section = road_fixture::AddLayout(pass_through, road_fixture::BidirectionalLayout(0));
  const auto first = pass_through.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {30.0, 0.0})}), pass_through_section});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const RoadNodeId pass_node = pass_through.graph().segments.front().node_b;
  const auto second = pass_through.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({30.0, 0.0}, {60.0, 0.0})}), pass_through_section, pass_node});
  ROAD_TEST_EXPECT(second.ok, second.error);
  SavedRoadGraph outside_junction = pass_through.graph();
  outside_junction.lane_connections.insert(city::road::LaneConnection{
      9001,
      {first.value, 1010, EndpointRole::kEnd},
      {second.value, 1010, EndpointRole::kStart},
      city::road::LaneConnectionKind::kJunctionMovement});
  const auto generated =
      city::road::generation::generate_road(outside_junction);
  ROAD_TEST_EXPECT(!generated.ok && generated.failure_category ==
                                        CommitFailureCategory::kNotImplemented,
                   "LAN7 accepted junction movement topology outside a junction");
  return true;
}


bool P2_supports_taper_lane_reduction_and_median_end(std::string& failure) {
  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    auto no_left_sidewalk = road_fixture::BidirectionalLayout(0);
    no_left_sidewalk.strips.erase(no_left_sidewalk.strips.begin());
    no_left_sidewalk.boundaries.erase(no_left_sidewalk.boundaries.begin() + 1);
    const auto target = state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{no_left_sidewalk});
    ROAD_TEST_EXPECT(target.ok, target.error);
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    SavedRoadGraph graph = state.graph();
    attach_transition(
        graph, segment.value,
        RoadLayoutTransition{9001, section, target.value,
                          DistanceRef{DistanceRefKind::kFromStart, 10.0},
                          DistanceRef{DistanceRefKind::kRatio, 0.5},
                          TransitionAnchor::kRightEdge, 0,
                          {RoadLayoutTransitionRule{10, TransitionAction::kTaperOut}}});
    const auto generated = city::road::generation::generate_road(graph);
    ROAD_TEST_EXPECT(generated.ok, "sidewalk taper was not generated: " + generated.error);
    ROAD_TEST_EXPECT(!generated.value.segment_meshes.empty(), "sidewalk taper produced no material meshes");
  }

  {
    RoadState state{};
    const auto two_lane = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto three_lane = state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{road_fixture::ExtraLaneLayout(0)});
    ROAD_TEST_EXPECT(three_lane.ok, three_lane.error);
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), three_lane.value});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    SavedRoadGraph graph = state.graph();
    attach_transition(
        graph, segment.value,
        RoadLayoutTransition{9001, three_lane.value, two_lane,
                          DistanceRef{DistanceRefKind::kFromEnd, 30.0},
                          DistanceRef{DistanceRefKind::kFromEnd, 5.0},
                          TransitionAnchor::kCenter, 0,
                          {RoadLayoutTransitionRule{35, TransitionAction::kTaperOut}}});
    const auto generated = city::road::generation::generate_road(graph);
    ROAD_TEST_EXPECT(generated.ok, "lane reduction was not generated: " + generated.error);
  }

  {
    RoadState state{};
    const auto two_lane = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    auto median = road_fixture::BidirectionalLayout(0);
    const city::road::AutoMarkingPolicy outer_line{
        true, MarkingRole::kCarriagewayEdge, builtin_marking_styles::kWhiteSolid,
        MarkingPlacement::kInside, {0.15}};
    median.strips.insert(median.strips.begin() + 2,
                        {25, StripFunction::kMedian, 2.0, 0.0, builtin_surface_styles::kMedian});
    median.boundaries = road_fixture::WithPlainEnds({
        road_fixture::CurbBoundary(100, -0.2, 0.15, outer_line),
        road_fixture::CurbBoundary(210, 0.2, 0.12, {}),
        road_fixture::CurbBoundary(220, -0.2, 0.12, {}),
        road_fixture::CurbBoundary(300, 0.2, 0.15, outer_line),
    });
    const auto median_id = state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{median});
    ROAD_TEST_EXPECT(median_id.ok, median_id.error);
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), median_id.value});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    const auto with_median_rule = [&](TransitionAction action) {
      SavedRoadGraph graph = state.graph();
      attach_transition(
          graph, segment.value,
          RoadLayoutTransition{9001, median_id.value, two_lane,
                            DistanceRef{DistanceRefKind::kFromStart, 10.0},
                            DistanceRef{DistanceRefKind::kFromStart, 30.0},
                            TransitionAnchor::kCenter, 0,
                            {RoadLayoutTransitionRule{25, action}}});
      return city::road::generation::generate_road(graph);
    };
    const auto tapered = with_median_rule(TransitionAction::kTaperOut);
    ROAD_TEST_EXPECT(!tapered.ok && tapered.failure_category == CommitFailureCategory::kNotImplemented,
                     "median disappearance accepted TaperOut instead of EndCap");
    const auto capped = with_median_rule(TransitionAction::kEndCap);
    ROAD_TEST_EXPECT(capped.ok, "median end cap was not generated: " + capped.error);
  }
  return true;
}

bool P2_degree_two_accepts_different_lane_counts(std::string& failure) {
  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto three_lane = road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto endpoint = state.graph().segments.front().node_b;
    const auto direct = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{
        MakePath({MakeLine({60.0, 0.0}, {60.0, 20.0})}), three_lane, endpoint});
    ROAD_TEST_EXPECT(direct.ok,
                     "degree-two connection rejected a different lane count: " +
                         direct.error);
    const auto connections = road_test_view::corners(state.derived());
    ROAD_TEST_EXPECT(connections.size() == 1,
                     "different lane counts did not form one degree-two corner");
    ROAD_TEST_EXPECT(
        !connections.front()->connection_geometry.surface_strips.empty(),
        "different lane counts produced no degree-two connector surfaces");
  }

  {
    RoadState authored{};
    const auto authored_section = road_fixture::AddLayout(authored, road_fixture::BidirectionalLayout(0));
    const auto three_lane = road_fixture::AddLayout(authored, road_fixture::ExtraLaneLayout(0));
    const auto base = authored.AddSegment(city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), authored_section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    SavedRoadGraph graph = authored.graph();
    attach_transition(
        graph, base.value,
        RoadLayoutTransition{9001, authored_section, three_lane,
                          DistanceRef{DistanceRefKind::kFromEnd, 20.0},
                          DistanceRef{DistanceRefKind::kFromEnd, 0.0},
                          TransitionAnchor::kCenter, 0,
                          {RoadLayoutTransitionRule{35, TransitionAction::kTaperIn}}});
    auto loaded = load_fixture(graph);
    ROAD_TEST_EXPECT(loaded.ok, loaded.error);
    RoadState& state = loaded.value;
    const auto endpoint = state.graph().segments.front().node_b;
    const auto connected = state.AddSegmentConnectedTo(city::road::AddSegmentConnectedToRequest{
        MakePath({MakeLine({60.0, 0.0}, {60.0, 20.0})}), three_lane, endpoint});
    ROAD_TEST_EXPECT(connected.ok, connected.error);
  }
  return true;
}

bool equivalent_endpoint_sections_ignore_template_identity(
    std::string& failure) {
  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto equivalent = state.AddRoadLayoutTemplate(
        city::road::AddRoadLayoutTemplateRequest{
            road_fixture::BidirectionalLayout(0)});
    ROAD_TEST_EXPECT(equivalent.ok, equivalent.error);
    ROAD_TEST_EXPECT(equivalent.value != section,
                     "equivalent section did not receive a distinct ID");
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadNodeId endpoint = state.graph().segments.front().node_b;
    const auto connected = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({60.0, 0.0}, {60.0, 30.0})}),
            equivalent.value, endpoint});
    ROAD_TEST_EXPECT(
        connected.ok,
        "equivalent endpoint sections were rejected by template identity: " +
            connected.error);
  }

  {
    RoadState state{};
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto equivalent = state.AddRoadLayoutTemplate(
        city::road::AddRoadLayoutTemplateRequest{
            road_fixture::BidirectionalLayout(0)});
    ROAD_TEST_EXPECT(equivalent.ok, equivalent.error);
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadSegment source = state.graph().segments.front();
    const auto* corridor =
        FindCorridorForSegment(state.graph(), source.id);
    ROAD_TEST_EXPECT(corridor != nullptr,
                     "equivalent section extension corridor is missing");
    const auto extended = state.ExtendCorridorFromEnd(
        city::road::ExtendCorridorFromEndRequest{
            corridor->id, source.node_b,
            MakePath({MakeLine({40.0, 0.0}, {80.0, 0.0})}),
            equivalent.value});
    ROAD_TEST_EXPECT(
        extended.ok,
        "equivalent endpoint section extension was rejected by template "
        "identity: " +
            extended.error);
  }
  return true;
}

bool P2_marking_policy_suppression_and_junction_override(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto base = state.AddSegment(
      city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto node = state.graph().segments.front().node_b;
  const auto branch_a = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({40.0, 0.0}, {40.0, 30.0})}), section, node});
  ROAD_TEST_EXPECT(branch_a.ok, branch_a.error);
  const auto branch_b = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({40.0, 0.0}, {70.0, 0.0})}), section, node});
  ROAD_TEST_EXPECT(branch_b.ok, branch_b.error);
  ROAD_TEST_EXPECT(!road_test_view::junctions(state.derived()).empty(), "junction area was not derived");

  const auto center_paths = [&]() {
    return static_cast<std::size_t>(road_test_view::count_marking_lines(state.derived(), [](const auto& path) {
          return path.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                 path.role == MarkingRole::kCenterLine;
        }));
  };
  const std::size_t center_before = center_paths();
  ROAD_TEST_EXPECT(center_before >= 3, "center lines were not resolved per segment");

  const auto center_paths_of = [](const city::road::DerivedRoad& derived) {
    return static_cast<std::size_t>(road_test_view::count_marking_lines(derived, [](const auto& path) {
          return path.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                 path.role == MarkingRole::kCenterLine;
        }));
  };

  // Suppression and junction overrides are saved rows, not operations. Both are
  // read while generating, so the fixture puts them straight on the graph.
  AutoMarkingKey suppress_key{
      MarkingOwner{MarkingOwner::Kind::kRoadSegment, base.value, 0, 0},
      MarkingRole::kCenterLine,
      MarkingTrackKey{base.value, 200, MarkingRole::kCenterLine},
      std::nullopt};
  SavedRoadGraph suppressed_graph = state.graph();
  suppressed_graph.auto_marking_overrides.insert(
      city::road::AutoMarkingOverride{suppress_key, true});
  const auto suppressed = city::road::generation::generate_road(suppressed_graph);
  ROAD_TEST_EXPECT(suppressed.ok, suppressed.error);
  ROAD_TEST_EXPECT(center_paths_of(suppressed.value) + 1 == center_before,
                   "semantic suppression did not remove exactly one segment marking");
  const auto archived =
      city::road::persistence::SaveRoad(suppressed_graph, kFixtureNextId);
  ROAD_TEST_EXPECT(archived.ok, archived.error);
  ROAD_TEST_EXPECT(archived.value.find("auto_marking_override.count=1") != std::string::npos,
                   "auto marking suppression was not persisted");
  const auto loaded = RoadState::Load(archived.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  ROAD_TEST_EXPECT(center_paths_of(loaded.value.derived()) + 1 == center_before,
                   "auto marking suppression was not restored");

  const auto& area = *road_test_view::junctions(state.derived()).front();
  ROAD_TEST_EXPECT(road_test_view::gates_of(area).size() >= 2, "junction override test needs two gates");
  JunctionMarkingOverride override{};
  override.id = 9001;
  override.node_id = area.node_id;
  override.source = JunctionMarkingEndpoint{area.approaches[0].gate.approach, 200, MarkingRole::kCenterLine};
  override.action = JunctionMarkingAction::kConnectToApproach;
  override.target = JunctionMarkingEndpoint{area.approaches[1].gate.approach, 200, MarkingRole::kCenterLine};
  SavedRoadGraph override_graph = state.graph();
  override_graph.junction_marking_overrides.insert(override);
  const auto overridden = city::road::generation::generate_road(override_graph);
  ROAD_TEST_EXPECT(overridden.ok, overridden.error);
  ROAD_TEST_EXPECT(0 < road_test_view::count_marking_lines(overridden.value, [](const auto& path) {
                                 return path.owner.kind == MarkingOwner::Kind::kJunction &&
                                        path.role == MarkingRole::kCenterLine &&
                                        path.points.size() == 2;
                               }),
                   "explicit junction marking override did not create a junction-owned path");
  ROAD_TEST_EXPECT(0 == road_test_view::count_marking_lines(state.derived(), [](const auto& path) {
                                  return path.owner.kind == MarkingOwner::Kind::kJunction &&
                                         path.role == MarkingRole::kCenterLine;
                                }),
                   "a junction-owned center path appeared without an override");

  // The boundary policy lives on the shared section template, so editing the
  // template is what turns a center line off and on.
  auto without_center = road_fixture::BidirectionalLayout(section);
  without_center.boundaries[2].marking = AutoMarkingPolicy{};
  const auto disabled =
      state.EditRoadLayoutTemplate(city::road::EditRoadLayoutTemplateRequest{without_center});
  ROAD_TEST_EXPECT(disabled.ok, disabled.error);
  ROAD_TEST_EXPECT(0 == road_test_view::count_marking_lines(state.derived(), [](const auto& path) {
                                  return path.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                                         path.role == MarkingRole::kCenterLine;
                                }),
                   "disabling the boundary policy did not remove center line tracks");
  const auto reenabled = state.EditRoadLayoutTemplate(
      city::road::EditRoadLayoutTemplateRequest{road_fixture::BidirectionalLayout(section)});
  ROAD_TEST_EXPECT(reenabled.ok, reenabled.error);
  ROAD_TEST_EXPECT(center_paths() == center_before,
                   "restoring the boundary policy did not restore center line tracks");
  auto unknown_style_template = road_fixture::BidirectionalLayout(section);
  unknown_style_template.boundaries[2].marking =
      AutoMarkingPolicy{true, MarkingRole::kCenterLine,
                        city::road::MarkingStyleId{9999},
                        MarkingPlacement::kCenter, {}};
  const auto unknown_style = state.EditRoadLayoutTemplate(
      city::road::EditRoadLayoutTemplateRequest{unknown_style_template});
  ROAD_TEST_EXPECT(!unknown_style.ok && unknown_style.failure_category == CommitFailureCategory::kInvalidInput,
                   "unknown boundary marking style was not validation rejected");
  return true;
}

// A boundary line is identified by its owner segment and boundary ID.
const city::road::DerivedMarking* find_boundary_line(const city::road::DerivedRoad& derived,
                                                     city::road::RoadSegmentId segment_id,
                                                     std::uint64_t boundary_id) {
  for (const auto* marking : road_test_view::marking_lines(derived)) {
    if (marking->owner.kind == city::road::MarkingOwner::Kind::kRoadSegment &&
        marking->owner.segment_id == segment_id &&
        marking->boundary_id == boundary_id) {
      return marking;
    }
  }
  return nullptr;
}

bool M1_lane_side_requests_share_one_boundary_line(std::string& failure) {
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(
      city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), section});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const std::size_t baseline = road_test_view::marking_lines(state.derived()).size();
  const AutoMarkingPolicy center{true, MarkingRole::kCenterLine,
                                 builtin_marking_styles::kCenterLine,
                                 MarkingPlacement::kCenter, {0.20}};
  // Both lanes request the same line on the boundary they share.
  auto shared_request = road_fixture::BidirectionalLayout(section);
  shared_request.strips[1].side_marking.right = center;
  shared_request.strips[2].side_marking.left = center;
  const auto merged =
      state.EditRoadLayoutTemplate(city::road::EditRoadLayoutTemplateRequest{shared_request});
  ROAD_TEST_EXPECT(merged.ok, merged.error);
  ROAD_TEST_EXPECT(road_test_view::marking_lines(state.derived()).size() == baseline,
                   "duplicate lane side requests did not merge into one line");

  const auto saved_before = state.Save();
  ROAD_TEST_EXPECT(saved_before.ok, saved_before.error);
  auto conflicting_request = shared_request;
  conflicting_request.strips[2].side_marking.left =
      AutoMarkingPolicy{true, MarkingRole::kLaneSeparator,
                        builtin_marking_styles::kWhiteDashed,
                        MarkingPlacement::kCenter, {0.15, 6.0, 9.0}};
  const auto conflict = state.EditRoadLayoutTemplate(
      city::road::EditRoadLayoutTemplateRequest{conflicting_request});
  ROAD_TEST_EXPECT(!conflict.ok && conflict.failure_category == CommitFailureCategory::kNotImplemented,
                   "conflicting lane side requests were not unsupported");
  const auto saved_after = state.Save();
  ROAD_TEST_EXPECT(saved_after.ok && saved_after.value == saved_before.value,
                   "conflicting request mutated authoritative state");

  const auto reloaded = RoadState::Load(saved_before.value);
  ROAD_TEST_EXPECT(reloaded.ok, reloaded.error);
  ROAD_TEST_EXPECT(road_test_view::marking_lines(reloaded.value.derived()).size() == baseline,
                   "lane side policy did not survive save and load");
  return true;
}

bool M1_outer_lane_side_request_paints_the_road_end(std::string& failure) {
  RoadState state{};
  const auto no_left_sidewalk = road_fixture::AddLayout(state, road_fixture::AsymmetricLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(
      city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), no_left_sidewalk});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  ROAD_TEST_EXPECT(find_boundary_line(state.derived(), segment.value, 1) == nullptr,
                   "the road end carried a line nobody asked for");
  const AutoMarkingPolicy edge{true, MarkingRole::kCarriagewayEdge,
                               builtin_marking_styles::kWhiteSolid,
                               MarkingPlacement::kInside, {0.15}};
  auto outermost = road_fixture::AsymmetricLayout(no_left_sidewalk);
  outermost.strips.front().side_marking.left = edge;
  const auto request =
      state.EditRoadLayoutTemplate(city::road::EditRoadLayoutTemplateRequest{outermost});
  ROAD_TEST_EXPECT(request.ok, request.error);
  ROAD_TEST_EXPECT(find_boundary_line(state.derived(), segment.value, 1) != nullptr,
                   "the outer lane side request painted no line at the road end");

  auto sidewalk_request = road_fixture::BidirectionalLayout(section);
  sidewalk_request.strips.front().side_marking.right = edge;
  const auto non_carriageway = state.EditRoadLayoutTemplate(
      city::road::EditRoadLayoutTemplateRequest{sidewalk_request});
  ROAD_TEST_EXPECT(!non_carriageway.ok && non_carriageway.failure_category == CommitFailureCategory::kInvalidInput,
                   "lane side policy on a sidewalk band was not rejected");
  return true;
}

bool M3_lane_count_change_begins_and_terminates_lines(std::string& failure) {
  // The roads run along +X from the origin, so a point's x is its distance.
  {
    RoadState state{};
    const auto three_lane = road_fixture::AddLayout(state, road_fixture::ExtraLaneLayout(0));
    const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    const auto segment = state.AddSegment(
        city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), section});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    const auto* corridor = FindCorridorForSegment(state.graph(), segment.value);
    ROAD_TEST_EXPECT(corridor != nullptr, "lane addition corridor is missing");
    city::road::AddLaneRequest request{};
    request.corridor_id = corridor->id;
    request.direction = city::road::LaneTravelDirection::kAlongSegment;
    request.side = city::road::RoadSide::kLeft;
    ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 50.0),
                     "lane addition range could not be resolved");
    request.lane_width_m = 3.0;
    const auto added = state.AddLane(request);
    ROAD_TEST_EXPECT(added.ok, added.error);

    // Template 1 has no lane separator, so the dashed line is the divider the
    // added lane brought with it.
    const auto* divider = road_test_view::find_marking_line(
        state.derived(), [&segment](const auto& marking) {
          return marking.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                 marking.owner.segment_id == segment.value &&
                 marking.role == MarkingRole::kLaneSeparator;
        });
    ROAD_TEST_EXPECT(divider != nullptr, "added lane divider produced no marking line");
    ROAD_TEST_EXPECT(divider->points.front().x > 20.0,
                     "added lane divider began before its lane existed");
    ROAD_TEST_EXPECT(divider->points.back().x > 70.0,
                     "added lane divider did not continue to the segment end");

    const auto* kept = find_boundary_line(state.derived(), segment.value, 200);
    ROAD_TEST_EXPECT(kept != nullptr, "existing lane divider lost its marking line");
    ROAD_TEST_EXPECT(kept->points.front().x < 1e-6 && kept->points.back().x > 79.0,
                     "existing lane divider did not continue across the transition");
  }

  {
    // A lane reduction has no public operation, so it is generated from the
    // saved transition that expresses one.
    RoadState authored{};
    const auto three_lane = road_fixture::AddLayout(authored, road_fixture::ExtraLaneLayout(0));
    const auto two_lane = road_fixture::AddLayout(authored, road_fixture::BidirectionalLayout(0));
    const auto segment = authored.AddSegment(
        city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), three_lane});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    SavedRoadGraph graph = authored.graph();
    attach_transition(
        graph, segment.value,
        RoadLayoutTransition{9001, three_lane, two_lane,
                          DistanceRef{DistanceRefKind::kFromStart, 30.0},
                          DistanceRef{DistanceRefKind::kFromStart, 60.0},
                          TransitionAnchor::kCenter, 0,
                          {RoadLayoutTransitionRule{35, TransitionAction::kTaperOut}}});
    const auto generated = city::road::generation::generate_road(graph);
    ROAD_TEST_EXPECT(generated.ok, generated.error);

    const auto* removed = find_boundary_line(generated.value, segment.value, 250);
    ROAD_TEST_EXPECT(removed != nullptr, "removed lane divider produced no marking line");
    ROAD_TEST_EXPECT(removed->points.back().x < 60.0,
                     "removed lane divider survived past its lane");
    ROAD_TEST_EXPECT(removed->points.front().x < 1e-6,
                     "removed lane divider did not start at the segment start");

    const auto* kept = find_boundary_line(generated.value, segment.value, 200);
    ROAD_TEST_EXPECT(kept != nullptr, "existing lane divider lost its marking line");
    ROAD_TEST_EXPECT(kept->points.back().x > 79.0,
                     "existing lane divider did not continue across the reduction");
  }
  return true;
}

bool M6_transition_without_boundary_mapping_is_unsupported(std::string& failure) {
  RoadState authored{};
  const auto authored_section = road_fixture::AddLayout(authored, road_fixture::BidirectionalLayout(0));
  auto role_changed = road_fixture::BidirectionalLayout(0);
  role_changed.boundaries[2].role = BoundaryRole::kMedianEdge;
  const auto target = authored.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{role_changed});
  ROAD_TEST_EXPECT(target.ok, target.error);
  const auto segment = authored.AddSegment(
      city::road::AddSegmentRequest{MakePath({MakeLine({0.0, 0.0}, {60.0, 0.0})}), authored_section});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const SavedRoadGraph without_transition = authored.graph();
  ROAD_TEST_EXPECT(city::road::generation::generate_road(without_transition).ok,
                   "M6 fixture did not generate before the transition was added");

  SavedRoadGraph graph = without_transition;
  attach_transition(
      graph, segment.value,
      RoadLayoutTransition{9001, authored_section, target.value,
                        DistanceRef{DistanceRefKind::kFromStart, 10.0},
                        DistanceRef{DistanceRefKind::kFromStart, 40.0},
                        TransitionAnchor::kCenter, 0,
                        {RoadLayoutTransitionRule{20, TransitionAction::kContinue}}});
  const auto generated = city::road::generation::generate_road(graph);
  ROAD_TEST_EXPECT(!generated.ok && generated.failure_category == CommitFailureCategory::kNotImplemented,
                   "boundary role change was not reported as unsupported");
  return true;
}

bool RSL_section_axes_and_shoulder_are_independent(std::string& failure) {
  const auto shoulder = road_fixture::ShoulderedLayout(0);
  ROAD_TEST_EXPECT(shoulder.strips.size() == 6,
                   "shouldered template does not contain independent shoulder strips");
  ROAD_TEST_EXPECT(
      shoulder.strips[1].function == StripFunction::kShoulder &&
          shoulder.strips[1].style_id == builtin_surface_styles::kAsphalt &&
          shoulder.strips[2].function == StripFunction::kCarriageway &&
          shoulder.strips[2].style_id == builtin_surface_styles::kAsphalt,
      "strip function is still inferred from surface style");
  ROAD_TEST_EXPECT(shoulder.lane_bands.size() == 2 &&
                       shoulder.lane_bands[0].surface_strip_id == 20 &&
                       shoulder.lane_bands[1].surface_strip_id == 30,
                   "lane allocation is not independent from physical strips");

  RoadState state{};
  const auto shouldered = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), shouldered});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto marking_count = [&](std::uint64_t boundary_id) {
    return std::count_if(
        state.derived().markings.begin(), state.derived().markings.end(),
        [segment_id = segment.value, boundary_id](const auto& marking) {
          return marking.owner.kind == MarkingOwner::Kind::kRoadSegment &&
                 marking.owner.segment_id == segment_id &&
                 marking.boundary_id == boundary_id;
        });
  };
  ROAD_TEST_EXPECT(marking_count(150) == 1 && marking_count(250) == 1,
                   "outer lines are not anchored to carriageway/shoulder boundaries");
  ROAD_TEST_EXPECT(marking_count(100) == 0 && marking_count(300) == 0,
                   "curb boundaries are still used as shoulder spacing");

  city::road::RoadLayoutTemplate continuous{};
  continuous.junction_paint = road_fixture::PaintAtJunctions();
  continuous.road_class = city::road::RoadClass::kLocal;
  continuous.boundaries = road_fixture::WithPlainEnds({});
  continuous.strips = {
      {10, StripFunction::kCarriageway, 6.0, 0.0,
       builtin_surface_styles::kMedian},
  };
  continuous.lane_bands = {
      {100, 10, 0.0, 3.0},
      {200, 10, 3.0, 6.0},
  };
  continuous.alignment_offset_from_left_m =
      road_fixture::CentredAlignmentOffset(continuous);
  const auto template_id =
      state.AddRoadLayoutTemplate(city::road::AddRoadLayoutTemplateRequest{
          std::move(continuous)});
  ROAD_TEST_EXPECT(template_id.ok, template_id.error);
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto restored = std::find_if(
      loaded.value.graph().layout_templates.begin(),
      loaded.value.graph().layout_templates.end(),
      [id = template_id.value](const auto& section) {
        return section.id == id;
      });
  ROAD_TEST_EXPECT(
      restored != loaded.value.graph().layout_templates.end() &&
          restored->strips.size() == 1 &&
          restored->lane_bands.size() == 2 &&
          restored->strips.front().function == StripFunction::kCarriageway &&
          restored->strips.front().style_id ==
              builtin_surface_styles::kMedian,
      "one physical strip with multiple lane bands did not round-trip");
  return true;
}

// A drawn interval must bend one way only. An interval that leaves in one
// heading and arrives along its own chord reverses its bend in the middle,
// which is the S the curve tool used to draw.
bool CRV_drawn_curve_bends_one_way_per_interval(std::string& failure) {
  const auto turn_sign_flips = [](const city::road::BezierSpan& span) {
    const auto first_derivative = [&span](double t) {
      const double u = 1.0 - t;
      return Vec2d{3.0 * u * u * (span.p1.x - span.p0.x) + 6.0 * u * t * (span.p2.x - span.p1.x) +
                       3.0 * t * t * (span.p3.x - span.p2.x),
                   3.0 * u * u * (span.p1.y - span.p0.y) + 6.0 * u * t * (span.p2.y - span.p1.y) +
                       3.0 * t * t * (span.p3.y - span.p2.y)};
    };
    const auto second_derivative = [&span](double t) {
      const double u = 1.0 - t;
      return Vec2d{6.0 * u * (span.p2.x - 2.0 * span.p1.x + span.p0.x) +
                       6.0 * t * (span.p3.x - 2.0 * span.p2.x + span.p1.x),
                   6.0 * u * (span.p2.y - 2.0 * span.p1.y + span.p0.y) +
                       6.0 * t * (span.p3.y - 2.0 * span.p2.y + span.p1.y)};
    };
    int flips = 0;
    int previous = 0;
    for (int sample = 0; sample <= 20; ++sample) {
      const double t = sample / 20.0;
      const Vec2d d1 = first_derivative(t);
      const Vec2d d2 = second_derivative(t);
      const double turn = d1.x * d2.y - d1.y * d2.x;
      if (std::abs(turn) < 1e-9) continue;
      const int sign = turn > 0.0 ? 1 : -1;
      if (previous != 0 && sign != previous) ++flips;
      previous = sign;
    }
    return flips;
  };

  // A hand-drawn arc: every point turns the same way.
  const std::array<Vec2d, 5> points{Vec2d{0.0, 0.0}, Vec2d{40.0, 0.0}, Vec2d{70.0, 22.0},
                                    Vec2d{86.0, 54.0}, Vec2d{88.0, 90.0}};
  RoadState state{};
  const auto section = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest first{};
  first.alignment = MakePath({MakeLine(points[0], points[1])});
  first.layout_template = section;
  first.intent = city::road::SegmentShapeIntent::kCurve;
  const auto added = state.AddSegment(first);
  ROAD_TEST_EXPECT(added.ok, added.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), added.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "drawn curve corridor is missing");
  const city::road::RoadCorridorId corridor_id = corridor->id;

  city::road::RoadSegmentId last_segment = added.value;
  for (std::size_t index = 1; index + 1 < points.size(); ++index) {
    const auto previous = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [last_segment](const auto& segment) { return segment.id == last_segment; });
    ROAD_TEST_EXPECT(previous != state.graph().segments.end(), "drawn curve terminal segment is missing");
    city::road::ExtendCorridorFromEndRequest extension{};
    extension.corridor_id = corridor_id;
    extension.endpoint_node_id = previous->node_b;
    extension.extension = city::road::PreviewDrawnInterval(
        state.graph(), corridor_id, previous->node_b, points[index],
        points[index + 1], city::road::SegmentShapeIntent::kCurve);
    extension.layout_template = section;
    extension.intent = city::road::SegmentShapeIntent::kCurve;
    const auto extended = state.ExtendCorridorFromEnd(extension);
    ROAD_TEST_EXPECT(extended.ok, extended.error);
    last_segment = extended.value;
  }

  for (const auto& segment : state.graph().segments) {
    const Path* alignment = FindCanonicalAlignment(state.derived(), segment.id);
    ROAD_TEST_EXPECT(alignment != nullptr, "drawn curve alignment is missing");
    for (const auto& span : alignment->spans) {
      ROAD_TEST_EXPECT(turn_sign_flips(span) == 0,
                       "drawn interval reverses its bend: segment " + std::to_string(segment.id));
    }
  }

  // Consecutive intervals meet without a corner, so the drawn road reads as one
  // continuous curve rather than a chain of hinges.
  for (const auto& connection : state.derived().connections) {
    ROAD_TEST_EXPECT(connection.kind != city::road::NodeConnectionKind::kCorner,
                     "drawn curve produced a corner between two intervals");
  }
  return true;
}

bool CRV_control_handles_are_the_tangent_authority(std::string& failure) {
  const Path straight = MakePath({MakeLine({0.0, 0.0}, {10.0, 0.0})});
  const Path curve = MakePath(
      {MakeBezier({10.0, 0.0}, {14.0, 0.0}, {18.0, 4.0}, {20.0, 10.0})});
  const auto straight_length = PathLength(straight);
  ROAD_TEST_EXPECT(straight_length.ok, straight_length.error);
  const auto straight_tangent = city::road::internal::tangent_at(
      straight, straight_length.value);
  const auto curve_tangent = city::road::internal::tangent_at(curve, 0.0);
  ROAD_TEST_EXPECT(straight_tangent.ok && curve_tangent.ok,
                   "straight-to-curve endpoint tangent is missing");
  ROAD_TEST_EXPECT(
      std::abs(straight_tangent.value.x - 1.0) <= 1e-12 &&
          std::abs(straight_tangent.value.y) <= 1e-12 &&
          std::abs(curve_tangent.value.x - 1.0) <= 1e-12 &&
          std::abs(curve_tangent.value.y) <= 1e-12,
      "endpoint tangent does not follow its cubic control handle");

  const auto offset_point = [](Vec2d point, Vec2d tangent, double lateral_m) {
    return Vec2d{point.x - tangent.y * lateral_m,
                 point.y + tangent.x * lateral_m};
  };
  const Vec2d straight_left =
      offset_point({10.0, 0.0}, straight_tangent.value, 4.0);
  const Vec2d curve_left =
      offset_point({10.0, 0.0}, curve_tangent.value, 4.0);
  ROAD_TEST_EXPECT(std::hypot(straight_left.x - curve_left.x,
                              straight_left.y - curve_left.y) <= 1e-12,
                   "straight-to-curve left edge is discontinuous");

  const Path reversed_curve = MakePath(
      {MakeBezier({20.0, 10.0}, {18.0, 4.0}, {14.0, 0.0}, {10.0, 0.0})});
  const auto reversed_length = PathLength(reversed_curve);
  ROAD_TEST_EXPECT(reversed_length.ok, reversed_length.error);
  const auto reversed_tangent = city::road::internal::tangent_at(
      reversed_curve, reversed_length.value);
  ROAD_TEST_EXPECT(
      reversed_tangent.ok &&
          std::abs(reversed_tangent.value.x + curve_tangent.value.x) <= 1e-12 &&
          std::abs(reversed_tangent.value.y + curve_tangent.value.y) <= 1e-12,
      "reversing the same cubic changed its endpoint tangent geometry");

  const Path internal = MakePath(
      {MakeLine({0.0, 0.0}, {10.0, 0.0}),
       MakeBezier({10.0, 0.0}, {14.0, 0.0}, {18.0, 4.0}, {20.0, 10.0})});
  const auto internal_tangent =
      city::road::internal::tangent_at(internal, straight_length.value);
  ROAD_TEST_EXPECT(
      internal_tangent.ok && std::abs(internal_tangent.value.x - 1.0) <= 1e-12 &&
          std::abs(internal_tangent.value.y) <= 1e-12,
      "a G1 internal span knot was averaged across both spans");
  return true;
}

bool CRV_explicit_extension_controls_are_not_rewritten(std::string& failure) {
  RoadState state{};
  const auto layout =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeBezier({0.0, 0.0}, {5.0, 0.0}, {10.0, 5.0},
                           {10.0, 10.0})}),
      layout, city::road::SegmentShapeIntent::kCurve});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto* corridor = FindCorridorForSegment(state.graph(), first.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "curve corridor is missing");
  const RoadNodeId endpoint = state.graph().segments.front().node_b;
  const Path explicit_curve = MakePath(
      {MakeBezier({10.0, 10.0}, {15.0, 10.0}, {20.0, 15.0}, {20.0, 20.0})});
  const auto extended = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor->id, endpoint, explicit_curve, layout,
          city::road::SegmentShapeIntent::kCurve});
  ROAD_TEST_EXPECT(extended.ok, extended.error);
  const RoadSegment* stored = nullptr;
  for (const RoadSegment& segment : state.graph().segments) {
    if (segment.id == extended.value) stored = &segment;
  }
  ROAD_TEST_EXPECT(stored != nullptr, "explicit curve extension is missing");
  const auto alignment = city::road::DeriveCanonicalAlignment(
      {10.0, 10.0}, {20.0, 20.0}, stored->shape);
  ROAD_TEST_EXPECT(alignment.ok && alignment.value.spans.size() == 1,
                   "explicit curve extension has no canonical span");
  const auto same_point = [](Vec2d a, Vec2d b) {
    return a.x == b.x && a.y == b.y;
  };
  const auto& actual = alignment.value.spans.front();
  const auto& expected = explicit_curve.spans.front();
  ROAD_TEST_EXPECT(same_point(actual.p0, expected.p0) &&
                       same_point(actual.p1, expected.p1) &&
                       same_point(actual.p2, expected.p2) &&
                       same_point(actual.p3, expected.p3),
                   "curve extension rewrote user control points");

  RoadState straight_state{};
  const auto straight_layout = road_fixture::AddLayout(
      straight_state, road_fixture::BidirectionalLayout(0));
  const auto straight = straight_state.AddSegment(
      city::road::AddSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {10.0, 0.0})}), straight_layout});
  ROAD_TEST_EXPECT(straight.ok, straight.error);
  const auto* straight_corridor =
      FindCorridorForSegment(straight_state.graph(), straight.value);
  ROAD_TEST_EXPECT(straight_corridor != nullptr,
                   "straight predecessor corridor is missing");
  const RoadNodeId straight_endpoint =
      straight_state.graph().segments.front().node_b;
  const Path preview = city::road::PreviewDrawnInterval(
      straight_state.graph(), straight_corridor->id, straight_endpoint,
      {10.0, 0.0}, {20.0, 10.0},
      city::road::SegmentShapeIntent::kCurve);
  const Vec2d preview_tangent{
      preview.spans.front().p1.x - preview.spans.front().p0.x,
      preview.spans.front().p1.y - preview.spans.front().p0.y};
  ROAD_TEST_EXPECT(preview_tangent.x > 0.0 &&
                       std::abs(preview_tangent.y) <= 1e-12,
                   "curve preview did not inherit a straight predecessor tangent");
  return true;
}

// --- Layout alignment origin -------------------------------------------------
// The layout says how far the alignment sits from its left outer end, so a
// layout that gains width on one side moves only that side, and the alignment
// itself stays on the segment path.

city::road::RoadLayoutTemplate OffCentreLayout(double alignment_offset_m) {
  city::road::RoadLayoutTemplate layout = road_fixture::BidirectionalLayout(0);
  layout.alignment_offset_from_left_m = alignment_offset_m;
  return layout;
}

std::optional<double> boundary_lateral(const city::road::SectionEvaluation& section,
                                       BoundaryId id) {
  std::optional<double> found{};
  for (const auto& boundary : section.boundaries) {
    if (boundary.boundary_id != id) continue;
    if (!found.has_value() || boundary.lateral_m < *found) found = boundary.lateral_m;
  }
  return found;
}

std::vector<double> section_laterals(const RoadState& state) {
  std::vector<double> out{};
  for (const auto* section : road_test_view::sections(state.derived())) {
    for (const auto& boundary : section->boundaries) out.push_back(boundary.lateral_m);
  }
  return out;
}

bool draw_straight_road(RoadState& state, city::road::RoadLayoutTemplateId layout,
                        double length_m) {
  const auto added = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {length_m, 0.0})}), layout});
  return added.ok;
}

bool layout_alignment_origin_measures_from_the_left_outer_end(std::string& failure) {
  // Bidirectional: 2 + 0.2 + 3 + 0 + 3 + 0.2 + 2 = 10.4m wide.
  RoadState centred{};
  const auto centred_layout =
      road_fixture::AddLayout(centred, road_fixture::BidirectionalLayout(0));
  ROAD_TEST_EXPECT(centred_layout != 0, "centred layout was rejected");
  ROAD_TEST_EXPECT(draw_straight_road(centred, centred_layout, 60.0),
                   "centred road could not be drawn");
  const auto centred_sections = road_test_view::sections(centred.derived());
  ROAD_TEST_EXPECT(!centred_sections.empty(), "centred road has no sections");
  for (const auto* section : centred_sections) {
    ROAD_TEST_EXPECT(std::abs(section->boundaries.front().lateral_m + 5.0) < 1e-12 &&
                         std::abs(section->boundaries.back().lateral_m - 5.0) < 1e-12,
                     "a symmetric layout no longer reaches 5.0m each way");
    const auto divider = boundary_lateral(*section, 200);
    ROAD_TEST_EXPECT(divider.has_value() && std::abs(*divider) < 1e-12,
                     "a symmetric layout no longer puts its divider on the alignment");
  }

  // The same layout with the alignment 3m from its left outer end: the road is
  // the same width, it just sits differently against the path it was drawn on.
  RoadState off_centre{};
  const auto off_centre_layout =
      road_fixture::AddLayout(off_centre, OffCentreLayout(3.0));
  ROAD_TEST_EXPECT(off_centre_layout != 0, "off-centre layout was rejected");
  ROAD_TEST_EXPECT(draw_straight_road(off_centre, off_centre_layout, 60.0),
                   "off-centre road could not be drawn");
  const auto off_centre_sections = road_test_view::sections(off_centre.derived());
  ROAD_TEST_EXPECT(!off_centre_sections.empty(), "off-centre road has no sections");
  for (const auto* section : off_centre_sections) {
    ROAD_TEST_EXPECT(std::abs(section->boundaries.front().lateral_m + 3.0) < 1e-12 &&
                         std::abs(section->boundaries.back().lateral_m - 7.0) < 1e-12,
                     "the alignment offset did not decide where the layout starts");
  }

  // The alignment itself is the drawn path either way.
  const Path* centred_alignment = city::road::FindCanonicalAlignment(
      centred.derived(), centred.graph().segments.front().id);
  const Path* off_centre_alignment = city::road::FindCanonicalAlignment(
      off_centre.derived(), off_centre.graph().segments.front().id);
  ROAD_TEST_EXPECT(centred_alignment != nullptr && off_centre_alignment != nullptr,
                   "a drawn road has no canonical alignment");
  ROAD_TEST_EXPECT(
      centred_alignment->spans.size() == off_centre_alignment->spans.size(),
      "the alignment offset changed the alignment span count");
  for (std::size_t index = 0; index < centred_alignment->spans.size(); ++index) {
    const auto& a = centred_alignment->spans[index];
    const auto& b = off_centre_alignment->spans[index];
    ROAD_TEST_EXPECT(a.p0.x == b.p0.x && a.p0.y == b.p0.y && a.p3.x == b.p3.x &&
                         a.p3.y == b.p3.y,
                     "the alignment moved when the layout offset changed");
  }
  return true;
}

bool layout_widened_on_one_side_keeps_the_other_side_still(std::string& failure) {
  const auto laterals_for = [](const city::road::RoadLayoutTemplate& layout,
                               std::vector<double>& out) {
    RoadState state{};
    const auto id = road_fixture::AddLayout(state, layout);
    if (id == 0 || !draw_straight_road(state, id, 60.0)) return false;
    const auto sections = road_test_view::sections(state.derived());
    if (sections.empty()) return false;
    out.clear();
    for (const auto& boundary : sections.front()->boundaries)
      out.push_back(boundary.lateral_m);
    return true;
  };

  std::vector<double> base{};
  ROAD_TEST_EXPECT(laterals_for(road_fixture::BidirectionalLayout(0), base),
                   "base layout could not be drawn");
  ROAD_TEST_EXPECT(base.size() >= 4, "base layout has too few boundary samples");

  // The left walkway grows by 1m and the alignment keeps its distance to the
  // right end, so only the left outer end moves.
  city::road::RoadLayoutTemplate wider_left = road_fixture::BidirectionalLayout(0);
  wider_left.strips.front().width_m += 1.0;
  wider_left.alignment_offset_from_left_m += 1.0;
  std::vector<double> left{};
  ROAD_TEST_EXPECT(laterals_for(wider_left, left), "left-widened layout could not be drawn");
  ROAD_TEST_EXPECT(left.size() == base.size(),
                   "widening one side changed the boundary sample count");
  ROAD_TEST_EXPECT(std::abs((left.front() - base.front()) + 1.0) < 1e-12,
                   "the widened left end did not move outward by its own width");
  for (std::size_t index = 1; index < base.size(); ++index) {
    ROAD_TEST_EXPECT(std::abs(left[index] - base[index]) < 1e-12,
                     "widening the left side moved a boundary on the other side");
  }

  // The right walkway grows by 1m and the alignment keeps its distance to the
  // left end, so only the right outer end moves.
  city::road::RoadLayoutTemplate wider_right = road_fixture::BidirectionalLayout(0);
  wider_right.strips.back().width_m += 1.0;
  std::vector<double> right{};
  ROAD_TEST_EXPECT(laterals_for(wider_right, right), "right-widened layout could not be drawn");
  ROAD_TEST_EXPECT(right.size() == base.size(),
                   "widening one side changed the boundary sample count");
  ROAD_TEST_EXPECT(std::abs((right.back() - base.back()) - 1.0) < 1e-12,
                   "the widened right end did not move outward by its own width");
  for (std::size_t index = 0; index + 1 < base.size(); ++index) {
    ROAD_TEST_EXPECT(std::abs(right[index] - base[index]) < 1e-12,
                     "widening the right side moved a boundary on the other side");
  }
  return true;
}

bool add_lane_on_either_side_keeps_existing_lanes_still(std::string& failure) {
  for (const city::road::RoadSide side :
       {city::road::RoadSide::kLeft, city::road::RoadSide::kRight}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    const auto* corridor = city::road::FindCorridorForSegment(state.graph(), segment.value);
    ROAD_TEST_EXPECT(corridor != nullptr, "added lane fixture corridor is missing");

    // The new lane goes next to the outermost lane on the chosen side, so
    // everything from there to the far outer end keeps its lateral position.
    const std::vector<BoundaryId> held =
        side == city::road::RoadSide::kRight
            ? std::vector<BoundaryId>{250ULL, 300ULL}
            : std::vector<BoundaryId>{100ULL, 150ULL, 200ULL};
    const auto before_sections = road_test_view::sections(state.derived());
    ROAD_TEST_EXPECT(!before_sections.empty(), "added lane fixture has no sections");
    std::vector<double> before{};
    for (const BoundaryId id : held) {
      const auto lateral = boundary_lateral(*before_sections.front(), id);
      ROAD_TEST_EXPECT(lateral.has_value(), "added lane fixture boundary is missing");
      before.push_back(*lateral);
    }

    city::road::AddLaneRequest request{};
    request.corridor_id = corridor->id;
    request.direction = city::road::LaneTravelDirection::kAlongSegment;
    request.side = side;
    ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                     "added lane range could not be resolved");
    request.lane_width_m = 3.0;
    const auto added = state.AddLane(request);
    ROAD_TEST_EXPECT(added.ok, added.error);

    for (const auto* section : road_test_view::sections(state.derived())) {
      for (std::size_t index = 0; index < held.size(); ++index) {
        const auto lateral = boundary_lateral(*section, held[index]);
        ROAD_TEST_EXPECT(lateral.has_value() &&
                             std::abs(*lateral - before[index]) < 1e-9,
                         "adding a lane moved boundary " +
                             std::to_string(held[index]) + " on the other side");
      }
    }
  }
  return true;
}

bool layout_alignment_basis_is_continuous_across_a_transition(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  const auto* corridor = city::road::FindCorridorForSegment(state.graph(), segment.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "transition fixture corridor is missing");

  city::road::AddLaneRequest request{};
  request.corridor_id = corridor->id;
  request.direction = city::road::LaneTravelDirection::kAlongSegment;
  request.side = city::road::RoadSide::kLeft;
  ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                   "transition range could not be resolved");
  request.lane_width_m = 3.0;
  ROAD_TEST_EXPECT(state.AddLane(request).ok, "transition lane was not added");

  // The offset in force at a distance is what the left outer end reports. It
  // has to grow with the road rather than jump back to half the total width.
  const auto sections = road_test_view::sections(state.derived());
  ROAD_TEST_EXPECT(sections.size() >= 3, "transition produced too few sections");
  double previous = -sections.front()->boundaries.front().lateral_m;
  double widest = 0.0;
  for (const auto* section : sections) {
    const double offset = -section->boundaries.front().lateral_m;
    const double width = section->boundaries.back().lateral_m -
                         section->boundaries.front().lateral_m;
    ROAD_TEST_EXPECT(std::abs(offset - previous) < 1e-9,
                     "the alignment basis jumped across the transition");
    widest = std::max(widest, width);
    previous = offset;
  }
  ROAD_TEST_EXPECT(widest > sections.front()->boundaries.back().lateral_m -
                                 sections.front()->boundaries.front().lateral_m + 1e-9,
                   "the transition never widened the road");
  ROAD_TEST_EXPECT(std::abs(previous * 2.0 - widest) > 1e-6,
                   "the widened road was recentred on half its total width");
  return true;
}

bool off_centre_layout_keeps_its_alignment_through_a_junction(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, OffCentreLayout(3.0));
  ROAD_TEST_EXPECT(layout != 0, "off-centre junction layout was rejected");
  const auto first = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, first.value,
          40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1, "the three roads did not form one junction");

  for (const auto& gate : road_test_view::gates_of(*junctions.front())) {
    ROAD_TEST_EXPECT(!gate.boundaries.empty(), "a junction gate carries no section");
    const double left = gate.boundaries.front().lateral_m;
    const double right = gate.boundaries.back().lateral_m;
    ROAD_TEST_EXPECT(std::abs(left + 3.0) < 1e-9 && std::abs(right - 7.0) < 1e-9,
                     "a junction gate re-measured the layout from somewhere else");
    ROAD_TEST_EXPECT(std::abs((left + right) * 0.5) > 1e-6,
                     "the off-centre layout was recentred between its outer edges");
  }
  return true;
}

bool saved_layout_alignment_offset_survives_reload(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, OffCentreLayout(3.0));
  ROAD_TEST_EXPECT(layout != 0, "off-centre layout was rejected");
  ROAD_TEST_EXPECT(draw_straight_road(state, layout, 60.0), "off-centre road could not be drawn");
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto& restored = loaded.value.graph().layout_templates;
  ROAD_TEST_EXPECT(restored.size() == 1 &&
                       restored.front().alignment_offset_from_left_m == 3.0,
                   "the saved alignment offset did not come back");
  ROAD_TEST_EXPECT(section_laterals(state) == section_laterals(loaded.value),
                   "reloading an off-centre road produced different geometry");
  const auto saved_again = loaded.value.Save();
  ROAD_TEST_EXPECT(saved_again.ok && saved_again.value == saved.value,
                   "an off-centre road did not save back bit-identically");
  return true;
}

bool junction_corner_radius_is_authoritative_and_inherited(std::string& failure) {
  RoadState state{};
  const auto layout =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  ROAD_TEST_EXPECT(layout != 0, "corner-radius section was rejected");

  city::road::AddSegmentRequest base_request{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout};
  base_request.corner_radius_m = 7.0;
  const auto base = state.AddSegment(std::move(base_request));
  ROAD_TEST_EXPECT(base.ok, base.error);

  city::road::AddSegmentConnectedToSegmentRequest branch_request{
      MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value,
      40.0};
  branch_request.corner_radius_m = 7.0;
  const auto branch =
      state.AddSegmentConnectedToSegment(std::move(branch_request));
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  ROAD_TEST_EXPECT(state.graph().segments.size() == 3,
                   "branch split did not produce three local segments");
  for (const auto& segment : state.graph().segments) {
    ROAD_TEST_EXPECT(segment.corner_radius_m == 7.0,
                     "new or split road lost its corner radius");
  }
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "corner-radius roads did not form one junction");
  ROAD_TEST_EXPECT(
      junctions.front()->junction_corners.size() == 3 &&
          std::all_of(junctions.front()->junction_corners.begin(),
                      junctions.front()->junction_corners.end(),
                      [](const auto& corner) { return corner.radius_m == 7.0; }),
      "junction corner pairs ignored the saved road radius");

  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  for (const auto& segment : loaded.value.graph().segments) {
    ROAD_TEST_EXPECT(segment.corner_radius_m == 7.0,
                     "saved corner radius did not survive load");
  }
  const auto saved_again = loaded.value.Save();
  ROAD_TEST_EXPECT(saved_again.ok && saved_again.value == saved.value,
                   "corner-radius archive was not byte stable");
  return true;
}

bool corner_radius_extension_validation_and_mixed_resolution(std::string& failure) {
  RoadState state{};
  const auto layout =
      road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  ROAD_TEST_EXPECT(layout != 0, "radius extension section was rejected");
  city::road::AddSegmentRequest first_request{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), layout};
  first_request.corner_radius_m = 6.0;
  const auto first = state.AddSegment(std::move(first_request));
  ROAD_TEST_EXPECT(first.ok, first.error);
  const auto* corridor = city::road::FindCorridorForSegment(state.graph(), first.value);
  ROAD_TEST_EXPECT(corridor != nullptr, "radius extension corridor is missing");
  const auto first_segment_it = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&first](const RoadSegment& segment) { return segment.id == first.value; });
  ROAD_TEST_EXPECT(first_segment_it != state.graph().segments.end(),
                   "radius extension source is missing");
  const auto extended = state.ExtendCorridorFromEnd(
      city::road::ExtendCorridorFromEndRequest{
          corridor->id, first_segment_it->node_b,
          MakePath({MakeLine({40.0, 0.0}, {40.0, 40.0})}), layout});
  ROAD_TEST_EXPECT(extended.ok, extended.error);
  const auto extension_it = std::find_if(
      state.graph().segments.begin(), state.graph().segments.end(),
      [&extended](const RoadSegment& segment) {
        return segment.id == extended.value;
      });
  ROAD_TEST_EXPECT(extension_it != state.graph().segments.end() &&
                       extension_it->corner_radius_m == 6.0,
                   "corridor extension did not inherit the terminal radius");

  const auto saved_before_invalid = state.Save();
  ROAD_TEST_EXPECT(saved_before_invalid.ok, saved_before_invalid.error);
  city::road::AddSegmentRequest invalid_request{
      MakePath({MakeLine({80.0, 0.0}, {100.0, 0.0})}), layout};
  invalid_request.corner_radius_m = -1.0;
  const auto invalid = state.AddSegment(std::move(invalid_request));
  ROAD_TEST_EXPECT(!invalid.ok &&
                       invalid.failure_category ==
                           CommitFailureCategory::kInvalidInput,
                   "negative corner radius was not an input error");
  const auto saved_after_invalid = state.Save();
  ROAD_TEST_EXPECT(saved_after_invalid.ok &&
                       saved_after_invalid.value == saved_before_invalid.value,
                   "invalid corner radius mutated the road state");

  // A degree-two corner has one pair, so equal inherited values resolve once.
  const auto corners = road_test_view::corners(state.derived());
  ROAD_TEST_EXPECT(corners.size() == 1, "mixed-radius extension made no corner");
  ROAD_TEST_EXPECT(corners.front()->corner_radius_m == 6.0,
                   "equal inherited radii did not resolve deterministically");

  RoadState mixed{};
  const auto mixed_layout =
      road_fixture::AddLayout(mixed, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest mixed_base_request{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), mixed_layout};
  mixed_base_request.corner_radius_m = 3.0;
  const auto mixed_base = mixed.AddSegment(std::move(mixed_base_request));
  ROAD_TEST_EXPECT(mixed_base.ok, mixed_base.error);
  city::road::AddSegmentConnectedToSegmentRequest mixed_branch_request{
      MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), mixed_layout,
      mixed_base.value, 40.0};
  mixed_branch_request.corner_radius_m = 8.0;
  const auto mixed_branch = mixed.AddSegmentConnectedToSegment(
      std::move(mixed_branch_request));
  ROAD_TEST_EXPECT(mixed_branch.ok, mixed_branch.error);
  const auto mixed_junctions = road_test_view::junctions(mixed.derived());
  ROAD_TEST_EXPECT(
      mixed_junctions.size() == 1 &&
          std::all_of(mixed_junctions.front()->junction_corners.begin(),
                      mixed_junctions.front()->junction_corners.end(),
                      [](const auto& corner) { return corner.radius_m == 3.0; }),
      "mixed approach radii did not resolve per adjacent pair");

  RoadState reordered{};
  const auto reordered_layout = road_fixture::AddLayout(
      reordered, road_fixture::BidirectionalLayout(0));
  city::road::AddSegmentRequest north_request{
      MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), reordered_layout};
  north_request.corner_radius_m = 8.0;
  const auto north = reordered.AddSegment(std::move(north_request));
  ROAD_TEST_EXPECT(north.ok, north.error);
  const RoadNodeId node = reordered.graph().segments.front().node_a;
  for (const Path& path : {
           MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}),
           MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})})}) {
    city::road::AddSegmentConnectedToRequest request{
        path, reordered_layout, node,
        path.spans.front().p3.x == 0.0 ? EndpointRole::kEnd
                                       : EndpointRole::kStart};
    request.corner_radius_m = 3.0;
    const auto added = reordered.AddSegmentConnectedTo(std::move(request));
    ROAD_TEST_EXPECT(added.ok, added.error);
  }
  const auto reordered_junctions =
      road_test_view::junctions(reordered.derived());
  ROAD_TEST_EXPECT(
      reordered_junctions.size() == 1 &&
          std::all_of(reordered_junctions.front()->junction_corners.begin(),
                      reordered_junctions.front()->junction_corners.end(),
                      [](const auto& corner) { return corner.radius_m == 3.0; }),
      "mixed pair radius changed with approach creation order");
  return true;
}

bool junction_zero_radius_keeps_a_t_junction_local(std::string& failure) {
  const auto build_t = [](double base_radius_m, double branch_radius_m,
                          RoadState& state, std::string& failure) {
    const auto layout =
        road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
    ROAD_TEST_EXPECT(layout != 0, "zero-radius T section was rejected");
    city::road::AddSegmentRequest base_request{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout};
    base_request.corner_radius_m = base_radius_m;
    const auto base = state.AddSegment(std::move(base_request));
    ROAD_TEST_EXPECT(base.ok, base.error);
    city::road::AddSegmentConnectedToSegmentRequest branch_request{
        MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value,
        40.0};
    branch_request.corner_radius_m = branch_radius_m;
    const auto branch =
        state.AddSegmentConnectedToSegment(std::move(branch_request));
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    return true;
  };

  RoadState all_zero{};
  ROAD_TEST_EXPECT(build_t(0.0, 0.0, all_zero, failure), failure);
  const auto all_zero_junctions =
      road_test_view::junctions(all_zero.derived());
  ROAD_TEST_EXPECT(all_zero_junctions.size() == 1,
                   "all-zero T did not produce one junction");
  for (const auto& approach : all_zero_junctions.front()->approaches) {
    ROAD_TEST_EXPECT(std::abs(approach.resolved_setback_m - 5.0) <= 1e-6,
                     "all-zero 10m T gate was not 5m from the node");
  }
  for (const auto& point :
       all_zero_junctions.front()->junction_geometry.surface_regions.front().perimeter) {
    ROAD_TEST_EXPECT(std::hypot(point.x, point.y) <= std::sqrt(50.0) + 1e-6,
                     "all-zero T junction perimeter extends beyond its 5m gates");
  }
  const bool has_curved_curb_boundary = std::any_of(
      all_zero_junctions.front()->junction_geometry.perimeter_curves.begin(),
      all_zero_junctions.front()->junction_geometry.perimeter_curves.end(),
      [](const auto& curve) {
        if (curve.role != BoundaryRole::kCurb ||
            curve.points.size() < 3)
          return false;
        const Vec3d& first = curve.points.front();
        const Vec3d& last = curve.points.back();
        return std::any_of(
            curve.points.begin() + 1, curve.points.end() - 1,
            [&first, &last](const Vec3d& point) {
              return std::abs((last.x - first.x) * (point.y - first.y) -
                              (last.y - first.y) * (point.x - first.x)) >
                     1e-6;
            });
      });
  ROAD_TEST_EXPECT(
      has_curved_curb_boundary,
      "zero-radius T made the road-sidewalk curb boundary a straight chord");

  RoadState mixed{};
  ROAD_TEST_EXPECT(build_t(4.0, 0.0, mixed, failure), failure);
  const auto mixed_junctions = road_test_view::junctions(mixed.derived());
  ROAD_TEST_EXPECT(mixed_junctions.size() == 1,
                   "mixed-radius T did not produce one junction");
  for (const auto& approach : mixed_junctions.front()->approaches) {
    ROAD_TEST_EXPECT(std::abs(approach.resolved_setback_m - 5.0) <= 1e-6,
                     "new zero-radius branch was replaced by a 4m connection default");
  }
  return true;
}

// --- Edge structures ---------------------------------------------------------
// GutteredLayout puts an L-shaped gutter where the curb was: a top face in the
// walkway, a vertical face on the datum, then a channel and a lip reaching back
// into the roadway.

bool l_gutter_comes_out_of_the_widths_beside_it(std::string& failure) {
  RoadState curbed_state{};
  const auto curbed_layout =
      road_fixture::AddLayout(curbed_state, road_fixture::BidirectionalLayout(0));
  ROAD_TEST_EXPECT(draw_straight_road(curbed_state, curbed_layout, 60.0),
                   "the curbed road could not be drawn");
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  ROAD_TEST_EXPECT(layout != 0, "the guttered layout was rejected");
  ROAD_TEST_EXPECT(draw_straight_road(state, layout, 60.0),
                   "the guttered road could not be drawn");

  const auto curbed = road_test_view::sections(curbed_state.derived());
  const auto guttered = road_test_view::sections(state.derived());
  ROAD_TEST_EXPECT(!curbed.empty() && !guttered.empty(), "a road produced no sections");
  const auto& before = curbed.front()->boundaries;
  const auto& after = guttered.front()->boundaries;

  // Swapping a 0.2 curb for a gutter that reaches 0.45 across changes nothing
  // about how wide the road is or where it sits.
  ROAD_TEST_EXPECT(std::abs((after.back().lateral_m - after.front().lateral_m) -
                            (before.back().lateral_m - before.front().lateral_m)) < 1e-9,
                   "the gutter changed the width of the road it sits in");
  ROAD_TEST_EXPECT(std::abs(after.front().lateral_m + 5.0) < 1e-9 &&
                       std::abs(after.back().lateral_m - 5.0) < 1e-9,
                   "the gutter moved the layout's outer ends");
  const auto divider = boundary_lateral(*guttered.front(), 200);
  ROAD_TEST_EXPECT(divider.has_value() && std::abs(*divider) < 1e-9,
                   "the gutter moved the centre line");

  // Its top face is inside the 2.0m walkway, its channel and lip inside the
  // 3.0m carriageway: 0.1 + 0.1 of walkway and 0.25 + 0.1 of roadway.
  ROAD_TEST_EXPECT(after.size() == 13, "the guttered section does not expose every face");
  const std::array<double, 5> left_gutter{-3.1, -3.0, -3.0, -2.75, -2.65};
  for (std::size_t index = 0; index < left_gutter.size(); ++index) {
    ROAD_TEST_EXPECT(std::abs(after[index + 1].lateral_m - left_gutter[index]) < 1e-9,
                     "the left gutter is not where its own dimensions put it");
  }
  // The wall stands 0.1 above the channel, and the channel climbs back to the
  // road, leaving the top 0.07 above the road edge.
  ROAD_TEST_EXPECT(std::abs((after[2].height_m - after[3].height_m) - 0.1) < 1e-9,
                   "the gutter's vertical face is not its own height");
  ROAD_TEST_EXPECT(std::abs((after[2].height_m - after[5].height_m) - 0.07) < 1e-9,
                   "the gutter top does not stand where its channel grades put it");
  return true;
}

bool l_gutter_dimensions_leave_the_road_where_it_was(std::string& failure) {
  const auto laterals_of = [](city::road::RoadLayoutTemplate layout,
                              std::vector<double>& out) {
    RoadState state{};
    const auto id = road_fixture::AddLayout(state, std::move(layout));
    if (id == 0 || !draw_straight_road(state, id, 60.0)) return false;
    const auto sections = road_test_view::sections(state.derived());
    if (sections.empty()) return false;
    out.clear();
    for (const auto& boundary : sections.front()->boundaries)
      out.push_back(boundary.lateral_m);
    return true;
  };
  std::vector<double> narrow{};
  ROAD_TEST_EXPECT(laterals_of(road_fixture::GutteredLayout(0), narrow),
                   "the guttered road could not be drawn");

  // A deeper, wider gutter: the same structure with more of everything.
  city::road::RoadLayoutTemplate wider = road_fixture::GutteredLayout(0);
  for (city::road::BoundaryProfile& boundary : wider.boundaries) {
    for (city::road::ProfilePoint& point : boundary.contour) {
      point.lateral_m *= 1.5;
      point.height_m *= 1.5;
    }
  }
  std::vector<double> wide{};
  ROAD_TEST_EXPECT(laterals_of(wider, wide), "the wider guttered road could not be drawn");
  ROAD_TEST_EXPECT(narrow.size() == wide.size(),
                   "resizing the gutter changed the section's shape");
  ROAD_TEST_EXPECT(std::abs(wide.front() - narrow.front()) < 1e-9 &&
                       std::abs(wide.back() - narrow.back()) < 1e-9,
                   "resizing the gutter moved the layout's outer ends");
  // Sample 6 is the centre line, the only thing between the two gutters.
  ROAD_TEST_EXPECT(std::abs(wide[6] - narrow[6]) < 1e-9,
                   "resizing the gutter moved the centre line");
  ROAD_TEST_EXPECT(std::abs(wide[1] - narrow[1]) > 1e-6,
                   "resizing the gutter did not move the gutter");
  return true;
}

bool saved_boundary_profiles_survive_reload(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  ROAD_TEST_EXPECT(draw_straight_road(state, layout, 60.0),
                   "the guttered road could not be drawn");
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  const auto& restored = loaded.value.graph().layout_templates.front();
  const auto& original = state.graph().layout_templates.front();
  ROAD_TEST_EXPECT(restored.boundaries.size() == original.boundaries.size(),
                   "reloading lost a boundary");
  for (std::size_t index = 0; index < original.boundaries.size(); ++index) {
    const auto& a = original.boundaries[index];
    const auto& b = restored.boundaries[index];
    ROAD_TEST_EXPECT(a.contour.size() == b.contour.size() &&
                         a.segment_styles == b.segment_styles,
                     "reloading changed a boundary profile's shape");
    for (std::size_t point = 0; point < a.contour.size(); ++point) {
      ROAD_TEST_EXPECT(a.contour[point].lateral_m == b.contour[point].lateral_m &&
                           a.contour[point].height_m == b.contour[point].height_m,
                       "reloading moved a boundary profile point");
    }
  }
  ROAD_TEST_EXPECT(section_laterals(state) == section_laterals(loaded.value),
                   "reloading a guttered road produced different geometry");
  const auto resaved = loaded.value.Save();
  ROAD_TEST_EXPECT(resaved.ok && resaved.value == saved.value,
                   "a guttered road did not save back bit-identically");
  return true;
}

bool l_gutter_keeps_its_faces_through_a_junction(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "guttered roads did not form one junction");
  for (const auto& gate : road_test_view::gates_of(*junctions.front())) {
    ROAD_TEST_EXPECT(gate.boundaries.size() == 13,
                     "a junction gate dropped part of the gutter profile");
  }
  for (const Mesh& mesh : state.derived().junction_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh), "the guttered junction mesh is inverted");
  }
  std::size_t road_facing_walls = 0;
  const auto& geometry = junctions.front()->junction_geometry;
  for (const auto& strip : geometry.surface_strips) {
    const auto& first =
        strip.winding == city::road::SurfaceWinding::kLeftToRight
            ? strip.left
            : strip.right;
    const auto& second =
        strip.winding == city::road::SurfaceWinding::kLeftToRight
            ? strip.right
            : strip.left;
    if (first.size() < 2 || first.size() != second.size()) continue;
    bool standing = true;
    bool separated_in_height = false;
    for (std::size_t point = 0; point < first.size(); ++point) {
      standing = standing &&
                 std::hypot(first[point].x - second[point].x,
                            first[point].y - second[point].y) <= 1e-6;
      separated_in_height =
          separated_in_height ||
          std::abs(first[point].z - second[point].z) > 1e-6;
    }
    if (!standing || !separated_in_height) continue;
    for (std::size_t point = 0; point + 1 < first.size(); ++point) {
      const Vec3d u{first[point + 1].x - first[point].x,
                    first[point + 1].y - first[point].y,
                    first[point + 1].z - first[point].z};
      const Vec3d v{second[point].x - first[point].x,
                    second[point].y - first[point].y,
                    second[point].z - first[point].z};
      const Vec2d normal{u.y * v.z - u.z * v.y,
                         u.z * v.x - u.x * v.z};
      const Vec2d midpoint{(first[point].x + second[point].x) * 0.5,
                           (first[point].y + second[point].y) * 0.5};
      ROAD_TEST_EXPECT(
          normal.x * -midpoint.x + normal.y * -midpoint.y > 0.0,
          "a gutter wall faces away from the junction roadway");
      ++road_facing_walls;
    }
  }
  ROAD_TEST_EXPECT(road_facing_walls > 0,
                   "the guttered junction exposed no road-facing wall");
  return true;
}

// Splits every corner the inputs make into the states of the corner table in
// docs/road/operation_semantics.md, and expects each cell to be reached.
enum class CornerState { kNoTurn, kArcOnly, kOneRun, kTwoRuns, kSharp, kCut };
constexpr std::size_t kCornerStateCount = 6;

double point_line_distance(const Vec3d& point, const Vec3d& origin, const Vec3d& along) {
  return std::abs((point.x - origin.x) * along.y - (point.y - origin.y) * along.x);
}

bool corner_has_no_length(const city::road::ResolvedConnection& junction,
                          const city::road::ResolvedJunctionCorner& corner) {
  if ((corner.radius_m > 0.0 && !corner.walkway_behind()) || corner.cut_m > 0.0) return false;
  std::array<std::vector<Vec2d>, 2> ends{};
  for (const auto& approach : junction.approaches) {
    if (!(approach.key == corner.first_approach) && !(approach.key == corner.second_approach)) continue;
    const auto& gate = approach.gate;
    for (const auto* outer : {&gate.boundaries.front(), &gate.boundaries.back()})
      ends[approach.key == corner.first_approach ? 0 : 1].push_back(
          {gate.position.x + gate.lateral.x * outer->lateral_m,
           gate.position.y + gate.lateral.y * outer->lateral_m});
  }
  for (const Vec2d& first : ends[0])
    for (const Vec2d& second : ends[1])
      if (std::hypot(first.x - second.x, first.y - second.y) < 1e-3) return true;
  return false;
}

// On a slope the road stands square to the junction's plane, so what stands
// above the plane leans. The corner is drawn before that.
void stand_upright(const city::road::ResolvedConnection& junction, std::vector<Vec3d>& points) {
  if (!junction.plane.has_value()) return;
  const auto& plane = *junction.plane;
  const double steep = 1.0 + plane.gradient.x * plane.gradient.x + plane.gradient.y * plane.gradient.y;
  const double at_node = plane.origin.z - plane.gradient.x * plane.origin.x -
                         plane.gradient.y * plane.origin.y;
  for (Vec3d& point : points) {
    const double above = (point.z - at_node - plane.gradient.x * point.x - plane.gradient.y * point.y) / steep;
    point = {point.x + plane.gradient.x * above, point.y + plane.gradient.y * above, above};
  }
}

Vec3d away_from(const city::road::ResolvedConnection& junction, const city::road::ApproachKey& key) {
  for (const auto& approach : junction.approaches) {
    if (approach.key == key) {
      const Vec3d t = approach.gate.tangent;
      const double length = std::hypot(t.x, t.y);
      return {t.x / length, t.y / length, 0.0};
    }
  }
  return {};
}

bool corner_keeps_its_shape(const city::road::ResolvedConnection& junction,
                            const city::road::RoadCornerEdge& edge,
                            double asked_radius_m, bool rooms_are_long,
                            CornerState& state, std::string& failure,
                            bool lane_onto_walkway = false) {
  const auto corner = std::find_if(
      junction.junction_corners.begin(), junction.junction_corners.end(),
      [&edge](const city::road::ResolvedJunctionCorner& value) {
        return (value.first_approach == edge.from && value.second_approach == edge.to) ||
               (value.first_approach == edge.to && value.second_approach == edge.from);
      });
  ROAD_TEST_EXPECT(corner != junction.junction_corners.end(), "a corner was not resolved");
  std::vector<Vec3d> points = edge.points;
  stand_upright(junction, points);
  const Vec3d a = points.front();
  const Vec3d b = points.back();
  const Vec3d ta = away_from(junction, edge.from);
  const Vec3d tb = away_from(junction, edge.to);
  const double sine = ta.x * tb.y - ta.y * tb.x;
  const Vec3d ab{b.x - a.x, b.y - a.y, 0.0};
  const double span = std::hypot(ab.x, ab.y);
  const double room_a = std::abs(sine) < 1e-6 ? -1.0 : -(ab.x * tb.y - ab.y * tb.x) / sine;
  const double room_b = std::abs(sine) < 1e-6 ? -1.0 : -(ab.x * ta.y - ab.y * ta.x) / sine;
  if (room_a < -1e-6 || room_b < -1e-6) {
    state = CornerState::kNoTurn;
    for (const Vec3d& point : points) {
      ROAD_TEST_EXPECT(point_line_distance(point, a, {ab.x / span, ab.y / span, 0.0}) < 1e-6,
                       "an edge that does not turn is not straight");
    }
    return true;
  }
  const Vec3d tip{a.x - ta.x * room_a, a.y - ta.y * room_a, 0.0};
  const double half = 0.5 * std::acos(std::clamp(ta.x * tb.x + ta.y * tb.y, -1.0, 1.0));
  const bool cut = corner->cut_m > 0.0;
  // The site's edge keeps straight behind a walkway, and only the kerb is round.
  const bool straight = cut || corner->walkway_behind();
  const double leg = straight ? corner->cut_m / (2.0 * std::sin(half)) : corner->radius_m / std::tan(half);
  ROAD_TEST_EXPECT(leg <= std::min(room_a, room_b) + 1e-6, "a corner starts before its gate");
  // Its site stays square, so the kerb leaves the walkway its half instead.
  const bool gives_way = lane_onto_walkway && corner->first_has_walkway != corner->second_has_walkway;
  ROAD_TEST_EXPECT(!gives_way || (!cut && corner->radius_m <= asked_radius_m + 1e-9), "a lane cuts the site it opens beside");
  ROAD_TEST_EXPECT(!rooms_are_long || cut || gives_way || std::abs(corner->radius_m - asked_radius_m) < 1e-9,
                   "a corner with room lost its radius");
  const bool runs_a = room_a > leg + 1e-3;
  const bool runs_b = room_b > leg + 1e-3;
  state = cut                       ? CornerState::kCut
          : straight || corner->radius_m < 1e-9 ? CornerState::kSharp
          : runs_a && runs_b        ? CornerState::kTwoRuns
          : runs_a || runs_b        ? CornerState::kOneRun
                                    : CornerState::kArcOnly;
  const double middle_m = corner->radius_m / std::sin(half);
  const double bisector = std::hypot(ta.x + tb.x, ta.y + tb.y);
  const Vec3d centre{tip.x + (ta.x + tb.x) / bisector * middle_m,
                     tip.y + (ta.y + tb.y) / bisector * middle_m, 0.0};
  double last_on_a = room_a;
  double last_on_b = room_b;
  std::size_t between = 0;
  for (const Vec3d& point : points) {
    const Vec3d from_tip{point.x - tip.x, point.y - tip.y, 0.0};
    const double along_a = from_tip.x * ta.x + from_tip.y * ta.y;
    const double along_b = from_tip.x * tb.x + from_tip.y * tb.y;
    const bool on_a = point_line_distance(point, a, ta) < 1e-6 && along_a >= leg - 1e-6;
    const bool on_b = point_line_distance(point, b, tb) < 1e-6 && along_b >= leg - 1e-6;
    if (on_a) last_on_a = std::min(last_on_a, along_a);
    if (on_b) last_on_b = std::min(last_on_b, along_b);
    if (!on_a && !on_b) {
      ++between;
      const Vec3d turn{tip.x + ta.x * leg, tip.y + ta.y * leg, 0.0};
      const double cut_run = std::hypot(tb.x - ta.x, tb.y - ta.y);
      if (cut && point_line_distance(point, turn, {(tb.x - ta.x) / cut_run, (tb.y - ta.y) / cut_run, 0.0}) < 1e-6)
        continue;
      ROAD_TEST_EXPECT(!straight && corner->radius_m > 0.0, "a point left both edges of a straight corner");
      const double reach = std::hypot(point.x - centre.x, point.y - centre.y);
      ROAD_TEST_EXPECT(std::abs(reach - corner->radius_m) < 0.02 * corner->radius_m,
                       "a corner is not round: radius " + std::to_string(corner->radius_m) +
                           " m, point at " + std::to_string(reach) + " m");
    }
  }
  ROAD_TEST_EXPECT(std::abs(last_on_a - leg) < 1e-5 && std::abs(last_on_b - leg) < 1e-5,
                   "a corner turns over unequal lengths: " + std::to_string(last_on_a) + " m and " +
                       std::to_string(last_on_b) + " m, expected " + std::to_string(leg) + " m");
  ROAD_TEST_EXPECT(straight || corner->radius_m == 0.0 || between >= 3, "a round corner has too few points");
  return true;
}

double distance_to_line(const Vec3d& at, const std::vector<Vec3d>& line) {
  double least_m = 1e9;
  for (std::size_t index = 0; index + 1 < line.size(); ++index) {
    const Vec3d along{line[index + 1].x - line[index].x, line[index + 1].y - line[index].y, 0.0};
    const double length2 = along.x * along.x + along.y * along.y;
    const double t = length2 == 0.0 ? 0.0
                                    : std::clamp(((at.x - line[index].x) * along.x + (at.y - line[index].y) * along.y) /
                                                     length2, 0.0, 1.0);
    least_m = std::min(least_m, std::hypot(at.x - line[index].x - along.x * t, at.y - line[index].y - along.y * t));
  }
  return least_m;
}

// Between two walkways as wide as each other, no corner may be the narrow place.
bool walkway_keeps_its_width(const city::road::ResolvedConnection& junction, const city::road::RoadCornerEdge& edge,
                             double walkway_m, std::string& failure) {
  for (const auto& kerb : junction.junction_geometry.perimeter_curves) {
    if (!(kerb.source_approach == edge.from && kerb.target_approach == edge.to) &&
        !(kerb.source_approach == edge.to && kerb.target_approach == edge.from))
      continue;
    for (const Vec3d& point : edge.points) {
      const double width_m = distance_to_line(point, kerb.points);
      ROAD_TEST_EXPECT(width_m > 0.85 * walkway_m, "a walkway of " + std::to_string(walkway_m) + " m narrows to " +
                                                       std::to_string(width_m) + " m round a corner");
    }
  }
  return true;
}

bool kerb_turns_with_room(const city::road::ResolvedConnection& junction,
                          const city::road::ResolvedBoundaryCurve& kerb,
                          std::string& failure) {
  for (const auto& corner : junction.junction_corners) {
    if (!(corner.first_approach == kerb.source_approach && corner.second_approach == kerb.target_approach) &&
        !(corner.second_approach == kerb.source_approach && corner.first_approach == kerb.target_approach))
      continue;
    std::vector<Vec3d> points = kerb.points;
    stand_upright(junction, points);
    const Vec3d a = points.front();
    const Vec3d b = points.back();
    const Vec3d ta = away_from(junction, kerb.source_approach);
    const Vec3d tb = away_from(junction, kerb.target_approach);
    const double sine = ta.x * tb.y - ta.y * tb.x;
    if (corner.cut_m > 0.0 || corner.radius_m == 0.0 || std::abs(sine) < 1e-6) return true;
    double shortest_m = 1e9;
    for (const auto& [end, along] : {std::pair{a, ta}, std::pair{b, tb}}) {
      const double tip_m = end.x == a.x && end.y == a.y
                               ? -((b.x - a.x) * tb.y - (b.y - a.y) * tb.x) / sine
                               : -((b.x - a.x) * ta.y - (b.y - a.y) * ta.x) / sine;
      const Vec3d tip{end.x - along.x * tip_m, end.y - along.y * tip_m, 0.0};
      double leg_m = tip_m;
      for (const Vec3d& point : points) {
        const double reach_m = (point.x - tip.x) * along.x + (point.y - tip.y) * along.y;
        if (point_line_distance(point, end, along) < 1e-6 && reach_m > -1e-6) leg_m = std::min(leg_m, reach_m);
      }
      shortest_m = std::min(shortest_m, leg_m);
    }
    const double wanted_m = corner.radius_m / std::tan(0.5 * std::acos(std::clamp(ta.x * tb.x + ta.y * tb.y, -1.0, 1.0)));
    ROAD_TEST_EXPECT(shortest_m > wanted_m - 1e-5,
                     "a kerb turns over " + std::to_string(shortest_m) + " m where its corner takes " +
                         std::to_string(wanted_m) + " m");
  }
  return true;
}

bool a_walkway_is_measured_on_the_side_it_stands(std::string& failure) {
  for (const bool backwards : {false, true}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::AsymmetricLayout(0));
    const double x = backwards ? -40.0 : 40.0;
    const auto road = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-x, 0.0}, {x, 0.0})}), layout});
    ROAD_TEST_EXPECT(road.ok, road.error);
    double lowest = 0.0;
    double highest = 0.0;
    for (const Mesh& mesh : state.derived().segment_meshes) {
      if (mesh.style != RenderStyleFromSurface(builtin_surface_styles::kSidewalk)) continue;
      for (const std::uint32_t index : mesh.indices) {
        lowest = std::min(lowest, mesh.vertices[index].y);
        highest = std::max(highest, mesh.vertices[index].y);
      }
    }
    ROAD_TEST_EXPECT((lowest < 0.0) != (highest > 0.0),
                     "expected a walkway on one side, found " + std::to_string(lowest) + " to " +
                         std::to_string(highest));
    const auto walked = (highest > 0.0) != backwards ? city::road::RoadSide::kLeft : city::road::RoadSide::kRight;
    const auto bare = walked == city::road::RoadSide::kLeft ? city::road::RoadSide::kRight : city::road::RoadSide::kLeft;
    ROAD_TEST_EXPECT(std::abs(state.WalkwayWidthM(road.value, walked, 10.0, 80.0) - 2.0) < 1e-9 &&
                         state.WalkwayWidthM(road.value, bare, 10.0, 80.0) == 0.0,
                     "a walkway was measured on the other side");
  }
  return true;
}

bool every_corner_state_keeps_its_shape(std::string& failure) {
  using road_fixture::AsymmetricLayout;
  using road_fixture::BidirectionalLayout;
  using road_fixture::ExtraLaneLayout;
  using road_fixture::GutteredLayout;
  using road_fixture::LocalStreetLayout;
  using road_fixture::ShoulderedLayout;
  struct Pair {
    const char* name;
    city::road::RoadLayoutTemplate main;
    city::road::RoadLayoutTemplate side;
  };
  const std::array pairs{
      Pair{"same", BidirectionalLayout(0), BidirectionalLayout(0)},
      Pair{"wide and narrow", ExtraLaneLayout(0), LocalStreetLayout(0)},
      Pair{"narrow and wide", LocalStreetLayout(0), ExtraLaneLayout(0)},
      Pair{"one walkway", BidirectionalLayout(0), AsymmetricLayout(0)},
      Pair{"shoulder and gutter", ShoulderedLayout(0), GutteredLayout(0)},
      Pair{"lanes", LocalStreetLayout(0), LocalStreetLayout(0)},
      Pair{"no walkway", LocalStreetLayout(0, 7.0), LocalStreetLayout(0, 7.0)},
  };
  std::array<std::array<std::size_t, kCornerStateCount>, 2> reached{};
  std::vector<std::string> wrong{};
  std::size_t refused = 0;
  std::size_t drawn = 0;
  for (const Pair& pair : pairs)
    for (const double degrees : {90.0, 60.0, 40.0, 130.0})
      for (const double radius_m : {0.0, 4.0, 12.0})
        for (const bool crossing : {false, true})
          // Every two of the last three conditions meet with all of the others.
          for (const auto& [toward_node, sloped, length_m] :
               {std::tuple{false, false, 60.0}, std::tuple{true, true, 60.0},
                std::tuple{false, true, 14.0}, std::tuple{true, false, 14.0}}) {
                const std::string label =
                    std::string(pair.name) + ", " + std::to_string(static_cast<int>(degrees)) + " deg, radius " +
                    std::to_string(static_cast<int>(radius_m)) + (crossing ? ", crossing" : ", T") +
                    (toward_node ? ", drawn in" : ", drawn out") + (sloped ? ", sloped" : ", flat") + ", " +
                    std::to_string(static_cast<int>(length_m)) + " m: ";
                RoadState state{};
                const auto main = road_fixture::AddLayout(state, pair.main);
                const auto side = road_fixture::AddLayout(state, pair.side);
                city::road::AddSegmentRequest base{
                    MakePath({MakeLine({-length_m, 0.0}, {length_m, 0.0})}), main};
                base.corner_radius_m = radius_m;
                base.start_elevation_m = 0.0;
                base.end_elevation_m = sloped ? 0.08 * length_m : 0.0;
                const auto through = state.AddSegment(base);
                ROAD_TEST_EXPECT(through.ok, label + through.error);
                const double turn = degrees * std::numbers::pi / 180.0;
                const auto branch_path = [&](double sign) {
                  const Vec2d far{sign * length_m * std::cos(turn), sign * length_m * std::sin(turn)};
                  return toward_node ? MakePath({MakeLine(far, {0.0, 0.0})}) : MakePath({MakeLine({0.0, 0.0}, far)});
                };
                const auto endpoint = toward_node ? city::road::EndpointRole::kEnd : city::road::EndpointRole::kStart;
                const auto before = state.Save();
                const auto branch = state.AddSegmentConnectedToSegment(
                    {branch_path(1.0), side, through.value, length_m, endpoint, radius_m});
                if (!branch.ok) {
                  ROAD_TEST_EXPECT(length_m < 60.0 &&
                                       branch.failure_category == city::road::CommitFailureCategory::kNotImplemented,
                                   label + "refused: " + branch.error);
                  ROAD_TEST_EXPECT(state.Save().value == before.value, label + "a refused road changed the state");
                  ++refused;
                  continue;
                }
                if (crossing) {
                  const auto node = road_test_view::junctions(state.derived()).front()->node_id;
                  const auto opposite =
                      state.AddSegmentConnectedTo({branch_path(-1.0), side, node, endpoint, radius_m});
                  if (!opposite.ok) {
                    ROAD_TEST_EXPECT(length_m < 60.0 &&
                                         opposite.failure_category == city::road::CommitFailureCategory::kNotImplemented,
                                     label + "refused: " + opposite.error);
                    ++refused;
                    continue;
                  }
                }
                ++drawn;
                const auto& junction = *road_test_view::junctions(state.derived()).front();
                if (!junction_fan_is_valid(state, label, failure)) wrong.push_back(failure);
                for (Mesh mesh : state.derived().junction_meshes) {
                  stand_upright(junction, mesh.vertices);
                  if (const auto pair = overlapping_face_pair(mesh))
                    wrong.push_back(label + "faces overlap in style " + std::to_string(mesh.style.value) + ": " +
                                    face_points(mesh, pair->first) + " and " + face_points(mesh, pair->second));
                }
                std::size_t with_length = 0;
                for (const auto& corner : junction.junction_corners)
                  with_length += corner_has_no_length(junction, corner) ? 0 : 1;
                if (state.derived().corner_edges.size() != with_length)
                  wrong.push_back(label + std::to_string(with_length) + " corners have " +
                                  std::to_string(state.derived().corner_edges.size()) + " edges");
                for (const auto& kerb : junction.junction_geometry.perimeter_curves) {
                  if (length_m >= 60.0 && !kerb_turns_with_room(junction, kerb, failure)) wrong.push_back(label + failure);
                }
                for (const city::road::RoadCornerEdge& edge : state.derived().corner_edges) {
                  CornerState corner_state{};
                  const bool lane_onto_walkway = (&pair == &pairs[1] || &pair == &pairs[2]);
                  if (!corner_keeps_its_shape(junction, edge, radius_m, length_m >= 60.0, corner_state, failure, lane_onto_walkway))
                    wrong.push_back(label + failure);
                  const auto walked = [](const city::road::RoadLayoutTemplate& layout) {
                    return layout.strips.front().function == city::road::StripFunction::kSidewalk &&
                           layout.strips.back().function == city::road::StripFunction::kSidewalk;
                  };
                  if (walked(pair.main) && walked(pair.side) && length_m >= 60.0 &&
                      !walkway_keeps_its_width(junction, edge, 2.0, failure))
                    wrong.push_back(label + failure);
                  ++reached[sloped ? 1 : 0][static_cast<std::size_t>(corner_state)];
                }
              }
  if (!wrong.empty()) {
    failure = std::to_string(wrong.size()) + " wrong in " + std::to_string(drawn) + " junctions";
    for (const std::string& each : wrong) failure += "\n    " + each;
    return false;
  }
  for (std::size_t row = 0; row < reached.size(); ++row) {
    for (std::size_t column = 0; column < kCornerStateCount; ++column) {
      ROAD_TEST_EXPECT(reached[row][column] > 0,
                       "no " + std::string(row == 0 ? "flat" : "sloped") + " corner reached R" +
                           std::to_string(column));
    }
  }
  ROAD_TEST_EXPECT(drawn > refused, "most of the corners were refused");
  return true;
}

// Every choice at every kind of corner, against the table in
// operation_semantics.md.
bool the_cut_of_a_corner_can_be_chosen(std::string& failure) {
  using city::road::CornerCut;
  struct Pair {
    const char* name;
    city::road::RoadLayoutTemplate main;
    city::road::RoadLayoutTemplate side;
  };
  const std::array pairs{
      Pair{"lanes", road_fixture::LocalStreetLayout(0), road_fixture::LocalStreetLayout(0)},
      Pair{"walkways", road_fixture::BidirectionalLayout(0), road_fixture::BidirectionalLayout(0)},
      Pair{"a walkway and none", road_fixture::BidirectionalLayout(0), road_fixture::LocalStreetLayout(0)},
      Pair{"shoulder and gutter", road_fixture::ShoulderedLayout(0), road_fixture::GutteredLayout(0)},
  };
  std::size_t drawn = 0;
  for (const Pair& pair : pairs)
    for (const double degrees : {90.0, 60.0, 130.0})
      for (const double length_m : {60.0, 14.0})
        for (const CornerCut choice : {CornerCut::kNone, CornerCut::kCut}) {
          const std::string label = std::string(pair.name) + ", " + std::to_string(static_cast<int>(degrees)) +
                                    " deg, " + std::to_string(static_cast<int>(length_m)) + " m, " +
                                    (choice == CornerCut::kNone ? "none: " : "cut: ");
          RoadState state{};
          const auto main = road_fixture::AddLayout(state, pair.main);
          const auto side = road_fixture::AddLayout(state, pair.side);
          const auto through = state.AddSegment({MakePath({MakeLine({-length_m, 0.0}, {length_m, 0.0})}), main});
          ROAD_TEST_EXPECT(through.ok, label + through.error);
          const double turn = degrees * std::numbers::pi / 180.0;
          if (!state.AddSegmentConnectedToSegment(
                       {MakePath({MakeLine({0.0, 0.0}, {length_m * std::cos(turn), length_m * std::sin(turn)})}), side,
                        through.value, length_m}).ok)
            continue;
          const auto node = road_test_view::junctions(state.derived()).front()->node_id;
          const std::string plain = state.Save().value;
          const auto corners = city::road::FindResolvedConnection(state.derived(), node)->junction_corners;
          for (const auto& corner : corners) {
            const auto set = state.SetCornerCut({corner.first_approach, choice});
            if (!corner.holds_a_site) {
              ROAD_TEST_EXPECT(!set.ok && state.Save().value == plain, label + "a corner was cut where none stands");
              continue;
            }
            ROAD_TEST_EXPECT(set.ok, label + set.error);
            ++drawn;
            const auto check = [&](const RoadState& now) {
              const auto& junction = *city::road::FindResolvedConnection(now.derived(), node);
              if (!junction_mesh_is_non_overlapping(now, label, failure)) return false;
              for (const auto& each : junction.junction_corners) {
                if (!(each.first_approach == corner.first_approach)) continue;
                const double wanted_m = choice == CornerCut::kNone ? 0.0 : 2.0;
                ROAD_TEST_EXPECT(choice == CornerCut::kNone ? each.cut_m == 0.0
                                 : length_m >= 60.0         ? each.cut_m > wanted_m - 1e-9
                                                            : each.cut_m > 0.0,
                                 label + "the corner is cut by " + std::to_string(each.cut_m) + " m");
                ROAD_TEST_EXPECT(each.walkway_behind() || each.radius_m == 0.0, label + "the corner is round");
              }
              for (const auto& edge : now.derived().corner_edges) {
                if (!(edge.from == corner.first_approach && edge.to == corner.second_approach) &&
                    !(edge.to == corner.first_approach && edge.from == corner.second_approach))
                  continue;
                CornerState reached{};
                if (!corner_keeps_its_shape(junction, edge, 0.0, false, reached, failure)) {
                  failure = label + failure;
                  return false;
                }
                ROAD_TEST_EXPECT(reached == (choice == CornerCut::kNone ? CornerState::kSharp : CornerState::kCut),
                                 label + "the site keeps R" + std::to_string(static_cast<int>(reached)));
              }
              const auto whole = city::road::generation::generate_road(now.graph());
              ROAD_TEST_EXPECT(whole.ok && whole.value == now.derived(), label + "partial generation differs from the whole");
              return true;
            };
            if (!check(state)) return false;
            const auto loaded = RoadState::Load(state.Save().value);
            ROAD_TEST_EXPECT(loaded.ok, label + loaded.error);
            if (!check(loaded.value)) return false;
            ROAD_TEST_EXPECT(state.SetCornerCut({corner.first_approach, CornerCut::kAuto}).ok &&
                                 state.Save().value == plain,
                             label + "the choice was left behind");
          }
        }
  ROAD_TEST_EXPECT(drawn >= 60, "only " + std::to_string(drawn) + " corners were drawn");

  // The choice goes where its corner goes, and goes with its road.
  for (const bool toward_node : {false, true}) {
    RoadState state{};
    const auto lane = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
    const auto through = state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), lane});
    const auto path = toward_node ? MakePath({MakeLine({0.0, 60.0}, {0.0, 0.0})}) : MakePath({MakeLine({0.0, 0.0}, {0.0, 60.0})});
    const auto branch = state.AddSegmentConnectedToSegment(
        {path, lane, through.value, 60.0,
         toward_node ? city::road::EndpointRole::kEnd : city::road::EndpointRole::kStart});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    const auto node = road_test_view::junctions(state.derived()).front()->node_id;
    const auto uncut = [&] {
      std::size_t count = 0;
      for (const auto& corner : city::road::FindResolvedConnection(state.derived(), node)->junction_corners)
        count += corner.holds_a_site && corner.cut_m == 0.0 ? 1 : 0;
      return count;
    };
    const city::road::ApproachKey key{node, branch.value,
                                      toward_node ? city::road::EndpointRole::kEnd : city::road::EndpointRole::kStart};
    ROAD_TEST_EXPECT(state.SetCornerCut({key, CornerCut::kNone}).ok && uncut() == 1, "the corner was not left whole");
    const auto split = state.SplitSegmentAtDistance({branch.value, 30.0});
    ROAD_TEST_EXPECT(split.ok && uncut() == 1, "a split road lost the choice of its corner");
    const auto held = state.graph().approach_geometry_overrides.begin()->key.segment_id;
    ROAD_TEST_EXPECT(state.DeleteSegment({held}).ok && state.graph().approach_geometry_overrides.empty(),
                     "a choice outlived its road");
  }
  return true;
}

bool resolved_strip_winding_is_not_reinterpreted_as_world_up(
    std::string& failure) {
  city::road::ConnectionGeometry geometry{};
  geometry.surface_strips.push_back(city::road::ResolvedSurfaceStrip{
      RenderStyleFromSurface(builtin_surface_styles::kCurb), 1, 2,
      {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}},
      {{0.0, -0.001, 1.0}, {1.0, -0.001, 1.0}},
  });
  const auto emitted = city::road::generation::emit_connection(geometry);
  ROAD_TEST_EXPECT(emitted.ok && emitted.value.size() == 1,
                   "the resolved vertical strip was not emitted");
  const Mesh& mesh = emitted.value.front();
  ROAD_TEST_EXPECT(mesh.indices.size() >= 3,
                   "the resolved vertical strip has no triangle");
  const Vec3d& a = mesh.vertices[mesh.indices[0]];
  const Vec3d& b = mesh.vertices[mesh.indices[1]];
  const Vec3d& c = mesh.vertices[mesh.indices[2]];
  const Vec3d ab{b.x - a.x, b.y - a.y, b.z - a.z};
  const Vec3d ac{c.x - a.x, c.y - a.y, c.z - a.z};
  const Vec3d normal{ab.y * ac.z - ab.z * ac.y,
                     ab.z * ac.x - ab.x * ac.z,
                     ab.x * ac.y - ab.y * ac.x};
  ROAD_TEST_EXPECT(
      normal.y < -0.9,
      "emit reversed a resolved wall because its small Z normal was negative");
  return true;
}

bool add_lane_beside_a_gutter_tapers_from_nothing(std::string& failure) {
  for (const city::road::RoadSide side :
       {city::road::RoadSide::kLeft, city::road::RoadSide::kRight}) {
    RoadState state{};
    const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    const auto segment = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {80.0, 0.0})}), layout});
    ROAD_TEST_EXPECT(segment.ok, segment.error);
    const auto* corridor = city::road::FindCorridorForSegment(state.graph(), segment.value);
    ROAD_TEST_EXPECT(corridor != nullptr, "guttered fixture corridor is missing");

    const auto before = road_test_view::sections(state.derived());
    ROAD_TEST_EXPECT(!before.empty(), "guttered road has no sections");
    const auto divider_before = boundary_lateral(*before.front(), 200);
    const double right_end_before = before.front()->boundaries.front().lateral_m;
    ROAD_TEST_EXPECT(divider_before.has_value(), "guttered fixture divider is missing");

    city::road::AddLaneRequest request{};
    request.corridor_id = corridor->id;
    request.direction = city::road::LaneTravelDirection::kAlongSegment;
    request.side = side;
    ROAD_TEST_EXPECT(SetAddLaneRange(state, request, 20.0, 60.0),
                     "added lane range could not be resolved");
    request.lane_width_m = 3.0;
    const auto added = state.AddLane(request);
    ROAD_TEST_EXPECT(added.ok, added.error);

    const auto sections = road_test_view::sections(state.derived());
    ROAD_TEST_EXPECT(sections.size() >= 3, "the taper produced too few sections");
    double narrowest = std::numeric_limits<double>::infinity();
    for (const auto* section : sections) {
      double previous = -std::numeric_limits<double>::infinity();
      for (const auto& boundary : section->boundaries) {
        ROAD_TEST_EXPECT(boundary.lateral_m + 1e-12 >= previous,
                         "the section surface folded back on itself");
        previous = boundary.lateral_m;
      }
      const double width = section->boundaries.back().lateral_m -
                           section->boundaries.front().lateral_m;
      narrowest = std::min(narrowest, width);
    }
    ROAD_TEST_EXPECT(std::abs(narrowest - 10.0) < 1e-9,
                     "the new lane did not start from zero width");

    for (const auto* section : sections) {
      const auto divider = boundary_lateral(*section, 200);
      ROAD_TEST_EXPECT(divider.has_value(), "the centre line went missing");
      if (side == city::road::RoadSide::kLeft) {
        ROAD_TEST_EXPECT(std::abs(*divider - *divider_before) < 1e-9,
                         "adding a lane on the left moved the centre line");
        ROAD_TEST_EXPECT(
            std::abs(section->boundaries.front().lateral_m - right_end_before) < 1e-9,
            "adding a lane on the left moved the right outer end");
      }
    }

    const auto& widest = *sections.back();
    const auto& tail = widest.boundaries;
    ROAD_TEST_EXPECT(tail.size() >= 5, "the widened section lost the gutter");
    const std::array<double, 4> gutter_steps{0.1, 0.0, 0.25, 0.1};
    for (std::size_t index = 0; index < gutter_steps.size(); ++index) {
      ROAD_TEST_EXPECT(
          std::abs((tail[index + 2].lateral_m - tail[index + 1].lateral_m) -
                   gutter_steps[index]) < 1e-9,
          "the gutter profile was reshaped to fit the lane beside it");
    }
  }
  return true;
}

bool gutter_corners_are_edges_and_gentle_ones_are_not(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  ROAD_TEST_EXPECT(draw_straight_road(state, layout, 60.0), "the guttered road could not be drawn");
  const auto sections = road_test_view::sections(state.derived());
  ROAD_TEST_EXPECT(!sections.empty(), "the guttered road has no sections");
  const auto& boundaries = sections.front()->boundaries;
  ROAD_TEST_EXPECT(boundaries.size() == 13, "the guttered section changed shape");

  // Samples 1..5 are the left gutter: top outer, datum top, datum bottom,
  // channel end, lip end.
  const std::array<bool, 13> expected{false, false, true,  true,  false,
                                      false, false, false, false, true,
                                      true,  false, false};
  for (std::size_t index = 0; index < expected.size(); ++index) {
    ROAD_TEST_EXPECT(boundaries[index].hard_edge == expected[index],
                     "sample " + std::to_string(index) +
                         " was classified as the wrong kind of corner");
  }

  const auto curb_mesh = std::find_if(
      state.derived().segment_meshes.begin(), state.derived().segment_meshes.end(),
      [](const Mesh& mesh) {
        return mesh.style == RenderStyleFromSurface(builtin_surface_styles::kCurb);
      });
  ROAD_TEST_EXPECT(curb_mesh != state.derived().segment_meshes.end(),
                   "the gutter has no surface of its own");
  std::map<std::tuple<double, double, double>, std::set<std::uint32_t>> at_position{};
  for (const std::uint32_t index : curb_mesh->indices) {
    const Vec3d& vertex = curb_mesh->vertices[index];
    at_position[{vertex.x, vertex.y, vertex.z}].insert(index);
  }
  std::size_t split_positions = 0;
  for (const auto& [position, indices] : at_position) {
    (void)position;
    if (indices.size() > 1) ++split_positions;
  }
  ROAD_TEST_EXPECT(split_positions > 0,
                   "no vertex was split, so the gutter still shades as one surface");
  return true;
}

bool a_corner_carries_one_line_per_boundary(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto node = state.graph().segments.front().node_b;
  const auto branch = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, node});
  ROAD_TEST_EXPECT(branch.ok, branch.error);

  std::map<std::uint64_t, std::size_t> lines_through_the_corner{};
  for (const auto& marking : state.derived().markings) {
    if (marking.owner.kind != city::road::MarkingOwner::Kind::kJunction)
      continue;
    ++lines_through_the_corner[marking.boundary_id];
  }
  ROAD_TEST_EXPECT(!lines_through_the_corner.empty(),
                   "no line was carried through the corner");
  for (const auto& [boundary_id, count] : lines_through_the_corner) {
    ROAD_TEST_EXPECT(count == 1,
                     "boundary " + std::to_string(boundary_id) + " drew " +
                         std::to_string(count) + " lines through one corner");
  }
  return true;
}

bool a_crossing_stays_on_the_roadway(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);

  // The roadway reaches 2.65 either side: the gutter's channel takes the rest
  // of the 3.0 lane and its top belongs to the walkway.
  std::size_t checked = 0;
  for (const auto& marking : state.derived().markings) {
    if (marking.role != city::road::MarkingRole::kCrosswalk &&
        marking.role != city::road::MarkingRole::kStopLine) {
      continue;
    }
    if (marking.polygon.empty()) continue;
    const bool east = std::all_of(
        marking.polygon.begin(), marking.polygon.end(),
        [](const Vec3d& point) { return point.x > 3.0; });
    if (!east) continue;
    ++checked;
    for (const Vec3d& point : marking.polygon) {
      ROAD_TEST_EXPECT(std::abs(point.y) <= 2.65 + 1e-6,
                       "a crossing was painted onto the gutter at y=" +
                           std::to_string(point.y));
    }
  }
  ROAD_TEST_EXPECT(checked > 0, "the east approach carried no crossing");
  return true;
}

bool a_junction_carries_the_edge_profile_it_was_given(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), layout});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), layout, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1, "the guttered roads did not form one junction");

  std::size_t standing = 0;
  for (const auto& strip : junctions.front()->junction_geometry.surface_strips) {
    ROAD_TEST_EXPECT(strip.left.size() == strip.right.size() && !strip.left.empty(),
                     "a junction strip is incomplete");
    bool flat_in_plan = true;
    bool apart_in_height = false;
    for (std::size_t i = 0; i < strip.left.size(); ++i) {
      if (std::hypot(strip.left[i].x - strip.right[i].x,
                     strip.left[i].y - strip.right[i].y) > 1e-6) {
        flat_in_plan = false;
      }
      if (std::abs(strip.left[i].z - strip.right[i].z) > 1e-6) {
        apart_in_height = true;
      }
    }
    if (flat_in_plan && apart_in_height) ++standing;
  }
  ROAD_TEST_EXPECT(standing > 0,
                   "the junction flattened the gutter into a slope");
  return true;
}

bool a_carriageway_edge_line_is_painted_on_the_road(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  ROAD_TEST_EXPECT(draw_straight_road(state, layout, 60.0),
                   "the guttered road could not be drawn");

  // The roadway runs to 2.65 either side; an edge line clears the gutter by its
  // own half width.
  std::size_t checked = 0;
  for (const auto& marking : state.derived().markings) {
    if (marking.role != city::road::MarkingRole::kCarriagewayEdge) continue;
    ROAD_TEST_EXPECT(!marking.points.empty(), "an edge line has no geometry");
    ++checked;
    const double half = marking.paint.width_m * 0.5;
    for (const Vec3d& point : marking.points) {
      ROAD_TEST_EXPECT(std::abs(point.y) + half <= 2.65 + 1e-9,
                       "an edge line reaches onto the gutter: centre y=" +
                           std::to_string(point.y) + " half width " +
                           std::to_string(half));
    }
  }
  ROAD_TEST_EXPECT(checked == 2, "the road did not carry two edge lines");
  return true;
}

bool a_gutter_keeps_its_width_where_it_meets_another_layout(std::string& failure) {
  RoadState state{};
  const auto guttered = road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  city::road::RoadLayoutTemplate no_left = road_fixture::GutteredLayout(0);
  no_left.strips.erase(no_left.strips.begin());
  no_left.boundaries.erase(no_left.boundaries.begin() + 1);
  no_left.alignment_offset_from_left_m = road_fixture::CentredAlignmentOffset(no_left);
  const auto plain = road_fixture::AddLayout(state, no_left);
  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), guttered});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), plain, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1, "the two layouts did not form one junction");

  bool found_collapsed_face = false;
  for (const auto& strip : junctions.front()->junction_geometry.surface_strips) {
    const double entered = std::hypot(strip.left.front().x - strip.right.front().x,
                                      strip.left.front().y - strip.right.front().y);
    const double left = std::hypot(strip.left.back().x - strip.right.back().x,
                                   strip.left.back().y - strip.right.back().y);
    if (std::min(entered, left) <= 1e-6 && std::max(entered, left) > 1e-6) {
      found_collapsed_face = true;
    }
    city::road::JunctionGeometry one{};
    one.surface_strips.push_back(strip);
    const auto emitted = city::road::generation::emit_junction(one);
    ROAD_TEST_EXPECT(emitted.ok,
                     "a mixed-layout junction face could not be emitted");
    for (const auto& mesh : emitted.value.surface_meshes) {
      ROAD_TEST_EXPECT(mesh_faces_up(mesh),
                       "a mixed-layout junction face is inverted");
    }
  }
  ROAD_TEST_EXPECT(found_collapsed_face,
                   "a missing side face was not collapsed at the carriageway edge");
  return true;
}

bool unlike_guttered_roads_join_road_outer_to_road_outer(std::string& failure) {
  RoadState state{};
  const auto guttered =
      road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
  city::road::RoadLayoutTemplate shouldered =
      road_fixture::ShoulderedLayout(0);
  const city::road::RoadLayoutTemplate gutter_profile =
      road_fixture::GutteredLayout(0);
  shouldered.boundaries[1] = gutter_profile.boundaries[1];
  shouldered.boundaries[1].marking = {};
  shouldered.boundaries[shouldered.boundaries.size() - 2] = gutter_profile.boundaries[gutter_profile.boundaries.size() - 2];
  shouldered.boundaries[shouldered.boundaries.size() - 2].marking = {};
  const auto guttered_shoulder =
      road_fixture::AddLayout(state, std::move(shouldered));

  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), guttered});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const auto branch = state.AddSegmentConnectedToSegment(
      city::road::AddSegmentConnectedToSegmentRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}),
          guttered_shoulder, base.value, 40.0});
  ROAD_TEST_EXPECT(branch.ok, branch.error);
  const auto junctions = road_test_view::junctions(state.derived());
  ROAD_TEST_EXPECT(junctions.size() == 1,
                   "unlike guttered roads did not form one junction");

  const auto world_point = [](const city::road::ConnectionGate& gate,
                              const city::road::SectionBoundarySample& sample) {
    const double lateral = gate.approach.endpoint_role == EndpointRole::kEnd
                               ? -sample.lateral_m
                               : sample.lateral_m;
    return Vec3d{gate.position.x + gate.lateral.x * lateral,
                 gate.position.y + gate.lateral.y * lateral,
                 gate.position.z + sample.height_m};
  };
  const auto horizontal_distance = [](const Vec3d& a, const Vec3d& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  };

  std::vector<Vec3d> expected_outer{};
  for (const auto& gate : road_test_view::gates_of(*junctions.front())) {
    ROAD_TEST_EXPECT(gate.boundaries.size() >= 2,
                     "a mixed-layout gate has no road outer boundaries");
    expected_outer.push_back(world_point(gate, gate.boundaries.front()));
    expected_outer.push_back(world_point(gate, gate.boundaries.back()));
  }
  std::vector<Vec3d> resolved_outer{};
  bool kept_gutter_top = false;
  for (const auto& strip :
       junctions.front()->junction_geometry.surface_strips) {
    if (strip.style == RenderStyleFromSurface(builtin_surface_styles::kCurb) &&
        !strip.left.empty() && !strip.right.empty() &&
        std::abs(horizontal_distance(strip.left.front(), strip.right.front()) -
                 0.1) <= 1e-6 &&
        std::abs(horizontal_distance(strip.left.back(), strip.right.back()) -
                 0.1) <= 1e-6 &&
        std::abs(strip.left.front().z - strip.right.front().z) <= 1e-6 &&
        std::abs(strip.left.back().z - strip.right.back().z) <= 1e-6) {
      kept_gutter_top = true;
    }
    if (strip.style !=
        RenderStyleFromSurface(builtin_surface_styles::kSidewalk)) {
      continue;
    }
    ROAD_TEST_EXPECT(!strip.left.empty() && !strip.right.empty(),
                     "a junction sidewalk strip has no boundary curves");
    ROAD_TEST_EXPECT(
        std::abs(horizontal_distance(strip.left.front(), strip.right.front()) -
                 1.9) <=
                1e-6 &&
            std::abs(horizontal_distance(strip.left.back(), strip.right.back()) -
                     1.9) <=
                1e-6,
        "joining different roads changed the gutter top or sidewalk width");
    resolved_outer.push_back(strip.right.front());
    resolved_outer.push_back(strip.right.back());
  }
  ROAD_TEST_EXPECT(resolved_outer.size() == expected_outer.size(),
                   "junction sidewalk outer edge count does not match its gates");
  for (const Vec3d& expected : expected_outer) {
    const auto found = std::find_if(
        resolved_outer.begin(), resolved_outer.end(),
        [&](const Vec3d& actual) {
          return horizontal_distance(expected, actual) <= 1e-6 &&
                 std::abs(expected.z - actual.z) <= 1e-6;
        });
    ROAD_TEST_EXPECT(
        found != resolved_outer.end(),
        "a junction connected a gutter point instead of the road outer edge at " +
            std::to_string(expected.x) + "," + std::to_string(expected.y));
  }
  ROAD_TEST_EXPECT(kept_gutter_top,
                   "joining different roads changed the 0.1m gutter top");
  return true;
}

bool unlike_side_profiles_form_a_degree_two_corner(std::string& failure) {
  for (const bool reversed : {false, true}) {
    RoadState state{};
    const auto guttered =
        road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    const auto shouldered =
        road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}),
        reversed ? shouldered : guttered});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const RoadNodeId endpoint = state.graph().segments.front().node_b;
    const auto corner = state.AddSegmentConnectedTo(
        city::road::AddSegmentConnectedToRequest{
            MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}),
            reversed ? guttered : shouldered, endpoint});
    ROAD_TEST_EXPECT(
        corner.ok,
        "degree-two semantic side mapping rejected unlike profiles: " +
            corner.error);
    const auto connections = road_test_view::corners(state.derived());
    ROAD_TEST_EXPECT(connections.size() == 1,
                     "unlike profiles did not form one degree-two connection");
    ROAD_TEST_EXPECT(
        !connections.front()->connection_geometry.surface_strips.empty(),
        "unlike profiles produced no connecting surfaces");
    const auto& curves = connections.front()->connection_geometry.boundary_curves;
    const auto has_pair = [&curves](std::uint64_t a, std::uint64_t b) {
      return std::any_of(curves.begin(), curves.end(), [a, b](const auto& curve) {
        return (curve.source_boundary_id == a && curve.target_boundary_id == b) ||
               (curve.source_boundary_id == b && curve.target_boundary_id == a);
      });
    };
    ROAD_TEST_EXPECT(has_pair(100, 150) && has_pair(300, 250),
                     "degree-two mapping did not join carriageway edges");
    ROAD_TEST_EXPECT(has_pair(100, 100) && has_pair(300, 300),
                     "degree-two mapping did not keep road outer edges fixed");
    for (const auto& strip :
         connections.front()->connection_geometry.surface_strips) {
      city::road::ConnectionGeometry one{};
      one.surface_strips.push_back(strip);
      const auto emitted = city::road::generation::emit_connection(one);
      ROAD_TEST_EXPECT(emitted.ok && emitted.value.size() == 1,
                       "a semantic side strip was not emitted");
      if (!mesh_faces_up(emitted.value.front())) {
        failure = "inverted degree-two strip " +
                  std::to_string(strip.left_boundary_id) + "/" +
                  std::to_string(strip.right_boundary_id) + " style " +
                  std::to_string(strip.style.value) + " winding " +
                  std::to_string(static_cast<int>(strip.winding));
        return false;
      }
    }
  }
  return true;
}

bool asymmetric_mixed_width_degree_two_corner_keeps_edges_inside_gates(
    std::string& failure) {
  RoadState state{};
  auto narrow = road_fixture::GutteredLayout(0);
  narrow.strips.erase(narrow.strips.begin());
  narrow.boundaries.erase(narrow.boundaries.begin() + 1);
  narrow.alignment_offset_from_left_m = road_fixture::CentredAlignmentOffset(narrow);
  const auto narrow_id = road_fixture::AddLayout(state, std::move(narrow));
  const auto wide_id =
      road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
  ROAD_TEST_EXPECT(narrow_id != 0 && wide_id != 0,
                   "asymmetric mixed-width layouts were rejected");

  const auto base = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}), narrow_id});
  ROAD_TEST_EXPECT(base.ok, base.error);
  const RoadNodeId endpoint = state.graph().segments.front().node_b;
  const auto corner = state.AddSegmentConnectedTo(
      city::road::AddSegmentConnectedToRequest{
          MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}), wide_id, endpoint});
  ROAD_TEST_EXPECT(corner.ok, corner.error);
  const auto corners = road_test_view::corners(state.derived());
  ROAD_TEST_EXPECT(corners.size() == 1,
                   "asymmetric mixed-width roads did not form one corner");
  const auto& connection = *corners.front();
  const auto node_it = std::find_if(
      state.graph().nodes.begin(), state.graph().nodes.end(),
      [&connection](const city::road::RoadNode& node) {
        return node.id == connection.node_id;
      });
  ROAD_TEST_EXPECT(node_it != state.graph().nodes.end(),
                   "asymmetric mixed-width corner node is missing");

  for (const auto& approach : connection.approaches) {
    const double gate_distance =
        (approach.gate.position.x - node_it->position.x) *
            approach.tangent.x +
        (approach.gate.position.y - node_it->position.y) *
            approach.tangent.y;
    for (const auto& strip : connection.connection_geometry.surface_strips) {
      for (const auto points : {&strip.left, &strip.right}) {
        for (const Vec3d& point : *points) {
          const double node_to_point =
              (point.x - node_it->position.x) * approach.tangent.x +
              (point.y - node_it->position.y) * approach.tangent.y;
          ROAD_TEST_EXPECT(
              node_to_point <= gate_distance + 1e-6,
              "a degree-two mixed-width corner extends past an approach gate: "
                  "projection=" + std::to_string(node_to_point) +
                  " gate=" + std::to_string(gate_distance));
        }
      }
    }
  }
  return true;
}

bool corridor_extension_uses_degree_two_semantic_side_mapping(
    std::string& failure) {
  for (const bool reversed : {false, true}) {
    RoadState state{};
    const auto guttered =
        road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
    const auto shouldered =
        road_fixture::AddLayout(state, road_fixture::ShoulderedLayout(0));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}),
        reversed ? shouldered : guttered});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto* corridor = FindCorridorForSegment(state.graph(), base.value);
    const auto segment = std::find_if(
        state.graph().segments.begin(), state.graph().segments.end(),
        [id = base.value](const RoadSegment& item) { return item.id == id; });
    ROAD_TEST_EXPECT(corridor != nullptr && segment != state.graph().segments.end(),
                     "mixed-profile extension source is missing");
    const RoadCorridorId corridor_id = corridor->id;
    const RoadNodeId endpoint_id = segment->node_b;

    const auto extended = state.ExtendCorridorFromEnd(
        city::road::ExtendCorridorFromEndRequest{
            corridor_id, endpoint_id,
            MakePath({MakeLine({0.0, 0.0}, {0.0, 40.0})}),
            reversed ? guttered : shouldered});
    ROAD_TEST_EXPECT(
        extended.ok,
        "corridor extension bypassed the degree-two semantic resolver: " +
            extended.error);

    const auto connections = road_test_view::corners(state.derived());
    ROAD_TEST_EXPECT(connections.size() == 1,
                     "mixed-profile extension did not form one corner");
    const auto& curves =
        connections.front()->connection_geometry.boundary_curves;
    const auto has_pair = [&curves](std::uint64_t a, std::uint64_t b) {
      return std::any_of(curves.begin(), curves.end(), [a, b](const auto& curve) {
        return (curve.source_boundary_id == a && curve.target_boundary_id == b) ||
               (curve.source_boundary_id == b && curve.target_boundary_id == a);
      });
    };
    ROAD_TEST_EXPECT(has_pair(100, 150) && has_pair(300, 250),
                     "extension did not join carriageway edges semantically");
    ROAD_TEST_EXPECT(has_pair(100, 100) && has_pair(300, 300),
                     "extension did not preserve road outer edges");
  }
  return true;
}

bool road_does_not_enter_wire_core(std::string& failure) {
  const std::filesystem::path root = std::filesystem::current_path();
  const std::filesystem::path wire_domain = root / "domains" / "wire";
  if (!std::filesystem::exists(wire_domain)) {
    return true;
  }
  for (const auto& entry : std::filesystem::recursive_directory_iterator(wire_domain)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    const auto ext = entry.path().extension().string();
    if (ext != ".hpp" && ext != ".cpp" && ext != ".txt") {
      continue;
    }
    std::ifstream in(entry.path());
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    ROAD_TEST_EXPECT(text.find("city/road") == std::string::npos,
                     "wire core references road include: " + entry.path().string());
  }
  return true;
}

bool near(double a, double b) { return std::abs(a - b) <= 1e-6; }

bool an_outer_end_gutter_stays_inside_the_road_width(std::string& failure) {
  RoadState state{};
  const auto street = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0));
  ROAD_TEST_EXPECT(street != 0, "a street with gutters at its outer ends was rejected");
  const auto segment = state.AddSegment(city::road::AddSegmentRequest{
      MakePath({MakeLine({0.0, 0.0}, {40.0, 0.0})}), street});
  ROAD_TEST_EXPECT(segment.ok, segment.error);
  for (const auto* section : road_test_view::sections(state.derived())) {
    ROAD_TEST_EXPECT(near(section->boundaries.front().lateral_m, -2.0) &&
                         near(section->boundaries.back().lateral_m, 2.0),
                     "the street is not 4 m from gutter back to gutter back");
    const auto& layout = state.graph().layout_templates.front();
    const auto left = city::road::internal::lane_position(
        layout, layout.lane_bands.front(), *section);
    const auto right = city::road::internal::lane_position(
        layout, layout.lane_bands.back(), *section);
    ROAD_TEST_EXPECT(left.ok && right.ok && near(left.value.lateral_m, -1.0) &&
                         near(right.value.lateral_m, 1.0) &&
                         near(left.value.height_m, right.value.height_m),
                     "the gutters pushed the lanes off their centres");
  }
  bool has_gutter_mesh = false;
  for (const auto& mesh : state.derived().segment_meshes) {
    ROAD_TEST_EXPECT(mesh_faces_up(mesh), "a street face is inverted");
    has_gutter_mesh |= mesh.style == RenderStyleFromSurface(builtin_surface_styles::kCurb);
  }
  ROAD_TEST_EXPECT(has_gutter_mesh, "the outer end gutters were not built");

  auto spilling = road_fixture::LocalStreetLayout(0);
  for (auto& point : spilling.boundaries.front().contour) point.lateral_m -= 0.1;
  ROAD_TEST_EXPECT(!state.AddRoadLayoutTemplate(
                             city::road::AddRoadLayoutTemplateRequest{spilling}).ok,
                   "an outer end profile was allowed outside the road");
  auto endless = road_fixture::LocalStreetLayout(0);
  endless.boundaries.pop_back();
  ROAD_TEST_EXPECT(!state.AddRoadLayoutTemplate(
                             city::road::AddRoadLayoutTemplateRequest{endless}).ok,
                   "a layout without its right outer end was accepted");
  return true;
}

bool a_road_class_is_required_and_saved(std::string& failure) {
  RoadState state{};
  auto unspecified = road_fixture::BidirectionalLayout(0);
  unspecified.road_class = RoadClass::kUnspecified;
  const auto rejected = state.AddRoadLayoutTemplate(
      city::road::AddRoadLayoutTemplateRequest{unspecified});
  ROAD_TEST_EXPECT(!rejected.ok && rejected.failure_category ==
                                       CommitFailureCategory::kInvalidInput,
                   "a layout with no road class was accepted");
  for (const RoadClass road_class :
       {RoadClass::kLocal, RoadClass::kCollector, RoadClass::kArterial}) {
    auto layout = road_fixture::BidirectionalLayout(0);
    layout.road_class = road_class;
    ROAD_TEST_EXPECT(road_fixture::AddLayout(state, layout) != 0,
                     "a classed layout was rejected");
  }
  const auto saved = state.Save();
  ROAD_TEST_EXPECT(saved.ok, saved.error);
  const auto loaded = RoadState::Load(saved.value);
  ROAD_TEST_EXPECT(loaded.ok, loaded.error);
  for (const auto& layout : state.graph().layout_templates) {
    const auto restored = std::find_if(
        loaded.value.graph().layout_templates.begin(),
        loaded.value.graph().layout_templates.end(),
        [&layout](const auto& candidate) { return candidate.id == layout.id; });
    ROAD_TEST_EXPECT(restored != loaded.value.graph().layout_templates.end() &&
                         restored->road_class == layout.road_class,
                     "the road class did not survive saving");
  }
  return true;
}

bool lights_stand_where_larger_roads_meet(std::string& failure) {
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto collector = road_fixture::BidirectionalLayout(0);
  const Vec2d ends[] = {{-40.0, 0.0}, {0.0, 40.0}, {40.0, 0.0}, {0.0, -40.0}};
  for (std::size_t larger = 0; larger <= 4; ++larger) {
    for (const bool all_stop : {false, true}) {
      RoadState state{};
      RoadNodeId center = 0;
      for (std::size_t index = 0; index < 4; ++index) {
        const auto layout = road_fixture::AddLayout(state, index < larger ? collector : street);
        const Path path = MakePath({MakeLine({0.0, 0.0}, ends[index])});
        const auto added = center == 0
                               ? state.AddSegment(city::road::AddSegmentRequest{path, layout})
                               : state.AddSegmentConnectedTo(
                                     city::road::AddSegmentConnectedToRequest{path, layout, center});
        ROAD_TEST_EXPECT(added.ok, added.error);
        if (center == 0) center = state.graph().segments.front().node_a;
      }
      if (all_stop)
        ROAD_TEST_EXPECT(state.SetJunctionPriority({center, city::road::JunctionPriority::kAllStop, {}}).ok,
                         "the junction does not take the choice");
      for (const auto& approach : road_test_view::junctions(state.derived()).front()->approaches)
        ROAD_TEST_EXPECT(approach.signalled == (larger >= 3 && !all_stop),
                         std::to_string(larger) + " larger roads" + (all_stop ? ", all stop" : "") + ": wrong lights");
    }
  }
  return true;
}

struct JunctionArm {
  Vec2d end{};
  city::road::RoadLayoutTemplate layout{};
  bool stop_line = false;
  bool crosswalk = false;
};

bool road_class_decides_junction_stop_lines_and_crosswalks(std::string& failure) {
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto wide_street = road_fixture::LocalStreetLayout(0, 5.0);
  const auto narrow = road_fixture::LocalStreetLayout(0, 3.6);
  const auto alley = road_fixture::LocalStreetLayout(0, 2.7);
  const auto collector = road_fixture::BidirectionalLayout(0);
  const Vec2d west{-40.0, 0.0}, east{40.0, 0.0}, north{0.0, 40.0}, south{0.0, -40.0};
  const struct {
    const char* name;
    std::vector<JunctionArm> arms;
  } scenarios[] = {
      {"street T", {{west, street}, {east, street}, {north, street}}},
      {"street Y",
       {{{-34.64, -20.0}, street}, {{34.64, -20.0}, street}, {north, street}}},
      {"street fork",
       {{west, street}, {{37.59, 13.68}, street}, {{37.59, -13.68}, street}}},
      {"equal street cross",
       {{west, street}, {north, street}, {east, street}, {south, street}}},
      {"narrow street across a wide one",
       {{west, wide_street}, {north, street, true}, {east, wide_street},
        {south, street, true}}},
      {"alley across a wide one",
       {{west, wide_street}, {north, alley}, {east, wide_street}, {south, alley}}},
      {"alley across a narrow one",
       {{west, narrow}, {north, alley}, {east, narrow}, {south, alley}}},
      {"narrow street onto a collector",
       {{west, collector}, {east, collector}, {north, narrow, true}}},
      {"alley onto a collector",
       {{west, collector}, {east, collector}, {north, alley}}},
      {"alley across a collector",
       {{west, collector}, {north, alley}, {east, collector}, {south, alley}}},
      {"collector T",
       {{west, collector, true, true}, {east, collector, true, true},
        {north, collector, true, true}}},
      {"street into a collector T",
       {{west, collector, true, true}, {north, collector, true, true},
        {east, collector, true, true}, {south, street, true}}},
  };
  for (const auto& scenario : scenarios) {
    RoadState state{};
    RoadNodeId center = 0;
    for (const JunctionArm& arm : scenario.arms) {
      const auto layout = road_fixture::AddLayout(state, arm.layout);
      const Path path = MakePath({MakeLine({0.0, 0.0}, arm.end)});
      const auto added =
          center == 0
              ? state.AddSegment(city::road::AddSegmentRequest{path, layout})
              : state.AddSegmentConnectedTo(
                    city::road::AddSegmentConnectedToRequest{path, layout, center});
      ROAD_TEST_EXPECT(added.ok, std::string(scenario.name) + ": " + added.error);
      if (center == 0) center = state.graph().segments.front().node_a;
    }
    for (std::size_t index = 0; index < scenario.arms.size(); ++index) {
      const auto has = [&](MarkingRole role) {
        return std::any_of(
            state.derived().markings.begin(), state.derived().markings.end(),
            [&](const city::road::DerivedMarking& marking) {
              if (marking.role != role) return false;
              Vec2d center{};
              for (const auto* points : {&marking.points, &marking.polygon}) {
                for (const Vec3d& point : *points) {
                  center.x += point.x;
                  center.y += point.y;
                }
              }
              const auto along = [&center](const JunctionArm& arm) {
                return center.x * arm.end.x + center.y * arm.end.y;
              };
              return std::all_of(scenario.arms.begin(), scenario.arms.end(),
                                 [&](const JunctionArm& arm) {
                                   return along(arm) <= along(scenario.arms[index]);
                                 });
            });
      };
      ROAD_TEST_EXPECT(has(MarkingRole::kStopLine) == scenario.arms[index].stop_line,
                       std::string(scenario.name) + ": wrong stop line on arm " +
                           std::to_string(index));
      ROAD_TEST_EXPECT(has(MarkingRole::kCrosswalk) == scenario.arms[index].crosswalk,
                       std::string(scenario.name) + ": wrong crosswalk on arm " +
                           std::to_string(index));
    }
  }
  return true;
}

bool edge_lines_leave_the_crosswalk_clear(std::string& failure) {
  RoadState state{};
  const auto layout = road_fixture::AddLayout(state, road_fixture::BidirectionalLayout(0));
  ROAD_TEST_EXPECT(state.AddSegment({MakePath({MakeLine({-60.0, 0.0}, {60.0, 0.0})}), layout}).ok &&
                       state.AddSegment({MakePath({MakeLine({0.0, -60.0}, {0.0, 60.0})}), layout}).ok,
                   "the roads do not cross");
  const auto& junction = *road_test_view::junctions(state.derived()).front();
  std::size_t crossed = 0;
  std::size_t beyond = 0;
  for (const auto& approach : junction.approaches) {
    ROAD_TEST_EXPECT(approach.crosswalk_distance_m.has_value(), "a road has no crosswalk");
    ++crossed;
    const Vec3d out = approach.gate.tangent;
    const double middle_m = std::abs(*approach.crosswalk_distance_m - approach.gate_segment_distance_m);
    for (const DerivedMarking& marking : state.derived().markings) {
      if (marking.role != MarkingRole::kCarriagewayEdge || marking.owner.segment_id != approach.key.segment_id) continue;
      double least_m = 1e9;
      double most_m = -1e9;
      for (const Vec3d& point : marking.points) {
        const double along_m = (point.x - approach.gate.position.x) * out.x + (point.y - approach.gate.position.y) * out.y;
        least_m = std::min(least_m, along_m);
        most_m = std::max(most_m, along_m);
      }
      ROAD_TEST_EXPECT(most_m < middle_m - approach.crosswalk_half_length_m + 1e-6 ||
                           least_m > middle_m + approach.crosswalk_half_length_m - 1e-6,
                       "an edge line runs over a crosswalk, from " + std::to_string(least_m) + " to " +
                           std::to_string(most_m) + " m");
      beyond += least_m > middle_m ? 1 : 0;
    }
  }
  ROAD_TEST_EXPECT(crossed == 4 && beyond == 8, std::to_string(beyond) + " edge lines go on past " +
                                                    std::to_string(crossed) + " crosswalks");
  return true;
}

bool stop_lines_stand_back_from_the_crosswalk(std::string& failure) {
  for (const bool away : {false, true}) {
    for (const double length : {40.0, 14.0}) {
      RoadState state{};
      const auto layout =
          road_fixture::AddLayout(state, road_fixture::GutteredLayout(0));
      const auto base = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({MakeLine({-40.0, 0.0}, {0.0, 0.0})}), layout});
      ROAD_TEST_EXPECT(base.ok, base.error);
      const RoadNodeId center = state.graph().segments.front().node_b;
      for (const Vec2d end : {Vec2d{40.0, 0.0}, Vec2d{0.0, length}}) {
        const auto arm = state.AddSegmentConnectedTo(
            city::road::AddSegmentConnectedToRequest{
                MakePath({away ? MakeLine({0.0, 0.0}, end)
                               : MakeLine(end, {0.0, 0.0})}),
                layout, center,
                away ? EndpointRole::kStart : EndpointRole::kEnd});
        ROAD_TEST_EXPECT(arm.ok, arm.error);
      }
      double crossing_end = 0.0;
      double stop = 0.0;
      double center_line_start = 1e9;
      for (const auto& marking : state.derived().markings) {
        const auto& points =
            marking.polygon.empty() ? marking.points : marking.polygon;
        if (!std::all_of(points.begin(), points.end(), [](const Vec3d& point) {
              return point.y > 3.0;
            }))
          continue;
        for (const Vec3d& point : points) {
          if (marking.role == MarkingRole::kCrosswalk)
            crossing_end = std::max(crossing_end, point.y);
          if (marking.role == MarkingRole::kCenterLine)
            center_line_start = std::min(center_line_start, point.y);
          if (marking.role == MarkingRole::kStopLine) {
            stop = point.y;
            // Traffic keeps left, so it comes south on the east side.
            ROAD_TEST_EXPECT(point.x >= -1e-6,
                             "the stop line reaches into the leaving lane");
          }
        }
      }
      ROAD_TEST_EXPECT(crossing_end > 0.0 && stop > crossing_end + 0.3,
                       "the stop line is not behind the crosswalk: stop " +
                           std::to_string(stop) + ", crosswalk ends " +
                           std::to_string(crossing_end));
      ROAD_TEST_EXPECT(std::abs(center_line_start - stop) <= 1e-6,
                       "the centre line does not end at the stop line");
    }
  }
  return true;
}

bool narrow_local_streets_cut_their_corners(std::string& failure) {
  const struct {
    double width_m;
    Vec2d branch_end;
    std::size_t cuts;
  } scenarios[] = {
      {4.0, {0.0, 40.0}, 2}, {4.0, {28.28, 28.28}, 1}, {6.0, {0.0, 40.0}, 0}};
  for (const auto& scenario : scenarios) {
    RoadState state{};
    const auto street = road_fixture::AddLayout(
        state, road_fixture::LocalStreetLayout(0, scenario.width_m));
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), street});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, scenario.branch_end)}), street,
            base.value, 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    const auto junctions = road_test_view::junctions(state.derived());
    ROAD_TEST_EXPECT(junctions.size() == 1, "the streets did not form one junction");
    std::size_t cuts = 0;
    for (const auto& corner : junctions.front()->junction_corners) {
      if (corner.cut_m <= 0.0) continue;
      ++cuts;
      ROAD_TEST_EXPECT(near(corner.cut_m, 2.0) && corner.radius_m == 0.0,
                       "a street corner is not cut by 2 m");
    }
    ROAD_TEST_EXPECT(cuts == scenario.cuts,
                     "wrong number of cut corners: " + std::to_string(cuts));
    std::size_t outer_cuts = 0;
    for (const auto& strip : junctions.front()->junction_geometry.surface_strips) {
      std::size_t site_cuts = 0;
      for (std::size_t index = 1; index < strip.right.size(); ++index) {
        site_cuts += near(std::hypot(strip.right[index].x - strip.right[index - 1].x,
                                     strip.right[index].y - strip.right[index - 1].y), 2.0) ? 1 : 0;
      }
      if (cuts > 0 && site_cuts == 1 &&
          near(std::hypot(strip.right[2].x - strip.right[1].x, strip.right[2].y - strip.right[1].y), 0.0)) {
        ++outer_cuts;
        // The site turns sharply, and what lies along it keeps its width.
        const double width_m = distance_to_line(strip.left.front(), strip.right);
        for (const Vec3d& point : strip.left) {
          ROAD_TEST_EXPECT(near(distance_to_line(point, strip.right), width_m),
                           "a gutter changes its width round a cut corner");
        }
      }
      city::road::JunctionGeometry one{};
      one.surface_strips.push_back(strip);
      const auto emitted = city::road::generation::emit_junction(one);
      ROAD_TEST_EXPECT(emitted.ok, emitted.error);
      for (const auto& mesh : emitted.value.surface_meshes)
        ROAD_TEST_EXPECT(mesh_faces_up(mesh), "a cut corner face is inverted");
    }
    ROAD_TEST_EXPECT(outer_cuts == cuts, "the site edge was cut " + std::to_string(outer_cuts) + " times, not " + std::to_string(cuts) + ", at " +
                                           std::to_string(scenario.width_m) + " m, " + std::to_string(scenario.branch_end.x));
  }
  return true;
}

bool a_gutter_ends_whole_at_a_lane_without_one(std::string& failure) {
  RoadState state{};
  const auto street = road_fixture::AddLayout(state, road_fixture::LocalStreetLayout(0, 4.0));
  std::size_t ends = 0;
  for (const bool bare_left : {true, false}) {
    RoadState here = state;
    auto lane_layout = road_fixture::LocalStreetLayout(0, 3.0);
    auto& bare = bare_left ? lane_layout.boundaries.front() : lane_layout.boundaries.back();
    bare = road_fixture::PaintedLineBoundary(bare.boundary_id, BoundaryRole::kOuterEdge, {});
    const auto lane = road_fixture::AddLayout(here, lane_layout);
    const auto base = here.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), street});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = here.AddSegmentConnectedToSegment(city::road::AddSegmentConnectedToSegmentRequest{
        MakePath({MakeLine({0.0, 0.0}, {10.0, 40.0})}), lane, base.value, 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    ROAD_TEST_EXPECT(junction_fan_is_valid(here, "a lane with one gutter", failure), failure);
    const auto junctions = road_test_view::junctions(here.derived());
    ROAD_TEST_EXPECT(junctions.size() == 1, "the lane did not join");
    const auto& strips = junctions.front()->junction_geometry.surface_strips;
    std::size_t closed = 0;
    for (std::size_t index = 0; index < strips.size(); ++index) {
      const auto& strip = strips[index];
      if (!strip.closes_end) continue;
      ++closed;
      std::size_t last = index;
      while (last > 0 && strips[last - 1].closes_end) --last;
      std::size_t first = --last;
      while (first > 0 && strips[first - 1].right == strips[first].left) --first;
      const auto& inner = strips[first].left;
      const auto& outer = strips[last].right;
      const double width_m = distance_to_line(inner.front(), outer);
      ROAD_TEST_EXPECT(width_m > 0.3, "the corner has no gutter");
      double turned = 0.0;
      double before = 0.0;
      for (std::size_t point = 1; point < inner.size(); ++point) {
        const double heading = std::atan2(inner[point].y - inner[point - 1].y, inner[point].x - inner[point - 1].x);
        if (point > 1) turned += std::remainder(heading - before, 2.0 * std::numbers::pi);
        before = heading;
      }
      const double whole = bare_left ? std::numbers::pi - std::atan2(40.0, 10.0) : std::atan2(40.0, 10.0);
      ROAD_TEST_EXPECT(std::abs(turned) > 0.4 * whole && std::abs(turned) < 0.5 * whole + 1e-3,
                       "the gutter turns " + std::to_string(turned) + " towards the lane that has none");
      for (const Vec3d& point : inner)
        ROAD_TEST_EXPECT(near(distance_to_line(point, outer), width_m), "the gutter narrows round the corner to " +
                                                                            std::to_string(distance_to_line(point, outer)));
      // The end closes what stands above the lane, and faces the lane.
      for (std::size_t point = 0; point < strip.right.size(); ++point)
        ROAD_TEST_EXPECT(std::ranges::any_of(strips, [&](const auto& run) {
                           return !run.closes_end && (run.left.front() == strip.right[point] || run.left.back() == strip.right[point] ||
                                                      run.right.front() == strip.right[point] || run.right.back() == strip.right[point]);
                         }), "the end does not meet the gutter");
      city::road::JunctionGeometry one{};
      one.surface_strips.push_back(strip);
      const auto emitted = city::road::generation::emit_junction(one);
      ROAD_TEST_EXPECT(emitted.ok, emitted.error);
      const auto& mesh = emitted.value.surface_meshes.front();
      double towards_lane = 0.0;
      for (std::size_t at = 0; at + 2 < mesh.indices.size(); at += 3) {
        const Vec3d& a = mesh.vertices[mesh.indices[at]];
        const Vec3d& b = mesh.vertices[mesh.indices[at + 1]];
        const Vec3d& c = mesh.vertices[mesh.indices[at + 2]];
        towards_lane += ((b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y)) * 10.0 +
                        ((b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z)) * 40.0;
      }
      ROAD_TEST_EXPECT(towards_lane > 0.0, "the end of a gutter shows its back");
    }
    ROAD_TEST_EXPECT(closed == 1, "expected one end of a gutter, not " + std::to_string(closed));
    const auto whole = city::road::generation::emit_junction(junctions.front()->junction_geometry);
    ROAD_TEST_EXPECT(whole.ok, whole.error);
    std::size_t with_runs = 0;
    for (const auto& mesh : whole.value.surface_meshes) {
      with_runs += mesh.runs.empty() ? 0 : 1;
      for (const auto& run : mesh.runs)
        ROAD_TEST_EXPECT(run.points_per_row > 2 && run.along_m.size() >= 2 &&
                             std::ranges::none_of(strips, [&](const auto& strip) {
                               return strip.closes_end && run.points_per_row * 2 == run.points.size() &&
                                      (run.points[0] == strip.left.front() || run.points[0] == strip.right.front());
                             }), "the end of a gutter is laid as if it ran on");
    }
    ROAD_TEST_EXPECT(with_runs == 1, "the gutters of a junction are laid " + std::to_string(with_runs) + " times");
    ends += closed;
  }
  ROAD_TEST_EXPECT(ends == 2, "one side of the lane was not tried");
  return true;
}

bool a_junction_surface_meets_the_crown_of_each_road(std::string& failure) {
  for (const auto& layout : {road_fixture::LocalStreetLayout(0),
                             road_fixture::BidirectionalLayout(0),
                             road_fixture::ExtraLaneLayout(0)}) {
    RoadState state{};
    const auto id = road_fixture::AddLayout(state, layout);
    const auto base = state.AddSegment(city::road::AddSegmentRequest{
        MakePath({MakeLine({-40.0, 0.0}, {40.0, 0.0})}), id});
    ROAD_TEST_EXPECT(base.ok, base.error);
    const auto branch = state.AddSegmentConnectedToSegment(
        city::road::AddSegmentConnectedToSegmentRequest{
            MakePath({MakeLine({0.0, 0.0}, {10.0, 40.0})}), id, base.value, 40.0});
    ROAD_TEST_EXPECT(branch.ok, branch.error);
    ROAD_TEST_EXPECT(junction_fan_is_valid(state, "crowned", failure), failure);
    const auto junctions = road_test_view::junctions(state.derived());
    const auto& perimeter =
        junctions.front()->junction_geometry.surface_regions.front().perimeter;
    for (const auto& gate : road_test_view::gates_of(*junctions.front())) {
      for (const auto& sample : gate.boundaries) {
        if (sample.role != BoundaryRole::kLaneDivider) continue;
        const double lateral = gate.approach.endpoint_role == EndpointRole::kEnd
                                   ? -sample.lateral_m
                                   : sample.lateral_m;
        ROAD_TEST_EXPECT(
            std::any_of(perimeter.begin(), perimeter.end(),
                        [&](const Vec3d& point) {
                          return near(point.x, gate.position.x + gate.lateral.x * lateral) &&
                                 near(point.y, gate.position.y + gate.lateral.y * lateral) &&
                                 near(point.z, gate.position.z + sample.height_m);
                        }),
            "the junction surface leaves a gap under a lane line");
      }
    }
  }
  return true;
}

bool unlike_layouts_join_at_a_corner(std::string& failure) {
  const auto street = road_fixture::LocalStreetLayout(0);
  const auto walkways = road_fixture::GutteredLayout(0);
  const auto shoulders = road_fixture::ShoulderedLayout(0);
  const auto one_sidewalk = road_fixture::AsymmetricLayout(0);
  const auto extra_lane = road_fixture::ExtraLaneLayout(0);
  const std::vector<std::pair<city::road::RoadLayoutTemplate,
                              city::road::RoadLayoutTemplate>>
      pairs{{street, walkways}, {walkways, street}, {street, shoulders},
            {shoulders, walkways}, {street, street}, {walkways, walkways},
            {one_sidewalk, one_sidewalk}, {extra_lane, street},
            {street, extra_lane}, {extra_lane, extra_lane}};
  for (std::size_t index = 0; index < pairs.size(); ++index) {
    // Drawn away from the corner the first road leaves two starts there, drawn
    // towards it an end and a start.
    for (const auto& [away, end] :
         {std::pair{false, Vec2d{0.0, 40.0}}, std::pair{false, Vec2d{0.0, -40.0}},
          std::pair{false, Vec2d{28.28, 28.28}}, std::pair{true, Vec2d{0.0, 40.0}},
          std::pair{true, Vec2d{0.0, -40.0}}, std::pair{true, Vec2d{28.28, 28.28}}}) {
      RoadState state{};
      const auto first = road_fixture::AddLayout(state, pairs[index].first);
      const auto second = road_fixture::AddLayout(state, pairs[index].second);
      const auto base = state.AddSegment(city::road::AddSegmentRequest{
          MakePath({away ? MakeLine({0.0, 0.0}, {-40.0, 0.0})
                         : MakeLine({-40.0, 0.0}, {0.0, 0.0})}),
          first});
      ROAD_TEST_EXPECT(base.ok, base.error);
      const auto& drawn = state.graph().segments.front();
      const auto corner = state.AddSegmentConnectedTo(
          city::road::AddSegmentConnectedToRequest{
              MakePath({MakeLine({0.0, 0.0}, end)}), second,
              away ? drawn.node_a : drawn.node_b});
      const std::string label =
          "pair " + std::to_string(index) + (away ? " from two starts" : "");
      ROAD_TEST_EXPECT(corner.ok, label + ": " + corner.error);
      double corner_area = 0.0;
      for (const auto& mesh : state.derived().connection_meshes) {
        ROAD_TEST_EXPECT(mesh_faces_up(mesh), label + " has an inverted face");
        for (std::size_t face = 0; face + 2 < mesh.indices.size(); face += 3) {
          corner_area += 0.5 * orient_2d(mesh.vertices[mesh.indices[face]],
                                         mesh.vertices[mesh.indices[face + 1]],
                                         mesh.vertices[mesh.indices[face + 2]]);
        }
      }
      ROAD_TEST_EXPECT(corner_area > 1.0, label + " left the corner unpaved");
      const auto corners = road_test_view::corners(state.derived());
      ROAD_TEST_EXPECT(corners.size() == 1 && !corners.front()->connection_geometry
                                                   .surface_strips.empty(),
                       "unlike layouts left the corner open");
      if (index < 2) {
        const auto& curves = corners.front()->connection_geometry.boundary_curves;
        const auto painted_edges =
            std::count_if(curves.begin(), curves.end(), [](const auto& curve) {
              return curve.carries_marking &&
                     curve.role != BoundaryRole::kLaneDivider;
            });
        ROAD_TEST_EXPECT(painted_edges == 2,
                         label + " drops an outer line in the corner, kept " +
                             std::to_string(painted_edges));
      }
    }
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
      {"P0_generates_two_lane_segment", P0_generates_two_lane_segment},
      {"P0_two_lane_mesh_shows_sidewalks_curbs_and_markings", P0_two_lane_mesh_shows_sidewalks_curbs_and_markings},
      {"mesh_uv_normals_and_material_groups_are_local",
       mesh_uv_normals_and_material_groups_are_local},
      {"junction_fan_uv_covers_basic_and_asymmetric_cases",
       junction_fan_uv_covers_basic_and_asymmetric_cases},
      {"gutter_uv_runs_along_the_road_and_the_contour",
       gutter_uv_runs_along_the_road_and_the_contour},
      {"a_kerb_of_any_height_carries_its_picture_unstretched",
       a_kerb_of_any_height_carries_its_picture_unstretched},
      {"a_shape_is_laid_along_every_kind_of_run", a_shape_is_laid_along_every_kind_of_run},
      {"blocks_stay_square_to_a_road_that_folds", blocks_stay_square_to_a_road_that_folds},
      {"a_laid_gutter_tells_its_lengths", a_laid_gutter_tells_its_lengths},
      {"a_rounded_kerb_keeps_its_rounding_at_every_height", a_rounded_kerb_keeps_its_rounding_at_every_height},
      {"every_line_state_is_painted", every_line_state_is_painted},
      {"broken_lines_run_on_past_side_streets", broken_lines_run_on_past_side_streets},
      {"lines_stop_short_of_what_stands_on_them", lines_stop_short_of_what_stands_on_them},
      {"paving_is_closed_round_what_stands_in_it", paving_is_closed_round_what_stands_in_it},
      {"broken_lines_of_a_road_keep_one_rhythm", broken_lines_of_a_road_keep_one_rhythm},
      {"a_stop_line_without_a_centre_line_is_as_long_as_a_car_is_wide",
       a_stop_line_without_a_centre_line_is_as_long_as_a_car_is_wide},
      {"traffic_on_either_side_stops_on_its_own_half",
       traffic_on_either_side_stops_on_its_own_half},
      {"lines_saved_without_sizes_open_as_drawn",
       lines_saved_without_sizes_open_as_drawn},
      {"road_elevation_profile_drives_derived_geometry",
       road_elevation_profile_drives_derived_geometry},
      {"P0_odd_lane_carriageway_mesh_has_drainage_crown",
       P0_odd_lane_carriageway_mesh_has_drainage_crown},
      {"P0_angled_segment_keeps_final_section_perpendicular", P0_angled_segment_keeps_final_section_perpendicular},
      {"P0_rejects_self_intersection_without_mutation", P0_rejects_self_intersection_without_mutation},
      {"P0_save_load_is_authoritative_and_bit_stable", P0_save_load_is_authoritative_and_bit_stable},
      {"lane_topology_validation_and_round_trip", lane_topology_validation_and_round_trip},
      {"P0_tool_preview_matches_the_committed_interval", P0_tool_preview_matches_the_committed_interval},
      {"P0_straight_segments_stay_linear_after_snap_and_move", P0_straight_segments_stay_linear_after_snap_and_move},
      {"P0_edit_and_delete_preserve_graph_ownership", P0_edit_and_delete_preserve_graph_ownership},
      {"P0_multispan_segment_is_one_user_deletion_unit",
       P0_multispan_segment_is_one_user_deletion_unit},
      {"P1_degree_two_corner_uses_a_curve_without_a_junction", P1_degree_two_corner_uses_a_curve_without_a_junction},
      {"P1_common_skew_angles_are_resolved_from_geometry",
       P1_common_skew_angles_are_resolved_from_geometry},
      {"P1_corner_preserves_endpoint_section_sides", P1_corner_preserves_endpoint_section_sides},
      {"P1_straight_connection_has_no_junction_area", P1_straight_connection_has_no_junction_area},
      {"P1_short_connections_use_required_setback",
       P1_short_connections_use_required_setback},
      {"P1_short_junctions_shrink_auto_gate_setbacks",
       P1_short_junctions_shrink_auto_gate_setbacks},
      {"P1_segment_snap_splits_straight_road_for_t_junction", P1_segment_snap_splits_straight_road_for_t_junction},
      {"P1_junction_setback_uses_the_facing_section_side",
       P1_junction_setback_uses_the_facing_section_side},
      {"P1_junction_setback_uses_only_adjacent_approaches",
       P1_junction_setback_uses_only_adjacent_approaches},
      {"P1_one_interval_connects_two_existing_roads_atomically",
       P1_one_interval_connects_two_existing_roads_atomically},
      {"P1_endpoint_to_segment_middle_connection_does_not_twist",
       P1_endpoint_to_segment_middle_connection_does_not_twist},
      {"P1_end_segment_snap_splits_straight_road_for_t_junction",
       P1_end_segment_snap_splits_straight_road_for_t_junction},
      {"P1_every_edge_section_forms_a_t_junction",
       P1_every_edge_section_forms_a_t_junction},
      {"P1_skew_shoulder_junction_connects_outer_lines",
       P1_skew_shoulder_junction_connects_outer_lines},
      {"P1_skew_shoulder_junction_mesh_does_not_overlap",
       P1_skew_shoulder_junction_mesh_does_not_overlap},
      {"P1_segment_snap_splits_bezier_road_for_t_junction", P1_segment_snap_splits_bezier_road_for_t_junction},
      {"P1_segment_snap_splits_at_internal_bezier_span_boundary",
       P1_segment_snap_splits_at_internal_bezier_span_boundary},
      {"P1_cross_junction_accepts_opposite_approaches", P1_cross_junction_accepts_opposite_approaches},
      {"P1_incremental_skew_cross_accepts_ordered_approaches",
       P1_incremental_skew_cross_accepts_ordered_approaches},
      {"P1_skew_shoulder_cross_has_connected_lines_without_overlap",
       P1_skew_shoulder_cross_has_connected_lines_without_overlap},
      {"section_transition_widens_one_side_from_its_anchor",
       section_transition_widens_one_side_from_its_anchor},
      {"lane_allocation_transition_uses_lane_identity",
       lane_allocation_transition_uses_lane_identity},
      {"saved_manual_markings_load_and_draw", saved_manual_markings_load_and_draw},
      {"add_lane_preserves_existing_lanes",
       add_lane_preserves_existing_lanes},
      {"add_lane_stores_one_segment_local_transition",
       add_lane_stores_one_segment_local_transition},
      {"add_lane_preserves_unrelated_corridor_geometry",
       add_lane_preserves_unrelated_corridor_geometry},
      {"add_lane_continues_to_the_operation_direction_terminal",
       add_lane_continues_to_the_operation_direction_terminal},
      {"add_lane_rejects_taper_across_segment_boundaries",
       add_lane_rejects_taper_across_segment_boundaries},
      {"add_lane_conflict_is_specific_and_atomic",
       add_lane_conflict_is_specific_and_atomic},
      {"add_lane_position_rejections_are_specific_and_atomic",
       add_lane_position_rejections_are_specific_and_atomic},
      {"transitioning_segment_split_respects_transition_bounds",
       transitioning_segment_split_respects_transition_bounds},
      {"segment_split_remaps_saved_lane_topology",
       segment_split_remaps_saved_lane_topology},
      {"split_public_operations_share_normalized_semantics",
       split_public_operations_share_normalized_semantics},
      {"split_crossing_owners_are_rejected_atomically",
       split_crossing_owners_are_rejected_atomically},
      {"split_semantics_have_one_internal_planner",
       split_semantics_have_one_internal_planner},
      {"roads_join_beside_a_lane_change_but_not_inside_it",
       roads_join_beside_a_lane_change_but_not_inside_it},
      {"multi_split_composes_cross_source_relations",
       multi_split_composes_cross_source_relations},
      {"multi_split_second_target_failure_is_atomic",
       multi_split_second_target_failure_is_atomic},
      {"add_lane_propagates_from_middle_corridor_segment",
       add_lane_propagates_from_middle_corridor_segment},
      {"add_lane_degree_two_terminal_preserves_existing_identity",
       add_lane_degree_two_terminal_preserves_existing_identity},
      {"add_lane_normalizes_reversed_corridor_direction",
       add_lane_normalizes_reversed_corridor_direction},
      {"add_lane_reaches_mixed_section_junction",
       add_lane_reaches_mixed_section_junction},
      {"add_lane_connects_the_only_matching_junction_approach",
       add_lane_connects_the_only_matching_junction_approach},
      {"add_lane_terminates_at_ambiguous_junction_destinations",
       add_lane_terminates_at_ambiguous_junction_destinations},
      {"add_lane_accepts_multiple_lanes_on_one_carriageway_strip",
       add_lane_accepts_multiple_lanes_on_one_carriageway_strip},
      {"add_lane_supports_every_section_outer_side",
       add_lane_supports_every_section_outer_side},
      {"saved_junction_movements_derive_lane_paths",
       saved_junction_movements_derive_lane_paths},
      {"P2_supports_taper_lane_reduction_and_median_end", P2_supports_taper_lane_reduction_and_median_end},
      {"P2_degree_two_accepts_different_lane_counts",
       P2_degree_two_accepts_different_lane_counts},
      {"equivalent_endpoint_sections_ignore_template_identity",
       equivalent_endpoint_sections_ignore_template_identity},
      {"P2_marking_policy_suppression_and_junction_override", P2_marking_policy_suppression_and_junction_override},
      {"M1_lane_side_requests_share_one_boundary_line", M1_lane_side_requests_share_one_boundary_line},
      {"M1_outer_lane_side_request_paints_the_road_end",
       M1_outer_lane_side_request_paints_the_road_end},
      {"M3_lane_count_change_begins_and_terminates_lines", M3_lane_count_change_begins_and_terminates_lines},
      {"M6_transition_without_boundary_mapping_is_unsupported",
       M6_transition_without_boundary_mapping_is_unsupported},
      {"RSL_section_axes_and_shoulder_are_independent",
       RSL_section_axes_and_shoulder_are_independent},
      {"CRV_drawn_curve_bends_one_way_per_interval", CRV_drawn_curve_bends_one_way_per_interval},
      {"CRV_control_handles_are_the_tangent_authority",
       CRV_control_handles_are_the_tangent_authority},
      {"CRV_explicit_extension_controls_are_not_rewritten",
       CRV_explicit_extension_controls_are_not_rewritten},
      {"layout_alignment_origin_measures_from_the_left_outer_end",
       layout_alignment_origin_measures_from_the_left_outer_end},
      {"layout_widened_on_one_side_keeps_the_other_side_still",
       layout_widened_on_one_side_keeps_the_other_side_still},
      {"add_lane_on_either_side_keeps_existing_lanes_still",
       add_lane_on_either_side_keeps_existing_lanes_still},
      {"add_lane_uses_user_pick_direction_on_a_corridor",
       add_lane_uses_user_pick_direction_on_a_corridor},
      {"layout_alignment_basis_is_continuous_across_a_transition",
       layout_alignment_basis_is_continuous_across_a_transition},
      {"off_centre_layout_keeps_its_alignment_through_a_junction",
       off_centre_layout_keeps_its_alignment_through_a_junction},
      {"saved_layout_alignment_offset_survives_reload",
       saved_layout_alignment_offset_survives_reload},
      {"junction_corner_radius_is_authoritative_and_inherited",
       junction_corner_radius_is_authoritative_and_inherited},
      {"corner_radius_extension_validation_and_mixed_resolution",
       corner_radius_extension_validation_and_mixed_resolution},
      {"junction_zero_radius_keeps_a_t_junction_local",
       junction_zero_radius_keeps_a_t_junction_local},
      {"l_gutter_comes_out_of_the_widths_beside_it",
       l_gutter_comes_out_of_the_widths_beside_it},
      {"l_gutter_dimensions_leave_the_road_where_it_was",
       l_gutter_dimensions_leave_the_road_where_it_was},
      {"saved_boundary_profiles_survive_reload",
       saved_boundary_profiles_survive_reload},
      {"l_gutter_keeps_its_faces_through_a_junction",
       l_gutter_keeps_its_faces_through_a_junction},
      {"resolved_strip_winding_is_not_reinterpreted_as_world_up",
       resolved_strip_winding_is_not_reinterpreted_as_world_up},
      {"add_lane_beside_a_gutter_tapers_from_nothing",
       add_lane_beside_a_gutter_tapers_from_nothing},
      {"gutter_corners_are_edges_and_gentle_ones_are_not",
       gutter_corners_are_edges_and_gentle_ones_are_not},
      {"a_corner_carries_one_line_per_boundary",
       a_corner_carries_one_line_per_boundary},
      {"a_crossing_stays_on_the_roadway",
       a_crossing_stays_on_the_roadway},
      {"a_junction_carries_the_edge_profile_it_was_given",
       a_junction_carries_the_edge_profile_it_was_given},
      {"a_carriageway_edge_line_is_painted_on_the_road",
       a_carriageway_edge_line_is_painted_on_the_road},
      {"a_gutter_keeps_its_width_where_it_meets_another_layout",
       a_gutter_keeps_its_width_where_it_meets_another_layout},
      {"unlike_guttered_roads_join_road_outer_to_road_outer",
       unlike_guttered_roads_join_road_outer_to_road_outer},
      {"unlike_side_profiles_form_a_degree_two_corner",
       unlike_side_profiles_form_a_degree_two_corner},
      {"asymmetric_mixed_width_degree_two_corner_keeps_edges_inside_gates",
       asymmetric_mixed_width_degree_two_corner_keeps_edges_inside_gates},
      {"corridor_extension_uses_degree_two_semantic_side_mapping",
       corridor_extension_uses_degree_two_semantic_side_mapping},
      {"road_does_not_enter_wire_core", road_does_not_enter_wire_core},
      {"an_outer_end_gutter_stays_inside_the_road_width", an_outer_end_gutter_stays_inside_the_road_width},
      {"a_road_class_is_required_and_saved", a_road_class_is_required_and_saved},
      {"lights_stand_where_larger_roads_meet", lights_stand_where_larger_roads_meet},
      {"road_class_decides_junction_stop_lines_and_crosswalks", road_class_decides_junction_stop_lines_and_crosswalks},
      {"stop_is_written_before_every_stop_line_with_room", stop_is_written_before_every_stop_line_with_room},
      {"crosswalks_without_lights_are_warned_of", crosswalks_without_lights_are_warned_of},
      {"narrow_roads_show_where_they_cross", narrow_roads_show_where_they_cross},
      {"a_road_gives_way_with_or_without_paint", a_road_gives_way_with_or_without_paint},
      {"edge_lines_end_at_a_crosswalk_unless_they_turn_the_corner", edge_lines_end_at_a_crosswalk_unless_they_turn_the_corner},
      {"paint_across_a_lane_knows_where_wheels_run", paint_across_a_lane_knows_where_wheels_run},
      {"stop_lines_stand_back_from_the_crosswalk", stop_lines_stand_back_from_the_crosswalk},
      {"edge_lines_leave_the_crosswalk_clear", edge_lines_leave_the_crosswalk_clear},
      {"narrow_local_streets_cut_their_corners", narrow_local_streets_cut_their_corners},
      {"a_gutter_ends_whole_at_a_lane_without_one", a_gutter_ends_whole_at_a_lane_without_one},
      {"a_junction_surface_meets_the_crown_of_each_road", a_junction_surface_meets_the_crown_of_each_road},
      {"every_corner_state_keeps_its_shape", every_corner_state_keeps_its_shape},
      {"the_cut_of_a_corner_can_be_chosen", the_cut_of_a_corner_can_be_chosen},
      {"a_walkway_is_measured_on_the_side_it_stands", a_walkway_is_measured_on_the_side_it_stands},
      {"unlike_layouts_join_at_a_corner", unlike_layouts_join_at_a_corner},
  };
  return road_fixture::RunTests<Test>(tests, "road tests", argc, argv);
}
