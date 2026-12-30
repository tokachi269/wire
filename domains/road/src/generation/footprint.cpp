#include "generation.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "../geometry/junction.hpp"
#include "../geometry/section.hpp"
#include "vertical.hpp"

namespace city::road::generation {
namespace {

using internal::cross;
using internal::flat;
using internal::subtract;

// Neighbouring parts overlap by this much, so that no ground shows between
// them where a crowned gate and the straight end of a segment part.
constexpr double kOverlapM = 0.05;
constexpr double kGateToleranceM = 0.03;
constexpr double kThinnestM2 = 1e-8;
constexpr double kOuterCornerM = 0.1;
constexpr double kLeanM = 0.01;

bool is_convex(const std::vector<Vec2d> &points) {
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Vec2d &a = points[index];
    const Vec2d &b = points[(index + 1) % points.size()];
    const Vec2d &c = points[(index + 2) % points.size()];
    if (cross(subtract(b, a), subtract(c, b)) < 0.0)
      return false;
  }
  return true;
}

void add_triangle(std::vector<std::vector<Vec2d>> &pieces, Vec2d a, Vec2d b,
                  Vec2d c) {
  const double twice = cross(subtract(b, a), subtract(c, a));
  if (std::abs(twice) <= kThinnestM2)
    return;
  if (twice < 0.0)
    std::swap(b, c);
  pieces.push_back({a, b, c});
}

bool holds(const std::vector<Vec2d> &piece, Vec2d point) {
  for (std::size_t index = 0; index < piece.size(); ++index) {
    const Vec2d &a = piece[index];
    if (cross(subtract(piece[(index + 1) % piece.size()], a),
              subtract(point, a)) < 0.0)
      return false;
  }
  return true;
}

using PlaceKey = std::pair<long long, long long>;

PlaceKey place_of(const Vec3d &point) {
  constexpr double kPerMetre = 1e5;
  return {std::llround(point.x * kPerMetre), std::llround(point.y * kPerMetre)};
}

using Seams = std::set<std::pair<PlaceKey, PlaceKey>>;

void add_seam(Seams &seams, const Vec3d &a, const Vec3d &b) {
  seams.insert(std::minmax({place_of(a), place_of(b)}));
}

bool is_seam(const Seams &seams, const Vec3d &a, const Vec3d &b) {
  return seams.contains(std::minmax({place_of(a), place_of(b)}));
}

std::vector<std::vector<Vec3d>>
cut_at_seams(const std::vector<std::vector<Vec3d>> &rims, const Seams &seams) {
  std::vector<std::vector<Vec3d>> kept{};
  for (const std::vector<Vec3d> &rim : rims) {
    std::vector<Vec3d> run{rim.front()};
    for (std::size_t index = 1; index < rim.size(); ++index) {
      if (is_seam(seams, rim[index - 1], rim[index])) {
        if (run.size() > 1)
          kept.push_back(std::move(run));
        run = {rim[index]};
        continue;
      }
      run.push_back(rim[index]);
    }
    if (run.size() > 1)
      kept.push_back(std::move(run));
  }
  return kept;
}

const RoadStructure *off_ground(const SavedRoadGraph &graph, RoadStructureId id) {
  const RoadStructure *structure = graph.structures.find(id);
  return structure == nullptr || structure->kind == StructureKind::kCutting
             ? nullptr
             : structure;
}

} // namespace

Result<SegmentOutline>
derive_segment_outline(const SavedRoadGraph &graph,
                       const DerivedSegment &segment,
                       const std::vector<ResolvedApproach> &approaches) {
  using Out = Result<SegmentOutline>;
  const RoadSegment &source = *graph.segments.find(segment.id);
  const auto connected = [&](EndpointRole role) {
    return std::any_of(approaches.begin(), approaches.end(),
                       [role](const ResolvedApproach &approach) {
                         return approach.key.endpoint_role == role;
                       }) ||
           !graph.areas
                .referring(role == EndpointRole::kStart ? source.node_a : source.node_b)
                .empty();
  };
  const auto beyond = [&](EndpointRole role) -> const RoadStructure * {
    for (const ResolvedApproach &approach : approaches) {
      if (approach.key.endpoint_role == role)
        return off_ground(graph, approach.structure_beyond);
    }
    return nullptr;
  };
  // The ground goes on past the end below a bridge and ends there.
  const auto runs_on = [&](EndpointRole role) {
    const RoadStructure *structure = beyond(role);
    return connected(role) && (structure == nullptr ||
                               structure->kind != StructureKind::kElevated);
  };
  std::vector<std::vector<Vec3d>> rows{};
  std::array<std::array<Vec3d, 2>, 2> ends{};
  std::vector<Vec2d> tangents{};
  // Where a ramp lies against each row, the road stops at its asphalt.
  std::vector<std::pair<Vec3d, Vec3d>> paved{};
  for (const double distance : segment.surface_segment_distances_m) {
    const Result<RoadFrame> frame = road_frame_at(segment, distance);
    const SectionEvaluation *section = FindSectionAt(segment, distance);
    if (!frame.ok)
      return Out::Fail(frame.failure_category, frame.error);
    if (section == nullptr || section->boundaries.size() < 2)
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road footprint sample is missing");
    std::vector<Vec3d> row{};
    for (const SectionBoundarySample &boundary : section->boundaries)
      row.push_back(
          place_on_frame(frame.value, boundary.lateral_m, boundary.height_m));
    // Right to left, whichever way the template lists its boundaries.
    if (section->boundaries.front().lateral_m > section->boundaries.back().lateral_m)
      std::reverse(row.begin(), row.end());
    const auto span = internal::find_paved_span(section->surface_styles);
    const std::array outer{
        place_on_frame(frame.value, std::min(section->boundaries.front().lateral_m,
                                             section->boundaries.back().lateral_m), 0.0),
        place_on_frame(frame.value, std::max(section->boundaries.front().lateral_m,
                                             section->boundaries.back().lateral_m), 0.0)};
    if (rows.empty())
      ends[0] = outer;
    ends[1] = outer;
    paved.push_back(span.has_value() ? std::pair{row[span->first], row[span->last + 1]}
                                     : std::pair{row.front(), row.back()});
    rows.push_back(std::move(row));
    tangents.push_back(internal::normalize(flat(frame.value.tangent)));
  }
  SegmentOutline outline{};
  RoadFootprint &footprint = outline.footprint;
  footprint.segment_id = segment.id;
  // The junctions at both ends may leave the segment no surface of its own.
  if (rows.size() < 2)
    return Out::Ok(std::move(outline));
  const auto outer = [&](std::size_t row, const Vec3d &point) {
    double by = 0.0;
    if (row == 0 && connected(EndpointRole::kStart) && beyond(EndpointRole::kStart) == nullptr)
      by = -kOverlapM;
    if (row + 1 == rows.size() && connected(EndpointRole::kEnd) &&
        beyond(EndpointRole::kEnd) == nullptr)
      by = kOverlapM;
    return internal::add(flat(point), internal::scale(tangents[row], by));
  };
  const auto open = [&](RoadSide side, std::size_t row) {
    const double middle_m = (segment.surface_segment_distances_m[row - 1] +
                             segment.surface_segment_distances_m[row]) *
                            0.5;
    return std::ranges::any_of(segment.openings, [&](const SideOpening &opening) {
      return opening.side == side && middle_m > opening.from_m &&
             middle_m < opening.to_m;
    });
  };
  Seams seams{};
  std::vector<Vec3d> right{};
  std::vector<Vec3d> left{};
  for (std::size_t row = 0; row < rows.size(); ++row) {
    right.push_back(rows[row].front());
    left.push_back(rows[row].back());
    if (row == 0)
      continue;
    const bool right_open = open(RoadSide::kRight, row);
    const bool left_open = open(RoadSide::kLeft, row);
    if (right_open)
      add_seam(seams, rows[row - 1].front(), rows[row].front());
    if (left_open)
      add_seam(seams, rows[row - 1].back(), rows[row].back());
    const auto first = [&](std::size_t at) {
      return outer(at, right_open ? paved[at].first : rows[at].front());
    };
    const auto last = [&](std::size_t at) {
      return outer(at, left_open ? paved[at].second : rows[at].back());
    };
    const std::vector<Vec2d> piece{first(row - 1), first(row), last(row),
                                   last(row - 1)};
    if (is_convex(piece)) {
      footprint.pieces.push_back(piece);
      continue;
    }
    add_triangle(footprint.pieces, piece[0], piece[1], piece[2]);
    add_triangle(footprint.pieces, piece[0], piece[2], piece[3]);
  }
  for (const auto &[side, line] :
       {std::pair{RoadSide::kLeft, &left}, std::pair{RoadSide::kRight, &right}})
    outline.edges.push_back({segment.id, side, *line,
                             segment.surface_segment_distances_m,
                             segment.length_m});
  std::reverse(left.begin(), left.end());
  footprint.rims.push_back(std::move(right));
  if (!runs_on(EndpointRole::kEnd)) {
    std::vector<Vec3d> &rim = footprint.rims.back();
    rim.insert(rim.end(), rows.back().begin() + 1, rows.back().end());
    rim.insert(rim.end(), left.begin() + 1, left.end());
  } else {
    footprint.rims.push_back(std::move(left));
  }
  if (!runs_on(EndpointRole::kStart)) {
    // The left side ends where the start of the road begins.
    std::vector<Vec3d> &rim = footprint.rims.back();
    rim.insert(rim.end(), rows.front().rbegin() + 1, rows.front().rend());
    if (footprint.rims.size() > 1) {
      rim.insert(rim.end(), footprint.rims.front().begin() + 1,
                 footprint.rims.front().end());
      footprint.rims.erase(footprint.rims.begin());
    }
  }
  if (!seams.empty())
    footprint.rims = cut_at_seams(footprint.rims, seams);
  // The ground above a tunnel begins at its ceiling.
  for (const EndpointRole role : {EndpointRole::kStart, EndpointRole::kEnd}) {
    const RoadStructure *tunnel = beyond(role);
    if (tunnel == nullptr || tunnel->kind != StructureKind::kTunnel)
      continue;
    std::vector<Vec3d> rim{ends[role == EndpointRole::kStart ? 0 : 1].begin(),
                           ends[role == EndpointRole::kStart ? 0 : 1].end()};
    for (Vec3d &point : rim)
      point.z += tunnel->contour.back().height_m;
    if (role == EndpointRole::kStart)
      std::reverse(rim.begin(), rim.end());
    footprint.rims.push_back(std::move(rim));
  }
  return Out::Ok(std::move(outline));
}

namespace {

double off_gate(const ConnectionGate &gate, const Vec3d &point) {
  return std::abs(internal::dot(subtract(flat(point), flat(gate.position)),
                                internal::normalize(flat(gate.tangent))));
}

RoadFootprint footprint_of(const std::vector<Mesh> &meshes,
                           const std::vector<ConnectionGate> &gates,
                           const Seams &seams) {
  RoadFootprint footprint{};
  struct Side {
    Vec3d from{};
    Vec3d to{};
    int uses = 0;
  };
  std::map<std::pair<PlaceKey, PlaceKey>, Side> sides{};
  for (const Mesh &mesh : meshes) {
    for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
      const Vec3d &a = mesh.vertices[mesh.indices[index]];
      Vec3d b = mesh.vertices[mesh.indices[index + 1]];
      Vec3d c = mesh.vertices[mesh.indices[index + 2]];
      const double twice =
          cross(subtract(flat(b), flat(a)), subtract(flat(c), flat(a)));
      if (std::abs(twice) <= kThinnestM2)
        continue;
      // On a slope a kerb leans a few millimetres over its road. Its face is
      // then folded back, and keeps its direction so that its edges still meet
      // those beside it.
      const double longest_m =
          std::max({internal::magnitude(subtract(flat(b), flat(a))),
                    internal::magnitude(subtract(flat(c), flat(b))),
                    internal::magnitude(subtract(flat(a), flat(c)))});
      if (twice < 0.0 && -twice < kLeanM * longest_m) {
        footprint.pieces.push_back({flat(a), flat(c), flat(b)});
      } else {
        if (twice < 0.0)
          std::swap(b, c);
        footprint.pieces.push_back({flat(a), flat(b), flat(c)});
      }
      for (const auto &[from, to] : {std::pair{a, b}, std::pair{b, c}, std::pair{c, a}}) {
        const PlaceKey start = place_of(from);
        const PlaceKey end = place_of(to);
        Side &side = sides[std::minmax(start, end)];
        if (side.uses++ == 0) {
          side.from = from;
          side.to = to;
        }
      }
    }
  }
  // Beyond its road's own width the line of a gate may run along another edge.
  const auto within_gate = [](const ConnectionGate &gate, const Vec3d &point) {
    if (off_gate(gate, point) >= kGateToleranceM)
      return false;
    const Vec2d first =
        flat(internal::gate_point_at(gate, gate.boundaries.front().lateral_m, 0.0));
    const Vec2d last =
        flat(internal::gate_point_at(gate, gate.boundaries.back().lateral_m, 0.0));
    const Vec2d across = subtract(last, first);
    const double width_m = internal::magnitude(across);
    const double at_m =
        internal::dot(subtract(flat(point), first), internal::normalize(across));
    return at_m > -kGateToleranceM && at_m < width_m + kGateToleranceM;
  };
  const auto on_gate = [&](const Side &side) {
    if (is_seam(seams, side.from, side.to))
      return true;
    return std::ranges::any_of(gates, [&](const ConnectionGate &gate) {
      return within_gate(gate, side.from) && within_gate(gate, side.to);
    });
  };
  struct Leaving {
    Vec3d from{};
    Vec3d to{};
    bool bare = false;
  };
  std::map<PlaceKey, Leaving> leaving{};
  for (const auto &[key, side] : sides) {
    if (side.uses != 1 || on_gate(side))
      continue;
    const Vec2d along =
        internal::normalize(subtract(flat(side.to), flat(side.from)));
    const auto road_beside = [&](double off_m) {
      const Vec2d outside{0.5 * (side.from.x + side.to.x) + off_m * along.y,
                          0.5 * (side.from.y + side.to.y) - off_m * along.x};
      return std::ranges::any_of(footprint.pieces,
                                 [outside](const auto &piece) { return holds(piece, outside); });
    };
    if (road_beside(0.01))
      continue;
    // Where a strip runs out in a thin tip, its inner side leaves from the tip too.
    const Leaving found{side.from, side.to, !road_beside(0.001)};
    const auto [kept, is_new] = leaving.emplace(place_of(side.from), found);
    if (!is_new && found.bare && !kept->second.bare)
      kept->second = found;
  }
  std::map<PlaceKey, PlaceKey> arriving{};
  for (const auto &[from, side] : leaving)
    arriving.insert_or_assign(place_of(side.to), from);
  while (!leaving.empty()) {
    auto next = std::find_if(leaving.begin(), leaving.end(),
                             [&arriving](const auto &side) {
                               return !arriving.contains(side.first);
                             });
    if (next == leaving.end())
      next = leaving.begin();
    std::vector<Vec3d> rim{next->second.from};
    while (next != leaving.end()) {
      rim.push_back(next->second.to);
      leaving.erase(next);
      next = leaving.find(place_of(rim.back()));
    }
    footprint.rims.push_back(std::move(rim));
  }
  return footprint;
}

} // namespace

RoadFootprint derive_footprint(const std::vector<Mesh> &meshes,
                               const std::vector<ConnectionGate> &gates) {
  return footprint_of(meshes, gates, {});
}

ConnectionOutline derive_connection_outline(const SavedRoadGraph &graph,
                                            const ResolvedConnection &connection,
                                            const std::vector<Mesh> &meshes) {
  Seams seams{};
  if (connection.nose.has_value()) {
    const std::vector<Vec3d> &seam = connection.nose->geometry.seam;
    for (std::size_t index = 1; index < seam.size(); ++index)
      add_seam(seams, seam[index - 1], seam[index]);
  }
  std::vector<ConnectionGate> gates{};
  for (const ResolvedApproach &approach : connection.approaches)
    gates.push_back(approach.gate);
  ConnectionOutline outline{};
  outline.footprint = footprint_of(meshes, gates, seams);
  RoadFootprint &footprint = outline.footprint;
  footprint.node_id = connection.node_id;
  // With the outside to the right, a road arriving at the node brings its
  // right side and one leaving it begins with its right side.
  const auto side_from = [](const ApproachKey &key) {
    return key.endpoint_role == EndpointRole::kEnd ? RoadSide::kRight : RoadSide::kLeft;
  };
  const auto side_to = [](const ApproachKey &key) {
    return key.endpoint_role == EndpointRole::kStart ? RoadSide::kRight : RoadSide::kLeft;
  };
  // The gate at whose outer corner on this side a rim starts or ends.
  const auto gate_at = [&](const Vec3d &point, const auto &side_of) -> const ApproachKey * {
    for (const ResolvedApproach &approach : connection.approaches) {
      if (off_gate(approach.gate, point) >= kGateToleranceM)
        continue;
      const auto [right, left] = std::ranges::minmax(
          approach.gate.boundaries, {}, &SectionBoundarySample::lateral_m);
      const double lateral_m =
          side_of(approach.key) == RoadSide::kLeft ? left.lateral_m : right.lateral_m;
      const Vec2d corner = flat(internal::gate_point_at(approach.gate, lateral_m, 0.0));
      if (internal::magnitude(subtract(corner, flat(point))) < kOuterCornerM)
        return &approach.key;
    }
    return nullptr;
  };
  for (const std::vector<Vec3d> &rim : footprint.rims) {
    const ApproachKey *from = gate_at(rim.front(), side_from);
    const ApproachKey *to = gate_at(rim.back(), side_to);
    if (from != nullptr && to != nullptr && !(*from == *to))
      outline.edges.push_back({*from, side_from(*from), *to, side_to(*to), rim});
  }
  for (const ResolvedApproach &approach : connection.approaches) {
    const RoadStructure *structure = off_ground(
        graph, graph.segments.find(approach.key.segment_id)->structure);
    if (footprint.pieces.empty() || structure == nullptr ||
        off_ground(graph, connection.structure) != nullptr ||
        (connection.nose.has_value() && !(connection.nose->ramp == approach.key)))
      continue;
    const double up_m = structure->kind == StructureKind::kTunnel
                            ? structure->contour.back().height_m
                            : 0.0;
    const double first_m = approach.gate.boundaries.front().lateral_m;
    const double last_m = approach.gate.boundaries.back().lateral_m;
    std::vector<Vec3d> rim{};
    for (const double lateral_m : {std::min(first_m, last_m), std::max(first_m, last_m)}) {
      rim.push_back(internal::gate_point_at(approach.gate, lateral_m, 0.0));
      rim.back().z += up_m;
    }
    if (approach.key.endpoint_role == EndpointRole::kEnd)
      std::reverse(rim.begin(), rim.end());
    footprint.rims.push_back(std::move(rim));
  }
  return outline;
}

} // namespace city::road::generation
