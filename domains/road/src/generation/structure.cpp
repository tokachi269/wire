#include "generation.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "../geometry/geometry.hpp"
#include "../geometry/junction.hpp"
#include "../geometry/section.hpp"
#include "vertical.hpp"

namespace city::road::generation {
namespace {

using internal::cross;
using internal::flat;
using internal::subtract;

// Between the underside of a road and the ground cleared below it.
constexpr double kGroundBelowM = 0.05;
constexpr double kAtGateM = 0.05;

// The edge of the road at the level the contour is measured from, with the
// outside to the right.
struct EdgeLine {
  std::vector<Vec3d> points{};
  std::vector<Vec2d> out{};
};

Vec3d raised(Vec3d point, double by) {
  point.z += by;
  return point;
}

EdgeLine reversed(EdgeLine line) {
  std::ranges::reverse(line.points);
  std::ranges::reverse(line.out);
  return line;
}

// Mitred at its corners, though never past twice the width.
std::vector<Vec2d> outward(const std::vector<Vec3d> &line) {
  std::vector<Vec2d> normals{};
  for (std::size_t index = 0; index + 1 < line.size(); ++index) {
    const Vec2d along =
        internal::normalize(subtract(flat(line[index + 1]), flat(line[index])));
    normals.push_back({along.y, -along.x});
  }
  std::vector<Vec2d> out{};
  for (std::size_t index = 0; index < line.size(); ++index) {
    const Vec2d sum = internal::add(normals[index == 0 ? 0 : index - 1],
                                    normals[std::min(index, normals.size() - 1)]);
    out.push_back(internal::scale(
        sum, 2.0 / std::max(1.0, internal::dot(sum, sum))));
  }
  return out;
}

class StructureBuilder {
public:
  StructureBuilder(const RoadStructure &structure, RoadSegmentId owner)
      : structure_(structure) {
    for (Mesh *mesh : {&faces_, &below_}) {
      mesh->owner_segment_id = owner;
      mesh->style = RenderStyleFromSurface(structure.style_id);
    }
    double along = 0.0;
    for (std::size_t index = 0; index < structure.contour.size(); ++index) {
      if (index > 0)
        along += std::hypot(
            structure.contour[index].lateral_m - structure.contour[index - 1].lateral_m,
            structure.contour[index].height_m - structure.contour[index - 1].height_m);
      along_contour_.push_back(along);
    }
  }

  [[nodiscard]] double closing_m() const { return structure_.contour.back().height_m; }

  void add_side(const EdgeLine &line, bool cut_at_start, bool cut_at_end) {
    if (line.points.size() < 2)
      return;
    std::vector<double> along{0.0};
    for (std::size_t row = 1; row < line.points.size(); ++row)
      along.push_back(along.back() +
                      internal::magnitude(subtract(flat(line.points[row]),
                                                   flat(line.points[row - 1]))));
    for (std::size_t index = 0; index + 1 < structure_.contour.size(); ++index) {
      const auto first = static_cast<std::uint32_t>(faces_.vertices.size());
      for (std::size_t row = 0; row < line.points.size(); ++row) {
        for (const std::size_t at : {index, index + 1})
          add_vertex(faces_, place(line, row, at),
                     {along[row], along_contour_[at]});
      }
      for (std::uint32_t row = 0; row + 1 < line.points.size(); ++row) {
        const std::uint32_t a = first + row * 2;
        faces_.indices.insert(faces_.indices.end(),
                              {a, a + 1, a + 2, a + 2, a + 1, a + 3});
      }
    }
    if (cut_at_start)
      add_cut(line, 0, false);
    if (cut_at_end)
      add_cut(line, line.points.size() - 1, true);
  }

  // Between two rows across the road, the later one further along.
  void add_below(const Vec3d &right, const Vec3d &left, const Vec3d &next_right,
                 const Vec3d &next_left) {
    const auto first = static_cast<std::uint32_t>(below_.vertices.size());
    for (const Vec3d *point : {&right, &left, &next_right, &next_left})
      add_below_vertex(*point);
    below_.indices.insert(below_.indices.end(), {first, first + 1, first + 2,
                                                 first + 2, first + 1, first + 3});
  }

  // Counterclockwise and convex.
  void add_below(const std::vector<Vec3d> &piece) {
    const auto first = static_cast<std::uint32_t>(below_.vertices.size());
    for (const Vec3d &point : piece)
      add_below_vertex(point);
    for (std::uint32_t index = 1; index + 1 < piece.size(); ++index)
      below_.indices.insert(below_.indices.end(),
                            {first, first + index + 1, first + index});
  }

  // Where the road goes on without the structure. Seen from further along the
  // road when `ahead`, else from behind.
  void add_end(const Vec3d &right, const Vec3d &left, bool ahead) {
    if (closing_m() >= 0.0)
      return;
    const double width = internal::magnitude(subtract(flat(left), flat(right)));
    const auto first = static_cast<std::uint32_t>(faces_.vertices.size());
    add_vertex(faces_, right, {0.0, 0.0});
    add_vertex(faces_, raised(right, closing_m()), {0.0, -closing_m()});
    add_vertex(faces_, raised(left, closing_m()), {width, -closing_m()});
    add_vertex(faces_, left, {width, 0.0});
    add_fan(first, 4, ahead);
  }

  // The end of a side, seen as add_end is.
  void add_cut(const EdgeLine &line, std::size_t row, bool ahead) {
    if (closing_m() >= 0.0)
      return;
    const auto first = static_cast<std::uint32_t>(faces_.vertices.size());
    for (std::size_t at = 0; at < structure_.contour.size(); ++at) {
      const ProfilePoint &point = structure_.contour[at];
      add_vertex(faces_, place(line, row, at), {point.lateral_m, point.height_m});
    }
    add_fan(first, static_cast<std::uint32_t>(structure_.contour.size()), ahead);
  }

  [[nodiscard]] StructureOutput take() {
    StructureOutput output{};
    for (std::size_t index = 0; index + 2 < below_.indices.size(); index += 3) {
      std::array<Vec3d, 3> ceiling{};
      for (std::size_t corner = 0; corner < 3; ++corner)
        ceiling[corner] =
            raised(below_.vertices[below_.indices[index + 2 - corner]], -kGroundBelowM);
      output.ceilings.push_back(ceiling);
    }
    finalize_mesh(faces_, MeshUvMapping::kAlongProfile);
    finalize_mesh(below_, MeshUvMapping::kWorld);
    for (Mesh *mesh : {&faces_, &below_}) {
      if (!mesh->indices.empty())
        output.meshes.push_back(std::move(*mesh));
    }
    return output;
  }

private:
  [[nodiscard]] Vec3d place(const EdgeLine &line, std::size_t row,
                            std::size_t at) const {
    const ProfilePoint &point = structure_.contour[at];
    return {line.points[row].x + line.out[row].x * point.lateral_m,
            line.points[row].y + line.out[row].y * point.lateral_m,
            line.points[row].z + point.height_m};
  }

  static void add_vertex(Mesh &mesh, const Vec3d &point, Vec2d uv) {
    mesh.vertices.push_back(point);
    mesh.uv0.push_back(uv);
  }

  void add_below_vertex(const Vec3d &point) {
    add_vertex(below_, raised(point, closing_m()), flat(point));
  }

  void add_fan(std::uint32_t first, std::uint32_t count, bool ahead) {
    for (std::uint32_t index = 1; index + 1 < count; ++index) {
      const std::uint32_t a = first + index + (ahead ? 0 : 1);
      const std::uint32_t b = first + index + (ahead ? 1 : 0);
      faces_.indices.insert(faces_.indices.end(), {first, a, b});
    }
  }


  const RoadStructure &structure_;
  std::vector<double> along_contour_{};
  Mesh faces_{};
  Mesh below_{};
};

double height_above(const ConnectionGate &gate, const Vec3d &point) {
  return (point.x - gate.position.x) * gate.normal.x +
         (point.y - gate.position.y) * gate.normal.y +
         (point.z - gate.position.z) * gate.normal.z;
}

// A rail lowered to the level of the road, by its height at either end.
std::vector<Vec3d> lowered(const std::vector<Vec3d> &rail, double start_m,
                           double end_m) {
  std::vector<Vec3d> line{};
  for (std::size_t index = 0; index < rail.size(); ++index) {
    const double t = static_cast<double>(index) / static_cast<double>(rail.size() - 1);
    line.push_back(raised(rail[index], -std::lerp(start_m, end_m, t)));
  }
  return line;
}

bool lies_left(const std::vector<Vec3d> &line, const std::vector<Vec3d> &of) {
  return cross(subtract(flat(of.back()), flat(of.front())),
               subtract(flat(line.back()), flat(of.front()))) > 0.0;
}

// Square to the road at a gate, as the segment beyond it has it.
void square_to_gates(const ResolvedConnection &connection, EdgeLine &line) {
  for (const std::size_t end : {std::size_t{0}, line.points.size() - 1}) {
    for (const ResolvedApproach &approach : connection.approaches) {
      const Vec2d off = subtract(flat(line.points[end]), flat(approach.gate.position));
      if (std::abs(internal::dot(off, internal::normalize(flat(approach.gate.tangent)))) > kAtGateM)
        continue;
      const Vec2d lateral = internal::normalize(flat(approach.gate.lateral));
      const double side = internal::dot(lateral, line.out[end]);
      if (std::abs(side) > 0.9)
        line.out[end] = internal::scale(lateral, side < 0.0 ? -1.0 : 1.0);
    }
  }
}

} // namespace

Result<StructureOutput>
derive_segment_structure(const RoadStructure &structure,
                         const DerivedSegment &segment,
                         const std::vector<ResolvedApproach> &approaches) {
  using Out = Result<StructureOutput>;
  if (structure.contour.empty())
    return Out::Ok({});
  struct Row {
    // Right to left: the outside of the road, or where a ramp lies against it.
    std::array<Vec3d, 2> outer{};
    std::array<Vec3d, 2> paved{};
    Vec2d left{};
  };
  std::vector<Row> rows{};
  for (const double distance : segment.surface_segment_distances_m) {
    const Result<RoadFrame> frame = road_frame_at(segment, distance);
    const SectionEvaluation *section = FindSectionAt(segment, distance);
    if (!frame.ok)
      return Out::Fail(frame.failure_category, frame.error);
    if (section == nullptr || section->boundaries.size() < 2)
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road structure sample is missing");
    const auto at = [&](std::size_t boundary) {
      return place_on_frame(frame.value, section->boundaries[boundary].lateral_m, 0.0);
    };
    Row row{{at(0), at(section->boundaries.size() - 1)},
            {},
            internal::normalize(flat(frame.value.lateral))};
    const auto span = internal::find_paved_span(section->surface_styles);
    row.paved = span.has_value() ? std::array{at(span->first), at(span->last + 1)}
                                 : row.outer;
    rows.push_back(row);
  }
  if (rows.size() < 2)
    return Out::Ok({});
  const auto open = [&](std::size_t side, std::size_t row) {
    const double middle_m = (segment.surface_segment_distances_m[row - 1] +
                             segment.surface_segment_distances_m[row]) *
                            0.5;
    return std::ranges::any_of(segment.openings, [&](const SideOpening &opening) {
      return opening.side == (side == 0 ? RoadSide::kRight : RoadSide::kLeft) &&
             middle_m > opening.from_m && middle_m < opening.to_m;
    });
  };
  const auto goes_on = [&](EndpointRole role) {
    return std::ranges::any_of(approaches, [&](const ResolvedApproach &approach) {
      return approach.key.endpoint_role == role &&
             approach.structure_beyond == structure.id;
    });
  };
  const bool cut_at_start = !goes_on(EndpointRole::kStart);
  const bool cut_at_end = !goes_on(EndpointRole::kEnd);

  StructureBuilder builder(structure, segment.id);
  for (std::size_t row = 1; row < rows.size(); ++row) {
    const auto edge = [&](std::size_t side, std::size_t at) {
      return open(side, row) ? rows[at].paved[side] : rows[at].outer[side];
    };
    builder.add_below(edge(0, row - 1), edge(1, row - 1), edge(0, row), edge(1, row));
  }
  for (const std::size_t side : {0u, 1u}) {
    EdgeLine line{};
    std::size_t from = 0;
    const auto finish = [&](std::size_t to) {
      const bool start = from > 0 || cut_at_start;
      const bool end = to + 1 < rows.size() || cut_at_end;
      if (side == 0)
        builder.add_side(line, start, end);
      else
        builder.add_side(reversed(line), end, start);
      line = {};
    };
    for (std::size_t row = 0; row < rows.size(); ++row) {
      if (row > 0 && open(side, row)) {
        finish(row - 1);
        from = row;
      }
      line.points.push_back(rows[row].outer[side]);
      line.out.push_back(internal::scale(rows[row].left, side == 0 ? -1.0 : 1.0));
    }
    finish(rows.size() - 1);
    // The deck is narrower where a ramp lies against it.
    for (std::size_t row = 1; row + 1 < rows.size(); ++row) {
      const bool opens = open(side, row + 1);
      if (opens == open(side, row))
        continue;
      if (side == 0)
        builder.add_end(rows[row].outer[0], rows[row].paved[0], opens);
      else
        builder.add_end(rows[row].paved[1], rows[row].outer[1], opens);
    }
  }
  if (cut_at_start)
    builder.add_end(rows.front().outer[0], rows.front().outer[1], false);
  if (cut_at_end)
    builder.add_end(rows.back().outer[0], rows.back().outer[1], true);
  return Out::Ok(builder.take());
}

StructureOutput derive_connection_structure(const RoadStructure &structure,
                                            const ResolvedConnection &connection,
                                            const RoadFootprint &footprint) {
  if (structure.contour.empty() ||
      (footprint.pieces.empty() && connection.kind != NodeConnectionKind::kNose))
    return {};
  StructureBuilder builder(structure, 0);
  const auto gate_of = [&](const ApproachKey &key) -> const ConnectionGate & {
    return std::ranges::find(connection.approaches, key, &ResolvedApproach::key)->gate;
  };
  // Two sides of one road, row by row.
  const auto sweep = [&](std::vector<Vec3d> right, std::vector<Vec3d> left,
                         bool right_side, bool left_side) {
    for (std::size_t row = 1; row < right.size(); ++row)
      builder.add_below(right[row - 1], left[row - 1], right[row], left[row]);
    if (right_side) {
      EdgeLine line{right, outward(right)};
      square_to_gates(connection, line);
      builder.add_side(line, false, false);
    }
    if (left_side) {
      std::ranges::reverse(left);
      EdgeLine line{left, outward(left)};
      square_to_gates(connection, line);
      builder.add_side(line, false, false);
    }
  };
  if (connection.kind == NodeConnectionKind::kCorner) {
    const auto &curves = connection.connection_geometry.boundary_curves;
    const auto side = [&](const ResolvedBoundaryCurve &curve) {
      return lowered(curve.points,
                     height_above(gate_of(curve.source_approach), curve.points.front()),
                     height_above(gate_of(curve.target_approach), curve.points.back()));
    };
    std::vector<Vec3d> first = side(curves.front());
    std::vector<Vec3d> last = side(curves.back());
    if (lies_left(first, last))
      std::swap(first, last);
    sweep(std::move(first), std::move(last), true, true);
    return builder.take();
  }
  if (connection.nose.has_value()) {
    const ResolvedNose &nose = *connection.nose;
    // The last strip fills in between the road and the ramp.
    const auto &strips = nose.geometry.surface_strips;
    const ConnectionGate &gate = gate_of(nose.ramp);
    const std::vector<Vec3d> &outer = strips[strips.size() - 2].right;
    double main_height_m = 0.0;
    for (const SectionBoundarySample &boundary : gate_of(nose.main).boundaries) {
      if (std::abs(boundary.lateral_m - nose.layout.main_edge_m) < internal::distance_epsilon)
        main_height_m = boundary.height_m;
    }
    const double outer_height_m = height_above(gate, outer.back());
    std::vector<Vec3d> beside =
        lowered(nose.geometry.seam, main_height_m, main_height_m);
    const std::vector<Vec3d> away = lowered(outer, outer_height_m, outer_height_m);
    const auto off_m = [&away](const Vec3d &point) {
      return internal::magnitude(subtract(flat(point), flat(away.back())));
    };
    const std::array corners{
        internal::gate_point_at(gate, gate.boundaries.front().lateral_m, 0.0),
        internal::gate_point_at(gate, gate.boundaries.back().lateral_m, 0.0)};
    const Vec3d tip = off_m(corners[0]) > off_m(corners[1]) ? corners[0] : corners[1];
    // The gore ends between the road and the ramp, where neither goes on.
    const Vec3d root = std::exchange(beside.back(), tip);
    const Vec3d &before = beside[beside.size() - 2];
    // The ramp has its inner side from here on.
    const bool ramp_is_left = lies_left(away, beside);
    builder.add_cut({{tip}, {internal::normalize(subtract(flat(tip), flat(gate.position)))}},
                    0, !ramp_is_left);
    if (ramp_is_left) {
      builder.add_below({before, root, tip});
      builder.add_end(root, tip, true);
      sweep(beside, away, false, true);
    } else {
      builder.add_below({before, tip, root});
      builder.add_end(tip, root, true);
      sweep(away, beside, true, false);
    }
    return builder.take();
  }
  if (!connection.plane.has_value())
    return {};
  const auto on_plane = [&](const auto &point) {
    return Vec3d{point.x, point.y, plane_elevation(*connection.plane, point.x, point.y)};
  };
  for (const std::vector<Vec2d> &piece : footprint.pieces) {
    std::vector<Vec3d> flat_piece{};
    std::ranges::transform(piece, std::back_inserter(flat_piece), on_plane);
    builder.add_below(flat_piece);
  }
  for (const std::vector<Vec3d> &rim : footprint.rims) {
    EdgeLine line{};
    std::ranges::transform(rim, std::back_inserter(line.points), on_plane);
    line.out = outward(line.points);
    square_to_gates(connection, line);
    builder.add_side(line, false, false);
  }
  return builder.take();
}

} // namespace city::road::generation
