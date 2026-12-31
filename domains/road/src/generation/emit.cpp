#include "emit.hpp"

#include "generation.hpp"
#include "vertical.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../geometry/triangulate.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>

namespace city::road::generation {
namespace {

Vec2d add(Vec2d a, Vec2d b) { return {a.x + b.x, a.y + b.y}; }
Vec2d mul(Vec2d value, double scale) {
  return {value.x * scale, value.y * scale};
}
Vec2d normalize(Vec2d value) {
  const double length = std::hypot(value.x, value.y);
  if (length <= 1e-9)
    return {};
  return {value.x / length, value.y / length};
}

double distance(Vec3d a, Vec3d b) {
  return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}

Vec3d subtract(Vec3d a, Vec3d b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3d cross(Vec3d a, Vec3d b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x};
}

Vec3d normalize(Vec3d value) {
  const double length = std::hypot(std::hypot(value.x, value.y), value.z);
  if (length <= 1e-9)
    return {0.0, 0.0, 1.0};
  return {value.x / length, value.y / length, value.z / length};
}

Vec2d world_uv(Vec3d point) {
  return {point.x, point.y};
}

void append_vertex(Mesh& mesh, Vec3d point, Vec2d uv) {
  mesh.vertices.push_back(point);
  mesh.uv0.push_back(uv);
}

void rebuild_normals(Mesh& mesh) {
  mesh.normals.assign(mesh.vertices.size(), {});
  for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
    const std::uint32_t ia = mesh.indices[index];
    const std::uint32_t ib = mesh.indices[index + 1];
    const std::uint32_t ic = mesh.indices[index + 2];
    if (ia >= mesh.vertices.size() || ib >= mesh.vertices.size() ||
        ic >= mesh.vertices.size())
      continue;
    const Vec3d normal =
        cross(subtract(mesh.vertices[ib], mesh.vertices[ia]),
              subtract(mesh.vertices[ic], mesh.vertices[ia]));
    mesh.normals[ia].x += normal.x;
    mesh.normals[ia].y += normal.y;
    mesh.normals[ia].z += normal.z;
    mesh.normals[ib].x += normal.x;
    mesh.normals[ib].y += normal.y;
    mesh.normals[ib].z += normal.z;
    mesh.normals[ic].x += normal.x;
    mesh.normals[ic].y += normal.y;
    mesh.normals[ic].z += normal.z;
  }
  for (Vec3d& normal : mesh.normals)
    normal = normalize(normal);
}

} // namespace

void finalize_mesh(Mesh& mesh, MeshUvMapping mapping) {
  mesh.uv_mapping = mapping;
  if (mesh.uv0.size() != mesh.vertices.size()) {
    mesh.uv0.clear();
    mesh.uv0.reserve(mesh.vertices.size());
    for (const Vec3d& vertex : mesh.vertices)
      mesh.uv0.push_back(world_uv(vertex));
  }
  rebuild_normals(mesh);
  mesh.material_groups.clear();
  if (!mesh.indices.empty()) {
    mesh.material_groups.push_back(
        MeshMaterialGroup{mesh.style, 0,
                          static_cast<std::uint32_t>(mesh.indices.size())});
  }
}

namespace {

void append_triangle(Mesh &mesh, std::uint32_t a, std::uint32_t b,
                     std::uint32_t c) {
  mesh.indices.insert(mesh.indices.end(), {a, b, c});
}

struct render_column {
  std::size_t source_index = 0;
  bool generated_crown = false;
};

struct segment_render_grid {
  std::vector<render_column> columns{};
  std::vector<RenderStyleRef> face_styles{};
  std::vector<std::uint32_t> left_of{};
  std::vector<std::uint32_t> right_of{};
  std::uint32_t row_width = 0;
};

RenderStyleRef asphalt_style() {
  return RenderStyleFromSurface(builtin_surface_styles::kAsphalt);
}

bool planar_surface_style(RenderStyleRef style) {
  if (style.domain != RenderStyleDomain::kSurface) return false;
  return style.value == builtin_surface_styles::kAsphalt.value ||
         style.value == builtin_surface_styles::kSidewalk.value ||
         style.value == builtin_surface_styles::kMedian.value;
}

MeshUvMapping uv_mapping_for_style(RenderStyleRef style) {
  return planar_surface_style(style) ? MeshUvMapping::kWorld
                                     : MeshUvMapping::kAlongProfile;
}

segment_render_grid make_segment_render_grid(
    const std::vector<SectionBoundarySample> &boundaries,
    const std::vector<RenderStyleRef> &styles) {
  segment_render_grid grid{};
  const std::optional<std::size_t> crown_face =
      internal::crown_face(boundaries, styles);
  for (std::size_t index = 0; index < boundaries.size(); ++index) {
    if (crown_face.has_value() && *crown_face + 1 == index) {
      grid.columns.push_back(render_column{*crown_face, true});
    }
    grid.columns.push_back(render_column{index, false});
  }
  for (std::size_t index = 0; index < styles.size(); ++index) {
    grid.face_styles.push_back(styles[index]);
    if (crown_face.has_value() && *crown_face == index) {
      grid.face_styles.push_back(styles[index]);
    }
  }
  for (const render_column &column : grid.columns) {
    grid.left_of.push_back(grid.row_width);
    if (!column.generated_crown && boundaries[column.source_index].hard_edge)
      ++grid.row_width;
    grid.right_of.push_back(grid.row_width);
    ++grid.row_width;
  }
  return grid;
}

// Whether the usual diagonal would fold a strip's quad over or flatten one half
// of it, and the other one does not.
bool takes_other_diagonal(const Vec3d &a, const Vec3d &b, const Vec3d &next_a,
                          const Vec3d &next_b) {
  const auto facing = [](const Vec3d &p, const Vec3d &q, const Vec3d &r) {
    return cross(subtract(q, p), subtract(r, p));
  };
  const auto lesser = [](const Vec3d &first, const Vec3d &second) {
    const Vec3d whole{first.x + second.x, first.y + second.y, first.z + second.z};
    const auto share = [&whole](const Vec3d &part) {
      return part.x * whole.x + part.y * whole.y + part.z * whole.z;
    };
    return std::min(share(first), share(second)) / std::max(share(whole), 1e-12);
  };
  const double usual = lesser(facing(a, next_a, b), facing(b, next_a, next_b));
  return usual < 1e-3 && lesser(facing(a, next_a, next_b), facing(a, next_b, b)) > usual + 1e-3;
}

void append_strip(Mesh &mesh, const std::vector<Vec3d> &a,
                  const std::vector<Vec3d> &b,
                  const std::vector<double> &distances) {
  if (a.size() != b.size() || a.size() != distances.size() || a.size() < 2)
    return;
  const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    append_vertex(mesh, a[i], Vec2d{distances[i], 0.0});
    append_vertex(mesh, b[i], Vec2d{distances[i], distance(a[i], b[i])});
  }
  for (std::uint32_t i = 0; i + 1 < a.size(); ++i) {
    const std::uint32_t p = base + i * 2;
    if (takes_other_diagonal(a[i], b[i], a[i + 1], b[i + 1])) {
      append_triangle(mesh, p, p + 2, p + 3);
      append_triangle(mesh, p, p + 3, p + 1);
      continue;
    }
    append_triangle(mesh, p, p + 2, p + 1);
    append_triangle(mesh, p + 1, p + 2, p + 3);
  }
}

// How far along each strip its points lie. Faces of one profile share the
// distances, so a block joint crosses all of them in line.
std::vector<std::vector<double>>
strip_distances(const std::vector<ResolvedSurfaceStrip> &strips) {
  std::vector<std::vector<double>> distances(strips.size());
  std::size_t first = 0;
  while (first < strips.size()) {
    std::size_t end = first + 1;
    while (end < strips.size() && !planar_surface_style(strips[first].style) &&
           !planar_surface_style(strips[end].style) &&
           strips[end - 1].right == strips[end].left)
      ++end;
    const std::vector<Vec3d> &left = strips[first + (end - first - 1) / 2].left;
    const std::vector<Vec3d> &right = strips[first + (end - first) / 2].right;
    std::vector<double> along(left.size(), 0.0);
    const auto step_m = [](const std::vector<Vec3d> &a, const std::vector<Vec3d> &b,
                           std::size_t i) {
      return (distance(a[i - 1], a[i]) + distance(b[i - 1], b[i])) * 0.5;
    };
    for (std::size_t i = 1; i < left.size() && i < right.size(); ++i) {
      const double middle_m = step_m(left, right, i);
      // Where the middle turns on the spot, the outside still goes round.
      along[i] = along[i - 1] +
                 (middle_m > internal::distance_epsilon
                      ? middle_m
                      : step_m(strips[first].left, strips[end - 1].right, i));
    }
    for (std::size_t index = first; index < end; ++index)
      distances[index] = along;
    first = end;
  }
  return distances;
}

// The profiles whose faces make up the mesh.
std::vector<ProfileRun>
runs_of(const Mesh &mesh, const std::vector<ResolvedSurfaceStrip> &strips,
        const std::vector<std::vector<double>> &distances) {
  std::vector<ProfileRun> runs{};
  if (mesh.uv_mapping != MeshUvMapping::kAlongProfile)
    return runs;
  for (std::size_t first = 0; first < strips.size();) {
    std::size_t end = first + 1;
    while (end < strips.size() && strips[end].closes_end == strips[first].closes_end &&
           strips[end].style == strips[first].style &&
           strips[end].winding == strips[first].winding &&
           strips[end - 1].right == strips[end].left)
      ++end;
    if (strips[first].style == mesh.style && !strips[first].closes_end) {
      std::vector<const std::vector<Vec3d> *> rails{};
      for (std::size_t index = first; index < end; ++index)
        rails.push_back(&strips[index].left);
      rails.push_back(&strips[end - 1].right);
      if (strips[first].winding == SurfaceWinding::kRightToLeft)
        std::reverse(rails.begin(), rails.end());
      ProfileRun run{rails.size(), {}, distances[first]};
      for (std::size_t row = 0; row < run.along_m.size(); ++row) {
        for (const std::vector<Vec3d> *rail : rails)
          run.points.push_back((*rail)[row]);
      }
      runs.push_back(std::move(run));
    }
    first = end;
  }
  return runs;
}

struct painted_stretch {
  double from_m = 0.0;
  double to_m = 0.0;
};

// Breaks end half a gap from either end of the road, so a line that goes on in
// the next segment keeps its rhythm without either segment reading the other.
std::vector<painted_stretch> painted_stretches(double from_m, double to_m,
                                               double road_m,
                                               const DerivedMarking &line) {
  const LinePaint &paint = line.paint;
  if (paint.dash_m <= 0.0)
    return {{from_m, to_m}};
  constexpr double kMostPainted = 0.6;
  const auto shortened = [&](double room_m) {
    return std::min(paint.dash_m, room_m * kMostPainted);
  };
  const double count =
      std::max(1.0, std::round(road_m / (paint.dash_m + paint.gap_m)));
  const double step_m = road_m / count;
  const double dash_m = shortened(step_m);
  std::vector<painted_stretch> stretches{};
  for (double index = 0.0; index < count; index += 1.0) {
    const double middle_m = (index + 0.5) * step_m;
    const painted_stretch dash{std::max(from_m, middle_m - dash_m * 0.5),
                               std::min(to_m, middle_m + dash_m * 0.5)};
    const bool cut_only = (line.goes_on_before && dash.from_m == from_m) ||
                          (line.goes_on_after && dash.to_m == to_m);
    if (dash.to_m - dash.from_m >=
        (cut_only ? internal::distance_epsilon : dash_m * 0.5))
      stretches.push_back(dash);
  }
  if (stretches.empty() && !line.goes_on_before && !line.goes_on_after) {
    const double middle_m = (from_m + to_m) * 0.5;
    const double half_m = shortened(to_m - from_m) * 0.5;
    stretches.push_back({middle_m - half_m, middle_m + half_m});
  }
  return stretches;
}

void append_line(Mesh &mesh, const DerivedMarking &marking) {
  const std::vector<Vec3d> &points = marking.points;
  const LinePaint &paint = marking.paint;
  struct line_point {
    Vec3d at{};
    Vec2d lateral{};
    double along_m = 0.0;
    double road_m = 0.0;
    double beside_m = -1.0;
  };
  std::vector<line_point> line{};
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Vec3d &next = points[std::min(index + 1, points.size() - 1)];
    const Vec3d &previous = points[index == 0 ? 0 : index - 1];
    const Vec2d direction =
        normalize(Vec2d{next.x - previous.x, next.y - previous.y});
    line.push_back({points[index],
                    {-direction.y, direction.x},
                    index == 0 ? 0.0
                               : line.back().along_m +
                                     distance(points[index - 1], points[index])});
    line.back().road_m =
        marking.along_m.empty() ? line.back().along_m : marking.along_m[index];
    if (!marking.beside_m.empty())
      line.back().beside_m = marking.beside_m[index];
  }
  const auto mix = [](const line_point &a, const line_point &b, double road_m) {
    const double t = (road_m - a.road_m) / (b.road_m - a.road_m);
    const auto between = [t](double from, double to) {
      return from + (to - from) * t;
    };
    return line_point{{between(a.at.x, b.at.x), between(a.at.y, b.at.y),
                       between(a.at.z, b.at.z)},
                      {between(a.lateral.x, b.lateral.x),
                       between(a.lateral.y, b.lateral.y)},
                      between(a.along_m, b.along_m), road_m,
                      between(a.beside_m, b.beside_m)};
  };
  const double half_m = paint.width_m * 0.5;
  const double beside_m = (paint.width_m + paint.pair_gap_m) * 0.5;
  const std::vector<double> centres =
      paint.pair_gap_m > 0.0 ? std::vector<double>{-beside_m, beside_m}
                             : std::vector<double>{0.0};
  for (const painted_stretch &stretch :
       painted_stretches(line.front().road_m, line.back().road_m,
                         marking.along_m.empty() ? line.back().along_m
                                                 : marking.road_m,
                         marking)) {
    std::vector<line_point> painted{};
    for (std::size_t index = 0; index + 1 < line.size(); ++index) {
      const line_point &a = line[index];
      const line_point &b = line[index + 1];
      if (b.road_m <= stretch.from_m || a.road_m >= stretch.to_m ||
          b.road_m <= a.road_m)
        continue;
      if (painted.empty())
        painted.push_back(a.road_m >= stretch.from_m ? a
                                                      : mix(a, b, stretch.from_m));
      painted.push_back(b.road_m <= stretch.to_m ? b : mix(a, b, stretch.to_m));
    }
    std::vector<double> distances{};
    for (const line_point &point : painted)
      distances.push_back(point.along_m);
    for (const double centre_m : centres) {
      const auto side = [&](double lateral_m) {
        std::vector<Vec3d> rail{};
        for (const line_point &point : painted) {
          rail.push_back({point.at.x + point.lateral.x * lateral_m,
                          point.at.y + point.lateral.y * lateral_m, point.at.z});
        }
        return rail;
      };
      append_strip(mesh, side(centre_m - half_m), side(centre_m + half_m),
                   distances);
      if (marking.beside_m.empty() || painted.size() < 2)
        continue;
      mesh.beside_m.resize(mesh.vertices.size() - 2 * painted.size(), -1.0);
      for (const line_point &point : painted)
        mesh.beside_m.insert(mesh.beside_m.end(), 2, point.beside_m);
    }
  }
}

double polygon_area_2d(const std::vector<Vec3d> &points) {
  double twice_area = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Vec3d &a = points[index];
    const Vec3d &b = points[(index + 1) % points.size()];
    twice_area += a.x * b.y - b.x * a.y;
  }
  return twice_area * 0.5;
}

// The middle of where every side of the counterclockwise polygon is seen from
// its front. Nothing where no such place exists.
std::optional<Vec2d> fan_centre(const std::vector<Vec3d>& polygon) {
  std::vector<Vec2d> seen{};
  {
    const auto [left, right] = std::ranges::minmax(polygon, {}, &Vec3d::x);
    const auto [bottom, top] = std::ranges::minmax(polygon, {}, &Vec3d::y);
    seen = {{left.x, bottom.y}, {right.x, bottom.y}, {right.x, top.y}, {left.x, top.y}};
  }
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const Vec2d from = internal::flat(polygon[index]);
    const Vec2d along = internal::subtract(internal::flat(polygon[(index + 1) % polygon.size()]), from);
    std::vector<Vec2d> kept{};
    for (std::size_t corner = 0; corner < seen.size(); ++corner) {
      const Vec2d a = seen[corner];
      const Vec2d b = seen[(corner + 1) % seen.size()];
      const double a_side = internal::cross(along, internal::subtract(a, from));
      const double b_side = internal::cross(along, internal::subtract(b, from));
      if (a_side >= 0.0)
        kept.push_back(a);
      if ((a_side > 0.0 && b_side < 0.0) || (a_side < 0.0 && b_side > 0.0))
        kept.push_back(internal::add(a, internal::scale(internal::subtract(b, a), a_side / (a_side - b_side))));
    }
    seen = std::move(kept);
  }
  if (seen.size() < 3)
    return std::nullopt;
  Vec2d centre{};
  for (const Vec2d& corner : seen)
    centre = internal::add(centre, internal::scale(corner, 1.0 / static_cast<double>(seen.size())));
  return centre;
}

// Mean value coordinates: exact on a plane, wherever `at` lies.
double height_within(const std::vector<Vec3d>& polygon, Vec2d at) {
  double heights = 0.0;
  double weights = 0.0;
  const std::size_t count = polygon.size();
  const auto half_angle_tangent = [&](std::size_t from, std::size_t to) {
    const Vec2d a = internal::subtract(internal::flat(polygon[from]), at);
    const Vec2d b = internal::subtract(internal::flat(polygon[to]), at);
    return std::tan(0.5 * std::atan2(internal::cross(a, b), internal::dot(a, b)));
  };
  for (std::size_t index = 0; index < count; ++index) {
    const double weight =
        (half_angle_tangent((index + count - 1) % count, index) +
         half_angle_tangent(index, (index + 1) % count)) /
        internal::magnitude(internal::subtract(internal::flat(polygon[index]), at));
    heights += weight * polygon[index].z;
    weights += weight;
  }
  return heights / weights;
}

Result<bool> append_polygon(Mesh& mesh, const ResolvedSurfaceRegion& region) {
  const std::vector<Vec3d>& perimeter = region.perimeter;
  constexpr double epsilon = 1e-9;
  const double area = polygon_area_2d(perimeter);
  if (std::abs(area) <= epsilon) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "junction surface polygon has zero area");
  }
  std::vector<Vec3d> ordered = perimeter;
  if (area < 0.0)
    std::reverse(ordered.begin(), ordered.end());
  const std::uint32_t base = static_cast<std::uint32_t>(mesh.vertices.size());
  const std::optional<Vec2d> middle =
      region.holes.empty() ? fan_centre(ordered) : std::nullopt;
  if (!middle.has_value()) {
    std::vector<std::vector<Vec3d>> outlines{ordered};
    for (const std::vector<Vec3d>& hole : region.holes) {
      outlines.push_back(hole);
      if (polygon_area_2d(hole) > 0.0)
        std::ranges::reverse(outlines.back());
    }
    std::vector<std::vector<Vec2d>> rings{};
    for (const std::vector<Vec3d>& outline : outlines) {
      std::vector<Vec2d>& ring = rings.emplace_back();
      for (const Vec3d& point : outline)
        ring.push_back(internal::flat(point));
    }
    const auto triangles = internal::triangulate(rings);
    if (!triangles.has_value())
      return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                "the edge of the junction surface crosses itself");
    for (const std::vector<Vec3d>& outline : outlines)
      for (const Vec3d& point : outline)
        append_vertex(mesh, point, world_uv(point));
    for (const auto& [a, b, c] : *triangles)
      append_triangle(mesh, base + a, base + b, base + c);
    return Result<bool>::Ok(true);
  }
  const Vec3d center{middle->x, middle->y, height_within(ordered, *middle)};

  append_vertex(mesh, center, world_uv(center));
  for (const Vec3d& point : ordered)
    append_vertex(mesh, point, world_uv(point));
  for (std::uint32_t index = 0; index < ordered.size(); ++index) {
    const std::uint32_t current = base + 1 + index;
    const std::uint32_t next =
        base + 1 + ((index + 1) % static_cast<std::uint32_t>(ordered.size()));
    append_triangle(mesh, base, current, next);
  }
  return Result<bool>::Ok(true);
}

} // namespace

Result<segment_output> emit_segment(const segment_input &input) {
  if (input.samples.empty()) {
    return Result<segment_output>::Fail(CommitFailureCategory::kInternalError,
                                        "road draw input has no samples");
  }
  const std::size_t width = input.samples.front().boundaries.size();
  const std::vector<RenderStyleRef> &styles =
      input.samples.front().surface_styles;
  if (width < 2 || styles.size() + 1 != width) {
    return Result<segment_output>::Fail(CommitFailureCategory::kInternalError,
                                        "road draw section width is invalid");
  }
  const segment_render_grid grid =
      make_segment_render_grid(input.samples.front().boundaries, styles);

  segment_output output{};
  for (const RenderStyleRef &style : grid.face_styles) {
    if (std::any_of(output.surface_meshes.begin(), output.surface_meshes.end(),
                    [&style](const Mesh &mesh) { return mesh.style == style; }))
      continue;
    Mesh mesh{};
    mesh.owner_segment_id = input.segment_id;
    mesh.style = style;
    mesh.uv_mapping = uv_mapping_for_style(style);
    output.surface_meshes.push_back(std::move(mesh));
  }

  std::vector<Vec3d> vertices{};
  std::vector<Vec2d> planar_uv0{};
  std::vector<double> profile_v{};
  for (const segment_sample &sample : input.samples) {
    if (sample.boundaries.size() != width || sample.surface_styles != styles) {
      return Result<segment_output>::Fail(
          CommitFailureCategory::kNotImplemented,
          "road draw section topology changes between samples");
    }
    for (std::size_t index = 0; index < grid.columns.size(); ++index) {
      const render_column &column = grid.columns[index];
      const SectionBoundarySample &boundary =
          sample.boundaries[column.source_index];
      double lateral = boundary.lateral_m;
      double height = boundary.height_m;
      double v = boundary.profile_v_m;
      if (column.generated_crown) {
        const SectionBoundarySample &next =
            sample.boundaries[column.source_index + 1];
        const internal::LaneSectionPosition crown = internal::crown_point(
            sample.boundaries, sample.surface_styles, column.source_index);
        lateral = crown.lateral_m;
        height = crown.height_m;
        v = (v + next.profile_v_m) * 0.5;
      }
      const Vec3d vertex{sample.center.x + sample.lateral.x * lateral +
                             sample.normal.x * height,
                         sample.center.y + sample.lateral.y * lateral +
                             sample.normal.y * height,
                         sample.center.z + sample.lateral.z * lateral +
                             sample.normal.z * height};
      for (std::uint32_t slot = grid.left_of[index];
           slot <= grid.right_of[index]; ++slot) {
        vertices.push_back(vertex);
        planar_uv0.push_back(Vec2d{sample.segment_distance_m -
                                       input.samples.front().segment_distance_m,
                                   lateral});
        profile_v.push_back(v);
      }
    }
  }

  const std::size_t rows = input.samples.size();
  std::vector<std::vector<double>> along(grid.face_styles.size());
  // A sloping block starts where the slope does, so the blocks are counted anew
  // from there, by faces that slope.
  std::vector<std::vector<std::size_t>> starts(grid.face_styles.size());
  const auto row_at = [&](double distance_m) {
    return static_cast<std::size_t>(std::ranges::find_if(input.samples, [&](const segment_sample &sample) {
                                      return std::abs(sample.segment_distance_m - distance_m) <=
                                             internal::distance_epsilon;
                                    }) -
                                    input.samples.begin());
  };
  for (std::size_t first = 0; first < grid.face_styles.size();) {
    std::size_t end = first + 1;
    if (!planar_surface_style(grid.face_styles[first])) {
      while (end < grid.face_styles.size() &&
             !planar_surface_style(grid.face_styles[end]))
        ++end;
      const std::uint32_t middle = grid.left_of[(first + end) / 2];
      std::vector<double> distances(rows, 0.0);
      for (std::size_t row = 1; row < rows; ++row) {
        distances[row] =
            distances[row - 1] +
            distance(vertices[(row - 1) * grid.row_width + middle],
                     vertices[row * grid.row_width + middle]);
      }
      std::vector<std::size_t> counted_from{0};
      for (const auto &[from_m, to_m] : input.ramps) {
        const std::size_t from = row_at(from_m);
        const std::size_t to = row_at(to_m);
        if (from >= rows || to >= rows)
          continue;
        const auto height = [&](std::size_t row, std::size_t face) {
          return input.samples[row].boundaries[grid.columns[face].source_index].height_m;
        };
        for (std::size_t face = first; face <= end; ++face) {
          if (std::abs(height(from, face) - height(to, face)) <= internal::distance_epsilon)
            continue;
          counted_from.insert(counted_from.end(), {from, to});
          break;
        }
      }
      std::ranges::sort(counted_from);
      counted_from.erase(std::ranges::unique(counted_from).begin(), counted_from.end());
      std::erase(counted_from, rows - 1);
      for (std::size_t face = first; face < end; ++face) {
        along[face] = distances;
        starts[face] = counted_from;
      }
    }
    first = end;
  }

  for (Mesh &mesh : output.surface_meshes) {
    std::vector<std::optional<std::size_t>> face_of(grid.row_width);
    for (std::size_t face = 0; face < grid.face_styles.size(); ++face) {
      if (grid.face_styles[face] != mesh.style)
        continue;
      face_of[grid.right_of[face]] = face;
      face_of[grid.left_of[face + 1]] = face;
    }
    std::vector<std::uint32_t> place(grid.row_width, 0);
    std::uint32_t used = 0;
    for (std::uint32_t slot = 0; slot < grid.row_width; ++slot) {
      if (face_of[slot].has_value())
        place[slot] = used++;
    }
    std::vector<double> origin(grid.face_styles.size(), 0.0);
    for (std::size_t row = 0; row < rows; ++row) {
      for (std::uint32_t slot = 0; slot < grid.row_width; ++slot) {
        if (!face_of[slot].has_value())
          continue;
        const std::size_t vertex = row * grid.row_width + slot;
        append_vertex(mesh, vertices[vertex],
                      mesh.uv_mapping == MeshUvMapping::kWorld
                          ? planar_uv0[vertex]
                          : Vec2d{along[*face_of[slot]][row] - origin[*face_of[slot]], profile_v[vertex]});
      }
      for (std::size_t face = 0; face < grid.face_styles.size(); ++face) {
        if (row > 0 && std::ranges::binary_search(starts[face], row))
          origin[face] = along[face][row];
      }
    }
    // The same places once more for the blocks that begin at a row.
    std::vector<std::map<std::size_t, std::uint32_t>> begun(grid.face_styles.size());
    for (std::size_t face = 0; face < grid.face_styles.size(); ++face) {
      if (grid.face_styles[face] != mesh.style || mesh.uv_mapping == MeshUvMapping::kWorld)
        continue;
      for (const std::size_t row : starts[face]) {
        if (row == 0)
          continue;
        begun[face][row] = static_cast<std::uint32_t>(mesh.vertices.size());
        for (const std::uint32_t slot : {grid.right_of[face], grid.left_of[face + 1]}) {
          const std::size_t vertex = row * grid.row_width + slot;
          append_vertex(mesh, vertices[vertex], Vec2d{0.0, profile_v[vertex]});
        }
      }
    }
    for (std::uint32_t row = 0; row + 1 < rows; ++row) {
      for (std::size_t face = 0; face < grid.face_styles.size(); ++face) {
        if (grid.face_styles[face] != mesh.style)
          continue;
        const std::uint32_t next_a = (row + 1) * used + place[grid.right_of[face]];
        const std::uint32_t next_b = (row + 1) * used + place[grid.left_of[face + 1]];
        const auto fresh = begun[face].find(row);
        const std::uint32_t a = fresh == begun[face].end() ? next_a - used : fresh->second;
        const std::uint32_t b = fresh == begun[face].end() ? next_b - used : fresh->second + 1;
        mesh.indices.insert(mesh.indices.end(), {a, next_a, b, b, next_a, next_b});
      }
    }
  }
  for (Mesh &mesh : output.surface_meshes) {
    finalize_mesh(mesh, mesh.uv_mapping);
    if (mesh.uv_mapping != MeshUvMapping::kAlongProfile)
      continue;
    for (std::size_t first = 0; first < grid.face_styles.size();) {
      std::size_t end = first + 1;
      while (end < grid.face_styles.size() &&
             grid.face_styles[end] == grid.face_styles[first])
        ++end;
      if (grid.face_styles[first] == mesh.style) {
        for (std::size_t part = 0; part < starts[first].size(); ++part) {
          const std::size_t from = starts[first][part];
          const std::size_t to = part + 1 < starts[first].size() ? starts[first][part + 1] : rows - 1;
          ProfileRun run{end - first + 1, {}, {}};
          for (std::size_t row = from; row <= to; ++row) {
            run.along_m.push_back(along[first][row] - along[first][from]);
            for (std::size_t index = first; index <= end; ++index)
              run.points.push_back(
                  vertices[row * grid.row_width + grid.left_of[index]]);
          }
          mesh.runs.push_back(std::move(run));
        }
      }
      first = end;
    }
  }

  return Result<segment_output>::Ok(std::move(output));
}

Result<std::vector<Mesh>> emit_connection(const ConnectionGeometry &input) {
  if (input.surface_strips.empty()) {
    return Result<std::vector<Mesh>>::Fail(
        CommitFailureCategory::kInternalError,
        "connection resolved geometry has no surface strips");
  }
  std::vector<Mesh> meshes{};
  const std::vector<std::vector<double>> distances =
      strip_distances(input.surface_strips);
  for (std::size_t index = 0; index < input.surface_strips.size(); ++index) {
    const ResolvedSurfaceStrip &strip = input.surface_strips[index];
    if (strip.left.size() < 2 || strip.left.size() != strip.right.size()) {
      return Result<std::vector<Mesh>>::Fail(
          CommitFailureCategory::kInternalError, "connection resolved strip is invalid");
    }
    auto found =
        std::find_if(meshes.begin(), meshes.end(), [&strip](const Mesh &mesh) {
          return mesh.style == strip.style;
        });
    if (found == meshes.end()) {
      meshes.push_back(Mesh{});
      found = std::prev(meshes.end());
      found->style = strip.style;
      found->uv_mapping = uv_mapping_for_style(strip.style);
    }
    if (strip.winding == SurfaceWinding::kLeftToRight)
      append_strip(*found, strip.left, strip.right, distances[index]);
    else
      append_strip(*found, strip.right, strip.left, distances[index]);
  }
  for (Mesh& mesh : meshes) {
    finalize_mesh(mesh, mesh.uv_mapping);
    mesh.runs = runs_of(mesh, input.surface_strips, distances);
  }
  return Result<std::vector<Mesh>>::Ok(std::move(meshes));
}

Result<junction_output> emit_junction(const JunctionGeometry &input) {
  junction_output output{};
  for (const ResolvedSurfaceRegion &region : input.surface_regions) {
    if (region.perimeter.size() < 3) {
      return Result<junction_output>::Fail(
          CommitFailureCategory::kInternalError, "junction resolved surface region is invalid");
    }
    Mesh mesh{};
    mesh.style = region.style;
    mesh.uv_mapping = MeshUvMapping::kWorld;
    Result<bool> emitted = append_polygon(mesh, region);
    if (!emitted.ok)
      return Result<junction_output>::Fail(emitted.failure_category,
                                           emitted.error);
    finalize_mesh(mesh, MeshUvMapping::kWorld);
    output.surface_meshes.push_back(std::move(mesh));
  }
  const std::vector<std::vector<double>> distances =
      strip_distances(input.surface_strips);
  std::vector<Mesh> ends{};
  for (std::size_t index = 0; index < input.surface_strips.size(); ++index) {
    const ResolvedSurfaceStrip &strip = input.surface_strips[index];
    if (strip.left.size() < 2 || strip.left.size() != strip.right.size()) {
      return Result<junction_output>::Fail(
          CommitFailureCategory::kInternalError, "junction resolved surface strip is invalid");
    }
    // By itself, as an authored kerb takes the place of a whole mesh.
    if (strip.closes_end) {
      ends.push_back(Mesh{});
      ends.back().style = strip.style;
      ends.back().uv_mapping = uv_mapping_for_style(strip.style);
      if (strip.winding == SurfaceWinding::kLeftToRight)
        append_strip(ends.back(), strip.left, strip.right, distances[index]);
      else
        append_strip(ends.back(), strip.right, strip.left, distances[index]);
      finalize_mesh(ends.back(), ends.back().uv_mapping);
      continue;
    }
    auto found = std::find_if(
        output.surface_meshes.begin(), output.surface_meshes.end(),
        [&strip](const Mesh &mesh) {
          return mesh.style == strip.style &&
                 mesh.uv_mapping == MeshUvMapping::kAlongProfile;
        });
    if (found == output.surface_meshes.end()) {
      output.surface_meshes.push_back(Mesh{});
      found = std::prev(output.surface_meshes.end());
      found->style = strip.style;
      found->uv_mapping = uv_mapping_for_style(strip.style);
    }
    if (strip.winding == SurfaceWinding::kLeftToRight)
      append_strip(*found, strip.left, strip.right, distances[index]);
    else
      append_strip(*found, strip.right, strip.left, distances[index]);
  }
  for (Mesh& mesh : output.surface_meshes) {
    finalize_mesh(mesh, mesh.uv_mapping);
    mesh.runs = runs_of(mesh, input.surface_strips, distances);
  }
  std::ranges::move(ends, std::back_inserter(output.surface_meshes));
  return Result<junction_output>::Ok(std::move(output));
}

Result<std::vector<Mesh>>
emit_markings(const std::vector<DerivedMarking> &markings) {
  using Out = Result<std::vector<Mesh>>;
  std::vector<Mesh> output{};
  const MarkingOwner *owner = nullptr;
  for (const DerivedMarking &marking : markings) {
    const RenderStyleRef style = RenderStyleFromMarking(marking.style_id);
    if (owner == nullptr || !(*owner == marking.owner) ||
        output.back().style != style) {
      output.push_back(Mesh{});
      output.back().owner_segment_id = marking.owner.segment_id;
      output.back().style = style;
    }
    owner = &marking.owner;
    Mesh &mesh = output.back();
    if (!marking.points.empty()) {
      if (marking.points.size() < 2 || !IsLinePaint(marking.paint) ||
          (!marking.along_m.empty() &&
           marking.along_m.size() != marking.points.size()) ||
          (!marking.beside_m.empty() &&
           marking.beside_m.size() != marking.points.size())) {
        return Out::Fail(CommitFailureCategory::kInternalError,
                         "derived marking line is invalid");
      }
      append_line(mesh, marking);
    }
    if (!marking.polygon.empty()) {
      if (marking.polygon.size() < 3 ||
          (!marking.beside_m.empty() &&
           marking.beside_m.size() != marking.polygon.size())) {
        return Out::Fail(CommitFailureCategory::kInternalError,
                         "derived marking area is invalid");
      }
      const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
      for (const Vec3d &point : marking.polygon)
        append_vertex(mesh, point, world_uv(point));
      for (std::uint32_t index = 1; index + 1 < marking.polygon.size(); ++index)
        append_triangle(mesh, base, base + index, base + index + 1);
      if (!marking.beside_m.empty()) {
        mesh.beside_m.resize(base, -1.0);
        mesh.beside_m.insert(mesh.beside_m.end(), marking.beside_m.begin(), marking.beside_m.end());
      }
    }
  }
  for (Mesh &mesh : output) {
    if (!mesh.beside_m.empty())
      mesh.beside_m.resize(mesh.vertices.size(), -1.0);
    finalize_mesh(mesh, MeshUvMapping::kWorld);
  }
  // A broken line may cross a narrow mouth without a dash in it.
  std::erase_if(output, [](const Mesh &mesh) { return mesh.vertices.empty(); });
  return Out::Ok(std::move(output));
}

namespace {

void append_meshes(std::vector<Mesh> &onto, std::vector<Mesh> meshes,
                   RoadSegmentId owner) {
  for (Mesh &mesh : meshes) {
    mesh.owner_segment_id = owner;
    const auto found = std::ranges::find(onto, mesh.style, &Mesh::style);
    if (found == onto.end()) {
      onto.push_back(std::move(mesh));
      continue;
    }
    const auto base = static_cast<std::uint32_t>(found->vertices.size());
    for (const std::uint32_t index : mesh.indices)
      found->indices.push_back(base + index);
    const auto append = [](auto &list, auto &added) {
      list.insert(list.end(), std::make_move_iterator(added.begin()),
                  std::make_move_iterator(added.end()));
    };
    append(found->vertices, mesh.vertices);
    append(found->normals, mesh.normals);
    append(found->uv0, mesh.uv0);
    append(found->runs, mesh.runs);
    found->material_groups = {
        {found->style, 0, static_cast<std::uint32_t>(found->indices.size())}};
  }
}

// Between two distances where no face of the section starts or stops.
Result<segment_output> emit_stretch(const DerivedSegment &segment,
                                    double from_m, double to_m) {
  segment_input input{};
  input.segment_id = segment.id;
  for (const double distance : segment.surface_segment_distances_m) {
    if (distance < from_m - internal::distance_epsilon ||
        distance > to_m + internal::distance_epsilon)
      continue;
    const Result<RoadFrame> frame = road_frame_at(segment, distance);
    const SectionEvaluation *found = FindSectionAt(segment, distance);
    if (!frame.ok)
      return Result<segment_output>::Fail(frame.failure_category, frame.error);
    if (found == nullptr) {
      return Result<segment_output>::Fail(CommitFailureCategory::kInternalError,
                                          "road surface sample is missing");
    }
    SectionEvaluation section = *found;
    for (const DerivedIsland &island : segment.islands) {
      if (stands_at(island, (from_m + to_m) * 0.5))
        continue;
      level_island(island, section);
    }
    for (const SideOpening &opening : segment.openings) {
      const double middle_m = (from_m + to_m) * 0.5;
      const auto paved = internal::find_paved_span(section.surface_styles);
      if (middle_m < opening.from_m || middle_m > opening.to_m ||
          !paved.has_value())
        continue;
      auto &at = section.boundaries;
      auto &styles = section.surface_styles;
      const auto offset = static_cast<std::ptrdiff_t>(
          opening.side == RoadSide::kRight ? paved->first : paved->last + 1);
      if (opening.side == RoadSide::kRight) {
        at.erase(at.begin(), at.begin() + offset);
        styles.erase(styles.begin(), styles.begin() + offset);
      } else {
        at.erase(at.begin() + offset + 1, at.end());
        styles.erase(styles.begin() + offset, styles.end());
      }
    }
    input.samples.push_back(segment_sample{
        frame.value.position, frame.value.lateral, frame.value.normal, distance,
        std::move(section.boundaries), std::move(section.surface_styles)});
  }
  for (const DerivedSideOverride &opening : segment.side_overrides) {
    if (!opening.drawn)
      continue;
    input.ramps.emplace_back(opening.from_m - opening.ramp_m, opening.from_m);
    input.ramps.emplace_back(opening.to_m, opening.to_m + opening.ramp_m);
  }
  return emit_segment(input);
}

} // namespace

// Emission never decides connection kinds, setbacks, marking extents,
// ownership, styles or widths.
Result<segment_output> emit_segment_geometry(const DerivedSegment &segment) {
  if (segment.surface_segment_distances_m.empty()) {
    return Result<segment_output>::Fail(
        CommitFailureCategory::kInternalError,
        "road segment has no surface distances");
  }
  std::vector<double> cuts{segment.surface_segment_distances_m.front()};
  for (const DerivedIsland &island : segment.islands) {
    if (island.drawn)
      cuts.insert(cuts.end(), {island.from_m, island.to_m});
  }
  for (const SideOpening &opening : segment.openings)
    cuts.insert(cuts.end(), {opening.from_m, opening.to_m});
  cuts.push_back(segment.surface_segment_distances_m.back());
  internal::sort_unique_distances(cuts);
  if (cuts.size() == 1)
    cuts.push_back(cuts.front());
  segment_output output{};
  for (std::size_t index = 0; index + 1 < cuts.size(); ++index) {
    Result<segment_output> stretch =
        emit_stretch(segment, cuts[index], cuts[index + 1]);
    if (!stretch.ok)
      return stretch;
    append_meshes(output.surface_meshes,
                  std::move(stretch.value.surface_meshes), segment.id);
  }
  for (const DerivedIsland &island : segment.islands) {
    Result<std::vector<ResolvedSurfaceStrip>> ends =
        island_ends(segment, island);
    if (!ends.ok)
      return Result<segment_output>::Fail(ends.failure_category, ends.error);
    if (ends.value.empty())
      continue;
    ConnectionGeometry round{};
    round.surface_strips = std::move(ends.value);
    Result<std::vector<Mesh>> meshes = emit_connection(round);
    if (!meshes.ok)
      return Result<segment_output>::Fail(meshes.failure_category,
                                          meshes.error);
    append_meshes(output.surface_meshes, std::move(meshes.value), segment.id);
  }
  return Result<segment_output>::Ok(std::move(output));
}

Result<std::vector<Mesh>>
emit_connection_geometry(const ResolvedConnection &connection) {
  using Out = Result<std::vector<Mesh>>;
  if (connection.kind == NodeConnectionKind::kCorner)
    return emit_connection(connection.connection_geometry);
  if (connection.nose.has_value()) {
    ConnectionGeometry ramp{};
    ramp.surface_strips = connection.nose->geometry.surface_strips;
    return emit_connection(ramp);
  }
  if (connection.kind != NodeConnectionKind::kJunction)
    return Out::Ok({});
  Result<junction_output> output = emit_junction(connection.junction_geometry);
  return output.ok ? Out::Ok(std::move(output.value.surface_meshes))
                   : Out::Fail(output.failure_category, output.error);
}

} // namespace city::road::generation
