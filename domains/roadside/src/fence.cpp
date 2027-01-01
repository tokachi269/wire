#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace city::roadside {
namespace {

constexpr double kCourseM = 0.2;
constexpr double kPanelM = 2.0;
constexpr double kBlockThicknessM = 0.12;
constexpr int kBlockCourses = 6;
constexpr int kFootCourses = 2;
constexpr double kMeshHeightM = 0.8;
constexpr double kPostM = 0.05;
constexpr double kInGroundM = 0.3;
// How far a panel was bolted from where the others are.
constexpr double kAmissM = 0.012;
// Behind the face of a wall that holds the ground up, and otherwise just in
// front of the ground that meets the road.
constexpr double kBehindWallM = 0.02;
constexpr double kBeforeGroundM = 0.01;
// A fence that stops this close to a corner is meant to go round it.
constexpr double kReachesCornerM = 0.05;

struct Station {
  Point at{};
  double plot_z = 0.0;
  double along_m = 0.0;
  // Outward, mitred.
  double out_x = 0.0;
  double out_y = 0.0;
};

Point mix(const Point& a, const Point& b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

double mix(double a, double b, double t) { return a + (b - a) * t; }

double flat_distance(const Point& a, const Point& b) {
  return std::hypot(b.x - a.x, b.y - a.y);
}

// `outside` is 1 where the plot lies to the right of the line, -1 to the left.
std::vector<Station> stations_of(const std::vector<Point>& line,
                                 const std::vector<double>& plot_z, double outside) {
  std::vector<Station> stations{};
  for (std::size_t index = 0; index < line.size(); ++index) {
    const Point& point = line[index];
    if (!stations.empty() && flat_distance(stations.back().at, point) < 1e-3)
      continue;
    const double along =
        stations.empty() ? 0.0
                         : stations.back().along_m + flat_distance(stations.back().at, point);
    const double stands_at =
        plot_z.size() == line.size() ? std::max(plot_z[index], point.z) : point.z;
    stations.push_back({point, stands_at, along});
  }
  if (stations.size() < 2) return {};
  const auto normal = [&](std::size_t index) {
    const Point& a = stations[index].at;
    const Point& b = stations[index + 1].at;
    const double length = flat_distance(a, b);
    return std::pair{outside * (b.y - a.y) / length, -outside * (b.x - a.x) / length};
  };
  for (std::size_t index = 0; index < stations.size(); ++index) {
    const auto before = normal(index == 0 ? 0 : index - 1);
    const auto after = normal(std::min(index, stations.size() - 2));
    const double x = before.first + after.first;
    const double y = before.second + after.second;
    const double scale = 2.0 / std::max(1.0, x * x + y * y);
    Station& station = stations[index];
    station.out_x = x * scale;
    station.out_y = y * scale;
  }
  for (Station& station : stations) {
    const double by = station.plot_z > station.at.z ? kBehindWallM : -kBeforeGroundM;
    station.at.x += station.out_x * by;
    station.at.y += station.out_y * by;
  }
  return stations;
}

// Seen from the side `toward` points to.
void add_face(Mesh& mesh, const std::array<Point, 4>& corners,
              const std::array<SurfacePoint, 4>& surface, const Point& toward) {
  const Point u{corners[2].x - corners[0].x, corners[2].y - corners[0].y,
                corners[2].z - corners[0].z};
  const Point v{corners[3].x - corners[1].x, corners[3].y - corners[1].y,
                corners[3].z - corners[1].z};
  Point normal{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
  const double length = std::hypot(normal.x, normal.y, normal.z);
  if (length < 1e-9) return;
  const bool faces =
      normal.x * toward.x + normal.y * toward.y + normal.z * toward.z > 0.0;
  const double by = (faces ? 1.0 : -1.0) / length;
  normal = {normal.x * by, normal.y * by, normal.z * by};
  const auto first = static_cast<unsigned>(mesh.vertices.size());
  for (std::size_t index = 0; index < corners.size(); ++index) {
    mesh.vertices.push_back(corners[index]);
    mesh.normals.push_back(normal);
    mesh.surface.push_back(surface[index]);
  }
  for (const unsigned index : faces ? std::array<unsigned, 6>{0, 1, 2, 0, 2, 3}
                                    : std::array<unsigned, 6>{0, 2, 1, 0, 3, 2})
    mesh.triangles.push_back(first + index);
}

// A stretch of wall between two stations with a level top.
struct Slab {
  double near_m = 0.0;
  double far_m = 0.0;
  double top_a = 0.0;
  double top_b = 0.0;
  double foot_a = 0.0;
  double foot_b = 0.0;
  double surface_a_m = 0.0;
  double surface_b_m = 0.0;
  double block_top = 0.0;
};

void add_slab(Mesh& mesh, const Station& a, const Station& b, const Slab& slab,
              bool open_a, bool open_b) {
  const auto place = [](const Station& station, double out_m, double z) {
    return Point{station.at.x + station.out_x * out_m,
                 station.at.y + station.out_y * out_m, z};
  };
  const Point out{a.out_x + b.out_x, a.out_y + b.out_y, 0.0};
  const Point along{b.at.x - a.at.x, b.at.y - a.at.y, 0.0};
  const Point back{-out.x, -out.y, 0.0};
  const std::array<Point, 4> start{place(a, slab.near_m, slab.foot_a), place(a, slab.near_m, slab.top_a),
                                   place(a, slab.far_m, slab.top_a), place(a, slab.far_m, slab.foot_a)};
  const std::array<Point, 4> end{place(b, slab.near_m, slab.foot_b), place(b, slab.near_m, slab.top_b),
                                 place(b, slab.far_m, slab.top_b), place(b, slab.far_m, slab.foot_b)};
  const double ua = slab.surface_a_m;
  const double ub = slab.surface_b_m;
  const double thick = slab.far_m - slab.near_m;
  const SurfacePoint foot_a{ua, slab.foot_a - slab.block_top};
  const SurfacePoint foot_b{ub, slab.foot_b - slab.block_top};
  const SurfacePoint top_a{ua, slab.top_a - slab.block_top};
  const SurfacePoint top_b{ub, slab.top_b - slab.block_top};
  const auto across = [thick](SurfacePoint point) {
    return SurfacePoint{point.along_m + thick, point.up_m};
  };
  add_face(mesh, {start[0], end[0], end[1], start[1]}, {foot_a, foot_b, top_b, top_a}, back);
  add_face(mesh, {start[1], end[1], end[2], start[2]}, {top_a, top_b, top_b, top_a},
           {0.0, 0.0, 1.0});
  add_face(mesh, {start[3], end[3], end[2], start[2]}, {foot_a, foot_b, top_b, top_a}, out);
  if (open_a)
    add_face(mesh, start, {foot_a, top_a, across(top_a), across(foot_a)},
             {-along.x, -along.y, 0.0});
  if (open_b)
    add_face(mesh, end, {foot_b, top_b, across(top_b), across(foot_b)}, along);
}

// From -1 to 1, and mostly small.
double amiss(std::uint64_t fence, int panel, std::uint64_t which) {
  std::uint64_t mixed = (fence * 31U + static_cast<std::uint64_t>(panel)) * 31U + which + 0x9E3779B97F4A7C15ULL;
  mixed = (mixed ^ (mixed >> 30U)) * 0xBF58476D1CE4E5B9ULL;
  mixed = (mixed ^ (mixed >> 27U)) * 0x94D049BB133111EBULL;
  const double even = static_cast<double>((mixed ^ (mixed >> 31U)) >> 11U) * 0x1.0p-52 - 1.0;
  return even * std::abs(even);
}

FenceMesh build(const std::vector<Station>& stations, FenceKind kind, std::uint64_t id) {
  FenceMesh fence{};
  if (stations.size() < 2) return fence;
  const double length = stations.back().along_m;
  const int panels = std::max(1, static_cast<int>(std::lround(length / kPanelM)));
  const int courses = kind == FenceKind::kBlock ? kBlockCourses : kFootCourses;
  const auto station_at = [&stations](double along) {
    const auto after = std::upper_bound(
        stations.begin(), stations.end(), along,
        [](double value, const Station& station) { return value < station.along_m; });
    if (after == stations.begin()) return stations.front();
    if (after == stations.end()) return stations.back();
    const Station& a = *(after - 1);
    const double t = (along - a.along_m) / (after->along_m - a.along_m);
    return Station{mix(a.at, after->at, t), mix(a.plot_z, after->plot_z, t), along,
                   mix(a.out_x, after->out_x, t), mix(a.out_y, after->out_y, t)};
  };
  // Courses are counted from the first panel, so that joints line up all along.
  const double datum = stations.front().plot_z;
  constexpr double kMiddleM = 0.5 * kBlockThicknessM;
  for (int panel = 0; panel < panels; ++panel) {
    const double from = length * panel / panels;
    const double to = length * (panel + 1) / panels;
    const auto on_surface = [&](const Station& station) {
      return kPanelM * (panel + (station.along_m - from) / (to - from));
    };
    std::vector<Station> part{station_at(from)};
    for (const Station& station : stations) {
      if (station.along_m > from + 1e-6 && station.along_m < to - 1e-6)
        part.push_back(station);
    }
    part.push_back(station_at(to));
    double highest = part.front().plot_z;
    for (const Station& station : part) highest = std::max(highest, station.plot_z);
    const double top =
        datum + (std::ceil((highest - datum) / kCourseM - 1e-6) + courses) * kCourseM;
    for (std::size_t index = 0; index + 1 < part.size(); ++index) {
      const Station& a = part[index];
      const Station& b = part[index + 1];
      const bool first = index == 0;
      const bool last = index + 2 == part.size();
      add_slab(fence.block, a, b,
               {0.0, kBlockThicknessM, top, top, a.at.z - kInGroundM,
                b.at.z - kInGroundM, on_surface(a), on_surface(b), top},
               first, last);
      if (kind != FenceKind::kBlockAndMesh) continue;
      const double out_m = kMiddleM + kAmissM * amiss(id, panel, 1);
      const double mesh_top_a = top + kMeshHeightM + kAmissM * amiss(id, panel, first ? 2 : 4);
      const double mesh_top_b = top + kMeshHeightM + kAmissM * amiss(id, panel, last ? 3 : 4);
      add_slab(fence.mesh, a, b,
               {out_m - 0.01, out_m + 0.01, mesh_top_a, mesh_top_b, top, top,
                on_surface(a), on_surface(b), top},
               first, last);
    }
    if (kind == FenceKind::kBlockAndMesh) {
      const Station post_end = station_at(std::min(from + kPostM, to));
      add_slab(fence.block, part.front(), post_end,
               {kMiddleM - 0.5 * kPostM, kMiddleM + 0.5 * kPostM, top + kMeshHeightM + 0.02,
                top + kMeshHeightM + 0.02, top, top, on_surface(part.front()),
                on_surface(post_end), top},
               true, true);
    }
  }
  return fence;
}

double absolute(const Distance& distance, double length_m) {
  return distance.from == End::kStart ? distance.value_m
                                      : length_m - distance.value_m;
}

} // namespace

EdgeLine part_of(const EdgeLine& edge, const EdgeRange& range) {
  EdgeLine part{edge.key, {}, {}, edge.road_length_m};
  if (edge.points.size() < 2 || edge.points.size() != edge.along_m.size()) return part;
  const double begin = std::max(absolute(range.begin, edge.road_length_m), edge.along_m.front());
  const double end = std::min(absolute(range.end, edge.road_length_m), edge.along_m.back());
  if (end - begin < kReachesCornerM) return part;
  const bool has_plot = edge.plot_z.size() == edge.points.size();
  const auto add_at = [&](double along) {
    std::size_t index = 1;
    while (index + 1 < edge.along_m.size() && edge.along_m[index] < along) ++index;
    const double span = edge.along_m[index] - edge.along_m[index - 1];
    const double t =
        span <= 0.0 ? 0.0 : std::clamp((along - edge.along_m[index - 1]) / span, 0.0, 1.0);
    part.points.push_back(mix(edge.points[index - 1], edge.points[index], t));
    part.along_m.push_back(along);
    if (has_plot) part.plot_z.push_back(mix(edge.plot_z[index - 1], edge.plot_z[index], t));
  };
  add_at(begin);
  for (const double along : edge.along_m) {
    if (along > begin && along < end) add_at(along);
  }
  add_at(end);
  return part;
}

FenceMesh derive_fence(const Fence& fence, const EdgeLine& edge) {
  const EdgeLine part = part_of(edge, fence.range);
  return build(stations_of(part.points, part.plot_z,
                           fence.range.edge.side == Side::kRight ? 1.0 : -1.0),
               fence.kind, fence.id);
}

std::optional<FenceKind> corner_fence_kind(const std::vector<Fence>& fences,
                                           const CornerLine& corner) {
  const auto kind_at = [&fences](const EdgeKey& edge, End end) -> std::optional<FenceKind> {
    for (const Fence& fence : fences) {
      const Distance& reach = end == End::kStart ? fence.range.begin : fence.range.end;
      if (fence.range.edge == edge && reach.from == end &&
          reach.value_m <= kReachesCornerM)
        return fence.kind;
    }
    return std::nullopt;
  };
  const std::optional<FenceKind> from = kind_at(corner.from, corner.from_end);
  const std::optional<FenceKind> to = kind_at(corner.to, corner.to_end);
  return from == to ? from : std::nullopt;
}

FenceMesh derive_corner_fence(FenceKind kind, const CornerLine& corner) {
  return build(stations_of(corner.points, corner.plot_z, 1.0), kind, 0);
}

} // namespace city::roadside
