#include "city/road/run_shape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace city::road {
namespace {

constexpr double kLeastPieceM = 0.001;

double between(double a, double b, double t) { return a + (b - a) * t; }
Vec2d between(Vec2d a, Vec2d b, double t) { return {between(a.x, b.x, t), between(a.y, b.y, t)}; }
Vec3d between(const Vec3d& a, const Vec3d& b, double t) {
  return {between(a.x, b.x, t), between(a.y, b.y, t), between(a.z, b.z, t)};
}
Vec2d plus(Vec2d a, Vec2d b, double times = 1.0) { return {a.x + b.x * times, a.y + b.y * times}; }
double length_of(Vec2d value) { return std::hypot(value.x, value.y); }

// The profile at one row, its corners across and up from the first.
struct Row {
  Vec3d origin{};
  // Unit and level, the way the contour of the shape runs.
  Vec2d across{};
  std::vector<Vec2d> corners{};
  // How much of its rounding each corner has room for.
  std::vector<double> room{};
  std::vector<double> contour_m{};
  double along_m = 0.0;
};

struct Vertex {
  Vec3d at{};
  Vec3d normal{};
  Vec2d uv{};
};

Vertex between(const Vertex& a, const Vertex& b, double t) {
  return {between(a.at, b.at, t), between(a.normal, b.normal, t), between(a.uv, b.uv, t)};
}

struct Contour {
  std::vector<Vec2d> corners{};
  std::vector<double> contour_m{};
  // Of each face, how far from its ends the rounding reaches.
  std::vector<double> margin_m{};
};

Contour contour_of(const RunShape& shape) {
  Contour contour{};
  for (const ProfilePoint& point : shape.contour) {
    contour.corners.push_back({point.lateral_m - shape.contour.front().lateral_m,
                               point.height_m - shape.contour.front().height_m});
    if (contour.corners.size() == 1) {
      contour.contour_m.push_back(0.0);
      continue;
    }
    const std::size_t index = contour.corners.size() - 1;
    const double face_m = length_of(plus(contour.corners[index], contour.corners[index - 1], -1.0));
    contour.contour_m.push_back(contour.contour_m.back() + face_m);
    contour.margin_m.push_back(std::min(shape.rounding_m, face_m * 0.5));
  }
  return contour;
}

std::vector<Row> rows_of(const ProfileRun& run, const Contour& contour, bool mirrored) {
  const std::size_t width = run.points_per_row;
  const std::size_t row_count = run.along_m.size();
  const auto point = [&](std::size_t row, std::size_t index) -> const Vec3d& {
    return run.points[row * width + (mirrored ? width - 1 - index : index)];
  };
  std::vector<Row> rows{};
  for (std::size_t row = 0; row < row_count; ++row) {
    if (!rows.empty() && run.along_m[row] - rows.back().along_m <= 1e-9) continue;
    Row place_row{point(row, 0), {}, {}, std::vector<double>(width, 1.0), {0.0}, run.along_m[row]};
    const Vec3d& end = point(row, width - 1);
    place_row.across = {end.x - place_row.origin.x, end.y - place_row.origin.y};
    if (length_of(place_row.across) <= 1e-6) {
      const Vec3d& before = point(row == 0 ? 0 : row - 1, 0);
      const Vec3d& after = point(std::min(row + 1, row_count - 1), 0);
      const double sign = mirrored ? -1.0 : 1.0;
      place_row.across = {(before.y - after.y) * sign, (after.x - before.x) * sign};
    }
    const double length = length_of(place_row.across);
    if (length <= 1e-9) return {};
    place_row.across = {place_row.across.x / length, place_row.across.y / length};
    for (std::size_t index = 0; index < width; ++index) {
      const Vec3d& at = point(row, index);
      place_row.corners.push_back({(at.x - place_row.origin.x) * place_row.across.x +
                                     (at.y - place_row.origin.y) * place_row.across.y,
                                 at.z - place_row.origin.z});
      if (index == 0) continue;
      const double face_m = length_of(plus(place_row.corners[index], place_row.corners[index - 1], -1.0));
      place_row.contour_m.push_back(place_row.contour_m.back() + face_m);
      const double wanted_m = contour.margin_m[index - 1] * 2.0;
      const double room = wanted_m > face_m ? face_m / wanted_m : 1.0;
      place_row.room[index - 1] = std::min(place_row.room[index - 1], room);
      place_row.room[index] = std::min(place_row.room[index], room);
    }
    rows.push_back(std::move(place_row));
  }
  if (rows.size() < 2) return {};
  return rows;
}

double misfit(const std::vector<Row>& rows, const Contour& contour) {
  double sum = 0.0;
  for (const Row& place_row : rows) {
    for (std::size_t index = 0; index < contour.corners.size(); ++index)
      sum += length_of(plus(place_row.corners[index], contour.corners[index], -1.0));
  }
  return sum;
}

// Where a vertex sits on the contour: with one corner, or on the straight
// between two.
struct Seat {
  std::size_t face = 0;
  double toward_next = 0.0;
  Vec2d from_corner{};
  Vec2d from_next{};
};

Seat seat_of(const Vec3d& at, const RunShape& shape, const Contour& contour) {
  const Vec2d place{at.y - shape.contour.front().lateral_m, at.z - shape.contour.front().height_m};
  Seat seat{};
  double least_off_m = -1.0;
  for (std::size_t face = 0; face + 1 < contour.corners.size(); ++face) {
    const Vec2d a = contour.corners[face];
    const Vec2d run = plus(contour.corners[face + 1], a, -1.0);
    const double face_m = length_of(run);
    if (face_m <= 1e-9) continue;
    const Vec2d ahead{run.x / face_m, run.y / face_m};
    const Vec2d to = plus(place, a, -1.0);
    const double along_m = std::clamp(to.x * ahead.x + to.y * ahead.y, 0.0, face_m);
    const double off_m = length_of(plus(to, ahead, -along_m));
    if (least_off_m >= 0.0 && off_m >= least_off_m) continue;
    least_off_m = off_m;
    const double margin_m = contour.margin_m[face];
    const double straight_m = face_m - margin_m * 2.0;
    seat.face = face;
    if (along_m <= margin_m) {
      seat.toward_next = 0.0;
      seat.from_corner = to;
    } else if (along_m >= face_m - margin_m) {
      seat.toward_next = 1.0;
      seat.from_next = plus(place, contour.corners[face + 1], -1.0);
    } else {
      seat.toward_next = (along_m - margin_m) / straight_m;
      const Vec2d off = plus(to, ahead, -along_m);
      seat.from_corner = plus(off, ahead, margin_m);
      seat.from_next = plus(off, ahead, -margin_m);
    }
  }
  return seat;
}

struct Placed {
  Vec3d at{};
  double contour_m = 0.0;
};

Placed place(const Row& place_row, const Contour& contour, const Seat& seat) {
  const std::size_t next = seat.face + 1;
  const Vec2d place = between(plus(place_row.corners[seat.face], seat.from_corner, place_row.room[seat.face]),
                              plus(place_row.corners[next], seat.from_next, place_row.room[next]), seat.toward_next);
  const double shift_m = between(place_row.contour_m[seat.face] - contour.contour_m[seat.face],
                                 place_row.contour_m[next] - contour.contour_m[next], seat.toward_next);
  return {{place_row.origin.x + place_row.across.x * place.x, place_row.origin.y + place_row.across.y * place.x,
           place_row.origin.z + place.y},
          shift_m};
}

// What of the triangle lies between the two places along the shape.
std::vector<Vertex> slice(std::vector<Vertex> kept, double from_x, double to_x) {
  for (const auto& [limit, sign] : {std::pair{from_x, 1.0}, {to_x, -1.0}}) {
    std::vector<Vertex> inside{};
    for (std::size_t index = 0; index < kept.size(); ++index) {
      const Vertex& a = kept[index];
      const Vertex& b = kept[(index + 1) % kept.size()];
      const double a_in = (a.at.x - limit) * sign;
      const double b_in = (b.at.x - limit) * sign;
      if (a_in >= 0.0) inside.push_back(a);
      if ((a_in > 0.0 && b_in < 0.0) || (a_in < 0.0 && b_in > 0.0)) {
        inside.push_back(between(a, b, a_in / (a_in - b_in)));
        inside.back().at.x = limit;
      }
    }
    kept = std::move(inside);
  }
  return kept;
}

} // namespace

bool IsRunShape(const RunShape& shape) {
  const std::size_t count = shape.vertices.size();
  return std::isfinite(shape.length_m) && shape.length_m >= 0.1 && shape.rounding_m >= 0.0 &&
         std::isfinite(shape.rounding_m) && shape.contour.size() >= 2 && count >= 3 &&
         shape.normals.size() == count && shape.uv0.size() == count && shape.indices.size() >= 3 &&
         shape.indices.size() % 3 == 0 &&
         std::ranges::all_of(shape.indices, [count](std::uint32_t index) { return index < count; }) &&
         std::ranges::all_of(shape.vertices, [&shape](const Vec3d& at) {
           return std::isfinite(at.y) && std::isfinite(at.z) && at.x >= -1e-6 &&
                  at.x <= shape.length_m + 1e-6;
         });
}

bool LayAlong(const ProfileRun& run, const RunShape& shape, Mesh& mesh) {
  if (!IsRunShape(shape) || run.points_per_row != shape.contour.size() ||
      run.points.size() != run.points_per_row * run.along_m.size())
    return false;
  const Contour contour = contour_of(shape);
  std::vector<Row> rows = rows_of(run, contour, false);
  std::vector<Row> reversed = rows_of(run, contour, true);
  if (rows.empty() || reversed.empty()) return false;
  const bool mirrored = misfit(reversed, contour) < misfit(rows, contour);
  if (mirrored) rows = std::move(reversed);

  const auto triangle = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    if (mirrored) std::swap(b, c);
    mesh.indices.insert(mesh.indices.end(), {a, b, c});
  };
  const auto add = [&](const Vertex& vertex, const Row& a, const Row& b, double from_m) {
    const Seat seat = seat_of(vertex.at, shape, contour);
    const Placed before = place(a, contour, seat);
    const Placed after = place(b, contour, seat);
    const double t = std::clamp((from_m + vertex.at.x - a.along_m) / (b.along_m - a.along_m), 0.0, 1.0);
    const Vec2d run_xy{after.at.x - before.at.x, after.at.y - before.at.y};
    const double level_m = length_of(run_xy);
    const double grade = level_m > 1e-9 ? (after.at.z - before.at.z) / level_m : 0.0;
    Vec2d across = between(a.across, b.across, t);
    const double width = length_of(across);
    across = {across.x / width, across.y / width};
    const Vec2d ahead = mirrored ? Vec2d{-across.y, across.x} : Vec2d{across.y, -across.x};
    // The profile stands upright on a slope, so what faces up leans back with it.
    const double forward = vertex.normal.x - vertex.normal.z * grade;
    const Vec3d normal{ahead.x * forward + across.x * vertex.normal.y,
                       ahead.y * forward + across.y * vertex.normal.y, vertex.normal.z};
    const double normal_m = std::hypot(normal.x, normal.y, normal.z);
    mesh.vertices.push_back(between(before.at, after.at, t));
    mesh.normals.push_back(normal_m > 1e-9 ? Vec3d{normal.x / normal_m, normal.y / normal_m, normal.z / normal_m}
                                           : Vec3d{0.0, 0.0, 1.0});
    mesh.uv0.push_back({vertex.uv.x + from_m, vertex.uv.y + between(before.contour_m, after.contour_m, t)});
  };
  const auto vertex_at = [&shape](std::uint32_t index) {
    return Vertex{shape.vertices[index], shape.normals[index], shape.uv0[index]};
  };

  const double end_m = rows.back().along_m;
  std::size_t here = 0;
  for (double from_m = rows.front().along_m; end_m - from_m > kLeastPieceM; from_m += shape.length_m) {
    const double until_m = std::min(from_m + shape.length_m, end_m);
    while (here + 2 < rows.size() && rows[here + 1].along_m <= from_m) ++here;
    for (std::size_t index = here; index + 1 < rows.size() && rows[index].along_m < until_m; ++index) {
      const Row& a = rows[index];
      const Row& b = rows[index + 1];
      const double low_x = std::max(0.0, a.along_m - from_m);
      const double high_x = std::min(shape.length_m, b.along_m - from_m);
      if (low_x <= 0.0 && high_x >= shape.length_m - 1e-9) {
        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        for (std::uint32_t vertex = 0; vertex < shape.vertices.size(); ++vertex) add(vertex_at(vertex), a, b, from_m);
        for (std::size_t first = 0; first < shape.indices.size(); first += 3)
          triangle(base + shape.indices[first], base + shape.indices[first + 1], base + shape.indices[first + 2]);
        continue;
      }
      for (std::size_t first = 0; first < shape.indices.size(); first += 3) {
        const std::vector<Vertex> kept =
            slice({vertex_at(shape.indices[first]), vertex_at(shape.indices[first + 1]),
                   vertex_at(shape.indices[first + 2])},
                  low_x, high_x);
        if (kept.size() < 3) continue;
        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        for (const Vertex& vertex : kept) add(vertex, a, b, from_m);
        for (std::uint32_t corner = 1; corner + 1 < kept.size(); ++corner)
          triangle(base, base + corner, base + corner + 1);
      }
    }
  }
  return true;
}

} // namespace city::road
