#include "city/road/run_shape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <tuple>
#include <utility>

namespace city::road {
namespace {

constexpr double kLeastPieceM = 0.001;
// Less than this between two rows is a curve; more is a corner that was cut square.
constexpr double kFoldRad = 0.6;
// How far the piece of a corner goes on past the fold, and the least there is
// room to call a block beside it.
constexpr double kCornerArmM = 0.15;
constexpr double kLeastBlockM = 0.3;
constexpr double kIntoSiteM = 3.0;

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
  // How much wider the profile is here than square to the road.
  double stretch = 1.0;
  bool folds = false;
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
  const auto off = [&](Vec2d from, std::size_t corner) {
    return Vec2d{from.x * place_row.stretch * place_row.room[corner], from.y * place_row.room[corner]};
  };
  const Vec2d place = between(plus(place_row.corners[seat.face], off(seat.from_corner, seat.face)),
                              plus(place_row.corners[next], off(seat.from_next, next)), seat.toward_next);
  const double shift_m = between(place_row.contour_m[seat.face] - contour.contour_m[seat.face],
                                 place_row.contour_m[next] - contour.contour_m[next], seat.toward_next);
  return {{place_row.origin.x + place_row.across.x * place.x, place_row.origin.y + place_row.across.y * place.x,
           place_row.origin.z + place.y},
          shift_m};
}

// From one row to the next. Where the road folds at either end its blocks stay
// square to it and are cut along the fold, so the rails differ in where they
// begin and end.
struct Leg {
  Vec2d ahead{};
  bool cut = false;
};

Vec2d middle_of(const Row& row) { return plus({row.origin.x, row.origin.y}, row.across, row.corners.back().x * 0.5); }

std::vector<Leg> legs_of(std::vector<Row>& rows) {
  std::vector<Leg> legs(rows.size() - 1);
  for (std::size_t index = 0; index < legs.size(); ++index) {
    const Vec2d ahead = plus(middle_of(rows[index + 1]), middle_of(rows[index]), -1.0);
    const double length = length_of(ahead);
    if (length > 1e-9) legs[index].ahead = {ahead.x / length, ahead.y / length};
  }
  for (std::size_t row = 1; row < legs.size(); ++row) {
    const Vec2d before = legs[row - 1].ahead;
    const Vec2d after = legs[row].ahead;
    if (before.x * after.x + before.y * after.y > std::cos(kFoldRad)) continue;
    legs[row - 1].cut = legs[row].cut = true;
    rows[row].folds = true;
    const double square = std::abs(rows[row].across.x * before.y - rows[row].across.y * before.x);
    if (square > 0.1) rows[row].stretch = 1.0 / square;
    rows[row].contour_m = rows[row - 1].contour_m;
  }
  return legs;
}

double along_at(const Leg& leg, const Row& row, const Vec3d& at) {
  if (!leg.cut) return row.along_m;
  const Vec2d from = plus({at.x, at.y}, middle_of(row), -1.0);
  return row.along_m + from.x * leg.ahead.x + from.y * leg.ahead.y;
}

// How far along the leg the first and the last corner of the row lie.
std::pair<double, double> reach_of(const Leg& leg, const Row& row) {
  double least_m = row.along_m;
  double most_m = row.along_m;
  for (const Vec2d& corner : row.corners) {
    const double at_m = along_at(leg, row, {row.origin.x + row.across.x * corner.x,
                                            row.origin.y + row.across.y * corner.x, 0.0});
    least_m = std::min(least_m, at_m);
    most_m = std::max(most_m, at_m);
  }
  return {least_m, most_m};
}

// By leg, the length its blocks are fitted into.
std::vector<LaidLength> lengths_of(const std::vector<Row>& rows, const std::vector<Leg>& legs) {
  std::vector<LaidLength> lengths(legs.size());
  for (std::size_t first = 0; first < legs.size();) {
    std::size_t last = first + 1;
    while (last < legs.size() && !rows[last].folds) ++last;
    const Row& begins = rows[first];
    const Row& ends = rows[last];
    LaidLength length{begins.along_m, ends.along_m};
    if (begins.folds) length.from_m = reach_of(legs[first], begins).second + kCornerArmM;
    if (ends.folds) length.to_m = reach_of(legs[last - 1], ends).first - kCornerArmM;
    if (length.to_m - length.from_m < kLeastBlockM && (begins.folds || ends.folds))
      length.from_m = length.to_m = !begins.folds ? begins.along_m
                                    : !ends.folds ? ends.along_m
                                                  : (begins.along_m + ends.along_m) * 0.5;
    length.start = plus({begins.origin.x, begins.origin.y}, begins.across, -kIntoSiteM);
    length.end = plus({ends.origin.x, ends.origin.y}, ends.across, -kIntoSiteM);
    std::fill(lengths.begin() + static_cast<std::ptrdiff_t>(first), lengths.begin() + static_cast<std::ptrdiff_t>(last), length);
    first = last;
  }
  return lengths;
}

// The face of the contour that stands up the most.
std::size_t upright_face(const Contour& contour) {
  std::size_t found = 0;
  double most = -1.0;
  for (std::size_t face = 0; face + 1 < contour.corners.size(); ++face) {
    const Vec2d run = plus(contour.corners[face + 1], contour.corners[face], -1.0);
    const double steep = std::abs(run.y) / std::max(1e-9, length_of(run));
    if (steep <= most) continue;
    most = steep;
    found = face;
  }
  return found;
}

// What of a face is left where `inside` is not negative.
template <typename Inside>
std::vector<Vertex> slice(const std::vector<Vertex>& kept, const Inside& inside) {
  std::vector<Vertex> left{};
  for (std::size_t index = 0; index < kept.size(); ++index) {
    const Vertex& a = kept[index];
    const Vertex& b = kept[(index + 1) % kept.size()];
    const double a_in = inside(a);
    const double b_in = inside(b);
    if (a_in >= 0.0) left.push_back(a);
    if ((a_in > 0.0 && b_in < 0.0) || (a_in < 0.0 && b_in > 0.0)) left.push_back(between(a, b, a_in / (a_in - b_in)));
  }
  return left;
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
  const std::vector<Leg> legs = legs_of(rows);
  const std::vector<LaidLength> lengths = lengths_of(rows, legs);
  const std::size_t upright = upright_face(contour);

  const auto triangle = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    if (mirrored) std::swap(b, c);
    mesh.indices.insert(mesh.indices.end(), {a, b, c});
  };
  const auto add = [&](const Vertex& vertex, const Seat& seat, const Leg& leg, const Row& a, const Row& b, double from_m) {
    const Placed before = place(a, contour, seat);
    const Placed after = place(b, contour, seat);
    const double begin_m = along_at(leg, a, before.at);
    const double t = std::clamp((from_m + vertex.at.x - begin_m) /
                                    std::max(1e-9, along_at(leg, b, after.at) - begin_m), 0.0, 1.0);
    const Vec2d run_xy{after.at.x - before.at.x, after.at.y - before.at.y};
    const double level_m = length_of(run_xy);
    const double grade = level_m > 1e-9 ? (after.at.z - before.at.z) / level_m : 0.0;
    Vec2d across = between(a.across, b.across, t);
    if (leg.cut) across = mirrored ? Vec2d{leg.ahead.y, -leg.ahead.x} : Vec2d{-leg.ahead.y, leg.ahead.x};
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
    LaidLength length = lengths[static_cast<std::size_t>(&leg - legs.data())];
    length.edge_m = between(a.contour_m[upright], b.contour_m[upright], t);
    length.foot_m = between(a.contour_m[upright + 1], b.contour_m[upright + 1], t);
    mesh.laid.push_back(length);
  };
  const auto vertex_at = [&shape](std::uint32_t index) {
    return Vertex{shape.vertices[index], shape.normals[index], shape.uv0[index]};
  };

  // A road lays hundreds of whole blocks, and all of them sit alike.
  std::vector<Seat> seats{};
  seats.reserve(shape.vertices.size());
  for (const Vec3d& at : shape.vertices) seats.push_back(seat_of(at, shape, contour));

  const double start_m = rows.front().along_m;
  const double end_m = rows.back().along_m;
  for (std::size_t index = 0; index < legs.size(); ++index) {
    const Leg& leg = legs[index];
    const Row& a = rows[index];
    const Row& b = rows[index + 1];
    // Where the first rail begins and ends, and where the last does.
    double low_m = a.along_m;
    double begun_m = a.along_m;
    double ending_m = b.along_m;
    double high_m = b.along_m;
    if (leg.cut) {
      std::tie(low_m, begun_m) = reach_of(leg, a);
      std::tie(ending_m, high_m) = reach_of(leg, b);
    }
    const auto first_block = static_cast<long long>(std::floor((low_m - start_m) / shape.length_m + 1e-9));
    for (long long block = first_block;; ++block) {
      const double from_m = start_m + static_cast<double>(block) * shape.length_m;
      if (from_m >= high_m || (from_m > start_m && end_m - from_m <= kLeastPieceM && high_m <= end_m)) break;
      if (from_m >= begun_m - 1e-9 && from_m + shape.length_m <= ending_m + 1e-9) {
        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        for (std::uint32_t vertex = 0; vertex < shape.vertices.size(); ++vertex)
          add(vertex_at(vertex), seats[vertex], leg, a, b, from_m);
        for (std::size_t first = 0; first < shape.indices.size(); first += 3)
          triangle(base + shape.indices[first], base + shape.indices[first + 1], base + shape.indices[first + 2]);
        continue;
      }
      const auto beyond = [&](const Vertex& vertex, const Row& row) {
        return from_m + vertex.at.x - along_at(leg, row, leg.cut ? place(row, contour, seat_of(vertex.at, shape, contour)).at : Vec3d{});
      };
      for (std::size_t first = 0; first < shape.indices.size(); first += 3) {
        // Most of a bend is laid in parts of blocks, and few of their triangles are cut.
        const std::array<std::uint32_t, 3> whole{shape.indices[first], shape.indices[first + 1], shape.indices[first + 2]};
        std::array<double, 3> since{};
        std::array<double, 3> left{};
        for (std::size_t corner = 0; corner < 3; ++corner) {
          const Vertex vertex = vertex_at(whole[corner]);
          since[corner] = beyond(vertex, a);
          left[corner] = -beyond(vertex, b);
        }
        const auto outside = [](double m) { return m < 0.0; };
        if (std::ranges::all_of(since, outside) || std::ranges::all_of(left, outside)) continue;
        if (std::ranges::none_of(since, outside) && std::ranges::none_of(left, outside)) {
          const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
          for (const std::uint32_t vertex : whole) add(vertex_at(vertex), seats[vertex], leg, a, b, from_m);
          triangle(base, base + 1, base + 2);
          continue;
        }
        std::vector<Vertex> kept{vertex_at(shape.indices[first]), vertex_at(shape.indices[first + 1]),
                                 vertex_at(shape.indices[first + 2])};
        kept = slice(kept, [&](const Vertex& vertex) { return beyond(vertex, a); });
        kept = slice(kept, [&](const Vertex& vertex) { return -beyond(vertex, b); });
        if (kept.size() < 3) continue;
        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        for (const Vertex& vertex : kept) add(vertex, seat_of(vertex.at, shape, contour), leg, a, b, from_m);
        for (std::uint32_t corner = 1; corner + 1 < kept.size(); ++corner)
          triangle(base, base + corner, base + corner + 1);
      }
    }
  }
  return true;
}

} // namespace city::road
