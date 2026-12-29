#include "graded_ground.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::terrain {
namespace {

// Horizontal run for one metre of height, for slopes up to 5 m: the Hokuriku
// Regional Development Bureau road design manual, tables 3.3 and 3.6.
constexpr double kFillRun = 1.5;
constexpr double kCutRun = 1.2;
// Chosen by eye: a slope wider than this becomes a wall, but runs of either
// shorter than the second give way to what surrounds them.
constexpr double kWidestSlopeM = 4.0;
constexpr double kShortestRunM = 4.0;
constexpr double kEdgeM = 1.0;
// How far a graded edge is felt; a little past the widest slope, because short
// stretches are graded even where they are wider.
constexpr double kReachM = 6.0;
constexpr double kLookM = 0.5;

using Vec = std::pair<double, double>;

struct Closest {
  double t = 0.0;
  double square_m2 = 0.0;
};

Closest closest_on(const Edge& edge, double x, double y) {
  const double dx = edge.b.x - edge.a.x;
  const double dy = edge.b.y - edge.a.y;
  const double t = std::clamp(((x - edge.a.x) * dx + (y - edge.a.y) * dy) /
                                  (dx * dx + dy * dy),
                              0.0, 1.0);
  const double off_x = x - edge.a.x - dx * t;
  const double off_y = y - edge.a.y - dy * t;
  return {t, off_x * off_x + off_y * off_y};
}

Point between(const Point& a, const Point& b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}

// Whether a slope from the edge meets the ground within its allowed width.
bool slope_fits(const HeightField& field, const Point& at, Vec out) {
  const std::optional<double> here = field.HeightAt(at.x, at.y);
  if (!here.has_value()) return true;
  const bool cut = *here > at.z;
  for (double run = 0.0; run <= kWidestSlopeM; run += kLookM) {
    const std::optional<double> ground =
        field.HeightAt(at.x + out.first * run, at.y + out.second * run);
    if (!ground.has_value()) return true;
    if (cut ? at.z + run / kCutRun >= *ground : at.z - run / kFillRun <= *ground)
      return true;
  }
  return false;
}

std::vector<Edge> split_rim(const std::vector<Point>& rim) {
  std::vector<Point> points{};
  for (const Point& point : rim) {
    if (points.empty() ||
        std::hypot(point.x - points.back().x, point.y - points.back().y) > 1e-4)
      points.push_back(point);
  }
  if (points.size() < 2) return {};
  std::vector<Vec> normals{};
  for (std::size_t index = 0; index + 1 < points.size(); ++index) {
    const double dx = points[index + 1].x - points[index].x;
    const double dy = points[index + 1].y - points[index].y;
    const double length = std::hypot(dx, dy);
    normals.push_back({dy / length, -dx / length});
  }
  const auto corner = [&normals](std::size_t index) {
    const Vec before = normals[index == 0 ? 0 : index - 1];
    const Vec after = normals[std::min(index, normals.size() - 1)];
    const Vec sum{before.first + after.first, before.second + after.second};
    // Mitred, but never past twice the width at a sharp corner.
    const double scale =
        2.0 / std::max(1.0, sum.first * sum.first + sum.second * sum.second);
    return Vec{sum.first * scale, sum.second * scale};
  };
  std::vector<Edge> edges{};
  for (std::size_t index = 0; index + 1 < points.size(); ++index) {
    const Point& a = points[index];
    const Point& b = points[index + 1];
    const Vec out_a = corner(index);
    const Vec out_b = corner(index + 1);
    const int parts = std::max(
        1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / kEdgeM)));
    const auto out_at = [&](double t) {
      return Vec{out_a.first + (out_b.first - out_a.first) * t,
                 out_a.second + (out_b.second - out_a.second) * t};
    };
    for (int part = 0; part < parts; ++part) {
      const double from = static_cast<double>(part) / parts;
      const double to = static_cast<double>(part + 1) / parts;
      edges.push_back({between(a, b, from), between(a, b, to), out_at(from),
                       out_at(to)});
    }
  }
  return edges;
}

void drop_short_runs(std::vector<Edge>& edges, bool held) {
  std::size_t begin = 0;
  while (begin < edges.size()) {
    std::size_t end = begin;
    double length = 0.0;
    while (end < edges.size() && edges[end].held == edges[begin].held) {
      length += std::hypot(edges[end].b.x - edges[end].a.x,
                           edges[end].b.y - edges[end].a.y);
      ++end;
    }
    if (edges[begin].held == held && length < kShortestRunM && begin > 0 &&
        end < edges.size()) {
      for (std::size_t index = begin; index < end; ++index)
        edges[index].held = !held;
    }
    begin = end;
  }
}

} // namespace

double side_of(const Vec& a, const Vec& b, double x, double y) {
  return (b.first - a.first) * (y - a.second) -
         (b.second - a.second) * (x - a.first);
}

Bounds reach_of(const Footprint& footprint) {
  constexpr double kFar = std::numeric_limits<double>::infinity();
  Bounds bounds{kFar, kFar, -kFar, -kFar};
  const auto include = [&bounds](double x, double y) {
    bounds = {std::min(bounds.min_x, x - kReachM), std::min(bounds.min_y, y - kReachM),
              std::max(bounds.max_x, x + kReachM), std::max(bounds.max_y, y + kReachM)};
  };
  for (const Outline& piece : footprint.pieces)
    for (const auto& [x, y] : piece) include(x, y);
  for (const auto& rim : footprint.rims)
    for (const Point& point : rim) include(point.x, point.y);
  for (const auto& ceiling : footprint.ceilings)
    for (const Point& point : ceiling) include(point.x, point.y);
  return bounds;
}

Bounds bounds_of(TileKey key) {
  constexpr double kTileM = kCellM * kTileCells;
  return {key.first * kTileM, key.second * kTileM, (key.first + 1) * kTileM,
          (key.second + 1) * kTileM};
}

bool overlap(const Bounds& a, const Bounds& b) {
  return a.min_x <= b.max_x && b.min_x <= a.max_x && a.min_y <= b.max_y &&
         b.min_y <= a.max_y;
}

GradedFootprint grade_footprint(const HeightField& field,
                                std::shared_ptr<const Footprint> footprint) {
  GradedFootprint graded{std::move(footprint), {}};
  for (const auto& rim : graded.footprint->rims) {
    std::vector<Edge> edges = split_rim(rim);
    if (edges.empty()) continue;
    for (Edge& edge : edges) {
      edge.held = !slope_fits(field, between(edge.a, edge.b, 0.5),
                              {0.5 * (edge.out_a.first + edge.out_b.first),
                               0.5 * (edge.out_a.second + edge.out_b.second)});
    }
    if (graded.footprint->walled) {
      for (Edge& edge : edges) edge.held = true;
    }
    drop_short_runs(edges, false);
    drop_short_runs(edges, true);
    graded.rims.push_back(std::move(edges));
  }
  return graded;
}

std::optional<double> wall_top_at(const HeightField& field,
                                  const GradedFootprint& graded,
                                  const Point& on_rim) {
  constexpr double kOnRimM = 0.05;
  const std::optional<double> ground = field.HeightAt(on_rim.x, on_rim.y);
  if (!ground.has_value()) return std::nullopt;
  double nearest_m2 = kOnRimM * kOnRimM;
  bool held = false;
  // The ground comes down to where the wall ends.
  double height = *ground;
  for (const std::vector<Edge>& rim : graded.rims) {
    for (const Edge& edge : rim) {
      const Closest closest = closest_on(edge, on_rim.x, on_rim.y);
      if (closest.square_m2 < nearest_m2) {
        nearest_m2 = closest.square_m2;
        held = edge.held;
      }
      if (!edge.held && closest.square_m2 < kReachM * kReachM)
        height = std::min(height, between(edge.a, edge.b, closest.t).z +
                                      std::sqrt(closest.square_m2) / kCutRun);
    }
  }
  if (!held || height - on_rim.z < kLeastWallM) return std::nullopt;
  return height + kWallAboveGroundM;
}

GradedGround::GradedGround(
    const HeightField& field, TileKey key,
    const std::vector<std::shared_ptr<const GradedFootprint>>& footprints)
    : field_(field), origin_x_(bounds_of(key).min_x),
      origin_y_(bounds_of(key).min_y),
      nodes_(static_cast<std::size_t>(kNodes) * kNodes) {
  for (int row = -1; row < kCorners - 1; ++row) {
    for (int column = -1; column < kCorners - 1; ++column) {
      corners_[static_cast<std::size_t>(row + 1) * kCorners + column + 1] =
          field.corner(key.first * kTileCells + column,
                       key.second * kTileCells + row);
    }
  }
  const auto file = [this](Bounds bounds, double reach, auto add) {
    const auto cell = [reach](double at, double origin, double sign) {
      const double index = std::floor((at + sign * reach - origin) / kCellM) + 1.0;
      return static_cast<int>(std::clamp(index, -1.0, static_cast<double>(kSide)));
    };
    for (int row = std::max(0, cell(bounds.min_y, origin_y_, -1.0));
         row <= std::min(kSide - 1, cell(bounds.max_y, origin_y_, 1.0)); ++row) {
      for (int column = std::max(0, cell(bounds.min_x, origin_x_, -1.0));
           column <= std::min(kSide - 1, cell(bounds.max_x, origin_x_, 1.0));
           ++column)
        add(near_[static_cast<std::size_t>(row) * kSide + column]);
    }
  };
  for (const auto& graded : footprints) {
    for (const auto& rim : graded->rims) {
      for (const Edge& edge : rim) {
        file({std::min(edge.a.x, edge.b.x), std::min(edge.a.y, edge.b.y),
              std::max(edge.a.x, edge.b.x), std::max(edge.a.y, edge.b.y)},
             kReachM, [&edge](Near& near) { near.edges.push_back(&edge); });
      }
    }
    for (const Outline& piece : graded->footprint->pieces) {
      Bounds bounds{piece.front().first, piece.front().second,
                    piece.front().first, piece.front().second};
      for (const auto& [x, y] : piece) {
        bounds = {std::min(bounds.min_x, x), std::min(bounds.min_y, y),
                  std::max(bounds.max_x, x), std::max(bounds.max_y, y)};
      }
      file(bounds, 0.0, [&piece](Near& near) { near.pieces.push_back(&piece); });
    }
    for (const auto& ceiling : graded->footprint->ceilings) {
      const auto [left, right] = std::ranges::minmax(ceiling, {}, &Point::x);
      const auto [low, high] = std::ranges::minmax(ceiling, {}, &Point::y);
      file({left.x, low.y, right.x, high.y}, 0.0,
           [&ceiling](Near& near) { near.ceilings.push_back(&ceiling); });
    }
  }
}

const GradedGround::Near& GradedGround::near(double x, double y) const {
  const auto cell = [](double at, double origin) {
    return std::clamp(static_cast<int>(std::floor((at - origin) / kCellM)) + 1,
                      0, kSide - 1);
  };
  return near_[static_cast<std::size_t>(cell(y, origin_y_)) * kSide +
               cell(x, origin_x_)];
}

const std::vector<const Outline*>&
GradedGround::pieces_near(int cell_column, int cell_row) const {
  return near_[static_cast<std::size_t>(cell_row + 1) * kSide + cell_column + 1]
      .pieces;
}

bool GradedGround::covered(double x, double y) const {
  return std::any_of(
      near(x, y).pieces.begin(), near(x, y).pieces.end(),
      [x, y](const Outline* piece) {
        for (std::size_t index = 0; index < piece->size(); ++index) {
          if (side_of((*piece)[index], (*piece)[(index + 1) % piece->size()], x,
                      y) < 0.0)
            return false;
        }
        return true;
      });
}

double GradedGround::ceiling(double x, double y) const {
  double lowest = std::numeric_limits<double>::infinity();
  for (const std::array<Point, 3>* triangle : near(x, y).ceilings) {
    const auto& [a, b, c] = *triangle;
    const double from_a = side_of({b.x, b.y}, {c.x, c.y}, x, y);
    const double from_b = side_of({c.x, c.y}, {a.x, a.y}, x, y);
    const double from_c = side_of({a.x, a.y}, {b.x, b.y}, x, y);
    const double all = from_a + from_b + from_c;
    if (from_a < 0.0 || from_b < 0.0 || from_c < 0.0 || all <= 0.0) continue;
    lowest = std::min(lowest, (a.z * from_a + b.z * from_b + c.z * from_c) / all);
  }
  return lowest;
}

double GradedGround::natural(double x, double y) const {
  const double right = (x - origin_x_) / kCellM;
  const double up = (y - origin_y_) / kCellM;
  const int column = std::clamp(static_cast<int>(std::floor(right)), -1, kSide - 2);
  const int row = std::clamp(static_cast<int>(std::floor(up)), -1, kSide - 2);
  const double u = right - column;
  const double v = up - row;
  const double low = corner(column, row);
  const double high = corner(column + 1, row + 1);
  if (u >= v) {
    const double side = corner(column + 1, row);
    return low + (side - low) * u + (high - side) * v;
  }
  const double side = corner(column, row + 1);
  return low + (high - side) * u + (side - low) * v;
}

// Undecided ground stays level, so nothing may bend its border.
bool GradedGround::decided_around(int column, int row) const {
  constexpr int kLast = kTileCells * kFineSteps;
  if (column > 0 && column < kLast && row > 0 && row < kLast) return true;
  constexpr double kNudgeM = 1e-3;
  const double x = origin_x_ + column * kFineM;
  const double y = origin_y_ + row * kFineM;
  for (const double dx : {-kNudgeM, kNudgeM}) {
    for (const double dy : {-kNudgeM, kNudgeM}) {
      if (!field_.HeightAt(x + dx, y + dy).has_value()) return false;
    }
  }
  return true;
}

double GradedGround::finished_outside(double x, double y) const {
  double highest = std::numeric_limits<double>::infinity();
  double lowest = -highest;
  for (const Edge* edge : near(x, y).edges) {
    if (edge->held) continue;
    const Closest closest = closest_on(*edge, x, y);
    if (closest.square_m2 >= kReachM * kReachM) continue;
    const Point at = between(edge->a, edge->b, closest.t);
    if ((x - at.x) * (edge->b.y - edge->a.y) -
            (y - at.y) * (edge->b.x - edge->a.x) <
        -1e-9)
      continue;
    const double distance_m = std::sqrt(closest.square_m2);
    highest = std::min(highest, at.z + distance_m / kCutRun);
    lowest = std::max(lowest, at.z - distance_m / kFillRun);
  }
  // Between two roads that leave no room for both slopes the lower one wins,
  // and a wall carries the upper one.
  return std::min(std::max(natural(x, y), lowest), highest);
}

double GradedGround::finished(double x, double y) const {
  if (!covered(x, y)) return finished_outside(x, y);
  Point rim{};
  constexpr double kFarthestM2 = kCellM * kCellM;
  double nearest_m2 = kFarthestM2;
  for (const Edge* edge : near(x, y).edges) {
    const Closest found = closest_on(*edge, x, y);
    if (found.square_m2 >= nearest_m2) continue;
    nearest_m2 = found.square_m2;
    rim = between(edge->a, edge->b, found.t);
  }
  if (nearest_m2 >= kFarthestM2) return natural(x, y);
  // Under the road the ground outside carries on as it leaves the rim, so that
  // a triangle across the rim passes through the right height there.
  return 2.0 * finished_outside(rim.x, rim.y) -
         finished_outside(2.0 * rim.x - x, 2.0 * rim.y - y);
}

double GradedGround::at(int column, int row) {
  Node& node = nodes_[static_cast<std::size_t>(row + kFineSteps) * kNodes +
                      static_cast<std::size_t>(column + kFineSteps)];
  if (!node.known) {
    const double x = origin_x_ + column * kFineM;
    const double y = origin_y_ + row * kFineM;
    const double as_it_is = natural(x, y);
    node.height = as_it_is;
    const Near& here = near(x, y);
    if ((!here.edges.empty() || !here.ceilings.empty()) && decided_around(column, row))
      node.height = std::min(finished(x, y), ceiling(x, y));
    node.changed = std::abs(node.height - as_it_is) > 1e-9;
    node.known = true;
  }
  return node.height;
}

bool GradedGround::changed(int column, int row) {
  (void)at(column, row);
  return nodes_[static_cast<std::size_t>(row + kFineSteps) * kNodes +
                static_cast<std::size_t>(column + kFineSteps)]
      .changed;
}

double GradedGround::on_triangle(double inside_x, double inside_y, double x,
                                 double y) {
  const auto cell = [](double at, double origin) {
    return std::clamp(static_cast<int>(std::floor((at - origin) / kFineM)), 0,
                      kTileCells * kFineSteps - 1);
  };
  const int column = cell(inside_x, origin_x_);
  const int row = cell(inside_y, origin_y_);
  const double u = (x - origin_x_) / kFineM - column;
  const double v = (y - origin_y_) / kFineM - row;
  const double low = at(column, row);
  const double high = at(column + 1, row + 1);
  if ((inside_x - origin_x_) / kFineM - column >=
      (inside_y - origin_y_) / kFineM - row) {
    const double right = at(column + 1, row);
    return low + (right - low) * u + (high - right) * v;
  }
  const double up = at(column, row + 1);
  return low + (high - up) * u + (up - low) * v;
}

} // namespace city::terrain
