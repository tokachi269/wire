#include "city/wire/stay_wires.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <optional>
#include <utility>

#include "city/wire/coord_utils.hpp"
#include "city/wire/core_view.hpp"
#include "outlines.hpp"

namespace city::wire {
namespace {

/** What a corner of about 40 degrees leaves over; a street that branches off leaves a third. */
constexpr double kMostUnheld = 0.35;
constexpr double kBelowWiresM = 0.3;
constexpr double kClearM = 0.2;
constexpr double kCellM = 8.0;
constexpr std::array kOutByHeight{0.5, 0.42, 0.34, 0.27};
constexpr int kTurns = 4;
constexpr double kTurnRad = 10.0 * std::numbers::pi / 180.0;
/** A pole this near to the edge of a street belongs to it. */
constexpr double kBesideStreetM = 1.5;
constexpr double kMostAsideRad = std::numbers::pi / 4.0;

struct Pull {
  double x = 0.0;
  double y = 0.0;
  int wires = 0;
  double lowest_m = std::numeric_limits<double>::infinity();
  double lowest_power_m = std::numeric_limits<double>::infinity();
};

std::map<ObjectId, Pull> pulls_of(const CoreView& view) {
  std::map<ObjectId, Pull> pulls{};
  for (const Span& span : view.spans().items()) {
    const Port* a = view.ports().find(span.port_a_id);
    const Port* b = view.ports().find(span.port_b_id);
    if (a == nullptr || b == nullptr) continue;
    const double length_m = flat_distance(a->world_position, b->world_position);
    if (length_m <= 0.0) continue;
    for (const auto& [here, there] : {std::pair{a, b}, std::pair{b, a}}) {
      if (here->owner_pole_id == kInvalidObjectId) continue;
      Pull& pull = pulls[here->owner_pole_id];
      pull.x += (there->world_position.x - here->world_position.x) / length_m;
      pull.y += (there->world_position.y - here->world_position.y) / length_m;
      ++pull.wires;
      pull.lowest_m = std::min(pull.lowest_m, here->world_position.z);
      if (here->category == ConnectionCategory::kLowVoltage)
        pull.lowest_power_m = std::min(pull.lowest_power_m, here->world_position.z);
    }
  }
  return pulls;
}

class Ground {
public:
  Ground(const std::vector<StayObstacle>& obstacles, const std::vector<std::vector<Vec3d>>& street_edges)
      : obstacles_(obstacles), edges_(street_edges) {
    for (std::size_t index = 0; index < edges_.size(); ++index)
      each_cell(edges_[index], [&](const Cell& cell) { edge_cells_[cell].push_back(index); });
    for (std::size_t index = 0; index < obstacles.size(); ++index)
      each_cell(obstacles[index].outline, [&](const Cell& cell) { cells_[cell].push_back(index); });
  }

  /** The edges of the streets that a pole stands beside. */
  std::vector<const std::vector<Vec3d>*> edges_beside(const Vec3d& pole) const {
    std::vector<const std::vector<Vec3d>*> beside{};
    const auto found = edge_cells_.find({static_cast<long long>(std::floor(pole.x / kCellM)),
                                         static_cast<long long>(std::floor(pole.y / kCellM))});
    if (found == edge_cells_.end()) return beside;
    for (const std::size_t index : found->second) {
      const std::vector<Vec3d>& line = edges_[index];
      double away_m = std::numeric_limits<double>::infinity();
      for (std::size_t at = 1; at < line.size(); ++at) away_m = std::min(away_m, to_segment(pole, line[at - 1], line[at]));
      if (away_m <= kBesideStreetM) beside.push_back(&line);
    }
    return beside;
  }

  bool lets(const Vec3d& top, const Vec3d& foot, bool along_street) const {
    bool clear = true;
    each_cell({top, foot}, [&](const Cell& cell) {
      const auto found = cells_.find(cell);
      if (!clear || found == cells_.end()) return;
      clear = std::ranges::none_of(found->second, [&](std::size_t index) {
        return !(along_street && obstacles_[index].street) && meets(obstacles_[index], top, foot);
      });
    });
    return clear;
  }

private:
  using Cell = std::pair<long long, long long>;

  template <class Visit>
  static void each_cell(const std::vector<Vec3d>& points, const Visit& visit) {
    if (points.empty()) return;
    const auto [left, right] = std::ranges::minmax(points, {}, &Vec3d::x);
    const auto [low, high] = std::ranges::minmax(points, {}, &Vec3d::y);
    const auto cell = [](double at) { return static_cast<long long>(std::floor(at / kCellM)); };
    for (long long x = cell(left.x - kBesideStreetM); x <= cell(right.x + kBesideStreetM); ++x)
      for (long long y = cell(low.y - kBesideStreetM); y <= cell(high.y + kBesideStreetM); ++y) visit(Cell{x, y});
  }

  static bool meets(const StayObstacle& obstacle, const Vec3d& top, const Vec3d& foot) {
    const double up = std::clamp((obstacle.over_m - foot.z) / (top.z - foot.z), 0.0, 1.0);
    const Vec3d low{std::lerp(foot.x, top.x, up), std::lerp(foot.y, top.y, up), 0.0};
    const std::vector<Vec3d>& ring = obstacle.outline;
    if (!obstacle.hollow) return to_outline(foot, low, ring) < kClearM;
    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++)
      if (to_outline(foot, low, {ring[j], ring[i], ring[j]}) < kClearM) return true;
    return false;
  }

  const std::vector<StayObstacle>& obstacles_;
  const std::vector<std::vector<Vec3d>>& edges_;
  std::map<Cell, std::vector<std::size_t>> cells_{};
  std::map<Cell, std::vector<std::size_t>> edge_cells_{};
};

/** As far along the edge as asked and as far from it as the pole stands, or nothing past its end. */
std::optional<Vec3d> beside_edge(const std::vector<Vec3d>& line, const Vec3d& pole, double along_m) {
  double nearest_m = std::numeric_limits<double>::infinity();
  double pole_at_m = 0.0;
  double aside_m = 0.0;
  double up_m = 0.0;
  double run_m = 0.0;
  for (std::size_t at = 1; at < line.size(); ++at) {
    const Vec3d& a = line[at - 1];
    const Vec3d& b = line[at];
    const double long_m = flat_distance(a, b);
    if (long_m <= 0.0) continue;
    if (const double away_m = to_segment(pole, a, b); away_m < nearest_m) {
      nearest_m = away_m;
      const Vec3d way = ScaleVec(b - a, 1.0 / long_m);
      const double on_m = std::clamp((pole.x - a.x) * way.x + (pole.y - a.y) * way.y, 0.0, long_m);
      pole_at_m = run_m + on_m;
      aside_m = (pole.y - a.y) * way.x - (pole.x - a.x) * way.y;
      up_m = pole.z - (a.z + way.z * on_m);
    }
    run_m += long_m;
  }
  double left_m = pole_at_m + along_m;
  if (left_m < 0.0 || left_m > run_m) return std::nullopt;
  for (std::size_t at = 1; at < line.size(); ++at) {
    const double long_m = flat_distance(line[at - 1], line[at]);
    if (long_m <= 0.0) continue;
    if (left_m <= long_m || at + 1 == line.size()) {
      const Vec3d way = ScaleVec(line[at] - line[at - 1], 1.0 / long_m);
      return line[at - 1] + ScaleVec(way, left_m) + Vec3d{-way.y * aside_m, way.x * aside_m, up_m};
    }
    left_m -= long_m;
  }
  return std::nullopt;
}

std::optional<StayWire> stay_of(const CoreView& view, const Pole& pole, const Pull& pull, const Ground& ground) {
  const Transformd& stands = pole.world_transform;
  const double hold_m = std::isfinite(pull.lowest_power_m) ? pull.lowest_power_m : pull.lowest_m;
  const double up_m = hold_m - kBelowWiresM - stands.position.z;
  if (up_m <= 0.0) return std::nullopt;
  const Vec3d axis = stands.position + RotateEulerXYZDeg({0.0, 0.0, up_m}, stands.rotation_euler_deg);
  const double off_m = view.pole_radius_at_height_m(pole, up_m);
  const double against = std::atan2(-pull.y, -pull.x);
  if (const auto beside = ground.edges_beside(stands.position); !beside.empty()) {
    std::optional<StayWire> best{};
    double least_aside = kMostAsideRad;
    for (const std::vector<Vec3d>* line : beside) {
      for (const double sign : {1.0, -1.0}) {
        for (const double out : kOutByHeight) {
          const auto foot = beside_edge(*line, stands.position, sign * out * up_m);
          if (!foot) continue;
          const double heading = std::atan2(foot->y - axis.y, foot->x - axis.x);
          const double aside = std::abs(std::remainder(heading - against, 2.0 * std::numbers::pi));
          const Vec3d top = axis + ScaleVec({std::cos(heading), std::sin(heading), 0.0}, off_m);
          if (aside >= least_aside || !ground.lets(top, *foot, true)) continue;
          least_aside = aside;
          best = StayWire{pole.id, top, *foot};
          break;
        }
      }
    }
    return best;
  }
  for (int turn = 0; turn <= 2 * kTurns; ++turn) {
    const double heading = against + kTurnRad * ((turn + 1) / 2) * (turn % 2 == 0 ? 1.0 : -1.0);
    const Vec3d way{std::cos(heading), std::sin(heading), 0.0};
    const Vec3d top = axis + ScaleVec(way, off_m);
    for (const double out : kOutByHeight) {
      const Vec3d foot{top.x + way.x * out * up_m, top.y + way.y * out * up_m, stands.position.z};
      if (ground.lets(top, foot, false)) return StayWire{pole.id, top, foot};
    }
  }
  return std::nullopt;
}

} // namespace

std::vector<StayWire> plan_stay_wires(const CoreView& view, const std::vector<StayObstacle>& obstacles,
                                      const std::vector<std::vector<Vec3d>>& street_edges) {
  const Ground ground(obstacles, street_edges);
  std::vector<StayWire> stays{};
  for (const auto& [pole_id, pull] : pulls_of(view)) {
    const Pole* pole = view.poles().find(pole_id);
    if (pole == nullptr || std::hypot(pull.x, pull.y) <= kMostUnheld * pull.wires) continue;
    if (const auto stay = stay_of(view, *pole, pull, ground)) stays.push_back(*stay);
  }
  return stays;
}

} // namespace city::wire
