#include "city/wire/service_lines.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <tuple>
#include <utility>

#include "city/wire/coord_utils.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/support/numeric_tolerances.hpp"

namespace city::wire {
namespace {

constexpr double kBelowLineM = 0.35;
constexpr double kOffShaftM = 0.05;
constexpr double kLeadRunM = 0.45;
constexpr double kLeadSlackM = 0.12;
constexpr double kSagPerM2 = 0.0009;
constexpr double kInsideArcRad = 8.0 * std::numbers::pi / 180.0;
constexpr double kClearOfOwnM = 0.04;
constexpr double kForeignCost = 4.0;
constexpr double kPhoneBelowM = 0.22;
constexpr double kPhoneFromM = 0.5;
constexpr double kPhoneToM = 3.0;
constexpr int kPieces = 16;

struct Outgoing {
  std::vector<const std::vector<Vec3d>*> forward{};
  std::vector<const std::vector<Vec3d>*> backward{};
  bool empty() const { return forward.empty() && backward.empty(); }
};

struct Source {
  const Pole* pole = nullptr;
  Outgoing power{};
  Outgoing phone{};
  double lowest_m = std::numeric_limits<double>::infinity();
  /** Where power lines are held on the shaft, before the way off its middle. */
  Vec3d axis{};
  double off_axis_m = 0.0;
};

double flat_distance(const Vec3d& a, const Vec3d& b) { return std::hypot(a.x - b.x, a.y - b.y); }

bool inside(const std::vector<Vec3d>& ring, double x, double y) {
  bool in = false;
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const Vec3d& a = ring[i];
    const Vec3d& b = ring[j];
    if ((a.y > y) != (b.y > y) && x < a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x)) in = !in;
  }
  return in;
}

double to_segment(const Vec3d& p, const Vec3d& a, const Vec3d& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double size = dx * dx + dy * dy;
  const double t = size > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / size, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

bool cross(const Vec3d& a, const Vec3d& b, const Vec3d& c, const Vec3d& d) {
  const auto side = [](const Vec3d& p, const Vec3d& q, const Vec3d& r) {
    return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
  };
  return side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0;
}

double to_outline(const Vec3d& a, const Vec3d& b, const std::vector<Vec3d>& ring) {
  if (ring.size() < 3) return std::numeric_limits<double>::infinity();
  if (inside(ring, a.x, a.y)) return 0.0;
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    if (cross(a, b, ring[j], ring[i])) return 0.0;
    nearest = std::min({nearest, to_segment(a, ring[j], ring[i]), to_segment(b, ring[j], ring[i]),
                        to_segment(ring[i], a, b)});
  }
  return nearest;
}

std::vector<Vec3d> hanging(const Vec3d& from, const Vec3d& to, double sag_m) {
  std::vector<Vec3d> points{};
  points.reserve(kPieces + 1);
  for (int i = 0; i <= kPieces; ++i) {
    const double t = static_cast<double>(i) / kPieces;
    points.push_back({std::lerp(from.x, to.x, t), std::lerp(from.y, to.y, t),
                      std::lerp(from.z, to.z, t) - 4.0 * sag_m * t * (1.0 - t)});
  }
  return points;
}

std::vector<Vec3d> spanning(const Vec3d& from, const Vec3d& to) {
  const double length_m = flat_distance(from, to);
  return hanging(from, to, kSagPerM2 * length_m * length_m);
}

/** The point this far along a line from the end at the pole. */
Vec3d along(const std::vector<Vec3d>& points, bool backward, double distance_m) {
  const std::size_t size = points.size();
  const auto at = [&](std::size_t i) -> const Vec3d& { return points[backward ? size - 1 - i : i]; };
  for (std::size_t i = 1; i < size; ++i) {
    const double step = flat_distance(at(i - 1), at(i));
    if (distance_m <= step && step > 0.0) {
      const double t = distance_m / step;
      return {std::lerp(at(i - 1).x, at(i).x, t), std::lerp(at(i - 1).y, at(i).y, t),
              std::lerp(at(i - 1).z, at(i).z, t)};
    }
    distance_m -= step;
  }
  return at(size - 1);
}

template <class Visit>
void each_run(const Outgoing& out, const Visit& visit) {
  for (const auto* points : out.forward) visit(*points, false);
  for (const auto* points : out.backward) visit(*points, true);
}

using Cell = std::pair<long long, long long>;

std::vector<Source> sources_of(const CoreView& view) {
  std::map<ObjectId, Source> found{};
  for (const Span& span : view.spans().items()) {
    const Port* a = view.ports().find(span.port_a_id);
    const Port* b = view.ports().find(span.port_b_id);
    if (a == nullptr || b == nullptr) continue;
    const bool power = a->category == ConnectionCategory::kLowVoltage;
    if (!power && a->category != ConnectionCategory::kCommunication && a->category != ConnectionCategory::kOptical)
      continue;
    const CurveCacheEntry* curve = view.find_curve_cache(span.id);
    if (curve == nullptr || curve->detail.sample_points.size() < 2) continue;
    const std::vector<Vec3d>& points = curve->detail.sample_points;
    for (const bool backward : {false, true}) {
      const ObjectId pole_id = (backward ? b : a)->owner_pole_id;
      if (pole_id == kInvalidObjectId) continue;
      Source& source = found[pole_id];
      auto& group = power ? source.power : source.phone;
      (backward ? group.backward : group.forward).push_back(&points);
      if (power) source.lowest_m = std::min(source.lowest_m, (backward ? points.back() : points.front()).z);
    }
  }
  std::vector<Source> sources{};
  for (auto& [id, source] : found) {
    source.pole = view.poles().find(id);
    if (source.pole == nullptr || source.power.empty()) continue;
    const Transformd& stands = source.pole->world_transform;
    const double up_m = source.lowest_m - kBelowLineM - stands.position.z;
    source.axis = stands.position + RotateEulerXYZDeg({0.0, 0.0, up_m}, stands.rotation_euler_deg);
    source.off_axis_m = view.pole_radius_at_height_m(*source.pole, up_m) + kOffShaftM;
    sources.push_back(std::move(source));
  }
  return sources;
}

/** On the shaft, on the side of what the line goes to. */
Vec3d held_at(const Source& source, const Vec3d& toward) {
  const Vec3d& axis = source.axis;
  const double share = source.off_axis_m / std::max(flat_distance(axis, toward), kGeometryToleranceM);
  return {axis.x + share * (toward.x - axis.x), axis.y + share * (toward.y - axis.y), axis.z};
}

/** The same on every platform, which std::hash is not. */
std::uint32_t drawn_from(const std::string& key) {
  std::uint32_t value = 2166136261u;
  for (const char letter : key) value = (value ^ static_cast<unsigned char>(letter)) * 16777619u;
  return value ^ (value >> 15);
}

/** A circle round everything of a target, to pass over most of them without a look at their outlines. */
struct Reach {
  Vec3d middle{};
  double radius_m = 0.0;
};

Reach reach_of(const ServiceTarget& target) {
  AABBd box{{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(), 0.0},
            {-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), 0.0}};
  for (const auto* ring : {&target.obstacle, &target.ground})
    for (const Vec3d& at : *ring) {
      box.min = {std::min(box.min.x, at.x), std::min(box.min.y, at.y), 0.0};
      box.max = {std::max(box.max.x, at.x), std::max(box.max.y, at.y), 0.0};
    }
  return {{0.5 * (box.min.x + box.max.x), 0.5 * (box.min.y + box.max.y), 0.0}, 0.5 * flat_distance(box.min, box.max)};
}

struct Option {
  double least_cost = 0.0;
  double length_m = 0.0;
  const Source* source = nullptr;
  std::size_t entry = 0;
  Vec3d start{};
};

} // namespace

ServicePlan plan_service_lines(const CoreView& view, const std::vector<ServiceTarget>& targets,
                               const ServiceRules& rules, const ServiceChoices& before) {
  ServicePlan plan{};
  const std::vector<Source> sources = sources_of(view);
  const double cell_m = std::max(rules.longest_m, 1.0);
  const auto cell_of = [cell_m](const Vec3d& at) {
    return Cell{std::llround(std::floor(at.x / cell_m)), std::llround(std::floor(at.y / cell_m))};
  };
  const auto around = [&](const auto& cells, const Vec3d& at, const auto& visit) {
    const Cell middle = cell_of(at);
    for (long long x = middle.first - 1; x <= middle.first + 1; ++x)
      for (long long y = middle.second - 1; y <= middle.second + 1; ++y)
        if (const auto found = cells.find(Cell{x, y}); found != cells.end())
          for (const std::size_t index : found->second) visit(index);
  };
  std::map<Cell, std::vector<std::size_t>> poles_in{};
  for (std::size_t i = 0; i < sources.size(); ++i)
    poles_in[cell_of(sources[i].pole->world_transform.position)].push_back(i);
  // By every cell its outlines reach, so that whatever a line passes is found from the line.
  std::map<Cell, std::vector<std::size_t>> targets_in{};
  std::vector<Reach> reaches{};
  // For which target each of the others was last looked at.
  std::vector<std::size_t> seen(targets.size(), targets.size());
  for (std::size_t i = 0; i < targets.size(); ++i) {
    reaches.push_back(reach_of(targets[i]));
    std::vector<Cell> cells{};
    for (const auto* ring : {&targets[i].obstacle, &targets[i].ground})
      for (const Vec3d& at : *ring) cells.push_back(cell_of(at));
    std::ranges::sort(cells);
    const auto repeated = std::ranges::unique(cells);
    cells.erase(repeated.begin(), repeated.end());
    for (const Cell& cell : cells) targets_in[cell].push_back(i);
  }

  for (std::size_t index = 0; index < targets.size(); ++index) {
    const ServiceTarget& target = targets[index];
    if (target.entries.empty()) continue;
    const auto kept = before.find(target.key);
    std::vector<Option> options{};
    around(poles_in, target.entries.front().point, [&](std::size_t at) {
      const Source& source = sources[at];
      for (std::size_t entry = 0; entry < target.entries.size(); ++entry) {
        const ServiceEntry& into = target.entries[entry];
        if (flat_distance(source.axis, into.point) > rules.longest_m + source.off_axis_m) continue;
        const Vec3d start = held_at(source, into.point);
        const double length_m = flat_distance(start, into.point);
        const double off_rad = std::abs(std::remainder(
            std::atan2(start.y - into.point.y, start.x - into.point.x) - into.heading_rad, 2.0 * std::numbers::pi));
        if (length_m > rules.longest_m || off_rad > into.arc_rad * 0.5 - kInsideArcRad) continue;
        const bool stays = kept != before.end() && kept->second == ServiceChoice{source.pole->id, entry};
        // One that falls almost straight down the wall is worse than one a few metres longer.
        const double cost = std::max(length_m, 2.0 * (start.z - into.point.z) - length_m);
        options.push_back({cost - (stays ? rules.stay_m : 0.0), length_m, &source, entry, start});
      }
    });
    std::ranges::sort(options, [](const Option& a, const Option& b) {
      return std::tuple{a.least_cost, a.source->pole->id, a.entry} < std::tuple{b.least_cost, b.source->pole->id, b.entry};
    });
    std::vector<std::size_t> near{};
    around(targets_in, target.entries.front().point, [&](std::size_t at) {
      if (at == index || seen[at] == index) return;
      seen[at] = index;
      near.push_back(at);
    });

    std::vector<std::size_t> close{};
    const Option* best = nullptr;
    double best_cost = std::numeric_limits<double>::infinity();
    for (const Option& option : options) {
      if (option.least_cost >= best_cost) break;
      const Vec3d& end = target.entries[option.entry].point;
      if (to_outline(option.start, end, target.obstacle) < kClearOfOwnM) continue;
      const std::vector<Vec3d> points = spanning(option.start, end);
      close.clear();
      for (const std::size_t at : near)
        if (to_segment(reaches[at].middle, option.start, end) < reaches[at].radius_m + rules.clear_of_others_m)
          close.push_back(at);
      const auto meets = [&](const ServiceTarget& other) {
        if (to_outline(option.start, end, other.obstacle) >= rules.clear_of_others_m) return false;
        for (std::size_t i = 1; i < points.size(); ++i)
          if (std::min(points[i - 1].z, points[i].z) < other.obstacle_top_m + rules.clear_of_others_m &&
              to_outline(points[i - 1], points[i], other.obstacle) < rules.clear_of_others_m)
            return true;
        return false;
      };
      if (std::ranges::any_of(close, [&](std::size_t at) { return meets(targets[at]); })) continue;
      int foreign = 0;
      bool too_low = false;
      for (std::size_t i = 0; i < points.size() && !too_low; ++i) {
        const Vec3d& at = points[i];
        if (inside(target.ground, at.x, at.y)) continue;
        if (std::ranges::any_of(close, [&](std::size_t other) { return inside(targets[other].ground, at.x, at.y); })) {
          foreign += 1;
          continue;
        }
        const double ground_m = std::lerp(option.source->pole->world_transform.position.z, target.ground_m,
                                          static_cast<double>(i) / static_cast<double>(points.size() - 1));
        // The pole's own foot is beside the road, and the line leaves the shaft at one height.
        too_low = at.z < ground_m + rules.over_road_m;
      }
      if (too_low) continue;
      const double cost = option.least_cost + kForeignCost * option.length_m * foreign / static_cast<double>(points.size());
      if (cost < best_cost) {
        best = &option;
        best_cost = cost;
      }
    }
    if (best == nullptr) {
      plan.without.push_back(target.key);
      continue;
    }

    plan.choices.emplace(target.key, ServiceChoice{best->source->pole->id, best->entry});
    const Vec3d& end = target.entries[best->entry].point;
    plan.lines.push_back({target.key, ServiceLineKind::kPower, spanning(best->start, end)});
    const auto nearest = [&](const Outgoing& out, double run_m, const Vec3d& to) {
      std::optional<Vec3d> found{};
      each_run(out, [&](const std::vector<Vec3d>& points, bool backward) {
        const Vec3d at = along(points, backward, run_m);
        if (!found.has_value() || flat_distance(at, to) < flat_distance(*found, to)) found = at;
      });
      return found;
    };
    if (const auto tap = nearest(best->source->power, kLeadRunM, best->start); tap.has_value())
      plan.lines.push_back({target.key, ServiceLineKind::kPowerLead, hanging(*tap, best->start, kLeadSlackM)});
    // Neighbours would leave the line at one point if they all took the same distance.
    const std::uint32_t draw = drawn_from(target.key);
    const Vec3d low{end.x, end.y, end.z - kPhoneBelowM};
    const int phones = draw % 5 < 2 ? 2 : 1;
    for (int phone = 0; phone < phones; ++phone) {
      const double share = static_cast<double>((draw >> (8 + 8 * phone)) % 100) / 99.0;
      const double run_m = std::lerp(kPhoneFromM, kPhoneToM, share);
      if (const auto from = nearest(best->source->phone, run_m, low); from.has_value())
        plan.lines.push_back({target.key, ServiceLineKind::kCommunication,
                              spanning(*from, {low.x, low.y, low.z - 0.04 * phone})});
    }
  }
  return plan;
}

} // namespace city::wire
