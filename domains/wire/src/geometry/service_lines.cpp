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
/** Pulled by hand, so by a share of the length and never quite alike. */
constexpr double kLeastSag = 0.018;
constexpr double kMostSag = 0.034;
constexpr double kInsideArcRad = 8.0 * std::numbers::pi / 180.0;
constexpr double kClearOfOwnM = 0.04;
constexpr double kForeignCost = 4.0;
constexpr double kPhoneBelowM = 0.22;
constexpr double kPhoneFromM = 0.5;
constexpr double kPhoneToM = 3.0;
constexpr int kPieces = 16;
/** About one lot, as a line passes few of them. */
constexpr double kTargetCellM = 12.0;
constexpr double kTapEveryM = 2.5;
constexpr double kPoleWorthM = 1.5;
constexpr double kTapAsideM = 0.4;
/** Taps to try on each side of the one nearest a house. */
constexpr std::ptrdiff_t kTapsBeside = 2;
constexpr double kPhoneAsideM = 1.0;

struct Outgoing {
  std::vector<const std::vector<Vec3d>*> forward{};
  std::vector<const std::vector<Vec3d>*> backward{};
  bool empty() const { return forward.empty() && backward.empty(); }
};

/** Where a power line may leave its span between two poles. */
struct Tap {
  Vec3d at{};
  Vec3d aside{};
  double run_m = 0.0;
};

struct Source {
  const Pole* pole = nullptr;
  Outgoing power{};
  std::vector<std::vector<Tap>> taps{};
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

std::vector<Vec3d> spanning(const Vec3d& from, const Vec3d& to, double slack) {
  return hanging(from, to, std::lerp(kLeastSag, kMostSag, slack) * flat_distance(from, to));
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

double run_length(const std::vector<Vec3d>& points) {
  double length_m = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) length_m += flat_distance(points[i - 1], points[i]);
  return length_m;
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
      if (!power) continue;
      source.lowest_m = std::min(source.lowest_m, (backward ? points.back() : points.front()).z);
      // Each half of a span belongs to the pole at its end.
      const bool shared = (backward ? a : b)->owner_pole_id != kInvalidObjectId;
      const double to_m = shared ? 0.5 * run_length(points) : run_length(points) - kTapEveryM;
      std::vector<Tap> taps{};
      for (double run_m = kTapEveryM; run_m <= to_m; run_m += kTapEveryM)
        taps.push_back({along(points, backward, run_m), along(points, backward, run_m - kTapAsideM), run_m});
      if (!taps.empty()) source.taps.push_back(std::move(taps));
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

/** The tap of a span nearest to a point, as spans run straight. */
std::ptrdiff_t tap_beside(const std::vector<Tap>& taps, const Vec3d& to) {
  const Vec3d& a = taps.front().at;
  const Vec3d& b = taps.back().at;
  const double size = (b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y);
  if (size <= 0.0) return 0;
  const double t = std::clamp(((to.x - a.x) * (b.x - a.x) + (to.y - a.y) * (b.y - a.y)) / size, 0.0, 1.0);
  return std::lround(t * static_cast<double>(taps.size() - 1));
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
  /** None where the line is held on the pole. */
  const Tap* tap = nullptr;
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
  // By every cell round its outlines, so that whatever a line passes is found from the line.
  std::map<Cell, std::vector<std::size_t>> targets_in{};
  const auto each_cell = [](double from_x, double from_y, double to_x, double to_y, const auto& visit) {
    const auto of = [](double value) { return std::llround(std::floor(value / kTargetCellM)); };
    for (long long x = of(from_x); x <= of(to_x); ++x)
      for (long long y = of(from_y); y <= of(to_y); ++y) visit(Cell{x, y});
  };
  std::vector<Reach> reaches{};
  // For which line each target was last looked at.
  std::vector<std::size_t> seen(targets.size(), 0);
  std::size_t looks = 0;
  for (std::size_t i = 0; i < targets.size(); ++i) {
    reaches.push_back(reach_of(targets[i]));
    const auto& [middle, radius_m] = reaches.back();
    if (radius_m < 0.0 || !std::isfinite(radius_m)) continue;
    each_cell(middle.x - radius_m, middle.y - radius_m, middle.x + radius_m, middle.y + radius_m,
              [&](const Cell& cell) { targets_in[cell].push_back(i); });
  }

  for (std::size_t index = 0; index < targets.size(); ++index) {
    const ServiceTarget& target = targets[index];
    if (target.entries.empty()) continue;
    const std::uint32_t draw = drawn_from(target.key);
    const auto share_at = [draw](int shift) { return static_cast<double>((draw >> shift) % 100) / 99.0; };
    const double power_slack = share_at(3);
    const auto kept = before.find(target.key);
    // The least any line from a pole could cost, so that far ones are not looked at.
    std::vector<std::pair<double, const Source*>> poles{};
    around(poles_in, target.entries.front().point, [&](std::size_t at) {
      const Source& source = sources[at];
      double least_m = std::numeric_limits<double>::infinity();
      for (const ServiceEntry& into : target.entries) {
        least_m = std::min(least_m, flat_distance(source.axis, into.point) - source.off_axis_m - kPoleWorthM);
        for (const std::vector<Tap>& taps : source.taps)
          least_m = std::min(least_m, to_segment(into.point, taps.front().at, taps.back().at));
      }
      const bool stays = kept != before.end() && kept->second.pole_id == source.pole->id;
      if (least_m <= rules.longest_m) poles.emplace_back(least_m - (stays ? rules.stay_m : 0.0), &source);
    });
    std::ranges::sort(poles, [](const auto& a, const auto& b) {
      return std::pair{a.first, a.second->pole->id} < std::pair{b.first, b.second->pole->id};
    });
    std::vector<std::size_t> close{};
    std::vector<Option> options{};
    std::optional<Option> best{};
    double best_cost = std::numeric_limits<double>::infinity();
    for (const auto& [least_cost, from_pole] : poles) {
      if (least_cost >= best_cost) break;
      const Source& source = *from_pole;
      options.clear();
      for (std::size_t entry = 0; entry < target.entries.size(); ++entry) {
        const ServiceEntry& into = target.entries[entry];
        const double heading_x = std::cos(into.heading_rad);
        const double heading_y = std::sin(into.heading_rad);
        const double half_arc_rad = std::min(into.arc_rad * 0.5 - kInsideArcRad, std::numbers::pi);
        if (half_arc_rad < 0.0) continue;
        const double least_cos = std::cos(half_arc_rad);
        const bool stays = kept != before.end() && kept->second == ServiceChoice{source.pole->id, entry};
        const double worth_m = stays ? rules.stay_m : 0.0;
        const auto offer = [&](const Vec3d& start, const Tap* tap) {
          const double length_m = flat_distance(start, into.point);
          if (length_m > rules.longest_m || length_m - worth_m - kPoleWorthM >= best_cost) return;
          if ((start.x - into.point.x) * heading_x + (start.y - into.point.y) * heading_y < least_cos * length_m) return;
          // One that falls almost straight down the wall is worse than one a few metres longer.
          const double cost = std::max(length_m, 2.0 * (start.z - into.point.z) - length_m);
          options.push_back({cost - worth_m - (tap == nullptr ? kPoleWorthM : 0.0), length_m, &source,
                             entry, start, tap});
        };
        offer(held_at(source, into.point), nullptr);
        for (const std::vector<Tap>& taps : source.taps) {
          if (to_segment(into.point, taps.front().at, taps.back().at) - worth_m >= best_cost) continue;
          const std::ptrdiff_t nearest = tap_beside(taps, into.point);
          const std::ptrdiff_t last = std::min(nearest + kTapsBeside, std::ssize(taps) - 1);
          for (std::ptrdiff_t i = std::max<std::ptrdiff_t>(nearest - kTapsBeside, 0); i <= last; ++i) offer(taps[i].at, &taps[i]);
        }
      }
      std::ranges::sort(options, [](const Option& a, const Option& b) {
        const auto rank = [](const Option& one) {
          return std::tuple{one.least_cost, one.entry, one.tap == nullptr ? 0.0 : one.tap->run_m,
                            one.start.x, one.start.y};
        };
        return rank(a) < rank(b);
      });
      for (const Option& option : options) {
        if (option.least_cost >= best_cost) break;
        const Vec3d& end = target.entries[option.entry].point;
        if (to_outline(option.start, end, target.obstacle) < kClearOfOwnM) continue;
        const std::vector<Vec3d> points = spanning(option.start, end, power_slack);
        close.clear();
        ++looks;
        const double clear_m = rules.clear_of_others_m;
        each_cell(std::min(option.start.x, end.x) - clear_m, std::min(option.start.y, end.y) - clear_m,
                  std::max(option.start.x, end.x) + clear_m, std::max(option.start.y, end.y) + clear_m, [&](const Cell& cell) {
                    const auto found = targets_in.find(cell);
                    if (found == targets_in.end()) return;
                    for (const std::size_t at : found->second) {
                      if (at == index || seen[at] == looks) continue;
                      seen[at] = looks;
                      if (to_segment(reaches[at].middle, option.start, end) < reaches[at].radius_m + clear_m) close.push_back(at);
                    }
                  });
        const auto meets = [&](const ServiceTarget& other) {
          if (to_outline(option.start, end, other.obstacle) >= rules.clear_of_others_m) return false;
          for (std::size_t i = 1; i < points.size(); ++i)
            if (std::min(points[i - 1].z, points[i].z) < other.obstacle_top_m + rules.clear_of_others_m &&
                to_outline(points[i - 1], points[i], other.obstacle) < rules.clear_of_others_m)
              return true;
          return false;
        };
        if (std::ranges::any_of(close, [&](std::size_t at) { return meets(targets[at]); })) continue;
        const double foreign_cost = kForeignCost * option.length_m / static_cast<double>(points.size());
        double cost = option.least_cost;
        bool too_low = false;
        for (std::size_t i = 0; i < points.size() && !too_low && cost < best_cost; ++i) {
          const Vec3d& at = points[i];
          if (inside(target.ground, at.x, at.y)) continue;
          if (std::ranges::any_of(close, [&](std::size_t other) {
                return flat_distance(reaches[other].middle, at) <= reaches[other].radius_m &&
                       inside(targets[other].ground, at.x, at.y);
              })) {
            cost += foreign_cost;
            continue;
          }
          const double ground_m = std::lerp(option.source->pole->world_transform.position.z, target.ground_m,
                                            static_cast<double>(i) / static_cast<double>(points.size() - 1));
          // The pole's own foot is beside the road, and the line leaves the shaft at one height.
          too_low = at.z < ground_m + rules.over_road_m;
        }
        if (!too_low && cost < best_cost) {
          best = option;
          best_cost = cost;
        }
      }
    }
    if (!best.has_value()) {
      plan.without.push_back(target.key);
      continue;
    }

    plan.choices.emplace(target.key, ServiceChoice{best->source->pole->id, best->entry});
    const Vec3d& end = target.entries[best->entry].point;
    plan.lines.push_back({target.key, ServiceLineKind::kPower, spanning(best->start, end, power_slack)});
    const auto nearest = [&](const Outgoing& out, double run_m, const Vec3d& to) {
      std::optional<Vec3d> found{};
      each_run(out, [&](const std::vector<Vec3d>& points, bool backward) {
        const Vec3d at = along(points, backward, run_m);
        if (!found.has_value() || flat_distance(at, to) < flat_distance(*found, to)) found = at;
      });
      return found;
    };
    if (best->tap != nullptr) {
      const auto& down = plan.lines.back().points;
      plan.lines.push_back({target.key, ServiceLineKind::kPowerLead, hanging(best->tap->aside, down[1], kLeadSlackM)});
    } else if (const auto tap = nearest(best->source->power, kLeadRunM, best->start); tap.has_value())
      plan.lines.push_back({target.key, ServiceLineKind::kPowerLead, hanging(*tap, best->start, kLeadSlackM)});
    // Neighbours would leave the line at one point if they all took the same distance.
    const Vec3d low{end.x, end.y, end.z - kPhoneBelowM};
    const int phones = draw % 5 < 2 ? 2 : 1;
    for (int phone = 0; phone < phones; ++phone) {
      const double share = share_at(8 + 8 * phone);
      const double run_m = best->tap == nullptr ? std::lerp(kPhoneFromM, kPhoneToM, share)
                                                : best->tap->run_m + std::lerp(-kPhoneAsideM, kPhoneAsideM, share);
      if (const auto from = nearest(best->source->phone, run_m, best->tap == nullptr ? low : best->start); from.has_value())
        plan.lines.push_back({target.key, ServiceLineKind::kCommunication,
                              spanning(*from, {low.x, low.y, low.z - 0.04 * phone}, share_at(12 + 7 * phone))});
    }
  }
  return plan;
}

} // namespace city::wire
