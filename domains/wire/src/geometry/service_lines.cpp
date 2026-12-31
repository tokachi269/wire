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
#include "outlines.hpp"

namespace city::wire {
namespace {

constexpr double kBelowLineM = 0.35;
constexpr double kOffShaftM = 0.05;
constexpr double kRoundShaftM = 0.014;
constexpr double kLeadRunM = 0.45;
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

constexpr int kCores = 3;
constexpr int kLoopPieces = 12;
constexpr double kAsideM = 0.2;
/** Where the grips of tools/blender/service_fittings.py let go of the line. */
constexpr double kGripM = 0.42;
constexpr double kAnchorM = 0.19;
constexpr double kHookReachM = 0.065;
constexpr double kFirstJointM = 0.3;
constexpr double kJointEveryM = 0.17;
constexpr double kPipeAsideM = 0.34;
constexpr double kPipeOffM = 0.015;
constexpr double kWallLegM = 0.15;
// Farther along the wall there are windows, so there the pipe goes through it instead.
constexpr double kMostPipeM = 3.2;
constexpr double kPipeElbowM = 0.16;
constexpr double kPipeDownM = 1.9;
constexpr double kBoxesWideM = 0.6;
constexpr double kSaddleFirstM = 0.25;
constexpr double kSaddleEveryM = 1.1;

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

std::vector<Vec3d> hanging(const Vec3d& from, const Vec3d& to, double sag_m) {
  std::vector<Vec3d> points{};
  points.reserve(static_cast<std::size_t>(kPieces) + 1);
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

bool on_own_pole(const ServiceEntry& into) { return into.pole_radius_m > 0.0; }

double off_point_m(const ServiceEntry& into) { return on_own_pole(into) ? into.pole_radius_m + kOffShaftM : 0.0; }

/** On a shaft, on the side of what the line goes to. */
Vec3d held_at(const Vec3d& axis, double off_axis_m, const Vec3d& toward) {
  const double share = off_axis_m / std::max(flat_distance(axis, toward), kGeometryToleranceM);
  return {axis.x + share * (toward.x - axis.x), axis.y + share * (toward.y - axis.y), axis.z};
}

/** The same on every platform, which std::hash is not. */
std::uint32_t drawn_from(const std::string& key) {
  std::uint32_t value = 2166136261u;
  for (const char letter : key) value = (value ^ static_cast<unsigned char>(letter)) * 16777619u;
  return value ^ (value >> 15);
}

double share_of(std::uint32_t draw, int shift) { return static_cast<double>((draw >> shift) % 100) / 99.0; }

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
  Vec3d end{};
  /** None where the line is held on the pole. */
  const Tap* tap = nullptr;
};

/** The wall beside where a line arrives: `sideways` leads on along it, `out` away from it. */
struct Wall {
  Vec3d corner{};
  Vec3d sideways{};
  Vec3d out{};
  double room_m = 0.0;

  Vec3d at(double sideways_m, double out_m, double z) const {
    const Vec3d place = corner + ScaleVec(sideways, sideways_m) + ScaleVec(out, out_m);
    return {place.x, place.y, z};
  }
};

Wall wall_of(const ServiceEntry& into) {
  const Vec3d heading{std::cos(into.heading_rad), std::sin(into.heading_rad), 0.0};
  for (std::size_t i = 1; i < into.run.size(); ++i) {
    const Vec3d& a = into.run[i - 1];
    const Vec3d& b = into.run[i];
    const double length_m = flat_distance(a, b);
    if (length_m < kWallLegM) continue;
    const Vec3d sideways{(b.x - a.x) / length_m, (b.y - a.y) / length_m, 0.0};
    const Vec3d left{-sideways.y, sideways.x, 0.0};
    return {a, sideways, Dot(left, heading) < 0.0 ? ScaleVec(left, -1.0) : left, length_m};
  }
  return {into.point - ScaleVec(heading, kHookReachM), {-heading.y, heading.x, 0.0}, heading, kBoxesWideM};
}

/** The side of a small pole that a line comes to, as if it were a wall. */
Wall side_of(const ServiceEntry& into, const Vec3d& held) {
  const double off_m = std::max(flat_distance(into.point, held), kGeometryToleranceM);
  const Vec3d out{(held.x - into.point.x) / off_m, (held.y - into.point.y) / off_m, 0.0};
  return {into.point, {-out.y, out.x, 0.0}, out, kBoxesWideM};
}

constexpr Vec3d kUp{0.0, 0.0, 1.0};

Vec3d unit(const Vec3d& way) { return ScaleVec(way, 1.0 / std::max(Length(way), kGeometryToleranceM)); }

/** An end of a loose piece, and the way the piece leaves it. */
struct Tied {
  Vec3d at{};
  Vec3d leaves{};
};

/** Stiff enough to go on the way it is tied before it bends and drops. */
std::vector<Vec3d> bent(const Tied& a, const Tied& b, double drop_m) {
  const double reach_m = 0.4 * Length(b.at - a.at) + 0.5 * drop_m;
  const Vec3d c = a.at + ScaleVec(a.leaves, reach_m);
  const Vec3d d = b.at + ScaleVec(b.leaves, reach_m);
  std::vector<Vec3d> points{};
  points.reserve(static_cast<std::size_t>(kLoopPieces) + 1);
  for (int i = 0; i <= kLoopPieces; ++i) {
    const double t = static_cast<double>(i) / kLoopPieces;
    const double s = 1.0 - t;
    Vec3d at = ScaleVec(a.at, s * s * s) + ScaleVec(c, 3.0 * s * s * t) + ScaleVec(d, 3.0 * s * t * t) + ScaleVec(b.at, t * t * t);
    at.z -= 16.0 * drop_m * s * s * t * t;
    points.push_back(at);
  }
  return points;
}

/** Led round a small pole where it would go through. */
std::vector<Vec3d> round_pole(std::vector<Vec3d> points, const ServiceEntry& into) {
  if (!on_own_pole(into)) return points;
  const double least_m = into.pole_radius_m + kRoundShaftM;
  if (std::ranges::none_of(points, [&](const Vec3d& at) { return flat_distance(at, into.point) < least_m; })) return points;
  const auto turn_of = [&](const Vec3d& at) { return std::atan2(at.y - into.point.y, at.x - into.point.x); };
  const double begins_m = flat_distance(points.front(), into.point);
  const double ends_m = flat_distance(points.back(), into.point);
  const double begins_rad = turn_of(points.front());
  const double turns_rad = std::remainder(turn_of(points.back()) - begins_rad, 2.0 * std::numbers::pi);
  for (std::size_t i = 1; i + 1 < points.size(); ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(points.size() - 1);
    const double off_m = std::max(std::lerp(begins_m, ends_m, t), least_m);
    const double at_rad = begins_rad + turns_rad * t;
    points[i] = {into.point.x + off_m * std::cos(at_rad), into.point.y + off_m * std::sin(at_rad), points[i].z};
  }
  return points;
}

/** The power line, how it leaves the span or the pole, and how it goes into the house. The same for the telephone. */
void dress(ServicePlan& plan, const ServiceTarget& target, const Option& best, std::uint32_t draw) {
  const auto share_at = [draw](int shift) { return share_of(draw, shift); };
  const auto line = [&](ServiceLineKind kind, std::vector<Vec3d> points) -> const std::vector<Vec3d>& {
    plan.lines.push_back({target.key, kind, std::move(points)});
    return plan.lines.back().points;
  };
  const auto part = [&](ServicePartKind kind, const Vec3d& at, const Vec3d& along, const Vec3d& up = kUp) {
    plan.parts.push_back({target.key, kind, at, unit(along), up});
  };
  const ServiceEntry& into = target.entries[best.entry];
  const bool own_pole = on_own_pole(into);
  const Wall wall = own_pole ? side_of(into, best.end) : wall_of(into);
  const double shrink = std::min(1.0, wall.room_m / kBoxesWideM);
  const double z = into.point.z;

  // Nothing is measured where these are tied up, so no two hang alike.
  const auto cores = [&](const auto& from, const auto& to, double least_m, double most_m, int shift) {
    for (int i = 0; i < kCores; ++i)
      line(ServiceLineKind::kPowerLead, round_pole(bent(from(i), to(i), std::lerp(least_m, most_m, share_at(shift + 5 * i))), into));
  };
  // Whatever comes straight at the wall is turned along it.
  const auto by_wall = [&](const Vec3d& way) {
    return unit(way + ScaleVec(wall.out, std::max(0.0, -Dot(way, wall.out))) + ScaleVec(wall.sideways, 0.25) - ScaleVec(kUp, 0.35));
  };

  const std::vector<Vec3d> power = line(ServiceLineKind::kPower, spanning(best.start, best.end, share_at(3)));
  struct Meeting {
    Vec3d at{};
    Vec3d along{};
  };
  const auto nearest = [](const Outgoing& out, double run_m, const Vec3d& to) {
    std::optional<Meeting> found{};
    each_run(out, [&](const std::vector<Vec3d>& points, bool backward) {
      const Vec3d at = along(points, backward, run_m);
      if (!found.has_value() || flat_distance(at, to) < flat_distance(found->at, to))
        found = Meeting{at, unit(along(points, backward, run_m + kAsideM) - along(points, backward, std::max(0.0, run_m - kAsideM)))};
    });
    return found;
  };
  if (best.tap != nullptr) {
    const Vec3d aside = unit(best.tap->aside - best.tap->at);
    part(ServicePartKind::kTapGrip, best.tap->at, power[1] - power[0]);
    const auto joint = [&](int i) { return best.tap->at + ScaleVec(aside, kFirstJointM + kJointEveryM * i); };
    const Vec3d back = unit(power[0] - power[1]);
    cores([&](int i) { return Tied{along(power, false, kGripM + 0.04 * i), back}; }, [&](int i) { return Tied{joint(i), aside}; }, 0.05, 0.16, 6);
    for (int i = 0; i < kCores; ++i) part(ServicePartKind::kSleeve, joint(i), aside);
  } else {
    part(ServicePartKind::kLineHook, best.start, {best.start.x - best.source->axis.x, best.start.y - best.source->axis.y, 0.0});
    if (const auto tap = nearest(best.source->power, kLeadRunM, best.start)) {
      const auto joint = [&](int i) { return tap->at + ScaleVec(tap->along, kJointEveryM * i); };
      const Vec3d leaves = ScaleVec(tap->along, Dot(tap->along, best.start - tap->at) < 0.0 ? -1.0 : 1.0);
      cores([&](int i) { return Tied{joint(i), leaves}; }, [&](int) { return Tied{best.start, unit(power[0] - power[1])}; }, 0.04, 0.14, 6);
      for (int i = 0; i < kCores; ++i) part(ServicePartKind::kSleeve, joint(i), tap->along);
    }
  }

  const Vec3d onto{best.end.x - wall.corner.x, best.end.y - wall.corner.y, 0.0};
  const double begins_m = Dot(onto, wall.sideways);
  const double off_wall_m = Dot(onto, wall.out);
  part(ServicePartKind::kLineHook, best.end, onto);
  const double pipe_m = std::max(0.0, begins_m) + kPipeAsideM * shrink;
  std::vector<Vec3d> pipe{};
  for (std::size_t i = 1; i < into.run.size(); ++i)
    if (!pipe.empty() || flat_distance(into.run[i - 1], into.run[i]) >= kWallLegM) pipe.push_back(into.run[i]);
  const bool piped = !own_pole && !pipe.empty() && wall.room_m > pipe_m;
  const Vec3d mouth = own_pole && !into.run.empty() ? into.run.front() : wall.at(pipe_m, piped ? kPipeOffM : off_wall_m * 0.5, z);
  const Vec3d arrives = by_wall(power.back() - power[power.size() - 2]);
  const Vec3d into_pipe = own_pole ? kUp : ScaleVec(wall.sideways, -1.0);
  cores([&](int) { return Tied{best.end, arrives}; }, [&](int) { return Tied{mouth, into_pipe}; }, 0.06, 0.2, 9);
  for (int i = 0; i < kCores; ++i) {
    const std::vector<Vec3d>& loop = plan.lines[plan.lines.size() - static_cast<std::size_t>(kCores - i)].points;
    const std::size_t middle = loop.size() / 2;
    part(ServicePartKind::kSleeve, loop[middle], loop[middle + 1] - loop[middle - 1]);
  }
  part(ServicePartKind::kConduitCap, mouth, ScaleVec(into_pipe, -1.0), own_pole ? wall.out : kUp);
  if (piped) {
    double along_m = -pipe_m;
    for (std::size_t i = 0; i < pipe.size(); ++i) along_m += flat_distance(i == 0 ? wall.corner : pipe[i - 1], pipe[i]);
    if (along_m > kMostPipeM) {
      const double turn_m = std::min(pipe_m + kPipeElbowM, wall.room_m);
      const double down_m = std::max(0.0, std::lerp(-kPipeDownM, kPipeDownM, share_at(11)));
      pipe = {wall.at(turn_m, kPipeOffM, z), wall.at(turn_m, kPipeOffM, z - down_m), wall.at(turn_m, 0.0, z - down_m)};
      if (down_m < kWallLegM) pipe.erase(pipe.begin() + 1);
    }
    pipe.insert(pipe.begin(), mouth);
    double left_m = kSaddleFirstM;
    Vec3d out = wall.out;
    for (std::size_t i = 1; i < pipe.size(); ++i) {
      const Vec3d way = pipe[i] - pipe[i - 1];
      const double length_m = Length(way);
      if (length_m < kWallLegM) continue;
      const Vec3d ahead = unit(way);
      // Round a corner the wall turns with the pipe.
      const double turned = ahead.x * wall.sideways.x + ahead.y * wall.sideways.y;
      const double leans = ahead.x * wall.sideways.y - ahead.y * wall.sideways.x;
      if (std::abs(ahead.z) < 0.9)
        out = {turned * wall.out.x + leans * wall.out.y, turned * wall.out.y - leans * wall.out.x, 0.0};
      for (; left_m < length_m; left_m += kSaddleEveryM)
        part(ServicePartKind::kSaddle, pipe[i - 1] + ScaleVec(ahead, left_m), ahead, out);
      left_m -= length_m;
    }
    line(ServiceLineKind::kConduit, std::move(pipe));
  }

  const int phones = draw % 5 < 2 ? 2 : 1;
  for (int phone = 0; phone < phones; ++phone) {
    const double share = share_at(8 + 8 * phone);
    const Vec3d eye = wall.at(begins_m + 0.05 * shrink * phone, off_wall_m, z - kPhoneBelowM - 0.09 * phone);
    // Neighbours would leave the line at one point if they all took the same distance.
    const double run_m = best.tap == nullptr ? std::lerp(kPhoneFromM, kPhoneToM, share)
                                              : best.tap->run_m + std::lerp(-kPhoneAsideM, kPhoneAsideM, share);
    const auto from = nearest(best.source->phone, run_m, best.tap == nullptr ? eye : best.start);
    if (!from.has_value()) continue;
    const std::vector<Vec3d> drop = line(ServiceLineKind::kCommunication, spanning(from->at, eye, share_at(12 + 7 * phone)));
    const double hand = share < 0.5 ? -1.0 : 1.0;
    part(ServicePartKind::kLineClamp, from->at, from->along);
    part(ServicePartKind::kCableAnchor, from->at, drop[1] - drop[0]);
    line(ServiceLineKind::kCommunicationLead,
         bent({along(drop, false, kAnchorM), unit(drop[0] - drop[1])},
              {from->at + ScaleVec(from->along, hand * std::lerp(0.22, 0.6, share_at(5 + phone))), ScaleVec(from->along, -hand)},
              std::lerp(0.06, 0.18, share_at(10 + 4 * phone))));

    part(ServicePartKind::kWallEye, eye, wall.out);
    part(ServicePartKind::kCableAnchor, eye, drop[drop.size() - 2] - drop.back());
    const Tied arrived{along(drop, true, kAnchorM), by_wall(drop.back() - drop[drop.size() - 2])};
    if (own_pole) {
      line(ServiceLineKind::kCommunicationLead, round_pole(bent(arrived, {mouth, kUp}, std::lerp(0.0, 0.05, share_at(4 + phone))), into));
      continue;
    }
    const bool first = phone == 0;
    const double box_m = std::max(0.0, begins_m) + (first ? 0.2 : 0.42) * shrink;
    const double box_z = z - (first ? 0.69 : 0.61) - 0.08 * share_at(17);
    part(first ? ServicePartKind::kCabinet : ServicePartKind::kProtector, wall.at(box_m, 0.0, box_z), wall.out);
    line(ServiceLineKind::kCommunicationLead,
         bent(arrived, {wall.at(box_m, 0.03, box_z), ScaleVec(kUp, -1.0)},
              std::lerp(0.03, 0.1, share_at(4 + phone))));
  }
}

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

  const auto best_of = [&](std::size_t index, bool own_poles) {
    const ServiceTarget& target = targets[index];
    const std::uint32_t draw = drawn_from(target.key);
    const double power_slack = share_of(draw, 3);
    const auto kept = before.find(target.key);
    // The least any line from a pole could cost, so that far ones are not looked at.
    std::vector<std::pair<double, const Source*>> poles{};
    around(poles_in, target.entries.front().point, [&](std::size_t at) {
      const Source& source = sources[at];
      double least_m = std::numeric_limits<double>::infinity();
      for (const ServiceEntry& into : target.entries) {
        if (on_own_pole(into) != own_poles) continue;
        least_m = std::min(least_m, flat_distance(source.axis, into.point) - source.off_axis_m - off_point_m(into) - kPoleWorthM);
        for (const std::vector<Tap>& taps : source.taps)
          least_m = std::min(least_m, to_segment(into.point, taps.front().at, taps.back().at) - off_point_m(into));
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
        if (on_own_pole(into) != own_poles) continue;
        const double heading_x = std::cos(into.heading_rad);
        const double heading_y = std::sin(into.heading_rad);
        const double half_arc_rad = std::min(into.arc_rad * 0.5 - kInsideArcRad, std::numbers::pi);
        if (half_arc_rad < 0.0) continue;
        const double least_cos = std::cos(half_arc_rad);
        const bool stays = kept != before.end() && kept->second == ServiceChoice{source.pole->id, entry};
        const double worth_m = stays ? rules.stay_m : 0.0;
        const auto offer = [&](const Vec3d& start, const Tap* tap) {
          const Vec3d end = own_poles ? held_at(into.point, off_point_m(into), start) : into.point;
          const double length_m = flat_distance(start, end);
          if (length_m > rules.longest_m || length_m - worth_m - kPoleWorthM >= best_cost) return;
          if ((start.x - into.point.x) * heading_x + (start.y - into.point.y) * heading_y < least_cos * flat_distance(start, into.point)) return;
          // One that falls almost straight down the wall is worse than one a few metres longer.
          const double cost = std::max(length_m, 2.0 * (start.z - into.point.z) - length_m);
          options.push_back({cost - worth_m - (tap == nullptr ? kPoleWorthM : 0.0), length_m, &source,
                             entry, start, end, tap});
        };
        offer(held_at(source.axis, source.off_axis_m, into.point), nullptr);
        for (const std::vector<Tap>& taps : source.taps) {
          if (to_segment(into.point, taps.front().at, taps.back().at) - off_point_m(into) - worth_m >= best_cost) continue;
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
        const Vec3d& end = option.end;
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
    return best;
  };

  for (std::size_t index = 0; index < targets.size(); ++index) {
    const ServiceTarget& target = targets[index];
    if (target.entries.empty()) continue;
    std::optional<Option> best = best_of(index, false);
    if (!best.has_value() && std::ranges::any_of(target.entries, on_own_pole)) best = best_of(index, true);
    if (!best.has_value()) {
      plan.without.push_back(target.key);
      continue;
    }

    plan.choices.emplace(target.key, ServiceChoice{best->source->pole->id, best->entry});
    dress(plan, target, *best, drawn_from(target.key));
  }
  return plan;
}

} // namespace city::wire
