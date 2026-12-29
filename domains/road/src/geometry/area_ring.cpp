#include "area_ring.hpp"

#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace city::road::internal {
namespace {

constexpr double kStepRad = std::numbers::pi / 36.0;
constexpr double kLeastStepM = 0.2;
constexpr int kLeastSteps = 6;
constexpr double kStraightRad = 1e-4;

Vec2d left_of(Vec2d along) { return {-along.y, along.x}; }

bool sides_cross(Vec2d a, Vec2d b, Vec2d c, Vec2d d) {
  const auto turn = [](Vec2d from, Vec2d to, Vec2d at) {
    return cross(subtract(to, from), subtract(at, from));
  };
  return turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0;
}

} // namespace

namespace {

struct Arc {
  Vec2d tip{};
  double radius_m = 0.0;
};
struct Arcs {
  double turn_rad = 0.0;
  double half_tangent = 0.0;
  std::size_t round_lines = 0;
  std::vector<Arc> lines{};
  double before_m = 0.0;
  double after_m = 0.0;
};

// How far before and after the corner a line leaves its run.
double run_before(const RingCorner &corner, const Arcs &arcs, const Arc &arc) {
  return arc.radius_m * arcs.half_tangent - dot(subtract(arc.tip, corner.at), corner.before);
}
double run_after(const RingCorner &corner, const Arcs &arcs, const Arc &arc) {
  return arc.radius_m * arcs.half_tangent + dot(subtract(arc.tip, corner.at), corner.after);
}

Arcs arcs_of(const RingCorner &corner, double radius_m) {
  Arcs arcs{};
  arcs.turn_rad = std::atan2(cross(corner.before, corner.after),
                             dot(corner.before, corner.after));
  arcs.half_tangent = std::tan(std::abs(arcs.turn_rad) * 0.5);
  arcs.round_lines = corner.lines.size() - (corner.last_is_square ? 1 : 0);
  arcs.lines.reserve(corner.lines.size());
  const bool straight = std::abs(arcs.turn_rad) < kStraightRad;
  const auto depth_of = [](const RingLine &line) {
    return (line.before_m + line.after_m) * 0.5;
  };
  const double round_depth_m = depth_of(corner.lines[corner.round_at]);
  for (const RingLine &line : corner.lines) {
    if (straight) {
      arcs.lines.push_back(
          {add(corner.at, scale(left_of(corner.before), depth_of(line))), 0.0});
      continue;
    }
    const double sine = cross(corner.before, corner.after);
    const Vec2d tip = add(corner.at, add(scale(corner.before, -line.after_m / sine),
                                         scale(corner.after, line.before_m / sine)));
    const double inward_m = depth_of(line) - round_depth_m;
    arcs.lines.push_back(
        {tip, std::max(0.0, radius_m + (arcs.turn_rad > 0.0 ? -inward_m : inward_m))});
  }
  for (std::size_t index = 0; index < arcs.round_lines; ++index) {
    arcs.before_m = std::max(arcs.before_m, run_before(corner, arcs, arcs.lines[index]));
    arcs.after_m = std::max(arcs.after_m, run_after(corner, arcs, arcs.lines[index]));
  }
  return arcs;
}

} // namespace

TurnedCorner turn_corner(const RingCorner &corner) {
  const Arcs arcs = arcs_of(corner, corner.radius_m);
  const double turn_rad = arcs.turn_rad;
  TurnedCorner turned{arcs.before_m, arcs.after_m, {}};
  double longest_m = 0.0;
  for (std::size_t index = 0; index < arcs.round_lines; ++index)
    longest_m = std::max(longest_m, arcs.lines[index].radius_m * std::abs(turn_rad));
  const double asked = std::min(std::abs(turn_rad) / kStepRad, longest_m / kLeastStepM);
  const int half_steps = std::max(kLeastSteps / 2, static_cast<int>(std::ceil(asked * 0.5)));
  const int steps = 2 * half_steps;
  for (std::size_t index = 0; index < corner.lines.size(); ++index) {
    const RingLine &line = corner.lines[index];
    std::vector<Vec2d> points{
        add(add(corner.at, scale(corner.before, -turned.before_m)),
            scale(left_of(corner.before), line.before_m))};
    if (index >= arcs.round_lines) {
      // Beside the round lines, so that what lies between them is not skewed.
      const Arc &beside = arcs.lines[corner.round_at];
      const double from_m = std::max(0.0, run_before(corner, arcs, beside));
      const double to_m = std::max(0.0, run_after(corner, arcs, beside));
      for (int step = 0; step <= steps; ++step) {
        const double t = static_cast<double>(step - half_steps) / half_steps;
        points.push_back(t < 0.0 ? add(corner.at, scale(corner.before, t * from_m))
                                 : add(corner.at, scale(corner.after, t * to_m)));
      }
    } else {
      const Arc &arc = arcs.lines[index];
      const double side = turn_rad > 0.0 ? 1.0 : -1.0;
      const Vec2d begins =
          subtract(arc.tip, scale(corner.before, arc.radius_m * arcs.half_tangent));
      const Vec2d outward = scale(left_of(corner.before), -side * arc.radius_m);
      const Vec2d middle = subtract(begins, outward);
      for (int step = 0; step <= steps; ++step) {
        const double turned_rad = turn_rad * step / steps;
        const double cosine = std::cos(turned_rad);
        const double sine = std::sin(turned_rad);
        points.push_back(add(middle, Vec2d{outward.x * cosine - outward.y * sine,
                                           outward.x * sine + outward.y * cosine}));
      }
    }
    points.push_back(add(add(corner.at, scale(corner.after, turned.after_m)),
                         scale(left_of(corner.after), line.after_m)));
    turned.lines.push_back(std::move(points));
  }
  return turned;
}

std::optional<double> share_of_radius(const RingCorner *before,
                                      const RingCorner *after, double room_m) {
  constexpr double kSpareM = 1e-6;
  const auto taken_m = [&](double share) {
    return (before == nullptr ? 0.0 : arcs_of(*before, before->radius_m * share).after_m) +
           (after == nullptr ? 0.0 : arcs_of(*after, after->radius_m * share).before_m);
  };
  if (taken_m(1.0) <= room_m + kSpareM)
    return 1.0;
  if (taken_m(0.0) > room_m + kSpareM)
    return std::nullopt;
  double fits = 0.0;
  double fails = 1.0;
  for (int step = 0; step < 40; ++step) {
    const double middle = (fits + fails) * 0.5;
    (taken_m(middle) <= room_m ? fits : fails) = middle;
  }
  return fits;
}

double bay_step_m(const AreaBays &bays) {
  switch (bays.kind) {
  case AreaBayKind::kAngled:
    return bays.width_m / std::sin(bays.angle_rad);
  // The short face of a tooth is square to the vehicle, not to the edge.
  case AreaBayKind::kSawtooth:
    return bays.length_m / std::cos(bays.angle_rad);
  default:
    return bays.length_m;
  }
}

double bays_length_m(const AreaBays &bays) {
  const double leaning_m = bays.kind == AreaBayKind::kAngled
                               ? bays.length_m * std::cos(bays.angle_rad)
                               : 0.0;
  return bays.count * bay_step_m(bays) + leaning_m;
}

double ring_area_m2(const std::vector<Vec2d> &ring) {
  double twice = 0.0;
  for (std::size_t index = 0; index < ring.size(); ++index)
    twice += cross(ring[index], ring[(index + 1) % ring.size()]);
  return twice * 0.5;
}

bool ring_crosses_itself(const std::vector<Vec2d> &ring) {
  for (std::size_t a = 0; a < ring.size(); ++a) {
    for (std::size_t b = a + 2; b < ring.size(); ++b) {
      if (a == 0 && b + 1 == ring.size())
        continue;
      if (sides_cross(ring[a], ring[a + 1], ring[b], ring[(b + 1) % ring.size()]))
        return true;
    }
  }
  return false;
}

bool rings_cross(const std::vector<Vec2d> &a, const std::vector<Vec2d> &b) {
  for (std::size_t first = 0; first < a.size(); ++first) {
    for (std::size_t second = 0; second < b.size(); ++second) {
      if (sides_cross(a[first], a[(first + 1) % a.size()], b[second],
                      b[(second + 1) % b.size()]))
        return true;
    }
  }
  return false;
}

bool ring_holds(const std::vector<Vec2d> &ring, Vec2d point) {
  bool inside = false;
  for (std::size_t index = 0; index < ring.size(); ++index) {
    const Vec2d &a = ring[index];
    const Vec2d &b = ring[(index + 1) % ring.size()];
    if ((a.y > point.y) != (b.y > point.y) &&
        point.x < a.x + (b.x - a.x) * (point.y - a.y) / (b.y - a.y))
      inside = !inside;
  }
  return inside;
}

} // namespace city::road::internal
