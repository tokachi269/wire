#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "city/wire/types.hpp"

/** Seen from above: no z is read. */
namespace city::wire {

inline double flat_distance(const Vec3d& a, const Vec3d& b) { return std::hypot(a.x - b.x, a.y - b.y); }

inline bool inside(const std::vector<Vec3d>& ring, double x, double y) {
  bool in = false;
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const Vec3d& a = ring[i];
    const Vec3d& b = ring[j];
    if ((a.y > y) != (b.y > y) && x < a.x + (y - a.y) / (b.y - a.y) * (b.x - a.x)) in = !in;
  }
  return in;
}

inline double to_segment(const Vec3d& p, const Vec3d& a, const Vec3d& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double size = dx * dx + dy * dy;
  const double t = size > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / size, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

inline bool cross(const Vec3d& a, const Vec3d& b, const Vec3d& c, const Vec3d& d) {
  const auto side = [](const Vec3d& p, const Vec3d& q, const Vec3d& r) {
    return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
  };
  return side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0;
}

inline double to_outline(const Vec3d& a, const Vec3d& b, const std::vector<Vec3d>& ring) {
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

} // namespace city::wire
