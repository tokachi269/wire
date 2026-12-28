#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::roadside {
namespace {

constexpr double kPoleRadiusM = 0.19;
constexpr double kKerbTopM = 0.2;
// Off the kerb by this much where the walkway is wide enough to spare it.
constexpr double kClearOfKerbM = 0.25;
constexpr double kWideWalkwayM = 3.0;

} // namespace

std::optional<Spot> spot_beside(const EdgeLine& edge, double x, double y) {
  double nearest_m = std::numeric_limits<double>::infinity();
  std::optional<Spot> spot{};
  for (std::size_t index = 1; index < edge.points.size(); ++index) {
    const Point& a = edge.points[index - 1];
    const Point& b = edge.points[index];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_m = std::hypot(dx, dy);
    if (length_m <= 0.0) continue;
    const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / (length_m * length_m), 0.0, 1.0);
    const double off_x = x - a.x - dx * t;
    const double off_y = y - a.y - dy * t;
    const double off_m = std::hypot(off_x, off_y);
    if (off_m >= nearest_m) continue;
    nearest_m = off_m;
    const double to_left = dx * off_y - dy * off_x;
    const bool inward = edge.key.side == Side::kRight ? to_left > 0.0 : to_left < 0.0;
    spot = Spot{edge.along_m[index - 1] + (edge.along_m[index] - edge.along_m[index - 1]) * t,
                inward ? off_m : -off_m};
  }
  return spot;
}

std::optional<Point> place_of(const Standing& standing, const EdgeLine& edge) {
  if (edge.points.size() < 2 || standing.at.value_m > edge.road_length_m) return std::nullopt;
  const double along = std::clamp(standing.at.from == End::kStart
                                      ? standing.at.value_m
                                      : edge.road_length_m - standing.at.value_m,
                                  edge.along_m.front(), edge.along_m.back());
  std::size_t index = 1;
  while (index + 1 < edge.along_m.size() && edge.along_m[index] < along) ++index;
  const Point& a = edge.points[index - 1];
  const Point& b = edge.points[index];
  const double span = edge.along_m[index] - edge.along_m[index - 1];
  const double t = span <= 0.0 ? 0.0 : (along - edge.along_m[index - 1]) / span;
  const double length_m = std::hypot(b.x - a.x, b.y - a.y);
  if (length_m <= 0.0) return std::nullopt;
  const double inset = edge.key.side == Side::kRight ? standing.inset_m : -standing.inset_m;
  return Point{a.x + (b.x - a.x) * t - (b.y - a.y) / length_m * inset,
               a.y + (b.y - a.y) * t + (b.x - a.x) / length_m * inset,
               a.z + (b.z - a.z) * t};
}

std::vector<double> pole_insets(double walkway_m) {
  std::vector<double> insets{kPoleRadiusM};
  const double at_kerb =
      walkway_m - kPoleRadiusM - (walkway_m >= kWideWalkwayM ? kClearOfKerbM : kKerbTopM);
  if (at_kerb > kPoleRadiusM) insets.push_back(at_kerb);
  return insets;
}

} // namespace city::roadside
