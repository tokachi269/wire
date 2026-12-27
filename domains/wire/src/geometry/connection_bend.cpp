#include "connection_bend.hpp"

#include <algorithm>
#include <ranges>
#include <cmath>

namespace city::wire {
namespace {

double middle_weight(double t) {
  const double w = 4.0 * t * (1.0 - t);
  return w * w * w;
}

} // namespace

std::vector<Vec3d> connection_bend(const Vec3d& start, const Vec3d& start_tangent,
                                   const Vec3d& end, const Vec3d& end_tangent,
                                   const CableTemplate& cable, const Vec3d& bow, double peak) {
  const double chord = Length(end - start);
  if (chord <= kLengthToleranceM) return {start, end};
  const double reach = std::min(chord * 0.48, 0.25 * std::max(cable.min_bend_radius_m, chord * 0.2) *
                                                    std::sqrt(std::clamp(cable.bend_stiffness, 0.25, 3.0)));
  // Six Bezier controls. The two handle intervals at each end are equal and collinear,
  // so the conductor starts bending gradually at the joint.
  const Vec3d a = ScaleVec(start_tangent, reach);
  const Vec3d b = ScaleVec(end_tangent, -reach);
  const double exponent = 3.0 / std::min(peak, 1.0 - peak);
  const int segments = static_cast<int>(std::clamp(std::ceil(chord / 0.016), 8.0, 64.0));
  std::vector<Vec3d> samples;
  samples.reserve(segments + 1);
  for (int index = 0; index <= segments; ++index) {
    const double t = static_cast<double>(index) / segments;
    const double u = 1.0 - t;
    const double blend = t*t*t * (10.0 - 15.0*t + 6.0*t*t);
    const Vec3d handles = ScaleVec(a, u*u * (1.0 + 3.0*t)) + ScaleVec(b, t*t * (1.0 + 3.0*u));
    const double weight = peak == 0.5 ? middle_weight(t) :
        std::pow(t / peak, peak * exponent) * std::pow(u / (1.0 - peak), (1.0 - peak) * exponent);
    samples.push_back(start + ScaleVec(end - start, blend) + ScaleVec(handles, 5.0*t*u) + ScaleVec(bow, weight));
  }
  return samples;
}

void clear_pole_shaft(std::vector<Vec3d>& samples, const PoleFrame& frame, double clearance) {
  if (samples.size() < 3) return;
  const auto radial = [&](const Vec3d& p) {
    const Vec3d d = p - frame.origin;
    return d - ScaleVec(frame.up, Dot(d, frame.up));
  };
  const double nearest = std::ranges::min(samples | std::views::transform([&](const Vec3d& p) { return Length(radial(p)); }));
  const double radius = std::min({clearance, Length(radial(samples.front())), Length(radial(samples.back()))});
  if (nearest >= radius) return;
  Vec3d side = Cross(frame.up, samples.back() - samples.front());
  if (!Normalize(&side)) side = frame.lateral;
  // Displace the whole bend smoothly, preserving its grips and their tangents.
  const double last = static_cast<double>(samples.size() - 1);
  const auto shift_toward = [&](const Vec3d& way) {
    double shift = 0.0;
    for (std::size_t i = 1; i + 1 < samples.size(); ++i) {
      const Vec3d r = radial(samples[i]);
      const double along = Dot(r, way);
      const double beside = Dot(r, r) - along * along;
      if (beside >= radius * radius) continue;
      shift = std::max(shift, (std::sqrt(radius * radius - beside) - along) / middle_weight(i / last));
    }
    return shift;
  };
  // Round whichever side of the shaft is less out of its way.
  const double left = shift_toward(side);
  const double right = shift_toward(ScaleVec(side, -1.0));
  const double shift = left <= right ? left : -right;
  for (std::size_t i = 1; i + 1 < samples.size(); ++i)
    samples[i] = samples[i] + ScaleVec(side, shift * middle_weight(i / last));
}

} // namespace city::wire
