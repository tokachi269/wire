#include "connection_bend.hpp"

#include <algorithm>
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
  const auto closest = std::min_element(samples.begin(), samples.end(), [&](const Vec3d& a, const Vec3d& b) {
    return Length(radial(a)) < Length(radial(b));
  });
  const double radius = std::min({clearance, Length(radial(samples.front())), Length(radial(samples.back()))});
  if (Length(radial(*closest)) >= radius) return;
  Vec3d side = radial(*closest);
  if (!Normalize(&side)) {
    side = Cross(frame.up, samples.back() - samples.front());
    if (!Normalize(&side)) side = frame.lateral;
  }
  // Displace the whole bend smoothly, preserving its grips and their tangents.
  double shift = 0.0;
  const double last = static_cast<double>(samples.size() - 1);
  for (std::size_t i = 1; i + 1 < samples.size(); ++i) {
    const Vec3d r = radial(samples[i]);
    if (Length(r) >= radius) continue;
    const double along = Dot(r, side);
    const double needed = std::sqrt(std::max(0.0, radius*radius - Dot(r, r) + along*along)) - along;
    shift = std::max(shift, needed / middle_weight(i / last));
  }
  shift = std::min(shift, radius * 2.0);
  for (std::size_t i = 1; i + 1 < samples.size(); ++i)
    samples[i] = samples[i] + ScaleVec(side, shift * middle_weight(i / last));
}

} // namespace city::wire
