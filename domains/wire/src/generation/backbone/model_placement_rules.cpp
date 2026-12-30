#include "model_placement_rules.hpp"

#include "city/wire/coord_utils.hpp"
#include "city/wire/support/numeric_tolerances.hpp"

#include <algorithm>
#include <cmath>

namespace city::wire::generation::backbone {
namespace {

constexpr double kPi = 3.14159265358979323846;

double yaw_deg_from_xy(const Vec3d& direction) {
  return std::atan2(direction.y, direction.x) * (180.0 / kPi);
}

} // namespace

std::vector<ModelPlacementRule> placement_rules_from_bundle_template(const BundleTemplate& bundle_template) {
  std::vector<ModelPlacementRule> out{};
  if (bundle_template.row_fixture_assembly_id != kInvalidModelAssemblyTemplateId) {
    ModelPlacementRule rule{};
    rule.kind = ModelPlacementRuleKind::kAtRow;
    rule.assembly_id = bundle_template.row_fixture_assembly_id;
    out.push_back(rule);
  }
  if (bundle_template.endpoint_fixture_assembly_id != kInvalidModelAssemblyTemplateId) {
    ModelPlacementRule rule{};
    rule.kind = ModelPlacementRuleKind::kAtEndpoint;
    rule.assembly_id = bundle_template.endpoint_fixture_assembly_id;
    out.push_back(rule);
  }
  return out;
}

bool inline_sits_at_end(double draw, bool starts_at_pole, bool ends_at_pole) {
  return ends_at_pole && (draw > 0.0 || !starts_at_pole);
}

std::optional<double> inline_placement(const BundleTemplate& bundle, double length_m, double draw,
                                       bool starts_at_pole, bool ends_at_pole) {
  if (bundle.inline_min_span_m <= 0.0 || length_m < bundle.inline_min_span_m) return std::nullopt;
  const double clamped = std::clamp(draw, -1.0, 1.0);
  if (bundle.inline_distance_m > 0.0) {
    // Tied to the pole it serves, so the draw only lengthens its own reach.
    if (!starts_at_pole && !ends_at_pole) return std::nullopt;
    const double reach = std::min(bundle.inline_distance_m * (1.0 + 0.5 * std::abs(clamped)), length_m * 0.4);
    return inline_sits_at_end(clamped, starts_at_pole, ends_at_pole) ? length_m - reach : reach;
  }
  const double t = std::clamp(bundle.inline_fraction, 0.0, 1.0);
  // The draw only moves it within the room it has to the nearer end, so it can
  // never leave the span however far the draw goes.
  return (t + clamped * std::min(t, 1.0 - t) * 0.5) * length_m;
}

std::vector<SpanAnchorFrame> interval_anchor_frames(const Vec3d& start,
                                                    const Vec3d& end,
                                                    double spacing_m,
                                                    double phase_m,
                                                    ModelPlacementOrientationPolicy orientation) {
  std::vector<SpanAnchorFrame> out{};
  const Vec3d delta = end - start;
  const double length = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
  if (!std::isfinite(length) || length <= kLengthToleranceM || !std::isfinite(spacing_m) || spacing_m <= kLengthToleranceM ||
      !std::isfinite(phase_m)) {
    return out;
  }
  const double first = phase_m < 0.0 ? std::fmod(phase_m, spacing_m) + spacing_m : std::fmod(phase_m, spacing_m);
  for (double distance = first; distance <= length + kLengthToleranceM; distance += spacing_m) {
    SpanAnchorFrame frame{};
    frame.t = std::clamp(distance / length, 0.0, 1.0);
    frame.transform.position = start + ScaleVec(delta, frame.t);
    if (orientation == ModelPlacementOrientationPolicy::kAlignTangent) {
      frame.transform.rotation_euler_deg.z = yaw_deg_from_xy(delta);
    }
    out.push_back(frame);
  }
  return out;
}

} // namespace city::wire::generation::backbone
