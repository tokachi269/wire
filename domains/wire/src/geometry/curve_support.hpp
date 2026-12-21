#pragma once

#include "city/wire/span_layout_types.hpp"
#include "city/wire/detail_curve.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include <algorithm>

namespace city::wire {

struct Span;
// Both saved attachments and derived fittings cut the displayed line in metres.
inline CurveLengthInterval attachment_interval(double length, double center_m, const Vec3d& a, const Vec3d& b) {
  const double center = std::clamp(center_m, 0.0, length);
  return {std::clamp(center + std::min(a.x, b.x), 0.0, length),
          std::clamp(center + std::max(a.x, b.x), 0.0, length)};
}

inline bool attachment_intervals_overlap(const CurveLengthInterval& a, const CurveLengthInterval& b) {
  return std::min(a.end_m, b.end_m) - std::max(a.start_m, b.start_m) > kGeometryToleranceM;
}

struct Bundle;
struct BundleTemplate;
struct Port;

[[nodiscard]] bool build_attachment_frame(const Vec3d& tangent, Vec3d* forward, Vec3d* lateral, Vec3d* up);

[[nodiscard]] Vec3d attachment_local_to_world(const Vec3d& origin, const Vec3d& forward, const Vec3d& lateral,
                                             const Vec3d& up, const Vec3d& local);

[[nodiscard]] bool resolve_attachment_socket_pair(const AttachmentTemplate& attachment_template,
                                                  const AttachmentSocketTemplate** out_a,
                                                  const AttachmentSocketTemplate** out_b,
                                                  const AttachmentInternalPathTemplate** out_internal_path);

[[nodiscard]] BackboneFlowKind span_layout_flow_kind_for_span(const Span& span, const Port& port_a,
                                                              const Port& port_b);

[[nodiscard]] CurveEndpointMode curve_endpoint_mode_for_attachment_style(CableAttachmentStyleHint attachment_style,
                                                                         const Bundle* bundle,
                                                                         const BundleTemplate* bundle_template);

} // namespace city::wire
