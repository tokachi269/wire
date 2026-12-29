#pragma once

#include "city/wire/core_state.hpp"

#include <optional>
#include <unordered_map>

namespace city::wire::generation::backbone {

struct path_sample {
  Vec3d point{};
  Vec3d tangent{1.0, 0.0, 0.0};
};

// Distance along the polyline actually drawn, clamped to its ends.
path_sample sample_at_distance(const std::vector<Vec3d>& samples, double distance);

struct SpanVisualAssemblyEndpoints {
  Vec3d start{};
  Vec3d end{};
};

using SpanVisualAssemblyEndpointMap =
    std::unordered_map<ObjectId, SpanVisualAssemblyEndpoints>;

// Resolved once per visual build from the Bundle itself, never from a Span, so a
// cable keeps the same gauge and section on every span it crosses.
struct RouteSection {
  int member_count = 1;
  double gauge_spread = 0.0;
  // Above one for a trunk: a single cable of many pairs, hung in rings.
  double trunk_gauge = 1.0;
  double spread_scale = 0.0;
  double twist_rad = 0.0;
  std::uint64_t key = 0;

  [[nodiscard]] bool is_trunk() const { return trunk_gauge > 1.0; }
};
using RouteMemberCounts = std::unordered_map<ObjectId, RouteSection>;
// Only returns an override when a generated bundle differs from its template.
[[nodiscard]] std::optional<RouteSection> route_member_count(const CoreView& view, ObjectId bundle_id);

// Names a cable by its place in the route, so a rebuild draws it the same.
[[nodiscard]] std::uint64_t cable_key(const CoreState& state, ObjectId bundle_id, std::size_t lane_index);

// What a cable is left long by where it crosses a pole. Zero for a cable that
// is under tension itself, which then has no slack anywhere along its span.
[[nodiscard]] double template_connection_slack(const CoreState& state, BundleTemplateId template_id);
struct CrossingSlack {
  double drop_m = 0.0;
  // Where the drop goes, as long as it is deep. A loop is pushed off the pole
  // it crosses, so it does not hang straight down.
  Vec3d fall{};
  // Moves the lowest point off the middle, -1..1.
  double lean = 0.0;
  // How much the loop turns in all, for choosing how finely to draw it.
  double turn_rad = 0.0;
};
[[nodiscard]] CrossingSlack crossing_slack(const CoreState& state, const VisualCurvePart& crossing);
void hang_crossing(const CrossingSlack& slack, std::vector<Vec3d>* samples);

void apply_support_wire_appearance(const CoreState& state, VisualCurvePart* part);
void append_connection_members(const RouteMemberCounts& counts, const SpanVisualAssemblyTemplate& settings,
                               const VisualCurvePart& center,
                               EditRows<VisualCurvePart>* parts);

// Resolves center-path variation and visual members from each source logical span.
// Endpoint input comes from the same placed layout consumed by body construction.
// It does not create or modify authoritative objects.
void apply_span_visual_assemblies(const CoreState& state, const RouteMemberCounts& counts,
                                  const SpanVisualAssemblyEndpointMap& member_endpoints,
                                  VisualCurvePartCache* cache);

} // namespace city::wire::generation::backbone
