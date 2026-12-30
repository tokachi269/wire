#include "span_visual_assembly.hpp"

#include "city/wire/core_view.hpp"
#include "city/wire/variation.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/coord_utils.hpp"
#include "../../geometry/detail_curve_postprocess.hpp"
#include "../../state/port_placement.hpp"
#include "../../support/hash_mix.hpp"
#include "out.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace city::wire::generation::backbone {
namespace {

constexpr std::uint64_t kTrunkTopic = 0x5452554e4bull;
constexpr double kTrunkShare = 0.45;
constexpr double kLeastTrunkGauge = 2.1;
constexpr double kMostTrunkGauge = 3.6;
// Rings used to gather lines on shared poles are 60 mm across inside.
constexpr double kLeastRingRadiusM = 0.030;
constexpr double kRingClearanceM = 0.006;

// 0..1 from a hash, for pushes that only ever go one way.
double unit_fraction(std::uint64_t seed) {
  return static_cast<double>(support::splitmix64(seed) >> 11) * (1.0 / 9007199254740992.0);
}

} // namespace

std::optional<RouteSection> route_member_count(const CoreView& view, ObjectId bundle_id) {
  const auto* bundle = view.bundles().find(bundle_id);
  if (!bundle) return std::nullopt;
  const auto found = view.bundle_templates().find(bundle->bundle_template_id);
  if (found == view.bundle_templates().end()) return std::nullopt;
  const auto& tpl = found->second;
  const auto& section = tpl.span_visual_assembly;
  const int base = section.visual_member_count;
  // High voltage is standardised: same conductor, same three positions.
  if (tpl.category == ConnectionCategory::kHighVoltage) return std::nullopt;

  RouteSection out{};
  out.key = bundle->placement_key;
  out.member_count = base;
  if (base > 1) {
    const int spread = std::min(2, base - 1);
    const auto draw = support::splitmix64(out.key) % (2 * spread + 1);
    out.member_count = base - spread + static_cast<int>(draw);
  }

  const VariationSettings& settings = view.variation_settings();
  VariationContext context{};
  // No pole and no world position: this is what must survive crossing a span.
  context.flow_key = out.key;
  context.local_key = support::hash_combine(out.key, 0x47415547ull);
  const double draw = EvaluateHierarchicalVariation(settings, context).final_value;
  // A power conductor is sized to one load. A telecom line is anything from a
  // drop wire to a trunk of many pairs.
  constexpr double kPowerGaugeSpread = 1.0;
  constexpr double kTelecomGaugeSpread = 3.5;
  out.gauge_spread = !settings.enabled ? 0.0
      : settings.cable_gauge_variation_scale *
            (tpl.category == ConnectionCategory::kLowVoltage ? kPowerGaugeSpread : kTelecomGaugeSpread);
  // Members only ever move away from the section centre, so a looser bundle can
  // never close the clearance its spacing already guarantees.
  out.spread_scale = std::abs(draw) * settings.section_spread_variation_scale;
  if (settings.enabled && section.support_path_enabled && base > 1 &&
      unit_fraction(support::hash_combine(out.key, kTrunkTopic)) < kTrunkShare) {
    out.member_count = 1;
    out.gauge_spread = 0.0;
    out.trunk_gauge = std::lerp(kLeastTrunkGauge, kMostTrunkGauge,
                                unit_fraction(support::hash_combine(out.key, kTrunkTopic + 1)));
  }
  out.twist_rad = draw * settings.section_twist_variation_scale;
  return out;
}

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

Vec3d unit_or(const Vec3d& value, const Vec3d& fallback) {
  // R5 fallback: legitimate degenerate visual sampling. Support/helix visuals keep finite frames for clamped samples.
  const double length = Length(value);
  return length > kLengthToleranceM ? ScaleVec(value, 1.0 / length) : fallback;
}

AABBd bounds_for(const std::vector<Vec3d>& points) {
  AABBd bounds{};
  if (points.empty()) return bounds;
  bounds.min = points.front();
  bounds.max = points.front();
  for (const Vec3d& point : points) {
    bounds.min.x = std::min(bounds.min.x, point.x); bounds.min.y = std::min(bounds.min.y, point.y); bounds.min.z = std::min(bounds.min.z, point.z);
    bounds.max.x = std::max(bounds.max.x, point.x); bounds.max.y = std::max(bounds.max.y, point.y); bounds.max.z = std::max(bounds.max.z, point.z);
  }
  return bounds;
}

} // namespace

path_sample sample_at_distance(const std::vector<Vec3d>& samples, double target) {
  if (samples.empty()) return {};
  if (samples.size() == 1) return {samples.front(), {}};
  target = std::max(0.0, target);
  double accumulated = 0.0;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const Vec3d segment = samples[i] - samples[i - 1];
    const double length = Length(segment);
    if (target <= accumulated + length || i + 1 == samples.size()) {
      const double fraction = length <= kLengthToleranceM ? 0.0 : (target - accumulated) / length;
      return {samples[i - 1] + ScaleVec(segment, std::clamp(fraction, 0.0, 1.0)),
              unit_or(segment, {1.0, 0.0, 0.0})};
    }
    accumulated += length;
  }
  return {samples.back(), {}};
}

namespace {

path_sample sample_normalized(const std::vector<Vec3d>& samples, double t) {
  return sample_at_distance(samples, PolylineLength(samples) * std::clamp(t, 0.0, 1.0));
}

void frame_for(const Vec3d& tangent, Vec3d* lateral, Vec3d* up) {
  *lateral = unit_or(Cross({0.0, 0.0, 1.0}, tangent), {0.0, 1.0, 0.0});
  *up = unit_or(Cross(tangent, *lateral), {0.0, 0.0, 1.0});
}

Vec3d projected_offset(const Vec3d& point, const path_sample& support) {
  const Vec3d raw = point - support.point;
  return raw - ScaleVec(support.tangent, Dot(raw, support.tangent));
}

double top_inset(const VisualCurvePart& support, double clearance) {
  return support.wire_radius_m * 2.0 + clearance;
}

double required_member_radius(const VisualCurvePart& support, const VisualCurvePart& member,
                              double clearance) {
  return support.wire_radius_m + member.wire_radius_m + clearance;
}

std::vector<Vec3d> place_bundle_below_support(
    const VisualCurvePart& support, const std::vector<VisualCurvePart*>& members,
    std::size_t sample_index, const path_sample& anchor, double clearance) {
  std::vector<Vec3d> offsets{};
  offsets.reserve(members.size());
  Vec3d centroid{};
  for (const VisualCurvePart* member : members) {
    Vec3d offset = projected_offset(member->samples[sample_index], anchor);
    offsets.push_back(offset);
    centroid = centroid + offset;
  }
  centroid = ScaleVec(centroid, 1.0 / static_cast<double>(members.size()));
  double separation_scale = 1.0;
  for (std::size_t a = 0; a < offsets.size(); ++a) {
    for (std::size_t b = a + 1; b < offsets.size(); ++b) {
      const double separation = Length(offsets[a] - offsets[b]);
      const double required = members[a]->wire_radius_m + members[b]->wire_radius_m;
      if (separation > kLengthToleranceM) {
        separation_scale = std::max(separation_scale, required / separation);
      }
    }
  }
  if (separation_scale > 1.0) {
    for (Vec3d& offset : offsets) {
      offset = centroid + ScaleVec(offset - centroid, separation_scale);
    }
  }
  Vec3d lateral{};
  Vec3d up{};
  frame_for(anchor.tangent, &lateral, &up);
  double required_drop = 0.0;
  for (std::size_t index = 0; index < members.size(); ++index) {
    required_drop = std::max(required_drop,
        Dot(offsets[index] - centroid, up) +
        required_member_radius(support, *members[index], clearance));
  }
  const double shift = std::max(0.0, Dot(centroid, up) + required_drop);
  for (Vec3d& offset : offsets) offset = offset - ScaleVec(up, shift);
  return offsets;
}

bool members_fit_radius(const VisualCurvePart& support, const std::vector<VisualCurvePart*>& members,
                        double clearance, double radius) {
  const double inset = top_inset(support, clearance);
  if (radius + kLengthToleranceM < inset || members.empty()) return false;
  std::size_t sample_count = members.front()->samples.size();
  for (const VisualCurvePart* member : members) {
    sample_count = std::min(sample_count, member->samples.size());
  }
  for (std::size_t index = 0; index < sample_count; ++index) {
    const double t = sample_count < 2 ? 0.0 :
        static_cast<double>(index) / static_cast<double>(sample_count - 1);
    const path_sample anchor = sample_normalized(support.samples, t);
    Vec3d lateral{};
    Vec3d up{};
    frame_for(anchor.tangent, &lateral, &up);
    const std::vector<Vec3d> offsets = place_bundle_below_support(
        support, members, index, anchor, clearance);
    const Vec3d axis = anchor.point - ScaleVec(up, radius - inset);
    for (std::size_t member_index = 0; member_index < members.size(); ++member_index) {
      if (Length(anchor.point + offsets[member_index] - axis) +
              required_member_radius(support, *members[member_index], clearance) >
          radius + kLengthToleranceM) {
        return false;
      }
    }
  }
  return true;
}

double auto_fit_radius(const VisualCurvePart& support, const std::vector<VisualCurvePart*>& members,
                       double clearance) {
  double low = std::max(0.01, top_inset(support, clearance));
  double high = low;
  while (!members_fit_radius(support, members, clearance, high)) high *= 2.0;
  for (int iteration = 0; iteration < 32; ++iteration) {
    const double middle = (low + high) * 0.5;
    if (members_fit_radius(support, members, clearance, middle)) high = middle;
    else low = middle;
  }
  return high + kLengthToleranceM;
}

double smoothstep(double value) {
  value = std::clamp(value, 0.0, 1.0);
  return value * value * (3.0 - 2.0 * value);
}

double endpoint_envelope(double distance, double total, double trim) {
  if (trim <= kLengthToleranceM) return 1.0;
  return smoothstep(std::min(distance / trim, (total - distance) / trim));
}

struct cross_section_offset {
  double lateral = 0.0;
  double up = 0.0;
};

std::vector<cross_section_offset> compact_cross_section(int count, double spacing) {
  std::vector<cross_section_offset> offsets{};
  offsets.reserve(static_cast<std::size_t>(count));
  if (count <= 1) {
    offsets.push_back({});
    return offsets;
  }
  if (count == 2) {
    offsets.push_back({-spacing * 0.5, 0.0});
    offsets.push_back({spacing * 0.5, 0.0});
    return offsets;
  }
  if (count == 3) {
    const double radius = spacing / std::sqrt(3.0);
    for (int index = 0; index < count; ++index) {
      const double angle = -kTwoPi * 0.25 + kTwoPi * static_cast<double>(index) / 3.0;
      offsets.push_back({std::cos(angle) * radius, std::sin(angle) * radius});
    }
    return offsets;
  }
  if (count == 4) {
    for (const double up : {-spacing * 0.5, spacing * 0.5}) {
      for (const double lateral : {-spacing * 0.5, spacing * 0.5}) {
        offsets.push_back({lateral, up});
      }
    }
    return offsets;
  }

  // Five or more members use one compact deterministic ring. This is intentionally not a packing solver.
  const double radius = spacing / (2.0 * std::sin(3.14159265358979323846 /
                                                  static_cast<double>(count)));
  for (int index = 0; index < count; ++index) {
    const double angle = -kTwoPi * 0.25 + kTwoPi * static_cast<double>(index) /
        static_cast<double>(count);
    offsets.push_back({std::cos(angle) * radius, std::sin(angle) * radius});
  }
  return offsets;
}

std::vector<VisualCurvePart> make_visual_members(
    const RouteMemberCounts& counts, const SpanVisualAssemblyTemplate& settings,
    const VisualCurvePart& center) {
  const auto it = counts.find(center.source_bundle_id);
  const RouteSection section = it == counts.end()
      ? RouteSection{.member_count = settings.visual_member_count}
      : it->second;
  const int count = section.member_count;
  // Change gauge and pitch together, keeping the compact section's clearance.
  const double scale = std::clamp(std::sqrt(static_cast<double>(count) / settings.visual_member_count),
                                  0.75, 1.25);
  std::vector<double> radii(static_cast<std::size_t>(count));
  for (std::size_t index = 0; index < radii.size(); ++index) {
    const double draw = unit_fraction(support::hash_combine(section.key, 0x47415547ull + index)) * 2.0 - 1.0;
    radii[index] = center.wire_radius_m *
        (section.is_trunk() ? section.trunk_gauge : scale * ScaleFromDraw(draw, section.gauge_spread));
  }
  const double spacing = count < 2 ? 0.0 :
      std::max(*std::ranges::max_element(radii) * 2.0 + kLengthToleranceM,
               settings.visual_member_spacing_m * scale);
  std::vector<VisualCurvePart> members(
      static_cast<std::size_t>(count), center);
  // The cable is the same one, but it is dressed again at every span: it leaves
  // one pole a little wider and more turned than it left the last. Keyed on the
  // ground the span crosses, so a rebuild dresses it the same way and raising
  // the row it hangs from does not deal it a new one.
  std::uint64_t span_key = section.key;
  if (!center.samples.empty()) {
    const Vec3d middle = ScaleVec(center.samples.front() + center.samples.back(), 0.5);
    for (const double component : {middle.x, middle.y}) {
      const double held = std::round(component * 20.0) / 20.0;
      span_key = support::hash_combine(span_key, std::bit_cast<std::uint64_t>(held == 0.0 ? 0.0 : held));
    }
  }
  std::vector<cross_section_offset> offsets = compact_cross_section(count, spacing);
  for (int member_index = 0; member_index < count; ++member_index) {
    VisualCurvePart& member = members[static_cast<std::size_t>(member_index)];
    member.wire_radius_m = radii[static_cast<std::size_t>(member_index)];
    member.section_count = static_cast<std::size_t>(count);
    member.section_key.instance_index = static_cast<std::size_t>(member_index);
    cross_section_offset& offset = offsets[static_cast<std::size_t>(member_index)];
    const double reach = std::hypot(offset.lateral, offset.up);
    if (reach <= kLengthToleranceM || section.spread_scale <= 0.0) continue;
    const double push = 1.0 + section.spread_scale *
        unit_fraction(support::hash_combine(span_key,
                                            static_cast<std::uint64_t>(member_index)));
    offset.lateral *= push;
    offset.up *= push;
  }
  const double twist_rad = section.twist_rad * (unit_fraction(span_key) * 2.0 - 1.0);

  for (std::size_t sample_index = 0; sample_index < center.samples.size();
       ++sample_index) {
    const Vec3d tangent = sample_index + 1 < center.samples.size()
        ? unit_or(center.samples[sample_index + 1] -
                      center.samples[sample_index], {1.0, 0.0, 0.0})
        : unit_or(center.samples[sample_index] -
                      center.samples[sample_index - 1], {1.0, 0.0, 0.0});
    Vec3d lateral{};
    Vec3d up{};
    frame_for(tangent, &lateral, &up);
    if (twist_rad != 0.0 && center.samples.size() > 1) {
      // Zero at both ends so the members still arrive at their fitting square on.
      const double t = static_cast<double>(sample_index) /
                       static_cast<double>(center.samples.size() - 1);
      const double angle = twist_rad * std::sin(3.14159265358979323846 * t);
      const Vec3d turned_lateral = ScaleVec(lateral, std::cos(angle)) + ScaleVec(up, std::sin(angle));
      up = ScaleVec(up, std::cos(angle)) - ScaleVec(lateral, std::sin(angle));
      lateral = turned_lateral;
    }
    for (int member_index = 0; member_index < count; ++member_index) {
      const cross_section_offset& offset =
          offsets[static_cast<std::size_t>(member_index)];
      VisualCurvePart& member = members[static_cast<std::size_t>(member_index)];
      member.samples[sample_index] = center.samples[sample_index] +
          ScaleVec(lateral, offset.lateral) + ScaleVec(up, offset.up);
    }
  }
  for (VisualCurvePart& member : members) {
    member.boundary_a = member.samples.front();
    member.boundary_b = member.samples.back();
    member.bounds = bounds_for(member.samples);
  }
  return members;
}

void contain_members(const VisualCurvePart& support, const SpanVisualAssemblyTemplate& settings,
                     const std::vector<VisualCurvePart*>& members, double radius) {
  if (members.empty()) return;
  const double inset = top_inset(support, settings.helix_clearance_m);
  std::vector<std::vector<Vec3d>> original{};
  original.reserve(members.size());
  std::size_t sample_count = members.front()->samples.size();
  for (const VisualCurvePart* member : members) {
    original.push_back(member->samples);
    sample_count = std::min(sample_count, member->samples.size());
  }
  const double member_length = PolylineLength(original.front());
  for (std::size_t index = 0; index < sample_count; ++index) {
    const double t = sample_count < 2 ? 0.0 :
        static_cast<double>(index) / static_cast<double>(sample_count - 1);
    const double member_distance = member_length * t;
    const path_sample anchor = sample_normalized(support.samples, t);
    Vec3d lateral{};
    Vec3d up{};
    frame_for(anchor.tangent, &lateral, &up);
    const Vec3d axis = anchor.point - ScaleVec(up, radius - inset);
    const std::vector<Vec3d> offsets = place_bundle_below_support(
        support, members, index, anchor, settings.helix_clearance_m);
    const double envelope = endpoint_envelope(
        member_distance, member_length, settings.endpoint_trim_m);
    for (std::size_t member_index = 0; member_index < members.size(); ++member_index) {
      VisualCurvePart* member = members[member_index];
      Vec3d radial = anchor.point + offsets[member_index] - axis;
      const double limit = std::max(0.0, radius - required_member_radius(
          support, *member, settings.helix_clearance_m));
      const double radial_length = Length(radial);
      if (radial_length > limit && radial_length > kLengthToleranceM) {
        radial = ScaleVec(radial, limit / radial_length);
      }
      const Vec3d contained = axis + radial;
      member->samples[index] = original[member_index][index] +
          ScaleVec(contained - original[member_index][index], envelope);
    }
  }
  for (VisualCurvePart* member : members) {
    member->boundary_a = member->samples.front();
    member->boundary_b = member->samples.back();
    member->bounds = bounds_for(member->samples);
  }
}

VisualCurvePart make_helix_part(const VisualCurvePart& support, const SpanVisualAssemblyTemplate& settings,
                                double radius) {
  VisualCurvePart helix = support;
  helix.supplemental_kind = VisualSupplementalKind::kHelix;
  helix.resolved_helix_radius_m = radius;
  helix.samples.clear();
  const double support_length = PolylineLength(support.samples);
  const double trim = std::min(settings.endpoint_trim_m, support_length * 0.5);
  const double visible = support_length - trim * 2.0;
  if (visible <= kLengthToleranceM) return helix;
  const double inset = top_inset(support, settings.helix_clearance_m);
  std::vector<double> distances{trim};
  double accumulated = 0.0;
  for (std::size_t index = 1; index + 1 < support.samples.size(); ++index) {
    accumulated += Length(support.samples[index] - support.samples[index - 1]);
    if (accumulated > trim + kLengthToleranceM &&
        accumulated < support_length - trim - kLengthToleranceM) {
      distances.push_back(accumulated);
    }
  }
  distances.push_back(support_length - trim);
  helix.samples.reserve(distances.size());
  for (double distance : distances) {
    const path_sample anchor = sample_at_distance(support.samples, distance);
    Vec3d lateral{};
    Vec3d up{};
    frame_for(anchor.tangent, &lateral, &up);
    const Vec3d axis = anchor.point - ScaleVec(up, radius - inset);
    helix.samples.push_back(axis);
  }
  // Wound off onto the messenger, not left standing clear of it.
  helix.samples.front() = sample_at_distance(support.samples, distances.front()).point;
  helix.samples.back() = sample_at_distance(support.samples, distances.back()).point;
  helix.boundary_a = helix.samples.front();
  helix.boundary_b = helix.samples.back();
  helix.bounds = bounds_for(helix.samples);
  return helix;
}

// The same line, with points close enough at its ends to bend there.
std::vector<Vec3d> finer_ends(const std::vector<Vec3d>& line, double end_m) {
  constexpr double kStepM = 0.12;
  const double total = PolylineLength(line);
  std::vector<double> stops{};
  double distance = 0.0;
  for (std::size_t index = 0; index < line.size(); ++index) {
    if (index > 0) distance += Length(line[index] - line[index - 1]);
    stops.push_back(distance);
  }
  for (double from_end = kStepM; from_end < end_m + kStepM; from_end += kStepM)
    stops.insert(stops.end(), {from_end, total - from_end});
  std::ranges::sort(stops);
  std::vector<Vec3d> finer{line.front()};
  double last = 0.0;
  for (const double stop : stops) {
    if (stop - last < kStepM * 0.25 || total - stop < kStepM * 0.25) continue;
    finer.push_back(sample_at_distance(line, stop).point);
    last = stop;
  }
  finer.push_back(line.back());
  return finer;
}

// The rings hold the messenger at their top and the cable at their bottom.
VisualCurvePart hang_in_rings(const VisualCurvePart& support, const SpanVisualAssemblyTemplate& settings,
                              VisualCurvePart* cable) {
  const double radius = std::max(kLeastRingRadiusM, cable->wire_radius_m + support.wire_radius_m + kRingClearanceM);
  const double drop = 2.0 * radius - support.wire_radius_m - cable->wire_radius_m;
  const double total = PolylineLength(cable->samples);
  // Too stiff to come down from the messenger any faster.
  constexpr double kComesDownM = 1.6;
  SpanVisualAssemblyTemplate between = settings;
  between.endpoint_trim_m = std::max(settings.endpoint_trim_m, std::min(kComesDownM, total * 0.25));
  cable->samples = finer_ends(cable->samples, between.endpoint_trim_m);
  double distance = 0.0;
  for (std::size_t index = 0; index < cable->samples.size(); ++index) {
    const path_sample above = sample_normalized(support.samples, total <= kLengthToleranceM ? 0.0 : distance / total);
    const double envelope = endpoint_envelope(distance, total, between.endpoint_trim_m);
    if (index + 1 < cable->samples.size())
      distance += Length(cable->samples[index + 1] - cable->samples[index]);
    Vec3d lateral{};
    Vec3d up{};
    frame_for(above.tangent, &lateral, &up);
    Vec3d& point = cable->samples[index];
    point = point + ScaleVec(above.point - ScaleVec(up, drop) - point, envelope);
  }
  cable->boundary_a = cable->samples.front();
  cable->boundary_b = cable->samples.back();
  cable->bounds = bounds_for(cable->samples);
  VisualCurvePart rings = make_helix_part(support, between, radius);
  rings.supplemental_kind = VisualSupplementalKind::kHanger;
  return rings;
}

void separate_support_from_member(VisualCurvePart* support,
                                  const SpanVisualAssemblyTemplate& settings) {
  if (support == nullptr || support->samples.size() < 2) return;
  const std::vector<Vec3d> source = support->samples;
  const double total = PolylineLength(source);
  double distance = 0.0;
  const double separation = support->wire_radius_m * 2.0;
  for (std::size_t index = 0; index < source.size(); ++index) {
    if (index > 0) distance += Length(source[index] - source[index - 1]);
    const Vec3d tangent = index + 1 < source.size()
        ? unit_or(source[index + 1] - source[index], {1.0, 0.0, 0.0})
        : unit_or(source[index] - source[index - 1], {1.0, 0.0, 0.0});
    Vec3d lateral{};
    Vec3d up{};
    frame_for(tangent, &lateral, &up);
    support->samples[index] = source[index] + ScaleVec(
        up, separation * endpoint_envelope(distance, total, settings.endpoint_trim_m));
  }
}

std::optional<std::pair<Vec3d, Vec3d>> support_endpoints(
    const CoreState& state, const Span& span, int pole_band_id,
    const SpanVisualAssemblyEndpointMap& member_endpoints) {
  if (pole_band_id > 0) {
    return resolve_pole_band_chord_endpoints(state, span, pole_band_id);
  }
  const auto endpoints = member_endpoints.find(span.id);
  if (endpoints == member_endpoints.end()) return std::nullopt;
  return std::pair<Vec3d, Vec3d>{endpoints->second.start, endpoints->second.end};
}

std::optional<VisualCurvePart> make_support_path(
    const CoreState& state, const Span& span, const BundleTemplate& bundle_template,
    const SpanVisualAssemblyTemplate& settings, const VisualCurvePart& member,
    const SpanVisualAssemblyEndpointMap& member_endpoints, VisualCurvePartCache* cache) {
  const std::optional<std::pair<Vec3d, Vec3d>> endpoints =
      support_endpoints(state, span, bundle_template.support_wire_pole_band_id, member_endpoints);
  if (!endpoints.has_value()) return std::nullopt;
  const EditResult<DetailCurve> support_curve =
      make_primary_curve_between(state, span.id, endpoints->first, endpoints->second);
  if (cache != nullptr) ++cache->stats.curve_builds;
  if (!support_curve.ok || support_curve.value.sample_points.size() < 2) return std::nullopt;

  VisualCurvePart support{};
  support.kind = VisualCurvePartKind::kSupplemental;
  support.supplemental_kind = VisualSupplementalKind::kSupportPath;
  support.source_span_id = span.id;
  support.source_bundle_id = span.bundle_id;
  support.bundle_template_id = bundle_template.id;
  support.lane_index = member.lane_index;
  support.samples = support_curve.value.sample_points;
  support.wire_radius_m = member.wire_radius_m;
  support.color_rgba = member.color_rgba;
  support.material_style = member.material_style;
  support.source_version = member.source_version;
  apply_support_wire_appearance(state, &support);
  if (bundle_template.support_wire_pole_band_id == 0) {
    separate_support_from_member(&support, settings);
  }
  support.boundary_a = support.samples.front();
  support.boundary_b = support.samples.back();
  support.tangent_a = unit_or(support.samples[1] - support.samples[0], member.tangent_a);
  support.tangent_b = unit_or(support.samples[support.samples.size() - 2] - support.samples.back(),
                              member.tangent_b);
  support.bounds = bounds_for(support.samples);
  return support;
}

} // namespace

std::uint64_t cable_key(const CoreState& state, ObjectId bundle_id, std::size_t lane_index) {
  const Bundle* bundle = state.view().bundles().find(bundle_id);
  return support::hash_combine(bundle == nullptr ? 0 : bundle->placement_key, lane_index);
}

double template_connection_slack(const CoreState& state, BundleTemplateId template_id) {
  const auto found = state.view().bundle_templates().find(template_id);
  // High voltage has a messenger too, but its conductor is too stiff to hang.
  if (found == state.view().bundle_templates().end() ||
      found->second.category == ConnectionCategory::kHighVoltage ||
      !found->second.span_visual_assembly.support_path_enabled) {
    return 0.0;
  }
  return state.view().cable_templates().at(found->second.cable_template_id).connection_slack_m;
}

// How a crossing hangs: 0 at the joins and 1 in the middle. Its slope and its bend
// are both nothing at the joins, since a bend that begins at once looks like a kink.
static double hang_shape(double t) {
  const double u = 4.0 * t * (1.0 - t);
  return u * u * u;
}
// Of that shape over a length of one.
constexpr double kHangSlope = 3.44;
constexpr double kHangCurvature = 24.0;

// Each side pulls along the other only as far as they face the same way, so a
// square corner leaves a plain arc.
static CrossingSlack draw_crossing_slack(const CoreState& state, const VisualCurvePart& crossing, std::uint64_t cable,
                                         double least_m) {
  const VariationSettings& settings = state.view().variation_settings();
  const Vec3d middle = ScaleVec(crossing.boundary_a + crossing.boundary_b, 0.5);
  const double length = Length(crossing.boundary_b - crossing.boundary_a);
  CrossingSlack slack{};
  if (length <= kLengthToleranceM) return slack;
  const double facing = std::max(0.0, -Dot(crossing.tangent_a, crossing.tangent_b));
  slack.drop_m = facing * (least_m + length * settings.connection_slack_variation_scale *
                                               (0.5 + 0.5 * DrawAt(settings, middle, cable)));
  // A cable is too stiff to turn tighter, so a short crossing has no room to hang.
  constexpr double kTightestBendM = 0.6;
  constexpr double kBendPerThickness = 15.0;
  const double bend_m = kTightestBendM + kBendPerThickness * 2.0 * crossing.wire_radius_m;
  slack.drop_m = std::min(slack.drop_m, length * length / (kHangCurvature * bend_m));
  slack.lean = DrawAt(settings, middle, support::hash_combine(cable, 1));
  constexpr double kMostAside = 0.8;
  const double aside = kMostAside * std::abs(DrawAt(settings, middle, support::hash_combine(cable, 2)));
  slack.fall = ScaleVec(WorldUp(), -slack.drop_m) +
               ScaleVec(state_internal::OutwardFromPoleAt(state, crossing.source_node_id, middle), slack.drop_m * aside);
  slack.turn_rad = 4.0 * std::atan(kHangSlope * slack.drop_m / length);
  return slack;
}

CrossingSlack crossing_slack(const CoreState& state, const VisualCurvePart& crossing) {
  const double least_m = template_connection_slack(state, crossing.bundle_template_id);
  if (least_m <= kLengthToleranceM) return {};
  return draw_crossing_slack(state, crossing, cable_key(state, crossing.source_bundle_id, crossing.lane_index), least_m);
}

void hang_crossing(const CrossingSlack& slack, std::vector<Vec3d>* samples) {
  if (slack.drop_m <= 0.0 || samples->size() < 3) return;
  constexpr double kMostLean = 0.6;
  const double last = static_cast<double>(samples->size() - 1);
  for (std::size_t index = 1; index + 1 < samples->size(); ++index) {
    const double t = static_cast<double>(index) / last;
    const double shape = hang_shape(t + kMostLean * slack.lean * t * (1.0 - t));
    (*samples)[index] = (*samples)[index] + ScaleVec(slack.fall, shape);
  }
}

// The ground wire and the grip that holds a conductor are support-grade wire,
// not the conductor they run beside.
void apply_support_wire_appearance(const CoreState& state, VisualCurvePart* part) {
  const auto it = state.view().cable_templates().find(kDefaultSupportWireCableTemplateId);
  if (it == state.view().cable_templates().end()) return;
  part->wire_radius_m = it->second.outer_diameter_m * 0.5;
  part->color_rgba = it->second.color_rgba;
  part->material_style = it->second.material_style;
  part->source_version = std::max(part->source_version, it->second.version);
}

// The lashing stops either side of the pole, so in between each cable hangs by itself.
static void loosen_crossing_members(const CoreState& state, const VisualCurvePart& crossing,
                             std::vector<VisualCurvePart>* members) {
  if (members->size() < 2 ||
      template_connection_slack(state, crossing.bundle_template_id) <= kLengthToleranceM) return;
  const std::uint64_t key = cable_key(state, crossing.source_bundle_id, crossing.lane_index);
  for (std::size_t index = 0; index < members->size(); ++index) {
    VisualCurvePart& member = (*members)[index];
    hang_crossing(draw_crossing_slack(state, crossing, support::hash_combine(~key, index), 0.0), &member.samples);
    member.bounds = bounds_for(member.samples);
  }
}

void append_connection_members(const RouteMemberCounts& counts, const SpanVisualAssemblyTemplate& settings,
                               const VisualCurvePart& center,
                               EditRows<VisualCurvePart>* parts) {
  for (auto& member : make_visual_members(counts, settings, center))
    parts->push_back(std::move(member));
}

void apply_span_visual_assemblies(const CoreState& state, const RouteMemberCounts& counts,
                                  const SpanVisualAssemblyEndpointMap& member_endpoints,
                                  VisualCurvePartCache* cache) {
  if (cache == nullptr) return;
  std::unordered_map<ObjectId, std::vector<VisualCurvePart*>> members_by_span{};
  for (VisualCurvePart& part : cache->parts) {
    if (part.kind == VisualCurvePartKind::kEdgeBody && part.has_section_key) {
      members_by_span[part.section_key.logical_span_id].push_back(&part);
    }
  }
  std::vector<VisualCurvePart> supplemental{};
  for (auto& [logical_span_id, members] : members_by_span) {
    const Span* span = state.view().spans().find(logical_span_id);
    const Bundle* bundle = span == nullptr ? nullptr : state.view().bundles().find(span->bundle_id);
    const auto template_it = bundle == nullptr ? state.view().bundle_templates().end() :
        state.view().bundle_templates().find(bundle->bundle_template_id);
    if (template_it == state.view().bundle_templates().end()) continue;
    const SpanVisualAssemblyTemplate& settings = template_it->second.span_visual_assembly;
    const auto base = std::find_if(members.begin(), members.end(), [](const VisualCurvePart* member) {
      return member->section_key.is_base();
    });
    if (base == members.end()) continue;

    VisualCurvePart center = **base;
    std::vector<VisualCurvePart> visual_members = make_visual_members(
        counts, settings, center);
    std::vector<VisualCurvePart*> visual_member_ptrs{};
    visual_member_ptrs.reserve(visual_members.size());
    for (VisualCurvePart& member : visual_members) visual_member_ptrs.push_back(&member);
    if (!settings.support_path_enabled) {
      **base = std::move(visual_members.front());
      for (std::size_t index = 1; index < visual_members.size(); ++index) {
        supplemental.push_back(std::move(visual_members[index]));
      }
      continue;
    }
    std::optional<VisualCurvePart> support_result = make_support_path(
        state, *span, template_it->second, settings, center, member_endpoints, cache);
    if (!support_result.has_value()) continue;
    // A lone conductor is strung tight; only cables lashed together are uneven.
    const bool lashed = visual_members.size() > 1;
    for (VisualCurvePart& member : visual_members) member.tied_to_messenger = lashed;
    VisualCurvePart support = std::move(*support_result);
    std::optional<VisualCurvePart> helix_part{};
    const auto section = counts.find(center.source_bundle_id);
    if (section != counts.end() && section->second.is_trunk()) {
      VisualCurvePart rings = hang_in_rings(support, settings, &visual_members.front());
      if (rings.samples.size() >= 2) helix_part = std::move(rings);
    } else if (settings.helix_enabled) {
      const double fitted_radius = auto_fit_radius(support, visual_member_ptrs,
                                                   settings.helix_clearance_m);
      const double radius = std::max(settings.helix_radius_m, fitted_radius);
      if (settings.helix_radius_m > 0.0 &&
          settings.helix_radius_m + kLengthToleranceM < fitted_radius) {
        cache->diagnostics.push_back({kInvalidObjectId, logical_span_id, template_it->second.id,
                                      visual_members.front().lane_index,
                                      "span visual assembly radius expanded to contain members"});
      }
      contain_members(support, settings, visual_member_ptrs, radius);
      VisualCurvePart helix = make_helix_part(support, settings, radius);
      if (helix.samples.size() >= 2) helix_part = std::move(helix);
    }
    **base = std::move(visual_members.front());
    for (std::size_t index = 1; index < visual_members.size(); ++index) {
      supplemental.push_back(std::move(visual_members[index]));
    }
    supplemental.push_back(std::move(support));
    if (helix_part.has_value()) supplemental.push_back(std::move(*helix_part));
  }
  cache->parts.insert(cache->parts.end(), std::make_move_iterator(supplemental.begin()),
                      std::make_move_iterator(supplemental.end()));

  std::vector<VisualCurvePart> connection_members{};
  const std::size_t part_count = cache->parts.size();
  for (std::size_t part_index = 0; part_index < part_count; ++part_index) {
    VisualCurvePart& part = cache->parts[part_index];
    if (part.kind != VisualCurvePartKind::kNodePatch &&
        part.kind != VisualCurvePartKind::kLead) {
      continue;
    }
    const Bundle* bundle = state.view().bundles().find(part.source_bundle_id);
    const auto template_it = bundle == nullptr ? state.view().bundle_templates().end() :
        state.view().bundle_templates().find(bundle->bundle_template_id);
    if (template_it == state.view().bundle_templates().end()) {
      continue;
    }
    const SpanVisualAssemblyTemplate& settings = template_it->second.span_visual_assembly;
    std::vector<VisualCurvePart> visual_members = make_visual_members(
        counts, settings, part);
    if (part.kind == VisualCurvePartKind::kNodePatch) loosen_crossing_members(state, part, &visual_members);
    part = std::move(visual_members.front());
    for (std::size_t member_index = 1; member_index < visual_members.size(); ++member_index) {
      connection_members.push_back(std::move(visual_members[member_index]));
    }
  }
  cache->parts.insert(cache->parts.end(), std::make_move_iterator(connection_members.begin()),
                      std::make_move_iterator(connection_members.end()));
}

} // namespace city::wire::generation::backbone
