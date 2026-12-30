#pragma once

#include <cstdint>

#include "city/wire/entities.hpp"
#include "city/wire/id.hpp"
#include "city/wire/types.hpp"

namespace city::wire {

struct VariationSettings {
  bool enabled = true;
  std::uint64_t global_seed = 1;
  double world_cell_size_m = 40.0;
  double world_bias_scale = 0.35;
  double flow_bias_scale = 0.40;
  double pole_delta_scale = 0.18;
  double local_jitter_scale = 0.07;
  double sag_variation_scale = 0.30;
  double branch_down_offset_variation_scale = 0.0;
  // A cable draws these once and keeps them for its whole route: gauge, how far
  // its members sit out from the section centre, and how far the section turns
  // between supports.
  double cable_gauge_variation_scale = 0.18;
  double section_spread_variation_scale = 0.35;
  double section_twist_variation_scale = 0.30;
  // Slack left where a cable crosses a pole, as a fraction of the crossing it
  // spans. Drawn per crossing, so one pole's cables loop and the next pole's sit
  // tight.
  double connection_slack_variation_scale = 0.12;
};

struct VariationContext {
  Vec3d world_position{};
  std::uint64_t flow_key = 0;
  // Where the pole stands rather than which pole it is: regenerating a route
  // hands out new ids, and that must not redress the poles it rebuilt.
  std::uint64_t pole_key = 0;
  ObjectId pole_id = kInvalidObjectId;
  ObjectId secondary_pole_id = kInvalidObjectId;
  std::uint64_t local_key = 0;
};

struct HierarchicalVariationSample {
  double world_bias = 0.0;
  double flow_bias = 0.0;
  double pole_delta = 0.0;
  double local_jitter = 0.0;
  double final_value = 0.0;
  std::uint64_t flow_key = 0;
  ObjectId pole_id = kInvalidObjectId;
  ObjectId secondary_pole_id = kInvalidObjectId;
  std::uint64_t local_key = 0;
};

// How far off its aimed height a pole carries the gear on one band.
struct BandDressing {
  double height_offset_m = 0.0;
};

[[nodiscard]] BandDressing DressingForBand(const VariationSettings& settings, const Pole& pole,
                                           const PoleTypeDefinition& pole_type,
                                           const PortPlacementBand& band);

[[nodiscard]] inline PortPlacementBand WithDressing(PortPlacementBand band,
                                                    const BandDressing& dressing) {
  band.height_center_m += dressing.height_offset_m;
  return band;
}

// Where a cable asked to sit at lateral_m ends up on this pole. The arms of a kind
// are all longer there by the same length, and what lies close in may be held
// against the shaft instead.
// The furthest from the pole axis a bracket on the shaft holds a cable.
inline constexpr double kShaftReachM = 0.18;
[[nodiscard]] double SeatedLateralM(const VariationSettings& settings, const Vec3d& position,
                                    ConnectionCategory category, double lateral_m);

// How long this pole was cut: the route decides where it stands and what it
// carries, so its length is what it may differ in on its own.
[[nodiscard]] double PlantedPoleHeightM(const VariationSettings& settings, const Vec3d& position,
                                        double nominal_height_m);

// An even draw in [-1, 1] for the work done at one place. The layered sample
// sums its layers and so lands near the middle, which reads as no difference.
[[nodiscard]] double DrawAt(const VariationSettings& settings, const Vec3d& place, std::uint64_t work);

// Whether a line that not every stretch of road needs is up over this one. Read
// off the place alone, so drawing on from here agrees with drawing it all at once.
[[nodiscard]] bool LineRunsAt(const VariationSettings& settings, const Vec3d& place, std::uint64_t line);

// What a draw in [-1, 1] scales a length by, as likely half as long as twice.
[[nodiscard]] double ScaleFromDraw(double draw, double spread);

[[nodiscard]] HierarchicalVariationSample EvaluateHierarchicalVariation(const VariationSettings& settings,
                                                                        const VariationContext& context);

} // namespace city::wire
