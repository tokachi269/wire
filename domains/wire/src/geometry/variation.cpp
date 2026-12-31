#include "city/wire/variation.hpp"

#include "../support/hash_mix.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace city::wire {
namespace {

constexpr std::uint64_t kWorldSalt = 0x9E3779B97F4A7C15ull;
constexpr std::uint64_t kFlowSalt = 0xBF58476D1CE4E5B9ull;
constexpr std::uint64_t kPoleSalt = 0x94D049BB133111EBull;
constexpr std::uint64_t kLocalSalt = 0xD6E8FEB86659FD93ull;

constexpr double kPlantingLengthM = 0.45;

using support::hash_combine;
using support::splitmix64;

std::uint64_t mix_double_bits(double value) {
  static_assert(sizeof(double) == sizeof(std::uint64_t));
  std::uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(double));
  return splitmix64(bits);
}

double unit_from_hash(std::uint64_t seed) {
  const std::uint64_t bits = splitmix64(seed);
  constexpr double kInv = 1.0 / static_cast<double>(1ull << 53);
  const double u = static_cast<double>((bits >> 11) & ((1ull << 53) - 1ull)) * kInv;
  return u * 2.0 - 1.0;
}

double smoothstep(double t) {
  t = std::max(0.0, std::min(1.0, t));
  return t * t * (3.0 - 2.0 * t);
}

double lerp(double a, double b, double t) {
  return a + (b - a) * t;
}

double world_noise_2d(std::uint64_t global_seed, double x, double y, double cell_size_m) {
  const double safe_cell = std::max(1e-3, cell_size_m);
  const double sx = x / safe_cell;
  const double sy = y / safe_cell;
  const double ix = std::floor(sx);
  const double iy = std::floor(sy);
  const double fx = smoothstep(sx - ix);
  const double fy = smoothstep(sy - iy);

  auto corner = [&](double gx, double gy) {
    std::uint64_t key = hash_combine(global_seed ^ kWorldSalt, mix_double_bits(gx));
    key = hash_combine(key, mix_double_bits(gy));
    return unit_from_hash(key);
  };

  const double v00 = corner(ix, iy);
  const double v10 = corner(ix + 1.0, iy);
  const double v01 = corner(ix, iy + 1.0);
  const double v11 = corner(ix + 1.0, iy + 1.0);
  const double vx0 = lerp(v00, v10, fx);
  const double vx1 = lerp(v01, v11, fx);
  return lerp(vx0, vx1, fy);
}

std::uint64_t standing_key(const Vec3d& position) {
  const auto on_the_ground = [](double value) {
    const double held = std::round(value * 20.0) / 20.0;
    return held == 0.0 ? 0.0 : held;
  };
  std::uint64_t key = kPoleSalt;
  key = hash_combine(key, mix_double_bits(on_the_ground(position.x)));
  key = hash_combine(key, mix_double_bits(on_the_ground(position.y)));
  return key;
}

double pole_noise(std::uint64_t global_seed, ObjectId pole_a, ObjectId pole_b) {
  if (pole_a == kInvalidObjectId && pole_b == kInvalidObjectId) {
    return 0.0;
  }
  auto sample = [&](ObjectId pole_id) -> double {
    if (pole_id == kInvalidObjectId) {
      return 0.0;
    }
    return unit_from_hash(hash_combine(global_seed ^ kPoleSalt, static_cast<std::uint64_t>(pole_id)));
  };
  if (pole_a != kInvalidObjectId && pole_b != kInvalidObjectId) {
    return 0.5 * (sample(pole_a) + sample(pole_b));
  }
  return sample((pole_a != kInvalidObjectId) ? pole_a : pole_b);
}

} // namespace

double DrawAt(const VariationSettings& settings, const Vec3d& place, std::uint64_t work) {
  if (!settings.enabled) return 0.0;
  return unit_from_hash(hash_combine(hash_combine(settings.global_seed, standing_key(place)), work));
}

bool LineRunsAt(const VariationSettings& settings, const Vec3d& place, std::uint64_t line) {
  if (!settings.enabled) return true;
  const auto noise = [&](std::uint64_t seed) {
    return world_noise_2d(seed, place.x, place.y, settings.world_cell_size_m);
  };
  // Lines crowd the same stretches: drawn apart, one kind fills in where another
  // thins out and every span looks as full as the next.
  // So little that no more than a few of them end at one pole.
  constexpr double kShared = 0.35;
  return kShared * noise(settings.global_seed) + noise(hash_combine(settings.global_seed, line)) >= 0.0;
}

double ScaleFromDraw(double draw, double spread) {
  return std::exp(spread * draw);
}

HierarchicalVariationSample EvaluateHierarchicalVariation(const VariationSettings& settings,
                                                          const VariationContext& context) {
  HierarchicalVariationSample sample{};
  sample.flow_key = context.flow_key;
  sample.pole_id = context.pole_id;
  sample.secondary_pole_id = context.secondary_pole_id;
  sample.local_key = context.local_key;
  if (!settings.enabled) {
    return sample;
  }

  sample.world_bias = world_noise_2d(settings.global_seed, context.world_position.x, context.world_position.y,
                                     settings.world_cell_size_m) *
                      settings.world_bias_scale;
  sample.flow_bias =
      unit_from_hash(hash_combine(settings.global_seed ^ kFlowSalt, context.flow_key)) * settings.flow_bias_scale;
  sample.pole_delta = (context.pole_key != 0
                           ? unit_from_hash(hash_combine(settings.global_seed ^ kPoleSalt, context.pole_key))
                           : pole_noise(settings.global_seed, context.pole_id, context.secondary_pole_id)) *
                      settings.pole_delta_scale;
  sample.local_jitter =
      unit_from_hash(hash_combine(settings.global_seed ^ kLocalSalt, context.local_key)) * settings.local_jitter_scale;
  sample.final_value =
      std::max(-1.0, std::min(1.0, sample.world_bias + sample.flow_bias + sample.pole_delta + sample.local_jitter));
  return sample;
}

namespace {

// An arm is bolted through the pole at the height the design calls for. What
// hangs below it is strapped on by hand, at whatever height and standoff the
// crew left, and that is where a street stops looking built to one drawing.
enum class Crew { kNone, kLowVoltage, kCommunication };

Crew crew_for(ConnectionCategory category) {
  switch (category) {
  case ConnectionCategory::kLowVoltage:
    return Crew::kLowVoltage;
  case ConnectionCategory::kCommunication:
  case ConnectionCategory::kOptical:
  case ConnectionCategory::kDrop:
    return Crew::kCommunication;
  default:
    return Crew::kNone;
  }
}

// What a route carries is shared, but what one crew did at one pole is not: the
// flow layer is dropped and the weight moved to the pole itself, so neighbours
// differ while a neighbourhood still drifts together.
VariationSettings own_work(const VariationSettings& settings) {
  VariationSettings own = settings;
  own.flow_bias_scale = 0.0;
  own.pole_delta_scale = 0.8;
  own.local_jitter_scale = 0.3;
  return own;
}

} // namespace

BandDressing DressingForBand(const VariationSettings& settings, const Pole& pole,
                             const PoleTypeDefinition& pole_type, const PortPlacementBand& band) {
  BandDressing dressing{};
  const Crew crew = crew_for(band.category);
  if (!settings.enabled || crew == Crew::kNone) return dressing;
  const VariationSettings own = own_work(settings);
  const std::uint64_t key = standing_key(pole.world_transform.position);
  VariationContext context{};
  context.world_position = pole.world_transform.position;
  context.pole_key = key;
  context.flow_key = kFlowSalt;
  context.local_key = hash_combine(key, kLocalSalt + static_cast<std::uint64_t>(crew));
  const double height_draw = EvaluateHierarchicalVariation(own, context).final_value;
  // Everything strapped to the pole moved together when it was put up, so the
  // reach is the least any of it may travel: a shared belt stays one belt.
  double height_reach = std::numeric_limits<double>::max();
  double low = std::numeric_limits<double>::max();
  double high = std::numeric_limits<double>::lowest();
  for (const PortPlacementBand& held : pole_type.port_bands) {
    if (!held.enabled || crew_for(held.category) != crew) continue;
    low = std::min(low, held.height_min_m);
    high = std::max(high, held.height_max_m);
    height_reach = std::min(height_reach, std::max(0.0, (held.height_max_m - held.height_min_m) * 0.5));
  }
  if (height_reach == std::numeric_limits<double>::max()) return dressing;
  // One crew had room to stack the lines apart, the next squeezed them in.
  constexpr double kStackSpread = 0.35;
  const double spread = ScaleFromDraw(
      DrawAt(settings, pole.world_transform.position, hash_combine(kPoleSalt, static_cast<std::uint64_t>(crew))),
      kStackSpread);
  // Each communication company takes what place it finds free, so its line does not keep its place in the stack.
  constexpr double kOwnPlaceM = 0.3;
  const double drawn_m = std::clamp(band.height_center_m, low, high);
  const double own_m = crew != Crew::kCommunication ? 0.0
      : kOwnPlaceM * DrawAt(settings, pole.world_transform.position,
                            hash_combine(0x706C616365ull, static_cast<std::uint64_t>(std::llround(drawn_m * 1000.0))));
  const double seated_m = std::clamp(drawn_m + own_m, low, high);
  const double from_middle = seated_m - 0.5 * (low + high);
  dressing.height_offset_m = height_draw * height_reach + from_middle * (spread - 1.0) + seated_m - drawn_m;
  return dressing;
}

double SeatedLateralM(const VariationSettings& settings, const Vec3d& position,
                      ConnectionCategory category, double lateral_m) {
  constexpr double kArmLengthM = 0.28;
  // Where there was room on the shaft the crew strapped the line there and put
  // up no arm at all.
  constexpr double kStrappedShare = 0.4;
  constexpr double kStrappedWithinM = 0.42;
  if (!settings.enabled || category == ConnectionCategory::kHighVoltage ||
      std::abs(lateral_m) <= kShaftReachM) return lateral_m;
  const std::uint64_t arm = category == ConnectionCategory::kLowVoltage ? 1 : 2;
  const double draw = 0.5 + 0.5 * DrawAt(settings, position, hash_combine(0x61726Dull, arm));
  if (draw < kStrappedShare && std::abs(lateral_m) < kStrappedWithinM) return std::copysign(kShaftReachM, lateral_m);
  const double out = kArmLengthM * std::max(0.0, draw - kStrappedShare) / (1.0 - kStrappedShare);
  return lateral_m + std::copysign(out, lateral_m);
}

double PlantedPoleHeightM(const VariationSettings& settings, const Vec3d& position,
                          double nominal_height_m) {
  if (!settings.enabled) return nominal_height_m;
  const VariationSettings own = own_work(settings);
  const std::uint64_t key = standing_key(position);
  VariationContext context{};
  context.world_position = position;
  context.pole_key = key;
  context.local_key = hash_combine(key, kLocalSalt);
  const double draw = EvaluateHierarchicalVariation(own, context).final_value;
  return std::max(1.0, nominal_height_m + kPlantingLengthM * draw);
}

} // namespace city::wire
