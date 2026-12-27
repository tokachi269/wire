#pragma once

namespace city::wire::generation::backbone::route_support {

// Visual-evaluation values, not engineering-standard dimensions.
// Fittings closer than this in height would cut into each other's arm.
constexpr double kRowMergeDistanceM = 0.14;
constexpr double kSeatPitchM = 0.11;
constexpr double kReachMarginM = 0.05;

} // namespace city::wire::generation::backbone::route_support
