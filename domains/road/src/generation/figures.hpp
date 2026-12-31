#pragma once

#include "city/road/road.hpp"

#include <vector>

// The shapes painted on roads, in metres as who drives towards them sees them: x
// to the right from the middle, y ahead from the near end. Each is made of convex
// pieces, counterclockwise and beside each other.
// docs/road/street_design.md says where the sizes come from.
namespace city::road::generation {

using Figure = std::vector<std::vector<Vec2d>>;

inline constexpr double kStopLettersM = 3 * 2.4 + 2 * 1.0;
inline constexpr double kDiamondM = 5.0;

[[nodiscard]] Figure stop_letters();
[[nodiscard]] Figure crosswalk_diamond();
// Round the place where the middles of the roads cross. A T has its stem behind.
[[nodiscard]] Figure crossing_mark(bool tee, double long_m, double stem_m);

// Cut into pieces small enough to lie on a road that bends and falls.
[[nodiscard]] Figure cut_up(const Figure &figure, double largest_m);

} // namespace city::road::generation
