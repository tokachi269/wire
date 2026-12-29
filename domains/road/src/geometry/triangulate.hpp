#pragma once

#include "city/road/road.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace city::road::internal {

using Triangle = std::array<std::uint32_t, 3>;

// Fills a counterclockwise ring, less the clockwise rings inside it, using only
// the points given. Indices count through the rings in order. Nothing where a
// ring crosses itself or another.
[[nodiscard]] std::optional<std::vector<Triangle>>
triangulate(const std::vector<std::vector<Vec2d>> &rings);

} // namespace city::road::internal
