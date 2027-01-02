#pragma once

#include "city/roadside/roadside.hpp"

#include <cstdint>
#include <optional>
#include <unordered_set>

namespace city::roadside {

using Roads = std::unordered_set<std::uint64_t>;

// Nothing where its road is gone.
[[nodiscard]] std::optional<Standing> followed(Standing standing, const RoadChange& change, const Roads& roads);

} // namespace city::roadside
