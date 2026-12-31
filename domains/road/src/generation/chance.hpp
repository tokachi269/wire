#pragma once

#include <cstdint>
#include <initializer_list>

namespace city::road::generation {

// From 0 to 1, always the same for the same numbers.
[[nodiscard]] inline double chance_of(std::uint64_t first, std::initializer_list<std::uint64_t> rest) {
  std::uint64_t mixed = first * 0x9E3779B97F4A7C15ULL;
  for (const std::uint64_t next : rest) {
    mixed = (mixed ^ (mixed >> 30U)) * 0xBF58476D1CE4E5B9ULL + next;
    mixed = (mixed ^ (mixed >> 27U)) * 0x94D049BB133111EBULL;
  }
  mixed ^= mixed >> 31U;
  return static_cast<double>(mixed >> 11U) * 0x1.0p-53;
}

} // namespace city::road::generation
