#pragma once

#include "city/road/road.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace city::road {

// One section the streets of a rank may have, and how often against the others.
struct StreetChoice {
  RoadLayoutTemplateId layout_template = 0;
  double corner_radius_m = kDefaultRoadCornerRadiusM;
  double weight = 1.0;
};

// The size of the blocks one rank of streets leaves, between centre lines.
struct StreetRank {
  double long_m = 0.0;
  double short_m = 0.0;
  std::vector<StreetChoice> choices{};
};

// A rectangle to fill, from the widest rank to the narrowest. The first rank
// also goes round it.
struct StreetPlanRequest {
  Vec2d corner{};
  // Along the first side, `length_m` long. The rest lies to its left.
  Vec2d along{1.0, 0.0};
  double length_m = 0.0;
  double depth_m = 0.0;
  std::vector<StreetRank> ranks{};
  std::uint64_t seed = 1;
};

// Ends with the same number, other than 0, are one node. The others end past
// the street they meet.
struct PlannedStreet {
  Vec2d start{};
  Vec2d end{};
  std::uint32_t start_node = 0;
  std::uint32_t end_node = 0;
  RoadLayoutTemplateId layout_template = 0;
  double corner_radius_m = kDefaultRoadCornerRadiusM;
};

// The same request always plans the same streets.
[[nodiscard]] Result<std::vector<PlannedStreet>> PlanStreets(const StreetPlanRequest& request);

struct RefusedStreet {
  PlannedStreet street{};
  std::string why{};
};

struct LaidStreets {
  std::size_t laid = 0;
  std::vector<RefusedStreet> refused{};
};

// Draws each street in turn, as a hand would. One that is refused is left out.
// `drawn` is called after each, while `last_splits` still speaks of it.
[[nodiscard]] LaidStreets LayStreets(RoadState& roads, const std::vector<PlannedStreet>& plan,
                                     const std::function<void()>& drawn = {});

} // namespace city::road
