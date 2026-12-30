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

// How the last street that parts a block runs. docs/road/operation_semantics.md
// has the table.
enum class StreetForm { kStraight, kCurved, kCrooked, kStepped, kTurned, kLooped, kBlind };

struct StreetFormChoice {
  StreetForm form = StreetForm::kStraight;
  double weight = 1.0;
  // What its rank has, where empty.
  std::vector<StreetChoice> choices{};
};

// The size of the blocks one rank of streets leaves, between centre lines.
struct StreetRank {
  double long_m = 0.0;
  double short_m = 0.0;
  std::vector<StreetChoice> choices{};
  double most_lean_rad = 0.06;
  // As a share of a block.
  double most_off_centre = 0.22;
  // Straight where empty. Only the last rank may bend its streets.
  std::vector<StreetFormChoice> forms{};
};

// One way to part a quarter further, and how often against the others.
struct StreetQuarterKind {
  double weight = 1.0;
  std::vector<StreetRank> ranks{};
};

// An area to fill, from the widest rank to the narrowest. The first rank also
// goes round it. Every block they leave is a quarter of one of `quarters`.
struct StreetPlanRequest {
  // Convex, counterclockwise.
  std::vector<Vec2d> outline{};
  // How far each side goes on past the corner it ends at.
  double beyond_m = 0.0;
  std::vector<StreetRank> ranks{};
  std::vector<StreetQuarterKind> quarters{};
  std::uint64_t seed = 1;
};

// Ends with the same number, other than 0, are one node. The others end past
// the street they meet, or where nothing is.
struct PlannedStreet {
  Vec2d start{};
  Vec2d end{};
  // Of a cubic, from the end each belongs to. Straight where both are zero.
  Vec2d start_handle{};
  Vec2d end_handle{};
  std::uint32_t start_node = 0;
  std::uint32_t end_node = 0;
  RoadLayoutTemplateId layout_template = 0;
  double corner_radius_m = kDefaultRoadCornerRadiusM;
};

// Counterclockwise, along the centre lines of the streets round it.
struct PlannedQuarter {
  std::size_t kind = 0;
  std::vector<Vec2d> outline{};
};

struct StreetPlan {
  std::vector<PlannedStreet> streets{};
  std::vector<PlannedQuarter> quarters{};
};

// The same request always plans the same streets.
[[nodiscard]] Result<StreetPlan> PlanStreets(const StreetPlanRequest& request);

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
