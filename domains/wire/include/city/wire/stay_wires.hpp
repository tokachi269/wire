#pragma once

#include <vector>

#include "city/wire/id.hpp"
#include "city/wire/types.hpp"

namespace city::wire {

class CoreView;

/** What a stay may not stand on, nor pass over lower than this. The z of its outline is not read. */
struct StayObstacle {
  std::vector<Vec3d> outline{};
  double over_m = 0.0;
  /** Only the line itself, as of a fence, and not what it goes round. */
  bool hollow = false;
  /** Part of a street, whose edge a stay may follow though it may not stand elsewhere on it. */
  bool street = false;
};

/** A straight line from a pole down to the ground, against the pull of the wires. */
struct StayWire {
  ObjectId pole_id = kInvalidObjectId;
  Vec3d top{};
  Vec3d foot{};
};

/** Reads the wires as they are attached now and changes nothing. docs/wire/stay_wires.md has the rules. */
[[nodiscard]] std::vector<StayWire> plan_stay_wires(const CoreView& view, const std::vector<StayObstacle>& obstacles,
                                                     const std::vector<std::vector<Vec3d>>& street_edges = {});

} // namespace city::wire
