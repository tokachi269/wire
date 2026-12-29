#pragma once

#include "city/road/road.hpp"

#include <optional>
#include <vector>

namespace city::road::internal {

// One line of a section on its way round a corner: how far to the left of the
// lines the corner is given by, before it and after it.
struct RingLine {
  double before_m = 0.0;
  double after_m = 0.0;
};

// Where two straight runs meet. Both point the way the ring runs.
struct RingCorner {
  Vec2d at{};
  Vec2d before{};
  Vec2d after{};
  // Of the line `round_at`; the others turn round the same middle.
  double radius_m = 0.0;
  std::vector<RingLine> lines{};
  std::size_t round_at = 0;
  // The last line lies on the runs themselves and keeps its corner.
  bool last_is_square = false;
};

struct TurnedCorner {
  // Of the runs, what the corner takes on either side of `at`.
  double before_m = 0.0;
  double after_m = 0.0;
  // For each line, from the one place to the other. All have as many points.
  std::vector<std::vector<Vec2d>> lines{};
};

[[nodiscard]] TurnedCorner turn_corner(const RingCorner &corner);

// The largest share of its radius, up to all of it, that every corner can have
// where `room_m` lies between one and the next. Nothing where even square
// corners do not fit. With `after` missing the run just ends, and so with
// `before`.
[[nodiscard]] std::optional<double> share_of_radius(const RingCorner *before,
                                                    const RingCorner *after,
                                                    double room_m);

// Along the edge, from the first vehicle's place to the last.
[[nodiscard]] double bays_length_m(const AreaBays &bays);
// From one place to the next.
[[nodiscard]] double bay_step_m(const AreaBays &bays);

[[nodiscard]] double ring_area_m2(const std::vector<Vec2d> &ring);
[[nodiscard]] bool ring_crosses_itself(const std::vector<Vec2d> &ring);
[[nodiscard]] bool rings_cross(const std::vector<Vec2d> &a, const std::vector<Vec2d> &b);
[[nodiscard]] bool ring_holds(const std::vector<Vec2d> &ring, Vec2d point);

} // namespace city::road::internal
