#include "generation.hpp"

#include "chance.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <ranges>
#include <span>
#include <utility>
#include <vector>

namespace city::road::generation {
namespace {

using internal::distance_epsilon;

// docs/street_conditions.md gives the reasons for the sizes.
constexpr double kAboveSurfaceM = 0.008;
constexpr double kReinstatedBesideM = 0.3;
constexpr double kLeastDugWidthM = 0.5;
constexpr double kLeastKeptBesideM = 1.2;
constexpr double kDrivenWidthM = 2.4;
constexpr double kNarrowLaneM = 2.5;
constexpr double kEdgeDirtWidthM = 0.7;
constexpr double kVergeWidthM = 0.1;
// Paving never stops in a straight line at the gutter.
constexpr double kOverGutterM = 0.02;
// Wider strips are cut across, or they would sink into the crown of the road.
constexpr double kWidestFaceM = 0.5;

enum class Topic : std::uint64_t {
  kDug = 1,
  kRelaid,
  kPipe,
  kPipeSide,
  kManhole,
  kLid,
  kDrain,
};

// The same for one place in the world, whatever was drawn before.
double chance(std::int64_t column, std::int64_t row, Topic topic,
              std::uint64_t which) {
  return chance_of(static_cast<std::uint64_t>(column),
                   {static_cast<std::uint64_t>(row), static_cast<std::uint64_t>(topic), which});
}

// Runs smoothly from place to place, so that a small move changes it little.
double smooth_chance(Vec3d at, double cell_m, Topic topic) {
  const double x = at.x / cell_m;
  const double y = at.y / cell_m;
  const double column = std::floor(x);
  const double row = std::floor(y);
  const auto eased = [](double t) { return t * t * (3.0 - 2.0 * t); };
  const auto corner = [&](int dx, int dy) {
    return chance(static_cast<std::int64_t>(column) + dx,
                  static_cast<std::int64_t>(row) + dy, topic, 0);
  };
  const double tx = eased(x - column);
  const double ty = eased(y - row);
  return std::lerp(std::lerp(corner(0, 0), corner(1, 0), tx),
                   std::lerp(corner(0, 1), corner(1, 1), tx), ty);
}

struct Row {
  double distance_m = 0.0;
  RoadFrame frame{};
  const SectionEvaluation *section = nullptr;
  // Of the asphalt.
  double right_m = 0.0;
  double left_m = 0.0;
  // Of the gutters beside it; the same where there is none.
  double right_foot_m = 0.0;
  double left_foot_m = 0.0;
  double right_end_m = 0.0;
  double left_end_m = 0.0;
};

// How far the flat of a gutter goes on beyond the asphalt.
template <typename Samples>
double kerb_foot(Samples outwards) {
  constexpr double steepest = 0.35;
  constexpr double widest_m = 0.8;
  auto at = outwards.begin();
  const double edge_m = at->lateral_m;
  double foot_m = edge_m;
  for (auto next = std::next(at); next != outwards.end(); at = next++) {
    const double across_m = std::abs(next->lateral_m - at->lateral_m);
    if (std::abs(next->height_m - at->height_m) > steepest * across_m + distance_epsilon ||
        std::abs(next->lateral_m - edge_m) > widest_m)
      break;
    foot_m = next->lateral_m;
  }
  return foot_m;
}

double height_at(const Row &row, double lateral_m) {
  const std::vector<SectionBoundarySample> &at = row.section->boundaries;
  const auto next = std::ranges::find_if(at, [lateral_m](const auto &sample) {
    return sample.lateral_m >= lateral_m;
  });
  if (next == at.end())
    return at.back().height_m;
  const SectionBoundarySample &before = next == at.begin() ? *next : *std::prev(next);
  // A kerb stands upright: its foot lies right under its top.
  if (std::abs(next->lateral_m - lateral_m) <= distance_epsilon) {
    double lowest_m = next->height_m;
    for (auto same = std::next(next); same != at.end() && same->lateral_m - lateral_m <= distance_epsilon; ++same)
      lowest_m = std::min(lowest_m, same->height_m);
    return lowest_m;
  }
  const double width_m = next->lateral_m - before.lateral_m;
  return width_m <= distance_epsilon
             ? next->height_m
             : std::lerp(before.height_m, next->height_m,
                         (lateral_m - before.lateral_m) / width_m);
}

double busy_of(const RoadLayoutTemplate &layout) {
  return std::min(1.0, 0.25 * static_cast<double>(layout.lane_bands.size()));
}

// Too narrow to keep to a side: everyone drives down the middle.
bool keeps_to_middle(const RoadLayoutTemplate &layout, double paved_m) {
  return paved_m < kNarrowLaneM * static_cast<double>(layout.lane_bands.size());
}

struct Slot {
  double distance_m = 0.0;
  std::int64_t column = 0;
  std::int64_t row = 0;
};

class WearBuilder {
public:
  WearBuilder(std::vector<Row> rows, WearMesh &mesh)
      : rows_(std::move(rows)), mesh_(mesh) {}

  [[nodiscard]] double from_m() const { return rows_.front().distance_m; }
  [[nodiscard]] double to_m() const { return rows_.back().distance_m; }

  // `right` and `left` are asked for at each row, from the road's middle line.
  template <typename Right, typename Left>
  void lay(WearKind kind, double share, double strength, double from_m,
           double to_m, Right right, Left left) {
    from_m = std::max(from_m, this->from_m());
    to_m = std::min(to_m, this->to_m());
    if (to_m - from_m <= distance_epsilon)
      return;
    std::vector<double> stops{from_m, to_m};
    double width_m = 0.0;
    for (const Row &row : rows_) {
      if (row.distance_m > from_m + distance_epsilon &&
          row.distance_m < to_m - distance_epsilon)
        stops.push_back(row.distance_m);
      if (row.distance_m >= from_m && row.distance_m <= to_m)
        width_m = std::max(width_m, left(row) - right(row));
    }
    std::ranges::sort(stops);
    const Row &begins = rows_[before(from_m)];
    width_m = std::max(width_m, left(begins) - right(begins));
    if (width_m <= distance_epsilon)
      return;
    const auto faces = static_cast<std::uint32_t>(
        std::max(1.0, std::ceil(width_m / kWidestFaceM)));
    const auto base = static_cast<std::uint32_t>(mesh_.vertices.size());
    for (const double stop : stops) {
      const std::size_t index = before(stop);
      const Row &a = rows_[index];
      const Row &b = rows_[index + 1];
      const double t = (stop - a.distance_m) / (b.distance_m - a.distance_m);
      for (std::uint32_t across = 0; across <= faces; ++across) {
        const double part = static_cast<double>(across) / faces;
        const auto on = [&](const Row &row) {
          const double lateral_m = std::lerp(right(row), left(row), part);
          return place_on_frame(row.frame, lateral_m,
                                height_at(row, lateral_m) + kAboveSurfaceM);
        };
        const Vec3d from = on(a);
        const Vec3d to = on(b);
        mesh_.vertices.push_back({std::lerp(from.x, to.x, t),
                                  std::lerp(from.y, to.y, t),
                                  std::lerp(from.z, to.z, t)});
        mesh_.uv0.push_back({stop - from_m, part * width_m});
      }
    }
    for (std::uint32_t along = 0; along + 1 < stops.size(); ++along) {
      for (std::uint32_t across = 0; across < faces; ++across) {
        const std::uint32_t a = base + along * (faces + 1) + across;
        const std::uint32_t b = a + faces + 1;
        mesh_.indices.insert(mesh_.indices.end(), {a, b, a + 1, a + 1, b, b + 1});
      }
    }
    mesh_.marks.push_back({kind, share, strength, to_m - from_m, width_m, base,
                           static_cast<std::uint32_t>(mesh_.vertices.size()) - base});
  }

  // Held within the asphalt; to the edge where little would be left beside it.
  void lay_dug(double share, double strength, double from_m, double to_m,
               double right_m, double left_m) {
    const Row &half_way = row_at(0.5 * (from_m + to_m));
    const bool to_right = right_m - half_way.right_m < kLeastKeptBesideM;
    const bool to_left = half_way.left_m - left_m < kLeastKeptBesideM;
    lay(to_right ? (to_left ? WearKind::kDugAcross : WearKind::kDugToRight)
                 : (to_left ? WearKind::kDugToLeft : WearKind::kDug),
        share, strength, from_m, to_m,
        [=](const Row &row) { return to_right ? row.right_m : std::max(row.right_m, right_m); },
        [=](const Row &row) { return to_left ? row.left_m : std::min(row.left_m, left_m); });
  }

  // Along the road and across it, for a point the road passes.
  [[nodiscard]] std::optional<Vec2d> on_road(const Vec3d &point) const {
    std::optional<Vec2d> found{};
    double least_m = std::numeric_limits<double>::max();
    for (std::size_t index = 0; index + 1 < rows_.size(); ++index) {
      const Vec3d &a = rows_[index].frame.position;
      const Vec3d &b = rows_[index + 1].frame.position;
      const double x = b.x - a.x;
      const double y = b.y - a.y;
      const double long_m = std::hypot(x, y);
      if (long_m <= distance_epsilon)
        continue;
      const double t = ((point.x - a.x) * x + (point.y - a.y) * y) / (long_m * long_m);
      const double lateral_m = ((point.y - a.y) * x - (point.x - a.x) * y) / long_m;
      // Outside a bend a point is past one length and before the next.
      const double off_m = std::hypot(lateral_m, long_m * (t - std::clamp(t, 0.0, 1.0)));
      if (off_m >= least_m || std::abs(off_m - std::abs(lateral_m)) > 0.05)
        continue;
      least_m = off_m;
      found = Vec2d{std::lerp(rows_[index].distance_m, rows_[index + 1].distance_m, std::clamp(t, 0.0, 1.0)), lateral_m};
    }
    return found;
  }

  [[nodiscard]] Vec3d middle_at(double distance_m) const {
    const std::size_t index = before(distance_m);
    const Row &a = rows_[index];
    const Row &b = rows_[index + 1];
    const double t =
        (distance_m - a.distance_m) / (b.distance_m - a.distance_m);
    return {std::lerp(a.frame.position.x, b.frame.position.x, t),
            std::lerp(a.frame.position.y, b.frame.position.y, t), 0.0};
  }

  [[nodiscard]] const Row &row_at(double distance_m) const {
    return rows_[before(distance_m)];
  }

  // One place for each square of the world that the road runs through.
  [[nodiscard]] std::vector<Slot> slots(double cell_m, Topic topic) const {
    std::vector<Slot> found{};
    std::vector<std::pair<std::int64_t, std::int64_t>> seen{};
    const double step_m = cell_m * 0.25;
    for (double at_m = from_m(); at_m <= to_m(); at_m += step_m) {
      const Vec3d here = middle_at(at_m);
      const auto column = static_cast<std::int64_t>(std::floor(here.x / cell_m));
      const auto row = static_cast<std::int64_t>(std::floor(here.y / cell_m));
      if (std::ranges::find(seen, std::pair{column, row}) != seen.end())
        continue;
      seen.emplace_back(column, row);
      const Vec2d point{
          (static_cast<double>(column) + 0.2 + 0.6 * chance(column, row, topic, 1)) * cell_m,
          (static_cast<double>(row) + 0.2 + 0.6 * chance(column, row, topic, 2)) * cell_m};
      if (const std::optional<double> foot = foot_of(point, at_m, cell_m))
        found.push_back({*foot, column, row});
    }
    return found;
  }

private:
  [[nodiscard]] std::size_t before(double distance_m) const {
    const auto next = std::ranges::upper_bound(rows_, distance_m, {}, &Row::distance_m);
    const auto index = static_cast<std::size_t>(next - rows_.begin());
    return std::clamp<std::size_t>(index, 1, rows_.size() - 1) - 1;
  }

  // Nothing where the road ends before it has passed the point: the road that
  // goes on from there has it.
  [[nodiscard]] std::optional<double> foot_of(Vec2d point, double around_m,
                                              double cell_m) const {
    const auto past = [&](double at_m) {
      const Vec3d here = middle_at(at_m);
      const Vec3d ahead = middle_at(std::min(at_m + 0.1, to_m()));
      const Vec3d behind = middle_at(std::max(at_m - 0.1, from_m()));
      return (here.x - point.x) * (ahead.x - behind.x) +
             (here.y - point.y) * (ahead.y - behind.y);
    };
    double low_m = std::max(from_m(), around_m - 1.5 * cell_m);
    double high_m = std::min(to_m(), around_m + 1.5 * cell_m);
    if (past(low_m) > 0.0 || past(high_m) < 0.0)
      return std::nullopt;
    while (high_m - low_m > 0.01) {
      const double middle_m = 0.5 * (low_m + high_m);
      (past(middle_m) < 0.0 ? low_m : high_m) = middle_m;
    }
    return 0.5 * (low_m + high_m);
  }

  std::vector<Row> rows_{};
  WearMesh &mesh_;
};

// Whole lengths paved anew from side to side, after works or where the road had
// failed. One side often goes on further than the other.
void lay_relaid(WearBuilder &road) {
  constexpr double cell_m = 42.0;
  constexpr double shortest_m = 5.0;
  constexpr double longest_m = 34.0;
  constexpr double stepped = 0.2;
  // The cut is ragged, so the two must lie over each other.
  constexpr double joined_m = 0.2;
  for (const Slot &slot : road.slots(cell_m, Topic::kRelaid)) {
    const auto roll = [&slot](std::uint64_t which) {
      return chance(slot.column, slot.row, Topic::kRelaid, which);
    };
    const double half_m = 0.5 * std::lerp(shortest_m, longest_m, roll(3) * roll(3));
    const double share = 0.05 + 0.95 * roll(4);
    const double from_m = slot.distance_m - half_m;
    const double to_m = slot.distance_m + half_m;
    for (const std::uint64_t end : {0U, 10U}) {
      if (roll(6 + end) > stepped)
        continue;
      const double further_m = std::lerp(0.8, 4.5, roll(7 + end));
      const double begins_m = end == 0 ? from_m - further_m : to_m - joined_m;
      const Row &row = road.row_at(end == 0 ? from_m : to_m);
      const double part_m = std::lerp(0.35, 0.65, roll(8 + end)) * (row.left_m - row.right_m);
      const bool right = roll(9 + end) < 0.5;
      road.lay(right ? WearKind::kDugToRight : WearKind::kDugToLeft, share,
               std::clamp(roll(5) + 0.5 * (roll(10 + end) - 0.5), 0.0, 1.0),
               begins_m, begins_m + further_m + joined_m,
               [=](const Row &at) { return right ? at.right_m : at.left_m - part_m; },
               [=](const Row &at) { return right ? at.right_m + part_m : at.left_m; });
    }
    road.lay(WearKind::kDugAcross, share, roll(5), from_m, to_m,
             [](const Row &row) { return row.right_m; },
             [](const Row &row) { return row.left_m; });
  }
}

struct Pipe {
  double from_m = 0.0;
  double to_m = 0.0;
  double lateral_m = 0.0;
};

std::vector<Pipe> lay_pipes(WearBuilder &road) {
  constexpr double step_m = 1.0;
  constexpr double cell_m = 38.0;
  constexpr double laid_above = 0.56;
  constexpr double shortest_m = 4.0;
  std::vector<Pipe> pipes{};
  std::optional<double> began{};
  const auto finish = [&](double to_m) {
    if (began.has_value() && to_m - *began >= shortest_m) {
      const double middle_m = 0.5 * (*began + to_m);
      const Vec3d at = road.middle_at(middle_m);
      const Row &row = road.row_at(middle_m);
      const double side = smooth_chance(at, 160.0, Topic::kPipeSide);
      const double lateral_m = std::lerp(row.right_m, row.left_m, 0.2 + 0.6 * side);
      const double half_m = 0.5 * kLeastDugWidthM + kReinstatedBesideM;
      pipes.push_back({*began, to_m, lateral_m});
      road.lay_dug(0.15 + 0.5 * smooth_chance(at, 90.0, Topic::kDug),
                   smooth_chance(at, 70.0, Topic::kLid), *began, to_m,
                   lateral_m - half_m, lateral_m + half_m);
    }
    began.reset();
  };
  for (double at_m = road.from_m(); at_m < road.to_m(); at_m += step_m) {
    const bool laid =
        smooth_chance(road.middle_at(at_m), cell_m, Topic::kPipe) > laid_above;
    if (laid && !began.has_value())
      began = at_m;
    if (!laid)
      finish(at_m);
  }
  finish(road.to_m());
  return pipes;
}

// Branches from a pipe to the lots, and holes dug for one repair.
void lay_dug_places(WearBuilder &road, const std::vector<Pipe> &pipes) {
  constexpr double cell_m = 9.0;
  for (const Slot &slot : road.slots(cell_m, Topic::kDug)) {
    const auto roll = [&slot](std::uint64_t which) {
      return chance(slot.column, slot.row, Topic::kDug, which);
    };
    const double half_m =
        0.5 * kLeastDugWidthM + kReinstatedBesideM + 0.25 * roll(3);
    const Row &row = road.row_at(slot.distance_m);
    const auto pipe = std::ranges::find_if(pipes, [&slot](const Pipe &item) {
      return slot.distance_m > item.from_m && slot.distance_m < item.to_m;
    });
    double right_m = row.right_m;
    double left_m = row.left_m;
    double long_half_m = half_m;
    if (pipe != pipes.end()) {
      (roll(4) < 0.5 ? left_m : right_m) = pipe->lateral_m;
    } else if (roll(4) < 0.75) {
      const double wide_m = 1.1 + 1.6 * roll(5);
      const double room_m = std::max(0.0, row.left_m - row.right_m - wide_m);
      right_m = row.right_m + room_m * roll(6);
      left_m = std::min(row.left_m, right_m + wide_m);
      long_half_m = half_m + 1.2 * roll(7) * roll(7);
    }
    road.lay_dug(0.1 + 0.9 * roll(8), roll(9), slot.distance_m - long_half_m,
                 slot.distance_m + long_half_m, right_m, left_m);
  }
}

void lay_covers(WearBuilder &road) {
  struct Laid {
    Vec2d at{};
    double size_m = 0.0;
  };
  std::vector<Laid> laid{};
  const auto cover = [&road, &laid](WearKind kind, const Slot &slot, Topic topic,
                             double size_m, double lateral_m) {
    const double half_m = 0.5 * size_m;
    const Vec2d at{slot.distance_m, lateral_m};
    // Squares that meet may each have theirs at the same place.
    if (std::ranges::any_of(laid, [&](const Laid &other) {
          return std::hypot(other.at.x - at.x, other.at.y - at.y) < 0.5 * (other.size_m + size_m) + 0.1;
        }))
      return;
    laid.push_back({at, size_m});
    road.lay(kind, chance(slot.column, slot.row, topic, 3),
             chance(slot.column, slot.row, topic, 4), slot.distance_m - half_m,
             slot.distance_m + half_m,
             [=](const Row &) { return lateral_m - half_m; },
             [=](const Row &) { return lateral_m + half_m; });
  };
  const auto fits = [&road](const Slot &slot, double size_m) {
    const Row &row = road.row_at(slot.distance_m);
    return slot.distance_m - size_m > road.from_m() &&
           slot.distance_m + size_m < road.to_m() &&
           row.left_m - row.right_m > 2.0 * size_m;
  };
  constexpr double manhole_m = 1.2;
  for (const Slot &slot : road.slots(28.0, Topic::kManhole)) {
    if (!fits(slot, manhole_m))
      continue;
    const Row &row = road.row_at(slot.distance_m);
    const double part = 0.5 + 0.3 * (chance(slot.column, slot.row, Topic::kManhole, 5) - 0.5);
    cover(WearKind::kManhole, slot, Topic::kManhole, manhole_m,
          std::lerp(row.right_m, row.left_m, part));
  }
  constexpr double lid_m = 0.34;
  for (const Slot &slot : road.slots(8.0, Topic::kLid)) {
    if (!fits(slot, lid_m))
      continue;
    const Row &row = road.row_at(slot.distance_m);
    const double inside_m = 0.35 + 0.7 * chance(slot.column, slot.row, Topic::kLid, 5);
    cover(WearKind::kLid, slot, Topic::kLid, lid_m,
          chance(slot.column, slot.row, Topic::kLid, 6) < 0.5
              ? row.right_m + inside_m
              : row.left_m - inside_m);
  }
}

void lay_gutters(WearBuilder &road, bool drained) {
  constexpr double least_gutter_m = 0.15;
  constexpr double silted_m = 3.0;
  const Row &half_way = road.row_at(0.5 * (road.from_m() + road.to_m()));
  const auto lay = [&](WearKind kind, auto right, auto left, std::uint64_t side) {
    if (left(half_way) - right(half_way) < least_gutter_m)
      return;
    const bool foot_first = kind == WearKind::kRightGutter;
    road.lay(kind, 0.0, 1.0, road.from_m(), road.to_m(),
             [&](const Row &row) { return right(row) - (foot_first ? 0.0 : kOverGutterM); },
             [&](const Row &row) { return left(row) + (foot_first ? kOverGutterM : 0.0); });
    if (!drained)
      return;
    for (const Slot &slot : road.slots(18.0, Topic::kDrain)) {
      // Not opposite each other.
      const double at_m = slot.distance_m + 7.0 * (chance(slot.column, slot.row, Topic::kDrain, 3 + side) - 0.5);
      if (at_m - 0.5 * silted_m < road.from_m() || at_m + 0.5 * silted_m > road.to_m())
        continue;
      road.lay(WearKind::kDrain, 0.0, chance(slot.column, slot.row, Topic::kDrain, 5 + side),
               at_m - 0.5 * silted_m, at_m + 0.5 * silted_m, right, left);
    }
  };
  lay(WearKind::kRightGutter, [](const Row &row) { return row.right_foot_m; },
      [](const Row &row) { return row.right_m; }, 0);
  lay(WearKind::kLeftGutter, [](const Row &row) { return row.left_m; },
      [](const Row &row) { return row.left_foot_m; }, 1);
}

// `rails` run from the edge of the asphalt outwards.
void lay_corner_gutter(const std::vector<const std::vector<Vec3d> *> &rails, WearMesh &mesh) {
  constexpr double steepest = 0.35;
  constexpr double widest_m = 0.8;
  constexpr double least_gutter_m = 0.15;
  const auto across_m = [](const Vec3d &a, const Vec3d &b) { return std::hypot(b.x - a.x, b.y - a.y); };
  const std::vector<Vec3d> &lip = *rails.front();
  std::size_t foot = 0;
  while (foot + 1 < rails.size()) {
    const auto flat = [&](std::size_t at) {
      const Vec3d &from = (*rails[foot])[at];
      const Vec3d &to = (*rails[foot + 1])[at];
      return std::abs(to.z - from.z) <= steepest * across_m(from, to) + distance_epsilon &&
             across_m(lip[at], to) <= widest_m;
    };
    if (!std::ranges::all_of(std::views::iota(std::size_t{0}, lip.size()), flat))
      break;
    ++foot;
  }
  double width_m = 0.0;
  for (std::size_t at = 0; at < lip.size(); ++at)
    width_m = std::max(width_m, across_m((*rails[foot])[at], lip[at]));
  if (width_m < least_gutter_m)
    return;
  width_m += kOverGutterM;

  const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
  const auto columns = static_cast<std::uint32_t>(foot + 2);
  double along_m = 0.0;
  for (std::size_t at = 0; at < lip.size(); ++at) {
    if (at > 0)
      along_m += across_m(lip[at - 1], lip[at]);
    const Vec3d &start = (*rails[foot])[at];
    const double here_m = across_m(start, lip[at]);
    for (std::size_t rail = foot + 1; rail-- > 0;) {
      const Vec3d &point = (*rails[rail])[at];
      mesh.vertices.push_back({point.x, point.y, point.z + kAboveSurfaceM});
      const double part = here_m > distance_epsilon ? across_m(start, point) / here_m : 0.0;
      mesh.uv0.push_back({along_m, part * (width_m - kOverGutterM)});
    }
    const double over = here_m > distance_epsilon ? kOverGutterM / here_m : 0.0;
    mesh.vertices.push_back({std::lerp(start.x, lip[at].x, 1.0 + over),
                             std::lerp(start.y, lip[at].y, 1.0 + over),
                             lip[at].z + kAboveSurfaceM});
    mesh.uv0.push_back({along_m, width_m});
  }
  if (along_m <= distance_epsilon) {
    mesh.vertices.resize(base);
    mesh.uv0.resize(base);
    return;
  }
  const Vec3d &a = lip[0];
  const Vec3d &b = lip[1];
  const Vec3d &c = (*rails[foot])[0];
  const bool lip_is_left = (b.x - a.x) * (a.y - c.y) - (b.y - a.y) * (a.x - c.x) > 0.0;
  for (std::uint32_t row = 0; row + 1 < lip.size(); ++row) {
    for (std::uint32_t column = 0; column + 1 < columns; ++column) {
      const std::uint32_t here = base + row * columns + column;
      const std::uint32_t next = here + columns;
      if (lip_is_left)
        mesh.indices.insert(mesh.indices.end(), {here, next, here + 1, here + 1, next, next + 1});
      else
        mesh.indices.insert(mesh.indices.end(), {here, here + 1, next, here + 1, next + 1, next});
    }
  }
  mesh.marks.push_back({WearKind::kRightGutter, 0.0, 1.0, along_m, width_m, base,
                        static_cast<std::uint32_t>(mesh.vertices.size()) - base});
}

// The wheels at one mouth. Without lanes to keep to, they come and go in one line.
struct Wheels {
  Vec2d at{};
  bool comes = true;
  bool goes = true;
};
struct Mouth {
  Vec2d away{};
  double paved_m = 0.0;
  double strength = 0.0;
  std::vector<Wheels> wheels{};
};

Result<std::vector<Mouth>> mouths_of(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                                     const SegmentIndex &segments) {
  using Out = Result<std::vector<Mouth>>;
  std::vector<Mouth> mouths{};
  for (const ResolvedApproach &approach : connection.approaches) {
    const DerivedSegment *segment = segments.find(approach.key.segment_id);
    const SectionEvaluation *section =
        segment == nullptr ? nullptr : FindSectionAt(*segment, approach.gate_segment_distance_m);
    if (section == nullptr)
      return Out::Fail(CommitFailureCategory::kInternalError, "wheels have no road to come from");
    const auto paved = internal::find_paved_span(section->surface_styles);
    if (!paved.has_value())
      continue;
    const Result<RoadLayoutTemplate> layout =
        internal::template_at(graph, *internal::find_segment(graph, approach.key.segment_id),
                              approach.gate_segment_distance_m, segment->length_m);
    if (!layout.ok)
      return Out::Fail(layout.failure_category, layout.error);
    const bool starts_here = approach.key.endpoint_role == EndpointRole::kStart;
    const double right_m = section->boundaries[paved->first].lateral_m;
    const double left_m = section->boundaries[paved->last + 1].lateral_m;
    const auto at = [&](double lateral_m) {
      const double across_m = starts_here ? lateral_m : -lateral_m;
      return Vec2d{approach.gate.position.x + approach.gate.lateral.x * across_m,
                   approach.gate.position.y + approach.gate.lateral.y * across_m};
    };
    Mouth mouth{{approach.gate.tangent.x, approach.gate.tangent.y}, left_m - right_m,
                std::lerp(0.5, 1.0, busy_of(layout.value))};
    if (keeps_to_middle(layout.value, mouth.paved_m)) {
      mouth.wheels.push_back({at(0.5 * (right_m + left_m))});
    } else {
      for (const LaneBand &lane : layout.value.lane_bands) {
        const Result<internal::LaneSectionPosition> middle = internal::lane_position(layout.value, lane, *section);
        if (!middle.ok)
          return Out::Fail(middle.failure_category, middle.error);
        const bool leaves = (lane.direction == LaneTravelDirection::kAlongSegment) == starts_here;
        mouth.wheels.push_back({at(middle.value.lateral_m), !leaves, leaves});
      }
    }
    mouths.push_back(std::move(mouth));
  }
  return Out::Ok(std::move(mouths));
}

} // namespace

Result<std::vector<double>> driven_middles(const RoadLayoutTemplate &layout, const SectionEvaluation &section) {
  using Out = Result<std::vector<double>>;
  const auto paved = internal::find_paved_span(section.surface_styles);
  if (!paved.has_value())
    return Out::Ok({});
  const double right_m = section.boundaries[paved->first].lateral_m;
  const double left_m = section.boundaries[paved->last + 1].lateral_m;
  if (keeps_to_middle(layout, left_m - right_m))
    return Out::Ok({0.5 * (right_m + left_m)});
  std::vector<double> middles{};
  for (const LaneBand &lane : layout.lane_bands) {
    const Result<internal::LaneSectionPosition> middle = internal::lane_position(layout, lane, section);
    if (!middle.ok)
      return Out::Fail(middle.failure_category, middle.error);
    middles.push_back(middle.value.lateral_m);
  }
  std::ranges::sort(middles);
  return Out::Ok(std::move(middles));
}

std::optional<double> surface_height_at(const std::vector<Mesh> &meshes, Vec2d at) {
  // A mouth lies on the very edge of the surface.
  constexpr double kBesideM = 0.02;
  // In a sharp corner a place can be farther from the triangle than from the lines of its sides.
  constexpr double kFarM = 1.0;
  const RenderStyleRef asphalt = RenderStyleFromSurface(builtin_surface_styles::kAsphalt);
  for (const Mesh &mesh : meshes) {
    if (mesh.style != asphalt)
      continue;
    for (std::size_t index = 0; index + 2 < mesh.indices.size(); index += 3) {
      const Vec3d &a = mesh.vertices[mesh.indices[index]];
      const Vec3d &b = mesh.vertices[mesh.indices[index + 1]];
      const Vec3d &c = mesh.vertices[mesh.indices[index + 2]];
      if (at.x < std::min({a.x, b.x, c.x}) - kFarM || at.x > std::max({a.x, b.x, c.x}) + kFarM ||
          at.y < std::min({a.y, b.y, c.y}) - kFarM || at.y > std::max({a.y, b.y, c.y}) + kFarM)
        continue;
      const double twice_m2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (std::abs(twice_m2) <= distance_epsilon)
        continue;
      const auto part = [&](const Vec3d &from, const Vec3d &to) {
        const double value = ((to.x - from.x) * (at.y - from.y) - (to.y - from.y) * (at.x - from.x)) / twice_m2;
        const double outside_m = -value * std::abs(twice_m2) / std::max(distance_epsilon, std::hypot(to.x - from.x, to.y - from.y));
        return outside_m <= kBesideM ? std::optional{value} : std::nullopt;
      };
      const auto of_a = part(b, c);
      const auto of_b = part(c, a);
      const auto of_c = part(a, b);
      if (of_a && of_b && of_c)
        return a.z * *of_a + b.z * *of_b + c.z * *of_c;
    }
  }
  return std::nullopt;
}

namespace {

void lay_driven_band(const std::vector<Mesh> &meshes, const Mouth &from, Vec2d start,
                     const Mouth &to, Vec2d end, double strength, WearMesh &mesh) {
  constexpr double kRowM = 0.4;
  const double apart_m = std::hypot(end.x - start.x, end.y - start.y);
  const double width_m = std::min({kDrivenWidthM, from.paved_m, to.paved_m});
  if (apart_m <= kRowM || width_m <= distance_epsilon)
    return;
  const double reach_m = 0.39 * apart_m;
  const Vec2d first{start.x - from.away.x * reach_m, start.y - from.away.y * reach_m};
  const Vec2d second{end.x - to.away.x * reach_m, end.y - to.away.y * reach_m};
  const auto rows = static_cast<std::uint32_t>(std::max(2.0, std::ceil(1.2 * apart_m / kRowM)));
  const auto faces = static_cast<std::uint32_t>(std::max(1.0, std::ceil(width_m / kWidestFaceM)));
  const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
  std::vector<bool> lies{};
  Vec2d before = start;
  double along_m = 0.0;
  for (std::uint32_t row = 0; row <= rows; ++row) {
    const double t = static_cast<double>(row) / rows;
    const double u = 1.0 - t;
    const auto blend = [&](double a, double b, double c, double d) {
      return u * u * u * a + 3.0 * u * u * t * b + 3.0 * u * t * t * c + t * t * t * d;
    };
    const auto slope = [&](double a, double b, double c, double d) {
      return u * u * (b - a) + 2.0 * u * t * (c - b) + t * t * (d - c);
    };
    const Vec2d at{blend(start.x, first.x, second.x, end.x), blend(start.y, first.y, second.y, end.y)};
    const Vec2d ahead{slope(start.x, first.x, second.x, end.x), slope(start.y, first.y, second.y, end.y)};
    const double speed = std::max(distance_epsilon, std::hypot(ahead.x, ahead.y));
    along_m += std::hypot(at.x - before.x, at.y - before.y);
    before = at;
    for (std::uint32_t across = 0; across <= faces; ++across) {
      const double part = static_cast<double>(across) / faces;
      const double beside_m = (part - 0.5) * width_m;
      const Vec2d place{at.x - ahead.y / speed * beside_m, at.y + ahead.x / speed * beside_m};
      const std::optional<double> height_m = surface_height_at(meshes, place);
      lies.push_back(height_m.has_value());
      mesh.vertices.push_back({place.x, place.y, height_m.value_or(0.0) + kAboveSurfaceM});
      mesh.uv0.push_back({along_m, part * width_m});
    }
  }
  const std::size_t indices = mesh.indices.size();
  for (std::uint32_t row = 0; row < rows; ++row) {
    for (std::uint32_t across = 0; across < faces; ++across) {
      const std::uint32_t a = row * (faces + 1) + across;
      const std::uint32_t b = a + faces + 1;
      if (lies[a] && lies[b] && lies[a + 1] && lies[b + 1])
        mesh.indices.insert(mesh.indices.end(), {base + a, base + b, base + a + 1, base + a + 1, base + b, base + b + 1});
    }
  }
  if (mesh.indices.size() == indices) {
    mesh.vertices.resize(base);
    mesh.uv0.resize(base);
    return;
  }
  mesh.marks.push_back({WearKind::kDrivenAcross, 0.0, strength, along_m, width_m, base,
                        static_cast<std::uint32_t>(mesh.vertices.size()) - base});
}

std::vector<std::size_t> from_left(const Mouth &mouth, Vec2d heading, bool Wheels::*uses) {
  std::vector<std::size_t> order{};
  for (std::size_t index = 0; index < mouth.wheels.size(); ++index) {
    if (mouth.wheels[index].*uses)
      order.push_back(index);
  }
  std::ranges::sort(order, std::ranges::greater{}, [&](std::size_t index) {
    const Vec2d at = mouth.wheels[index].at;
    return heading.x * at.y - heading.y * at.x;
  });
  return order;
}

Result<bool> lay_driven_across(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                               const SegmentIndex &segments, const std::vector<Mesh> &meshes, WearMesh &mesh) {
  constexpr double kStraightOn = 0.87;
  Result<std::vector<Mouth>> found = mouths_of(graph, connection, segments);
  if (!found.ok)
    return Result<bool>::Fail(found.failure_category, found.error);
  const std::vector<Mouth> &mouths = found.value;
  struct Band {
    std::array<std::size_t, 2> mouth{};
    std::array<std::size_t, 2> wheels{};
    double weight = 0.0;
  };
  std::vector<Band> bands{};
  std::vector<std::vector<std::array<double, 2>>> taken(mouths.size());
  for (std::size_t mouth = 0; mouth < mouths.size(); ++mouth)
    taken[mouth].resize(mouths[mouth].wheels.size());
  for (std::size_t from = 0; from < mouths.size(); ++from) {
    for (std::size_t to = 0; to < mouths.size(); ++to) {
      if (from == to)
        continue;
      const Vec2d heading{-mouths[from].away.x, -mouths[from].away.y};
      const Vec2d leaving = mouths[to].away;
      const bool straight = heading.x * leaving.x + heading.y * leaving.y > kStraightOn;
      // Lanes keep their order from left to right; who turns drives on the side of the turn.
      std::vector<std::size_t> comes = from_left(mouths[from], heading, &Wheels::comes);
      std::vector<std::size_t> goes = from_left(mouths[to], leaving, &Wheels::goes);
      if (comes.empty() || goes.empty())
        continue;
      if (!straight) {
        const bool to_left = heading.x * leaving.y - heading.y * leaving.x > 0.0;
        comes = {to_left ? comes.front() : comes.back()};
        goes = {to_left ? goes.front() : goes.back()};
      }
      std::vector<Band> here{};
      for (std::size_t lane = 0; lane < std::min(comes.size(), goes.size()); ++lane) {
        // The same line both ways is one band.
        if (from < to || !mouths[from].wheels[comes[lane]].goes || !mouths[to].wheels[goes[lane]].comes)
          here.push_back({{from, to}, {comes[lane], goes[lane]}, straight ? 2.0 : 1.0});
      }
      for (const Band &band : here) {
        taken[from][band.wheels[0]][0] += band.weight;
        taken[to][band.wheels[1]][1] += band.weight;
        const Wheels &source = mouths[from].wheels[band.wheels[0]];
        const Wheels &target = mouths[to].wheels[band.wheels[1]];
        if (source.goes) taken[from][band.wheels[0]][1] += band.weight;
        if (target.comes) taken[to][band.wheels[1]][0] += band.weight;
        bands.push_back(band);
      }
    }
  }
  for (const Band &band : bands) {
    const auto share = [&](std::size_t end) {
      const auto &all = taken[band.mouth[end]][band.wheels[end]];
      return mouths[band.mouth[end]].strength * band.weight / std::max(all[0], all[1]);
    };
    lay_driven_band(meshes, mouths[band.mouth[0]], mouths[band.mouth[0]].wheels[band.wheels[0]].at,
                    mouths[band.mouth[1]], mouths[band.mouth[1]].wheels[band.wheels[1]].at,
                    0.5 * (share(0) + share(1)), mesh);
  }
  return Result<bool>::Ok(true);
}

Result<std::vector<Row>> asphalt_rows(const DerivedSegment &segment) {
  using Out = Result<std::vector<Row>>;
  std::vector<Row> rows{};
  for (const double distance : segment.surface_segment_distances_m) {
    const Result<RoadFrame> frame = road_frame_at(segment, distance);
    const SectionEvaluation *section = FindSectionAt(segment, distance);
    if (!frame.ok || section == nullptr)
      return Out::Fail(CommitFailureCategory::kInternalError,
                       "road wear sample is missing");
    const auto paved = internal::find_paved_span(section->surface_styles);
    if (!paved.has_value())
      return Out::Ok({});
    if (!rows.empty() && distance - rows.back().distance_m <= distance_epsilon)
      continue;
    const std::span<const SectionBoundarySample> all{section->boundaries};
    const std::span<const SectionBoundarySample> left = all.subspan(paved->last + 1);
    const std::span<const SectionBoundarySample> right = all.first(paved->first + 1);
    rows.push_back({distance, frame.value, section, right.back().lateral_m,
                    left.front().lateral_m,
                    kerb_foot(std::ranges::subrange(right.rbegin(), right.rend())),
                    kerb_foot(left), all.front().lateral_m,
                    all.back().lateral_m});
  }
  return Out::Ok(std::move(rows));
}

// The flat paving a point is on, beside the asphalt.
std::optional<std::pair<double, double>> paving_at(const Row &row, double lateral_m) {
  constexpr double steepest = 0.1;
  const auto &at = row.section->boundaries;
  for (std::size_t index = 0; index + 1 < at.size(); ++index) {
    const double width_m = at[index + 1].lateral_m - at[index].lateral_m;
    if (lateral_m < at[index].lateral_m || lateral_m > at[index + 1].lateral_m || width_m <= distance_epsilon)
      continue;
    if (std::abs(at[index + 1].height_m - at[index].height_m) > steepest * width_m)
      return std::nullopt;
    return std::pair{at[index].lateral_m, at[index + 1].lateral_m};
  }
  return std::nullopt;
}

} // namespace

Result<WearMesh> derive_patches(const DerivedSegment &segment, const std::vector<SetThrough> &things) {
  using Out = Result<WearMesh>;
  constexpr double narrowest_m = 0.1;
  constexpr double same_level_m = 1.0;
  Result<std::vector<Row>> rows = asphalt_rows(segment);
  if (!rows.ok)
    return Out::Fail(rows.failure_category, rows.error);
  WearMesh mesh{};
  mesh.owner_segment_id = segment.id;
  if (rows.value.size() < 2)
    return Out::Ok(std::move(mesh));
  WearBuilder road{std::move(rows.value), mesh};
  for (const SetThrough &set : things) {
    const std::optional<Vec2d> at = road.on_road(set.thing.at);
    if (!at.has_value())
      continue;
    const Row &row = road.row_at(at->x);
    if (std::abs(row.frame.position.z - set.thing.at.z) > same_level_m)
      continue;
    const double half_m = set.thing.radius_m + set.beyond_m;
    const auto close = [&](WearKind kind, double from_m, double to_m) {
      const double right_m = std::max(at->y - half_m, from_m);
      const double left_m = std::min(at->y + half_m, to_m);
      if (left_m - right_m < narrowest_m)
        return;
      road.lay(kind, set.share, set.strength, at->x - half_m, at->x + half_m,
               [right_m](const Row &) { return right_m; }, [left_m](const Row &) { return left_m; });
    };
    close(WearKind::kRefilled, row.right_m, row.left_m);
    if (at->y >= row.right_m && at->y <= row.left_m)
      continue;
    if (const auto paving = paving_at(row, at->y))
      close(WearKind::kMortared, paving->first, paving->second);
  }
  return Out::Ok(std::move(mesh));
}

Result<std::vector<WearMesh>>
derive_segment_wear(const SavedRoadGraph &graph, const DerivedSegment &segment) {
  using Out = Result<std::vector<WearMesh>>;
  Result<std::vector<Row>> rows = asphalt_rows(segment);
  if (!rows.ok)
    return Out::Fail(rows.failure_category, rows.error);
  if (rows.value.size() < 2)
    return Out::Ok({});
  const Result<RoadLayoutTemplate> layout = internal::template_at(
      graph, *internal::find_segment(graph, segment.id),
      0.5 * (segment.surface_start_m + segment.surface_end_m), segment.length_m);
  if (!layout.ok)
    return Out::Fail(layout.failure_category, layout.error);
  WearMesh mesh{};
  mesh.owner_segment_id = segment.id;
  WearBuilder road{std::move(rows.value), mesh};

  // Drawn in this order, each over the one before.
  const RoadStructure *structure = graph.structures.find(
      internal::find_segment(graph, segment.id)->structure);
  const bool on_ground = structure == nullptr ||
                         structure->kind == StructureKind::kCutting;
  if (on_ground) {
    lay_relaid(road);
    lay_dug_places(road, lay_pipes(road));
  }
  const double busy = busy_of(layout.value);
  const auto lay_driven = [&road, busy](auto middle) {
    const auto side = [&middle](const Row &row, double beside_m) {
      return std::clamp(middle(row) + beside_m, row.right_m, row.left_m);
    };
    road.lay(WearKind::kDriven, 0.0, busy, road.from_m(), road.to_m(),
             [&](const Row &row) { return side(row, -0.5 * kDrivenWidthM); },
             [&](const Row &row) { return side(row, 0.5 * kDrivenWidthM); });
  };
  const Row &half_way = road.row_at(0.5 * (road.from_m() + road.to_m()));
  const double paved_m = half_way.left_m - half_way.right_m;
  if (keeps_to_middle(layout.value, paved_m)) {
    lay_driven([](const Row &row) { return 0.5 * (row.right_m + row.left_m); });
  } else {
    for (const LaneBand &lane : layout.value.lane_bands) {
      lay_driven([&lane, &layout](const Row &row) {
        const Result<internal::LaneSectionPosition> middle =
            internal::lane_position(layout.value, lane, *row.section);
        return middle.ok ? middle.value.lateral_m : 0.0;
      });
    }
  }
  const auto inside = [](const Row &row) {
    return std::min(kEdgeDirtWidthM, 0.5 * (row.left_m - row.right_m));
  };
  road.lay(WearKind::kRightEdge, 0.0, 1.0, road.from_m(), road.to_m(),
           [](const Row &row) { return row.right_m; },
           [&](const Row &row) { return row.right_m + inside(row); });
  road.lay(WearKind::kLeftEdge, 0.0, 1.0, road.from_m(), road.to_m(),
           [&](const Row &row) { return row.left_m - inside(row); },
           [](const Row &row) { return row.left_m; });
  lay_gutters(road, on_ground);
  if (on_ground) {
    road.lay(WearKind::kRightVerge, 0.0, 1.0, road.from_m(), road.to_m(),
             [](const Row &row) { return row.right_end_m; },
             [](const Row &row) { return row.right_end_m + kVergeWidthM; });
    road.lay(WearKind::kLeftVerge, 0.0, 1.0, road.from_m(), road.to_m(),
             [](const Row &row) { return row.left_end_m - kVergeWidthM; },
             [](const Row &row) { return row.left_end_m; });
  }
  if (on_ground)
    lay_covers(road);
  return Out::Ok({std::move(mesh)});
}

Result<std::vector<WearMesh>>
derive_connection_wear(const SavedRoadGraph &graph, const ResolvedConnection &connection,
                       const SegmentIndex &segments, const std::vector<Mesh> &meshes) {
  using Out = Result<std::vector<WearMesh>>;
  WearMesh mesh{};
  if (const Result<bool> driven = lay_driven_across(graph, connection, segments, meshes, mesh); !driven.ok)
    return Out::Fail(driven.failure_category, driven.error);
  const RenderStyleRef asphalt = RenderStyleFromSurface(builtin_surface_styles::kAsphalt);
  using Rails = std::vector<const std::vector<Vec3d> *>;

  // Round a corner of a junction the strips start from the asphalt.
  const std::vector<ResolvedSurfaceStrip> &corners = connection.junction_geometry.surface_strips;
  for (std::size_t first = 0; first < corners.size();) {
    Rails rails{&corners[first].left, &corners[first].right};
    std::size_t end = first + 1;
    for (; end < corners.size() && corners[end].left == corners[end - 1].right; ++end)
      rails.push_back(&corners[end].right);
    lay_corner_gutter(rails, mesh);
    first = end;
  }
  // Through a bend they run from one side of the road to the other.
  const std::vector<ResolvedSurfaceStrip> &across = connection.connection_geometry.surface_strips;
  const auto paved = [&asphalt](const ResolvedSurfaceStrip &strip) { return strip.style == asphalt; };
  const auto first_paved = std::ranges::find_if(across, paved);
  if (first_paved != across.end()) {
    Rails left{&first_paved->left};
    for (auto strip = first_paved; strip != across.begin();)
      left.push_back(&(--strip)->left);
    lay_corner_gutter(left, mesh);
    const auto last_paved = std::ranges::find_if(across.rbegin(), across.rend(), paved).base();
    Rails right{&std::prev(last_paved)->right};
    for (auto strip = last_paved; strip != across.end(); ++strip)
      right.push_back(&strip->right);
    lay_corner_gutter(right, mesh);
  }
  if (mesh.marks.empty())
    return Out::Ok({});
  return Out::Ok({std::move(mesh)});
}

} // namespace city::road::generation

namespace city::road {

Result<WearMesh> PatchesAround(const DerivedRoad& derived, RoadSegmentId segment_id,
                               const std::vector<SetThrough>& things) {
  const DerivedSegment* segment = FindDerivedSegment(derived, segment_id);
  if (segment == nullptr)
    return Result<WearMesh>::Fail(CommitFailureCategory::kInvalidInput, "segment does not exist");
  return generation::derive_patches(*segment, things);
}

} // namespace city::road
