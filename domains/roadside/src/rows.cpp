#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::roadside {
namespace {

// Below this a row runs beside a wire rather than across it.
constexpr double kAcross = 0.3;
constexpr double kSamePlaceM = 0.05;
// Houses stand back from the edge of the road by about this much.
constexpr double kBesideRoadM = 2.0;
constexpr double kOverLandM = 1.0;

struct Room {
  const RowEdge* edge = nullptr;
  double from_m = 0.0;
  double to_m = 0.0;
  double inset_m = 0.0;
  // From the start of the row.
  double begins_m = 0.0;

  double length_m() const { return std::abs(to_m - from_m); }

  Point at(double walked_m) const {
    const double along = from_m + (to_m > from_m ? 1.0 : -1.0) * std::clamp(walked_m, 0.0, length_m());
    return *place_of({0, edge->edge.line.key, {End::kStart, along}, inset_m}, edge->edge.line);
  }
};

double apart(const Point& a, const Point& b) { return std::hypot(b.x - a.x, b.y - a.y); }

std::vector<Room> rooms_of(const std::vector<RowEdge>& edges, const RowRules& rules) {
  std::vector<Room> rooms{};
  for (const RowEdge& item : edges) {
    const EdgeLine& line = item.edge.line;
    if (line.points.size() < 2) continue;
    double open_m = line.along_m.front() + rules.off_corner_m;
    const double end_m = line.along_m.back() - rules.off_corner_m;
    const double inset_m = post_insets(item.edge.walkway_m, item.edge.gutter_m, rules.clearance).back();
    std::vector<std::pair<double, double>> clear = item.edge.kept_clear;
    for (auto& [from_m, to_m] : clear) {
      from_m -= rules.clearance.radius_m;
      to_m += rules.clearance.radius_m;
    }
    std::ranges::sort(clear);
    clear.emplace_back(end_m, end_m);
    std::vector<Room> here{};
    for (const auto& [from_m, to_m] : clear) {
      const double close_m = std::min(from_m, end_m);
      if (close_m > open_m) here.push_back({&item, open_m, close_m, inset_m});
      open_m = std::max(open_m, to_m);
    }
    if (!item.forward) {
      std::ranges::reverse(here);
      for (Room& room : here) std::swap(room.from_m, room.to_m);
    }
    rooms.insert(rooms.end(), here.begin(), here.end());
  }
  for (std::size_t index = 1; index < rooms.size(); ++index) {
    const Room& last = rooms[index - 1];
    rooms[index].begins_m =
        last.begins_m + last.length_m() + apart(last.at(last.length_m()), rooms[index].at(0.0));
  }
  return rooms;
}

// The nearest place to `walked_m` where a post may stand.
double allowed(const std::vector<Room>& rooms, double walked_m) {
  double nearest_m = std::numeric_limits<double>::infinity();
  double best_m = 0.0;
  for (const Room& room : rooms) {
    const double at_m = std::clamp(walked_m, room.begins_m, room.begins_m + room.length_m());
    if (std::abs(at_m - walked_m) >= nearest_m) continue;
    nearest_m = std::abs(at_m - walked_m);
    best_m = at_m;
  }
  return best_m;
}

Point place_at(const std::vector<Room>& rooms, double walked_m) {
  const auto after = std::ranges::upper_bound(rooms, walked_m, {}, &Room::begins_m);
  const Room& room = after == rooms.begin() ? *after : *std::prev(after);
  return room.at(walked_m - room.begins_m);
}

// Where the row passes other roads, so that a post stands ready to hold their lines.
std::vector<double> corners_of(const std::vector<RowEdge>& edges, const std::vector<Room>& rooms) {
  std::vector<double> corners{};
  for (std::size_t index = 0; index + 1 < rooms.size(); ++index) {
    const Room& room = rooms[index];
    const Room& next = rooms[index + 1];
    if (room.edge == next.edge) continue;
    const auto from = static_cast<std::size_t>(room.edge - edges.data());
    const auto to = static_cast<std::size_t>(next.edge - edges.data());
    if (!std::any_of(edges.begin() + static_cast<std::ptrdiff_t>(from), edges.begin() + static_cast<std::ptrdiff_t>(to),
                     [](const RowEdge& edge) { return edge.roads_join_after; }))
      continue;
    const auto off_corner = [](const Room& at, double here_m, bool ending) {
      const EdgeLine& line = at.edge->edge.line;
      return std::abs((at.edge->forward == ending ? line.along_m.back() : line.along_m.front()) - here_m);
    };
    const bool near_side = off_corner(room, room.to_m, true) <= off_corner(next, next.from_m, false);
    corners.push_back(near_side ? room.begins_m + room.length_m() : next.begins_m);
  }
  return corners;
}

// Where the row turns too sharply for the wire between two posts to follow it.
std::vector<double> bends_of(const std::vector<Room>& rooms, double length_m) {
  constexpr double kArmM = 6.0;
  constexpr double kSharp = 0.866; // the cosine of 30 degrees
  std::vector<double> bends{};
  double sharpest = kSharp;
  for (double at_m = kArmM; at_m <= length_m - kArmM; at_m += 0.5) {
    const Point back = place_at(rooms, at_m - kArmM);
    const Point here = place_at(rooms, at_m);
    const Point on = place_at(rooms, at_m + kArmM);
    const double size = apart(back, here) * apart(here, on);
    const double straight =
        size <= 0.0 ? 1.0
                    : ((here.x - back.x) * (on.x - here.x) + (here.y - back.y) * (on.y - here.y)) / size;
    if (straight > kSharp) {
      sharpest = kSharp;
      continue;
    }
    if (straight >= sharpest) continue;
    if (sharpest < kSharp) bends.pop_back();
    bends.push_back(allowed(rooms, at_m));
    sharpest = straight;
  }
  return bends;
}

// Whether a post on the other side of the road stands right across.
bool faces_one(const std::vector<Room>& rooms, double at_m, const std::vector<Point>& facing, double off_m) {
  constexpr double kWidestM = 20.0;
  const Point here = place_at(rooms, at_m);
  const Point back = place_at(rooms, at_m - 1.0);
  const Point on = place_at(rooms, at_m + 1.0);
  const double long_m = apart(back, on);
  if (long_m <= 0.0) return false;
  return std::ranges::any_of(facing, [&](const Point& post) {
    const double along = ((post.x - here.x) * (on.x - back.x) + (post.y - here.y) * (on.y - back.y)) / long_m;
    return apart(here, post) < kWidestM && std::abs(along) < off_m;
  });
}

// -1 to 1, the same for the same place.
double chance(const Point& at) {
  const double value = std::sin(at.x * 12.9898 + at.y * 78.233) * 43758.5453;
  return (value - std::floor(value)) * 2.0 - 1.0;
}

struct Meeting {
  double along_first = 0.0;
  double along_second = 0.0;
};

std::optional<Meeting> meeting(const Point& a, const Point& b, const Point& c, const Point& d) {
  const double ux = b.x - a.x;
  const double uy = b.y - a.y;
  const double vx = d.x - c.x;
  const double vy = d.y - c.y;
  const double turn = ux * vy - uy * vx;
  if (std::abs(turn) <= kAcross * std::hypot(ux, uy) * std::hypot(vx, vy)) return std::nullopt;
  const double t = ((c.x - a.x) * vy - (c.y - a.y) * vx) / turn;
  const double s = ((c.x - a.x) * uy - (c.y - a.y) * ux) / turn;
  if (t < 0.0 || t > 1.0 || s < 0.0 || s > 1.0) return std::nullopt;
  return Meeting{t, s};
}

} // namespace

std::vector<Point> plan_row(const std::vector<RowEdge>& edges, const RowRules& rules,
                            const std::vector<Point>& facing, const std::vector<Point>& others,
                            const std::optional<Point>& awaited) {
  const std::vector<Room> rooms = rooms_of(edges, rules);
  if (rooms.empty()) return {};
  const double length_m = rooms.back().begins_m + rooms.back().length_m();

  const auto crowded = [&](double at_m) {
    const Point here = place_at(rooms, at_m);
    return std::ranges::any_of(others, [&](const Point& post) { return apart(here, post) < rules.closest_m; });
  };
  // `ways` are the sides to which the post may move.
  const auto clear_of_others = [&](double even_m, std::initializer_list<double> ways) {
    for (const double shift : {0.0, 1.0, 2.0, 3.0})
      for (const double way : ways) {
        const double at_m = allowed(rooms, std::clamp(even_m + way * shift * rules.off_facing_m, 0.0, length_m));
        if (!crowded(at_m) && !faces_one(rooms, at_m, facing, rules.off_facing_m)) return at_m;
      }
    return allowed(rooms, even_m);
  };
  const auto lone_post = [&]() -> std::vector<Point> {
    const double at_m = clear_of_others(length_m * 0.5, {1.0, -1.0});
    if (crowded(at_m)) return {};
    return {place_at(rooms, at_m)};
  };
  if (length_m < rules.closest_m) return lone_post();
  std::vector<double> bends = bends_of(rooms, length_m);
  for (double& bend_m : bends) bend_m = clear_of_others(bend_m, {1.0, -1.0});
  if (awaited.has_value()) {
    double nearest_m = 0.0;
    for (double at_m = 0.0; at_m <= length_m; at_m += 0.25)
      if (apart(place_at(rooms, at_m), *awaited) < apart(place_at(rooms, nearest_m), *awaited)) nearest_m = at_m;
    if (!crowded(nearest_m) && std::ranges::none_of(bends, [&](double bend_m) {
          return std::abs(bend_m - nearest_m) < rules.closest_m;
        }))
      bends.push_back(nearest_m);
  }
  std::vector<double> places = corners_of(edges, rooms);
  std::erase_if(places, crowded);
  places.push_back(clear_of_others(0.0, {1.0}));
  places.push_back(clear_of_others(length_m, {-1.0}));
  // Without its post at a bend the wire would leave the road, so the others give way.
  std::erase_if(places, [&](double at_m) {
    return std::ranges::any_of(bends, [&](double bend_m) { return std::abs(bend_m - at_m) < rules.closest_m; });
  });
  const double first_m = std::ranges::min(places.empty() ? bends : places);
  const double last_m = std::ranges::max(places.empty() ? bends : places);
  if (bends.empty() && last_m - first_m < rules.closest_m) return lone_post();
  places.insert(places.end(), bends.begin(), bends.end());
  std::ranges::sort(places);
  std::vector<double> held{};
  for (const double at_m : places) {
    if (!held.empty() && at_m - held.back() < rules.closest_m) {
      if (at_m != last_m || held.size() == 1) continue;
      held.pop_back();
    }
    held.push_back(at_m);
  }

  std::vector<double> walked{held.front()};
  for (std::size_t stretch = 1; stretch < held.size(); ++stretch) {
    const double from_m = held[stretch - 1];
    const double to_m = held[stretch];
    const auto count = static_cast<std::size_t>(std::max(1.0, std::round((to_m - from_m) / rules.spacing_m)));
    const double step_m = (to_m - from_m) / static_cast<double>(count);
    for (std::size_t index = 1; index < count; ++index) {
      const double even_m = from_m + step_m * static_cast<double>(index);
      const double at_m = clear_of_others(even_m + chance(place_at(rooms, even_m)) * rules.uneven_m, {1.0, -1.0});
      if (at_m - walked.back() >= rules.closest_m && to_m - at_m >= rules.closest_m) walked.push_back(at_m);
    }
    walked.push_back(to_m);
  }

  for (std::size_t index = 1; index < walked.size();) {
    const double from_m = walked[index - 1];
    const double to_m = walked[index];
    const Point a = place_at(rooms, from_m);
    const Point b = place_at(rooms, to_m);
    const double chord_m = apart(a, b);
    double farthest_m = rules.bow_m;
    double worst_m = 0.0;
    for (double at_m = from_m + rules.closest_m; at_m <= to_m - rules.closest_m; at_m += 1.0) {
      const Point point = place_at(rooms, at_m);
      const double off_m =
          std::abs((point.x - a.x) * (b.y - a.y) - (point.y - a.y) * (b.x - a.x)) / std::max(chord_m, 1e-9);
      if (off_m <= farthest_m) continue;
      // Past a sharp corner the way there is longer than the distance.
      const double here_m = allowed(rooms, at_m);
      const Point here = place_at(rooms, here_m);
      if (crowded(here_m) || apart(a, here) < rules.closest_m || apart(here, b) < rules.closest_m) continue;
      farthest_m = off_m;
      worst_m = here_m;
    }
    if (worst_m > from_m && worst_m < to_m)
      walked.insert(walked.begin() + static_cast<std::ptrdiff_t>(index), worst_m);
    else
      ++index;
  }

  std::vector<Point> posts{};
  for (const double at_m : walked) posts.push_back(place_at(rooms, at_m));
  return posts;
}

std::vector<RowPart> part_where_crossed(RowPart row, const std::vector<Line>& lines) {
  std::vector<RowPart> parts{};
  RowPart part{{}, row.before, std::nullopt};
  for (std::size_t index = 0; index < row.posts.size(); ++index) {
    part.posts.push_back(row.posts[index]);
    if (index + 1 == row.posts.size()) break;
    const Point& next = row.posts[index + 1];
    if (std::ranges::none_of(lines, [&](const Line& line) {
          return meeting(row.posts[index], next, line.a.at, line.b.at).has_value();
        }))
      continue;
    part.after = next;
    parts.push_back(std::move(part));
    part = RowPart{{}, row.posts[index], std::nullopt};
  }
  part.after = row.after;
  parts.push_back(std::move(part));
  return parts;
}

double over_land_m(const Point& from, const Point& to, const std::vector<std::vector<Point>>& edges) {
  const double length_m = apart(from, to);
  if (length_m <= 0.0) return 0.0;
  const double dx = (to.x - from.x) / length_m;
  const double dy = (to.y - from.y) / length_m;
  struct Seen {
    double along_a = 0.0;
    double off_a = 0.0;
    double along_b = 0.0;
    double off_b = 0.0;
  };
  std::vector<Seen> near{};
  std::vector<double> crossed{};
  for (const auto& edge : edges) {
    for (std::size_t index = 1; index < edge.size(); ++index) {
      const auto along = [&](const Point& at) { return (at.x - from.x) * dx + (at.y - from.y) * dy; };
      const auto off = [&](const Point& at) { return (at.y - from.y) * dx - (at.x - from.x) * dy; };
      const Seen seen{along(edge[index - 1]), off(edge[index - 1]), along(edge[index]), off(edge[index])};
      if (std::max(seen.along_a, seen.along_b) < -kBesideRoadM ||
          std::min(seen.along_a, seen.along_b) > length_m + kBesideRoadM ||
          std::min(seen.off_a, seen.off_b) > kBesideRoadM || std::max(seen.off_a, seen.off_b) < -kBesideRoadM)
        continue;
      near.push_back(seen);
      if ((seen.off_a > 0.0) == (seen.off_b > 0.0)) continue;
      const double at_m = seen.along_a + (seen.along_b - seen.along_a) * seen.off_a / (seen.off_a - seen.off_b);
      if (at_m > 0.0 && at_m < length_m) crossed.push_back(at_m);
    }
  }
  std::ranges::sort(crossed);
  const auto beside_road = [&near](double at_m) {
    return std::ranges::any_of(near, [at_m](const Seen& seen) {
      const double ux = seen.along_b - seen.along_a;
      const double uy = seen.off_b - seen.off_a;
      const double long_2 = ux * ux + uy * uy;
      const double t =
          long_2 <= 0.0 ? 0.0 : std::clamp(((at_m - seen.along_a) * ux - seen.off_a * uy) / long_2, 0.0, 1.0);
      return std::hypot(seen.along_a + ux * t - at_m, seen.off_a + uy * t) < kBesideRoadM;
    });
  };
  constexpr double kStepM = 0.5;
  double over_m = 0.0;
  for (std::size_t index = 0; index < crossed.size(); index += 2) {
    const double to_m = index + 1 < crossed.size() ? crossed[index + 1] : length_m;
    for (double at_m = crossed[index] + kStepM * 0.5; at_m < to_m; at_m += kStepM)
      if (!beside_road(at_m)) over_m += kStepM;
  }
  return over_m;
}

std::optional<Join> join_ahead(const Point& from, const Point& toward, const std::vector<Line>& lines,
                               const std::vector<Post>& holders, const std::vector<std::vector<Point>>& edges,
                               const JoinRules& rules) {
  const double length_m = apart(from, toward);
  if (length_m <= 0.0) return std::nullopt;
  for (const Post& holder : holders)
    if (apart(holder.at, toward) < kSamePlaceM) return Join{holder.at, holder.object, 0};
  const double dx = (toward.x - from.x) / length_m;
  const double dy = (toward.y - from.y) / length_m;
  // The other part of a row may stand farther off than anything else worth joining.
  const double reach_m = std::max(rules.reach_m, length_m);
  const Point reach{from.x + dx * reach_m, from.y + dy * reach_m, from.z};

  std::optional<Join> found{};
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < lines.size(); ++index) {
    const auto met = meeting(from, reach, lines[index].a.at, lines[index].b.at);
    if (!met.has_value() || met->along_first >= nearest) continue;
    nearest = met->along_first;
    const Point& a = lines[index].a.at;
    const Point& b = lines[index].b.at;
    const double s = met->along_second;
    found = Join{{a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s}, std::nullopt, index};
  }
  if (found.has_value() && over_land_m(from, found->at, edges) > kOverLandM) found.reset();
  const bool crosses = found.has_value();
  const Point about = crosses ? found->at : from;
  double off_m = crosses ? rules.held_m : rules.reach_m;
  for (const Post& holder : holders) {
    const double here_m = apart(about, holder.at);
    if (here_m > off_m) continue;
    const double ahead_m = (holder.at.x - from.x) * dx + (holder.at.y - from.y) * dy;
    // Beside a crossing either corner will do.
    if (ahead_m <= (crosses ? 0.0 : rules.ahead) * apart(from, holder.at)) continue;
    if (over_land_m(from, holder.at, edges) > kOverLandM) continue;
    off_m = here_m;
    found = Join{holder.at, holder.object, found.has_value() ? found->line : 0};
  }
  return found;
}

void share_posts(RowPart& part, const std::vector<Post>& holders, const std::vector<std::vector<Point>>& edges,
                 double within_m) {
  const auto share = [&](std::optional<Point>& toward, bool ending) {
    if (!toward.has_value() || part.posts.size() < 2) return;
    const Point end = ending ? part.posts.back() : part.posts.front();
    const Point& before = ending ? part.posts[part.posts.size() - 2] : part.posts[1];
    const Post* corner = nullptr;
    double nearest_m = within_m;
    for (const Post& holder : holders) {
      const double here_m = apart(end, holder.at);
      const bool ahead = (holder.at.x - end.x) * (toward->x - end.x) + (holder.at.y - end.y) * (toward->y - end.y) > 0.0;
      if (!ahead || here_m >= nearest_m || over_land_m(before, holder.at, edges) > kOverLandM) continue;
      corner = &holder;
      nearest_m = here_m;
    }
    if (corner == nullptr) return;
    toward = corner->at;
    part.posts.erase(ending ? std::prev(part.posts.end()) : part.posts.begin());
  };
  share(part.before, false);
  share(part.after, true);
}

std::size_t faults_of(const RowPart& part, const std::vector<Post>& holders,
                      const std::vector<std::vector<Point>>& edges, double closest_m) {
  std::size_t faults = 0;
  for (std::size_t index = 0; index < part.posts.size(); ++index) {
    const Point& post = part.posts[index];
    if (index > 0 && over_land_m(part.posts[index - 1], post, edges) > kOverLandM) ++faults;
    if (std::ranges::any_of(holders, [&](const Post& holder) { return apart(post, holder.at) < closest_m; })) ++faults;
  }
  return faults;
}

} // namespace city::roadside
