#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace city::roadside {
namespace {

// Along the edge the way it is drawn, level.
std::optional<Point> heading_at(const EdgeLine& edge, double at_m) {
  for (std::size_t index = 1; index < edge.points.size(); ++index) {
    if (index + 1 < edge.points.size() && edge.along_m[index] < at_m) continue;
    const double dx = edge.points[index].x - edge.points[index - 1].x;
    const double dy = edge.points[index].y - edge.points[index - 1].y;
    const double length_m = std::hypot(dx, dy);
    if (length_m <= 0.0) return std::nullopt;
    return Point{dx / length_m, dy / length_m, 0.0};
  }
  return std::nullopt;
}

// The place nearest to `wanted_m` where a post leaves the ways in free.
std::optional<double> free_near(const PostEdge& edge, double wanted_m, const SignRules& rules) {
  const double room_m = rules.clearance.radius_m + rules.off_way_m;
  const auto free = [&](double at_m) {
    return at_m >= edge.line.along_m.front() && at_m <= edge.line.along_m.back() &&
           std::ranges::none_of(edge.kept_clear, [&](const auto& way) {
             return at_m > way.first - room_m + 1e-9 && at_m < way.second + room_m - 1e-9;
           });
  };
  if (free(wanted_m)) return wanted_m;
  std::optional<double> nearest{};
  for (const auto& [from_m, to_m] : edge.kept_clear)
    for (const double at_m : {from_m - room_m, to_m + room_m})
      if (std::abs(at_m - wanted_m) <= rules.shift_m && free(at_m) &&
          (!nearest || std::abs(at_m - wanted_m) < std::abs(*nearest - wanted_m)))
        nearest = at_m;
  return nearest;
}

} // namespace

std::vector<RoadSign> derive_signs(const RoadsideState& state, const std::vector<SignPlace>& places,
                                   const std::vector<PostEdge>& edges, const SignRules& rules) {
  const auto side_index = [](Side side) { return static_cast<std::size_t>(side); };
  std::unordered_map<std::uint64_t, const PostEdge*> edge_of[2]{};
  for (const PostEdge& edge : edges) edge_of[side_index(edge.line.key.side)].emplace(edge.line.key.road, &edge);
  std::unordered_multimap<std::uint64_t, const Standing*> beside[2]{};
  for (const Standing& standing : state.standings())
    beside[side_index(standing.edge.side)].emplace(standing.edge.road, &standing);

  std::vector<RoadSign> signs{};
  std::unordered_multimap<std::uint64_t, Point> own_posts[2]{};
  const auto& down = state.signs_down();
  for (const SignPlace& place : places) {
    if (std::find(down.begin(), down.end(), place.key) != down.end()) continue;
    const std::size_t side = side_index(place.edge.side);
    const auto found = edge_of[side].find(place.edge.road);
    if (found == edge_of[side].end()) continue;
    const PostEdge& edge = *found->second;
    if (edge.line.points.size() < 2) continue;
    const double inset_m = post_insets(edge.walkway_m, edge.gutter_m, rules.clearance).back();
    const bool past_gutter = edge.gutter_m > 0.0 && inset_m == edge.gutter_m;
    const auto stands_at = [&](double at_m) {
      auto there = place_of({0, edge.line.key, {End::kStart, std::clamp(at_m, 0.0, edge.line.road_length_m)}, inset_m}, edge.line);
      if (there && past_gutter) there->z -= edge.gutter_low_m;
      return there;
    };
    const auto heading = heading_at(edge.line, place.at_m);
    const double wanted_m = std::clamp(place.at_m, edge.line.along_m.front(), edge.line.along_m.back());
    const auto own = stands_at(wanted_m);
    if (!heading.has_value() || !own.has_value()) continue;

    RoadSign sign{place.key, place.edge, *own};
    double nearest_m = rules.reach_m;
    const Standing* nearest = nullptr;
    const auto [first, last] = beside[side].equal_range(place.edge.road);
    for (auto item = first; item != last; ++item) {
      const auto stands = place_of(*item->second, edge.line);
      if (!stands.has_value()) continue;
      const double off_m = std::hypot(stands->x - own->x, stands->y - own->y);
      if (off_m > nearest_m) continue;
      nearest_m = off_m;
      nearest = item->second;
      sign.at = *stands;
    }
    if (nearest != nullptr && place.beside_m > 0.0) {
      const double pole_m = nearest->at.from == End::kStart ? nearest->at.value_m
                                                            : edge.line.road_length_m - nearest->at.value_m;
      const double beside_m = place.at_m < pole_m ? -place.beside_m : place.beside_m;
      sign.object = nearest->object;
      for (const double at_m : {pole_m + beside_m, pole_m - beside_m}) {
        const auto there = free_near(edge, at_m, rules) == at_m ? stands_at(at_m) : std::nullopt;
        if (!there) continue;
        sign.object = 0;
        sign.at = *there;
        break;
      }
    } else if (nearest != nullptr) {
      sign.object = nearest->object;
    } else {
      const auto free_m = free_near(edge, wanted_m, rules);
      if (!free_m) continue;
      sign.at = *stands_at(*free_m);
    }
    if (sign.object == 0) {
      const auto [from, to] = own_posts[side].equal_range(place.edge.road);
      const auto post = std::find_if(from, to, [&](const auto& item) {
        return std::hypot(item.second.x - sign.at.x, item.second.y - sign.at.y) <= rules.share_m;
      });
      if (post != to) sign.at = post->second;
      else own_posts[side].emplace(place.edge.road, sign.at);
    }

    const double out = place.edge.side == Side::kLeft ? 1.0 : -1.0;
    sign.outward = {-heading->y * out, heading->x * out, 0.0};
    const double against = (place.key.mouth.end == End::kEnd) == place.leaving ? 1.0 : -1.0;
    sign.toward = {heading->x * against, heading->y * against, 0.0};
    if (place.read_from.has_value()) {
      const double x = place.read_from->x - sign.at.x;
      const double y = place.read_from->y - sign.at.y;
      if (const double long_m = std::hypot(x, y); long_m > 0.0) sign.toward = {x / long_m, y / long_m, 0.0};
    }
    sign.on_plot = edge.walkway_m <= 0.0 && !past_gutter;
    signs.push_back(sign);
  }
  return signs;
}

} // namespace city::roadside
