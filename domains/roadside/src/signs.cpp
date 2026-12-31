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
    const double inset_m = post_insets(edge.walkway_m, 0.0, rules.clearance).back();
    const auto stands_at = [&](double at_m) {
      return place_of({0, edge.line.key, {End::kStart, std::clamp(at_m, 0.0, edge.line.road_length_m)}, inset_m}, edge.line);
    };
    const auto heading = heading_at(edge.line, place.at_m);
    auto own = stands_at(place.at_m);
    if (!heading.has_value() || !own.has_value()) continue;

    RoadSign sign{place.key, *own};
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
      const double away = place.at_m < pole_m ? -1.0 : 1.0;
      if (const auto there = stands_at(pole_m + away * place.beside_m)) sign.at = *there;
    } else if (nearest != nullptr) {
      sign.object = nearest->object;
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
    sign.on_plot = edge.walkway_m <= 0.0;
    signs.push_back(sign);
  }
  return signs;
}

} // namespace city::roadside
