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

std::vector<StopSign> derive_stop_signs(const RoadsideState& state, const std::vector<StopPlace>& places,
                                        const std::vector<PostEdge>& edges, const SignRules& rules) {
  const auto side_index = [](Side side) { return static_cast<std::size_t>(side); };
  std::unordered_map<std::uint64_t, const PostEdge*> edge_of[2]{};
  for (const PostEdge& edge : edges) edge_of[side_index(edge.line.key.side)].emplace(edge.line.key.road, &edge);
  std::unordered_multimap<std::uint64_t, const Standing*> beside[2]{};
  for (const Standing& standing : state.standings())
    beside[side_index(standing.edge.side)].emplace(standing.edge.road, &standing);

  std::vector<StopSign> signs{};
  const auto& taken_down = state.unsigned_mouths();
  for (const StopPlace& place : places) {
    if (std::find(taken_down.begin(), taken_down.end(), place.mouth) != taken_down.end()) continue;
    const auto found = edge_of[side_index(place.side)].find(place.mouth.road);
    if (found == edge_of[side_index(place.side)].end()) continue;
    const PostEdge& edge = *found->second;
    const auto heading = heading_at(edge.line, place.at_m);
    const std::vector<double> insets = post_insets(edge.walkway_m, rules.clearance);
    const auto own = place_of({0, edge.line.key, {End::kStart, place.at_m}, insets.back()}, edge.line);
    if (!heading.has_value() || !own.has_value()) continue;

    const double against = place.mouth.end == End::kEnd ? -1.0 : 1.0;
    const double out = place.side == Side::kLeft ? 1.0 : -1.0;
    StopSign sign{place.mouth, *own, {heading->x * against, heading->y * against, 0.0},
                  {-heading->y * out, heading->x * out, 0.0}, 0, insets.size() == 1};
    double nearest_m = rules.share_m;
    const auto [first, last] = beside[side_index(place.side)].equal_range(place.mouth.road);
    for (auto item = first; item != last; ++item) {
      const auto stands = place_of(*item->second, edge.line);
      if (!stands.has_value()) continue;
      const double off_m = std::hypot(stands->x - own->x, stands->y - own->y);
      if (off_m > nearest_m) continue;
      nearest_m = off_m;
      sign.at = *stands;
      sign.object = item->second->object;
      sign.against_plot = false;
    }
    signs.push_back(sign);
  }
  return signs;
}

} // namespace city::roadside
