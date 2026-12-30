#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace city::roadside {
namespace {

constexpr double kStillM = 0.02;

bool same_place(const Point& a, const Point& b) {
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) <= kStillM;
}

struct Berth {
  EdgeKey edge{};
  Spot spot{};
  double road_length_m = 0.0;
  // To the nearest usual line.
  double off_line_m = 0.0;
  double line_inset_m = 0.0;
};

// An edge with the box no post of its road stands outside.
struct Reach {
  const PostEdge* edge = nullptr;
  double low_x = std::numeric_limits<double>::infinity();
  double low_y = std::numeric_limits<double>::infinity();
  double high_x = -std::numeric_limits<double>::infinity();
  double high_y = -std::numeric_limits<double>::infinity();

  bool holds(const Point& at) const {
    return at.x >= low_x && at.x <= high_x && at.y >= low_y && at.y <= high_y;
  }
};

std::vector<Reach> reaches_of(const std::vector<PostEdge>& edges, const PostRules& rules) {
  std::vector<Reach> reaches{};
  for (const PostEdge& edge : edges) {
    const double by = std::max({rules.outside_m, edge.walkway_m, edge.gutter_m, rules.clearance.radius_m}) + rules.draw_in_m;
    Reach reach{&edge};
    for (const Point& point : edge.line.points) {
      reach.low_x = std::min(reach.low_x, point.x - by);
      reach.low_y = std::min(reach.low_y, point.y - by);
      reach.high_x = std::max(reach.high_x, point.x + by);
      reach.high_y = std::max(reach.high_y, point.y + by);
    }
    reaches.push_back(reach);
  }
  return reaches;
}

std::optional<Berth> berth_for(const Post& post, const std::vector<Reach>& reaches,
                               const PostRules& rules) {
  std::optional<Berth> best{};
  for (const Reach& reach : reaches) {
    if (!reach.holds(post.at)) continue;
    const PostEdge& edge = *reach.edge;
    const auto spot = spot_beside(edge.line, post.at.x, post.at.y);
    if (!spot.has_value()) continue;
    Berth berth{edge.line.key, *spot, edge.line.road_length_m,
                std::numeric_limits<double>::infinity(), 0.0};
    for (const double inset : post_insets(edge.walkway_m, edge.gutter_m, rules.clearance)) {
      const double off = std::abs(spot->inset_m - inset);
      if (off >= berth.off_line_m) continue;
      berth.off_line_m = off;
      berth.line_inset_m = inset;
    }
    const bool in_reach = spot->inset_m >= -rules.outside_m && spot->inset_m <= edge.walkway_m;
    if (!in_reach && berth.off_line_m > rules.draw_in_m) continue;
    if (best.has_value() && best->off_line_m <= berth.off_line_m) continue;
    // Past the end of the line there is no edge to stand by.
    RoadsideState probe{};
    if (!probe.Stand(1, berth.edge, berth.spot, berth.road_length_m).ok) continue;
    const auto place = place_of(probe.standings().front(), edge.line);
    if (!place.has_value() || std::hypot(place->x - post.at.x, place->y - post.at.y) > kStillM) continue;
    best = berth;
  }
  return best;
}

} // namespace

std::vector<Post> PostHistory::Settle(RoadsideState& state, const OwnerStep& step,
                                      const std::vector<Post>& posts,
                                      const std::vector<PostEdge>& edges,
                                      const PostRules& rules) {
  if (last_.has_value() && last_->loaded != step.loaded) Restart();
  const bool first = !last_.has_value();
  const bool travelled = !first && last_->travelled != step.travelled;
  // What was undone cannot come back once something else is done.
  if (!first && !travelled && step.at > last_->at && steps_.size() > last_->at + 1)
    steps_.resize(last_->at + 1);

  std::unordered_map<std::uint64_t, const KeptPost*> before{};
  if (!first) {
    const std::size_t from = travelled ? step.at : last_->at;
    if (from < steps_.size()) {
      for (const KeptPost& kept : steps_[from]) before.emplace(kept.post.object, &kept);
    }
  }
  std::unordered_map<std::uint64_t, const Post*> now{};
  for (const Post& post : posts) now.emplace(post.object, &post);

  if (travelled && step.at < steps_.size()) {
    std::vector<Standing> standings{};
    for (const KeptPost& kept : steps_[step.at]) {
      if (kept.standing.has_value()) standings.push_back(*kept.standing);
    }
    state.Restore(std::move(standings));
  }
  std::vector<std::uint64_t> gone{};
  for (const Standing& standing : state.standings()) {
    if (!now.contains(standing.object)) gone.push_back(standing.object);
  }
  for (const std::uint64_t object : gone) state.Leave(object);

  std::unordered_set<std::uint64_t> stands{};
  for (const Standing& standing : state.standings()) stands.insert(standing.object);
  const std::vector<Reach> reaches = reaches_of(edges, rules);
  std::unordered_map<std::uint64_t, Standing> found{};
  for (const Post& post : posts) {
    const auto known = before.find(post.object);
    const bool is_new = !first && !travelled && known == before.end();
    const bool moved = !first && !travelled && known != before.end() &&
                       !same_place(known->second->post.at, post.at);
    if (is_new || moved) {
      if (stands.erase(post.object) != 0) state.Leave(post.object);
    } else if (stands.contains(post.object)) {
      continue;
    }
    const auto berth = berth_for(post, reaches, rules);
    if (!berth.has_value()) continue;
    Spot spot = berth->spot;
    if (is_new && berth->off_line_m <= rules.draw_in_m) spot.inset_m = berth->line_inset_m;
    if (!state.Stand(post.object, berth->edge, spot, berth->road_length_m).ok) continue;
    if (!is_new && !moved) found.emplace(post.object, state.standings().back());
  }
  // A road that has come to a post is beside it at the earlier steps too.
  if (!found.empty()) {
    for (std::vector<KeptPost>& kept_step : steps_) {
      for (KeptPost& kept : kept_step) {
        const auto standing = found.find(kept.post.object);
        if (standing != found.end() && !kept.standing.has_value() &&
            same_place(kept.post.at, now.at(kept.post.object)->at))
          kept.standing = standing->second;
      }
    }
  }
  last_ = step;

  std::unordered_map<std::uint64_t, const PostEdge*> edge_of[2]{};
  for (const PostEdge& edge : edges) edge_of[static_cast<std::size_t>(edge.line.key.side)].emplace(edge.line.key.road, &edge);

  std::vector<Post> moves{};
  for (const Standing& standing : state.standings()) {
    const auto& on_side = edge_of[static_cast<std::size_t>(standing.edge.side)];
    const auto edge = on_side.find(standing.edge.road);
    if (edge == on_side.end()) continue;
    const auto place = place_of(standing, edge->second->line);
    if (place.has_value() && !same_place(*place, now.at(standing.object)->at)) moves.push_back({standing.object, *place});
  }
  return moves;
}

void PostHistory::Keep(const RoadsideState& state, const std::vector<Post>& posts) {
  if (!last_.has_value()) return;
  std::unordered_map<std::uint64_t, const Standing*> standings{};
  for (const Standing& standing : state.standings()) standings.emplace(standing.object, &standing);
  std::vector<KeptPost> kept{};
  for (const Post& post : posts) {
    const auto standing = standings.find(post.object);
    kept.push_back({post, standing == standings.end() ? std::nullopt : std::optional{*standing->second}});
  }
  for (std::size_t step = 0; step < std::min(last_->oldest, steps_.size()); ++step)
    steps_[step] = {};
  if (steps_.size() <= last_->at)
    steps_.resize(last_->at + 1, steps_.empty() ? kept : std::vector<KeptPost>(steps_.back()));
  steps_[last_->at] = std::move(kept);
}

void PostHistory::Follow(const RoadChange& change) {
  for (std::vector<KeptPost>& step : steps_) {
    RoadsideState at_step{};
    std::vector<Standing> standings{};
    for (const KeptPost& kept : step) {
      if (kept.standing.has_value()) standings.push_back(*kept.standing);
    }
    at_step.Restore(std::move(standings));
    at_step.Follow(change);
    std::unordered_map<std::uint64_t, const Standing*> followed{};
    for (const Standing& standing : at_step.standings()) followed.emplace(standing.object, &standing);
    for (KeptPost& kept : step) {
      const auto standing = followed.find(kept.post.object);
      kept.standing = standing == followed.end() ? std::nullopt : std::optional{*standing->second};
    }
  }
}

void PostHistory::Return(RoadsideState& state, const std::vector<Standing>& after, const std::vector<Standing>& now) {
  std::unordered_map<std::uint64_t, Standing> earlier{};
  for (const Standing& standing : state.standings()) earlier.emplace(standing.object, standing);
  std::unordered_map<std::uint64_t, Standing> left{};
  for (const Standing& standing : after) left.emplace(standing.object, standing);
  // What its owner has moved since finds its place among the roads anew.
  const auto back = [&](const Standing& standing) -> std::optional<Standing> {
    const auto was = left.find(standing.object);
    const auto before = earlier.find(standing.object);
    if (was == left.end() || before == earlier.end() || !(was->second == standing)) return std::nullopt;
    return before->second;
  };
  std::vector<Standing> standings{};
  for (const Standing& standing : now) {
    if (const auto found = back(standing)) standings.push_back(*found);
  }
  state.Restore(std::move(standings));
  for (std::vector<KeptPost>& step : steps_) {
    for (KeptPost& kept : step) {
      if (kept.standing.has_value()) kept.standing = back(*kept.standing);
    }
  }
}

} // namespace city::roadside
