#include "city/roadside/roadside.hpp"
#include "follow.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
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
      for (const auto& some : steps_[from])
        for (const KeptPost& kept : *some) before.emplace(kept.post.object, &kept);
    }
  }
  std::unordered_map<std::uint64_t, const Post*> now{};
  for (const Post& post : posts) now.emplace(post.object, &post);

  if (travelled && step.at < steps_.size()) {
    std::vector<Standing> standings{};
    for (const auto& some : steps_[step.at])
      for (const KeptPost& kept : *some)
        if (kept.standing.has_value()) standings.push_back(*kept.standing);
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
    change_kept([&](const KeptPost& kept) -> std::optional<Standing> {
      const auto standing = found.find(kept.post.object);
      if (standing != found.end() && !kept.standing.has_value() && same_place(kept.post.at, now.at(kept.post.object)->at))
        return standing->second;
      return kept.standing;
    });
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
  Step kept{};
  const Step* before = steps_.empty() ? nullptr : &steps_[std::min(std::max<std::size_t>(last_->at, 1), steps_.size()) - 1];
  for (std::size_t begin = 0; begin < posts.size(); begin += kTogether) {
    std::vector<KeptPost> some{};
    for (const Post& post : std::span(posts).subspan(begin, std::min(kTogether, posts.size() - begin))) {
      const auto standing = standings.find(post.object);
      some.push_back({post, standing == standings.end() ? std::nullopt : std::optional{*standing->second}});
    }
    const bool same = before != nullptr && kept.size() < before->size() && *(*before)[kept.size()] == some;
    kept.push_back(same ? (*before)[kept.size()] : std::make_shared<const std::vector<KeptPost>>(std::move(some)));
  }
  for (std::size_t step = 0; step < std::min(last_->oldest, steps_.size()); ++step)
    steps_[step] = {};
  if (steps_.size() <= last_->at)
    steps_.resize(last_->at + 1, steps_.empty() ? kept : Step(steps_.back()));
  steps_[last_->at] = std::move(kept);
}

void PostHistory::Follow(const RoadChange& change) {
  const Roads roads(change.roads.begin(), change.roads.end());
  change_kept([&](const KeptPost& kept) {
    return kept.standing.has_value() ? followed(*kept.standing, change, roads) : std::nullopt;
  });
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
  change_kept([&](const KeptPost& kept) { return kept.standing.has_value() ? back(*kept.standing) : std::nullopt; });
}

void PostHistory::change_kept(const std::function<std::optional<Standing>(const KeptPost&)>& standing_of) {
  // The old ones are held on to, or a new one could take the address of one still to come.
  std::unordered_map<const std::vector<KeptPost>*, std::pair<Together, Together>> changed{};
  for (Step& step : steps_) {
    for (Together& some : step) {
      const auto [known, fresh] = changed.try_emplace(some.get(), some, some);
      if (fresh) {
        std::vector<KeptPost> now = *some;
        for (KeptPost& kept : now) kept.standing = standing_of(kept);
        if (now != *some) known->second.second = std::make_shared<const std::vector<KeptPost>>(std::move(now));
      }
      some = known->second.second;
    }
  }
}

} // namespace city::roadside
