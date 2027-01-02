#include "city/roadside/roadside.hpp"
#include "follow.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace city::roadside {
namespace {

constexpr double kShortestM = 0.1;

double absolute(const Distance& distance, double length_m) {
  return distance.from == End::kStart ? distance.value_m
                                      : length_m - distance.value_m;
}

bool is_valid(const EdgeRange& range) {
  return range.edge.road != 0 && std::isfinite(range.begin.value_m) &&
         std::isfinite(range.end.value_m) && range.begin.value_m >= 0.0 &&
         range.end.value_m >= 0.0;
}

} // namespace

Result RoadsideState::AddFence(const EdgeRange& range, FenceKind kind,
                               double road_length_m) {
  if (!is_valid(range) || !std::isfinite(road_length_m))
    return {false, "fence range is invalid"};
  const double begin = absolute(range.begin, road_length_m);
  const double end = absolute(range.end, road_length_m);
  if (end - begin < kShortestM) return {false, "fence is too short"};
  for (const Fence& fence : fences_) {
    if (fence.range.edge == range.edge &&
        absolute(fence.range.begin, road_length_m) < end &&
        absolute(fence.range.end, road_length_m) > begin)
      return {false, "a fence already stands here"};
  }
  fences_.push_back({next_id_, range, kind});
  return {true, {}, next_id_++};
}

Result RoadsideState::RemoveFence(std::uint64_t id) {
  const auto found = std::find_if(fences_.begin(), fences_.end(),
                                  [id](const Fence& fence) { return fence.id == id; });
  if (found == fences_.end()) return {false, "fence does not exist"};
  fences_.erase(found);
  return {true, {}, id};
}

Stretch RoadsideState::StretchAt(EdgeKey edge, double at_m, double road_length_m) const {
  EdgeRange gap{edge, {End::kStart, 0.0}, {End::kEnd, 0.0}};
  for (const Fence& fence : fences_) {
    if (fence.range.edge != edge) continue;
    const double begin = absolute(fence.range.begin, road_length_m);
    const double end = absolute(fence.range.end, road_length_m);
    if (begin <= at_m && at_m <= end) return {fence.range, fence.id};
    if (begin > at_m && begin < absolute(gap.end, road_length_m)) gap.end = fence.range.begin;
    if (end < at_m && end > absolute(gap.begin, road_length_m)) gap.begin = fence.range.end;
  }
  return {gap, 0};
}

Result RoadsideState::SetFenceAt(EdgeKey edge, double at_m, std::optional<FenceKind> kind,
                                 double road_length_m) {
  const Stretch stretch = StretchAt(edge, at_m, road_length_m);
  if (!kind.has_value())
    return stretch.fence == 0 ? Result{false, "no fence stands here"} : RemoveFence(stretch.fence);
  if (stretch.fence == 0) return AddFence(stretch.range, *kind, road_length_m);
  std::find_if(fences_.begin(), fences_.end(), [&stretch](const Fence& fence) {
    return fence.id == stretch.fence;
  })->kind = *kind;
  return {true, {}, stretch.fence};
}

Result RoadsideState::Stand(std::uint64_t object, EdgeKey edge, const Spot& spot,
                            double road_length_m) {
  if (object == 0 || edge.road == 0 || !std::isfinite(spot.at_m) ||
      !std::isfinite(spot.inset_m) || !(spot.at_m >= 0.0 && spot.at_m <= road_length_m))
    return {false, "place beside the road is invalid"};
  Leave(object);
  const bool from_start = spot.at_m * 2.0 <= road_length_m;
  standings_.push_back({object, edge,
                        {from_start ? End::kStart : End::kEnd,
                         from_start ? spot.at_m : road_length_m - spot.at_m},
                        spot.inset_m});
  return {true, {}, object};
}

void RoadsideState::Leave(std::uint64_t object) {
  std::erase_if(standings_, [object](const Standing& standing) { return standing.object == object; });
}

Result RoadsideState::SetSignShown(const SignKey& sign, bool shown) {
  if (sign.mouth.road == 0) return {false, "mouth belongs to no road"};
  std::erase(signs_down_, sign);
  if (!shown) signs_down_.push_back(sign);
  return {true};
}

std::optional<Standing> followed(Standing standing, const RoadChange& change, const Roads& roads) {
  for (const RoadSplit& split : change.splits) {
    if (standing.edge.road != split.road) continue;
    Distance& at = standing.at;
    if (absolute(at, split.length_m) >= split.at_m) {
      standing.edge.road = split.rest;
      if (at.from == End::kStart) at.value_m -= split.at_m;
    } else if (at.from == End::kEnd) {
      at.value_m -= split.length_m - split.at_m;
    }
  }
  return roads.contains(standing.edge.road) ? std::optional{standing} : std::nullopt;
}

void RoadsideState::Follow(const RoadChange& change) {
  const Roads roads(change.roads.begin(), change.roads.end());
  const auto gone = [&roads](std::uint64_t road) { return !roads.contains(road); };
  std::vector<Standing> standings{};
  for (const Standing& standing : standings_)
    if (const auto now = followed(standing, change, roads)) standings.push_back(*now);
  standings_ = std::move(standings);
  for (const RoadSplit& split : change.splits) {
    for (auto& [mouth, use] : signs_down_) {
      if (mouth.road == split.road && mouth.end == End::kEnd) mouth.road = split.rest;
    }
    std::vector<Fence> rest{};
    for (Fence& fence : fences_) {
      EdgeRange& range = fence.range;
      if (range.edge.road != split.road) continue;
      const double begin = absolute(range.begin, split.length_m);
      const double end = absolute(range.end, split.length_m);
      const auto move_on = [&split](Distance distance) {
        if (distance.from == End::kStart) distance.value_m -= split.at_m;
        return distance;
      };
      const auto hold = [&split](Distance distance) {
        if (distance.from == End::kEnd)
          distance.value_m -= split.length_m - split.at_m;
        return distance;
      };
      if (begin >= split.at_m) {
        range = {{split.rest, range.edge.side}, move_on(range.begin), move_on(range.end)};
      } else if (end <= split.at_m) {
        range = {range.edge, hold(range.begin), hold(range.end)};
      } else {
        rest.push_back({0,
                        {{split.rest, range.edge.side}, {End::kStart, 0.0}, move_on(range.end)},
                        fence.kind});
        range = {range.edge, hold(range.begin), {End::kEnd, 0.0}};
      }
    }
    for (Fence& fence : rest) {
      fence.id = next_id_++;
      fences_.push_back(fence);
    }
  }
  std::erase_if(fences_, [&gone](const Fence& fence) { return gone(fence.range.edge.road); });
  std::erase_if(signs_down_, [&gone](const SignKey& sign) { return gone(sign.mouth.road); });
}

std::string RoadsideState::Save() const {
  std::ostringstream out{};
  out << std::setprecision(std::numeric_limits<double>::max_digits10)
      << "roadside " << next_id_ << ' ' << fences_.size();
  for (const Fence& fence : fences_) {
    const EdgeRange& range = fence.range;
    out << '\n'
        << fence.id << ' ' << range.edge.road << ' '
        << static_cast<int>(range.edge.side) << ' '
        << static_cast<int>(range.begin.from) << ' ' << range.begin.value_m << ' '
        << static_cast<int>(range.end.from) << ' ' << range.end.value_m << ' '
        << static_cast<int>(fence.kind);
  }
  out << "\nstanding " << standings_.size();
  for (const Standing& standing : standings_) {
    out << '\n'
        << standing.object << ' ' << standing.edge.road << ' '
        << static_cast<int>(standing.edge.side) << ' '
        << static_cast<int>(standing.at.from) << ' ' << standing.at.value_m << ' '
        << standing.inset_m;
  }
  out << "\nsigns_down " << signs_down_.size();
  for (const auto& [mouth, use] : signs_down_)
    out << '\n' << mouth.road << ' ' << static_cast<int>(mouth.end) << ' ' << use;
  out << "\nend\n";
  return out.str();
}

Result RoadsideState::Load(const std::string& text) {
  const Result broken{false, "roadside archive is broken"};
  std::istringstream in(text);
  std::string word{};
  RoadsideState loaded{};
  std::size_t count = 0;
  if (!(in >> word >> loaded.next_id_ >> count) || word != "roadside") return broken;
  for (std::size_t index = 0; index < count; ++index) {
    Fence fence{};
    int side = 0;
    int begin = 0;
    int end = 0;
    int kind = 0;
    if (!(in >> fence.id >> fence.range.edge.road >> side >> begin >>
          fence.range.begin.value_m >> end >> fence.range.end.value_m >> kind))
      return broken;
    for (const int flag : {side, begin, end, kind}) {
      if (flag != 0 && flag != 1) return broken;
    }
    fence.range.edge.side = static_cast<Side>(side);
    fence.range.begin.from = static_cast<End>(begin);
    fence.range.end.from = static_cast<End>(end);
    fence.kind = static_cast<FenceKind>(kind);
    if (!is_valid(fence.range) || fence.id == 0 || fence.id >= loaded.next_id_ ||
        std::any_of(loaded.fences_.begin(), loaded.fences_.end(),
                    [&fence](const Fence& other) { return other.id == fence.id; }))
      return broken;
    loaded.fences_.push_back(fence);
  }
  if (!(in >> word)) return broken;
  if (word == "standing") {
    if (!(in >> count)) return broken;
    for (std::size_t index = 0; index < count; ++index) {
      Standing standing{};
      int side = 0;
      int from = 0;
      if (!(in >> standing.object >> standing.edge.road >> side >> from >>
            standing.at.value_m >> standing.inset_m))
        return broken;
      if ((side != 0 && side != 1) || (from != 0 && from != 1) || standing.object == 0 ||
          standing.edge.road == 0 || !(standing.at.value_m >= 0.0) ||
          std::any_of(loaded.standings_.begin(), loaded.standings_.end(),
                      [&standing](const Standing& other) { return other.object == standing.object; }))
        return broken;
      standing.edge.side = static_cast<Side>(side);
      standing.at.from = static_cast<End>(from);
      loaded.standings_.push_back(standing);
    }
    if (!(in >> word)) return broken;
  }
  // Older archives knew only stop signs, and called them `unsigned`.
  const bool stops_only = word == "unsigned";
  if (stops_only || word == "signs_down") {
    if (!(in >> count)) return broken;
    for (std::size_t index = 0; index < count; ++index) {
      SignKey sign{};
      int end = 0;
      if (!(in >> sign.mouth.road >> end) || sign.mouth.road == 0 || (end != 0 && end != 1)) return broken;
      if (!stops_only && !(in >> sign.use)) return broken;
      sign.mouth.end = static_cast<End>(end);
      if (std::find(loaded.signs_down_.begin(), loaded.signs_down_.end(), sign) != loaded.signs_down_.end())
        return broken;
      loaded.signs_down_.push_back(sign);
    }
    if (!(in >> word)) return broken;
  }
  if (word != "end" || in >> word) return broken;
  *this = std::move(loaded);
  return {true};
}

} // namespace city::roadside
