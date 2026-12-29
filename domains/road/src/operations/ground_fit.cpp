#include "ground_fit.hpp"

#include "../generation/vertical.hpp"
#include "../geometry/geometry.hpp"
#include "../lookup.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <set>
#include <unordered_map>

namespace city::road::operations {
namespace {

// Both chosen by eye: how closely the ground is read, and how far a road may
// leave the line that follows it before it bends again.
constexpr double kGroundStepM = 2.0;
constexpr double kBreakToleranceM = 0.3;

constexpr double kUnbounded = std::numeric_limits<double>::infinity();

struct Reach {
  RoadNodeId to = 0;
  double rise_m = 0.0;
};
using Reaches = std::unordered_map<RoadNodeId, std::vector<Reach>>;
using Heights = std::unordered_map<RoadNodeId, double>;

[[nodiscard]] double height_of(const Heights& heights, RoadNodeId id) {
  const auto found = heights.find(id);
  return found == heights.end() ? kUnbounded : found->second;
}

// The lowest each node may be raised to from the given heights when no road
// between them rises faster than it may. Only the listed nodes pass it on.
[[nodiscard]] Heights spread(const Heights& from, const Reaches& reaches) {
  using Entry = std::pair<double, RoadNodeId>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open{};
  Heights settled{};
  for (const auto& [node, height] : from) open.push({height, node});
  while (!open.empty()) {
    const auto [height, node] = open.top();
    open.pop();
    if (!settled.emplace(node, height).second) continue;
    const auto roads = reaches.find(node);
    if (roads == reaches.end()) continue;
    for (const Reach& reach : roads->second) {
      if (!settled.contains(reach.to)) open.push({height + reach.rise_m, reach.to});
    }
  }
  return settled;
}

[[nodiscard]] Heights negated(Heights heights) {
  for (auto& [node, height] : heights) height = -height;
  return heights;
}

[[nodiscard]] generation::GradePolicy policy_of(const SavedRoadGraph& graph,
                                                const RoadSegment& segment) {
  const RoadLayoutTemplate* section =
      internal::find_template(graph, segment.layout_template);
  return generation::grade_policy(section == nullptr ? RoadClass::kUnspecified
                                                     : section->road_class);
}

struct Course {
  Path path{};
  double length_m = 0.0;
};

[[nodiscard]] Result<Course> course_of(const SavedRoadGraph& graph,
                                       const RoadSegment& segment) {
  const RoadNode* start = internal::find_node(graph, segment.node_a);
  const RoadNode* end = internal::find_node(graph, segment.node_b);
  if (start == nullptr || end == nullptr) {
    return Result<Course>::Fail(CommitFailureCategory::kInternalError,
                                "road segment endpoint node is missing");
  }
  Result<Path> path =
      DeriveCanonicalAlignment(start->position, end->position, segment.shape);
  if (!path.ok) return Result<Course>::Fail(path.failure_category, path.error);
  const Result<double> length = PathLength(path.value);
  if (!length.ok)
    return Result<Course>::Fail(length.failure_category, length.error);
  return Result<Course>::Ok({std::move(path.value), length.value});
}

[[nodiscard]] Result<bool> fit_nodes(SavedRoadGraph& graph,
                                     const Ground& ground,
                                     const std::vector<RoadNodeId>& nodes) {
  Heights wanted{};
  for (const RoadNodeId id : nodes) {
    const RoadNode* node = internal::find_node(graph, id);
    if (node == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road node to fit is missing");
    }
    if (!node->follows_ground) continue;
    if (const std::optional<double> height = ground(node->position))
      wanted.emplace(id, *height);
  }
  if (wanted.empty()) return Result<bool>::Ok(true);
  Heights held{};
  Reaches between{};
  Reaches from_held{};
  std::set<RoadSegmentId> reaching{};
  for (const auto& [id, height] : wanted) {
    for (const RoadSegment* segment : graph.segments.referring(id)) reaching.insert(segment->id);
  }
  for (const RoadSegmentId id : reaching) {
    const RoadSegment& segment = *graph.segments.find(id);
    const Result<Course> course = course_of(graph, segment);
    if (!course.ok)
      return Result<bool>::Fail(course.failure_category, course.error);
    const double rise_m =
        policy_of(graph, segment).maximum_grade * course.value.length_m;
    for (const auto& [from, to] : {std::pair{segment.node_a, segment.node_b},
                                   std::pair{segment.node_b, segment.node_a}}) {
      if (!wanted.contains(to)) continue;
      from_held[from].push_back({to, rise_m});
      if (wanted.contains(from)) {
        between[from].push_back({to, rise_m});
      } else {
        held.emplace(from, internal::find_node(graph, from)->elevation_m);
      }
    }
  }
  const Heights ceiling = spread(wanted, between);
  const Heights floor = negated(spread(negated(wanted), between));
  const Heights highest = spread(held, from_held);
  const Heights lowest = spread(negated(held), from_held);
  for (const auto& [id, height] : wanted) {
    RoadNode node = *graph.nodes.find(id);
    const double least = -height_of(lowest, node.id);
    const double most = height_of(highest, node.id);
    const double level = 0.5 * (ceiling.at(node.id) + floor.at(node.id));
    // Held heights too far apart leave no gentle way; the road is steep then.
    node.elevation_m = least > most ? 0.5 * (least + most)
                                    : std::clamp(level, least, most);
    graph.nodes.replace(node);
  }
  return Result<bool>::Ok(true);
}

// Keeps the points where the line leaves its chord the most. No two are closer
// than the curves that round them off need.
void keep_breaks(const std::vector<double>& line, std::size_t from,
                 std::size_t to, std::size_t apart,
                 std::vector<std::size_t>& out) {
  if (to - from < 2 * apart) return;
  std::size_t worst = 0;
  double most = kBreakToleranceM;
  for (std::size_t index = from + apart; index + apart <= to; ++index) {
    const double t =
        static_cast<double>(index - from) / static_cast<double>(to - from);
    const double off =
        std::abs(line[index] - (line[from] + (line[to] - line[from]) * t));
    if (off > most) {
      most = off;
      worst = index;
    }
  }
  if (worst == 0) return;
  keep_breaks(line, from, worst, apart, out);
  out.push_back(worst);
  keep_breaks(line, worst, to, apart, out);
}

[[nodiscard]] Result<std::vector<GradeBreak>>
find_breaks(const SavedRoadGraph& graph, const RoadSegment& segment,
            const Ground& ground) {
  using Out = Result<std::vector<GradeBreak>>;
  // What bridges a valley or passes through a hill does not follow them.
  if (segment.structure != 0) return Out::Ok({});
  const RoadNode* start = internal::find_node(graph, segment.node_a);
  const RoadNode* end = internal::find_node(graph, segment.node_b);
  const Result<Course> course = course_of(graph, segment);
  if (!course.ok) return Out::Fail(course.failure_category, course.error);
  if (!start->follows_ground || !end->follows_ground) return Out::Ok({});
  const generation::GradePolicy policy = policy_of(graph, segment);
  const double length_m = course.value.length_m;
  const double apart_m = 2.0 * policy.maximum_grade *
                         std::max(policy.crest_radius_m, policy.sag_radius_m);
  if (length_m < 2.0 * apart_m ||
      std::abs(end->elevation_m - start->elevation_m) >
          policy.maximum_grade * length_m)
    return Out::Ok({});

  const auto steps =
      static_cast<std::size_t>(std::ceil(length_m / kGroundStepM));
  const double step_m = length_m / static_cast<double>(steps);
  const double rise_m = policy.maximum_grade * step_m;
  // The lowest and the highest line of allowed grade that clear the ground;
  // half way between them the greatest distance to the ground is the least.
  std::vector<double> above(steps + 1, -kUnbounded);
  std::vector<double> below(steps + 1, kUnbounded);
  bool decided = false;
  for (std::size_t index = 0; index <= steps; ++index) {
    const Result<Vec2d> point =
        EvaluatePath(course.value.path, step_m * static_cast<double>(index));
    if (!point.ok) return Out::Fail(point.failure_category, point.error);
    if (const std::optional<double> height = ground(point.value)) {
      above[index] = below[index] = *height;
      decided = true;
    }
  }
  if (!decided) return Out::Ok({});
  const auto carry = [&](std::size_t from, std::size_t to) {
    above[to] = std::max(above[to], above[from] - rise_m);
    below[to] = std::min(below[to], below[from] + rise_m);
  };
  for (std::size_t index = 1; index <= steps; ++index) carry(index - 1, index);
  for (std::size_t index = steps; index > 0; --index) carry(index, index - 1);
  std::vector<double> line(steps + 1);
  for (std::size_t index = 0; index <= steps; ++index) {
    const double done = rise_m * static_cast<double>(index);
    const double left = rise_m * static_cast<double>(steps - index);
    line[index] =
        std::clamp(0.5 * (above[index] + below[index]),
                   std::max(start->elevation_m - done, end->elevation_m - left),
                   std::min(start->elevation_m + done, end->elevation_m + left));
  }
  std::vector<std::size_t> kept{};
  keep_breaks(line, 0, steps,
              static_cast<std::size_t>(std::ceil(apart_m / step_m)), kept);
  std::vector<GradeBreak> breaks{};
  for (const std::size_t index : kept) {
    breaks.push_back({static_cast<double>(index) / static_cast<double>(steps),
                      line[index]});
  }
  return Out::Ok(std::move(breaks));
}

} // namespace

Result<bool> fit_to_ground(SavedRoadGraph& graph, const Ground& ground,
                           const std::vector<RoadNodeId>& nodes,
                           const std::vector<RoadSegmentId>& segments) {
  if (!ground) return Result<bool>::Ok(true);
  const Result<bool> placed = fit_nodes(graph, ground, nodes);
  if (!placed.ok) return placed;
  for (const RoadSegmentId id : segments) {
    const RoadSegment* found = graph.segments.find(id);
    if (found == nullptr) continue;
    RoadSegment segment = *found;
    Result<std::vector<GradeBreak>> breaks =
        find_breaks(graph, segment, ground);
    if (!breaks.ok)
      return Result<bool>::Fail(breaks.failure_category, breaks.error);
    if (segment.grade_breaks == breaks.value) continue;
    segment.grade_breaks = std::move(breaks.value);
    graph.segments.replace(std::move(segment));
  }
  return Result<bool>::Ok(true);
}

} // namespace city::road::operations
