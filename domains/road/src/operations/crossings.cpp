#include "crossings.hpp"

#include "../geometry/alignment.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "split.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>

namespace city::road::operations {
namespace {

using internal::find_node;
using internal::find_segment;

// A choice of this product, not a figure from a standard.
constexpr double kSameLevelM = 1.0;
constexpr double kTouchM = 1e-3;

struct Stop {
  double at_m = 0.0;
  RoadNodeId node_id = 0;
  Vec2d position{};
  // Half the width of the road crossed here.
  double reach_m = 0.0;
};

struct Crossing {
  internal::PathCrossing at{};
  const RoadSegment* other = nullptr;
};

double half_width_m(const SavedRoadGraph& graph, const RoadSegment& segment) {
  return internal::layout_width_m(*internal::find_template(graph, segment.layout_template)) * 0.5;
}

bool lies_on_ground(const SavedRoadGraph& graph, const RoadSegment& segment) {
  return segment.structure == 0 && find_node(graph, segment.node_a)->follows_ground &&
         find_node(graph, segment.node_b)->follows_ground;
}

Result<bool> cut_drawn(const SavedRoadGraph& graph, const DerivedSegment& derived,
                       const std::vector<Stop>& stops, OperationPlan& plan,
                       std::uint64_t& next_id) {
  using Out = Result<bool>;
  const RoadSegment& drawn = *find_segment(graph, derived.id);
  std::vector<Path> paths{};
  Path rest = derived.alignment;
  double gone_m = 0.0;
  for (const Stop& stop : stops) {
    Result<internal::PathSplit> split = internal::split_path_at_distance(rest, stop.at_m - gone_m);
    if (!split.ok) return Out::Fail(split.failure_category, split.error);
    paths.push_back(std::move(split.value.before));
    rest = std::move(split.value.after);
    gone_m = stop.at_m;
  }
  paths.push_back(std::move(rest));
  // A free end that only pokes out over the road it crossed stops at that road.
  const auto pokes_out = [&](RoadNodeId end, const Stop& stop, double past_m) {
    return graph.segments.referring(end).size() == 1 && past_m <= stop.reach_m;
  };
  const std::size_t first = pokes_out(drawn.node_a, stops.front(), stops.front().at_m) ? 1 : 0;
  const std::size_t last =
      pokes_out(drawn.node_b, stops.back(), derived.length_m - stops.back().at_m) ? stops.size() - 1
                                                                                  : stops.size();
  if (first > last)
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "a road no longer than the one it crosses is wide has nowhere to go");
  if (first > 0) plan.remove_nodes.push_back(drawn.node_a);
  if (last < stops.size()) plan.remove_nodes.push_back(drawn.node_b);
  std::vector<RoadSegmentId> pieces{};
  for (std::size_t index = first; index <= last; ++index) {
    RoadSegment piece = drawn;
    piece.grade_breaks.clear();
    if (index > first) piece.id = next_id++;
    if (index > 0) {
      piece.node_a = stops[index - 1].node_id;
      internal::align_first_span_start(paths[index], stops[index - 1].position);
    }
    if (index < stops.size()) {
      piece.node_b = stops[index].node_id;
      internal::align_last_span_end(paths[index], stops[index].position);
    }
    const Result<SegmentShape> shape = SegmentShapeFromPath(paths[index]);
    if (!shape.ok) return Out::Fail(shape.failure_category, shape.error);
    piece.shape = shape.value;
    pieces.push_back(piece.id);
    (index == first ? plan.replace_segments : plan.add_segments).push_back(std::move(piece));
  }
  if (!replace_in_corridor(graph, drawn.id, pieces, plan))
    return Out::Fail(CommitFailureCategory::kInternalError, "drawn road corridor is missing");
  plan.fit_segments = std::move(pieces);
  return Out::Ok(true);
}

} // namespace

Result<CrossingPlan> plan_crossings(const SavedRoadGraph& graph, const DerivedRoad& derived,
                                    RoadSegmentId drawn_id, const std::vector<RoadSegmentId>& beside,
                                    const std::vector<RoadNodeId>& ends, std::uint64_t next_id) {
  using Out = Result<CrossingPlan>;
  const RoadSegment& drawn = *find_segment(graph, drawn_id);
  const DerivedSegment& road = *FindDerivedSegment(derived, drawn_id);
  const double drawn_reach_m = half_width_m(graph, drawn);
  std::vector<Crossing> crossings{};
  for (const RoadSegmentId id : beside) {
    const RoadSegment* other = find_segment(graph, id);
    const DerivedSegment& across = *FindDerivedSegment(derived, id);
    const bool same_ground = lies_on_ground(graph, drawn) && lies_on_ground(graph, *other);
    for (const internal::PathCrossing& at : internal::path_crossings(road.alignment, across.alignment)) {
      const double rise_m = EvaluateElevation(road, at.first_m) - EvaluateElevation(across, at.second_m);
      if (same_ground || std::abs(rise_m) <= kSameLevelM) crossings.push_back({at, other});
    }
  }
  std::ranges::sort(crossings, {}, [](const Crossing& each) {
    return std::pair{each.at.first_m, each.other->id};
  });

  CrossingPlan result{};
  std::vector<Stop> stops{};
  std::set<RoadSegmentId> parted{};
  for (const Crossing& each : crossings) {
    // An end laid on another road touches it without crossing.
    if (each.at.first_m <= kTouchM || each.at.first_m >= road.length_m - kTouchM) continue;
    const double reach_m = half_width_m(graph, *each.other);
    const RoadNode* near = find_node(graph, each.other->node_a);
    const RoadNode* far = find_node(graph, each.other->node_b);
    if (internal::distance(far->position, each.at.point) < internal::distance(near->position, each.at.point))
      std::swap(near, far);
    if (internal::distance(near->position, each.at.point) <= drawn_reach_m) {
      const bool known = near->id == drawn.node_a || near->id == drawn.node_b ||
                         std::ranges::find(stops, near->id, &Stop::node_id) != stops.end();
      if (!known) stops.push_back({each.at.first_m, near->id, near->position, reach_m});
      continue;
    }
    if (!parted.insert(each.other->id).second) {
      result.complete = false;
      continue;
    }
    const Result<PlannedSegmentSplit> split =
        plan_segment_split(graph, derived, each.other->id, each.at.second_m, result.plan, next_id);
    if (!split.ok) return Out::Fail(split.failure_category, split.error);
    stops.push_back({each.at.first_m, split.value.split_node_id, split.value.point, reach_m});
  }
  if (result.complete && !stops.empty()) {
    const Result<bool> cut = cut_drawn(graph, road, stops, result.plan, next_id);
    if (!cut.ok) return Out::Fail(cut.failure_category, cut.error);
    std::ranges::copy_if(ends, std::back_inserter(result.plan.fit_nodes), [&](RoadNodeId id) {
      return std::ranges::find(result.plan.remove_nodes, id) == result.plan.remove_nodes.end();
    });
  }
  result.plan.next_id_after = next_id;
  return Out::Ok(std::move(result));
}

} // namespace city::road::operations
