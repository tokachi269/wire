// Areas that follow no line. docs/road/operation_semantics.md says what each
// operation refuses.
#include "city/road/road.hpp"

#include "../geometry/area_ring.hpp"
#include "../geometry/geometry.hpp"
#include "operation_plan.hpp"

#include <algorithm>

namespace city::road {
namespace {

// What lies on an edge belongs to the point it begins at, which is the other
// end once the ring runs the other way.
void run_counterclockwise(AreaRing& ring) {
  std::vector<Vec2d> corners{};
  for (const AreaPoint& point : ring.points) corners.push_back(point.position);
  if (internal::ring_area_m2(corners) >= 0.0) return;
  const std::vector<AreaPoint> before = ring.points;
  const std::size_t count = before.size();
  for (std::size_t index = 0; index < count; ++index) {
    AreaPoint& point = ring.points[index];
    const AreaPoint& same = before[count - 1 - index];
    const AreaPoint& next = before[(2 * count - 2 - index) % count];
    point = same;
    point.mouths = next.mouths;
    point.bays = next.bays;
    if (point.bays.kind == AreaBayKind::kNone) continue;
    const double edge_m = internal::magnitude(internal::subtract(same.position, next.position));
    point.bays.start_m = edge_m - next.bays.start_m - internal::bays_length_m(next.bays);
    point.bays.reversed = !next.bays.reversed;
  }
}

void run_counterclockwise(RoadArea& area) {
  run_counterclockwise(area.outline);
  for (AreaRing& island : area.islands) run_counterclockwise(island);
}

} // namespace

Result<RoadAreaId> RoadState::AddRoadArea(AddRoadAreaRequest request) {
  operations::OperationPlan plan{};
  const RoadAreaId id = next_id_;
  plan.next_id_after = next_id_ + 1;
  request.area.id = id;
  run_counterclockwise(request.area);
  plan.add_areas.push_back(std::move(request.area));
  const Result<bool> added = Execute(plan);
  return added.ok ? Result<RoadAreaId>::Ok(id)
                  : Result<RoadAreaId>::Fail(added.failure_category, added.error);
}

Result<bool> RoadState::EditRoadArea(EditRoadAreaRequest request) {
  if (!graph_.areas.contains(request.area.id))
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "road area does not exist");
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  run_counterclockwise(request.area);
  plan.replace_areas.push_back(std::move(request.area));
  return Execute(plan);
}

Result<bool> RoadState::RemoveRoadArea(RemoveRoadAreaRequest request) {
  if (!graph_.areas.contains(request.id))
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput, "road area does not exist");
  operations::OperationPlan plan{};
  plan.next_id_after = next_id_;
  plan.remove_areas.push_back(request.id);
  return Execute(plan);
}

} // namespace city::road
