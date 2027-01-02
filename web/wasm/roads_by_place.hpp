#pragma once

#include "by_square.hpp"

#include "city/road/road.hpp"

#include <vector>

namespace city::web {

// The edges of the roads, found by place. Follows the roads by what was made
// again since it last read them.
class RoadsByPlace {
public:
  void Follow(const road::DerivedRoad& now) {
    now.edges.parts().for_each_change(edges_.parts(), [&](const auto* was, const auto* is) {
      if (is == nullptr) return near_.Take(was->key.id);
      Box box{};
      for (const road::RoadEdge& edge : *is)
        for (const auto& at : edge.points) box.take(at);
      near_.Put(is->key.id, box);
    });
    edges_ = now.edges;
  }

  [[nodiscard]] std::vector<road::RoadSegmentId> SegmentsNear(const Box& box) const { return near_.Near(box); }

private:
  road::SharedList<road::RoadEdge> edges_{};
  BySquare near_{};
};

} // namespace city::web
