#pragma once

#include "city/road/road.hpp"
#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <optional>
#include <vector>

// Where the traffic has to be told something. docs/roadside/architecture.md has
// the table; the page reads the same numbers in web/src/roadside.ts.
namespace city::web {

enum class SignUse : std::uint32_t {
  kStop = 0,
  kStreet,
  kMainRoad,
  kOneWay,
  kNoEntryLeft,
  kNoEntryRight,
  kMirrorAhead,
  kMirrorBend,
  // Read by who comes to the junction there, and by who comes out of it.
  kCrosswalk,
  kCrosswalkBeyond,
};

struct SignRoads {
  std::function<const road::RoadLayoutTemplate*(road::RoadLayoutTemplateId)> layout;
  std::function<double(road::RoadSegmentId)> length_m;
  std::function<double(road::RoadSegmentId, roadside::Side)> walkway_m;
};

[[nodiscard]] inline double chance_of(std::initializer_list<std::uint64_t> what) {
  std::uint64_t mixed = 0x9E3779B97F4A7C15ULL;
  for (const std::uint64_t next : what) {
    mixed = (mixed ^ (mixed >> 30U)) * 0xBF58476D1CE4E5B9ULL + next;
    mixed = (mixed ^ (mixed >> 27U)) * 0x94D049BB133111EBULL;
  }
  return static_cast<double>((mixed ^ (mixed >> 31U)) >> 11U) * 0x1.0p-53;
}

// The same for one mouth however the road is moved.
[[nodiscard]] inline double sign_chance(const roadside::SignKey& key, std::uint64_t which) {
  return chance_of({key.mouth.road, static_cast<std::uint64_t>(key.mouth.end), static_cast<std::uint64_t>(key.use), which});
}

// docs/roadside/architecture.md says how many are closed plainly enough to be seen.
[[nodiscard]] inline std::optional<road::SetThrough> closed_round(const road::RoundThing& thing, std::uint64_t id, double seen) {
  if (chance_of({id, 41}) >= seen) return std::nullopt;
  return road::SetThrough{thing, 0.10 + 0.15 * chance_of({id, 42}), chance_of({id, 43}), chance_of({id, 44})};
}

inline void add_sign_places(const road::ResolvedConnection& connection, const SignRoads& roads,
                            std::vector<roadside::SignPlace>& places) {
  using road::EndpointRole;
  using road::ResolvedApproach;
  using roadside::Side;
  const bool junction = connection.kind == road::NodeConnectionKind::kJunction;
  if (!junction && connection.kind != road::NodeConnectionKind::kCorner) return;

  const auto starts = [](const ResolvedApproach& mouth) { return mouth.key.endpoint_role == EndpointRole::kStart; };
  const auto other = [](Side side) { return side == Side::kLeft ? Side::kRight : Side::kLeft; };
  const auto away_dot = [](const ResolvedApproach& a, const ResolvedApproach& b) {
    return a.gate.tangent.x * b.gate.tangent.x + a.gate.tangent.y * b.gate.tangent.y;
  };
  const auto local = [&](const ResolvedApproach& mouth) {
    const auto* layout = roads.layout(mouth.endpoint_template_id);
    return layout != nullptr && layout->road_class == road::RoadClass::kLocal;
  };
  // The side of the road that lies to the left of who leaves the node, or to the right.
  const auto side_of = [&](const ResolvedApproach& mouth, bool left) {
    return starts(mouth) == left ? Side::kLeft : Side::kRight;
  };
  const auto put = [&](const ResolvedApproach& mouth, SignUse use, const ResolvedApproach& beside, Side side, double in_m,
                       double share) -> roadside::SignPlace* {
    const roadside::SignKey key{{mouth.key.segment_id, starts(mouth) ? roadside::End::kStart : roadside::End::kEnd},
                                static_cast<std::uint32_t>(use)};
    if (sign_chance(key, 0) >= share) return nullptr;
    const double gate_m = beside.gate_segment_distance_m;
    const double room_m = starts(beside) ? roads.length_m(beside.key.segment_id) - gate_m : gate_m;
    in_m = std::min(in_m, 0.45 * std::max(room_m, 0.0));
    roadside::SignPlace place{key, {beside.key.segment_id, side}, gate_m + (starts(beside) ? in_m : -in_m)};
    // A mirror beside a pole would be hidden by it from one way.
    const bool mirror = use == SignUse::kMirrorAhead || use == SignUse::kMirrorBend;
    if (!mirror && sign_chance(key, 1) > 0.6) place.beside_m = 0.34 + 0.25 * sign_chance(key, 2);
    places.push_back(place);
    return &places.back();
  };

  if (!junction) {
    if (connection.approaches.size() != 2) return;
    const ResolvedApproach& a = connection.approaches[0];
    const ResolvedApproach& b = connection.approaches[1];
    if (!local(a) || !local(b) || away_dot(a, b) < -0.5) return;
    const bool b_on_left = a.gate.tangent.x * b.gate.tangent.y - a.gate.tangent.y * b.gate.tangent.x > 0.0;
    const Side outside = side_of(a, !b_on_left);
    if (roads.walkway_m(a.key.segment_id, outside) > 0.5) return;
    if (auto* place = put(a, SignUse::kMirrorBend, a, outside, 0.3, 0.4))
      place->read_from = roadside::Point{0.5 * (a.gate.position.x + b.gate.position.x) + 20.0 * (a.gate.tangent.x + b.gate.tangent.x),
                                         0.5 * (a.gate.position.y + b.gate.position.y) + 20.0 * (a.gate.tangent.y + b.gate.tangent.y), 0.0};
    return;
  }

  const bool by_main_road = !std::ranges::all_of(connection.approaches, local);
  for (const ResolvedApproach& mouth : connection.approaches) {
    const auto* layout = roads.layout(mouth.endpoint_template_id);
    if (layout == nullptr) continue;
    const bool stops = mouth.stop_line_distance_m.has_value() && !mouth.signalled && !mouth.runs_through;
    const Side entering = mouth.stop_side == road::RoadSide::kLeft ? Side::kLeft : Side::kRight;
    const Side leaving = mouth.stop_line_distance_m.has_value() ? other(entering) : side_of(mouth, true);
    if (stops) {
      if (auto* place = put(mouth, SignUse::kStop, mouth, entering, 0.0, 1.0)) place->at_m = *mouth.stop_line_distance_m;
    }

    if (mouth.crosswalk_distance_m.has_value() && !mouth.signalled && mouth.runs_through) {
      if (auto* place = put(mouth, SignUse::kCrosswalk, mouth, entering, 0.0, 1.0)) place->at_m = *mouth.crosswalk_distance_m;
      if (auto* place = put(mouth, SignUse::kCrosswalkBeyond, mouth, other(entering), 0.0, 1.0)) {
        place->at_m = *mouth.crosswalk_distance_m;
        place->leaving = true;
      }
    }

    const auto along = [](const road::LaneBand& lane) { return lane.direction == road::LaneTravelDirection::kAlongSegment; };
    const bool one_way = !layout->lane_bands.empty() && (std::ranges::all_of(layout->lane_bands, along) ||
                                                         std::ranges::none_of(layout->lane_bands, along));
    const bool local_road = layout->road_class == road::RoadClass::kLocal;
    if (one_way && local_road) {
      if (along(layout->lane_bands.front()) == starts(mouth)) {
        if (auto* place = put(mouth, SignUse::kOneWay, mouth, side_of(mouth, true), 1.5, 1.0)) place->leaving = true;
      } else {
        for (const auto& [use, side] : {std::pair{SignUse::kNoEntryLeft, Side::kLeft}, {SignUse::kNoEntryRight, Side::kRight}})
          if (auto* place = put(mouth, use, mouth, side, 1.0, 1.0)) place->leaving = true;
      }
    } else if (local_road) {
      if (auto* place = put(mouth, SignUse::kStreet, mouth, leaving, 2.5, by_main_road ? 0.5 : 0.1)) place->leaving = true;
    } else {
      if (auto* place = put(mouth, SignUse::kMainRoad, mouth, leaving, 6.0, 0.3)) place->leaving = true;
    }

    if (!mouth.gives_way || mouth.nearly_touches_next || !local_road) continue;
    // Of the roads it comes out on, the one whose kerb the driver looks at.
    const ResolvedApproach* facing = nullptr;
    double straightest = 0.25;
    for (const ResolvedApproach& beyond : connection.approaches) {
      const double turn = away_dot(mouth, beyond);
      if (&beyond == &mouth || turn >= straightest) continue;
      straightest = turn;
      facing = &beyond;
    }
    if (facing == nullptr || !local(*facing)) continue;
    const bool goes_on = straightest < -0.7;
    const roadside::SignKey key{{mouth.key.segment_id, starts(mouth) ? roadside::End::kStart : roadside::End::kEnd},
                                static_cast<std::uint32_t>(SignUse::kMirrorAhead)};
    const double cross = facing->gate.tangent.x * mouth.gate.tangent.y - facing->gate.tangent.y * mouth.gate.tangent.x;
    const Side far_side = goes_on ? side_of(*facing, sign_chance(key, 3) < 0.5) : side_of(*facing, cross < 0.0);
    if (roads.walkway_m(facing->key.segment_id, far_side) > 0.5) continue;
    if (auto* place = put(mouth, SignUse::kMirrorAhead, *facing, far_side, 0.2, goes_on ? 0.25 : 0.5))
      place->read_from = roadside::Point{mouth.gate.position.x + 2.0 * mouth.gate.tangent.x,
                                         mouth.gate.position.y + 2.0 * mouth.gate.tangent.y, 0.0};
  }
}

} // namespace city::web
