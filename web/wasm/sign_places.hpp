#pragma once

#include "city/road/road.hpp"
#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <optional>
#include <utility>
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

// The edge between two roads, and the lines that stop the eye round a junction.
struct CornerEdge {
  roadside::EdgeKey from{};
  roadside::EdgeKey to{};
  std::vector<roadside::Point> points{};
};
struct Surroundings {
  std::vector<const CornerEdge*> corners{};
  std::vector<const road::RoadEdge*> edges{};
};

struct SignRoads {
  std::function<const road::RoadLayoutTemplate*(road::RoadLayoutTemplateId)> layout;
  std::function<double(road::RoadSegmentId)> length_m;
  std::function<double(road::RoadSegmentId, roadside::Side)> walkway_m;
  // Where cars and people come out of that edge, along the road.
  std::function<std::vector<std::pair<double, double>>(road::RoadSegmentId, roadside::Side)> ways_in;
  std::function<Surroundings(const road::ResolvedConnection&)> around;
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

// docs/roadside/architecture.md has the rule for mirrors.
class MirrorSight {
public:
  MirrorSight(const road::ResolvedConnection& connection, const SignRoads& roads)
      : connection_(connection), roads_(roads), around_(roads.around(connection)) {}

  // Who waits behind the stop line, in the middle of the road.
  [[nodiscard]] static roadside::Point eye(const road::ResolvedApproach& mouth) {
    constexpr double kBehindM = 2.0;
    const double back_m = kBehindM + (mouth.stop_line_distance_m.has_value()
                                          ? std::abs(*mouth.stop_line_distance_m - mouth.gate_segment_distance_m)
                                          : 0.0);
    return {mouth.gate.position.x + back_m * mouth.gate.tangent.x, mouth.gate.position.y + back_m * mouth.gate.tangent.y, 0.0};
  }

  // Where a car comes along that road, if one can.
  [[nodiscard]] std::optional<roadside::Point> car_on(const road::ResolvedApproach& arm) const {
    constexpr double kAwayM = 18.0;
    const bool starts = arm.key.endpoint_role == road::EndpointRole::kStart;
    const auto* layout = roads_.layout(arm.endpoint_template_id);
    if (layout == nullptr || (!layout->lane_bands.empty() && std::ranges::all_of(layout->lane_bands, [&](const road::LaneBand& lane) {
          return (lane.direction == road::LaneTravelDirection::kAlongSegment) == starts;
        })))
      return std::nullopt;
    const double length_m = roads_.length_m(arm.key.segment_id);
    const double gate_m = arm.gate_segment_distance_m;
    const double at_m = starts ? std::min(gate_m + kAwayM, length_m) : std::max(gate_m - kAwayM, 0.0);
    if (std::abs(at_m - gate_m) < 0.5 * kAwayM) return std::nullopt;
    roadside::Point sum{};
    int sides = 0;
    for (const auto* edge : around_.edges) {
      if (edge->segment_id != arm.key.segment_id) continue;
      for (std::size_t index = 1; index < edge->points.size(); ++index) {
        const double from_m = edge->segment_distances_m[index - 1];
        const double to_m = edge->segment_distances_m[index];
        if (to_m < at_m && index + 1 < edge->points.size()) continue;
        const double t = to_m > from_m ? std::clamp((at_m - from_m) / (to_m - from_m), 0.0, 1.0) : 0.0;
        sum.x += std::lerp(edge->points[index - 1].x, edge->points[index].x, t);
        sum.y += std::lerp(edge->points[index - 1].y, edge->points[index].y, t);
        ++sides;
        break;
      }
    }
    if (sides != 2) return std::nullopt;
    return roadside::Point{0.5 * sum.x, 0.5 * sum.y, 0.0};
  }

  [[nodiscard]] bool sees(const roadside::Point& a, const roadside::Point& b) const {
    const auto hides = [&](const auto& points) {
      for (std::size_t index = 1; index < points.size(); ++index)
        if (cross(a, b, points[index - 1], points[index])) return true;
      return false;
    };
    return std::ranges::none_of(around_.corners, [&](const auto* corner) { return hides(corner->points); }) &&
           std::ranges::none_of(around_.edges, [&](const auto* edge) { return hides(edge->points); });
  }

  // Puts the mirror where whoever looks sees the most of what is hidden.
  [[nodiscard]] bool set(roadside::SignPlace& place, const roadside::Point& eye, const road::Vec3d& outward,
                         const std::vector<roadside::Point>& hidden) const {
    constexpr int kTried = 9;
    constexpr double kAheadCosine = 0.8;
    constexpr double kOpenCosine = 0.5;
    // Beside a gutter a post stands further in than without one.
    constexpr double kLeastInM = 0.05;
    constexpr double kMostInM = 0.45;
    // Worth less than one more road that is shown.
    constexpr double kTurnWorth = 50.0;
    double best = 0.0;
    for (const auto* corner : around_.corners) {
      if (roads_.walkway_m(corner->from.road, corner->from.side) > 0.5 || roads_.walkway_m(corner->to.road, corner->to.side) > 0.5) continue;
      double long_m = 0.0;
      for (std::size_t index = 1; index < corner->points.size(); ++index) long_m += length(corner->points[index - 1], corner->points[index]);
      const auto taken = taken_along(*corner, long_m);
      const double worth = turns(*corner) ? kTurnWorth : 0.0;
      for (int step = 0; step < kTried; ++step) {
        double left_m = long_m * (step + 0.5) / kTried;
        if (std::ranges::any_of(taken, [&](const auto& way) { return left_m > way.first && left_m < way.second; })) continue;
        for (std::size_t index = 1; index < corner->points.size(); ++index) {
          const auto& from = corner->points[index - 1];
          const auto& to = corner->points[index];
          const double part_m = length(from, to);
          if (left_m > part_m || part_m <= 0.0) {
            left_m -= part_m;
            continue;
          }
          const double t = left_m / part_m;
          // The outside lies to the right.
          const roadside::Point in{-(to.y - from.y) / part_m, (to.x - from.x) / part_m, 0.0};
          const roadside::Point at{std::lerp(from.x, to.x, t), std::lerp(from.y, to.y, t), std::lerp(from.z, to.z, t)};
          const auto inside = [&](double in_m) { return roadside::Point{at.x + in_m * in.x, at.y + in_m * in.y, 0.0}; };
          const roadside::Point glass = inside(kMostInM);
          const auto open_to = [&](const roadside::Point& there) { return sees(inside(kLeastInM), there) && sees(glass, there); };
          const double off_m = length(eye, glass);
          if (off_m < 1.0) break;
          const roadside::Point back{(eye.x - glass.x) / off_m, (eye.y - glass.y) / off_m, 0.0};
          if (back.x * outward.x + back.y * outward.y < kAheadCosine || !open_to(eye)) break;
          std::vector<roadside::Point> shown{};
          double good = 0.0;
          for (const auto& there : hidden) {
            const double far_m = length(glass, there);
            const double open = std::hypot(back.x + (there.x - glass.x) / far_m, back.y + (there.y - glass.y) / far_m) / 2.0;
            if (open < kOpenCosine || !open_to(there)) continue;
            shown.push_back(there);
            good += 100.0 + 10.0 * open;
          }
          good += worth - off_m;
          if (!shown.empty() && good > best) {
            best = good;
            place.edge = corner->from;
            place.beyond = corner->to;
            place.corner = at;
            place.in = in;
            place.read_from = eye;
            place.shows = std::move(shown);
          }
          break;
        }
      }
    }
    return best > 0.0;
  }

private:
  // Whether two roads meet there, and not one that goes on past the mouth of another.
  [[nodiscard]] static bool turns(const CornerEdge& corner) {
    const auto& points = corner.points;
    if (points.size() < 2) return false;
    const auto& end = points.back();
    const auto& before = points[points.size() - 2];
    const double first_m = length(points[0], points[1]);
    const double last_m = length(before, end);
    if (first_m <= 0.0 || last_m <= 0.0) return false;
    return ((points[1].x - points[0].x) * (end.x - before.x) + (points[1].y - points[0].y) * (end.y - before.y)) / (first_m * last_m) < 0.7;
  }

  // The parts of the line between two roads that lie before a way in; ways are measured along the roads.
  [[nodiscard]] std::vector<std::pair<double, double>> taken_along(const CornerEdge& corner, double long_m) const {
    constexpr double kFreeM = 0.6;
    std::vector<std::pair<double, double>> taken{};
    for (const auto& approach : connection_.approaches) {
      const bool starts = approach.key.endpoint_role == road::EndpointRole::kStart;
      for (const auto* key : {&corner.from, &corner.to}) {
        if (key->road != approach.key.segment_id) continue;
        for (const auto& [from_m, to_m] : roads_.ways_in(key->road, key->side)) {
          // How far before the mouth of its road the way lies.
          const double gate_m = approach.gate_segment_distance_m;
          const double near_m = (starts ? gate_m - to_m : from_m - gate_m) - kFreeM;
          const double far_m = (starts ? gate_m - from_m : to_m - gate_m) + kFreeM;
          if (far_m <= 0.0) continue;
          if (key == &corner.from) taken.emplace_back(near_m, far_m);
          else taken.emplace_back(long_m - far_m, long_m - near_m);
        }
      }
    }
    return taken;
  }

  [[nodiscard]] static double length(const roadside::Point& a, const roadside::Point& b) { return std::hypot(b.x - a.x, b.y - a.y); }

  template <typename P> [[nodiscard]] static bool cross(const roadside::Point& a, const roadside::Point& b, const P& c, const P& d) {
    const auto side = [](const auto& p, const auto& q, const auto& r) { return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x); };
    return side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0;
  }

  const road::ResolvedConnection& connection_;
  const SignRoads& roads_;
  Surroundings around_;
};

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
  const auto put_mirror = [&](const ResolvedApproach& mouth, SignUse use, const roadside::Point& eye,
                              const std::vector<roadside::Point>& hidden, const MirrorSight& sight) {
    roadside::SignPlace place{{{mouth.key.segment_id, starts(mouth) ? roadside::End::kStart : roadside::End::kEnd},
                               static_cast<std::uint32_t>(use)}};
    if (!hidden.empty() && sight.set(place, eye, mouth.gate.tangent, hidden)) places.push_back(std::move(place));
  };
  const auto may_have = [&](const ResolvedApproach& mouth, SignUse use, double share) {
    return sign_chance({{mouth.key.segment_id, starts(mouth) ? roadside::End::kStart : roadside::End::kEnd},
                        static_cast<std::uint32_t>(use)}, 0) < share;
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
    if (sign_chance(key, 1) > 0.6) place.beside_m = 0.34 + 0.25 * sign_chance(key, 2);
    places.push_back(place);
    return &places.back();
  };

  if (!junction) {
    if (connection.approaches.size() != 2) return;
    const ResolvedApproach& a = connection.approaches[0];
    const ResolvedApproach& b = connection.approaches[1];
    if (!local(a) || !local(b) || away_dot(a, b) < -0.5) return;
    if (!may_have(a, SignUse::kMirrorBend, 0.4)) return;
    const MirrorSight sight(connection, roads);
    const auto eye = MirrorSight::eye(a);
    const auto there = sight.car_on(b);
    if (there.has_value() && !sight.sees(eye, *there)) put_mirror(a, SignUse::kMirrorBend, eye, {*there}, sight);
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
    const bool goes_on = std::ranges::any_of(connection.approaches, [&](const auto& beyond) { return away_dot(mouth, beyond) < -0.7; });
    if (!may_have(mouth, SignUse::kMirrorAhead, goes_on ? 0.25 : 0.3)) continue;
    const MirrorSight sight(connection, roads);
    const auto eye = MirrorSight::eye(mouth);
    std::vector<roadside::Point> hidden{};
    for (const ResolvedApproach& beyond : connection.approaches) {
      if (&beyond == &mouth || away_dot(mouth, beyond) < -0.7 || !local(beyond)) continue;
      if (const auto there = sight.car_on(beyond); there.has_value() && !sight.sees(eye, *there)) hidden.push_back(*there);
    }
    put_mirror(mouth, SignUse::kMirrorAhead, eye, hidden, sight);
  }
}

} // namespace city::web
