#include "city/road/street_plan.hpp"

#include "../geometry/geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <random>
#include <utility>

namespace city::road {
namespace {

using internal::add;
using internal::cross;
using internal::dot;
using internal::magnitude;
using internal::scale;
using internal::subtract;

// Junctions nearer than this along one street would run into each other.
constexpr double kLeastGapM = 14.0;
constexpr double kMostLeanRad = 0.06;
constexpr double kMostSnapLeanRad = 0.1;
constexpr double kMostOffCentre = 0.22;
// Far enough past a street to be seen to cross it, and near enough to end there.
constexpr double kPastM = 1.0;
constexpr int kTries = 12;

// Convex, counterclockwise. Every side lies on a street.
using Block = std::vector<Vec2d>;

// Written out, because the standard distributions differ between compilers.
class Draws {
public:
  explicit Draws(std::uint64_t seed) : source_(seed) {}
  double unit() { return static_cast<double>(source_() >> 11) * 0x1.0p-53; }
  double either_way(double most) { return (unit() * 2.0 - 1.0) * most; }

private:
  std::mt19937_64 source_;
};

// Where streets already meet, found by place.
class Joints {
public:
  void add(Vec2d at) {
    if (!beside(at, 1e-6).has_value())
      cells_[cell(at)].push_back(at);
  }

  std::optional<Vec2d> beside(Vec2d at, double within_m) const {
    std::optional<Vec2d> found{};
    const auto [x, y] = cell(at);
    for (long long dx = -1; dx <= 1; ++dx) {
      for (long long dy = -1; dy <= 1; ++dy) {
        const auto here = cells_.find({x + dx, y + dy});
        if (here == cells_.end())
          continue;
        for (const Vec2d &joint : here->second) {
          const double away_m = magnitude(subtract(joint, at));
          if (away_m <= within_m) {
            within_m = away_m;
            found = joint;
          }
        }
      }
    }
    return found;
  }

private:
  static std::pair<long long, long long> cell(Vec2d at) {
    return {static_cast<long long>(std::floor(at.x / kLeastGapM)),
            static_cast<long long>(std::floor(at.y / kLeastGapM))};
  }
  std::map<std::pair<long long, long long>, std::vector<Vec2d>> cells_{};
};

double extent(const Block &block, Vec2d axis) {
  double least = dot(block.front(), axis);
  double most = least;
  for (const Vec2d &corner : block) {
    least = std::min(least, dot(corner, axis));
    most = std::max(most, dot(corner, axis));
  }
  return most - least;
}

struct Hit {
  std::size_t side = 0;
  Vec2d at{};
};

// Where the line through `at` along `way` leaves the block, behind and ahead.
std::optional<std::pair<Hit, Hit>> cut_through(const Block &block, Vec2d at,
                                               Vec2d way) {
  std::optional<Hit> behind{};
  std::optional<Hit> ahead{};
  for (std::size_t side = 0; side < block.size(); ++side) {
    const Vec2d from = block[side];
    const Vec2d run = subtract(block[(side + 1) % block.size()], from);
    const double sine = cross(way, run);
    if (std::abs(sine) < 1e-9)
      continue;
    const double share = cross(way, subtract(at, from)) / sine;
    if (share < 0.0 || share >= 1.0)
      continue;
    const Hit hit{side, add(from, scale(run, share))};
    (dot(subtract(hit.at, at), way) < 0.0 ? behind : ahead) = hit;
  }
  if (!behind.has_value() || !ahead.has_value())
    return std::nullopt;
  return std::pair{*behind, *ahead};
}

// Moves an end onto a joint too near to stand beside. False where that joint is
// not on the same side of the block.
bool settle(const Block &block, const Joints &joints, Hit &hit) {
  const std::optional<Vec2d> joint = joints.beside(hit.at, kLeastGapM);
  if (!joint.has_value())
    return true;
  const Vec2d from = block[hit.side];
  const Vec2d run = subtract(block[(hit.side + 1) % block.size()], from);
  const double length_m = magnitude(run);
  const Vec2d off = subtract(*joint, from);
  const double along_m = dot(off, run) / length_m;
  if (std::abs(cross(off, run)) / length_m > 1e-6 || along_m < kLeastGapM ||
      along_m > length_m - kLeastGapM)
    return false;
  hit.at = *joint;
  return true;
}

std::pair<Block, Block> part(const Block &block, const Hit &first,
                             const Hit &second) {
  const auto walk = [&block](const Hit &from, const Hit &to) {
    Block half{from.at};
    for (std::size_t side = from.side; side != to.side;) {
      side = (side + 1) % block.size();
      half.push_back(block[side]);
    }
    half.push_back(to.at);
    return half;
  };
  return {walk(first, second), walk(second, first)};
}

class Planner {
public:
  explicit Planner(const StreetPlanRequest &request)
      : request_(request), draws_(request.seed) {}

  std::vector<PlannedStreet> plan() {
    const Vec2d along = internal::normalize(request_.along);
    const Vec2d across{-along.y, along.x};
    const Vec2d b = add(request_.corner, scale(along, request_.length_m));
    const Vec2d up = scale(across, request_.depth_m);
    Block area{request_.corner, b, add(b, up), add(request_.corner, up)};
    const StreetChoice &round = choose(request_.ranks.front());
    for (std::uint32_t side = 0; side < 4; ++side) {
      const std::uint32_t next = (side + 1) % 4;
      joints_.add(area[side]);
      draw(round, area[side], area[next], side + 1, next + 1);
    }
    std::vector<Block> blocks{std::move(area)};
    for (const StreetRank &rank : request_.ranks) {
      std::vector<Block> smaller{};
      for (Block &block : blocks) {
        // Whole districts lie one way or the other.
        const bool turned = extent(block, along) < extent(block, across);
        divide(std::move(block), rank, turned ? across : along, smaller);
      }
      blocks = std::move(smaller);
    }
    return std::move(streets_);
  }

private:
  void divide(Block block, const StreetRank &rank, Vec2d lengthwise,
              std::vector<Block> &out) {
    std::vector<Block> waiting{};
    waiting.push_back(std::move(block));
    while (!waiting.empty()) {
      Block next = std::move(waiting.back());
      waiting.pop_back();
      if (auto halves = halve(next, rank, lengthwise)) {
        waiting.push_back(std::move(halves->second));
        waiting.push_back(std::move(halves->first));
      } else {
        out.push_back(std::move(next));
      }
    }
  }

  std::optional<std::pair<Block, Block>>
  halve(const Block &block, const StreetRank &rank, Vec2d lengthwise) {
    const Vec2d crosswise{-lengthwise.y, lengthwise.x};
    const double long_parts = std::round(extent(block, lengthwise) / rank.long_m);
    const double short_parts = std::round(extent(block, crosswise) / rank.short_m);
    if (std::max(long_parts, short_parts) < 2.0)
      return std::nullopt;
    const bool across_the_long = long_parts >= short_parts;
    const Vec2d axis = across_the_long ? lengthwise : crosswise;
    const double parts = across_the_long ? long_parts : short_parts;
    double least = dot(block.front(), axis);
    Vec2d middle{};
    for (const Vec2d &corner : block) {
      least = std::min(least, dot(corner, axis));
      middle = add(middle, scale(corner, 1.0 / static_cast<double>(block.size())));
    }
    const double size_m = extent(block, axis) / parts;
    for (int attempt = 0; attempt < kTries; ++attempt) {
      const double at_m =
          least + (std::floor(parts * 0.5) + draws_.either_way(kMostOffCentre)) * size_m;
      const double lean = draws_.either_way(kMostLeanRad);
      const Vec2d across{-axis.y, axis.x};
      const Vec2d way = internal::normalize(add(across, scale(axis, lean)));
      auto hits = cut_through(block, add(middle, scale(axis, at_m - dot(middle, axis))), way);
      if (!hits.has_value() || !settle(block, joints_, hits->first) ||
          !settle(block, joints_, hits->second))
        continue;
      const Vec2d run = subtract(hits->second.at, hits->first.at);
      if (std::abs(dot(run, axis)) > kMostSnapLeanRad * std::abs(dot(run, across)))
        continue;
      const Vec2d past = scale(internal::normalize(run), kPastM);
      draw(choose(rank), subtract(hits->first.at, past), add(hits->second.at, past));
      joints_.add(hits->first.at);
      joints_.add(hits->second.at);
      return part(block, hits->first, hits->second);
    }
    return std::nullopt;
  }

  const StreetChoice &choose(const StreetRank &rank) {
    double total = 0.0;
    for (const StreetChoice &choice : rank.choices)
      total += choice.weight;
    double left = draws_.unit() * total;
    for (const StreetChoice &choice : rank.choices) {
      left -= choice.weight;
      if (left < 0.0)
        return choice;
    }
    return rank.choices.back();
  }

  void draw(const StreetChoice &choice, Vec2d start, Vec2d end,
            std::uint32_t start_node = 0, std::uint32_t end_node = 0) {
    streets_.push_back({start, end, start_node, end_node, choice.layout_template,
                        choice.corner_radius_m});
  }

  const StreetPlanRequest &request_;
  Draws draws_;
  Joints joints_{};
  std::vector<PlannedStreet> streets_{};
};

} // namespace

Result<std::vector<PlannedStreet>> PlanStreets(const StreetPlanRequest &request) {
  const auto refuse = [](const char *why) {
    return Result<std::vector<PlannedStreet>>::Fail(
        CommitFailureCategory::kInvalidInput, why);
  };
  const auto is_size = [](double value) { return std::isfinite(value) && value > 0.0; };
  if (!std::isfinite(request.corner.x) || !std::isfinite(request.corner.y) ||
      !is_size(magnitude(request.along)) || !is_size(request.length_m) ||
      !is_size(request.depth_m))
    return refuse("street area has no size");
  if (request.ranks.empty())
    return refuse("street plan has no ranks");
  for (const StreetRank &rank : request.ranks) {
    if (rank.choices.empty() || !std::isfinite(rank.long_m) ||
        !std::isfinite(rank.short_m) ||
        std::min(rank.long_m, rank.short_m) < 2.0 * kLeastGapM)
      return refuse("street blocks are too small to have junctions of their own");
    for (const StreetChoice &choice : rank.choices) {
      if (choice.layout_template == 0 || !is_size(choice.weight))
        return refuse("street choice has no section or no weight");
    }
  }
  if (std::min(request.length_m, request.depth_m) < request.ranks.back().short_m)
    return refuse("street area is smaller than one block");
  return Result<std::vector<PlannedStreet>>::Ok(Planner(request).plan());
}

LaidStreets LayStreets(RoadState &roads, const std::vector<PlannedStreet> &plan,
                       const std::function<void()> &drawn) {
  LaidStreets laid{};
  std::map<std::uint32_t, RoadNodeId> nodes{};
  const auto node_of = [&nodes](std::uint32_t number) {
    const auto found = nodes.find(number);
    return number == 0 || found == nodes.end() ? RoadNodeId{0} : found->second;
  };
  for (const PlannedStreet &street : plan) {
    const Path path = MakePath({MakeLine(street.start, street.end)});
    const RoadNodeId from = node_of(street.start_node);
    const RoadNodeId to = node_of(street.end_node);
    Result<RoadSegmentId> added = [&] {
      if (from != 0 && to != 0) {
        AddSegmentBetweenRequest request{};
        request.alignment = path;
        request.layout_template = street.layout_template;
        request.start.node_id = from;
        request.end.node_id = to;
        request.corner_radius_m = street.corner_radius_m;
        return roads.AddSegmentBetween(std::move(request));
      }
      if (from != 0 || to != 0) {
        AddSegmentConnectedToRequest request{};
        request.alignment = path;
        request.layout_template = street.layout_template;
        request.start_node = from != 0 ? from : to;
        request.connected_endpoint =
            from != 0 ? EndpointRole::kStart : EndpointRole::kEnd;
        request.corner_radius_m = street.corner_radius_m;
        request.free_endpoint_follows_ground = true;
        return roads.AddSegmentConnectedTo(std::move(request));
      }
      AddSegmentRequest request{};
      request.alignment = path;
      request.layout_template = street.layout_template;
      request.intent = SegmentShapeIntent::kStraight;
      request.corner_radius_m = street.corner_radius_m;
      request.start_follows_ground = true;
      request.end_follows_ground = true;
      return roads.AddSegment(std::move(request));
    }();
    if (!added.ok) {
      laid.refused.push_back({street, added.error});
      continue;
    }
    ++laid.laid;
    if (drawn)
      drawn();
    const RoadCorridor *corridor = FindCorridorForSegment(roads.graph(), added.value);
    if (corridor == nullptr)
      continue;
    // Meeting others parts a street, so its ends may be on different segments.
    const auto &segments = roads.graph().segments;
    if (street.start_node != 0)
      nodes[street.start_node] =
          segments.find(corridor->segments.front().segment_id)->node_a;
    if (street.end_node != 0)
      nodes[street.end_node] =
          segments.find(corridor->segments.back().segment_id)->node_b;
  }
  return laid;
}

} // namespace city::road
