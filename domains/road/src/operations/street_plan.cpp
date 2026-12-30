#include "city/road/street_plan.hpp"

#include "../geometry/geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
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
constexpr double kSnapLeanRad = 0.04;
// 45 degrees; more aslant, the mouth of a street gets too long.
constexpr double kLeastMeetingSine = 0.7;
// Far enough past a street to be seen to cross it, and near enough to end there.
constexpr double kPastM = 1.0;
// Nearer than this to straight on, a side past its corner would run into the next.
constexpr double kLeastTurnRad = 1.0;
constexpr int kTries = 24;
constexpr double kFurthestOffCentre = 0.45;
constexpr double kFurthestLeanRad = 0.7;
// docs/road/operation_semantics.md says where it comes from.
constexpr double kMostBlindM = 35.0;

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

Vec2d longest_side(const Block &block) {
  Vec2d longest{};
  for (std::size_t side = 0; side < block.size(); ++side) {
    const Vec2d run = subtract(block[(side + 1) % block.size()], block[side]);
    if (magnitude(run) > magnitude(longest))
      longest = run;
  }
  return internal::normalize(longest);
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
// not on the same side of the block, or the street would meet it too aslant.
bool settle(const Block &block, const Joints &joints, Vec2d way, Hit &hit) {
  const Vec2d along = internal::normalize(
      subtract(block[(hit.side + 1) % block.size()], block[hit.side]));
  if (std::abs(cross(along, way)) < kLeastMeetingSine)
    return false;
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

  StreetPlan plan() {
    const Block &area = request_.outline;
    const auto corners = static_cast<std::uint32_t>(area.size());
    std::vector<StreetChoice> round{};
    for (std::uint32_t side = 0; side < corners; ++side) {
      const std::uint32_t next = (side + 1) % corners;
      joints_.add(area[side]);
      round.push_back(choose(request_.ranks.front().choices));
      draw(round.back(), area[side], area[next], side + 1, next + 1);
    }
    last_node_ = corners;
    for (std::uint32_t side = 0; side < corners && request_.beyond_m > 0.0; ++side) {
      const std::uint32_t next = (side + 1) % corners;
      const Vec2d run = internal::normalize(subtract(area[next], area[side]));
      const Vec2d after = internal::normalize(subtract(area[(next + 1) % corners], area[next]));
      if (std::acos(std::clamp(dot(run, after), -1.0, 1.0)) >= kLeastTurnRad)
        draw(round[side], area[next], add(area[next], scale(run, request_.beyond_m)), next + 1, 0);
    }
    const Vec2d along = longest_side(area);
    std::vector<Block> blocks{area};
    const bool whole = request_.quarters.empty();
    blocks = divide_by(request_.ranks, std::move(blocks), along, whole);
    std::vector<double> dealt(request_.quarters.size(), 0.0);
    std::vector<PlannedQuarter> quarters{};
    for (const Block &block : whole ? std::vector<Block>{} : blocks) {
      const std::size_t kind = deal(dealt);
      quarters.push_back({kind, block});
      // Each lies along its own streets, as it was laid out on its own.
      (void)divide_by(request_.quarters[kind].ranks, {block}, longest_side(block), true);
    }
    return {std::move(streets_), std::move(quarters)};
  }

private:
  // The kind that is furthest behind its share.
  std::size_t deal(std::vector<double> &dealt) {
    std::size_t next = 0;
    double least = 0.0;
    for (std::size_t kind = 0; kind < dealt.size(); ++kind) {
      const double weight = request_.quarters[kind].weight;
      if (weight <= 0.0)
        continue;
      const double due = (dealt[kind] + draws_.unit()) / weight;
      if (least == 0.0 || due < least) {
        next = kind;
        least = due;
      }
    }
    dealt[next] += 1.0;
    return next;
  }

  std::vector<Block> divide_by(const std::vector<StreetRank> &ranks,
                               std::vector<Block> blocks, Vec2d along,
                               bool to_the_last) {
    const Vec2d across{-along.y, along.x};
    for (const StreetRank &rank : ranks) {
      std::vector<Block> smaller{};
      for (Block &block : blocks) {
        // Whole districts lie one way or the other.
        const bool turned = extent(block, along) < extent(block, across);
        divide(std::move(block), rank, turned ? across : along,
               to_the_last && &rank == &ranks.back(), smaller);
      }
      blocks = std::move(smaller);
    }
    return blocks;
  }

  void divide(Block block, const StreetRank &rank, Vec2d lengthwise,
              bool may_bend, std::vector<Block> &out) {
    std::vector<Block> waiting{};
    waiting.push_back(std::move(block));
    while (!waiting.empty()) {
      Block next = std::move(waiting.back());
      waiting.pop_back();
      const StreetFormChoice *form =
          may_bend && is_last_cut(next, rank, lengthwise) ? &choose(rank.forms) : nullptr;
      const std::vector<StreetChoice> &choices =
          form == nullptr || form->choices.empty() ? rank.choices : form->choices;
      if (form != nullptr && bend(next, rank, lengthwise, form->form, choices)) {
        out.push_back(std::move(next));
        continue;
      }
      if (auto halves = halve(next, rank, lengthwise, choices)) {
        waiting.push_back(std::move(halves->second));
        waiting.push_back(std::move(halves->first));
      } else {
        out.push_back(std::move(next));
      }
    }
  }

  // Which way a block is parted next, and into how many blocks in all.
  struct Cut {
    Vec2d axis{};
    double parts = 0.0;
    double other_parts = 0.0;
    double least = 0.0;
    double size_m = 0.0;
    Vec2d middle{};

    Vec2d across() const { return {-axis.y, axis.x}; }
    Vec2d at(double along_m) const {
      return add(middle, scale(axis, along_m - dot(middle, axis)));
    }
  };

  static std::optional<Cut> cut_of(const Block &block, const StreetRank &rank,
                                   Vec2d lengthwise, bool the_other_way = false) {
    const Vec2d crosswise{-lengthwise.y, lengthwise.x};
    const double long_parts = std::round(extent(block, lengthwise) / rank.long_m);
    const double short_parts = std::round(extent(block, crosswise) / rank.short_m);
    const bool across_the_long = (long_parts >= short_parts) != the_other_way;
    if ((across_the_long ? long_parts : short_parts) < 2.0)
      return std::nullopt;
    Cut cut{across_the_long ? lengthwise : crosswise,
            across_the_long ? long_parts : short_parts,
            across_the_long ? short_parts : long_parts};
    cut.least = dot(block.front(), cut.axis);
    for (const Vec2d &corner : block) {
      cut.least = std::min(cut.least, dot(corner, cut.axis));
      cut.middle = add(cut.middle, scale(corner, 1.0 / static_cast<double>(block.size())));
    }
    cut.size_m = extent(block, cut.axis) / cut.parts;
    return cut;
  }

  std::optional<std::pair<Block, Block>>
  halve(const Block &block, const StreetRank &rank, Vec2d lengthwise,
        const std::vector<StreetChoice> &choices) {
    auto halves = halve_at(block, rank, cut_of(block, rank, lengthwise), choices);
    return halves.has_value()
               ? std::move(halves)
               : halve_at(block, rank, cut_of(block, rank, lengthwise, true), choices);
  }

  std::optional<std::pair<Block, Block>>
  halve_at(const Block &block, const StreetRank &rank, const std::optional<Cut> &cut,
           const std::vector<StreetChoice> &choices) {
    if (!cut.has_value())
      return std::nullopt;
    for (int attempt = 0; attempt < kTries; ++attempt) {
      const double at_m =
          cut->least + (std::floor(cut->parts * 0.5) +
                        draws_.either_way(off_centre(rank, attempt))) *
                           cut->size_m;
      const double most_lean = most_lean_rad(rank, attempt);
      const double lean = draws_.either_way(most_lean);
      const Vec2d way = internal::normalize(add(cut->across(), scale(cut->axis, lean)));
      auto hits = cut_through(block, cut->at(at_m), way);
      if (!hits.has_value() || !settle(block, joints_, way, hits->first) ||
          !settle(block, joints_, way, hits->second))
        continue;
      const Vec2d run = subtract(hits->second.at, hits->first.at);
      if (std::abs(dot(run, cut->axis)) >
          (most_lean + kSnapLeanRad) * std::abs(dot(run, cut->across())))
        continue;
      draw(choose(choices), {hits->first.at, hits->second.at});
      return part(block, hits->first, hits->second);
    }
    return std::nullopt;
  }

  // Looks further from the middle the longer nothing fits.
  static double off_centre(const StreetRank &rank, int attempt) {
    const double share = static_cast<double>(attempt) / kTries;
    return std::max(rank.most_off_centre, share * kFurthestOffCentre);
  }

  // A block that lies aslant may have no street square to it.
  static double most_lean_rad(const StreetRank &rank, int attempt) {
    const double share = static_cast<double>(attempt) / kTries;
    return std::max(rank.most_lean_rad, share * share * kFurthestLeanRad);
  }

  static bool is_last_cut(const Block &block, const StreetRank &rank, Vec2d lengthwise) {
    const std::optional<Cut> cut = cut_of(block, rank, lengthwise);
    return !rank.forms.empty() && cut.has_value() && cut->parts == 2.0 &&
           cut->other_parts < 2.0;
  }

  // A bent block is never parted again, so that the others stay convex.
  bool bend(const Block &block, const StreetRank &rank, Vec2d lengthwise,
            StreetForm form, const std::vector<StreetChoice> &choices) {
    if (form == StreetForm::kStraight)
      return false;
    const std::optional<Cut> cut = cut_of(block, rank, lengthwise);
    const StreetChoice &choice = choose(choices);
    for (int attempt = 0; attempt < kTries; ++attempt) {
      const auto lines =
          bent(block, rank, *cut, form, off_centre(rank, attempt));
      if (lines.empty())
        continue;
      for (const Line &line : lines)
        draw(choice, line);
      return true;
    }
    return false;
  }

  // Its ends lie on the sides of the block, but for the far end of a blind one.
  struct Line {
    std::vector<Vec2d> points{};
    bool blind = false;
    // Off a straight line, as a share of its length.
    double near_bow = 0.0;
    double far_bow = 0.0;

    Line(std::initializer_list<Vec2d> along, bool is_blind = false)
        : points(along), blind(is_blind) {}
  };

  std::vector<Line> bent(const Block &block, const StreetRank &rank,
                         const Cut &cut, StreetForm form,
                         double most_off_centre) {
    const Vec2d axis = cut.axis;
    const Vec2d way = scale(cut.across(), draws_.unit() < 0.5 ? 1.0 : -1.0);
    const double hand = draws_.unit() < 0.5 ? 1.0 : -1.0;
    const double middle_m =
        cut.least + (1.0 + draws_.either_way(most_off_centre)) * cut.size_m;
    // Where a line across the block meets the side it runs to.
    const auto side_of = [&](Vec2d from, Vec2d to_there) -> std::optional<Vec2d> {
      auto hits = cut_through(block, from, to_there);
      if (!hits.has_value() || !settle(block, joints_, to_there, hits->second))
        return std::nullopt;
      return hits->second.at;
    };
    const auto across_at = [&](double at_m) -> std::optional<std::pair<Vec2d, Vec2d>> {
      const auto a = side_of(cut.at(at_m), scale(way, -1.0));
      const auto b = side_of(cut.at(at_m), way);
      if (!a.has_value() || !b.has_value())
        return std::nullopt;
      return std::pair{*a, *b};
    };
    const auto along = [&](Vec2d from, Vec2d to) { return dot(subtract(to, from), way); };
    const auto apart = [](Vec2d a, Vec2d b) {
      return magnitude(subtract(a, b)) >= kLeastGapM;
    };

    if (form == StreetForm::kStepped) {
      const double step_m = kLeastGapM + draws_.unit() * 0.25 * cut.size_m;
      const auto near = across_at(middle_m - hand * step_m * 0.5);
      const auto far = across_at(middle_m + hand * step_m * 0.5);
      if (!near.has_value() || !far.has_value())
        return {};
      const Vec2d a = near->first;
      const Vec2d b = far->second;
      const double run_m = along(a, b);
      const Vec2d turn = add(a, scale(way, (0.5 + draws_.either_way(0.2)) * run_m));
      const Vec2d back = subtract(b, scale(way, along(turn, b)));
      if (along(a, turn) < kLeastGapM || along(back, b) < kLeastGapM || !apart(turn, back))
        return {};
      return {{a, turn, back, b}};
    }

    const auto ends = across_at(middle_m);
    if (!ends.has_value())
      return {};
    const auto [a, b] = *ends;
    const double run_m = magnitude(subtract(b, a));
    const Vec2d run = scale(subtract(b, a), 1.0 / run_m);
    switch (form) {
    case StreetForm::kCurved: {
      Line line{a, b};
      line.near_bow = hand * (0.06 + 0.08 * draws_.unit());
      line.far_bow = (draws_.unit() < 0.5 ? 1.0 : -1.0) * (0.06 + 0.08 * draws_.unit());
      return {line};
    }
    case StreetForm::kCrooked: {
      const double off_m = hand * (0.05 + 0.05 * draws_.unit()) * run_m;
      const Vec2d turn = add(add(a, scale(run, (0.5 + draws_.either_way(0.15)) * run_m)),
                             scale(axis, off_m));
      if (!apart(a, turn) || !apart(turn, b))
        return {};
      return {{a, turn, b}};
    }
    case StreetForm::kTurned: {
      const double rest_m = (0.65 + 0.3 * draws_.unit()) * rank.short_m;
      const auto out = side_of(add(a, scale(run, run_m - rest_m)), scale(axis, hand));
      if (!out.has_value())
        return {};
      const Vec2d turn = add(a, scale(way, along(a, *out)));
      if (along(a, turn) < kLeastGapM || !apart(turn, *out))
        return {};
      return {{a, turn, *out}};
    }
    case StreetForm::kLooped: {
      const double before_m = (0.6 + 0.3 * draws_.unit()) * rank.short_m;
      const double rest_m = (0.6 + 0.3 * draws_.unit()) * rank.short_m;
      if (run_m - before_m - rest_m < 2.0 * kLeastGapM)
        return {};
      const auto in = side_of(add(a, scale(run, before_m)), scale(axis, hand));
      const auto out = side_of(add(a, scale(run, run_m - rest_m)), scale(axis, hand));
      if (!in.has_value() || !out.has_value() || along(*in, *out) < 2.0 * kLeastGapM)
        return {};
      const Vec2d turn = add(a, scale(way, along(a, *in)));
      const Vec2d back = add(a, scale(way, along(a, *out)));
      if (!apart(*in, turn) || !apart(back, *out))
        return {};
      return {{*in, turn, back, *out}};
    }
    case StreetForm::kBlind: {
      if (run_m < kMostBlindM + kLeastGapM)
        return {Line({a, add(a, scale(run, run_m - kLeastGapM))}, true)};
      // One from either side, and houses between them.
      const double long_m = std::min(kMostBlindM, 0.5 * (run_m - kLeastGapM));
      const auto other = across_at(middle_m + hand * 0.15 * cut.size_m);
      if (!other.has_value())
        return {};
      return {Line({a, add(a, scale(run, long_m))}, true),
              Line({other->second, subtract(other->second, scale(run, long_m))}, true)};
    }
    default:
      return {};
    }
  }

  template <typename Choice> const Choice &choose(const std::vector<Choice> &choices) {
    double total = 0.0;
    for (const Choice &choice : choices)
      total += choice.weight;
    double left = draws_.unit() * total;
    for (const Choice &choice : choices) {
      left -= choice.weight;
      if (left < 0.0)
        return choice;
    }
    return choices.back();
  }

  // Goes on past the streets at its ends, so as to be seen to cross them.
  void draw(const StreetChoice &choice, const Line &line) {
    std::uint32_t from_node = 0;
    for (std::size_t index = 0; index + 1 < line.points.size(); ++index) {
      const bool last = index + 2 == line.points.size();
      Vec2d from = line.points[index];
      Vec2d to = line.points[index + 1];
      const Vec2d past = scale(internal::normalize(subtract(to, from)), kPastM);
      const std::uint32_t to_node = last ? 0 : ++last_node_;
      if (index == 0) {
        joints_.add(from);
        from = subtract(from, past);
      }
      if (last && !line.blind) {
        joints_.add(to);
        to = add(to, past);
      }
      draw(choice, from, to, from_node, to_node);
      if (line.near_bow != 0.0) {
        const Vec2d run = subtract(to, from);
        const Vec2d aside{-run.y, run.x};
        streets_.back().start_handle = add(scale(run, 1.0 / 3.0), scale(aside, line.near_bow));
        streets_.back().end_handle = add(scale(run, -1.0 / 3.0), scale(aside, line.far_bow));
      }
      from_node = to_node;
    }
  }

  void draw(const StreetChoice &choice, Vec2d start, Vec2d end,
            std::uint32_t start_node, std::uint32_t end_node) {
    streets_.push_back({start, end, {}, {}, start_node, end_node,
                        choice.layout_template, choice.corner_radius_m});
  }

  const StreetPlanRequest &request_;
  Draws draws_;
  Joints joints_{};
  // The corners of the area have the first.
  std::uint32_t last_node_ = 0;
  std::vector<PlannedStreet> streets_{};
};

} // namespace

Result<StreetPlan> PlanStreets(const StreetPlanRequest &request) {
  const auto refuse = [](const char *why) {
    return Result<StreetPlan>::Fail(CommitFailureCategory::kInvalidInput, why);
  };
  const auto is_size = [](double value) { return std::isfinite(value) && value > 0.0; };
  const Block &area = request.outline;
  if (area.size() < 3 || !std::ranges::all_of(area, [](Vec2d at) {
        return std::isfinite(at.x) && std::isfinite(at.y);
      }))
    return refuse("street area has no size");
  double turned_rad = 0.0;
  for (std::size_t at = 0; at < area.size(); ++at) {
    const Vec2d run = subtract(area[(at + 1) % area.size()], area[at]);
    const Vec2d after = subtract(area[(at + 2) % area.size()], area[(at + 1) % area.size()]);
    if (magnitude(run) < 2.0 * kLeastGapM || cross(run, after) <= 0.0)
      return refuse("street area is not convex and counterclockwise, or has too short a side");
    turned_rad += std::atan2(cross(run, after), dot(run, after));
  }
  if (turned_rad > 7.0)
    return refuse("street area crosses itself");
  if (!(request.beyond_m >= 0.0 && std::isfinite(request.beyond_m)))
    return refuse("streets cannot go on past the area by less than nothing");
  if (request.ranks.empty())
    return refuse("street plan has no ranks");
  const auto have_sections = [&is_size](const std::vector<StreetChoice> &choices) {
    return std::ranges::all_of(choices, [&](const StreetChoice &choice) {
      return choice.layout_template != 0 && is_size(choice.weight);
    });
  };
  const auto fault_in = [&](const std::vector<StreetRank> &ranks) -> const char * {
    for (const StreetRank &rank : ranks) {
      if (rank.choices.empty() || !std::isfinite(rank.long_m) ||
          !std::isfinite(rank.short_m) ||
          std::min(rank.long_m, rank.short_m) < 2.0 * kLeastGapM)
        return "street blocks are too small to have junctions of their own";
      if (!have_sections(rank.choices))
        return "street choice has no section or no weight";
      if (!(rank.most_lean_rad >= 0.0 && rank.most_lean_rad < 0.5) ||
          !(rank.most_off_centre >= 0.0 && rank.most_off_centre < 0.5))
        return "streets lean or stand off the middle too far";
      for (const StreetFormChoice &form : rank.forms) {
        if (!is_size(form.weight) || !have_sections(form.choices))
          return "street form has no weight or no section";
      }
    }
    return nullptr;
  };
  if (const char *fault = fault_in(request.ranks))
    return refuse(fault);
  for (const StreetQuarterKind &kind : request.quarters) {
    if (!(std::isfinite(kind.weight) && kind.weight >= 0.0) || kind.ranks.empty())
      return refuse("street quarter has no weight or no ranks");
    if (const char *fault = fault_in(kind.ranks))
      return refuse(fault);
  }
  if (!request.quarters.empty() &&
      std::ranges::all_of(request.quarters, [](const auto &kind) { return kind.weight == 0.0; }))
    return refuse("no street quarter has a weight");
  const Vec2d along = longest_side(area);
  if (std::min(extent(area, along), extent(area, {-along.y, along.x})) <
      request.ranks.back().short_m)
    return refuse("street area is smaller than one block");
  return Result<StreetPlan>::Ok(Planner(request).plan());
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
    const bool curved = street.start_handle.x != 0.0 || street.start_handle.y != 0.0 ||
                        street.end_handle.x != 0.0 || street.end_handle.y != 0.0;
    const Path path = MakePath(
        {curved ? MakeBezier(street.start, add(street.start, street.start_handle),
                             add(street.end, street.end_handle), street.end)
                : MakeLine(street.start, street.end)});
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
      request.intent = curved ? SegmentShapeIntent::kCurve : SegmentShapeIntent::kStraight;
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
