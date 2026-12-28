#include "generation.hpp"

#include "../geometry/alignment.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>

namespace city::road::generation {
namespace {

using internal::distance_epsilon;
using internal::dot;
using internal::flat;

constexpr double kScanStepM = 1.0;
constexpr double kRowStepM = 2.0;
constexpr double kLeastNoseM = 0.5;
constexpr double kSteepestLeaving = 30.0 * std::numbers::pi / 180.0;
// Chosen by eye, like the slant of the stripes.
constexpr double kGoreStripeGapM = 1.0;
constexpr double kGoreStripeSlant = 1.0;
constexpr double kLeastGoreWidthM = 0.3;

using Out = Result<NoseLayout>;

Out refuse(const char *why) {
  return Out::Fail(CommitFailureCategory::kNotImplemented, why);
}

// One road of the three, measured from the node outwards. Laterals stay those
// of the segment, whichever way it was drawn.
struct leg {
  const DerivedSegment *segment = nullptr;
  bool from_start = true;

  [[nodiscard]] double along(double out_m) const {
    return from_start ? out_m : segment->length_m - out_m;
  }
  // Every line of the ramp is looked for at the same distances, and a place on
  // a curve is dear to find.
  [[nodiscard]] const Result<RoadFrame> &at(double out_m) {
    const auto [found, added] = known.try_emplace(out_m);
    if (added)
      found->second = road_frame_at(*segment, along(out_m), RoadLevel{});
    return found->second;
  }

  std::map<double, Result<RoadFrame>> known{};
};

struct foot {
  double out_m = 0.0;
  double lateral_m = 0.0;
};

std::optional<foot> foot_on(leg &road, Vec2d point, double guess_m) {
  double out_m = std::clamp(guess_m, 0.0, road.segment->length_m);
  for (int pass = 0; pass < 24; ++pass) {
    const Result<RoadFrame> &frame = road.at(out_m);
    if (!frame.ok)
      return std::nullopt;
    const Vec2d away = internal::subtract(point, flat(frame.value.position));
    const double ahead =
        dot(away, internal::normalize(flat(frame.value.tangent))) *
        (road.from_start ? 1.0 : -1.0);
    const double next = std::clamp(out_m + ahead, 0.0, road.segment->length_m);
    if (std::abs(next - out_m) <= 1e-9)
      return foot{out_m,
                  dot(away, internal::normalize(flat(frame.value.lateral)))};
    out_m = next;
  }
  return std::nullopt;
}

// The paved part of a section with what stands outside it, away from the other
// road first to last.
struct paved_side {
  double edge_m = 0.0;
  double height_m = 0.0;
  // Of the last paved face, rising with the lateral.
  double slope = 0.0;
  double outside_m = 0.0;
  std::optional<double> line_m{};
};

paved_side side_of(const SectionEvaluation &section, internal::paved_span span,
                   RoadSide side) {
  const auto &at = section.boundaries;
  const bool right = side == RoadSide::kRight;
  const SectionBoundarySample &edge = at[right ? span.first : span.last + 1];
  const SectionBoundarySample &inner = at[right ? span.first + 1 : span.last];
  paved_side found{};
  found.edge_m = edge.lateral_m;
  found.height_m = edge.height_m;
  found.slope =
      (edge.height_m - inner.height_m) / (edge.lateral_m - inner.lateral_m);
  found.outside_m = std::abs((right ? at.front() : at.back()).lateral_m -
                             edge.lateral_m);
  for (std::size_t index = 0; index < at.size(); ++index) {
    const SectionBoundarySample &sample = at[right ? index : at.size() - 1 - index];
    if (sample.carriageway_side == 0.0)
      continue;
    if (sample.marking.enabled)
      found.line_m = sample.marking_lateral_m;
    break;
  }
  return found;
}

// Between a value below zero and one above it, by false position with the
// stuck end halved. Every step costs a walk along the road.
template <typename Value>
std::optional<double> crossing(double below, double above, Value value) {
  auto low = value(below);
  auto high = value(above);
  if (!low.has_value() || !high.has_value())
    return std::nullopt;
  int stuck = 0;
  for (int pass = 0; pass < 60 && *high > 1e-10 && *high - *low > 1e-14;
       ++pass) {
    const double at = above - *high * (above - below) / (*high - *low);
    const auto there = value(at);
    if (!there.has_value())
      return std::nullopt;
    if (*there >= 0.0) {
      above = at;
      high = there;
      if (stuck == 1)
        *low *= 0.5;
      stuck = 1;
    } else {
      if (*there > -1e-10)
        return at;
      below = at;
      low = there;
      if (stuck == -1)
        *high *= 0.5;
      stuck = -1;
    }
  }
  return above;
}

double toward(RoadSide side) { return side == RoadSide::kRight ? -1.0 : 1.0; }

} // namespace

Result<NoseLayout> lay_out_nose(const NoseRoads &roads) {
  leg main{roads.main, roads.main_role == EndpointRole::kStart};
  leg ramp{roads.ramp, roads.ramp_role == EndpointRole::kStart};
  const auto main_span = internal::find_paved_span(roads.main_section.surface_styles);
  const auto ramp_span = internal::find_paved_span(roads.ramp_section.surface_styles);
  if (!main_span.has_value() || !ramp_span.has_value())
    return refuse("a ramp needs a paved road to leave");

  // The side the ramp is on once it has come away.
  double side_sign = 0.0;
  for (double out_m = kScanStepM;
       side_sign == 0.0 && out_m < ramp.segment->length_m; out_m += kScanStepM) {
    const Result<RoadFrame> &frame = ramp.at(out_m);
    if (!frame.ok)
      return Out::Fail(frame.failure_category, frame.error);
    const auto found = foot_on(main, flat(frame.value.position), out_m);
    if (!found.has_value())
      break;
    if (std::abs(found->lateral_m) > 0.05)
      side_sign = found->lateral_m;
  }
  if (side_sign == 0.0)
    return refuse("the ramp never leaves the road it joins");
  NoseLayout nose{};
  nose.main_side = side_sign < 0.0 ? RoadSide::kRight : RoadSide::kLeft;
  const bool same_way = main.from_start == ramp.from_start;
  nose.ramp_outer = same_way == (nose.main_side == RoadSide::kRight)
                        ? RoadSide::kRight
                        : RoadSide::kLeft;
  const RoadSide ramp_inner =
      nose.ramp_outer == RoadSide::kRight ? RoadSide::kLeft : RoadSide::kRight;
  const paved_side main_edge =
      side_of(roads.main_section, *main_span, nose.main_side);
  nose.main_edge_m = main_edge.edge_m;
  const paved_side outer =
      side_of(roads.ramp_section, *ramp_span, nose.ramp_outer);
  const paved_side inner = side_of(roads.ramp_section, *ramp_span, ramp_inner);

  const auto beyond = [&](double ramp_out_m, double ramp_lateral_m,
                          double main_lateral_m) -> std::optional<foot> {
    const Result<RoadFrame> &frame = ramp.at(ramp_out_m);
    if (!frame.ok)
      return std::nullopt;
    auto found = foot_on(
        main, flat(place_on_frame(frame.value, ramp_lateral_m, 0.0)), ramp_out_m);
    if (found.has_value())
      found->lateral_m =
          (found->lateral_m - main_lateral_m) * toward(nose.main_side);
    return found;
  };
  // Where a line of the ramp first gets `clear_m` past a line of the road.
  const auto leaves = [&](double ramp_lateral_m, double main_lateral_m,
                          double clear_m) -> std::optional<double> {
    double before = 0.0;
    for (double out_m = 0.0;; out_m += kScanStepM) {
      const double at = std::min(out_m, ramp.segment->length_m);
      const auto found = beyond(at, ramp_lateral_m, main_lateral_m);
      if (!found.has_value())
        return std::nullopt;
      if (found->lateral_m >= clear_m) {
        if (at <= 0.0)
          return at;
        return crossing(before, at, [&](double middle) -> std::optional<double> {
          const auto there = beyond(middle, ramp_lateral_m, main_lateral_m);
          return there.has_value()
                     ? std::optional<double>{there->lateral_m - clear_m}
                     : std::nullopt;
        });
      }
      if (at >= ramp.segment->length_m)
        return std::nullopt;
      before = at;
    }
  };

  const auto mouth = leaves(outer.edge_m, main_edge.edge_m, 0.0);
  const auto parted = leaves(inner.edge_m, main_edge.edge_m, 0.0);
  const auto tip = leaves(inner.edge_m, main_edge.edge_m,
                          std::max(main_edge.outside_m + inner.outside_m,
                                   kLeastNoseM));
  if (mouth.has_value() && *mouth <= distance_epsilon)
    return refuse("the ramp is wider than the road it joins has room for");
  if (!mouth.has_value() || !parted.has_value() || !tip.has_value())
    return refuse("the ramp ends before it is clear of the road it joins; "
                  "draw it longer or further away");
  const auto end = beyond(*tip, inner.edge_m, main_edge.edge_m);
  if (!end.has_value() || end->out_m >= main.segment->length_m - distance_epsilon)
    return refuse("the road is too short beside the ramp");
  const Result<RoadFrame> ramp_way = ramp.at(*parted);
  const Result<RoadFrame> main_way = main.at(beyond(*parted, inner.edge_m,
                                                    main_edge.edge_m)
                                                 ->out_m);
  if (!ramp_way.ok || !main_way.ok)
    return refuse("the ramp has no direction where it leaves");
  if (std::abs(dot(internal::normalize(flat(ramp_way.value.tangent)),
                   internal::normalize(flat(main_way.value.tangent)))) <
      std::cos(kSteepestLeaving))
    return refuse("a ramp has to leave within 30 degrees of the road; "
                  "draw it closer to the road's direction");

  std::vector<double> stops{*mouth, *parted, *tip};
  const auto outer_line = outer.line_m.has_value() && main_edge.line_m.has_value()
                              ? leaves(*outer.line_m, *main_edge.line_m, 0.0)
                              : std::nullopt;
  const auto inner_line = inner.line_m.has_value() && main_edge.line_m.has_value()
                              ? leaves(*inner.line_m, *main_edge.line_m, 0.0)
                              : std::nullopt;
  const bool lined = outer_line.has_value() && inner_line.has_value();
  for (double out_m = *mouth + kRowStepM; out_m < *tip; out_m += kRowStepM)
    stops.push_back(out_m);
  if (lined)
    stops.insert(stops.end(), {std::clamp(*outer_line, *mouth, *tip),
                               std::clamp(*inner_line, *mouth, *tip)});
  internal::sort_unique_distances(stops);
  for (const double out_m : stops) {
    double from_m = inner.edge_m;
    if (out_m < *parted) {
      const auto clipped = crossing(
          inner.edge_m, outer.edge_m,
          [&](double lateral_m) -> std::optional<double> {
            const auto there = beyond(out_m, lateral_m, main_edge.edge_m);
            return there.has_value() ? std::optional<double>{there->lateral_m}
                                     : std::nullopt;
          });
      if (!clipped.has_value())
        return refuse("the ramp loses the road it joins");
      from_m = out_m <= *mouth ? outer.edge_m : *clipped;
    }
    const auto there = beyond(out_m, from_m, main_edge.edge_m);
    if (!there.has_value())
      return refuse("the ramp loses the road it joins");
    nose.rows.push_back({ramp.along(out_m), main.along(there->out_m), from_m,
                         out_m >= *parted - distance_epsilon});
  }

  // The edge of the road may only have points where the ramp has some too.
  const auto main_at = [&](double ramp_out_m, double lateral_m) {
    if (ramp_out_m <= *mouth)
      return main.along(
          std::min(beyond(ramp_out_m, lateral_m, main_edge.edge_m)->out_m,
                   main.along(nose.rows.front().main_m)));
    const auto row = std::ranges::lower_bound(
        stops, std::min(ramp_out_m, *tip) - distance_epsilon);
    return nose.rows[static_cast<std::size_t>(row - stops.begin())].main_m;
  };
  nose.opening.side = nose.main_side;
  std::tie(nose.opening.from_m, nose.opening.to_m) =
      std::minmax({nose.rows.front().main_m, nose.rows.back().main_m});
  for (const NoseRow &row : nose.rows)
    nose.opening.stations_m.push_back(row.main_m);
  if (lined) {
    const double line_from = main_at(*outer_line, *outer.line_m);
    const double line_to = main_at(*inner_line, *inner.line_m);
    std::tie(nose.opening.unlined_from_m, nose.opening.unlined_to_m) =
        std::minmax({line_from, line_to});
    nose.opening.stations_m.insert(nose.opening.stations_m.end(),
                                   {line_from, line_to});
    nose.lines = {{*outer.line_m, ramp.along(*outer_line), line_from},
                  {*inner.line_m, ramp.along(*inner_line), line_to}};
    nose.main_line_m = *main_edge.line_m;
  }
  internal::sort_unique_distances(nose.opening.stations_m);

  // The ramp lies on the road's surface carried on sideways until its nose.
  const auto height = [&](double ramp_out_m,
                          double lateral_m) -> std::optional<double> {
    const auto there = beyond(ramp_out_m, lateral_m, main_edge.edge_m);
    if (!there.has_value())
      return std::nullopt;
    return roads.node_elevation_m + roads.leaving_grade * there->out_m +
           main_edge.height_m +
           main_edge.slope * there->lateral_m * toward(nose.main_side);
  };
  const auto middle = height(*tip, 0.0);
  const auto left = height(*tip, 1.0);
  const auto right = height(*tip, -1.0);
  const auto back = height(*tip - 0.5, 0.0);
  const auto ahead =
      height(std::min(*tip + 0.5, ramp.segment->length_m), 0.0);
  if (!middle || !left || !right || !back || !ahead)
    return refuse("the ramp loses the road it joins");
  nose.setback_m = *tip;
  nose.main_held_m = end->out_m;
  nose.ramp_elevation_m = *middle - inner.height_m;
  nose.ramp_cross_slope = (*left - *right) * 0.5;
  nose.ramp_grade = (*ahead - *back) /
                    (std::min(*tip + 0.5, ramp.segment->length_m) - *tip + 0.5) *
                    (ramp.from_start ? 1.0 : -1.0);
  return Out::Ok(std::move(nose));
}

Result<NoseGeometry> build_nose(const NoseLayout &nose,
                                const DerivedSegment &main,
                                const DerivedSegment &ramp,
                                const JunctionPaint &paint) {
  using Built = Result<NoseGeometry>;
  const auto missing = [] {
    return Built::Fail(CommitFailureCategory::kInternalError,
                       "road nose has no section at its rows");
  };
  const double gate_m = nose.rows.back().ramp_m;
  const SectionEvaluation *gate = FindSectionAt(ramp, gate_m);
  const Result<RoadFrame> gate_frame = road_frame_at(ramp, gate_m);
  if (gate == nullptr || !gate_frame.ok)
    return missing();
  const auto span = internal::find_paved_span(gate->surface_styles);
  if (!span.has_value())
    return missing();
  const bool outer_right = nose.ramp_outer == RoadSide::kRight;
  const RoadSide inner_side = outer_right ? RoadSide::kLeft : RoadSide::kRight;
  if (std::abs(side_of(*gate, *span, inner_side).edge_m -
               nose.rows.back().from_lateral_m) > distance_epsilon)
    return Built::Fail(CommitFailureCategory::kNotImplemented,
                       "the ramp changes its width beside the road");

  struct column {
    double lateral_m = 0.0;
    double height_m = 0.0;
    bool paved = true;
  };
  std::vector<column> columns{};
  std::vector<RenderStyleRef> styles{};
  const auto crown = internal::crown_face(gate->boundaries, gate->surface_styles);
  const auto add_crown = [&](std::size_t face) {
    if (crown != face)
      return;
    const auto top =
        internal::crown_point(gate->boundaries, gate->surface_styles, face);
    columns.push_back({top.lateral_m, top.height_m});
    styles.push_back(gate->surface_styles[face]);
  };
  if (outer_right) {
    for (std::size_t index = span->last + 2; index-- > 0;) {
      const auto &sample = gate->boundaries[index];
      columns.push_back(
          {sample.lateral_m, sample.height_m, index >= span->first});
      if (index == 0)
        break;
      styles.push_back(gate->surface_styles[index - 1]);
      add_crown(index - 1);
    }
  } else {
    for (std::size_t index = span->first; index < gate->boundaries.size();
         ++index) {
      const auto &sample = gate->boundaries[index];
      columns.push_back(
          {sample.lateral_m, sample.height_m, index <= span->last + 1});
      if (index + 1 == gate->boundaries.size())
        break;
      styles.push_back(gate->surface_styles[index]);
      add_crown(index);
    }
  }
  const double outward = toward(nose.ramp_outer);
  const double inner_height_m = columns.front().height_m;
  const column outer_paved =
      *std::find_if(columns.rbegin(), columns.rend(), std::mem_fn(&column::paved));

  struct row_points {
    Vec3d edge{};
    std::vector<Vec3d> across{};
  };
  std::vector<row_points> rows{};
  const double first_m = nose.rows.front().ramp_m;
  for (const NoseRow &row : nose.rows) {
    const Result<RoadFrame> main_frame = road_frame_at(main, row.main_m);
    const Result<RoadFrame> flat_frame =
        road_frame_at(ramp, row.ramp_m, RoadLevel{});
    const SectionEvaluation *section = FindSectionAt(main, row.main_m);
    if (!main_frame.ok || !flat_frame.ok || section == nullptr)
      return missing();
    const auto main_span = internal::find_paved_span(section->surface_styles);
    if (!main_span.has_value())
      return missing();
    const paved_side edge = side_of(*section, *main_span, nose.main_side);
    if (std::abs(edge.edge_m - nose.main_edge_m) > distance_epsilon)
      return Built::Fail(CommitFailureCategory::kNotImplemented,
                         "the road changes its width beside the ramp");
    row_points points{};
    points.edge = place_on_frame(main_frame.value, edge.edge_m, edge.height_m);
    const Vec2d side = internal::normalize(flat(main_frame.value.lateral));
    const double grown = (row.ramp_m - first_m) / (gate_m - first_m);
    const bool last = &row == &nose.rows.back();
    double paved_z = points.edge.z;
    double paved_height_m = inner_height_m;
    for (const column &at : columns) {
      if (last) {
        points.across.push_back(
            place_on_frame(gate_frame.value, at.lateral_m, at.height_m));
        continue;
      }
      if (at.paved && (at.lateral_m - row.from_lateral_m) * outward <=
                          distance_epsilon &&
          (!row.parted || !(&row)[-1].parted)) {
        points.across.push_back(points.edge);
        continue;
      }
      Vec3d point = place_on_frame(flat_frame.value, at.lateral_m, 0.0);
      if (at.paved) {
        point.z =
            points.edge.z +
            edge.slope *
                dot(internal::subtract(flat(point), flat(points.edge)), side) +
            main_frame.value.tangent.z /
                std::hypot(main_frame.value.tangent.x,
                           main_frame.value.tangent.y) *
                dot(internal::subtract(flat(point), flat(points.edge)),
                    internal::normalize(flat(main_frame.value.tangent))) +
            grown * (at.height_m - inner_height_m);
        paved_z = point.z;
        paved_height_m = at.height_m;
      } else if (rows.empty()) {
        // What stands beside the road is cut off here, square to the road.
        point = place_on_frame(
            main_frame.value,
            edge.edge_m + toward(nose.main_side) *
                              std::abs(at.lateral_m - outer_paved.lateral_m),
            edge.height_m + at.height_m - outer_paved.height_m);
      } else {
        point.z = paved_z + at.height_m - paved_height_m;
      }
      points.across.push_back(point);
    }
    rows.push_back(std::move(points));
  }

  // The road has points of its own along the opening where it bends, and the
  // ramp has to meet each of them.
  std::vector<NoseRow> places{nose.rows.front()};
  std::vector<row_points> met{rows.front()};
  std::vector<double> bends = main.surface_segment_distances_m;
  if (nose.rows.back().main_m < nose.rows.front().main_m)
    std::ranges::reverse(bends);
  for (std::size_t index = 1; index < rows.size(); ++index) {
    const NoseRow &a = nose.rows[index - 1];
    const NoseRow &b = nose.rows[index];
    for (const double main_m : bends) {
      const double t = (main_m - a.main_m) / (b.main_m - a.main_m);
      if (std::abs(main_m - a.main_m) <= distance_epsilon ||
          std::abs(main_m - b.main_m) <= distance_epsilon || !(t > 0.0 && t < 1.0))
        continue;
      const Result<RoadFrame> frame = road_frame_at(main, main_m);
      const SectionEvaluation *section = FindSectionAt(main, main_m);
      const auto paved = section == nullptr
                             ? std::nullopt
                             : internal::find_paved_span(section->surface_styles);
      if (!frame.ok || !paved.has_value())
        return missing();
      const paved_side edge = side_of(*section, *paved, nose.main_side);
      row_points points{};
      points.edge = place_on_frame(frame.value, edge.edge_m, edge.height_m);
      for (std::size_t at = 0; at < columns.size(); ++at) {
        const Vec3d &from = rows[index - 1].across[at];
        const Vec3d &to = rows[index].across[at];
        points.across.push_back(
            from == rows[index - 1].edge && to == rows[index].edge
                ? points.edge
                : Vec3d{std::lerp(from.x, to.x, t), std::lerp(from.y, to.y, t),
                        std::lerp(from.z, to.z, t)});
      }
      met.push_back(std::move(points));
      places.push_back({std::lerp(a.ramp_m, b.ramp_m, t), main_m,
                        std::lerp(a.from_lateral_m, b.from_lateral_m, t),
                        a.parted});
    }
    met.push_back(rows[index]);
    places.push_back(b);
  }
  rows = std::move(met);

  NoseGeometry geometry{};
  for (const row_points &row : rows)
    geometry.seam.push_back(row.edge);
  const bool leaves_forward = nose.rows.back().ramp_m > first_m;
  // Rails run away from the node; the face looks up when the second of them
  // lies to the left of that.
  const SurfaceWinding winding = outer_right == leaves_forward
                                     ? SurfaceWinding::kRightToLeft
                                     : SurfaceWinding::kLeftToRight;
  const auto strip = [&](RenderStyleRef style, auto left, auto right,
                         std::size_t from) {
    ResolvedSurfaceStrip made{};
    made.style = style;
    made.winding = winding;
    for (std::size_t index = from; index < rows.size(); ++index) {
      made.left.push_back(left(rows[index]));
      made.right.push_back(right(rows[index]));
    }
    geometry.surface_strips.push_back(std::move(made));
  };
  for (std::size_t face = 0; face + 1 < columns.size(); ++face) {
    strip(
        styles[face], [face](const row_points &row) { return row.across[face]; },
        [face](const row_points &row) { return row.across[face + 1]; }, 0);
  }
  const auto parted = std::ranges::find(places, true, &NoseRow::parted);
  strip(
      styles.front(), [](const row_points &row) { return row.edge; },
      [](const row_points &row) { return row.across.front(); },
      static_cast<std::size_t>(parted - places.begin()));

  // On the surface of a row, between its own points.
  const auto on_row = [&](std::size_t row, double lateral_m) -> Vec3d {
    for (std::size_t index = 0; index + 1 < columns.size(); ++index) {
      const double from = columns[index].lateral_m;
      const double to = columns[index + 1].lateral_m;
      if ((lateral_m - from) * outward < -distance_epsilon ||
          (to - lateral_m) * outward < -distance_epsilon ||
          std::abs(to - from) <= distance_epsilon)
        continue;
      const Vec3d &a = rows[row].across[index];
      const Vec3d &b = rows[row].across[index + 1];
      const Result<RoadFrame> frame =
          road_frame_at(ramp, places[row].ramp_m, RoadLevel{});
      const Vec2d at = flat(place_on_frame(frame.value, lateral_m, 0.0));
      const double t = (lateral_m - from) / (to - from);
      return {at.x, at.y, a.z + (b.z - a.z) * t};
    }
    return rows[row].across.back();
  };
  const auto main_line_at = [&](double main_m) -> std::optional<Vec3d> {
    const Result<RoadFrame> frame = road_frame_at(main, main_m);
    const SectionEvaluation *section = FindSectionAt(main, main_m);
    const auto paved = section == nullptr
                           ? std::nullopt
                           : internal::find_paved_span(section->surface_styles);
    if (!frame.ok || !paved.has_value())
      return std::nullopt;
    const paved_side edge = side_of(*section, *paved, nose.main_side);
    return place_on_frame(
        frame.value, nose.main_line_m,
        edge.height_m + edge.slope * (nose.main_line_m - edge.edge_m));
  };
  for (const NoseLine &line : nose.lines) {
    ResolvedNoseLine made{};
    for (const SectionBoundarySample &sample : gate->boundaries) {
      if (sample.marking.enabled && sample.marking_lateral_m == line.lateral_m)
        made.boundary_id = sample.boundary_id;
    }
    const auto parting = main_line_at(line.main_from_m);
    if (!parting.has_value())
      return missing();
    made.points.push_back(*parting);
    for (std::size_t row = 0; row < rows.size(); ++row) {
      if ((places[row].ramp_m - line.from_m) * (leaves_forward ? 1.0 : -1.0) >
          distance_epsilon)
        made.points.push_back(on_row(row, line.lateral_m));
    }
    if (made.points.size() >= 2 && made.boundary_id != 0)
      geometry.lines.push_back(std::move(made));
  }
  if (nose.lines.size() == 2) {
    // Slanted bars between the two lines that part here.
    struct pair {
      double along_m = 0.0;
      Vec3d main{};
      Vec3d ramp{};
    };
    std::vector<pair> sides{};
    for (std::size_t row = 0; row < rows.size(); ++row) {
      if ((places[row].ramp_m - nose.lines[1].from_m) *
              (leaves_forward ? 1.0 : -1.0) <
          -distance_epsilon)
        continue;
      const auto on_main = main_line_at(places[row].main_m);
      if (!on_main.has_value())
        return missing();
      pair at{};
      at.main = *on_main;
      at.ramp = on_row(row, nose.lines[1].lateral_m);
      at.along_m = sides.empty()
                       ? 0.0
                       : sides.back().along_m +
                             internal::distance(flat(at.main),
                                                flat(sides.back().main));
      sides.push_back(at);
    }
    const auto at = [&sides](double along_m, bool on_main) {
      std::size_t index = 1;
      while (index + 1 < sides.size() && sides[index].along_m < along_m)
        ++index;
      const pair &a = sides[index - 1];
      const pair &b = sides[index];
      const double t = std::clamp(
          (along_m - a.along_m) / std::max(b.along_m - a.along_m, 1e-9), 0.0,
          1.0);
      const Vec3d &from = on_main ? a.main : a.ramp;
      const Vec3d &to = on_main ? b.main : b.ramp;
      return Vec3d{from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t,
                   from.z + (to.z - from.z) * t};
    };
    const double step_m = paint.stripe_width_m + kGoreStripeGapM;
    const double length_m = sides.size() < 2 ? 0.0 : sides.back().along_m;
    for (double from_m = 0.0; from_m + paint.stripe_width_m <= length_m;
         from_m += step_m) {
      const double width_m = internal::distance(flat(at(from_m, true)),
                                                flat(at(from_m, false)));
      const double far_m = from_m + width_m * kGoreStripeSlant;
      if (width_m < kLeastGoreWidthM || far_m + paint.stripe_width_m > length_m)
        continue;
      std::vector<Vec3d> bar{at(from_m, true),
                             at(from_m + paint.stripe_width_m, true),
                             at(far_m + paint.stripe_width_m, false),
                             at(far_m, false)};
      if (internal::cross(internal::subtract(flat(bar[1]), flat(bar[0])),
                          internal::subtract(flat(bar[2]), flat(bar[0]))) < 0.0)
        std::ranges::reverse(bar);
      geometry.bars.push_back(std::move(bar));
    }
  }
  return Built::Ok(std::move(geometry));
}

} // namespace city::road::generation
