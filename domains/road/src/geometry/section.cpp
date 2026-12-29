#include "section.hpp"

#include "../lookup.hpp"
#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::road::internal {
namespace {

bool equivalent_strip(const RoadLayoutStrip &a, const RoadLayoutStrip &b) {
  return a.id == b.id && a.function == b.function && a.width_m == b.width_m &&
         a.cross_slope == b.cross_slope && a.style_id == b.style_id &&
         a.side_marking == b.side_marking;
}

bool equivalent_lane(const LaneBand &a, const LaneBand &b) {
  return a.id == b.id && a.surface_strip_id == b.surface_strip_id &&
         a.lateral_start_m == b.lateral_start_m &&
         a.lateral_end_m == b.lateral_end_m && a.direction == b.direction;
}

bool equivalent_boundary(const BoundaryProfile &a,
                         const BoundaryProfile &b) {
  return a.boundary_id == b.boundary_id && a.role == b.role &&
         a.marking == b.marking && a.segment_styles == b.segment_styles &&
         a.contour.size() == b.contour.size() &&
         std::equal(a.contour.begin(), a.contour.end(), b.contour.begin(),
                    [](const ProfilePoint &x, const ProfilePoint &y) {
                      return x.lateral_m == y.lateral_m &&
                             x.height_m == y.height_m;
                    });
}

const RoadLayoutStrip *find_strip(const RoadLayoutTemplate &section,
                               RoadLayoutStripId id) {
  const auto found = std::find_if(
      section.strips.begin(), section.strips.end(),
      [id](const RoadLayoutStrip &strip) { return strip.id == id; });
  return found == section.strips.end() ? nullptr : &*found;
}

const LaneBand *find_lane(const RoadLayoutTemplate &section, LaneId id) {
  const auto found = std::find_if(
      section.lane_bands.begin(), section.lane_bands.end(),
      [id](const LaneBand &lane) { return lane.id == id; });
  return found == section.lane_bands.end() ? nullptr : &*found;
}

const BoundaryProfile *find_boundary(const RoadLayoutTemplate &section,
                                     std::uint64_t id) {
  const auto found =
      std::find_if(section.boundaries.begin(), section.boundaries.end(),
                   [id](const BoundaryProfile &boundary) {
                     return boundary.boundary_id == id;
                   });
  return found == section.boundaries.end() ? nullptr : &*found;
}

Result<double> missing_lane_edge(const RoadLayoutTemplate &present,
                                 const RoadLayoutTemplate &missing,
                                 const LaneBand &lane) {
  const RoadLayoutStrip *present_strip =
      find_strip(present, lane.surface_strip_id);
  const RoadLayoutStrip *missing_strip =
      find_strip(missing, lane.surface_strip_id);
  if (present_strip == nullptr) {
    return Result<double>::Fail(CommitFailureCategory::kInternalError,
                                "lane transition strip is missing");
  }
  if (missing_strip == nullptr)
    return Result<double>::Ok(0.0);

  std::optional<double> edge{};
  const auto add_edge = [&edge](double candidate) {
    if (!edge.has_value()) {
      edge = candidate;
      return true;
    }
    return std::abs(*edge - candidate) <= distance_epsilon;
  };
  if (std::abs(lane.lateral_start_m) <= distance_epsilon &&
      !add_edge(0.0)) {
    return Result<double>::Fail(
        CommitFailureCategory::kNotImplemented,
        "lane transition has no unique collapsed edge");
  }
  if (std::abs(lane.lateral_end_m - present_strip->width_m) <=
          distance_epsilon &&
      !add_edge(missing_strip->width_m)) {
    return Result<double>::Fail(
        CommitFailureCategory::kNotImplemented,
        "lane transition has no unique collapsed edge");
  }
  for (const LaneBand &neighbor : present.lane_bands) {
    if (neighbor.id == lane.id ||
        neighbor.surface_strip_id != lane.surface_strip_id)
      continue;
    const LaneBand *mapped = find_lane(missing, neighbor.id);
    if (mapped == nullptr ||
        mapped->surface_strip_id != lane.surface_strip_id)
      continue;
    if (std::abs(lane.lateral_start_m - neighbor.lateral_end_m) <=
            distance_epsilon &&
        !add_edge(mapped->lateral_end_m)) {
      return Result<double>::Fail(
          CommitFailureCategory::kNotImplemented,
          "lane transition has no unique collapsed edge");
    }
    if (std::abs(lane.lateral_end_m - neighbor.lateral_start_m) <=
            distance_epsilon &&
        !add_edge(mapped->lateral_start_m)) {
      return Result<double>::Fail(
          CommitFailureCategory::kNotImplemented,
          "lane transition has no unique collapsed edge");
    }
  }
  if (!edge.has_value()) {
    return Result<double>::Fail(
        CommitFailureCategory::kNotImplemented,
        "lane transition has no mapped edge for lane birth or death");
  }
  return Result<double>::Ok(*edge);
}

Result<RoadLayoutTemplate> interpolate_section(const RoadLayoutTemplate &from,
                                                const RoadLayoutTemplate &to,
                                                double t) {
  const RoadLayoutTemplate &structure =
      to.strips.size() >= from.strips.size() ? to : from;
  RoadLayoutTemplate out{};
  out.id = t < 1.0 ? from.id : to.id;
  out.road_class = t < 1.0 ? from.road_class : to.road_class;
  out.junction_paint = t < 1.0 ? from.junction_paint : to.junction_paint;
  out.alignment_offset_from_left_m =
      from.alignment_offset_from_left_m +
      (to.alignment_offset_from_left_m - from.alignment_offset_from_left_m) * t;
  for (const RoadLayoutStrip &structure_strip : structure.strips) {
    const RoadLayoutStrip *a = find_strip(from, structure_strip.id);
    const RoadLayoutStrip *b = find_strip(to, structure_strip.id);
    RoadLayoutStrip strip = b != nullptr ? *b : *a;
    const double a_width = a != nullptr ? a->width_m : 0.0;
    const double b_width = b != nullptr ? b->width_m : 0.0;
    const double a_slope =
        a != nullptr ? a->cross_slope : (b != nullptr ? b->cross_slope : 0.0);
    const double b_slope = b != nullptr ? b->cross_slope : a_slope;
    strip.width_m = a_width + (b_width - a_width) * t;
    strip.cross_slope = a_slope + (b_slope - a_slope) * t;
    out.strips.push_back(std::move(strip));
  }
  const auto append_lane = [&out](LaneBand lane) -> Result<bool> {
    const RoadLayoutStrip *strip = find_strip(out, lane.surface_strip_id);
    if (strip == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "interpolated lane strip is missing");
    }
    if (lane.lateral_end_m - lane.lateral_start_m <= distance_epsilon)
      return Result<bool>::Ok(true);
    if (lane.lateral_start_m < -distance_epsilon ||
        lane.lateral_end_m > strip->width_m + distance_epsilon) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "interpolated lane allocation exceeds its carriageway strip");
    }
    lane.lateral_start_m = std::max(0.0, lane.lateral_start_m);
    lane.lateral_end_m = std::min(strip->width_m, lane.lateral_end_m);
    out.lane_bands.push_back(lane);
    return Result<bool>::Ok(true);
  };
  for (const LaneBand &source_lane : from.lane_bands) {
    const LaneBand *target_lane = find_lane(to, source_lane.id);
    LaneBand lane = source_lane;
    if (target_lane != nullptr) {
      if (source_lane.surface_strip_id != target_lane->surface_strip_id ||
          source_lane.direction != target_lane->direction) {
        return Result<RoadLayoutTemplate>::Fail(
            CommitFailureCategory::kNotImplemented,
            "continuing lane changes strip or direction across transition");
      }
      lane.lateral_start_m =
          source_lane.lateral_start_m +
          (target_lane->lateral_start_m - source_lane.lateral_start_m) * t;
      lane.lateral_end_m =
          source_lane.lateral_end_m +
          (target_lane->lateral_end_m - source_lane.lateral_end_m) * t;
    } else {
      const Result<double> collapsed = missing_lane_edge(from, to, source_lane);
      if (!collapsed.ok) {
        return Result<RoadLayoutTemplate>::Fail(collapsed.failure_category,
                                                collapsed.error);
      }
      lane.lateral_start_m =
          source_lane.lateral_start_m +
          (collapsed.value - source_lane.lateral_start_m) * t;
      lane.lateral_end_m =
          source_lane.lateral_end_m +
          (collapsed.value - source_lane.lateral_end_m) * t;
    }
    const Result<bool> appended = append_lane(lane);
    if (!appended.ok) {
      return Result<RoadLayoutTemplate>::Fail(appended.failure_category,
                                              appended.error);
    }
  }
  for (const LaneBand &target_lane : to.lane_bands) {
    if (find_lane(from, target_lane.id) != nullptr)
      continue;
    const Result<double> collapsed = missing_lane_edge(to, from, target_lane);
    if (!collapsed.ok) {
      return Result<RoadLayoutTemplate>::Fail(collapsed.failure_category,
                                              collapsed.error);
    }
    LaneBand lane = target_lane;
    lane.lateral_start_m =
        collapsed.value + (target_lane.lateral_start_m - collapsed.value) * t;
    lane.lateral_end_m =
        collapsed.value + (target_lane.lateral_end_m - collapsed.value) * t;
    const Result<bool> appended = append_lane(lane);
    if (!appended.ok) {
      return Result<RoadLayoutTemplate>::Fail(appended.failure_category,
                                              appended.error);
    }
  }
  for (std::size_t left = 0; left < out.lane_bands.size(); ++left) {
    for (std::size_t right = left + 1; right < out.lane_bands.size(); ++right) {
      const LaneBand &a = out.lane_bands[left];
      const LaneBand &b = out.lane_bands[right];
      if (a.surface_strip_id != b.surface_strip_id)
        continue;
      const double overlap =
          std::min(a.lateral_end_m, b.lateral_end_m) -
          std::max(a.lateral_start_m, b.lateral_start_m);
      if (overlap > distance_epsilon) {
        return Result<RoadLayoutTemplate>::Fail(
            CommitFailureCategory::kNotImplemented,
            "interpolated lane allocations overlap");
      }
    }
  }
  for (const BoundaryProfile &structure_boundary : structure.boundaries) {
    const BoundaryProfile *a =
        find_boundary(from, structure_boundary.boundary_id);
    const BoundaryProfile *b =
        find_boundary(to, structure_boundary.boundary_id);
    BoundaryProfile boundary = b != nullptr ? *b : *a;
    // A different point count is a different structure, which the transition
    // rules do not describe, so the section keeps the one it is heading for.
    if (a != nullptr && b != nullptr &&
        a->contour.size() == b->contour.size()) {
      for (std::size_t point = 0; point < boundary.contour.size(); ++point) {
        const ProfilePoint &from_point = a->contour[point];
        const ProfilePoint &to_point = b->contour[point];
        boundary.contour[point].lateral_m =
            from_point.lateral_m +
            (to_point.lateral_m - from_point.lateral_m) * t;
        boundary.contour[point].height_m =
            from_point.height_m +
            (to_point.height_m - from_point.height_m) * t;
      }
    }
    out.boundaries.push_back(std::move(boundary));
  }
  return Result<RoadLayoutTemplate>::Ok(std::move(out));
}

// Merge the marking requests that apply to a boundary into one policy. The
// only sources are the boundary itself and the side policies of the bands
// adjacent in element order; never lateral position or array index.
Result<std::vector<AutoMarkingPolicy>>
merge_boundary_policies(const RoadLayoutTemplate &section) {
  std::vector<AutoMarkingPolicy> merged(section.boundaries.size(),
                                        AutoMarkingPolicy{});
  if (section.strips.empty()) {
    return Result<std::vector<AutoMarkingPolicy>>::Ok(std::move(merged));
  }
  for (std::size_t index = 0; index < section.boundaries.size(); ++index) {
    const BoundaryProfile &boundary = section.boundaries[index];
    AutoMarkingPolicy resolved{};
    bool has_request = false;
    const auto accept = [&](const AutoMarkingPolicy &request) {
      if (!request.enabled) {
        return true;
      }
      if (!has_request) {
        resolved = request;
        has_request = true;
        return true;
      }
      return resolved == request;
    };
    const bool compatible =
        accept(boundary.marking) &&
        accept(index > 0 ? section.strips[index - 1].side_marking.right
                         : AutoMarkingPolicy{}) &&
        accept(index < section.strips.size()
                   ? section.strips[index].side_marking.left
                   : AutoMarkingPolicy{});
    if (!compatible) {
      return Result<std::vector<AutoMarkingPolicy>>::Fail(
          CommitFailureCategory::kNotImplemented,
          "conflicting marking requests on section boundary " +
              std::to_string(boundary.boundary_id));
    }
    merged[index] = resolved;
  }
  return Result<std::vector<AutoMarkingPolicy>>::Ok(std::move(merged));
}

bool structural_profile(const BoundaryProfile &boundary) {
  return boundary.contour.size() > 1;
}

// cos(180 - 110): faces meeting at 110 degrees or less read as an edge.
constexpr double kSharpestSmoothTurn = 0.34202014332566871;

bool sharper_than_smooth(Vec2d before, Vec2d after) {
  const double before_length = std::hypot(before.x, before.y);
  const double after_length = std::hypot(after.x, after.y);
  if (before_length <= distance_epsilon || after_length <= distance_epsilon)
    return false;
  return (before.x * after.x + before.y * after.y) /
             (before_length * after_length) <=
         kSharpestSmoothTurn;
}

// A structure may reach further than the strip beside it is wide, so what it
// covers collapses onto it rather than folding the surface.
void settle_surface_order(std::vector<SectionBoundarySample> &samples,
                          const std::vector<bool> &fixed) {
  for (std::size_t index = samples.size() - 1; index > 0; --index) {
    SectionBoundarySample &earlier = samples[index - 1];
    const SectionBoundarySample &later = samples[index];
    if (fixed[index - 1] || earlier.lateral_m <= later.lateral_m)
      continue;
    earlier.lateral_m = later.lateral_m;
    earlier.height_m = later.height_m;
  }
  for (std::size_t index = 1; index < samples.size(); ++index) {
    SectionBoundarySample &later = samples[index];
    const SectionBoundarySample &earlier = samples[index - 1];
    if (later.lateral_m >= earlier.lateral_m)
      continue;
    later.lateral_m = earlier.lateral_m;
    later.height_m = earlier.height_m;
  }
}

std::vector<SectionBoundarySample>
derive_boundaries(const RoadLayoutTemplate &section,
                 const std::vector<AutoMarkingPolicy> &policies) {
  std::vector<SectionBoundarySample> samples{};
  std::vector<bool> fixed{};
  if (section.strips.empty())
    return samples;
  // `datum` is where the layout says an element sits and only strips move it;
  // `lateral` is where the last surface point went, which a profile pulls away
  // from the datum without the layout widths noticing.
  double datum = -section.alignment_offset_from_left_m;
  double lateral = datum;
  double height = 0.0;
  double carriageway_floor = std::numeric_limits<double>::infinity();
  const auto is_carriageway = [](const RoadLayoutStrip *strip) {
    return strip != nullptr && strip->function == StripFunction::kCarriageway;
  };
  const auto surface_direction = [](const RoadLayoutStrip *strip) {
    return strip == nullptr ? Vec2d{} : Vec2d{1.0, strip->cross_slope};
  };
  for (std::size_t index = 0; index < section.boundaries.size(); ++index) {
    const RoadLayoutStrip *left_strip =
        index == 0 ? nullptr : &section.strips[index - 1];
    const RoadLayoutStrip *right_strip =
        index < section.strips.size() ? &section.strips[index] : nullptr;
    const double strip_start_height = height;
    if (left_strip != nullptr)
      datum += left_strip->width_m;
    const BoundaryProfile &boundary = section.boundaries[index];
    const AutoMarkingPolicy policy =
        index < policies.size() ? policies[index] : boundary.marking;
    const auto with_adjacency = [&](SectionBoundarySample sample) {
      if (left_strip != nullptr) {
        sample.left_strip_id = left_strip->id;
        sample.left_strip_width_m = left_strip->width_m;
      }
      if (right_strip != nullptr) {
        sample.right_strip_id = right_strip->id;
        sample.right_strip_width_m = right_strip->width_m;
      }
      return sample;
    };
    // The cross slope runs as far as the strip's surface reaches, not as far as
    // its declared width.
    const double first_lateral = datum + boundary.contour.front().lateral_m;
    if (left_strip != nullptr)
      height += left_strip->cross_slope * std::max(0.0, first_lateral - lateral);
    lateral = first_lateral;
    if (is_carriageway(left_strip)) {
      carriageway_floor =
          std::min(carriageway_floor, std::min(strip_start_height, height));
    }
    const bool carriageway_on_left = is_carriageway(left_strip);
    const bool carriageway_on_right = is_carriageway(right_strip);
    const double carriageway_side =
        carriageway_on_left == carriageway_on_right
            ? 0.0
            : (carriageway_on_left ? -1.0 : 1.0);
    const std::size_t marked =
        boundary.contour.size() == 1 || carriageway_side < 0.0
            ? 0
            : boundary.contour.size() - 1;
    const double datum_height = height - boundary.contour.front().height_m;
    const std::size_t last = boundary.contour.size() - 1;
    const auto step = [&boundary](std::size_t from, std::size_t to) {
      return Vec2d{boundary.contour[to].lateral_m - boundary.contour[from].lateral_m,
                   boundary.contour[to].height_m - boundary.contour[from].height_m};
    };
    for (std::size_t point = 0; point < boundary.contour.size(); ++point) {
      lateral = datum + boundary.contour[point].lateral_m;
      height = datum_height + boundary.contour[point].height_m;
      SectionBoundarySample sample{boundary.boundary_id, boundary.role, lateral,
                                   height,
                                   point == marked ? policy : AutoMarkingPolicy{}};
      sample.hard_edge = sharper_than_smooth(
          point == 0 ? surface_direction(left_strip) : step(point - 1, point),
          point == last ? surface_direction(right_strip)
                        : step(point, point + 1));
      if (point == marked) sample.carriageway_side = carriageway_side;
      samples.push_back(with_adjacency(sample));
      fixed.push_back(structural_profile(boundary));
    }
  }
  settle_surface_order(samples, fixed);
  for (SectionBoundarySample &sample : samples) {
    sample.marking_lateral_m = sample.lateral_m;
    if (!sample.marking.enabled || sample.carriageway_side == 0.0 ||
        sample.marking.placement == MarkingPlacement::kCenter) {
      continue;
    }
    const double toward = sample.marking.placement == MarkingPlacement::kInside
                              ? sample.carriageway_side
                              : -sample.carriageway_side;
    sample.marking_lateral_m +=
        toward * sample.marking.paint.SpanM() * 0.5;
  }
  if (is_finite(carriageway_floor)) {
    for (SectionBoundarySample &sample : samples) {
      sample.height_m -= carriageway_floor;
    }
  }
  double profile_v_m = 0.0;
  if (!samples.empty())
    samples.front().profile_v_m = 0.0;
  for (std::size_t index = 1; index < samples.size(); ++index) {
    profile_v_m +=
        std::hypot(samples[index].lateral_m - samples[index - 1].lateral_m,
                   samples[index].height_m - samples[index - 1].height_m);
    samples[index].profile_v_m = profile_v_m;
  }
  return samples;
}

std::vector<RenderStyleRef>
derive_surface_styles(const RoadLayoutTemplate &section) {
  std::vector<RenderStyleRef> styles{};
  for (std::size_t index = 0; index < section.boundaries.size(); ++index) {
    for (const SurfaceStyleId &style : section.boundaries[index].segment_styles)
      styles.push_back(RenderStyleFromSurface(style));
    if (index < section.strips.size())
      styles.push_back(RenderStyleFromSurface(section.strips[index].style_id));
  }
  return styles;
}

} // namespace

double layout_width_m(const RoadLayoutTemplate &section) {
  double width = 0.0;
  for (const RoadLayoutStrip &strip : section.strips)
    width += strip.width_m;
  return width;
}

double walkway_width_m(const RoadLayoutTemplate &section, RoadSide side) {
  double width = 0.0;
  for (std::size_t index = 0; index < section.strips.size(); ++index) {
    const RoadLayoutStrip &strip =
        section.strips[side == RoadSide::kRight ? index
                                                : section.strips.size() - 1 - index];
    if (strip.function != StripFunction::kSidewalk)
      break;
    width += strip.width_m;
  }
  return width;
}

double walkway_behind_kerb_m(const RoadLayoutTemplate &section, RoadSide side) {
  std::size_t strips = 0;
  while (strips < section.strips.size() &&
         section.strips[side == RoadSide::kRight ? strips
                                                 : section.strips.size() - 1 - strips]
                 .function == StripFunction::kSidewalk)
    ++strips;
  if (strips == 0)
    return 0.0;
  const BoundaryProfile &kerb =
      section.boundaries[side == RoadSide::kRight ? strips
                                                  : section.boundaries.size() - 1 - strips];
  double top_m = 0.0;
  for (const ProfilePoint &point : kerb.contour)
    top_m = std::max(top_m, side == RoadSide::kRight ? -point.lateral_m : point.lateral_m);
  return std::max(0.0, walkway_width_m(section, side) - top_m);
}

bool equivalent_section_definition(const RoadLayoutTemplate &a,
                                   const RoadLayoutTemplate &b) {
  return a.road_class == b.road_class &&
         a.junction_paint == b.junction_paint &&
         a.alignment_offset_from_left_m == b.alignment_offset_from_left_m &&
         a.strips.size() == b.strips.size() &&
         a.lane_bands.size() == b.lane_bands.size() &&
         a.boundaries.size() == b.boundaries.size() &&
         std::equal(a.strips.begin(), a.strips.end(), b.strips.begin(),
                    equivalent_strip) &&
         std::is_permutation(a.lane_bands.begin(), a.lane_bands.end(),
                             b.lane_bands.begin(), b.lane_bands.end(),
                             equivalent_lane) &&
         std::equal(a.boundaries.begin(), a.boundaries.end(),
                    b.boundaries.begin(), equivalent_boundary);
}

Result<double> lane_template_lateral(const RoadLayoutTemplate &section,
                                     const LaneBand &lane) {
  double lateral = -section.alignment_offset_from_left_m;
  for (const RoadLayoutStrip &strip : section.strips) {
    if (strip.id == lane.surface_strip_id) {
      return Result<double>::Ok(
          lateral + (lane.lateral_start_m + lane.lateral_end_m) * 0.5);
    }
    lateral += strip.width_m;
  }
  return Result<double>::Fail(CommitFailureCategory::kInternalError,
                              "lane allocation strip is missing");
}

Result<RoadLayoutTemplate> template_at(
    const SavedRoadGraph &graph, const RoadSegment &segment,
    double segment_distance_m, double total_m) {
  const RoadLayoutTemplate *base =
      find_template(graph, segment.layout_template);
  if (base == nullptr) {
    return Result<RoadLayoutTemplate>::Fail(
        CommitFailureCategory::kInvalidInput, "road segment section template is missing");
  }
  if (!segment.transition.has_value()) {
    return Result<RoadLayoutTemplate>::Ok(*base);
  }
  const RoadLayoutTransition *transition =
      find_transition(graph, *segment.transition);
  if (transition == nullptr) {
    return Result<RoadLayoutTemplate>::Fail(
        CommitFailureCategory::kInvalidInput, "road segment transition is missing");
  }
  const RoadLayoutTemplate *from =
      find_template(graph, transition->from_template);
  const RoadLayoutTemplate *to =
      find_template(graph, transition->to_template);
  if (from == nullptr || to == nullptr) {
    return Result<RoadLayoutTemplate>::Fail(
        CommitFailureCategory::kInvalidInput, "road transition template is missing");
  }
  const double start = distance_value(transition->start, total_m);
  const double end = distance_value(transition->end, total_m);
  if (start < 0.0 || end > total_m || end - start <= distance_epsilon) {
    return Result<RoadLayoutTemplate>::Fail(
        CommitFailureCategory::kInvalidInput, "road transition distance range is invalid");
  }
  return interpolate_section(
      *from, *to,
      std::clamp((segment_distance_m - start) / (end - start), 0.0, 1.0));
}

Result<SectionEvaluation> section_of(const RoadLayoutTemplate &section) {
  Result<std::vector<AutoMarkingPolicy>> policies =
      merge_boundary_policies(section);
  if (!policies.ok) {
    return Result<SectionEvaluation>::Fail(policies.failure_category, policies.error);
  }
  std::vector<SectionBoundarySample> boundaries =
      derive_boundaries(section, policies.value);
  if (boundaries.empty()) {
    return Result<SectionEvaluation>::Fail(
        CommitFailureCategory::kInternalError, "road section evaluation produced no boundaries");
  }
  return Result<SectionEvaluation>::Ok(SectionEvaluation{
      0, 0.0, section.id, std::move(boundaries), derive_surface_styles(section)});
}

Result<SectionEvaluation> section_at(const SavedRoadGraph &graph,
                                     const RoadSegment &segment,
                                     double segment_distance_m,
                                     double total_m) {
  Result<RoadLayoutTemplate> section =
      template_at(graph, segment, segment_distance_m, total_m);
  if (!section.ok) {
    return Result<SectionEvaluation>::Fail(section.failure_category, section.error);
  }
  Result<SectionEvaluation> evaluated = section_of(section.value);
  if (!evaluated.ok)
    return evaluated;
  std::vector<SectionBoundarySample> &boundaries = evaluated.value.boundaries;
  if (segment.transition.has_value()) {
    const RoadLayoutTransition *transition =
        find_transition(graph, *segment.transition);
    const RoadLayoutTemplate *from =
        transition == nullptr ? nullptr
                              : find_template(graph, transition->from_template);
    if (transition == nullptr || from == nullptr) {
      return Result<SectionEvaluation>::Fail(
          CommitFailureCategory::kInvalidInput, "road transition anchor source is missing");
    }
    const std::vector<SectionBoundarySample> from_boundaries = derive_boundaries(
        *from, std::vector<AutoMarkingPolicy>(from->boundaries.size(),
                                              AutoMarkingPolicy{}));
    double shift = 0.0;
    if (transition->anchor == TransitionAnchor::kLeftEdge) {
      shift = from_boundaries.front().lateral_m - boundaries.front().lateral_m;
    } else if (transition->anchor == TransitionAnchor::kRightEdge) {
      shift = from_boundaries.back().lateral_m - boundaries.back().lateral_m;
    } else if (transition->anchor == TransitionAnchor::kBoundary) {
      // Structural boundaries have two samples. The first sample is the
      // boundary's left edge in section order and is the stable anchor.
      const auto source = std::find_if(
          from_boundaries.begin(), from_boundaries.end(),
          [transition](const SectionBoundarySample &boundary) {
            return boundary.boundary_id == transition->anchor_boundary_id;
          });
      const auto current = std::find_if(
          boundaries.begin(), boundaries.end(),
          [transition](const SectionBoundarySample &boundary) {
            return boundary.boundary_id == transition->anchor_boundary_id;
          });
      if (source == from_boundaries.end() || current == boundaries.end()) {
        return Result<SectionEvaluation>::Fail(
            CommitFailureCategory::kInternalError,
            "road transition anchor boundary sample is missing");
      }
      shift = source->lateral_m - current->lateral_m;
    }
    for (SectionBoundarySample &boundary : boundaries) {
      boundary.lateral_m += shift;
    }
  }
  evaluated.value.segment_id = segment.id;
  evaluated.value.segment_distance_m = segment_distance_m;
  return evaluated;
}

Result<LaneSectionPosition>
lane_position(const RoadLayoutTemplate &section, const LaneBand &lane,
              const SectionEvaluation &evaluation) {
  const auto strip = std::find_if(
      section.strips.begin(), section.strips.end(),
      [&lane](const RoadLayoutStrip &candidate) {
        return candidate.id == lane.surface_strip_id;
      });
  if (strip == section.strips.end()) {
    return Result<LaneSectionPosition>::Fail(
        CommitFailureCategory::kInternalError, "lane allocation strip is missing");
  }
  const SectionBoundarySample *left = nullptr;
  for (const SectionBoundarySample &boundary : evaluation.boundaries) {
    if (boundary.right_strip_id != lane.surface_strip_id)
      continue;
    if (left == nullptr || boundary.lateral_m > left->lateral_m)
      left = &boundary;
  }
  if (left == nullptr) {
    return Result<LaneSectionPosition>::Fail(
        CommitFailureCategory::kInternalError, "lane strip left boundary is missing");
  }
  // Counted from the road's outer end: the samples beside the strip sit where a
  // gutter stops, not where the lane's width starts.
  double lateral = evaluation.boundaries.front().lateral_m +
                   (lane.lateral_start_m + lane.lateral_end_m) * 0.5;
  for (auto before = section.strips.begin(); before != strip; ++before)
    lateral += before->width_m;
  return Result<LaneSectionPosition>::Ok(LaneSectionPosition{
      lateral,
      left->height_m + strip->cross_slope * (lateral - left->lateral_m)});
}

std::optional<paved_span>
find_paved_span(const std::vector<RenderStyleRef> &styles) {
  const RenderStyleRef asphalt =
      RenderStyleFromSurface(builtin_surface_styles::kAsphalt);
  std::optional<paved_span> found{};
  for (std::size_t index = 0; index < styles.size(); ++index) {
    if (styles[index] != asphalt)
      continue;
    if (!found.has_value())
      found = paved_span{index, index};
    found->last = index;
  }
  return found;
}

std::optional<std::size_t>
crown_face(const std::vector<SectionBoundarySample> &boundaries,
           const std::vector<RenderStyleRef> &styles) {
  const std::optional<paved_span> span = find_paved_span(styles);
  if (!span.has_value() || span->first == span->last)
    return std::nullopt;
  // Where an island parts the road the section is the same height either side,
  // whether the island stands there or has been levelled.
  for (std::size_t index = span->first; index <= span->last + 1; ++index) {
    if (boundaries[index].role == BoundaryRole::kMedianEdge)
      return std::nullopt;
  }
  double top_m = -std::numeric_limits<double>::infinity();
  for (std::size_t index = span->first; index <= span->last + 1; ++index)
    top_m = std::max(top_m, boundaries[index].height_m);
  // Not the middle of the road, which moves as lanes come and go.
  std::optional<std::size_t> found{};
  for (std::size_t index = span->first; index <= span->last; ++index) {
    if (boundaries[index].height_m < top_m - 1e-9 ||
        boundaries[index + 1].height_m < top_m - 1e-9 ||
        boundaries[index + 1].lateral_m - boundaries[index].lateral_m < 1e-9)
      continue;
    if (found.has_value())
      return std::nullopt;
    found = index;
  }
  return found;
}

LaneSectionPosition
crown_point(const std::vector<SectionBoundarySample> &boundaries,
            const std::vector<RenderStyleRef> &styles, std::size_t face) {
  const paved_span span =
      find_paved_span(styles).value_or(paved_span{face, face});
  double grade = 0.0;
  for (std::size_t index = span.first; index <= span.last; ++index) {
    const double width =
        boundaries[index + 1].lateral_m - boundaries[index].lateral_m;
    if (styles[index] == styles[span.first] && std::abs(width) > 1e-9)
      grade = std::max(grade, std::abs((boundaries[index + 1].height_m -
                                        boundaries[index].height_m) /
                                       width));
  }
  const double half_width_m =
      (boundaries[face + 1].lateral_m - boundaries[face].lateral_m) * 0.5;
  return {boundaries[face].lateral_m + half_width_m,
          boundaries[face].height_m + grade * half_width_m};
}

} // namespace city::road::internal
