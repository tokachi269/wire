#include "generation.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

#include <algorithm>
#include <cmath>

namespace city::road::generation {
namespace {

using internal::find_node;
using internal::find_template;
using internal::find_transition;
using internal::normalize;
using internal::sort_unique_distances;
using internal::distance_epsilon;
using internal::subtract;
using internal::surface_sample_step_m;

double distance_value(DistanceRef ref, double total_m) {
  if (ref.kind == DistanceRefKind::kFromEnd)
    return total_m - ref.value;
  if (ref.kind == DistanceRefKind::kRatio)
    return total_m * ref.value;
  return ref.value;
}

void append_if_in_range(std::vector<double> &distances,
                        double segment_distance_m,
                        double total_m) {
  if (segment_distance_m >= -distance_epsilon &&
      segment_distance_m <= total_m + distance_epsilon) {
    distances.push_back(std::clamp(segment_distance_m, 0.0, total_m));
  }
}

// Distances that carry meaning: endpoints, span boundaries, transition limits
// and the distances manual markings need.
Result<bool> append_semantic_distances(const SavedRoadGraph &graph,
                                      const RoadSegment &segment,
                                      DerivedSegment &derived) {
  const double length = derived.length_m;
  derived.semantic_segment_distances_m = {0.0, length};

  double span_boundary = 0.0;
  for (std::size_t index = 0; index + 1 < derived.alignment.spans.size();
       ++index) {
    const Result<double> span_length =
        PathLength(MakePath({derived.alignment.spans[index]}));
    if (!span_length.ok) {
      return Result<bool>::Fail(span_length.failure_category, span_length.error);
    }
    span_boundary += span_length.value;
    derived.semantic_segment_distances_m.push_back(span_boundary);
  }

  if (segment.transition.has_value()) {
    const RoadLayoutTransition *transition =
        find_transition(graph, *segment.transition);
    if (transition == nullptr) {
      return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                                "road segment transition is missing");
    }
    append_if_in_range(derived.semantic_segment_distances_m,
                       distance_value(transition->start, length), length);
    append_if_in_range(derived.semantic_segment_distances_m,
                       distance_value(transition->end, length), length);
  }

  for (const ManualLineMarking *marking : graph.manual_lines.referring(segment.id)) {
    const std::vector<Vec2d> points = FlattenPath(marking->path);
    constexpr double half_width = 0.05;
    for (std::size_t index = 0; index < points.size(); ++index) {
      const Vec2d point = points[index];
      append_if_in_range(derived.semantic_segment_distances_m, point.x, length);
      Vec2d direction = index + 1 < points.size()
                            ? subtract(points[index + 1], points[index])
                            : subtract(points[index], points[index - 1]);
      direction = normalize(direction);
      const Vec2d normal{-direction.y, direction.x};
      append_if_in_range(derived.semantic_segment_distances_m,
                         point.x - normal.x * half_width, length);
      append_if_in_range(derived.semantic_segment_distances_m,
                         point.x + normal.x * half_width, length);
    }
  }
  for (const ManualAreaMarking *marking : graph.manual_areas.referring(segment.id)) {
    for (const Vec2d corner : area_corners(*marking))
      append_if_in_range(derived.semantic_segment_distances_m, corner.x, length);
  }
  return Result<bool>::Ok(true);
}

struct Stretch {
  double from_m = 0.0;
  double to_m = 0.0;
};

// Where a straight line between two samples would leave the road, in order and
// apart.
Result<std::vector<Stretch>> find_bends(const SavedRoadGraph &graph,
                                        const RoadSegment &segment,
                                        const DerivedSegment &derived) {
  using Out = Result<std::vector<Stretch>>;
  std::vector<Stretch> bends{};
  const auto add = [&](double from_m, double to_m) {
    from_m = std::max(from_m, derived.surface_start_m);
    to_m = std::min(to_m, derived.surface_end_m);
    if (to_m - from_m > distance_epsilon)
      bends.push_back({from_m, to_m});
  };
  double at_m = 0.0;
  for (const BezierSpan &span : derived.alignment.spans) {
    const Result<double> length = PathLength(MakePath({span}));
    if (!length.ok)
      return Out::Fail(length.failure_category, length.error);
    if (!IsLinearSpan(span))
      add(at_m, at_m + length.value);
    at_m += length.value;
  }
  const std::vector<GradePiece> &pieces = derived.vertical.pieces;
  for (std::size_t index = 0; index < pieces.size(); ++index) {
    if (pieces[index].grade_rate != 0.0)
      add(pieces[index].start_m, index + 1 < pieces.size()
                                     ? pieces[index + 1].start_m
                                     : derived.length_m);
  }
  const RollEasing &start = derived.vertical.start_roll;
  const RollEasing &end = derived.vertical.end_roll;
  if (start.cross_slope != 0.0)
    add(start.gate_m, start.gate_m + start.length_m);
  if (end.cross_slope != 0.0)
    add(end.gate_m - end.length_m, end.gate_m);
  if (segment.transition.has_value()) {
    const RoadLayoutTransition *transition =
        find_transition(graph, *segment.transition);
    if (transition == nullptr)
      return Out::Fail(CommitFailureCategory::kInvalidInput,
                       "road segment transition is missing");
    add(distance_value(transition->start, derived.length_m),
        distance_value(transition->end, derived.length_m));
  }
  std::ranges::sort(bends, {}, &Stretch::from_m);
  std::vector<Stretch> apart{};
  for (const Stretch &bend : bends) {
    if (!apart.empty() && bend.from_m <= apart.back().to_m + distance_epsilon)
      apart.back().to_m = std::max(apart.back().to_m, bend.to_m);
    else
      apart.push_back(bend);
  }
  return Out::Ok(std::move(apart));
}

} // namespace

// A strip that appears or disappears across a transition must say how. The
// rules travel with the saved transition, so generation is where they are read:
// a lane tapers, a median gets an end cap, and nothing changes silently.
Result<bool> validate_transition_strip_actions(const SavedRoadGraph &graph,
                                               const RoadSegment &segment) {
  const auto has_strip = [](const RoadLayoutTemplate &section,
                            RoadLayoutStripId id) {
    return std::any_of(section.strips.begin(), section.strips.end(),
                       [id](const RoadLayoutStrip &strip) {
                         return strip.id == id;
                       });
  };
  if (!segment.transition.has_value())
    return Result<bool>::Ok(true);
  const RoadLayoutTransition *transition =
      find_transition(graph, *segment.transition);
  if (transition == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road segment transition is missing");
  }
  const RoadLayoutTemplate *from =
      find_template(graph, transition->from_template);
  const RoadLayoutTemplate *to =
      find_template(graph, transition->to_template);
  if (from == nullptr || to == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "road transition template is missing");
  }
  if (transition->rules.empty()) {
    return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                              "section transition must define element actions");
  }
  const auto action_for =
      [transition](RoadLayoutStripId id) -> std::optional<TransitionAction> {
    const auto rule = std::find_if(
        transition->rules.begin(), transition->rules.end(),
        [id](const RoadLayoutTransitionRule &item) { return item.strip_id == id; });
    return rule == transition->rules.end()
               ? std::nullopt
               : std::optional<TransitionAction>{rule->action};
  };
  for (const RoadLayoutTransitionRule &rule : transition->rules) {
    if (rule.action == TransitionAction::kUnsupported) {
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          "section transition contains unsupported element action");
    }
  }
  for (const RoadLayoutStrip &strip : to->strips) {
    if (!has_strip(*from, strip.id) &&
        action_for(strip.id) != TransitionAction::kTaperIn) {
      return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                "appearing section strip requires TaperIn");
    }
  }
  for (const RoadLayoutStrip &strip : from->strips) {
    if (has_strip(*to, strip.id))
      continue;
    const TransitionAction required =
        strip.function == StripFunction::kMedian ? TransitionAction::kEndCap
                                                 : TransitionAction::kTaperOut;
    if (action_for(strip.id) != required) {
      return Result<bool>::Fail(CommitFailureCategory::kNotImplemented,
                                strip.function == StripFunction::kMedian
                                    ? "disappearing median requires EndCap"
                                    : "disappearing section strip requires TaperOut");
    }
  }
  return Result<bool>::Ok(true);
}

NodeIncidence derive_node_incidence(const SavedRoadGraph &graph,
                                    RoadNodeId node_id) {
  NodeIncidence item{node_id, {}};
  for (const RoadSegment *segment : graph.segments.referring(node_id)) {
    item.endpoints.push_back(NodeEndpoint{
        segment->id, segment->node_a == node_id ? EndpointRole::kStart
                                                : EndpointRole::kEnd});
  }
  return item;
}

Result<DerivedSegment> derive_segment_shape(const SavedRoadGraph &graph,
                                            const RoadSegment &segment) {
  using Out = Result<DerivedSegment>;
  const RoadNode *node_a = find_node(graph, segment.node_a);
  const RoadNode *node_b = find_node(graph, segment.node_b);
  if (node_a == nullptr || node_b == nullptr) {
    return Out::Fail(CommitFailureCategory::kInvalidInput,
                     "road segment endpoint node is missing");
  }
  Result<Path> alignment = DeriveCanonicalAlignment(
      node_a->position, node_b->position, segment.shape);
  if (!alignment.ok) {
    return Out::Fail(alignment.failure_category, alignment.error);
  }
  const Result<double> length = PathLength(alignment.value);
  if (!length.ok) {
    return Out::Fail(length.failure_category, length.error);
  }
  DerivedSegment derived{};
  derived.id = segment.id;
  derived.alignment = std::move(alignment.value);
  derived.length_m = length.value;
  derived.start_elevation_m = node_a->elevation_m;
  derived.end_elevation_m = node_b->elevation_m;
  for (const GradeBreak &at : segment.grade_breaks)
    derived.grade_points.push_back({at.along * length.value, at.elevation_m});
  derived.surface_start_m = 0.0;
  derived.surface_end_m = length.value;
  return Out::Ok(std::move(derived));
}

Result<DerivedSegment>
derive_segment_sections(const SavedRoadGraph &graph,
                        const DerivedSegment &shape,
                        const std::vector<ResolvedApproach> &approaches) {
  using Out = Result<DerivedSegment>;
  DerivedSegment derived = shape;
  const RoadSegment *segment = internal::find_segment(graph, derived.id);
  if (segment == nullptr) {
    return Out::Fail(CommitFailureCategory::kInternalError,
                     "road segment source is missing");
  }
  const Result<bool> semantic =
      append_semantic_distances(graph, *segment, derived);
  if (!semantic.ok)
    return Out::Fail(semantic.failure_category, semantic.error);

  const ResolvedApproach *start_approach = nullptr;
  const ResolvedApproach *end_approach = nullptr;
  double surface_start = 0.0;
  double surface_end = derived.length_m;
  std::vector<double> mark_distances{};
  for (const ResolvedApproach &approach : approaches) {
    if (approach.key.endpoint_role == EndpointRole::kStart) {
      surface_start = std::max(surface_start, approach.gate_segment_distance_m);
      start_approach = &approach;
    } else {
      surface_end = std::min(surface_end, approach.gate_segment_distance_m);
      end_approach = &approach;
    }
    if (approach.stop_line_distance_m.has_value())
      mark_distances.push_back(*approach.stop_line_distance_m);
    if (approach.crosswalk_distance_m.has_value()) {
      mark_distances.push_back(*approach.crosswalk_distance_m -
                               approach.crosswalk_half_length_m);
      mark_distances.push_back(*approach.crosswalk_distance_m +
                               approach.crosswalk_half_length_m);
    }
  }
  if (surface_end < surface_start - distance_epsilon) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "road segment connection gates overlap");
  }
  const RoadLayoutTemplate *section =
      find_template(graph, segment->layout_template);
  derived.vertical = derive_vertical_profile(
      derived, section == nullptr ? RoadClass::kUnspecified : section->road_class,
      start_approach, end_approach);
  derived.surface_start_m = surface_start;
  derived.surface_end_m = surface_end;
  derived.semantic_segment_distances_m.push_back(surface_start);
  derived.semantic_segment_distances_m.push_back(surface_end);
  sort_unique_distances(derived.semantic_segment_distances_m);

  derived.surface_segment_distances_m.clear();
  for (const double distance : derived.semantic_segment_distances_m) {
    if (distance >= surface_start - distance_epsilon &&
        distance <= surface_end + distance_epsilon) {
      derived.surface_segment_distances_m.push_back(distance);
    }
  }
  const Result<std::vector<Stretch>> bends =
      find_bends(graph, *segment, derived);
  if (!bends.ok)
    return Out::Fail(bends.failure_category, bends.error);
  for (const Stretch &bend : bends.value) {
    const double length = bend.to_m - bend.from_m;
    const int intervals =
        static_cast<int>(std::ceil(length / surface_sample_step_m));
    for (int i = 0; i <= intervals; ++i) {
      derived.surface_segment_distances_m.push_back(
          bend.from_m + length * static_cast<double>(i) / intervals);
    }
  }
  // Two grades can also meet without a curve between them.
  for (const GradePiece &piece : derived.vertical.pieces) {
    if (piece.start_m > surface_start && piece.start_m < surface_end)
      derived.surface_segment_distances_m.push_back(piece.start_m);
  }
  derived.surface_segment_distances_m.insert(
      derived.surface_segment_distances_m.end(), mark_distances.begin(),
      mark_distances.end());
  sort_unique_distances(derived.surface_segment_distances_m);

  std::vector<double> distances = derived.semantic_segment_distances_m;
  distances.insert(distances.end(), derived.surface_segment_distances_m.begin(),
                   derived.surface_segment_distances_m.end());
  sort_unique_distances(distances);
  derived.sections.clear();
  derived.sections.reserve(distances.size());
  for (const double distance : distances) {
    Result<SectionEvaluation> evaluated =
        internal::section_at(graph, *segment, distance, derived.length_m);
    if (!evaluated.ok) {
      return Out::Fail(evaluated.failure_category, evaluated.error);
    }
    derived.sections.push_back(std::move(evaluated.value));
  }
  return Out::Ok(std::move(derived));
}

bool carries_section_anchor(const SavedRoadGraph &graph,
                            const RoadCorridor &corridor) {
  return !graph.transitions.empty() &&
         std::any_of(corridor.segments.begin(), corridor.segments.end(),
                     [&graph](const DirectedSegmentRef &ref) {
                       const RoadSegment *segment =
                           internal::find_segment(graph, ref.segment_id);
                       const RoadLayoutTransition *transition =
                           segment == nullptr ||
                                   !segment->transition.has_value()
                               ? nullptr
                               : find_transition(graph, *segment->transition);
                       return transition != nullptr &&
                              transition->anchor != TransitionAnchor::kCenter;
                     });
}

// A boundary-anchored section transition changes the section's lateral
// origin for the remainder of its corridor. Carry that resolved origin
// across semantic segment splits so a completed lane addition does not
// recenter lanes that existed before the transition.
Result<bool> carry_section_anchor(
    const SavedRoadGraph &graph, const RoadCorridor &corridor,
    const std::unordered_map<RoadSegmentId, DerivedSegment *> &segments) {
  const SectionEvaluation *previous_exit = nullptr;
  std::optional<TransitionAnchor> carried_anchor{};
  BoundaryId carried_boundary_id = 0;
  for (const DirectedSegmentRef &ref : corridor.segments) {
    const auto found = segments.find(ref.segment_id);
    DerivedSegment *derived_it =
        found == segments.end() ? nullptr : found->second;
    const RoadSegment *source = internal::find_segment(graph, ref.segment_id);
    if (derived_it == nullptr || source == nullptr ||
        derived_it->sections.empty()) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "road corridor section continuity source is missing");
    }
    if (source->transition.has_value()) {
      const RoadLayoutTransition *transition =
          find_transition(graph, *source->transition);
      if (transition == nullptr) {
        return Result<bool>::Fail(
            CommitFailureCategory::kInternalError,
            "road corridor section transition is missing");
      }
      if (transition->anchor == TransitionAnchor::kBoundary ||
          transition->anchor == TransitionAnchor::kLeftEdge ||
          transition->anchor == TransitionAnchor::kRightEdge) {
        carried_anchor = transition->anchor;
        carried_boundary_id = transition->anchor_boundary_id;
      }
    }
    SectionEvaluation &entry = ref.reversed ? derived_it->sections.back()
                                            : derived_it->sections.front();
    if (previous_exit != nullptr && carried_anchor.has_value()) {
      const auto anchor_lateral =
          [carried_anchor, carried_boundary_id](
              const SectionEvaluation &section) -> std::optional<double> {
        if (*carried_anchor == TransitionAnchor::kLeftEdge)
          return section.boundaries.front().lateral_m;
        if (*carried_anchor == TransitionAnchor::kRightEdge)
          return section.boundaries.back().lateral_m;
        const auto boundary = std::find_if(
            section.boundaries.begin(), section.boundaries.end(),
            [carried_boundary_id](const SectionBoundarySample &item) {
              return item.boundary_id == carried_boundary_id;
            });
        return boundary == section.boundaries.end()
                   ? std::nullopt
                   : std::optional<double>{boundary->lateral_m};
      };
      const std::optional<double> previous_lateral =
          anchor_lateral(*previous_exit);
      const std::optional<double> current_lateral = anchor_lateral(entry);
      if (!previous_lateral.has_value() || !current_lateral.has_value()) {
        return Result<bool>::Fail(
            CommitFailureCategory::kInternalError,
            "road corridor carried section anchor is missing");
      }
      const double shift = *previous_lateral - *current_lateral;
      for (SectionEvaluation &section : derived_it->sections) {
        for (SectionBoundarySample &boundary : section.boundaries) {
          boundary.lateral_m += shift;
        }
      }
    }
    previous_exit = ref.reversed ? &derived_it->sections.front()
                                 : &derived_it->sections.back();
  }
  return Result<bool>::Ok(true);
}

Result<std::vector<DerivedSegmentLanePath>>
derive_segment_lane_paths(const SavedRoadGraph &graph,
                          const DerivedSegment &segment) {
  using Out = Result<std::vector<DerivedSegmentLanePath>>;
  std::vector<DerivedSegmentLanePath> paths{};
  const RoadSegment *source = internal::find_segment(graph, segment.id);
  if (source == nullptr) {
    return Out::Fail(CommitFailureCategory::kInternalError,
                     "lane inspection source segment is missing");
  }
    for (const SectionEvaluation &evaluation : segment.sections) {
      Result<RoadLayoutTemplate> section = internal::template_at(
          graph, *source, evaluation.segment_distance_m, segment.length_m);
      if (!section.ok) {
        return Out::Fail(section.failure_category, section.error);
      }
      const Result<RoadFrame> frame =
          road_frame_at(segment, evaluation.segment_distance_m);
      if (!frame.ok) {
        return Out::Fail(frame.failure_category, frame.error);
      }
      for (const LaneBand &lane : section.value.lane_bands) {
        const Result<internal::LaneSectionPosition> position =
            internal::lane_position(section.value, lane, evaluation);
        if (!position.ok) {
          return Out::Fail(position.failure_category, position.error);
        }
        auto found =
            std::find_if(paths.begin(), paths.end(), [&lane](const auto &path) {
              return path.lane_id == lane.id;
            });
        if (found == paths.end()) {
          paths.push_back(DerivedSegmentLanePath{
              segment.id, lane.id, lane.direction,
              section.value.id, section.value.id,
              evaluation.segment_distance_m, evaluation.segment_distance_m,
              {}});
          found = paths.end() - 1;
        }
        found->end_segment_distance_m = evaluation.segment_distance_m;
        found->end_template_id = section.value.id;
        found->points.push_back(place_on_frame(
            frame.value, position.value.lateral_m, position.value.height_m));
      }
    }
  return Out::Ok(std::move(paths));
}

} // namespace city::road::generation
