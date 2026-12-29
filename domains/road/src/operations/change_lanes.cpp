#include "city/road/road.hpp"

#include "../geometry/geometry.hpp"
#include "../geometry/section.hpp"
#include "../lookup.hpp"
#include "operation_plan.hpp"
#include "../geometry/alignment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <tuple>

// Adding a lane and ending one. Core resolves the outer lane and the boundary
// it keeps fixed, derives the changed cross section, and writes the section
// transition. Junction movement topology is explicit saved data; neither
// operation infers a turn destination from approach order.
namespace city::road {
namespace {

using internal::distance;
using internal::find_segment;
using internal::find_template;
using internal::is_finite;
using internal::distance_epsilon;

[[nodiscard]] EndpointRole endpoint_role_at(const RoadSegment& segment,
                                            RoadNodeId node_id) {
  return segment.node_a == node_id ? EndpointRole::kStart
                                   : EndpointRole::kEnd;
}

[[nodiscard]] bool lane_exits(const LaneBand& lane, EndpointRole role) {
  return (lane.direction == LaneTravelDirection::kAlongSegment &&
          role == EndpointRole::kEnd) ||
         (lane.direction == LaneTravelDirection::kAgainstSegment &&
          role == EndpointRole::kStart);
}

[[nodiscard]] bool lane_enters(const LaneBand& lane, EndpointRole role) {
  return (lane.direction == LaneTravelDirection::kAlongSegment &&
          role == EndpointRole::kStart) ||
         (lane.direction == LaneTravelDirection::kAgainstSegment &&
          role == EndpointRole::kEnd);
}

struct OrderedLaneEndpoint {
  LaneEndpointKey key{};
  double lateral_m = 0.0;
};

[[nodiscard]] Result<std::vector<OrderedLaneEndpoint>> ordered_lane_endpoints(
    const RoadLayoutTemplate& section, RoadSegmentId segment_id,
    EndpointRole role, bool exits) {
  std::vector<OrderedLaneEndpoint> result{};
  const double endpoint_sign = role == EndpointRole::kStart ? 1.0 : -1.0;
  for (const LaneBand& lane : section.lane_bands) {
    if ((exits && !lane_exits(lane, role)) ||
        (!exits && !lane_enters(lane, role))) {
      continue;
    }
    const Result<double> lateral =
        internal::lane_template_lateral(section, lane);
    if (!lateral.ok) {
      return Result<std::vector<OrderedLaneEndpoint>>::Fail(
          lateral.failure_category, lateral.error);
    }
    result.push_back({LaneEndpointKey{segment_id, lane.id, role},
                      lateral.value * endpoint_sign});
  }
  std::sort(result.begin(), result.end(),
            [](const OrderedLaneEndpoint& a, const OrderedLaneEndpoint& b) {
              return std::tie(a.lateral_m, a.key.lane_id) <
                     std::tie(b.lateral_m, b.key.lane_id);
            });
  return Result<std::vector<OrderedLaneEndpoint>>::Ok(std::move(result));
}

struct OrderedBoundaryEndpoint {
  BoundaryEndpointKey key{};
  BoundaryRole role = BoundaryRole::kCurb;
  double lateral_order = 0.0;
};

[[nodiscard]] std::vector<OrderedBoundaryEndpoint> ordered_boundary_endpoints(
    const RoadLayoutTemplate& section, RoadSegmentId segment_id,
    EndpointRole role) {
  std::vector<OrderedBoundaryEndpoint> result{};
  const double endpoint_sign = role == EndpointRole::kStart ? 1.0 : -1.0;
  for (std::size_t index = 0; index < section.boundaries.size(); ++index) {
    const BoundaryProfile& boundary = section.boundaries[index];
    result.push_back({BoundaryEndpointKey{segment_id, boundary.boundary_id, role},
                      boundary.role,
                      static_cast<double>(index) * endpoint_sign});
  }
  std::sort(result.begin(), result.end(),
            [](const OrderedBoundaryEndpoint& a,
               const OrderedBoundaryEndpoint& b) {
              return std::tie(a.lateral_order, a.key.boundary_id) <
                     std::tie(b.lateral_order, b.key.boundary_id);
            });
  return result;
}

[[nodiscard]] Result<bool> plan_same_identity_degree_two_topology(
    const SavedRoadGraph& graph, RoadSegmentId source_segment_id,
    EndpointRole source_role, LaneId terminating_lane_id,
    BoundaryId terminating_boundary_id, std::uint64_t& next_id,
    operations::OperationPlan& plan) {
  const RoadSegment* source_segment =
      internal::find_segment(graph, source_segment_id);
  const RoadLayoutTemplate* source_section =
      source_segment == nullptr
          ? nullptr
          : internal::find_endpoint_template(graph, *source_segment,
                                             source_role);
  if (source_segment == nullptr || source_section == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "lane continuation source is missing");
  }
  const RoadNodeId node_id = source_role == EndpointRole::kStart
                                 ? source_segment->node_a
                                 : source_segment->node_b;
  const RoadSegment* target_segment = nullptr;
  EndpointRole target_role = EndpointRole::kStart;
  for (const RoadSegment* segment : graph.segments.referring(node_id)) {
    if (segment->id == source_segment_id) continue;
    if (target_segment != nullptr) return Result<bool>::Ok(true);
    target_segment = segment;
    target_role = endpoint_role_at(*segment, node_id);
  }
  if (target_segment == nullptr) return Result<bool>::Ok(true);
  const RoadLayoutTemplate* target_section =
      internal::find_endpoint_template(graph, *target_segment, target_role);
  if (target_section == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                              "lane continuation target is missing");
  }
  const auto source_lanes =
      ordered_lane_endpoints(*source_section, source_segment_id, source_role,
                             true);
  const auto target_lanes =
      ordered_lane_endpoints(*target_section, target_segment->id, target_role,
                             false);
  if (!source_lanes.ok || !target_lanes.ok) {
    const auto& failed = !source_lanes.ok ? source_lanes : target_lanes;
    return Result<bool>::Fail(failed.failure_category, failed.error);
  }
  const auto lane_endpoint_claimed = [&](const LaneEndpointKey& source,
                                         const LaneEndpointKey& destination) {
    const auto conflicts = [&](const LaneConnection& connection) {
      return connection.source == source || connection.target == destination;
    };
    const auto saved = [&](const LaneConnection* connection) { return conflicts(*connection); };
    return std::ranges::any_of(graph.lane_connections.referring(source.segment_id), saved) ||
           std::ranges::any_of(graph.lane_connections.referring(destination.segment_id), saved) ||
           std::any_of(plan.add_lane_connections.begin(),
                       plan.add_lane_connections.end(), conflicts);
  };
  for (const OrderedLaneEndpoint& source : source_lanes.value) {
    if (source.key.lane_id == terminating_lane_id) continue;
    const auto target = std::find_if(
        target_lanes.value.begin(), target_lanes.value.end(),
        [&source](const OrderedLaneEndpoint& candidate) {
          return candidate.key.lane_id == source.key.lane_id;
        });
    if (target == target_lanes.value.end()) continue;
    if (lane_endpoint_claimed(source.key, target->key)) continue;
    plan.add_lane_connections.push_back(
        LaneConnection{next_id++, source.key, target->key,
                       LaneConnectionKind::kContinuation});
  }

  const std::vector<OrderedBoundaryEndpoint> source_boundaries =
      ordered_boundary_endpoints(*source_section, source_segment_id,
                                 source_role);
  const std::vector<OrderedBoundaryEndpoint> target_boundaries =
      ordered_boundary_endpoints(*target_section, target_segment->id,
                                 target_role);
  const auto boundary_endpoint_claimed =
      [&](const BoundaryEndpointKey& source,
          const BoundaryEndpointKey& destination) {
    const auto conflicts = [&](const BoundaryContinuation& continuation) {
      return continuation.source == source ||
             continuation.target == destination;
    };
    const auto saved = [&](const BoundaryContinuation* continuation) { return conflicts(*continuation); };
    return std::ranges::any_of(graph.boundary_continuations.referring(source.segment_id), saved) ||
           std::ranges::any_of(graph.boundary_continuations.referring(destination.segment_id), saved) ||
           std::any_of(plan.add_boundary_continuations.begin(),
                       plan.add_boundary_continuations.end(), conflicts);
  };
  for (const OrderedBoundaryEndpoint& source : source_boundaries) {
    if (source.key.boundary_id == terminating_boundary_id) continue;
    const auto target = std::find_if(
        target_boundaries.begin(), target_boundaries.end(),
        [&source](const OrderedBoundaryEndpoint& candidate) {
          return candidate.key.boundary_id == source.key.boundary_id;
        });
    if (target == target_boundaries.end()) continue;
    if (boundary_endpoint_claimed(source.key, target->key)) continue;
    plan.add_boundary_continuations.push_back(BoundaryContinuation{
        next_id++, source.key, target->key,
        BoundaryContinuationKind::kContinuation});
  }
  return Result<bool>::Ok(true);
}

struct OuterLaneSelection {
  std::size_t strip_index = 0;
};

[[nodiscard]] Result<OuterLaneSelection> select_outer_lane_strip(
    const RoadLayoutTemplate& section, LaneTravelDirection direction,
    RoadSide side, CommitFailureCategory empty_category,
    const char* empty_error, const char* missing_strip_error) {
  struct Candidate {
    std::size_t strip_index = 0;
    double center_in_strip_m = 0.0;
  };
  std::vector<Candidate> candidates{};
  for (const LaneBand& lane : section.lane_bands) {
    if (lane.direction != direction) continue;
    const auto strip = std::find_if(
        section.strips.begin(), section.strips.end(),
        [&lane](const RoadLayoutStrip& item) {
          return item.id == lane.surface_strip_id;
        });
    if (strip == section.strips.end()) {
      return Result<OuterLaneSelection>::Fail(
          CommitFailureCategory::kInternalError, missing_strip_error);
    }
    candidates.push_back(Candidate{
        static_cast<std::size_t>(
            std::distance(section.strips.begin(), strip)),
        (lane.lateral_start_m + lane.lateral_end_m) * 0.5});
  }
  if (candidates.empty()) {
    return Result<OuterLaneSelection>::Fail(empty_category, empty_error);
  }
  const auto extremes = std::minmax_element(
      candidates.begin(), candidates.end(),
      [](const Candidate& a, const Candidate& b) {
        return std::tie(a.strip_index, a.center_in_strip_m) <
               std::tie(b.strip_index, b.center_in_strip_m);
      });
  return Result<OuterLaneSelection>::Ok(
      OuterLaneSelection{side == RoadSide::kLeft
                             ? extremes.second->strip_index
                             : extremes.first->strip_index});
}

struct LaneSectionIds {
  RoadLayoutStripId strip_id = 0;
  LaneId lane_id = 0;
  BoundaryId boundary_id = 0;
};

[[nodiscard]] std::uint64_t next_section_member_id(
    const SavedRoadGraph& graph) {
  std::uint64_t next_id = 1;
  for (const RoadLayoutTemplate& section : graph.layout_templates) {
    for (const RoadLayoutStrip& strip : section.strips)
      next_id = std::max(next_id, strip.id + 1);
    for (const LaneBand& lane : section.lane_bands)
      next_id = std::max(next_id, lane.id + 1);
    for (const BoundaryProfile& boundary : section.boundaries)
      next_id = std::max(next_id, boundary.boundary_id + 1);
  }
  return next_id;
}

// What the Road Structure Ordinance asks of a median in a city street.
constexpr double kLeastMedianM = 1.0;

// The strip on the side of a lane its direction grows to, if it is a median.
[[nodiscard]] RoadLayoutStrip* median_beside(RoadLayoutTemplate& section,
                                             std::size_t strip_index,
                                             RoadSide side) {
  if (side == RoadSide::kLeft ? strip_index + 1 == section.strips.size()
                              : strip_index == 0)
    return nullptr;
  RoadLayoutStrip& beside =
      section.strips[side == RoadSide::kLeft ? strip_index + 1 : strip_index - 1];
  return beside.function == StripFunction::kMedian ? &beside : nullptr;
}

[[nodiscard]] Result<RoadLayoutTemplate> make_extended_lane_section(
    const RoadLayoutTemplate& base, LaneTravelDirection direction,
    RoadSide side, double lane_width_m,
    const AutoMarkingPolicy& divider_marking, LaneSectionIds ids,
    CommitFailureCategory empty_category, const char* empty_error,
    const char* missing_strip_error) {
  const Result<OuterLaneSelection> selected = select_outer_lane_strip(
      base, direction, side, empty_category, empty_error,
      missing_strip_error);
  if (!selected.ok) {
    return Result<RoadLayoutTemplate>::Fail(selected.failure_category,
                                               selected.error);
  }

  RoadLayoutTemplate extended = base;
  // A turning lane takes its width from the median, so the sites stay put.
  RoadLayoutStrip* median =
      median_beside(extended, selected.value.strip_index, side);
  const bool from_median =
      median != nullptr && median->width_m - lane_width_m >= kLeastMedianM;
  if (from_median) median->width_m -= lane_width_m;
  RoadLayoutStrip strip = base.strips[selected.value.strip_index];
  strip.id = ids.strip_id;
  strip.width_m = lane_width_m;
  strip.side_marking = {};
  const BoundaryProfile divider{
      ids.boundary_id,
      BoundaryRole::kLaneDivider,
      {ProfilePoint{0.0, 0.0}},
      {},
      divider_marking};
  // The alignment keeps its distance to the side that is not growing, so every
  // element beyond the insertion keeps its lateral position.
  if (side == RoadSide::kLeft) {
    extended.strips.insert(
        extended.strips.begin() + selected.value.strip_index + 1, strip);
    extended.boundaries.insert(
        extended.boundaries.begin() + selected.value.strip_index + 1, divider);
  } else {
    extended.strips.insert(
        extended.strips.begin() + selected.value.strip_index, strip);
    extended.boundaries.insert(
        extended.boundaries.begin() + selected.value.strip_index + 1, divider);
    if (!from_median) extended.alignment_offset_from_left_m += lane_width_m;
  }
  extended.lane_bands.push_back(
      LaneBand{ids.lane_id, ids.strip_id, 0.0, lane_width_m, direction});
  return Result<RoadLayoutTemplate>::Ok(std::move(extended));
}

[[nodiscard]] Result<bool> validate_lane_positions(SegmentPosition start,
                                                   SegmentPosition complete) {
  if (!is_finite(start.t) || !is_finite(complete.t)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "lane transition positions must be finite");
  }
  if (start.segment_id == 0 || complete.segment_id == 0 || start.t < 0.0 ||
      start.t > 1.0 || complete.t < 0.0 || complete.t > 1.0) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "lane transition positions are invalid");
  }
  return Result<bool>::Ok(true);
}

[[nodiscard]] Result<bool> validate_add_lane_request(
    const AddLaneRequest& request) {
  const Result<bool> positions =
      validate_lane_positions(request.transition_start, request.transition_complete);
  if (!positions.ok) return positions;
  if (request.divider.enabled &&
      (!IsMarkingStyle(request.divider.style_id) ||
       !IsLinePaint(request.divider.paint) ||
       request.divider.placement == MarkingPlacement::kUnspecified)) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "line beside the added lane has no paint");
  }
  if (!is_finite(request.lane_width_m) || request.lane_width_m <= 0.0) {
    return Result<bool>::Fail(CommitFailureCategory::kInvalidInput,
                              "lane width must be finite and positive");
  }
  return Result<bool>::Ok(true);
}

struct ResolvedLanePosition {
  std::size_t ref_index = 0;
  double segment_length_m = 0.0;
  double corridor_distance_m = 0.0;
};

[[nodiscard]] Result<ResolvedLanePosition> resolve_lane_position(
    const RoadCorridor& corridor, const DerivedRoad& derived,
    SegmentPosition position) {
  double accumulated = 0.0;
  for (std::size_t index = 0; index < corridor.segments.size(); ++index) {
    const DirectedSegmentRef& ref = corridor.segments[index];
    const DerivedSegment* segment = FindDerivedSegment(derived, ref.segment_id);
    if (segment == nullptr || segment->length_m <= distance_epsilon) {
      return Result<ResolvedLanePosition>::Fail(
          CommitFailureCategory::kInternalError,
          "lane corridor segment geometry is missing");
    }
    if (ref.segment_id == position.segment_id) {
      const double local_distance = position.t * segment->length_m;
      return Result<ResolvedLanePosition>::Ok(ResolvedLanePosition{
          index, segment->length_m,
          accumulated +
              (ref.reversed ? segment->length_m - local_distance
                            : local_distance)});
    }
    accumulated += segment->length_m;
  }
  return Result<ResolvedLanePosition>::Fail(
      CommitFailureCategory::kInvalidInput,
      "lane position is not on the selected corridor",
      "road_add_lane_position_not_on_selected_corridor");
}

struct LaneChange {
  RoadCorridorId corridor_id = 0;
  LaneTravelDirection direction = LaneTravelDirection::kAlongSegment;
  RoadSide side = RoadSide::kLeft;
  SegmentPosition start{};
  SegmentPosition complete{};
};

struct ChangedSection {
  RoadLayoutTemplate section{};
  // Stays where it is while the width changes.
  BoundaryId fixed_boundary_id = 0;
};

// Nothing where the change has no more to do on this section. Direction and
// side are those of the segment that uses it.
using SectionChange = std::function<Result<std::optional<ChangedSection>>(
    const RoadLayoutTemplate&, LaneTravelDirection, RoadSide)>;

struct PlannedLaneChange {
  RoadSegmentId last_segment_id = 0;
  EndpointRole last_role = EndpointRole::kEnd;
};

// One taper inside one segment, and the changed section from there to the end
// of the corridor or to where the change has no more to do.
[[nodiscard]] Result<PlannedLaneChange> plan_lane_change(
    const SavedRoadGraph& graph, const DerivedRoad& derived,
    const LaneChange& change, const SectionChange& changed_section,
    operations::OperationPlan& plan, std::uint64_t& next_id) {
  using Out = Result<PlannedLaneChange>;
  const auto broken = [](const char* error) {
    return Out::Fail(CommitFailureCategory::kInternalError, error);
  };
  const RoadCorridor* corridor = FindRoadCorridor(graph, change.corridor_id);
  if (corridor == nullptr || corridor->segments.empty()) {
    return Out::Fail(CommitFailureCategory::kInvalidInput,
                     "lane transition corridor does not exist");
  }
  const Result<ResolvedLanePosition> start =
      resolve_lane_position(*corridor, derived, change.start);
  const Result<ResolvedLanePosition> complete =
      resolve_lane_position(*corridor, derived, change.complete);
  if (!start.ok || !complete.ok) {
    const auto& failed = !start.ok ? start : complete;
    return Out::Fail(failed.failure_category, failed.error, failed.reason_code);
  }
  const double delta_m =
      complete.value.corridor_distance_m - start.value.corridor_distance_m;
  if (std::abs(delta_m) <= distance_epsilon) {
    return Out::Fail(CommitFailureCategory::kInvalidInput,
                     "lane start and completion positions must be different",
                     "road_add_lane_positions_identical");
  }
  const bool forward = delta_m > 0.0;

  std::map<std::tuple<RoadLayoutTemplateId, LaneTravelDirection, RoadSide>,
           RoadLayoutTemplateId>
      made{};
  struct Step {
    const RoadSegment* segment = nullptr;
    RoadLayoutTemplateId before_id = 0;
    RoadLayoutTemplateId after_id = 0;
    BoundaryId fixed_boundary_id = 0;
    RoadLayoutStripId strip_id = 0;
    bool widens = false;
  };
  const auto change_at =
      [&](const DirectedSegmentRef& ref) -> Result<std::optional<Step>> {
    using Changed = Result<std::optional<Step>>;
    const RoadSegment* segment = find_segment(graph, ref.segment_id);
    const RoadLayoutTemplate* base =
        segment == nullptr ? nullptr
                           : find_template(graph, segment->layout_template);
    if (base == nullptr) {
      return Changed::Fail(CommitFailureCategory::kInternalError,
                           "lane change section is missing");
    }
    LaneTravelDirection direction = change.direction;
    RoadSide side = change.side;
    if (ref.reversed) {
      direction = direction == LaneTravelDirection::kAlongSegment
                      ? LaneTravelDirection::kAgainstSegment
                      : LaneTravelDirection::kAlongSegment;
      side = side == RoadSide::kLeft ? RoadSide::kRight : RoadSide::kLeft;
    }
    Result<std::optional<ChangedSection>> changed =
        changed_section(*base, direction, side);
    if (!changed.ok)
      return Changed::Fail(changed.failure_category, changed.error);
    if (!changed.value.has_value()) return Changed::Ok(std::nullopt);
    RoadLayoutTemplate& section = changed.value->section;
    Step step{segment, base->id, 0, changed.value->fixed_boundary_id};
    step.widens = section.strips.size() > base->strips.size();
    const RoadLayoutTemplate& wider = step.widens ? section : *base;
    const RoadLayoutTemplate& narrower = step.widens ? *base : section;
    for (const RoadLayoutStrip& strip : wider.strips) {
      if (std::ranges::find(narrower.strips, strip.id, &RoadLayoutStrip::id) ==
          narrower.strips.end())
        step.strip_id = strip.id;
    }
    const auto [known, added] =
        made.try_emplace(std::tuple{base->id, direction, side}, 0);
    if (added) {
      const auto same = std::ranges::find_if(
          graph.layout_templates, [&section](const RoadLayoutTemplate& item) {
            return internal::equivalent_section_definition(item, section);
          });
      if (same != graph.layout_templates.end()) {
        known->second = same->id;
      } else {
        section.id = next_id++;
        known->second = section.id;
        plan.add_layout_templates.push_back(std::move(section));
      }
    }
    step.after_id = known->second;
    return Changed::Ok(step);
  };

  const DirectedSegmentRef& taper_ref = corridor->segments[start.value.ref_index];
  const RoadSegment* tapering = find_segment(graph, taper_ref.segment_id);
  if (tapering == nullptr) return broken("lane transition segment is missing");
  if (tapering->transition.has_value()) {
    return Out::Fail(CommitFailureCategory::kInvalidInput,
                     "this road segment already has a section transition; "
                     "overlapping lane changes are not supported",
                     "road_add_lane_transition_conflict");
  }
  const Result<std::optional<Step>> taper = change_at(taper_ref);
  if (!taper.ok) return Out::Fail(taper.failure_category, taper.error);
  if (!taper.value.has_value()) return broken("lane change starts with nothing");
  if (start.value.ref_index != complete.value.ref_index) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "lane taper must stay within one road segment",
                     "road_add_lane_taper_crosses_segment_boundary");
  }
  const Step& first = *taper.value;
  const bool changes_along_segment = forward != taper_ref.reversed;
  const RoadLayoutTransitionId transition_id = next_id++;
  plan.add_transitions.push_back(RoadLayoutTransition{
      transition_id, changes_along_segment ? first.before_id : first.after_id,
      changes_along_segment ? first.after_id : first.before_id,
      DistanceRef{DistanceRefKind::kRatio,
                  std::min(change.start.t, change.complete.t)},
      DistanceRef{DistanceRefKind::kRatio,
                  std::max(change.start.t, change.complete.t)},
      TransitionAnchor::kBoundary, first.fixed_boundary_id,
      {RoadLayoutTransitionRule{first.strip_id,
                                first.widens == changes_along_segment
                                    ? TransitionAction::kTaperIn
                                    : TransitionAction::kTaperOut}}});
  RoadSegment replacement = *first.segment;
  replacement.layout_template = plan.add_transitions.back().from_template;
  replacement.transition = transition_id;
  plan.replace_segments.push_back(std::move(replacement));

  const auto far_role = [forward](const DirectedSegmentRef& ref) {
    return forward != ref.reversed ? EndpointRole::kEnd : EndpointRole::kStart;
  };
  PlannedLaneChange planned{taper_ref.segment_id, far_role(taper_ref)};
  RoadLayoutTemplateId last_id = first.after_id;
  std::size_t index = start.value.ref_index;
  const std::size_t last_index = forward ? corridor->segments.size() - 1 : 0;
  while (index != last_index) {
    const DirectedSegmentRef& ref =
        corridor->segments[forward ? index + 1 : index - 1];
    const RoadSegment* following = find_segment(graph, ref.segment_id);
    if (following == nullptr)
      return broken("lane change following corridor segment is missing");
    if (following->transition.has_value()) {
      return Out::Fail(CommitFailureCategory::kNotImplemented,
                       "lane change conflicts with an existing section transition");
    }
    const Result<std::optional<Step>> step = change_at(ref);
    if (!step.ok) return Out::Fail(step.failure_category, step.error);
    if (!step.value.has_value()) break;
    RoadSegment changed = *following;
    changed.layout_template = step.value->after_id;
    plan.replace_segments.push_back(std::move(changed));
    planned = {ref.segment_id, far_role(ref)};
    last_id = step.value->after_id;
    index = forward ? index + 1 : index - 1;
  }
  if (forward && index == last_index) {
    RoadCorridor changed = *corridor;
    changed.layout_template_id = last_id;
    plan.replace_corridors.push_back(std::move(changed));
  }
  return Out::Ok(planned);
}

[[nodiscard]] Result<std::optional<ChangedSection>> section_without_lane(
    const SavedRoadGraph& graph, const RoadLayoutTemplate& base, LaneTravelDirection direction,
    RoadSide side, std::optional<LaneId>& ended) {
  using Out = Result<std::optional<ChangedSection>>;
  if (ended.has_value() &&
      std::ranges::find(base.lane_bands, *ended, &LaneBand::id) ==
          base.lane_bands.end())
    return Out::Ok(std::nullopt);
  const Result<OuterLaneSelection> selected = select_outer_lane_strip(
      base, direction, side, CommitFailureCategory::kInvalidInput,
      "selected direction has no lane to end", "ending lane strip is missing");
  if (!selected.ok) return Out::Fail(selected.failure_category, selected.error);
  const std::size_t strip_index = selected.value.strip_index;
  const RoadLayoutStripId strip_id = base.strips[strip_index].id;
  if (std::ranges::count(base.lane_bands, direction, &LaneBand::direction) < 2) {
    return Out::Fail(CommitFailureCategory::kInvalidInput,
                     "the only lane of a direction cannot end");
  }
  const auto lane =
      std::ranges::find(base.lane_bands, strip_id, &LaneBand::surface_strip_id);
  const bool last_side = side == RoadSide::kLeft;
  const std::size_t divider_index = last_side ? strip_index : strip_index + 1;
  if (std::ranges::count(base.lane_bands, strip_id, &LaneBand::surface_strip_id) != 1 ||
      base.boundaries[divider_index].role != BoundaryRole::kLaneDivider ||
      (ended.has_value() && lane->id != *ended)) {
    return Out::Fail(CommitFailureCategory::kNotImplemented,
                     "the lane does not end beside another lane of its own strip");
  }
  ended = lane->id;
  const BoundaryId fixed =
      base.boundaries[last_side ? strip_index - 1 : strip_index + 2].boundary_id;
  RoadLayoutTemplate section = base;
  if (!last_side)
    section.alignment_offset_from_left_m -= base.strips[strip_index].width_m;
  section.lane_bands.erase(section.lane_bands.begin() +
                           (lane - base.lane_bands.begin()));
  section.strips.erase(section.strips.begin() +
                       static_cast<std::ptrdiff_t>(strip_index));
  section.boundaries.erase(section.boundaries.begin() +
                           static_cast<std::ptrdiff_t>(divider_index));
  // A lane that was taken from the median goes back to it. Only the section the
  // road had before can tell.
  RoadLayoutTemplate restored = section;
  if (RoadLayoutStrip* median = median_beside(
          restored, last_side ? strip_index - 1 : strip_index, side)) {
    median->width_m += base.strips[strip_index].width_m;
    restored.alignment_offset_from_left_m = base.alignment_offset_from_left_m;
    if (std::ranges::any_of(graph.layout_templates, [&](const RoadLayoutTemplate& item) {
          return internal::equivalent_section_definition(item, restored);
        }))
      section = std::move(restored);
  }
  return Out::Ok(ChangedSection{std::move(section), fixed});
}
} // namespace

Result<LaneId> RoadState::AddLane(AddLaneRequest request) {
  const Result<bool> valid_request = validate_add_lane_request(request);
  if (!valid_request.ok) {
    return Result<LaneId>::Fail(valid_request.failure_category,
                                valid_request.error);
  }
  std::uint64_t next_local_id = next_section_member_id(graph_);
  const LaneSectionIds lane_ids{next_local_id++, next_local_id++,
                                next_local_id++};
  const SectionChange widened =
      [&](const RoadLayoutTemplate& base, LaneTravelDirection direction,
          RoadSide side) -> Result<std::optional<ChangedSection>> {
    using Out = Result<std::optional<ChangedSection>>;
    const Result<OuterLaneSelection> selected = select_outer_lane_strip(
        base, direction, side, CommitFailureCategory::kInvalidInput,
        "selected direction has no lane to extend",
        "lane transition source lane strip is missing");
    if (!selected.ok)
      return Out::Fail(selected.failure_category, selected.error);
    Result<RoadLayoutTemplate> section = make_extended_lane_section(
        base, direction, side, request.lane_width_m, request.divider, lane_ids,
        CommitFailureCategory::kInvalidInput,
        "selected direction has no lane to extend",
        "lane transition source lane strip is missing");
    if (!section.ok) return Out::Fail(section.failure_category, section.error);
    const std::size_t beside = selected.value.strip_index;
    return Out::Ok(ChangedSection{
        std::move(section.value),
        base.boundaries[side == RoadSide::kLeft ? beside : beside + 1]
            .boundary_id});
  };
  operations::OperationPlan plan{};
  std::uint64_t next_id = next_id_;
  const Result<PlannedLaneChange> planned = plan_lane_change(
      graph_, derived_,
      {request.corridor_id, request.direction, request.side,
       request.transition_start, request.transition_complete},
      widened, plan, next_id);
  if (!planned.ok) {
    return Result<LaneId>::Fail(planned.failure_category, planned.error,
                                planned.reason_code);
  }
  const Result<bool> topology = plan_same_identity_degree_two_topology(
      graph_, planned.value.last_segment_id, planned.value.last_role,
      lane_ids.lane_id, lane_ids.boundary_id, next_id, plan);
  if (!topology.ok)
    return Result<LaneId>::Fail(topology.failure_category, topology.error);
  plan.next_id_after = next_id;
  const Result<bool> executed = Execute(plan);
  if (!executed.ok)
    return Result<LaneId>::Fail(executed.failure_category, executed.error);
  return Result<LaneId>::Ok(lane_ids.lane_id);
}

Result<LaneId> RoadState::EndLane(EndLaneRequest request) {
  using Out = Result<LaneId>;
  const Result<bool> positions = validate_lane_positions(
      request.transition_start, request.transition_complete);
  if (!positions.ok) return Out::Fail(positions.failure_category, positions.error);
  std::optional<LaneId> ended{};
  operations::OperationPlan plan{};
  std::uint64_t next_id = next_id_;
  const Result<PlannedLaneChange> planned = plan_lane_change(
      graph_, derived_,
      {request.corridor_id, request.direction, request.side,
       request.transition_start, request.transition_complete},
      [&](const RoadLayoutTemplate& base, LaneTravelDirection direction,
          RoadSide side) {
        return section_without_lane(graph_, base, direction, side, ended);
      },
      plan, next_id);
  if (!planned.ok)
    return Out::Fail(planned.failure_category, planned.error, planned.reason_code);

  // A segment that tapers still has the lane at the end it tapers from.
  const auto section_after = [&](RoadSegmentId id, EndpointRole role)
      -> const RoadLayoutTemplate* {
    const auto segment = std::ranges::find(plan.replace_segments, id, &RoadSegment::id);
    if (segment == plan.replace_segments.end()) return nullptr;
    RoadLayoutTemplateId section_id = segment->layout_template;
    if (segment->transition.has_value()) {
      const RoadLayoutTransition& taper = plan.add_transitions.front();
      section_id = role == EndpointRole::kStart ? taper.from_template
                                                : taper.to_template;
    }
    const auto made =
        std::ranges::find(plan.add_layout_templates, section_id, &RoadLayoutTemplate::id);
    return made != plan.add_layout_templates.end() ? &*made
                                                   : find_template(graph_, section_id);
  };
  const auto lane_gone = [&](const LaneEndpointKey& key) {
    const RoadLayoutTemplate* section = section_after(key.segment_id, key.endpoint_role);
    return section != nullptr &&
           std::ranges::find(section->lane_bands, key.lane_id, &LaneBand::id) ==
               section->lane_bands.end();
  };
  const auto boundary_gone = [&](const BoundaryEndpointKey& key) {
    const RoadLayoutTemplate* section = section_after(key.segment_id, key.endpoint_role);
    return section != nullptr &&
           std::ranges::find(section->boundaries, key.boundary_id,
                             &BoundaryProfile::boundary_id) == section->boundaries.end();
  };
  std::set<LaneConnectionId> connections{};
  std::set<BoundaryContinuationId> continuations{};
  for (const RoadSegment& segment : plan.replace_segments) {
    for (const LaneConnection* item : graph_.lane_connections.referring(segment.id)) {
      if (lane_gone(item->source) || lane_gone(item->target))
        connections.insert(item->id);
    }
    for (const BoundaryContinuation* item :
         graph_.boundary_continuations.referring(segment.id)) {
      if (boundary_gone(item->source) || boundary_gone(item->target))
        continuations.insert(item->id);
    }
  }
  plan.remove_lane_connections.assign(connections.begin(), connections.end());
  plan.remove_boundary_continuations.assign(continuations.begin(), continuations.end());
  plan.next_id_after = next_id;
  const Result<bool> executed = Execute(plan);
  if (!executed.ok) return Out::Fail(executed.failure_category, executed.error);
  return Out::Ok(*ended);
}
} // namespace city::road
