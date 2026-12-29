#include "city/road/road.hpp"

#include "generation/generation.hpp"
#include "generation/overpass.hpp"
#include "geometry/geometry.hpp"
#include "geometry/section.hpp"
#include "lookup.hpp"
#include "geometry/alignment.hpp"
#include "operations/crossings.hpp"
#include "operations/ground_fit.hpp"
#include "operations/operation_plan.hpp"
#include "persistence/archive.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace city::road {
namespace {

using internal::add;
using internal::node_degree;
using internal::align_first_span_start;
using internal::align_last_span_end;
using internal::almost_same;
using internal::cross;
using internal::distance;
using internal::find_node;
using internal::find_policy_override;
using internal::find_segment;
using internal::find_template;
using internal::is_finite;
using internal::kCurveSamples;
using internal::distance_epsilon;
using internal::magnitude;
using internal::make_linear_shape;
using internal::manual_area_distance_bounds;
using internal::manual_line_distance_bounds;
using internal::scale;
using internal::path_end;
using internal::path_start;
using internal::PathSplit;
using internal::shift_manual_line_distance;
using internal::span_end;
using internal::span_start;
using internal::split_path_at_distance;
using internal::subtract;


[[nodiscard]] Result<bool> check_segment(const SavedRoadGraph& graph, const DerivedRoad& derived,
                                         RoadSegmentId id);
[[nodiscard]] Result<bool> check_connection(const SavedRoadGraph& graph, const DerivedRoad& derived,
                                            RoadNodeId id);
[[nodiscard]] Result<bool> check_part(const SavedRoadGraph& graph, const DerivedRoad& derived,
                                      PartOwner owner);

} // namespace

// A new road starts with no section at all. Which cross sections a product
// offers, and what they measure, belongs to whoever presents them.
RoadState::RoadState() = default;

const SavedRoadGraph& RoadState::graph() const {
  return graph_;
}

const DerivedRoad& RoadState::derived() const {
  return derived_;
}

double RoadState::WalkwayWidthM(RoadSegmentId segment_id, RoadSide side, double distance_m,
                                double segment_length_m) const {
  const RoadSegment* segment = graph_.segments.find(segment_id);
  if (segment == nullptr) return 0.0;
  const auto section = internal::template_at(graph_, *segment, distance_m, segment_length_m);
  if (!section.ok) return 0.0;
  return internal::walkway_width_m(section.value, side);
}

void RoadState::UseGround(Ground ground) { ground_ = std::move(ground); }

Result<bool> RoadState::Execute(const operations::OperationPlan& plan) {
  RoadState trial;
  trial.graph_ = graph_;
  trial.next_id_ = next_id_;
  trial.ground_ = ground_;
  const Result<bool> applied = operations::Apply(plan, trial.graph_, trial.next_id_);
  if (!applied.ok) return applied;
  const Result<bool> fitted = operations::fit_to_ground(
      trial.graph_, ground_, plan.fit_nodes, plan.fit_segments);
  if (!fitted.ok) return fitted;
  const Result<bool> authoritative_valid =
      persistence::ValidateAuthoritativeChange(graph_, trial.graph_, trial.next_id_);
  if (!authoritative_valid.ok) return authoritative_valid;
  std::optional<generation::PreviousRoad> previous{};
  if (parts_ != nullptr) previous.emplace(graph_, *parts_, derived_);
  Result<generation::GeneratedRoad> generated = generation::generate_road(
      trial.graph_, previous.has_value() ? &*previous : nullptr);
  if (!generated.ok) {
    return Result<bool>::Fail(generated.failure_category, generated.error);
  }
  trial.derived_ = std::move(generated.value.derived);
  trial.parts_ = std::move(generated.value.parts);
  trial.splits_ = plan.splits;
  for (const RoadSegmentId id : generated.value.segments) {
    if (const Result<bool> valid = check_segment(trial.graph_, trial.derived_, id); !valid.ok) return valid;
  }
  for (const RoadNodeId id : generated.value.nodes) {
    if (const Result<bool> valid = check_connection(trial.graph_, trial.derived_, id); !valid.ok) return valid;
  }
  for (const PartOwner& owner : generated.value.made) {
    if (const Result<bool> valid = check_part(trial.graph_, trial.derived_, owner); !valid.ok) return valid;
  }
  *this = std::move(trial);
  return Result<bool>::Ok(true);
}

Result<bool> RoadState::Draw(const operations::OperationPlan& plan, RoadSegmentId drawn) {
  RoadState trial = *this;
  const Result<bool> added = trial.Execute(plan);
  if (!added.ok) return added;
  std::vector<SegmentSplit> splits = trial.splits_;
  for (bool complete = false; !complete;) {
    std::vector<RoadSegmentId> beside = generation::segments_beside(
        trial.graph_, *trial.parts_, *FindCanonicalAlignment(trial.derived_, drawn));
    std::erase(beside, drawn);
    const auto crossings = operations::plan_crossings(trial.graph_, trial.derived_, drawn, beside,
                                                      plan.fit_nodes, trial.next_id_);
    if (!crossings.ok) return Result<bool>::Fail(crossings.failure_category, crossings.error);
    complete = crossings.value.complete;
    if (crossings.value.plan.replace_segments.empty()) break;
    const Result<bool> joined = trial.Execute(crossings.value.plan);
    if (!joined.ok) return joined;
    splits.insert(splits.end(), trial.splits_.begin(), trial.splits_.end());
  }
  trial.splits_ = std::move(splits);
  *this = std::move(trial);
  return Result<bool>::Ok(true);
}

Result<std::string> RoadState::Save() const {
  return persistence::SaveRoad(graph_, next_id_);
}

Result<RoadState> RoadState::Load(const std::string& text) {
  Result<persistence::LoadedRoad> loaded = persistence::LoadRoad(text);
  if (!loaded.ok) {
    return Result<RoadState>::Fail(loaded.failure_category, loaded.error);
  }
  RoadState state{};
  state.graph_ = std::move(loaded.value.graph);
  state.next_id_ = loaded.value.next_id;
  const Result<bool> authoritative_valid =
      persistence::ValidateAuthoritativeGraph(state.graph_, state.next_id_);
  if (!authoritative_valid.ok) {
    return Result<RoadState>::Fail(authoritative_valid.failure_category,
                                   authoritative_valid.error);
  }
  Result<generation::GeneratedRoad> generated =
      generation::generate_road(state.graph_, nullptr);
  if (!generated.ok) {
    return Result<RoadState>::Fail(generated.failure_category, generated.error);
  }
  state.derived_ = std::move(generated.value.derived);
  state.parts_ = std::move(generated.value.parts);
  const Result<bool> derived_valid = ValidateGraphInvariants(state.graph_, state.derived_);
  if (!derived_valid.ok) {
    return Result<RoadState>::Fail(derived_valid.failure_category, derived_valid.error);
  }
  return Result<RoadState>::Ok(std::move(state));
}

// Whatever checks the whole road checks it a segment and a node at a time, as an
// edit does.
Result<bool> ValidateGraphInvariants(const SavedRoadGraph& graph, const DerivedRoad& derived) {
  const Result<bool> authoritative =
      persistence::ValidateAuthoritativeGraph(graph, std::numeric_limits<std::uint64_t>::max());
  if (!authoritative.ok) return Result<bool>::Fail(CommitFailureCategory::kInternalError, authoritative.error);
  if (derived.segments.size() != graph.segments.size()) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road derived segment is missing");
  }
  for (const RoadSegment& segment : graph.segments) {
    for (const Result<bool>& valid : {check_segment(graph, derived, segment.id),
                                      check_part(graph, derived, {PartOwner::Kind::kSegment, segment.id})}) {
      if (!valid.ok) return valid;
    }
  }
  std::size_t connections = 0;
  for (const RoadNode& node : graph.nodes) {
    const PartOwner owner{PartOwner::Kind::kConnection, node.id};
    connections += derived.connections.of(owner) == nullptr ? 0 : 1;
    for (const Result<bool>& valid : {check_connection(graph, derived, node.id), check_part(graph, derived, owner)}) {
      if (!valid.ok) return valid;
    }
  }
  for (const RoadArea& area : graph.areas) {
    const PartOwner owner{PartOwner::Kind::kArea, area.id};
    if (derived.areas.of(owner) == nullptr)
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road derived area is missing");
    if (const Result<bool> valid = check_part(graph, derived, owner); !valid.ok) return valid;
  }
  if (derived.connections.size() != connections) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road resolved connection invariant failed");
  }
  return Result<bool>::Ok(true);
}

namespace {

Result<bool> check_segment(const SavedRoadGraph& graph, const DerivedRoad& derived, RoadSegmentId id) {
  const RoadSegment* source = find_segment(graph, id);
  const DerivedSegment* found = FindDerivedSegment(derived, id);
  if ((source == nullptr) != (found == nullptr)) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road derived segment is missing");
  }
  if (source == nullptr) return Result<bool>::Ok(true);
  if (find_node(graph, source->node_a) == nullptr || find_node(graph, source->node_b) == nullptr ||
      find_template(graph, source->layout_template) == nullptr) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road segment reference invariant failed");
  }
  const DerivedSegment& segment = *found;
  if (segment.id != id || !is_finite(segment.length_m) || segment.length_m <= 0.0 ||
      segment.alignment.spans.empty()) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road derived segment invariant failed");
  }
  for (const SectionEvaluation& section : segment.sections) {
    if (section.segment_id != segment.id) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road section owner invariant failed");
    }
    double previous = -std::numeric_limits<double>::infinity();
    for (const SectionBoundarySample& boundary : section.boundaries) {
      if (!is_finite(boundary.lateral_m) || !is_finite(boundary.height_m) || boundary.lateral_m < previous) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError, "section boundary order invariant failed");
      }
      previous = boundary.lateral_m;
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check_connection(const SavedRoadGraph& graph, const DerivedRoad& derived, RoadNodeId id) {
  const RoadNode* node = find_node(graph, id);
  const ResolvedConnection* found = FindResolvedConnection(derived, id);
  if (node == nullptr) {
    return found == nullptr
               ? Result<bool>::Ok(true)
               : Result<bool>::Fail(CommitFailureCategory::kInternalError, "road resolved connection invariant failed");
  }
  if (!is_finite(node->position)) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road node invariant failed");
  }
  std::size_t expected_approaches = 0;
  if (node_degree(graph, id) >= 2 || find_policy_override(graph, id) != nullptr) {
    for (const RoadSegment* segment : graph.segments.referring(id))
      expected_approaches += (segment->node_a == id ? 1 : 0) + (segment->node_b == id ? 1 : 0);
  }
  if ((found == nullptr ? 0 : found->approaches.size()) != expected_approaches) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road approach coverage invariant failed");
  }
  if (found == nullptr) return Result<bool>::Ok(true);
  const ResolvedConnection& connection = *found;
  if (connection.node_id != id || connection.approaches.size() != connection.ordered_approaches.size()) {
    return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road resolved connection invariant failed");
  }
  for (const ResolvedApproach& approach : connection.approaches) {
    const RoadSegment* segment = find_segment(graph, approach.key.segment_id);
    const bool endpoint_matches =
        segment != nullptr && approach.key.node_id == connection.node_id &&
        ((approach.key.endpoint_role == EndpointRole::kStart &&
          segment->node_a == approach.key.node_id) ||
         (approach.key.endpoint_role == EndpointRole::kEnd &&
          segment->node_b == approach.key.node_id));
    if (!endpoint_matches || approach.endpoint_template_id == 0 ||
        !is_finite(approach.auto_setback_m) || approach.auto_setback_m < 0.0 ||
        !is_finite(approach.resolved_setback_m) || approach.resolved_setback_m < 0.0 ||
        !is_finite(approach.resolved_lateral_shift_m) ||
        !is_finite(approach.gate_segment_distance_m)) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road resolved approach invariant failed");
    }
    const std::size_t same_approach_rows = static_cast<std::size_t>(
        std::count_if(connection.approaches.begin(), connection.approaches.end(),
                      [&approach](const ResolvedApproach& candidate) {
                        return candidate.key == approach.key;
                      }));
    const std::size_t same_order_rows = static_cast<std::size_t>(
        std::count(connection.ordered_approaches.begin(),
                   connection.ordered_approaches.end(), approach.key));
    if (same_approach_rows != 1 || same_order_rows != 1) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road ApproachKey identity invariant failed");
    }

    const ConnectionGate& gate = approach.gate;
    if (gate.segment_id != approach.key.segment_id ||
        gate.node_id != approach.key.node_id || gate.approach != approach.key ||
        !is_finite(gate.position.x) || !is_finite(gate.position.y) || !is_finite(gate.position.z) ||
        !is_finite(gate.tangent.x) || !is_finite(gate.tangent.y) || !is_finite(gate.tangent.z) ||
        !is_finite(gate.lateral.x) || !is_finite(gate.lateral.y) || !is_finite(gate.lateral.z) ||
        !is_finite(gate.normal.x) || !is_finite(gate.normal.y) || !is_finite(gate.normal.z)) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError,
                                "road connection gate frame invariant failed");
    }
    const DerivedSegment* owner = FindDerivedSegment(derived, approach.key.segment_id);
    const SectionEvaluation* section =
        owner == nullptr ? nullptr : FindSectionAt(*owner, approach.gate_segment_distance_m);
    if (section == nullptr || section->boundaries.size() != gate.boundaries.size()) {
      return Result<bool>::Fail(
          CommitFailureCategory::kInternalError,
          "road connection gate section evaluation invariant failed");
    }
    for (std::size_t index = 0; index < gate.boundaries.size(); ++index) {
      const SectionBoundarySample& gate_boundary = gate.boundaries[index];
      const SectionBoundarySample& section_boundary = section->boundaries[index];
      if (gate_boundary.boundary_id != section_boundary.boundary_id ||
          gate_boundary.role != section_boundary.role ||
          gate_boundary.lateral_m != section_boundary.lateral_m ||
          gate_boundary.height_m != section_boundary.height_m ||
          gate_boundary.marking != section_boundary.marking) {
        return Result<bool>::Fail(
            CommitFailureCategory::kInternalError,
            "road connection gate boundary copy invariant failed");
      }
    }
  }
  return Result<bool>::Ok(true);
}

Result<bool> check_part(const SavedRoadGraph& graph, const DerivedRoad& derived, PartOwner owner) {
  if (const auto* markings = derived.markings.of(owner)) {
    for (const DerivedMarking& marking : *markings) {
      const bool owner_exists =
          marking.owner.kind == MarkingOwner::Kind::kRoadSegment
              ? find_segment(graph, marking.owner.segment_id) != nullptr
          : marking.owner.kind == MarkingOwner::Kind::kArea
              ? graph.areas.contains(marking.owner.area_id)
              : (marking.owner.kind == MarkingOwner::Kind::kJunction
                     ? find_node(graph, marking.owner.node_id) != nullptr
                     : marking.owner.manual_id != 0);
      if (!owner_exists || !IsMarkingStyle(marking.style_id) ||
          (!marking.points.empty() && !IsLinePaint(marking.paint)) ||
          (marking.points.empty() && marking.polygon.empty())) {
        return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road derived marking invariant failed");
      }
    }
  }
  const auto valid_mesh = [](const Mesh& mesh) {
    for (const Vec3d& vertex : mesh.vertices) {
      if (!is_finite(vertex.x) || !is_finite(vertex.y) || !is_finite(vertex.z)) {
        return false;
      }
    }
    for (std::uint32_t index : mesh.indices) {
      if (index >= mesh.vertices.size()) return false;
    }
    return true;
  };
  for (const auto family :
       {&DerivedRoad::segment_meshes, &DerivedRoad::marking_meshes, &DerivedRoad::structure_meshes,
        &DerivedRoad::connection_meshes, &DerivedRoad::junction_meshes, &DerivedRoad::area_meshes}) {
    const auto* meshes = (derived.*family).of(owner);
    if (meshes != nullptr && !std::all_of(meshes->begin(), meshes->end(), valid_mesh)) {
      return Result<bool>::Fail(CommitFailureCategory::kInternalError, "road mesh contains invalid geometry");
    }
  }
  return Result<bool>::Ok(true);
}

} // namespace

} // namespace city::road
