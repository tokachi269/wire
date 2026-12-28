#include "generation.hpp"

#include <algorithm>
#include <unordered_set>

#include "../lookup.hpp"

namespace city::road::generation {
namespace {

template <typename T, typename Visit>
void for_each_change(const std::vector<T> &before, const std::vector<T> &after,
                     Visit visit) {
  if (before == after)
    return;
  const auto visit_missing = [&visit](const std::vector<T> &from,
                                      const std::vector<T> &in) {
    for (std::size_t index = 0; index < from.size(); ++index) {
      if (index < in.size() && in[index] == from[index])
        continue;
      if (std::find(in.begin(), in.end(), from[index]) == in.end())
        visit(from[index]);
    }
  };
  visit_missing(before, after);
  visit_missing(after, before);
}

struct Touched {
  std::unordered_set<RoadNodeId> nodes{};
  std::unordered_set<RoadSegmentId> segments{};
};

// What the edit itself changed. How far that reaches through setbacks and marks
// is not guessed here: those results are compared directly.
Touched find_touched(const SavedRoadGraph &before,
                     const SavedRoadGraph &after) {
  Touched result{};
  std::unordered_set<RoadSegmentId> &touched = result.segments;
  for_each_change(before.nodes, after.nodes, [&result](const RoadNode &node) {
    result.nodes.insert(node.id);
  });
  for_each_change(before.connection_policy_overrides,
                  after.connection_policy_overrides,
                  [&result](const NodeConnectionPolicyOverride &item) {
                    result.nodes.insert(item.node_id);
                  });
  for_each_change(before.approach_geometry_overrides,
                  after.approach_geometry_overrides,
                  [&result](const ApproachGeometryOverride &item) {
                    result.nodes.insert(item.key.node_id);
                  });
  std::unordered_set<std::uint64_t> rules{};
  for_each_change(
      before.layout_templates, after.layout_templates,
      [&rules](const RoadLayoutTemplate &item) { rules.insert(item.id); });
  for (const SavedRoadGraph *graph : {&before, &after}) {
    for (const RoadLayoutTransition &item : graph->transitions) {
      if (rules.contains(item.from_template) ||
          rules.contains(item.to_template))
        rules.insert(item.id);
    }
  }
  for_each_change(
      before.transitions, after.transitions,
      [&rules](const RoadLayoutTransition &item) { rules.insert(item.id); });
  std::unordered_map<RoadSegmentId, const RoadSegment *> sources{};
  for (const RoadSegment &segment : before.segments)
    sources.emplace(segment.id, &segment);
  for (const RoadSegment &segment : after.segments) {
    const auto source = sources.find(segment.id);
    if (source == sources.end() || !(*source->second == segment) ||
        result.nodes.contains(segment.node_a) ||
        result.nodes.contains(segment.node_b) ||
        rules.contains(segment.layout_template) ||
        (segment.transition.has_value() && rules.contains(*segment.transition)))
      touched.insert(segment.id);
  }
  const auto touch_owner = [&touched](const auto &marking) {
    touched.insert(marking.owner_segment_id);
  };
  for_each_change(before.manual_lines, after.manual_lines, touch_owner);
  for_each_change(before.manual_areas, after.manual_areas, touch_owner);
  const auto touch_ends = [&touched](const auto &topology) {
    touched.insert(topology.source.segment_id);
    touched.insert(topology.target.segment_id);
  };
  for_each_change(before.lane_connections, after.lane_connections, touch_ends);
  for_each_change(before.boundary_continuations, after.boundary_continuations,
                  touch_ends);
  for_each_change(before.auto_marking_overrides, after.auto_marking_overrides,
                  [&touched](const AutoMarkingOverride &item) {
                    touched.insert(item.key.owner.segment_id);
                    if (item.key.track.has_value())
                      touched.insert(item.key.track->segment_id);
                  });
  for_each_change(before.junction_marking_overrides,
                  after.junction_marking_overrides,
                  [&touched](const JunctionMarkingOverride &item) {
                    touched.insert(item.source.approach.segment_id);
                    if (item.target.has_value())
                      touched.insert(item.target->approach.segment_id);
                  });
  const auto touch_corridor = [&touched](const RoadCorridor &corridor) {
    for (const DirectedSegmentRef &ref : corridor.segments)
      touched.insert(ref.segment_id);
  };
  const auto carries = [&](const RoadCorridor &corridor) {
    return carries_section_anchor(before, corridor) ||
           carries_section_anchor(after, corridor);
  };
  for_each_change(before.corridors, after.corridors,
                  [&](const RoadCorridor &corridor) {
                    if (carries(corridor))
                      touch_corridor(corridor);
                  });
  for (const RoadCorridor &corridor : before.corridors) {
    if (carries(corridor) &&
        std::any_of(corridor.segments.begin(), corridor.segments.end(),
                    [&touched](const DirectedSegmentRef &ref) {
                      return touched.contains(ref.segment_id);
                    }))
      touch_corridor(corridor);
  }
  return result;
}

Result<bool> finish_segment(const SavedRoadGraph &graph, SegmentPart &part) {
  Result<std::vector<DerivedSegmentLanePath>> lane_paths =
      derive_segment_lane_paths(graph, part.segment);
  if (!lane_paths.ok)
    return Result<bool>::Fail(lane_paths.failure_category, lane_paths.error);
  part.lane_paths = std::move(lane_paths.value);
  Result<std::vector<DerivedMarking>> markings =
      derive_segment_markings(graph, part.segment, part.approaches);
  if (!markings.ok)
    return Result<bool>::Fail(markings.failure_category, markings.error);
  part.markings = std::move(markings.value);
  Result<segment_output> surface = emit_segment_geometry(part.segment);
  if (!surface.ok)
    return Result<bool>::Fail(surface.failure_category, surface.error);
  part.surface = std::move(surface.value);
  Result<SegmentOutline> outline =
      derive_segment_outline(part.segment, part.approaches);
  if (!outline.ok)
    return Result<bool>::Fail(outline.failure_category, outline.error);
  part.outline = std::move(outline.value);
  Result<std::vector<Mesh>> meshes = emit_markings(part.markings);
  if (!meshes.ok)
    return Result<bool>::Fail(meshes.failure_category, meshes.error);
  part.marking_meshes = std::move(meshes.value);
  return Result<bool>::Ok(true);
}

Result<bool> finish_connection(const SavedRoadGraph &graph,
                               const SegmentIndex &segments,
                               ConnectionPart &part) {
  part.connection = part.decided;
  const Result<bool> geometry =
      resolve_connection_geometry(part.connection, segments);
  if (!geometry.ok)
    return geometry;
  Result<TopologyPaths> paths =
      derive_topology_paths(graph, part.connection, segments);
  if (!paths.ok)
    return Result<bool>::Fail(paths.failure_category, paths.error);
  part.paths = std::move(paths.value);
  Result<std::vector<DerivedMarking>> markings = derive_connection_markings(
      graph, part.connection, segments, part.paths.boundary_paths);
  if (!markings.ok)
    return Result<bool>::Fail(markings.failure_category, markings.error);
  part.markings = std::move(markings.value);
  Result<std::vector<Mesh>> meshes = emit_connection_geometry(part.connection);
  if (!meshes.ok)
    return Result<bool>::Fail(meshes.failure_category, meshes.error);
  part.meshes = std::move(meshes.value);
  part.outline = derive_connection_outline(part.connection, part.meshes);
  meshes = emit_markings(part.markings);
  if (!meshes.ok)
    return Result<bool>::Fail(meshes.failure_category, meshes.error);
  part.marking_meshes = std::move(meshes.value);
  return Result<bool>::Ok(true);
}

template <typename T, typename Part>
void share(SharedList<T> &list, const std::shared_ptr<const Part> &part,
           const T &item) {
  list.push_back(std::shared_ptr<const T>(part, &item));
}

template <typename T, typename Part>
void share(SharedList<T> &list, const std::shared_ptr<const Part> &part,
           const std::vector<T> &items) {
  for (const T &item : items)
    share(list, part, item);
}

} // namespace

// The only entry point that turns the authoritative graph into derived state.
// Nothing is published until every step succeeded.
Result<GeneratedRoad> generate_road(const SavedRoadGraph &graph,
                                    const PreviousRoad *previous) {
  using Out = Result<GeneratedRoad>;
  const Touched touched =
      previous == nullptr ? Touched{} : find_touched(previous->graph, graph);
  std::unordered_map<RoadSegmentId, DerivedSegment> derived_shapes{};
  SegmentIndex shapes{};
  for (const RoadSegment &source : graph.segments) {
    if (previous != nullptr && !touched.segments.contains(source.id)) {
      const auto kept = previous->parts.segments.find(source.id);
      if (kept != previous->parts.segments.end()) {
        shapes.emplace(source.id, &kept->second->shape);
        continue;
      }
    }
    Result<DerivedSegment> shape = derive_segment_shape(graph, source);
    if (!shape.ok)
      return Out::Fail(shape.failure_category, shape.error);
    shapes.emplace(source.id,
                   &derived_shapes.emplace(source.id, std::move(shape.value))
                        .first->second);
  }

  std::vector<ResolvedConnection> connections{};
  for (const NodeIncidence &incidence : derive_node_incidence(graph)) {
    const ConnectionPart *kept = nullptr;
    if (previous != nullptr && !touched.nodes.contains(incidence.node_id)) {
      const auto found = previous->parts.connections.find(incidence.node_id);
      if (found != previous->parts.connections.end())
        kept = found->second.get();
    }
    if (kept != nullptr &&
        kept->alone.approaches.size() == incidence.endpoints.size() &&
        std::none_of(incidence.endpoints.begin(), incidence.endpoints.end(),
                     [&touched](const NodeEndpoint &endpoint) {
                       return touched.segments.contains(endpoint.segment_id);
                     })) {
      connections.push_back(kept->alone);
      continue;
    }
    Result<std::optional<ResolvedConnection>> resolved =
        resolve_connection(graph, incidence, shapes);
    if (!resolved.ok)
      return Out::Fail(resolved.failure_category, resolved.error);
    if (resolved.value.has_value())
      connections.push_back(std::move(*resolved.value));
  }
  std::vector<ResolvedConnection> alone = connections;
  Result<bool> step = fit_short_segment_gates(graph, shapes, connections);
  if (step.ok)
    step = resolve_approach_marks(graph, shapes, connections);
  if (step.ok)
    step = validate_transition_strip_actions(graph);
  if (step.ok)
    step = validate_topology_connections(graph, connections);
  if (step.ok)
    step = validate_marking_mapping(graph, connections);
  if (!step.ok)
    return Out::Fail(step.failure_category, step.error);

  std::unordered_map<RoadSegmentId, std::vector<ResolvedApproach>> approaches{};
  for (const ResolvedConnection &connection : connections) {
    for (const ResolvedApproach &approach : connection.approaches)
      approaches[approach.key.segment_id].push_back(approach);
  }

  RoadParts parts{};
  std::unordered_map<RoadSegmentId, SegmentPart> fresh{};
  for (const RoadSegment &source : graph.segments) {
    if (!derived_shapes.contains(source.id)) {
      const auto kept = previous->parts.segments.find(source.id);
      if (kept->second->approaches == approaches[source.id]) {
        parts.segments.emplace(source.id, kept->second);
        continue;
      }
    }
    SegmentPart part{};
    part.approaches = std::move(approaches[source.id]);
    part.shape = *shapes.at(source.id);
    fresh.emplace(source.id, std::move(part));
  }
  std::vector<const RoadCorridor *> carrying{};
  for (const RoadCorridor &corridor : graph.corridors) {
    if (!carries_section_anchor(graph, corridor))
      continue;
    if (std::none_of(corridor.segments.begin(), corridor.segments.end(),
                     [&fresh](const DirectedSegmentRef &ref) {
                       return fresh.contains(ref.segment_id);
                     }))
      continue;
    carrying.push_back(&corridor);
    for (const DirectedSegmentRef &ref : corridor.segments) {
      const auto kept = parts.segments.find(ref.segment_id);
      if (kept == parts.segments.end())
        continue;
      SegmentPart part{};
      part.shape = kept->second->shape;
      part.approaches = kept->second->approaches;
      fresh.emplace(ref.segment_id, std::move(part));
      parts.segments.erase(kept);
    }
  }

  std::unordered_map<RoadSegmentId, DerivedSegment *> uncarried{};
  for (const RoadSegment &source : graph.segments) {
    const auto found = fresh.find(source.id);
    if (found == fresh.end())
      continue;
    SegmentPart &part = found->second;
    Result<DerivedSegment> segment =
        derive_segment_sections(graph, part.shape, part.approaches);
    if (!segment.ok)
      return Out::Fail(segment.failure_category, segment.error);
    part.segment = std::move(segment.value);
    uncarried.emplace(source.id, &part.segment);
  }
  for (const RoadCorridor *corridor : carrying) {
    step = carry_section_anchor(graph, *corridor, uncarried);
    if (!step.ok)
      return Out::Fail(step.failure_category, step.error);
  }

  GeneratedRoad road{};
  DerivedRoad &derived = road.derived;
  SegmentIndex segments{};
  for (const RoadSegment &source : graph.segments) {
    const auto found = fresh.find(source.id);
    if (found != fresh.end()) {
      step = finish_segment(graph, found->second);
      if (!step.ok)
        return Out::Fail(step.failure_category, step.error);
      parts.segments.emplace(source.id, std::make_shared<const SegmentPart>(
                                            std::move(found->second)));
    }
    const std::shared_ptr<const SegmentPart> &part =
        parts.segments.at(source.id);
    segments.emplace(source.id, &part->segment);
    share(derived.segments, part, part->segment);
    share(derived.segment_lane_paths, part, part->lane_paths);
    share(derived.markings, part, part->markings);
    share(derived.segment_meshes, part, part->surface.surface_meshes);
    share(derived.marking_meshes, part, part->marking_meshes);
    if (!part->outline.footprint.pieces.empty())
      share(derived.footprints, part, part->outline.footprint);
    share(derived.edges, part, part->outline.edges);
  }

  for (std::size_t index = 0; index < connections.size(); ++index) {
    ResolvedConnection &connection = connections[index];
    std::shared_ptr<const ConnectionPart> part{};
    if (previous != nullptr && !touched.nodes.contains(connection.node_id)) {
      const auto kept = previous->parts.connections.find(connection.node_id);
      if (kept != previous->parts.connections.end() &&
          kept->second->decided == connection &&
          std::none_of(connection.approaches.begin(),
                       connection.approaches.end(),
                       [&fresh](const ResolvedApproach &approach) {
                         return fresh.contains(approach.key.segment_id);
                       }))
        part = kept->second;
    }
    if (part == nullptr) {
      ConnectionPart made{};
      made.alone = std::move(alone[index]);
      made.decided = std::move(connection);
      step = finish_connection(graph, segments, made);
      if (!step.ok)
        return Out::Fail(step.failure_category, step.error);
      part = std::make_shared<const ConnectionPart>(std::move(made));
    }
    share(derived.connections, part, part->connection);
    share(derived.lane_paths, part, part->paths.lane_paths);
    share(derived.boundary_paths, part, part->paths.boundary_paths);
    share(derived.separation_areas, part, part->paths.separation_areas);
    if (!part->outline.footprint.pieces.empty())
      share(derived.footprints, part, part->outline.footprint);
    share(derived.corner_edges, part, part->outline.edges);
    share(derived.markings, part, part->markings);
    share(part->connection.kind == NodeConnectionKind::kJunction
              ? derived.junction_meshes
              : derived.connection_meshes,
          part, part->meshes);
    share(derived.marking_meshes, part, part->marking_meshes);
    parts.connections.emplace(part->connection.node_id, part);
  }
  road.parts = std::make_shared<const RoadParts>(std::move(parts));
  return Out::Ok(std::move(road));
}

Result<DerivedRoad> generate_road(const SavedRoadGraph &graph) {
  Result<GeneratedRoad> road = generate_road(graph, nullptr);
  return road.ok ? Result<DerivedRoad>::Ok(std::move(road.value.derived))
                 : Result<DerivedRoad>::Fail(road.failure_category, road.error);
}

} // namespace city::road::generation
