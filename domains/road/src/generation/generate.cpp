#include "generation.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_set>

#include "../lookup.hpp"
#include "overpass.hpp"

namespace city::road::generation {
namespace {

struct Touched {
  std::set<RoadNodeId> nodes{};
  std::set<RoadSegmentId> segments{};
  std::set<RoadAreaId> areas{};
};

// What the edit itself changed, which is everything where there was nothing.
Touched find_touched(const SavedRoadGraph &before,
                     const SavedRoadGraph &after) {
  Touched touched{};
  const auto each = [](auto visit) {
    return [visit](const auto *old, const auto *now) {
      if (old != nullptr)
        visit(*old);
      if (now != nullptr)
        visit(*now);
    };
  };
  const auto node = [&touched](RoadNodeId id) { touched.nodes.insert(id); };
  const auto segment = [&touched](RoadSegmentId id) {
    touched.segments.insert(id);
  };
  after.nodes.for_each_change(
      before.nodes, each([&](const RoadNode &item) { node(item.id); }));
  after.segments.for_each_change(
      before.segments, each([&](const RoadSegment &item) {
        segment(item.id);
      }));
  after.connection_policy_overrides.for_each_change(
      before.connection_policy_overrides,
      each([&](const NodeConnectionPolicyOverride &item) {
        node(item.node_id);
      }));
  after.approach_geometry_overrides.for_each_change(
      before.approach_geometry_overrides,
      each([&](const ApproachGeometryOverride &item) {
        node(item.key.node_id);
      }));
  const auto owned =
      each([&](const auto &item) { segment(item.owner_segment_id); });
  after.manual_lines.for_each_change(before.manual_lines, owned);
  after.manual_areas.for_each_change(before.manual_areas, owned);
  after.side_overrides.for_each_change(
      before.side_overrides,
      each([&](const SideOverride &item) { segment(item.segment_id); }));
  // The end of a road is open only where it runs into an area.
  after.areas.for_each_change(
      before.areas, each([&](const RoadArea &item) {
        touched.areas.insert(item.id);
        for (const AreaPoint &point : item.outline.points)
          for (const RoadNodeId id : point.mouths)
            node(id);
      }));
  const auto ends = each([&](const auto &item) {
    segment(item.source.segment_id);
    segment(item.target.segment_id);
  });
  after.lane_connections.for_each_change(before.lane_connections, ends);
  after.boundary_continuations.for_each_change(before.boundary_continuations,
                                               ends);
  after.auto_marking_overrides.for_each_change(
      before.auto_marking_overrides,
      each([&](const AutoMarkingOverride &item) {
        segment(item.key.owner.segment_id);
        if (item.key.owner.node_id != 0)
          node(item.key.owner.node_id);
        if (item.key.track.has_value())
          segment(item.key.track->segment_id);
      }));
  after.junction_marking_overrides.for_each_change(
      before.junction_marking_overrides,
      each([&](const JunctionMarkingOverride &item) {
        node(item.node_id);
        segment(item.source.approach.segment_id);
        if (item.target.has_value())
          segment(item.target->approach.segment_id);
      }));

  // A rule nobody used until now has no other users to look for.
  std::unordered_set<std::uint64_t> rules{};
  const auto edited = [&rules](const auto *old, const auto *) {
    if (old != nullptr)
      rules.insert(old->id);
  };
  after.layout_templates.for_each_change(before.layout_templates, edited);
  after.transitions.for_each_change(before.transitions, edited);
  if (!rules.empty()) {
    for (const RoadLayoutTransition &item : after.transitions) {
      if (rules.contains(item.from_template) ||
          rules.contains(item.to_template))
        rules.insert(item.id);
    }
    for (const RoadSegment &item : after.segments) {
      if (rules.contains(item.layout_template) ||
          (item.transition.has_value() && rules.contains(*item.transition)))
        segment(item.id);
    }
    for (const RoadArea &item : after.areas) {
      if (rules.contains(item.outline.edge_template) ||
          std::ranges::any_of(item.islands, [&rules](const AreaRing &island) {
            return rules.contains(island.edge_template);
          }))
        touched.areas.insert(item.id);
    }
  }

  const auto touch_carried = [&](const SavedRoadGraph &graph,
                                 const RoadCorridor &corridor) {
    if (!carries_section_anchor(graph, corridor))
      return;
    for (const DirectedSegmentRef &ref : corridor.segments)
      segment(ref.segment_id);
  };
  after.corridors.for_each_change(
      before.corridors, [&](const RoadCorridor *old, const RoadCorridor *now) {
        if (old != nullptr)
          touch_carried(before, *old);
        if (now != nullptr)
          touch_carried(after, *now);
      });
  for (const RoadNodeId id : touched.nodes) {
    for (const SavedRoadGraph *graph : {&before, &after}) {
      for (const RoadSegment *item : graph->segments.referring(id))
        segment(item->id);
    }
  }
  touched.segments.erase(0);
  return touched;
}

// Stands in for the outline where the road does not lie on the ground.
template <typename Part>
void lift_off_ground(const RoadStructure &structure, Part &part) {
  if (structure.kind == StructureKind::kCutting) {
    part.outline.footprint.walled = true;
    return;
  }
  RoadFootprint ground{};
  ground.segment_id = part.outline.footprint.segment_id;
  ground.node_id = part.outline.footprint.node_id;
  if (structure.kind == StructureKind::kElevated)
    ground.ceilings = part.structure.ceilings;
  part.ground = std::move(ground);
  part.outline.edges.clear();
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
  Result<std::vector<WearMesh>> wear = derive_segment_wear(graph, part.segment);
  if (!wear.ok)
    return Result<bool>::Fail(wear.failure_category, wear.error);
  part.wear = std::move(wear.value);
  Result<segment_output> surface = emit_segment_geometry(part.segment);
  if (!surface.ok)
    return Result<bool>::Fail(surface.failure_category, surface.error);
  part.surface = std::move(surface.value);
  Result<SegmentOutline> outline =
      derive_segment_outline(graph, part.segment, part.approaches);
  if (!outline.ok)
    return Result<bool>::Fail(outline.failure_category, outline.error);
  part.outline = std::move(outline.value);
  if (const RoadStructure *structure = graph.structures.find(
          graph.segments.find(part.segment.id)->structure)) {
    Result<StructureOutput> made =
        derive_segment_structure(*structure, part.segment, part.approaches);
    if (!made.ok)
      return Result<bool>::Fail(made.failure_category, made.error);
    part.structure = std::move(made.value);
    lift_off_ground(*structure, part);
  }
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
      resolve_connection_geometry(graph, part.connection, segments);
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
  Result<std::vector<WearMesh>> wear =
      derive_connection_wear(graph, part.connection, segments, part.meshes);
  if (!wear.ok)
    return Result<bool>::Fail(wear.failure_category, wear.error);
  part.wear = std::move(wear.value);
  if (const Result<bool> crossed = derive_crossing_mark(graph, part.connection, segments, part.meshes, part.markings);
      !crossed.ok)
    return crossed;
  part.outline = derive_connection_outline(graph, part.connection, part.meshes);
  if (part.connection.through.has_value() &&
      !part.connection.through->island_strips.empty()) {
    ConnectionGeometry islands{};
    islands.surface_strips = part.connection.through->island_strips;
    meshes = emit_connection(islands);
    if (!meshes.ok)
      return Result<bool>::Fail(meshes.failure_category, meshes.error);
    std::ranges::move(meshes.value, std::back_inserter(part.meshes));
  }
  if (const RoadStructure *structure =
          graph.structures.find(part.connection.structure)) {
    part.structure = derive_connection_structure(*structure, part.connection,
                                                 part.outline.footprint);
    lift_off_ground(*structure, part);
  }
  meshes = emit_markings(part.markings);
  if (!meshes.ok)
    return Result<bool>::Fail(meshes.failure_category, meshes.error);
  part.marking_meshes = std::move(meshes.value);
  return Result<bool>::Ok(true);
}

} // namespace

// The only entry point that turns the authoritative graph into derived state.
// Nothing is published until every step succeeded.
Result<GeneratedRoad> generate_road(const SavedRoadGraph &graph,
                                    const PreviousRoad *previous) {
  using Out = Result<GeneratedRoad>;
  const auto fail = [](const auto &step) {
    return Out::Fail(step.failure_category, step.error);
  };
  GeneratedRoad road{};
  RoadParts parts{};
  if (previous != nullptr) {
    road.derived = previous->derived;
    parts = previous->parts;
  }
  const DerivedRoad *const kept =
      previous == nullptr ? nullptr : &previous->derived;
  const Touched touched = find_touched(
      previous == nullptr ? SavedRoadGraph{} : previous->graph, graph);

  std::unordered_map<RoadSegmentId, DerivedSegment> made_shapes{};
  std::set<RoadNodeId> changed_nodes = touched.nodes;
  for (const RoadSegmentId id : touched.segments) {
    for (const SavedRoadGraph *version :
         {previous == nullptr ? nullptr : &previous->graph, &graph}) {
      const RoadSegment *source =
          version == nullptr ? nullptr : version->segments.find(id);
      if (source != nullptr)
        changed_nodes.insert({source->node_a, source->node_b});
    }
    const RoadSegment *source = graph.segments.find(id);
    if (source == nullptr)
      continue;
    Result<DerivedSegment> shape = derive_segment_shape(graph, *source);
    if (!shape.ok)
      return fail(shape);
    made_shapes.emplace(id, std::move(shape.value));
    for (const Result<bool> &step :
         {validate_transition_strip_actions(graph, *source),
          validate_marking_mapping(graph, *source)}) {
      if (!step.ok)
        return fail(step);
    }
  }
  const SegmentIndex shapes{kept, &made_shapes};

  const auto beside = [&graph](const std::set<RoadNodeId> &nodes,
                               std::set<RoadSegmentId> *segments) {
    std::set<RoadNodeId> reached = nodes;
    for (const RoadNodeId id : nodes) {
      for (const RoadSegment *segment : graph.segments.referring(id)) {
        reached.insert({segment->node_a, segment->node_b});
        if (segments != nullptr)
          segments->insert(segment->id);
      }
    }
    return reached;
  };
  // A setback or a mark gives way to those at the other end of the same
  // segment, so what is decided here depends on the next nodes and no further.
  const std::set<RoadNodeId> reached = beside(changed_nodes, nullptr);
  std::set<RoadSegmentId> between{};
  const std::set<RoadNodeId> considered = beside(reached, &between);

  std::map<RoadNodeId, ResolvedConnection> alone{};
  std::vector<ResolvedConnection> connections{};
  for (const RoadNodeId id : considered) {
    if (!changed_nodes.contains(id)) {
      if (const auto *row = parts.connections.find(id))
        connections.push_back(row->part->alone);
      continue;
    }
    if (!graph.nodes.contains(id))
      continue;
    Result<std::optional<ResolvedConnection>> resolved =
        resolve_connection(graph, derive_node_incidence(graph, id), shapes);
    if (!resolved.ok)
      return fail(resolved);
    if (!resolved.value.has_value())
      continue;
    alone.emplace(id, *resolved.value);
    connections.push_back(std::move(*resolved.value));
  }
  Result<bool> step =
      fit_short_segment_gates(graph, between, shapes, connections);
  if (step.ok)
    step = resolve_through_roads(graph, shapes, connections);
  if (step.ok)
    step = resolve_approach_marks(graph, shapes, connections);
  if (!step.ok)
    return fail(step);

  std::map<RoadNodeId, ResolvedConnection> decided{};
  for (ResolvedConnection &connection : connections) {
    if (reached.contains(connection.node_id))
      decided.emplace(connection.node_id, std::move(connection));
  }
  for (const RoadNodeId id : reached) {
    const auto found = decided.find(id);
    const bool junction = found != decided.end() &&
                          found->second.kind == NodeConnectionKind::kJunction;
    for (const JunctionMarkingOverride *item :
         graph.junction_marking_overrides.referring(id)) {
      if (item->action == JunctionMarkingAction::kConnectToApproach &&
          !junction)
        return Out::Fail(CommitFailureCategory::kNotImplemented,
                         "junction marking override has no junction");
    }
  }
  for (const RoadSegmentId id : between) {
    const auto connected = [&](RoadNodeId node) {
      return reached.contains(node) ? decided.contains(node)
                                    : parts.connections.contains(node);
    };
    for (const LaneConnection *item : graph.lane_connections.referring(id)) {
      if (!connected(internal::find_lane_endpoint(graph, item->source).node_id))
        return Out::Fail(
            CommitFailureCategory::kInternalError,
            "lane connection path input is missing from resolved road");
    }
    for (const BoundaryContinuation *item :
         graph.boundary_continuations.referring(id)) {
      if (!connected(
              internal::find_boundary_endpoint(graph, item->source).node_id))
        return Out::Fail(
            CommitFailureCategory::kInternalError,
            "boundary continuation path input is missing from resolved road");
    }
  }

  std::map<RoadSegmentId, SegmentPart> fresh{};
  for (const RoadSegmentId id : between) {
    const RoadSegment &source = *graph.segments.find(id);
    std::vector<ResolvedApproach> approaches{};
    for (const RoadNodeId node : std::set{source.node_a, source.node_b}) {
      const ResolvedConnection *connection = nullptr;
      if (const auto found = decided.find(node); found != decided.end()) {
        connection = &found->second;
      } else if (!reached.contains(node)) {
        const auto *row = parts.connections.find(node);
        connection = row == nullptr ? nullptr : &row->part->decided;
      }
      if (connection == nullptr)
        continue;
      for (const ResolvedApproach &approach : connection->approaches) {
        if (approach.key.segment_id == id)
          approaches.push_back(approach);
      }
    }
    const auto *row = parts.segments.find(id);
    if (!touched.segments.contains(id) && row != nullptr &&
        row->part->approaches == approaches)
      continue;
    SegmentPart part{};
    part.approaches = std::move(approaches);
    part.shape = touched.segments.contains(id) ? made_shapes.at(id)
                                               : row->part->shape;
    fresh.emplace(id, std::move(part));
  }
  // A corridor that carried an anchor until now has to let go of it as well.
  std::set<RoadCorridorId> carrying{};
  std::set<RoadCorridorId> carried{};
  std::set<RoadSegmentId> remade = touched.segments;
  for (const auto &[id, part] : fresh)
    remade.insert(id);
  for (const RoadSegmentId id : remade) {
    for (const RoadCorridor *corridor : graph.corridors.referring(id)) {
      if (!carrying.contains(corridor->id) &&
          carries_section_anchor(graph, *corridor))
        carrying.insert(corridor->id);
    }
    if (previous == nullptr)
      continue;
    for (const RoadCorridor *corridor :
         previous->graph.corridors.referring(id)) {
      if (!carried.contains(corridor->id) &&
          carries_section_anchor(previous->graph, *corridor))
        carried.insert(corridor->id);
    }
  }
  carried.insert(carrying.begin(), carrying.end());
  for (const RoadCorridorId id : carried) {
    const RoadCorridor *corridor = graph.corridors.find(id);
    if (corridor == nullptr)
      continue;
    for (const DirectedSegmentRef &ref : corridor->segments) {
      if (fresh.contains(ref.segment_id))
        continue;
      const SegmentPart &before = *parts.segments.find(ref.segment_id)->part;
      SegmentPart part{};
      part.shape = before.shape;
      part.approaches = before.approaches;
      fresh.emplace(ref.segment_id, std::move(part));
    }
  }

  std::unordered_map<RoadSegmentId, DerivedSegment *> uncarried{};
  for (auto &[id, part] : fresh) {
    Result<DerivedSegment> segment =
        derive_segment_sections(graph, part.shape, part.approaches);
    if (!segment.ok)
      return fail(segment);
    part.segment = std::move(segment.value);
    uncarried.emplace(id, &part.segment);
  }
  for (const RoadCorridorId id : carrying) {
    step = carry_section_anchor(graph, *graph.corridors.find(id), uncarried);
    if (!step.ok)
      return fail(step);
  }

  DerivedRoad &derived = road.derived;
  const auto put = [](auto &list, PartOwner owner, const auto &part,
                      const auto &items) {
    list.put(owner, part, items.data(), items.size());
  };
  const auto put_one = [](auto &list, PartOwner owner, const auto &part,
                          const auto &item, bool present) {
    list.put(owner, part, &item, present ? 1 : 0);
  };
  const auto put_ground = [&](PartOwner owner, const auto &part) {
    const RoadFootprint &ground =
        part->ground.has_value() ? *part->ground : part->outline.footprint;
    put_one(derived.footprints, owner, part, ground,
            !ground.pieces.empty() || !ground.ceilings.empty());
  };
  const auto drop = [&derived](PartOwner owner) {
    derived.segments.erase(owner);
    derived.connections.erase(owner);
    derived.segment_lane_paths.erase(owner);
    derived.lane_paths.erase(owner);
    derived.boundary_paths.erase(owner);
    derived.separation_areas.erase(owner);
    derived.markings.erase(owner);
    derived.segment_meshes.erase(owner);
    derived.connection_meshes.erase(owner);
    derived.junction_meshes.erase(owner);
    derived.marking_meshes.erase(owner);
    derived.structure_meshes.erase(owner);
    derived.wear_meshes.erase(owner);
    derived.footprints.erase(owner);
    derived.edges.erase(owner);
    derived.corner_edges.erase(owner);
    derived.areas.erase(owner);
    derived.area_meshes.erase(owner);
  };
  for (const RoadSegmentId id : touched.segments) {
    if (graph.segments.contains(id))
      continue;
    drop({PartOwner::Kind::kSegment, id});
    parts.segments.erase(id);
  }
  SegmentIndex segments{kept, nullptr};
  for (auto &[id, unfinished] : fresh) {
    step = finish_segment(graph, unfinished);
    if (!step.ok)
      return fail(step);
    const auto part =
        std::make_shared<const SegmentPart>(std::move(unfinished));
    const PartOwner owner{PartOwner::Kind::kSegment, id};
    parts.segments.put({id, part});
    segments.put(id, &part->segment);
    road.made.push_back(owner);
    put_one(derived.segments, owner, part, part->segment, true);
    put(derived.segment_lane_paths, owner, part, part->lane_paths);
    put(derived.markings, owner, part, part->markings);
    put(derived.segment_meshes, owner, part, part->surface.surface_meshes);
    put(derived.marking_meshes, owner, part, part->marking_meshes);
    put(derived.structure_meshes, owner, part, part->structure.meshes);
    put(derived.wear_meshes, owner, part, part->wear);
    put_ground(owner, part);
    put(derived.edges, owner, part, part->outline.edges);
  }

  std::set<RoadNodeId> rebuilt = reached;
  for (const auto &[id, part] : fresh) {
    const RoadSegment &source = *graph.segments.find(id);
    rebuilt.insert({source.node_a, source.node_b});
  }
  for (const RoadNodeId id : rebuilt) {
    const PartOwner owner{PartOwner::Kind::kConnection, id};
    const auto *row = parts.connections.find(id);
    const std::shared_ptr<const ConnectionPart> before =
        row == nullptr ? nullptr : row->part;
    ConnectionPart made{};
    if (reached.contains(id)) {
      const auto found = decided.find(id);
      if (found == decided.end()) {
        drop(owner);
        parts.connections.erase(id);
        continue;
      }
      made.decided = std::move(found->second);
      const auto resolved = alone.find(id);
      made.alone = resolved == alone.end() ? before->alone
                                           : std::move(resolved->second);
    } else {
      if (before == nullptr)
        continue;
      made.alone = before->alone;
      made.decided = before->decided;
    }
    if (before != nullptr && !touched.nodes.contains(id) &&
        before->decided == made.decided &&
        std::ranges::none_of(made.decided.approaches,
                             [&fresh](const ResolvedApproach &approach) {
                               return fresh.contains(approach.key.segment_id);
                             }))
      continue;
    step = finish_connection(graph, segments, made);
    if (!step.ok)
      return fail(step);
    const auto part = std::make_shared<const ConnectionPart>(std::move(made));
    parts.connections.put({id, part});
    road.made.push_back(owner);
    const bool junction =
        part->connection.kind == NodeConnectionKind::kJunction;
    put_one(derived.connections, owner, part, part->connection, true);
    put(derived.lane_paths, owner, part, part->paths.lane_paths);
    put(derived.boundary_paths, owner, part, part->paths.boundary_paths);
    put(derived.separation_areas, owner, part, part->paths.separation_areas);
    put(derived.structure_meshes, owner, part, part->structure.meshes);
    put_ground(owner, part);
    put(derived.corner_edges, owner, part, part->outline.edges);
    put(derived.markings, owner, part, part->markings);
    derived.junction_meshes.erase(owner);
    derived.connection_meshes.erase(owner);
    put(junction ? derived.junction_meshes : derived.connection_meshes, owner,
        part, part->meshes);
    put(derived.wear_meshes, owner, part, part->wear);
    put(derived.marking_meshes, owner, part, part->marking_meshes);
  }
  std::set<RoadAreaId> areas = touched.areas;
  for (const RoadNodeId id : rebuilt) {
    for (const RoadArea *area : graph.areas.referring(id))
      areas.insert(area->id);
  }
  for (const RoadAreaId id : areas) {
    const PartOwner owner{PartOwner::Kind::kArea, id};
    const RoadArea *area = graph.areas.find(id);
    if (area == nullptr) {
      drop(owner);
      continue;
    }
    Result<AreaPart> made = derive_area(graph, *area, segments);
    if (!made.ok)
      return fail(made);
    const auto part = std::make_shared<const AreaPart>(std::move(made.value));
    road.made.push_back(owner);
    put_one(derived.areas, owner, part, part->area, true);
    put(derived.area_meshes, owner, part, part->meshes);
    put(derived.markings, owner, part, part->markings);
    put(derived.marking_meshes, owner, part, part->marking_meshes);
    put_one(derived.footprints, owner, part, part->footprint,
            !part->footprint.pieces.empty());
  }
  step = update_overpasses(graph, previous == nullptr ? RoadParts{} : previous->parts,
                           parts, derived);
  if (!step.ok)
    return fail(step);
  road.parts = std::make_shared<const RoadParts>(std::move(parts));
  road.segments = std::move(between);
  road.segments.insert(touched.segments.begin(), touched.segments.end());
  road.nodes = std::move(rebuilt);
  return Out::Ok(std::move(road));
}

Result<DerivedRoad> generate_road(const SavedRoadGraph &graph) {
  Result<GeneratedRoad> road = generate_road(graph, nullptr);
  return road.ok ? Result<DerivedRoad>::Ok(std::move(road.value.derived))
                 : Result<DerivedRoad>::Fail(road.failure_category, road.error);
}

} // namespace city::road::generation
