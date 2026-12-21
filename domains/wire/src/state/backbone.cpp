#include "city/wire/core_state.hpp"
#include "city/wire/core_view.hpp"
#include "city/wire/coord_utils.hpp"
#include "city/wire/support/numeric_tolerances.hpp"

#include "../support/instrumentation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace city::wire {

void CoreState::fill_backbone_row_routes(BackboneIndex& index, const SavedBackboneGraph& graph) {
  const auto edge_of_bundle = [&](ObjectId edge_bundle_id) {
    const auto held = index.edge_bundle_positions.find(edge_bundle_id);
    return held == index.edge_bundle_positions.end() || held->second >= graph.edge_bundles.size()
               ? kInvalidObjectId
               : graph.edge_bundles[held->second].edge_id;
  };
  const auto root_of = [&](ObjectId edge_id) {
    ObjectId root = edge_id;
    for (auto held = index.row_route_parent.find(root);
         held != index.row_route_parent.end() && held->second != root;
         held = index.row_route_parent.find(root)) {
      root = held->second;
    }
    return root;
  };
  for (const SavedBackboneRowContinuity& continuity : graph.row_continuities) {
    const ObjectId edge_a = edge_of_bundle(continuity.a.edge_bundle_id);
    const ObjectId edge_b = edge_of_bundle(continuity.b.edge_bundle_id);
    if (edge_a == kInvalidObjectId || edge_b == kInvalidObjectId) continue;
    ObjectId root_a = root_of(edge_a);
    ObjectId root_b = root_of(edge_b);
    if (root_a == root_b) continue;
    std::size_t size_a = index.row_route_size.contains(root_a) ? index.row_route_size[root_a] : 1;
    std::size_t size_b = index.row_route_size.contains(root_b) ? index.row_route_size[root_b] : 1;
    if (size_a < size_b) {
      std::swap(root_a, root_b);
      std::swap(size_a, size_b);
    }
    index.row_route_parent[root_a] = root_a;
    index.row_route_parent[root_b] = root_a;
    index.row_route_size[root_a] = size_a + size_b;
  }
}

void CoreState::join_backbone_row_route(ObjectId edge_a, ObjectId edge_b) {
  if (edge_a == kInvalidObjectId || edge_b == kInvalidObjectId) {
    return;
  }
  BackboneIndex& index = runtime_.backbone_index;
  ObjectId root_a = view().backbone_row_route(edge_a);
  ObjectId root_b = view().backbone_row_route(edge_b);
  if (root_a == root_b) {
    return;
  }
  const std::size_t size_a = index.row_route_size.contains(root_a) ? index.row_route_size[root_a] : 1;
  const std::size_t size_b = index.row_route_size.contains(root_b) ? index.row_route_size[root_b] : 1;
  if (size_a < size_b) {
    std::swap(root_a, root_b);
  }
  record_index(&BackboneIndex::row_route_parent, root_a);
  record_index(&BackboneIndex::row_route_parent, root_b);
  record_index(&BackboneIndex::row_route_size, root_a);
  index.row_route_parent[root_a] = root_a;
  index.row_route_parent[root_b] = root_a;
  index.row_route_size[root_a] = size_a + size_b;
}

SavedBackboneNode* CoreState::saved_backbone_node(ObjectId node_id) {
  const auto held = runtime_.backbone_index.node_positions.find(node_id);
  if (held == runtime_.backbone_index.node_positions.end() ||
      held->second >= authoritative_.backbone.nodes.size()) {
    return nullptr;
  }
  return &authoritative_.backbone.nodes[held->second];
}

const SavedBackboneNode* CoreState::saved_backbone_node(ObjectId node_id) const {
  const auto held = runtime_.backbone_index.node_positions.find(node_id);
  if (held == runtime_.backbone_index.node_positions.end() ||
      held->second >= authoritative_.backbone.nodes.size()) {
    return nullptr;
  }
  return &authoritative_.backbone.nodes[held->second];
}

ObjectId CoreState::save_backbone_node(ObjectId pole_id, const Vec3d& position, SupportKind support_kind,
                                       ObjectId source_edge_node_a, ObjectId source_edge_node_b,
                                       double source_edge_t, std::vector<SupportNodeBundleMode> bundle_modes) {
  if (pole_id != kInvalidObjectId) {
    const auto existing = runtime_.backbone_index.pole_node.find(pole_id);
    if (existing != runtime_.backbone_index.pole_node.end()) {
      return existing->second;
    }
  }

  SavedBackboneNode node{};
  node.node_id = identity_.id_generator.next();
  node.pole_id = pole_id;
  node.support_kind = (pole_id != kInvalidObjectId) ? SupportKind::kPole : support_kind;
  node.position = position;
  node.has_source_edge =
      pole_id == kInvalidObjectId && source_edge_node_a != kInvalidObjectId && source_edge_node_b != kInvalidObjectId;
  node.source_edge_node_a = node.has_source_edge ? source_edge_node_a : kInvalidObjectId;
  node.source_edge_node_b = node.has_source_edge ? source_edge_node_b : kInvalidObjectId;
  node.source_edge_t = node.has_source_edge ? source_edge_t : 0.0;
  if (node.support_kind == SupportKind::kExternal) {
    node.bundle_modes = std::move(bundle_modes);
  }
  authoritative_.backbone.nodes.push_back(node);
  record_index(&BackboneIndex::nodes_by_cell, BackboneNodeCellKey(node.position));
  runtime_.backbone_index.nodes_by_cell[BackboneNodeCellKey(node.position)].push_back(node.node_id);
  if (node.has_source_edge) {
    const BackboneEdgeKey source{std::min(node.source_edge_node_a, node.source_edge_node_b),
                                 std::max(node.source_edge_node_a, node.source_edge_node_b)};
    record_index(&BackboneIndex::nodes_by_source_edge, source);
    runtime_.backbone_index.nodes_by_source_edge[source].push_back(node.node_id);
  }
  record_index(&BackboneIndex::node_positions, node.node_id);
  runtime_.backbone_index.node_positions[node.node_id] =
      authoritative_.backbone.nodes.size() - 1;
  if (pole_id != kInvalidObjectId) {
    record_index(&BackboneIndex::pole_node, pole_id);
    runtime_.backbone_index.pole_node[pole_id] = node.node_id;
  }
  return node.node_id;
}

void CoreState::cache_support_group(SupportGroupDecision decision, LoweredSupportGroupPlacement placement) {
  const LoweredSupportGroupKey key = LoweredSupportGroupKeyFromDecision(decision);
  if (key.owner_pole_id == kInvalidObjectId || key.support_group_id < 0) {
    return;
  }
  record_support_groups();
  runtime_.cache_state.span_layout_cache.support_groups.decision.by_key[key] = decision;
  const LoweredSupportGroupPlacement incoming = placement;
  auto [it, inserted] =
      runtime_.cache_state.span_layout_cache.support_groups.placement.by_key.emplace(key, std::move(placement));
  if (inserted) {
    return;
  }
  LoweredSupportGroupPlacement& existing = it->second;
  if (existing.attachment_worlds.empty()) {
    existing.mount_world = incoming.mount_world;
    existing.tip_world = incoming.tip_world;
  }
  existing.down_offset_m = std::max(existing.down_offset_m, incoming.down_offset_m);
  existing.grouped_port_count = std::max(existing.grouped_port_count, static_cast<int>(existing.attachment_worlds.size()));
  for (const Vec3d& attachment_world : incoming.attachment_worlds) {
    const auto duplicate = std::find_if(existing.attachment_worlds.begin(), existing.attachment_worlds.end(),
                                        [&](const Vec3d& item) {
                                          return Length(item - attachment_world) <= kLengthToleranceM;
                                        });
    if (duplicate == existing.attachment_worlds.end()) {
      existing.attachment_worlds.push_back(attachment_world);
    }
  }
  existing.grouped_port_count = static_cast<int>(existing.attachment_worlds.size());
}

EditResult<bool> CoreState::bind_backbone_node_bundle_modes(
    ObjectId node_id, const std::vector<SupportNodeBundleMode>& bundle_modes) {
  EditResult<bool> out{};
  SavedBackboneNode* node = saved_backbone_node(node_id);
  if (node == nullptr) {
    out.error = "backbone internal: backbone graph: saved node missing for bundle policy";
    return out;
  }
  if (node->support_kind == SupportKind::kExternal) {
    node->bundle_modes = bundle_modes;
  }
  out.ok = true;
  out.value = true;
  return out;
}

EditResult<bool> CoreState::ClearPendingSupportNodes() {
  EditResult<bool> out{};
  const bool changed = !session_.pending_support_nodes.empty();
  session_.pending_support_nodes.clear();
  out.ok = true;
  out.value = changed;
  return out;
}

EditResult<bool> CoreState::bind_backbone_node_path_point_index(ObjectId node_id, int path_point_index) {
  EditResult<bool> out{};
  SavedBackboneNode* node = saved_backbone_node(node_id);
  if (node == nullptr) {
    out.error = "backbone internal: backbone graph: saved node missing for route index";
    return out;
  }
  node->path_point_index = path_point_index;
  out.ok = true;
  out.value = true;
  return out;
}

void CoreState::rebuild_indexes() {
  // Nothing recorded one write at a time can stand in for reading it all back.
  if (index_rollback_.has_value()) index_rollback_->broken = true;
  instrumentation::count_index_rebuild();
  runtime_.connection_index = {};
  runtime_.relation_index = {};
  for (const Port& port : authoritative_.edit_state.ports.items()) {
    index_add(runtime_.relation_index.ports_by_pole, port.owner_pole_id, port.id);
  }
  for (const Anchor& anchor : authoritative_.edit_state.anchors.items()) {
    index_add(runtime_.relation_index.anchors_by_pole, anchor.owner_pole_id, anchor.id);
  }
  for (const Span& span : authoritative_.edit_state.spans.items()) {
    add_span_to_index(span);
  }
  for (const Attachment& attachment : authoritative_.edit_state.attachments.items()) {
    index_add(runtime_.relation_index.attachments_by_span, attachment.span_id, attachment.id);
  }
  rebuild_backbone_index();
}

void CoreState::rebuild_backbone_index() {
  if (index_rollback_.has_value()) index_rollback_->broken = true;
  instrumentation::count_index_rebuild();
  BackboneIndex rebuilt{};
  const SavedBackboneGraph& graph = authoritative_.backbone;
  for (std::size_t position = 0; position < graph.nodes.size(); ++position) {
    const SavedBackboneNode& node = graph.nodes[position];
    if (node.pole_id != kInvalidObjectId) {
      rebuilt.pole_node[node.pole_id] = node.node_id;
    }
    if (node.has_source_edge) {
      rebuilt.nodes_by_source_edge[{std::min(node.source_edge_node_a, node.source_edge_node_b),
                                    std::max(node.source_edge_node_a, node.source_edge_node_b)}]
          .push_back(node.node_id);
    }
    rebuilt.nodes_by_cell[BackboneNodeCellKey(node.position)].push_back(node.node_id);
    rebuilt.node_positions[node.node_id] = position;
  }
  for (std::size_t position = 0; position < graph.edges.size(); ++position) {
    const SavedBackboneEdge& edge = graph.edges[position];
    rebuilt.edge_positions[edge.edge_id] = position;
    index_add(rebuilt.node_edges, edge.node_a, edge.edge_id);
    index_add(rebuilt.node_edges, edge.node_b, edge.edge_id);
    const BackboneEdgeKey key{std::min(edge.node_a, edge.node_b),
                              std::max(edge.node_a, edge.node_b)};
    rebuilt.edge_by_nodes[key] = edge.edge_id;
  }
  for (std::size_t position = 0; position < graph.edge_bundles.size();
       ++position) {
    const SavedBackboneEdgeBundle& edge_bundle = graph.edge_bundles[position];
    index_add(rebuilt.edge_bundles, edge_bundle.edge_id,
              edge_bundle.edge_bundle_id);
    rebuilt.edge_bundle_by_edge_and_bundle[
        {edge_bundle.edge_id, edge_bundle.bundle_id}] =
        edge_bundle.edge_bundle_id;
    rebuilt.edge_bundle_positions[edge_bundle.edge_bundle_id] = position;
    index_add(rebuilt.bundle_edge, edge_bundle.bundle_id,
              edge_bundle.edge_id);
  }
  for (std::size_t index = 0; index < graph.span_bindings.size(); ++index) {
    const SavedBackboneSpanBinding& binding = graph.span_bindings[index];
    index_add(rebuilt.edge_bundle_spans, binding.edge_bundle_id,
              binding.span_id);
    rebuilt.span_edge_bundle[binding.span_id] = binding.edge_bundle_id;
    rebuilt.edge_bundle_span_bindings[binding.edge_bundle_id].push_back(index);
    rebuilt.span_bindings_by_span[binding.span_id].push_back(index);
  }
  for (std::size_t index = 0; index < graph.port_bindings.size(); ++index) {
    const SavedBackbonePortBinding& binding = graph.port_bindings[index];
    rebuilt.edge_bundle_ports[binding.edge_bundle_id].push_back(index);
    rebuilt.port_bindings_by_port[binding.port_id].push_back(index);
    rebuilt.port_bindings_by_node[binding.row_key.node_id].push_back(index);
  }
  for (std::size_t index = 0; index < graph.row_continuities.size(); ++index) {
    rebuilt.row_continuities_by_node[graph.row_continuities[index].node_id].push_back(index);
  }
  fill_backbone_row_routes(rebuilt, graph);
  runtime_.backbone_index = std::move(rebuilt);
}

void CoreState::cleanup_orphan_backbone_skeleton(ChangeSet* change_set) {
  SavedBackboneGraph& graph = authoritative_.backbone;
  std::unordered_set<ObjectId> edges_with_bundles{};
  edges_with_bundles.reserve(graph.edge_bundles.size());
  for (const SavedBackboneEdgeBundle& edge_bundle : graph.edge_bundles) {
    edges_with_bundles.insert(edge_bundle.edge_id);
  }
  graph.edges.erase(
      std::remove_if(graph.edges.begin(), graph.edges.end(),
                     [&](const SavedBackboneEdge& edge) {
                       const bool live = edges_with_bundles.contains(edge.edge_id);
                       if (!live && change_set != nullptr) {
                         add_unique_id(change_set->deleted_ids, edge.edge_id);
                       }
                       return !live;
                     }),
      graph.edges.end());

  std::unordered_set<ObjectId> retained_nodes{};
  for (const SavedBackboneEdge& edge : graph.edges) {
    retained_nodes.insert(edge.node_a);
    retained_nodes.insert(edge.node_b);
  }
  for (const SavedBackboneNode& node : graph.nodes) {
    if (node.pole_id != kInvalidObjectId) retained_nodes.insert(node.node_id);
  }
  for (const SavedBackbonePortBinding& binding : graph.port_bindings) {
    retained_nodes.insert(binding.row_key.node_id);
  }
  for (const SavedBackboneRowContinuity& continuity : graph.row_continuities) {
    retained_nodes.insert(continuity.node_id);
  }
  bool expanded = true;
  while (expanded) {
    expanded = false;
    for (const SavedBackboneNode& node : graph.nodes) {
      if (!retained_nodes.contains(node.node_id) || !node.has_source_edge) {
        continue;
      }
      expanded |= retained_nodes.insert(node.source_edge_node_a).second;
      expanded |= retained_nodes.insert(node.source_edge_node_b).second;
    }
  }
  graph.nodes.erase(
      std::remove_if(graph.nodes.begin(), graph.nodes.end(),
                     [&](const SavedBackboneNode& node) {
                       const bool remove = !retained_nodes.contains(node.node_id);
                       if (remove && change_set != nullptr) {
                         add_unique_id(change_set->deleted_ids, node.node_id);
                       }
                       return remove;
                     }),
      graph.nodes.end());
  rebuild_backbone_index();
}


SavedBackboneEdgeRef CoreState::save_backbone_edge(
    ObjectId node_a, ObjectId node_b, std::size_t route, std::size_t order,
    const Vec3d& dir, double lateral_offset_m) {
  SavedBackboneEdgeRef out{};
  if (node_a == kInvalidObjectId || node_b == kInvalidObjectId || node_a == node_b) {
    return out;
  }
  const BackboneEdgeKey key{std::min(node_a, node_b), std::max(node_a, node_b)};
  if (const auto existing = runtime_.backbone_index.edge_by_nodes.find(key);
      existing != runtime_.backbone_index.edge_by_nodes.end()) {
    const SavedBackboneEdge* edge = view().backbone_edge(existing->second);
    if (edge != nullptr) {
      out.edge_id = edge->edge_id;
      out.node_a = edge->node_a;
      out.node_b = edge->node_b;
    }
    return out;
  }

  SavedBackboneEdge edge{};
  edge.edge_id = identity_.id_generator.next();
  edge.node_a = node_a;
  edge.node_b = node_b;
  edge.route = route;
  edge.order = order;
  edge.dir = dir;
  edge.lateral_offset_m = lateral_offset_m;
  authoritative_.backbone.edges.push_back(edge);
  record_index(&BackboneIndex::edge_positions, edge.edge_id);
  runtime_.backbone_index.edge_positions[edge.edge_id] =
      authoritative_.backbone.edges.size() - 1;
  record_index(&BackboneIndex::node_edges, node_a);
  record_index(&BackboneIndex::node_edges, node_b);
  index_add(runtime_.backbone_index.node_edges, node_a, edge.edge_id);
  index_add(runtime_.backbone_index.node_edges, node_b, edge.edge_id);
  record_index(&BackboneIndex::edge_by_nodes, key);
  runtime_.backbone_index.edge_by_nodes[key] = edge.edge_id;
  out.edge_id = edge.edge_id;
  out.node_a = edge.node_a;
  out.node_b = edge.node_b;
  out.created = true;
  return out;
}

ObjectId CoreState::bind_backbone_bundle(ObjectId edge_id, ObjectId bundle_id, bool edge_forward, std::size_t route,
                                         std::size_t order, const Vec3d& dir) {
  if (edge_id == kInvalidObjectId || bundle_id == kInvalidObjectId) {
    return kInvalidObjectId;
  }
  const BackboneEdgeBundleKey key{edge_id, bundle_id};
  if (const auto existing = runtime_.backbone_index.edge_bundle_by_edge_and_bundle.find(key);
      existing != runtime_.backbone_index.edge_bundle_by_edge_and_bundle.end()) {
    return existing->second;
  }

  SavedBackboneEdgeBundle item{};
  item.edge_bundle_id = identity_.id_generator.next();
  item.edge_id = edge_id;
  item.bundle_id = bundle_id;
  item.edge_forward = edge_forward;
  item.route = route;
  item.order = order;
  item.dir = dir;
  authoritative_.backbone.edge_bundles.push_back(item);
  const std::size_t position = authoritative_.backbone.edge_bundles.size() - 1;
  record_index(&BackboneIndex::edge_bundles, edge_id);
  index_add(runtime_.backbone_index.edge_bundles, edge_id, item.edge_bundle_id);
  record_index(&BackboneIndex::edge_bundle_by_edge_and_bundle, key);
  runtime_.backbone_index.edge_bundle_by_edge_and_bundle.emplace(key, item.edge_bundle_id);
  record_index(&BackboneIndex::edge_bundle_positions, item.edge_bundle_id);
  runtime_.backbone_index.edge_bundle_positions[item.edge_bundle_id] = position;
  record_index(&BackboneIndex::bundle_edge, bundle_id);
  index_add(runtime_.backbone_index.bundle_edge, bundle_id, edge_id);
  return item.edge_bundle_id;
}

EditResult<bool> CoreState::bind_backbone_span(ObjectId edge_bundle_id, std::size_t lane_index, ObjectId span_id) {
  EditResult<bool> out{};
  if (edge_bundle_id == kInvalidObjectId || span_id == kInvalidObjectId) {
    out.error = "backbone invalid input: invalid backbone span binding";
    return out;
  }
  const auto position = runtime_.backbone_index.edge_bundle_positions.find(edge_bundle_id);
  if (position == runtime_.backbone_index.edge_bundle_positions.end() ||
      position->second >= authoritative_.backbone.edge_bundles.size()) {
    out.error = "backbone invalid input: invalid backbone span binding";
    return out;
  }
  SavedBackboneEdgeBundle* found = &authoritative_.backbone.edge_bundles[position->second];
  if (found->edge_bundle_id != edge_bundle_id) {
    out.error = "backbone invalid input: invalid backbone span binding";
    return out;
  }
  const auto existing = runtime_.backbone_index.edge_bundle_span_bindings.find(edge_bundle_id);
  if (existing != runtime_.backbone_index.edge_bundle_span_bindings.end()) {
    for (std::size_t index : existing->second) {
      if (index >= authoritative_.backbone.span_bindings.size()) {
        continue;
      }
      const SavedBackboneSpanBinding& binding = authoritative_.backbone.span_bindings[index];
      if (binding.lane_index == lane_index) {
        out.error = "backbone invalid input: duplicate backbone span binding";
        return out;
      }
    }
  }
  const auto span_existing = runtime_.backbone_index.span_bindings_by_span.find(span_id);
  if (span_existing != runtime_.backbone_index.span_bindings_by_span.end() && !span_existing->second.empty()) {
    out.error = "backbone invalid input: duplicate backbone span binding";
    return out;
  }
  SavedBackboneSpanBinding binding{};
  binding.edge_bundle_id = edge_bundle_id;
  binding.lane_index = lane_index;
  binding.span_id = span_id;
  const std::size_t index = authoritative_.backbone.span_bindings.size();
  authoritative_.backbone.span_bindings.push_back(binding);
  record_index(&BackboneIndex::edge_bundle_spans, binding.edge_bundle_id);
  index_add(runtime_.backbone_index.edge_bundle_spans, binding.edge_bundle_id, binding.span_id);
  record_index(&BackboneIndex::span_edge_bundle, binding.span_id);
  runtime_.backbone_index.span_edge_bundle[binding.span_id] = binding.edge_bundle_id;
  record_index(&BackboneIndex::edge_bundle_span_bindings, edge_bundle_id);
  runtime_.backbone_index.edge_bundle_span_bindings[edge_bundle_id].push_back(index);
  record_index(&BackboneIndex::span_bindings_by_span, span_id);
  runtime_.backbone_index.span_bindings_by_span[span_id].push_back(index);
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::bind_backbone_port(ObjectId edge_bundle_id, const SavedBackboneRowKey& row_key,
                                               std::size_t lane_index, BundleTemplateId bundle_template_id,
                                               PortKind port_kind, PortLayer port_layer, int placement_band_id,
                                               int support_level, int support_group_id,
                                               double layout_yaw_deg, ObjectId port_id) {
  EditResult<bool> out{};
  if (edge_bundle_id == kInvalidObjectId || port_id == kInvalidObjectId || row_key.node_id == kInvalidObjectId ||
      row_key.edge_id == kInvalidObjectId || support_level < 0 ||
      support_group_id < -1 ||
      (support_level > 0 && support_group_id < 0)) {
    out.error = "backbone invalid input: invalid backbone port binding";
    return out;
  }
  const auto existing = runtime_.backbone_index.edge_bundle_ports.find(edge_bundle_id);
  if (existing != runtime_.backbone_index.edge_bundle_ports.end()) {
    for (std::size_t index : existing->second) {
      if (index >= authoritative_.backbone.port_bindings.size()) {
        continue;
      }
      const SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[index];
      if (binding.row_key == row_key && binding.lane_index == lane_index) {
        out.error = "backbone invalid input: duplicate backbone port binding";
        return out;
      }
    }
  }
  const auto port_existing = runtime_.backbone_index.port_bindings_by_port.find(port_id);
  if (port_existing != runtime_.backbone_index.port_bindings_by_port.end()) {
    for (std::size_t index : port_existing->second) {
      if (index >= authoritative_.backbone.port_bindings.size()) {
        continue;
      }
      const SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[index];
      if (binding.bundle_template_id != bundle_template_id || binding.port_kind != port_kind ||
          binding.port_layer != port_layer || binding.placement_band_id != placement_band_id ||
          binding.support_level != support_level || binding.support_group_id != support_group_id ||
          std::abs(NormalizeYawDeg(binding.layout_yaw_deg - layout_yaw_deg)) > kLengthToleranceM) {
        out.error = "backbone invalid input: incompatible backbone port binding";
        return out;
      }
    }
  }

  SavedBackbonePortBinding binding{};
  binding.edge_bundle_id = edge_bundle_id;
  binding.row_key = row_key;
  binding.lane_index = lane_index;
  binding.bundle_template_id = bundle_template_id;
  binding.port_kind = port_kind;
  binding.port_layer = port_layer;
  binding.placement_band_id = placement_band_id;
  binding.support_level = support_level;
  binding.support_group_id = support_group_id;
  binding.layout_yaw_deg = NormalizeYawDeg(layout_yaw_deg);
  binding.port_id = port_id;
  const std::size_t index = authoritative_.backbone.port_bindings.size();
  authoritative_.backbone.port_bindings.push_back(binding);
  record_index(&BackboneIndex::edge_bundle_ports, edge_bundle_id);
  runtime_.backbone_index.edge_bundle_ports[edge_bundle_id].push_back(index);
  record_index(&BackboneIndex::port_bindings_by_node, row_key.node_id);
  runtime_.backbone_index.port_bindings_by_node[row_key.node_id].push_back(index);
  record_index(&BackboneIndex::port_bindings_by_port, port_id);
  runtime_.backbone_index.port_bindings_by_port[port_id].push_back(index);
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::update_backbone_port_binding_frame_exact(
    ObjectId edge_bundle_id, const SavedBackboneRowKey& row_key,
    std::size_t lane_index, double layout_yaw_deg,
    int support_level, int support_group_id, ObjectId port_id,
    const Vec3d& world_position) {
  EditResult<bool> out{};
  out.value = false;
  if (edge_bundle_id == kInvalidObjectId ||
      row_key.node_id == kInvalidObjectId ||
      row_key.edge_id == kInvalidObjectId || port_id == kInvalidObjectId ||
      support_level < 0 || support_group_id < -1 ||
      (support_level > 0 && support_group_id < 0)) {
    out.error = "backbone internal: promoted row frame identity is invalid";
    return out;
  }
  std::size_t match_index = static_cast<std::size_t>(-1);
  for (std::size_t i = 0; i < authoritative_.backbone.port_bindings.size(); ++i) {
    const SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[i];
    if (binding.edge_bundle_id != edge_bundle_id || binding.row_key != row_key ||
        binding.lane_index != lane_index || binding.port_id != port_id) {
      continue;
    }
    if (match_index != static_cast<std::size_t>(-1)) {
      out.error = "backbone unsupported: ambiguous exact promoted open row binding";
      return out;
    }
    match_index = i;
  }
  if (match_index == static_cast<std::size_t>(-1)) {
    out.error = "backbone internal: exact promoted open row binding is missing";
    return out;
  }
  Port* port = authoritative_.edit_state.ports.find(port_id);
  if (port == nullptr) {
    out.error = "backbone internal: promoted row frame Port is missing";
    return out;
  }
  SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[match_index];
  const double normalized_yaw = NormalizeYawDeg(layout_yaw_deg);
  const bool moved =
      DistanceSquared(port->world_position, world_position) >
      kLengthToleranceM * kLengthToleranceM;
  if (moved && (port->position_mode == PortPositionMode::kManual ||
                port->user_edited_position)) {
    out.error =
        "backbone unsupported: promoted row frame requires moving manual ports";
    return out;
  }
  out.value = binding.support_level != support_level ||
              binding.support_group_id != support_group_id ||
              std::abs(NormalizeYawDeg(binding.layout_yaw_deg - normalized_yaw)) >
                  kStrictAngleToleranceDeg ||
              moved;
  binding.layout_yaw_deg = normalized_yaw;
  binding.support_level = support_level;
  binding.support_group_id = support_group_id;
  port->world_position = world_position;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::reverse_backbone_row_lanes(
    ObjectId edge_bundle_id, const SavedBackboneRowKey& row_key) {
  EditResult<bool> out{};
  constexpr std::size_t kMissing = static_cast<std::size_t>(-1);

  const auto ports_it = runtime_.backbone_index.edge_bundle_ports.find(edge_bundle_id);
  if (ports_it == runtime_.backbone_index.edge_bundle_ports.end()) {
    out.error = "backbone internal: row lane bindings are missing";
    return out;
  }
  std::size_t lane_count = 0;
  for (std::size_t index : ports_it->second) {
    if (index >= authoritative_.backbone.port_bindings.size()) {
      continue;
    }
    const SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[index];
    if (binding.row_key == row_key) {
      lane_count = std::max(lane_count, binding.lane_index + 1);
    }
  }
  if (lane_count < 2) {
    out.error = "backbone internal: reversible row has fewer than two lanes";
    return out;
  }

  std::vector<std::size_t> port_binding_indices(lane_count, kMissing);
  for (std::size_t index : ports_it->second) {
    if (index >= authoritative_.backbone.port_bindings.size()) {
      continue;
    }
    const SavedBackbonePortBinding& binding = authoritative_.backbone.port_bindings[index];
    if (binding.row_key != row_key) {
      continue;
    }
    if (binding.lane_index >= lane_count || port_binding_indices[binding.lane_index] != kMissing) {
      out.error = "backbone internal: row lane bindings are ambiguous";
      return out;
    }
    port_binding_indices[binding.lane_index] = index;
  }

  const auto spans_it = runtime_.backbone_index.edge_bundle_span_bindings.find(edge_bundle_id);
  if (spans_it == runtime_.backbone_index.edge_bundle_span_bindings.end()) {
    out.error = "backbone internal: row lane span bindings are missing";
    return out;
  }
  std::vector<std::size_t> span_binding_indices(lane_count, kMissing);
  for (std::size_t index : spans_it->second) {
    if (index >= authoritative_.backbone.span_bindings.size()) {
      continue;
    }
    const SavedBackboneSpanBinding& binding = authoritative_.backbone.span_bindings[index];
    if (binding.lane_index >= lane_count || span_binding_indices[binding.lane_index] != kMissing) {
      out.error = "backbone internal: row lane span bindings are ambiguous";
      return out;
    }
    span_binding_indices[binding.lane_index] = index;
  }

  std::vector<ObjectId> old_port_ids(lane_count, kInvalidObjectId);
  std::vector<int> old_band_ids(lane_count, -1);
  std::vector<bool> replace_port_a(lane_count, false);
  std::vector<int> rule_endpoint(lane_count, -1);
  for (std::size_t lane = 0; lane < lane_count; ++lane) {
    if (port_binding_indices[lane] == kMissing || span_binding_indices[lane] == kMissing) {
      out.error = "backbone internal: row lane relation is incomplete";
      return out;
    }
    const SavedBackbonePortBinding& binding =
        authoritative_.backbone.port_bindings[port_binding_indices[lane]];
    old_port_ids[lane] = binding.port_id;
    old_band_ids[lane] = binding.placement_band_id;

    const ObjectId span_id = authoritative_.backbone.span_bindings[span_binding_indices[lane]].span_id;
    const Span* span = authoritative_.edit_state.spans.find(span_id);
    if (span == nullptr ||
        (span->port_a_id != binding.port_id && span->port_b_id != binding.port_id)) {
      out.error = "backbone internal: row lane Span endpoint is inconsistent";
      return out;
    }
    replace_port_a[lane] = span->port_a_id == binding.port_id;
    const auto rule_it = runtime_.cache_state.span_layout_cache.records_by_span.find(span_id);
    if (rule_it != runtime_.cache_state.span_layout_cache.records_by_span.end() &&
        rule_it->second.rule.has_value()) {
      const SpanLayoutRule& rule = *rule_it->second.rule;
      const bool start_matches = rule.start.port_id == binding.port_id;
      const bool end_matches = rule.end.port_id == binding.port_id;
      if (start_matches == end_matches) {
        out.error = "backbone internal: row lane layout rule is inconsistent";
        return out;
      }
      rule_endpoint[lane] = start_matches ? 0 : 1;
    }
  }

  for (std::size_t lane = 0; lane < lane_count; ++lane) {
    const std::size_t index = port_binding_indices[lane];
    record_index(&BackboneIndex::port_bindings_by_port, old_port_ids[lane]);
    auto old_index = runtime_.backbone_index.port_bindings_by_port.find(old_port_ids[lane]);
    if (old_index != runtime_.backbone_index.port_bindings_by_port.end()) {
      std::erase(old_index->second, index);
      if (old_index->second.empty()) {
        runtime_.backbone_index.port_bindings_by_port.erase(old_index);
      }
    }
  }
  for (std::size_t lane = 0; lane < lane_count; ++lane) {
    const std::size_t reversed_lane = lane_count - 1 - lane;
    const ObjectId new_port_id = old_port_ids[reversed_lane];
    SavedBackbonePortBinding& port_binding =
        authoritative_.backbone.port_bindings[port_binding_indices[lane]];
    port_binding.port_id = new_port_id;
    port_binding.placement_band_id = old_band_ids[reversed_lane];
    record_index(&BackboneIndex::port_bindings_by_port, new_port_id);
    runtime_.backbone_index.port_bindings_by_port[new_port_id].push_back(port_binding_indices[lane]);

    const ObjectId span_id = authoritative_.backbone.span_bindings[span_binding_indices[lane]].span_id;
    Span* span = authoritative_.edit_state.spans.find(span_id);
    const Span before = *span;
    remove_span_from_indexes(before);
    (replace_port_a[lane] ? span->port_a_id : span->port_b_id) = new_port_id;
    record_span_caches(span_id);
    auto rule_it = runtime_.cache_state.span_layout_cache.records_by_span.find(span_id);
    if (rule_endpoint[lane] == 0) {
      rule_it->second.rule->start.port_id = new_port_id;
    } else if (rule_endpoint[lane] == 1) {
      rule_it->second.rule->end.port_id = new_port_id;
    }
    add_span_to_index(*span);
    touch_span(span_id, true);
    add_unique_id(out.change_set.updated_ids, span_id);
  }
  out.value = true;
  out.ok = true;
  return out;
}

EditResult<bool> CoreState::bind_backbone_row_continuity(ObjectId node_id,
                                                         ObjectId edge_bundle_a,
                                                         std::size_t lane_a,
                                                         ObjectId edge_bundle_b,
                                                         std::size_t lane_b) {
  EditResult<bool> out{};
  if (node_id == kInvalidObjectId || edge_bundle_a == kInvalidObjectId ||
      edge_bundle_b == kInvalidObjectId || edge_bundle_a == edge_bundle_b) {
    out.error = "backbone invalid input: invalid backbone row continuity";
    return out;
  }
  if (view().backbone_node(node_id) == nullptr ||
      view().backbone_edge_bundle(edge_bundle_a) == nullptr ||
      view().backbone_edge_bundle(edge_bundle_b) == nullptr) {
    out.error = "backbone invalid input: invalid backbone row continuity";
    return out;
  }
  for (const SavedBackboneRowContinuity* held : view().backbone_row_continuities_for_node(node_id)) {
    const SavedBackboneRowContinuity& continuity = *held;
    const bool forward = continuity.a.edge_bundle_id == edge_bundle_a &&
                         continuity.a.lane_index == lane_a &&
                         continuity.b.edge_bundle_id == edge_bundle_b &&
                         continuity.b.lane_index == lane_b;
    const bool reverse = continuity.a.edge_bundle_id == edge_bundle_b &&
                         continuity.a.lane_index == lane_b &&
                         continuity.b.edge_bundle_id == edge_bundle_a &&
                         continuity.b.lane_index == lane_a;
    if (forward || reverse) {
      out.value = true;
      out.ok = true;
      return out;
    }
  }
  SavedBackboneRowContinuity continuity{};
  continuity.node_id = node_id;
  continuity.a.edge_bundle_id = edge_bundle_a;
  continuity.a.lane_index = lane_a;
  continuity.b.edge_bundle_id = edge_bundle_b;
  continuity.b.lane_index = lane_b;
  const std::size_t index = authoritative_.backbone.row_continuities.size();
  authoritative_.backbone.row_continuities.push_back(continuity);
  record_index(&BackboneIndex::row_continuities_by_node, node_id);
  runtime_.backbone_index.row_continuities_by_node[node_id].push_back(index);
  const SavedBackboneEdgeBundle* bundle_a = view().backbone_edge_bundle(edge_bundle_a);
  const SavedBackboneEdgeBundle* bundle_b = view().backbone_edge_bundle(edge_bundle_b);
  if (bundle_a != nullptr && bundle_b != nullptr) {
    join_backbone_row_route(bundle_a->edge_id, bundle_b->edge_id);
  }
  out.value = true;
  out.ok = true;
  return out;
}


void CoreState::remove_backbone_row_continuities_for_lanes(const std::vector<ObjectId>& edge_bundle_ids,
                                                           std::size_t first_retired_lane) {
  auto retires = [&](const SavedBackboneRowContinuityEndpoint& endpoint) {
    return endpoint.lane_index >= first_retired_lane &&
           std::find(edge_bundle_ids.begin(), edge_bundle_ids.end(), endpoint.edge_bundle_id) != edge_bundle_ids.end();
  };
  auto& row_continuities = authoritative_.backbone.row_continuities;
  row_continuities.erase(std::remove_if(row_continuities.begin(), row_continuities.end(),
                                        [&](const SavedBackboneRowContinuity& continuity) {
                                          return retires(continuity.a) || retires(continuity.b);
                                        }),
                         row_continuities.end());
  // Dropping from the middle moves what the index points at.
  rebuild_backbone_index();
}

PoleDetailInfo CoreState::GetPoleDetail(ObjectId pole_id) const {
  PoleDetailInfo detail{};
  detail.pole = authoritative_.edit_state.poles.find(pole_id);
  if (detail.pole == nullptr) {
    return detail;
  }
  detail.pole_type = find_pole_type(detail.pole->pole_type_id);
  if (const auto it = runtime_.relation_index.ports_by_pole.find(pole_id); it != runtime_.relation_index.ports_by_pole.end()) {
    for (ObjectId port_id : it->second) {
      if (const Port* port = authoritative_.edit_state.ports.find(port_id); port != nullptr) {
        detail.owned_ports.push_back(port);
      }
    }
  }
  if (const auto it = runtime_.relation_index.anchors_by_pole.find(pole_id); it != runtime_.relation_index.anchors_by_pole.end()) {
    for (ObjectId anchor_id : it->second) {
      if (const Anchor* anchor = authoritative_.edit_state.anchors.find(anchor_id); anchor != nullptr) {
        detail.owned_anchors.push_back(anchor);
      }
    }
  }
  std::sort(detail.owned_ports.begin(), detail.owned_ports.end(),
            [](const Port* a, const Port* b) { return a->id < b->id; });
  std::sort(detail.owned_anchors.begin(), detail.owned_anchors.end(),
            [](const Anchor* a, const Anchor* b) { return a->id < b->id; });
  return detail;
}

std::vector<ObjectId> CoreState::GetSpansByBundle(ObjectId bundle_id) const {
  std::vector<ObjectId> span_ids{};
  if (bundle_id == kInvalidObjectId) {
    return span_ids;
  }
  auto it = runtime_.relation_index.spans_by_bundle.find(bundle_id);
  if (it == runtime_.relation_index.spans_by_bundle.end()) {
    return span_ids;
  }
  span_ids.reserve(it->second.size());
  for (ObjectId span_id : it->second) {
    if (authoritative_.edit_state.spans.find(span_id) != nullptr) {
      span_ids.push_back(span_id);
    }
  }
  std::sort(span_ids.begin(), span_ids.end());
  span_ids.erase(std::unique(span_ids.begin(), span_ids.end()), span_ids.end());
  return span_ids;
}

EditResult<ResolveBranchPickResult>
CoreState::ResolveBranchPick(const PickResult& pick) {
  return ResolveBranchPick(pick, ResolveBranchPickOptions{});
}

EditResult<ResolveBranchPickResult>
CoreState::ResolveBranchPick(const PickResult& pick, const ResolveBranchPickOptions& options) {
  EditResult<ResolveBranchPickResult> result{};
  if (options.snap_radius_world < 0.0) {
    result.error = "backbone invalid input: snap_radius_world must be >= 0";
    return result;
  }

  std::vector<BundleTemplateId> selected_template_ids = options.selected_bundle_template_ids;
  std::sort(selected_template_ids.begin(), selected_template_ids.end(),
            [](BundleTemplateId a, BundleTemplateId b) { return a < b; });
  selected_template_ids.erase(std::unique(selected_template_ids.begin(), selected_template_ids.end()),
                              selected_template_ids.end());

  struct SelectedTemplatePolicy {
    BundleTemplateId id = kInvalidBundleTemplateId;
    const BundleTemplate* bundle_template = nullptr;
    bool allow_midair_path = true;
  };
  std::vector<SelectedTemplatePolicy> selected_templates{};
  selected_templates.reserve(selected_template_ids.size());
  for (BundleTemplateId bundle_template_id : selected_template_ids) {
    const BundleTemplate* bundle_template = find_bundle_template(bundle_template_id);
    if (bundle_template == nullptr) {
      result.error = "core invalid input: bundle template not found";
      return result;
    }
    SelectedTemplatePolicy selected{};
    selected.id = bundle_template_id;
    selected.bundle_template = bundle_template;
    selected.allow_midair_path = bundle_template->allow_midair_node && bundle_template->allow_midair_branch;
    selected_templates.push_back(selected);
  }

  auto sqr_dist = [](const Vec3d& a, const Vec3d& b) {
    const Vec3d d = a - b;
    return d.x * d.x + d.y * d.y + d.z * d.z;
  };
  auto sqr_dist_xy = [](const Vec3d& a, const Vec3d& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return dx * dx + dy * dy;
  };
  auto segment_t_xy = [](const Vec3d& p, const Vec3d& a, const Vec3d& b) {
    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double ab2 = abx * abx + aby * aby;
    if (ab2 <= kStrictLengthToleranceM) {
      return 0.0;
    }
    const double apx = p.x - a.x;
    const double apy = p.y - a.y;
    return std::clamp((apx * abx + apy * aby) / ab2, 0.0, 1.0);
  };

  auto resolve_node_info = [&](ObjectId node_id, SupportKind* out_kind, Vec3d* out_position) {
    if (out_kind == nullptr || out_position == nullptr) {
      return false;
    }
    for (const SupportNode& node : session_.pending_support_nodes) {
      if (node.node_id != node_id) {
        continue;
      }
      *out_kind = node.support_kind;
      *out_position = node.position;
      return true;
    }
    const Pole* pole = authoritative_.edit_state.poles.find(node_id);
    if (pole != nullptr) {
      *out_kind = SupportKind::kPole;
      *out_position = pole->world_transform.position;
      return true;
    }
    if (const SavedBackboneNode* saved = saved_backbone_node(node_id)) {
      *out_kind = saved->support_kind;
      *out_position = saved->position;
      return true;
    }
    return false;
  };

  auto resolve_segment_endpoints = [&](ObjectId* out_node_a_id, ObjectId* out_node_b_id, Vec3d* out_pos_a,
                                       Vec3d* out_pos_b) {
    if (out_node_a_id == nullptr || out_node_b_id == nullptr || out_pos_a == nullptr || out_pos_b == nullptr) {
      return false;
    }
    *out_node_a_id = pick.segment_node_a_id;
    *out_node_b_id = pick.segment_node_b_id;
    *out_pos_a = pick.segment_endpoint_a_world;
    *out_pos_b = pick.segment_endpoint_b_world;
    bool has_endpoints = pick.has_segment_endpoints;

    if (const Span* span = authoritative_.edit_state.spans.find(pick.hit_id); span != nullptr) {
      auto saved_span_nodes = [&](ObjectId* out_saved_a, ObjectId* out_saved_b) {
        if (out_saved_a == nullptr || out_saved_b == nullptr) {
          return false;
        }
        const auto edge_bundle_it = runtime_.backbone_index.span_edge_bundle.find(span->id);
        if (edge_bundle_it == runtime_.backbone_index.span_edge_bundle.end()) {
          return false;
        }
        const auto bundle_it = std::find_if(authoritative_.backbone.edge_bundles.begin(),
                                            authoritative_.backbone.edge_bundles.end(),
                                            [&](const SavedBackboneEdgeBundle& item) {
                                              return item.edge_bundle_id == edge_bundle_it->second;
                                            });
        if (bundle_it == authoritative_.backbone.edge_bundles.end()) {
          return false;
        }
        const auto edge_it = std::find_if(authoritative_.backbone.edges.begin(), authoritative_.backbone.edges.end(),
                                          [&](const SavedBackboneEdge& item) {
                                            return item.edge_id == bundle_it->edge_id;
                                          });
        if (edge_it == authoritative_.backbone.edges.end()) {
          return false;
        }
        *out_saved_a = bundle_it->edge_forward ? edge_it->node_a : edge_it->node_b;
        *out_saved_b = bundle_it->edge_forward ? edge_it->node_b : edge_it->node_a;
        return true;
      };
      ObjectId saved_node_a = kInvalidObjectId;
      ObjectId saved_node_b = kInvalidObjectId;
      const bool has_saved_nodes = saved_span_nodes(&saved_node_a, &saved_node_b);
      const Port* pa = authoritative_.edit_state.ports.find(span->port_a_id);
      const Port* pb = authoritative_.edit_state.ports.find(span->port_b_id);
      if (pa != nullptr && pb != nullptr) {
        auto resolve_endpoint = [&](bool is_a, const Port* port, ObjectId* out_node_id, Vec3d* out_pos) {
          const ObjectId explicit_node_id = is_a ? span->endpoint_node_a_id : span->endpoint_node_b_id;
          const ObjectId saved_node_id = is_a ? saved_node_a : saved_node_b;
          const ObjectId node_id = (explicit_node_id != kInvalidObjectId) ? explicit_node_id
                                 : (port->owner_pole_id != kInvalidObjectId) ? port->owner_pole_id
                                 : has_saved_nodes                            ? saved_node_id
                                                                              : kInvalidObjectId;
          *out_node_id = node_id;
          *out_pos = port->world_position;
          SupportKind kind = SupportKind::kPole;
          Vec3d node_pos{};
          if (node_id != kInvalidObjectId && resolve_node_info(node_id, &kind, &node_pos)) {
            *out_pos = node_pos;
          } else if (port->owner_pole_id != kInvalidObjectId) {
            if (const Pole* pole = authoritative_.edit_state.poles.find(port->owner_pole_id); pole != nullptr) {
              *out_pos = pole->world_transform.position;
            }
          }
        };
        has_endpoints = true;
        resolve_endpoint(true, pa, out_node_a_id, out_pos_a);
        resolve_endpoint(false, pb, out_node_b_id, out_pos_b);
      }
    }
    return has_endpoints;
  };

  auto selected_bundle_modes = [&](bool apply_midair_policy) {
    std::vector<SupportNodeBundleMode> modes{};
    modes.reserve(selected_templates.size());
    for (const SelectedTemplatePolicy& selected : selected_templates) {
      SupportNodeBundleMode mode{};
      mode.bundle_template_id = selected.id;
      mode.mode = (!apply_midair_policy || !options.enforce_midair_template_policy || selected.allow_midair_path)
                      ? BundleNodeMode::kPassThrough
                      : BundleNodeMode::kNotPresent;
      modes.push_back(mode);
    }
    std::sort(modes.begin(), modes.end(), [](const SupportNodeBundleMode& a, const SupportNodeBundleMode& b) {
      return static_cast<int>(a.bundle_template_id) < static_cast<int>(b.bundle_template_id);
    });
    return modes;
  };

  auto resolve_ownerless_surface_pick = [&](SupportKind kind) {
    if (options.enforce_midair_template_policy && !selected_templates.empty()) {
      const bool any_allow_midair = std::any_of(selected_templates.begin(), selected_templates.end(),
                                                [](const SelectedTemplatePolicy& selected) {
                                                  return selected.allow_midair_path;
                                                });
      if (!any_allow_midair) {
        result.error = "backbone requirement constraint: no selected bundle template allows midair branch";
        result.failure_category = CommitFailureCategory::kRequirementConstraint;
        result.reason_code = "midair_branch_disabled";
        return;
      }
    }

    result.value.resolution = PickBranchResolutionKind::kMidair;
    result.value.position = pick.hit_pos_world;
    result.value.support_kind = kind;
    if (!selected_templates.empty() || options.create_midair_node_set) {
      SupportNode node{};
      node.node_id = session_.next_virtual_support_node_id++;
      node.support_kind = kind;
      node.position = pick.hit_pos_world;
      node.pole_id = kInvalidObjectId;
      node.path_point_index = -1;
      node.has_tangent_hint = false;
      node.bundle_modes = selected_bundle_modes(true);
      session_.pending_support_nodes.push_back(node);
      std::sort(session_.pending_support_nodes.begin(), session_.pending_support_nodes.end(),
                [](const SupportNode& a, const SupportNode& b) { return a.node_id < b.node_id; });
      result.value.resolved_node_id = node.node_id;
    } else {
      result.value.resolved_node_id = kInvalidObjectId;
    }
    result.ok = true;
  };

  if (pick.hit_kind == PickHitKind::kExternal) {
    resolve_ownerless_surface_pick(SupportKind::kExternal);
    return result;
  }

  if (pick.hit_kind == PickHitKind::kGround) {
    resolve_ownerless_surface_pick(SupportKind::kGround);
    return result;
  }

  if (pick.hit_kind == PickHitKind::kNode) {
    if (pick.hit_id == kInvalidObjectId) {
      result.error = "backbone invalid input: node pick must include a valid hit_id";
      return result;
    }
    result.value.resolution = PickBranchResolutionKind::kNode;
    result.value.position = pick.hit_pos_world;
    result.value.support_kind = SupportKind::kPole;
    const SavedBackboneNode* saved_by_node_id = saved_backbone_node(pick.hit_id);
    if (saved_by_node_id != nullptr) {
      result.value.resolved_node_id = saved_by_node_id->node_id;
      result.value.support_kind = saved_by_node_id->support_kind;
      result.value.position = saved_by_node_id->position;
      if (!selected_templates.empty() && saved_by_node_id->pole_id == kInvalidObjectId) {
        SupportNode node{};
        node.node_id = session_.next_virtual_support_node_id++;
        node.support_kind = saved_by_node_id->support_kind;
        node.position = saved_by_node_id->position;
        node.pole_id = kInvalidObjectId;
        node.saved_backbone_node_id = saved_by_node_id->node_id;
        node.path_point_index = -1;
        node.bundle_modes = selected_bundle_modes(true);
        session_.pending_support_nodes.push_back(node);
        std::sort(session_.pending_support_nodes.begin(), session_.pending_support_nodes.end(),
                  [](const SupportNode& a, const SupportNode& b) { return a.node_id < b.node_id; });
        result.value.resolved_node_id = node.node_id;
        result.value.position = node.position;
      }
      result.ok = true;
      return result;
    }

    const Pole* pole = authoritative_.edit_state.poles.find(pick.hit_id);
    if (pole != nullptr) {
      const auto pole_node_it = runtime_.backbone_index.pole_node.find(pole->id);
      const SavedBackboneNode* saved_pole_it =
          pole_node_it == runtime_.backbone_index.pole_node.end()
              ? nullptr
              : saved_backbone_node(pole_node_it->second);
      if (saved_pole_it != nullptr) {
        result.value.resolved_node_id = saved_pole_it->node_id;
        result.value.support_kind = SupportKind::kPole;
        result.value.position = saved_pole_it->position;
        result.ok = true;
        return result;
      }
      if (!selected_templates.empty() || options.create_midair_node_set) {
        SupportNode node{};
        node.node_id = session_.next_virtual_support_node_id++;
        node.support_kind = SupportKind::kPole;
        node.position = pole->world_transform.position;
        node.pole_id = pole->id;
        node.path_point_index = -1;
        node.bundle_modes = selected_bundle_modes(false);
        session_.pending_support_nodes.push_back(node);
        std::sort(session_.pending_support_nodes.begin(), session_.pending_support_nodes.end(),
                  [](const SupportNode& a, const SupportNode& b) { return a.node_id < b.node_id; });
        result.value.resolved_node_id = node.node_id;
        result.value.support_kind = SupportKind::kPole;
        result.value.position = node.position;
        result.ok = true;
        return result;
      }
    }

    result.value.resolved_node_id = pick.hit_id;
    (void)resolve_node_info(pick.hit_id, &result.value.support_kind, &result.value.position);
    result.ok = true;
    return result;
  }

  if (pick.hit_kind != PickHitKind::kSegment) {
    result.error = "backbone invalid input: pick hit kind is not supported for branch resolution";
    return result;
  }

  ObjectId node_a_id = kInvalidObjectId;
  ObjectId node_b_id = kInvalidObjectId;
  Vec3d endpoint_a{};
  Vec3d endpoint_b{};
  const bool has_endpoints = resolve_segment_endpoints(&node_a_id, &node_b_id, &endpoint_a, &endpoint_b);
  const double source_edge_t = has_endpoints ? segment_t_xy(pick.hit_pos_world, endpoint_a, endpoint_b) : 0.0;
  Vec3d branch_position = pick.hit_pos_world;
  if (const Span* span = authoritative_.edit_state.spans.find(pick.hit_id); span != nullptr) {
    const Port* pa = authoritative_.edit_state.ports.find(span->port_a_id);
    const Port* pb = authoritative_.edit_state.ports.find(span->port_b_id);
    if (pa != nullptr && pb != nullptr) {
      const double t = segment_t_xy(pick.hit_pos_world, pa->world_position, pb->world_position);
      branch_position.z = pa->world_position.z + (pb->world_position.z - pa->world_position.z) * t;
    }
  } else if (has_endpoints) {
    branch_position.z = endpoint_a.z + (endpoint_b.z - endpoint_a.z) * source_edge_t;
  }
  if (has_endpoints && options.snap_radius_world > 0.0) {
    const double snap_r2 = options.snap_radius_world * options.snap_radius_world;
    const double da2 = sqr_dist_xy(pick.hit_pos_world, endpoint_a);
    const double db2 = sqr_dist_xy(pick.hit_pos_world, endpoint_b);
    if ((da2 <= snap_r2 && node_a_id != kInvalidObjectId) || (db2 <= snap_r2 && node_b_id != kInvalidObjectId)) {
      const bool use_a = (da2 <= db2);
      ObjectId resolved_node_id = use_a ? node_a_id : node_b_id;
      SupportKind resolved_kind = SupportKind::kPole;
      Vec3d resolved_position = use_a ? endpoint_a : endpoint_b;
      (void)resolve_node_info(resolved_node_id, &resolved_kind, &resolved_position);
      const SavedBackboneNode* saved_it = saved_backbone_node(resolved_node_id);
      if (saved_it != nullptr && saved_it->pole_id != kInvalidObjectId &&
          resolved_kind == SupportKind::kPole) {
        resolved_node_id = saved_it->node_id;
        resolved_position = saved_it->position;
      }
      result.value.resolution = PickBranchResolutionKind::kNode;
      result.value.resolved_node_id = resolved_node_id;
      result.value.position = resolved_position;
      result.value.support_kind = resolved_kind;
      result.value.snapped_from_segment_endpoint = true;
      result.ok = true;
      return result;
    }
  }

  if (options.enforce_midair_template_policy && !selected_templates.empty()) {
    const bool any_allow_midair = std::any_of(selected_templates.begin(), selected_templates.end(),
                                              [](const SelectedTemplatePolicy& selected) {
                                                return selected.allow_midair_path;
                                              });
    if (!any_allow_midair) {
      result.error = "backbone requirement constraint: no selected bundle template allows midair branch";
      result.failure_category = CommitFailureCategory::kRequirementConstraint;
      result.reason_code = "midair_branch_disabled";
      return result;
    }
  }

  constexpr double kReuseEps2 = kLooseLengthSquaredToleranceM2;
  for (const SupportNode& node : session_.pending_support_nodes) {
    if (node.support_kind != SupportKind::kMidair) {
      continue;
    }
    if (sqr_dist(node.position, branch_position) > kReuseEps2) {
      continue;
    }
    if (options.create_midair_node && has_endpoints) {
      for (SupportNode& mutable_node : session_.pending_support_nodes) {
        if (mutable_node.node_id != node.node_id) {
          continue;
        }
        mutable_node.has_source_edge = true;
        mutable_node.source_edge_node_a_id = node_a_id;
        mutable_node.source_edge_node_b_id = node_b_id;
        mutable_node.source_edge_t = source_edge_t;
        for (const SelectedTemplatePolicy& selected : selected_templates) {
          const auto it_mode =
              std::find_if(mutable_node.bundle_modes.begin(), mutable_node.bundle_modes.end(),
                           [&](const SupportNodeBundleMode& mode) { return mode.bundle_template_id == selected.id; });
          const BundleNodeMode next_mode =
              (!options.enforce_midair_template_policy || selected.allow_midair_path) ? BundleNodeMode::kPassThrough
                                                                                       : BundleNodeMode::kNotPresent;
          if (it_mode == mutable_node.bundle_modes.end()) {
            SupportNodeBundleMode mode{};
            mode.bundle_template_id = selected.id;
            mode.mode = next_mode;
            mutable_node.bundle_modes.push_back(mode);
          } else {
            it_mode->mode = next_mode;
          }
        }
        std::sort(mutable_node.bundle_modes.begin(), mutable_node.bundle_modes.end(),
                  [](const SupportNodeBundleMode& a, const SupportNodeBundleMode& b) {
                    return static_cast<int>(a.bundle_template_id) < static_cast<int>(b.bundle_template_id);
                  });
        break;
      }
    }
    result.value.resolution = PickBranchResolutionKind::kMidair;
    result.value.resolved_node_id = node.node_id;
    result.value.support_kind = node.support_kind;
    result.value.position = node.position;
    result.ok = true;
    return result;
  }

  if (!options.create_midair_node || (selected_templates.empty() && !options.create_midair_node_set)) {
    result.value.resolution = PickBranchResolutionKind::kMidair;
    result.value.resolved_node_id = kInvalidObjectId;
    result.value.support_kind = SupportKind::kMidair;
    result.value.position = branch_position;
    result.ok = true;
    return result;
  }

  SupportNode midair{};
  midair.node_id = session_.next_virtual_support_node_id++;
  midair.support_kind = SupportKind::kMidair;
  midair.position = branch_position;
  midair.pole_id = kInvalidObjectId;
  if (has_endpoints) {
    midair.has_source_edge = true;
    midair.source_edge_node_a_id = node_a_id;
    midair.source_edge_node_b_id = node_b_id;
    midair.source_edge_t = source_edge_t;
  }
  midair.path_point_index = -1;
  midair.has_tangent_hint = false;
  for (const SelectedTemplatePolicy& selected : selected_templates) {
    SupportNodeBundleMode mode{};
    mode.bundle_template_id = selected.id;
    mode.mode = (!options.enforce_midair_template_policy || selected.allow_midair_path) ? BundleNodeMode::kPassThrough
                                                                                         : BundleNodeMode::kNotPresent;
    midair.bundle_modes.push_back(mode);
  }
  session_.pending_support_nodes.push_back(midair);
  std::sort(session_.pending_support_nodes.begin(), session_.pending_support_nodes.end(),
            [](const SupportNode& a, const SupportNode& b) { return a.node_id < b.node_id; });

  result.value.resolution = PickBranchResolutionKind::kMidair;
  result.value.resolved_node_id = midair.node_id;
  result.value.support_kind = midair.support_kind;
  result.value.position = midair.position;
  result.ok = true;
  return result;
}

BackboneResult CoreState::SavedBackboneResult() const {
  BackboneResult out{};
  out.edge_orientations = debug_.last_generation_edge_orientations;

  std::unordered_map<ObjectId, std::vector<ObjectId>> bundles_by_edge{};
  for (const SavedBackboneEdgeBundle& edge_bundle :
       authoritative_.backbone.edge_bundles) {
    if (edge_bundle.edge_id == kInvalidObjectId ||
        edge_bundle.bundle_id == kInvalidObjectId) {
      continue;
    }
    bundles_by_edge[edge_bundle.edge_id].push_back(edge_bundle.bundle_id);
  }
  std::unordered_set<ObjectId> live_node_ids{};
  for (const SavedBackboneEdge& edge : authoritative_.backbone.edges) {
    if (!bundles_by_edge.contains(edge.edge_id)) continue;
    live_node_ids.insert(edge.node_a);
    live_node_ids.insert(edge.node_b);
  }
  const bool has_saved_backbone = !bundles_by_edge.empty();
  if (!has_saved_backbone) {
    return out;
  }

  out.nodes.reserve(authoritative_.backbone.nodes.size());
  for (const SavedBackboneNode& saved_node : authoritative_.backbone.nodes) {
    if (saved_node.node_id == kInvalidObjectId ||
        !live_node_ids.contains(saved_node.node_id)) {
      continue;
    }
    SupportNode node{};
    node.node_id = saved_node.node_id;
    node.support_kind = saved_node.support_kind;
    node.position = saved_node.position;
    node.pole_id = saved_node.pole_id;
    node.saved_backbone_node_id = saved_node.node_id;
    node.has_source_edge = saved_node.has_source_edge;
    node.source_edge_node_a_id = saved_node.source_edge_node_a;
    node.source_edge_node_b_id = saved_node.source_edge_node_b;
    node.source_edge_t = saved_node.source_edge_t;
    node.path_point_index = saved_node.path_point_index;
    node.bundle_modes = saved_node.bundle_modes;
    out.nodes.push_back(std::move(node));
  }
  std::sort(out.nodes.begin(), out.nodes.end(),
            [](const SupportNode& lhs, const SupportNode& rhs) { return lhs.node_id < rhs.node_id; });

  out.edges.reserve(authoritative_.backbone.edges.size());
  for (const SavedBackboneEdge& saved_edge : authoritative_.backbone.edges) {
    if (saved_edge.edge_id == kInvalidObjectId || saved_edge.node_a == kInvalidObjectId ||
        saved_edge.node_b == kInvalidObjectId || saved_edge.node_a == saved_edge.node_b ||
        !bundles_by_edge.contains(saved_edge.edge_id)) {
      continue;
    }
    BackboneEdge edge{};
    edge.node_a = saved_edge.node_a;
    edge.node_b = saved_edge.node_b;
    if (const auto it = bundles_by_edge.find(saved_edge.edge_id); it != bundles_by_edge.end()) {
      edge.bundles = it->second;
      std::sort(edge.bundles.begin(), edge.bundles.end());
      edge.bundles.erase(std::unique(edge.bundles.begin(), edge.bundles.end()), edge.bundles.end());
    }
    out.edges.push_back(std::move(edge));
  }
  std::sort(out.edges.begin(), out.edges.end(), [](const BackboneEdge& lhs, const BackboneEdge& rhs) {
    if (lhs.node_a != rhs.node_a) {
      return lhs.node_a < rhs.node_a;
    }
    return lhs.node_b < rhs.node_b;
  });

  std::unordered_map<ObjectId, std::vector<ObjectId>> adjacency{};
  for (const BackboneEdge& edge : out.edges) {
    adjacency[edge.node_a].push_back(edge.node_b);
    adjacency[edge.node_b].push_back(edge.node_a);
  }
  std::vector<ObjectId> junction_node_ids{};
  for (auto& [node_id, neighbors] : adjacency) {
    std::sort(neighbors.begin(), neighbors.end());
    neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
    if (neighbors.size() >= 3) {
      junction_node_ids.push_back(node_id);
    }
  }
  std::sort(junction_node_ids.begin(), junction_node_ids.end());
  out.junctions.reserve(junction_node_ids.size());
  for (ObjectId node_id : junction_node_ids) {
    const auto it = adjacency.find(node_id);
    if (it == adjacency.end()) {
      continue;
    }
    JunctionInfo junction{};
    junction.node_id = node_id;
    junction.incidents.reserve(it->second.size());
    for (std::size_t i = 0; i < it->second.size(); ++i) {
      JunctionIncident incident{};
      incident.neighbor_node_id = it->second[i];
      incident.order = static_cast<int>(i);
      incident.primary = (i == 0);
      incident.source_session_id = 0;
      junction.incidents.push_back(incident);
    }
    out.junctions.push_back(std::move(junction));
  }
  return out;
}

std::vector<BackboneEdge> CoreState::SavedBackboneEdges() const {
  return SavedBackboneResult().edges;
}
std::vector<ObjectId> CoreState::FindSavedBackboneRoute(ObjectId start_node_id, ObjectId end_node_id) const {
  if (start_node_id == kInvalidObjectId || end_node_id == kInvalidObjectId) {
    return {};
  }
  if (start_node_id == end_node_id) {
    return {start_node_id};
  }

  auto saved_node_for_query = [&](ObjectId id) -> ObjectId {
    if (id == kInvalidObjectId) {
      return kInvalidObjectId;
    }
    if (const SavedBackboneNode* saved = saved_backbone_node(id)) {
      return saved->node_id;
    }
    const auto pole_it = runtime_.backbone_index.pole_node.find(id);
    return pole_it == runtime_.backbone_index.pole_node.end() ? kInvalidObjectId : pole_it->second;
  };

  const ObjectId saved_start = saved_node_for_query(start_node_id);
  const ObjectId saved_end = saved_node_for_query(end_node_id);
  if (saved_start != kInvalidObjectId && saved_end != kInvalidObjectId && saved_start != saved_end) {
    std::unordered_map<ObjectId, std::vector<ObjectId>> saved_adjacency{};
    for (const SavedBackboneEdge& edge : authoritative_.backbone.edges) {
      if (edge.node_a == kInvalidObjectId || edge.node_b == kInvalidObjectId || edge.node_a == edge.node_b) {
        continue;
      }
      const auto bundles_it = runtime_.backbone_index.edge_bundles.find(edge.edge_id);
      if (bundles_it == runtime_.backbone_index.edge_bundles.end() || bundles_it->second.empty()) {
        continue;
      }
      saved_adjacency[edge.node_a].push_back(edge.node_b);
      saved_adjacency[edge.node_b].push_back(edge.node_a);
    }
    if (saved_adjacency.contains(saved_start) && saved_adjacency.contains(saved_end)) {
      std::queue<ObjectId> queue{};
      std::unordered_set<ObjectId> visited{};
      std::unordered_map<ObjectId, ObjectId> parent{};
      queue.push(saved_start);
      visited.insert(saved_start);

      bool found = false;
      while (!queue.empty() && !found) {
        const ObjectId node = queue.front();
        queue.pop();
        auto it = saved_adjacency.find(node);
        if (it == saved_adjacency.end()) {
          continue;
        }
        for (ObjectId next : it->second) {
          if (visited.contains(next)) {
            continue;
          }
          visited.insert(next);
          parent[next] = node;
          if (next == saved_end) {
            found = true;
            break;
          }
          queue.push(next);
        }
      }

      if (found) {
        std::vector<ObjectId> saved_path{};
        ObjectId cur = saved_end;
        saved_path.push_back(cur);
        while (cur != saved_start) {
          auto it = parent.find(cur);
          if (it == parent.end()) {
            saved_path.clear();
            break;
          }
          cur = it->second;
          saved_path.push_back(cur);
        }
        if (!saved_path.empty()) {
          std::reverse(saved_path.begin(), saved_path.end());
          std::vector<ObjectId> path{};
          path.reserve(saved_path.size());
          for (ObjectId node_id : saved_path) {
            const SavedBackboneNode* node_it = saved_backbone_node(node_id);
            if (node_it != nullptr && node_it->pole_id != kInvalidObjectId) {
              path.push_back(node_it->pole_id);
            } else {
              path.push_back(node_id);
            }
          }
          path.front() = start_node_id;
          path.back() = end_node_id;
          return path;
        }
      }
    }
  }

  return {};
}

} // namespace city::wire
