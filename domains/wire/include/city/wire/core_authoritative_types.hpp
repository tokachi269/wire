#pragma once

#include <cstddef>
#include <vector>

#include "city/wire/entities.hpp"
#include "city/wire/object_store.hpp"
#include "city/wire/workflow_types.hpp"

namespace city::wire {

struct SavedBackboneNode {
  ObjectId node_id = kInvalidObjectId;
  ObjectId pole_id = kInvalidObjectId;
  SupportKind support_kind = SupportKind::kPole;
  Vec3d position{};
  bool has_source_edge = false;
  ObjectId source_edge_node_a = kInvalidObjectId;
  ObjectId source_edge_node_b = kInvalidObjectId;
  double source_edge_t = 0.0;
  int path_point_index = -1;
  std::vector<SupportNodeBundleMode> bundle_modes{};
};

struct SavedBackboneEdge {
  ObjectId edge_id = kInvalidObjectId;
  ObjectId node_a = kInvalidObjectId;
  ObjectId node_b = kInvalidObjectId;
  std::size_t route = 0;
  std::size_t order = 0;
  Vec3d dir{};
  double lateral_offset_m = 0.0;
};

struct SavedBackboneEdgeRef {
  ObjectId edge_id = kInvalidObjectId;
  ObjectId node_a = kInvalidObjectId;
  ObjectId node_b = kInvalidObjectId;
  bool created = false;
};

struct SavedBackboneEdgeBundle {
  ObjectId edge_bundle_id = kInvalidObjectId;
  ObjectId edge_id = kInvalidObjectId;
  ObjectId bundle_id = kInvalidObjectId;
  bool edge_forward = true;
  std::size_t route = 0;
  std::size_t order = 0;
  Vec3d dir{};
};

struct SavedBackboneRowKey {
  ObjectId node_id = kInvalidObjectId;
  ObjectId edge_id = kInvalidObjectId;
  bool operator==(const SavedBackboneRowKey& other) const {
    return node_id == other.node_id && edge_id == other.edge_id;
  }
};

struct SavedBackbonePortBinding {
  ObjectId edge_bundle_id = kInvalidObjectId;
  SavedBackboneRowKey row_key{};
  std::size_t lane_index = 0;
  BundleTemplateId bundle_template_id = kInvalidBundleTemplateId;
  PortKind port_kind = PortKind::kGeneric;
  PortLayer port_layer = PortLayer::kUnknown;
  int placement_band_id = 0;
  int support_level = 0;
  int support_group_id = -1;
  double layout_yaw_deg = 0.0;
  ObjectId port_id = kInvalidObjectId;
};

struct SavedBackboneSpanBinding {
  ObjectId edge_bundle_id = kInvalidObjectId;
  std::size_t lane_index = 0;
  ObjectId span_id = kInvalidObjectId;
};

struct SavedBackboneRowContinuityEndpoint {
  ObjectId edge_bundle_id = kInvalidObjectId;
  std::size_t lane_index = 0;
};

struct SavedBackboneRowContinuity {
  ObjectId node_id = kInvalidObjectId;
  SavedBackboneRowContinuityEndpoint a{};
  SavedBackboneRowContinuityEndpoint b{};
};

struct SavedBackboneGraph {
  std::vector<SavedBackboneNode> nodes{};
  std::vector<SavedBackboneEdge> edges{};
  std::vector<SavedBackboneEdgeBundle> edge_bundles{};
  std::vector<SavedBackbonePortBinding> port_bindings{};
  std::vector<SavedBackboneSpanBinding> span_bindings{};
  std::vector<SavedBackboneRowContinuity> row_continuities{};

  SavedBackboneGraph() = default;
  // A plain copy holds exactly what it copied, so the first row an edit saves
  // into its copy of the world would move the whole graph again.
  SavedBackboneGraph(const SavedBackboneGraph& other) { copy_from(other); }
  SavedBackboneGraph& operator=(const SavedBackboneGraph& other) {
    if (this != &other) copy_from(other);
    return *this;
  }
  SavedBackboneGraph(SavedBackboneGraph&&) noexcept = default;
  SavedBackboneGraph& operator=(SavedBackboneGraph&&) noexcept = default;
  ~SavedBackboneGraph() = default;

private:
  template <typename T>
  static void copy_rows(std::vector<T>& into, const std::vector<T>& from) {
    into.clear();
    into.reserve(from.size() + from.size() / 16 + 64);
    into.assign(from.begin(), from.end());
  }

  void copy_from(const SavedBackboneGraph& other) {
    static_assert(sizeof(SavedBackboneGraph) == 6 * sizeof(std::vector<int>),
                  "every row list of the saved graph is copied with room to grow");
    copy_rows(nodes, other.nodes);
    copy_rows(edges, other.edges);
    copy_rows(edge_bundles, other.edge_bundles);
    copy_rows(port_bindings, other.port_bindings);
    copy_rows(span_bindings, other.span_bindings);
    copy_rows(row_continuities, other.row_continuities);
  }
};

// Explicit-Apply descriptor for one concrete Bundle variation scope.
struct SavedBackboneBundleVariationInstance {
  std::uint64_t placement_key = 0;
  ObjectId bundle_id = kInvalidObjectId;
};

struct SavedBackboneBundleVariation {
  ObjectId variation_id = kInvalidObjectId;
  RouteBundleVariationInput descriptor{};
  std::vector<SavedBackboneBundleVariationInstance> instances{};
};

struct EditState {
  // Entity-layer authoritative stores.
  ObjectStore<Pole> poles;
  ObjectStore<Port> ports;
  ObjectStore<Anchor> anchors;
  ObjectStore<Bundle> bundles;
  ObjectStore<Span> spans;
  ObjectStore<Attachment> attachments;
};

} // namespace city::wire
