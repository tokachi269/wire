#pragma once

#include "city/wire/core_state.hpp"

#include <unordered_map>
#include <vector>

namespace city::wire::generation::backbone {

struct DerivedBackboneRowKey {
  ObjectId node_id = kInvalidObjectId;
  ObjectId edge_a = kInvalidObjectId;
  ObjectId edge_b = kInvalidObjectId;

  bool operator==(const DerivedBackboneRowKey& other) const {
    return node_id == other.node_id && edge_a == other.edge_a &&
           edge_b == other.edge_b;
  }
};

struct EndpointRowRepresentation {
  DerivedBackboneRowKey row_key{};
  Vec3d row_axis{};
  double layout_yaw_deg = 0.0;
  bool connected = false;
  bool sharp = false;
  ObjectId peer_edge_bundle_id = kInvalidObjectId;
  std::size_t peer_lane_index = 0;
};

bool IsSharpBackboneInteriorAngle(double interior_angle_deg);

// One derivation pass asks for a row per saved binding, and each one looked
// through every continuity in the graph. Built from the same graph the
// derivation reads, so it cannot disagree with a scan of it; it holds borrowed
// pointers, so it lasts only as long as that graph is untouched.
class BackboneRowContinuityIndex {
public:
  explicit BackboneRowContinuityIndex(const CoreState& state);

  [[nodiscard]] const std::vector<const SavedBackboneRowContinuity*>& at_node(
      ObjectId node_id) const;

private:
  std::unordered_map<ObjectId, std::vector<const SavedBackboneRowContinuity*>> by_node_{};
};

EditResult<EndpointRowRepresentation> DeriveEndpointRowRepresentation(
    const CoreState& state, const SavedBackbonePortBinding& binding,
    const BackboneRowContinuityIndex* continuities = nullptr);

} // namespace city::wire::generation::backbone
