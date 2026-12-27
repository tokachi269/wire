#include "port_placement.hpp"

#include "city/wire/coord_utils.hpp"
#include "city/wire/core_state.hpp"
#include "city/wire/support/numeric_tolerances.hpp"
#include "city/wire/core_view.hpp"

namespace city::wire::state_internal {

const PortPlacementBand* FindPortPlacementBandById(
    const PoleTypeDefinition& pole_type, int placement_band_id) {
  for (const PortPlacementBand& band : pole_type.port_bands) {
    if (band.band_id == placement_band_id) {
      return &band;
    }
  }
  return nullptr;
}

const PortPlacementBand* FindPortPlacementBandForPort(
    const CoreState& state, const PoleTypeDefinition& pole_type, const Port& port) {
  if (const SavedBackbonePortBinding* binding = state.view().backbone_port_binding_for_port(port.id);
      binding != nullptr) {
    return FindPortPlacementBandById(pole_type, binding->placement_band_id);
  }

  const PortPlacementBand* best = nullptr;
  for (const PortPlacementBand& band : pole_type.port_bands) {
    if (!band.enabled || band.category != port.category || band.layer != port.template_layer ||
        band.side != port.template_side || band.role != port.template_role) {
      continue;
    }
    if (best == nullptr || band.priority > best->priority ||
        (band.priority == best->priority && band.band_id < best->band_id)) {
      best = &band;
    }
  }
  return best;
}

BandDressing DressingOnPole(const CoreState& state, const Pole& pole, const PortPlacementBand& band) {
  const auto pole_type = state.view().pole_types().find(pole.pole_type_id);
  if (pole_type == state.view().pole_types().end()) return {};
  return DressingForBand(state.view().variation_settings(), pole, pole_type->second, band);
}

Vec3d WornOffsetOnPole(const CoreState& state, const Pole& pole, const Port& port, const PortPlacementBand& band) {
  const SavedBackbonePortBinding* binding = state.view().backbone_port_binding_for_port(port.id);
  const SavedBackboneEdgeBundle* edge_bundle =
      binding == nullptr ? nullptr : state.view().backbone_edge_bundle(binding->edge_bundle_id);
  const Bundle* bundle = edge_bundle == nullptr ? nullptr : state.view().bundles().find(edge_bundle->bundle_id);
  PortPlacementBand placed = band;
  Vec3d worn{};
  if (bundle != nullptr && bundle->placement_explicit) {
    placed.height_center_m = bundle->height_m;
    worn.y = SeatedLateralM(state.view().variation_settings(), pole.world_transform.position, band.category,
                            bundle->lateral_m) - bundle->lateral_m;
  }
  worn.z = DressingOnPole(state, pole, placed).height_offset_m;
  return worn;
}

Vec3d OutwardFromPoleAt(const CoreState& state, ObjectId node_id, const Vec3d& point) {
  const SavedBackboneNode* node = state.view().backbone_node(node_id);
  const Pole* pole = node == nullptr ? nullptr : state.view().poles().find(node->pole_id);
  if (pole == nullptr) return {};
  const PoleFrame frame = BuildPoleFrame(pole->world_transform, 0);
  Vec3d outward = point - frame.origin;
  outward = outward - ScaleVec(frame.up, Dot(outward, frame.up));
  return Normalize(&outward) ? outward : Vec3d{};
}

SlotSide inner_side_for_turn(double turn_sign) {
  if (turn_sign > kLengthToleranceM) {
    return SlotSide::kLeft;
  }
  if (turn_sign < -kLengthToleranceM) {
    return SlotSide::kRight;
  }
  return SlotSide::kCenter;
}

double apply_corner_side_scale(
    double local_y, SlotSide slot_side, double turn_sign, double side_scale) {
  if (slot_side == SlotSide::kCenter) {
    return local_y;
  }
  const double inner_scale = 1.0 + (side_scale - 1.0) * 0.35;
  const SlotSide inner_side = inner_side_for_turn(turn_sign);
  if (inner_side == SlotSide::kCenter) {
    return local_y * side_scale;
  }
  if (slot_side == inner_side) {
    return local_y * inner_scale;
  }
  return local_y * side_scale;
}

} // namespace city::wire::state_internal
