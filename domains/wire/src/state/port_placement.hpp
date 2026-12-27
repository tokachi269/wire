#pragma once

#include "city/wire/entities.hpp"
#include "city/wire/variation.hpp"

namespace city::wire {

class CoreState;

namespace state_internal {

[[nodiscard]] const PortPlacementBand* FindPortPlacementBandById(
    const PoleTypeDefinition& pole_type, int placement_band_id);

[[nodiscard]] const PortPlacementBand* FindPortPlacementBandForPort(
    const CoreState& state, const PoleTypeDefinition& pole_type, const Port& port);

// What this pole wears on that band, read wherever a band anchor is turned into
// a position so that every derivation puts the gear in the same place.
[[nodiscard]] BandDressing DressingOnPole(const CoreState& state, const Pole& pole,
                                          const PortPlacementBand& band);

// How far off the drawing, sideways and up, this pole holds the port.
[[nodiscard]] Vec3d WornOffsetOnPole(const CoreState& state, const Pole& pole, const Port& port,
                                     const PortPlacementBand& band);

// Level and away from the pole that stands at this node, zero where none does.
[[nodiscard]] Vec3d OutwardFromPoleAt(const CoreState& state, ObjectId node_id, const Vec3d& point);

[[nodiscard]] SlotSide inner_side_for_turn(double turn_sign);
[[nodiscard]] double apply_corner_side_scale(
    double local_y, SlotSide slot_side, double turn_sign, double side_scale);

} // namespace state_internal
} // namespace city::wire
