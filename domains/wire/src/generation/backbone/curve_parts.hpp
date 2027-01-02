#pragma once

#include "pipeline.hpp"

#include <unordered_set>

namespace city::wire {

// How much ground DrawNearest() draws together. Less than the viewer joins its
// wires by (CELL_M in wireCells.ts) would have it join them over and over.
inline constexpr double kDrawnSquareM = 32.0;

} // namespace city::wire

namespace city::wire::generation::backbone {

[[nodiscard]] EditResult<VisualCurvePartCache> make_visual_curve_parts(
    const CoreState& state, const layout& made, const std::vector<ObjectId>& scope_span_ids = {},
    const curve* built_curves = nullptr, VisualCurvePartScope* scope = nullptr);

// Where the spans end that drawing these looks at.
[[nodiscard]] std::unordered_set<ObjectId> nodes_read_for(const CoreState& state, const std::vector<ObjectId>& spans);

// Copies out only the share belonging to the named spans and nodes, so a caller
// keeping what it overwrites does not copy the whole world.
[[nodiscard]] VisualCurvePartCache visual_parts_share(
    VisualCurvePartCache* cache, const std::unordered_set<ObjectId>& changed_spans,
    const std::unordered_set<ObjectId>& affected_nodes);

// The share of a cache that belongs to the named spans and nodes, in part order.
[[nodiscard]] VisualCurvePartCache affected_visual_parts(
    VisualCurvePartCache cache, const std::unordered_set<ObjectId>& changed_spans,
    const std::unordered_set<ObjectId>& affected_nodes);

// Puts the parts in reading order if an edit has appended what it drew.
void order_visual_parts(VisualCurvePartCache* cache);

// Drops what one span drew, found through the index rather than by reading
// every part in the world.
void drop_span_visual_parts(VisualCurvePartCache* cache, ObjectId span_id,
                            VisualPartUpdate* update);

// Takes over the named spans' and nodes' share from a run that rebuilt only
// those, and leaves every other part in the cache standing.
void replace_affected_visual_parts(VisualCurvePartCache* cache,
                                   const std::unordered_set<ObjectId>& changed_spans,
                                   const std::unordered_set<ObjectId>& affected_nodes,
                                   VisualCurvePartCache rebuilt,
                                   VisualPartUpdate* update = nullptr,
                                   VisualCurvePartCache* taken = nullptr);

} // namespace city::wire::generation::backbone
