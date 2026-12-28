#pragma once

#include "city/road/road.hpp"

namespace city::road::internal {

// Compares the physical and semantic section definition while deliberately
// ignoring the catalog identity. Template IDs select definitions; they do not
// decide whether two connected endpoints carry the same section.
[[nodiscard]] double layout_width_m(const RoadLayoutTemplate &section);
[[nodiscard]] double walkway_width_m(const RoadLayoutTemplate &section, RoadSide side);

[[nodiscard]] bool equivalent_section_definition(
    const RoadLayoutTemplate &a, const RoadLayoutTemplate &b);
[[nodiscard]] Result<double> lane_template_lateral(
    const RoadLayoutTemplate &section, const LaneBand &lane);

// Cross section evaluated from the authoritative template and, when the segment
// carries one, its transition. Marking requests are merged here so every
// consumer reads one effective policy per boundary.
[[nodiscard]] Result<RoadLayoutTemplate> template_at(const SavedRoadGraph &graph,
                                                       const RoadSegment &segment,
                                                       double segment_distance_m,
                                                       double total_m);
[[nodiscard]] Result<SectionEvaluation> section_at(const SavedRoadGraph &graph,
                                                   const RoadSegment &segment,
                                                   double segment_distance_m,
                                                   double total_m);

struct LaneSectionPosition {
  double lateral_m = 0.0;
  double height_m = 0.0;
};

[[nodiscard]] Result<LaneSectionPosition>
lane_position(const RoadLayoutTemplate &section, const LaneBand &lane,
              const SectionEvaluation &evaluation);

[[nodiscard]] double marking_width_m(MarkingStyleId style_id);

} // namespace city::road::internal
