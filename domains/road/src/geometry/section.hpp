#pragma once

#include "city/road/road.hpp"

namespace city::road::internal {

// Compares the physical and semantic section definition while deliberately
// ignoring the catalog identity. Template IDs select definitions; they do not
// decide whether two connected endpoints carry the same section.
[[nodiscard]] double layout_width_m(const RoadLayoutTemplate &section);
[[nodiscard]] double walkway_width_m(const RoadLayoutTemplate &section, RoadSide side);
// Of the walkway, what lies behind the top of its kerb.
[[nodiscard]] double walkway_behind_kerb_m(const RoadLayoutTemplate &section, RoadSide side);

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

// A template by itself, as no segment carries it.
[[nodiscard]] Result<SectionEvaluation> section_of(const RoadLayoutTemplate &section);

struct LaneSectionPosition {
  double lateral_m = 0.0;
  double height_m = 0.0;
};

[[nodiscard]] Result<LaneSectionPosition>
lane_position(const RoadLayoutTemplate &section, const LaneBand &lane,
              const SectionEvaluation &evaluation);

// The faces from one outer end of the asphalt to the other.
struct paved_span {
  std::size_t first = 0;
  std::size_t last = 0;
};
[[nodiscard]] std::optional<paved_span>
find_paved_span(const std::vector<RenderStyleRef> &styles);

// An odd number of lanes puts the highest line of the road inside a lane,
// where the section has no boundary. Everything that draws the surface has to
// ask here, or it leaves a gap against its neighbour.
[[nodiscard]] std::optional<std::size_t>
crown_face(const std::vector<SectionBoundarySample> &boundaries,
           const std::vector<RenderStyleRef> &styles);
[[nodiscard]] LaneSectionPosition
crown_point(const std::vector<SectionBoundarySample> &boundaries,
            const std::vector<RenderStyleRef> &styles, std::size_t face);

} // namespace city::road::internal
