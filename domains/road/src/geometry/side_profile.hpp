#pragma once

#include "city/road/road.hpp"

#include <cstddef>
#include <vector>

namespace city::road::internal {

// One side of a section, from the edge of the carriageway outward. The samples
// belong to whoever holds the boundaries.
struct junction_side {
  std::vector<const SectionBoundarySample *> chain{};
  std::vector<RenderStyleRef> faces{};
  bool follows_section_order = false;
};
struct junction_section {
  // Where the section begins, and where it ends.
  junction_side left{};
  junction_side right{};
};
[[nodiscard]] Result<junction_section>
resolve_junction_section(const std::vector<SectionBoundarySample> &boundaries,
                         const std::vector<RenderStyleRef> &surface_styles);

// Outward from the edge of the carriageway, and up.
[[nodiscard]] std::vector<Vec2d> profile_of(const junction_side &side);

struct side_pair {
  std::size_t first = 0;
  std::size_t second = 0;
};
// Which line of one side runs into which of the other. A line may run into the
// same place as the one beside it, but none crosses another.
[[nodiscard]] std::vector<side_pair> pair_sides(const std::vector<Vec2d> &first,
                                                const std::vector<Vec2d> &second);
// The same where the last line of a side may be the edge of the site behind a
// walkway. The kerbs are paired by themselves, so that it lies behind both.
[[nodiscard]] std::vector<side_pair>
pair_sides_behind(const std::vector<Vec2d> &first, bool first_has_walkway,
                  const std::vector<Vec2d> &second, bool second_has_walkway);

// The road on which a face is the wider says what the face is.
[[nodiscard]] bool first_owns_face(const std::vector<Vec2d> &first,
                                   const std::vector<Vec2d> &second,
                                   const side_pair &from, const side_pair &to);

// The largest radius of a kerb that leaves room for the walkways between it and
// a site whose corner is not cut. `angle_rad` lies between the two roads.
[[nodiscard]] double kerb_radius_beside_square_site(double first_walkway_m,
                                                    double second_walkway_m,
                                                    double angle_rad);

// Everything between the two edges of the carriageway that a line drawn from
// one to the other would cut off, in the order of the section.
[[nodiscard]] std::vector<Vec3d> crown_at(const ConnectionGate &gate,
                                          const SectionEvaluation &section);

} // namespace city::road::internal
