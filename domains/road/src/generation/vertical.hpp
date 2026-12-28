#pragma once

#include "city/road/derived_types/derived_road.hpp"

#include "../geometry/geometry.hpp"

namespace city::road::generation {

struct RoadFrame {
  Vec3d position{};
  Vec3d tangent{};
  Vec3d lateral{};
  Vec3d normal{0.0, 0.0, 1.0};
};

struct RoadLevel {
  double elevation_m = 0.0;
  double grade = 0.0;
  double cross_slope = 0.0;
};

struct GradePolicy {
  double maximum_grade = 0.0;
  double crest_radius_m = 0.0;
  double sag_radius_m = 0.0;
  // Grade and cross slope together.
  double maximum_slope = 0.0;
};

[[nodiscard]] GradePolicy grade_policy(RoadClass road_class);

// Along the segment, before the nodes have decided how the ends sit.
[[nodiscard]] double grade_at_end(const DerivedSegment& segment,
                                  EndpointRole role);

// Joins what the two nodes ask for. A missing end is free: it keeps the grade
// of the road.
[[nodiscard]] VerticalProfile
derive_vertical_profile(const DerivedSegment& shape, RoadClass road_class,
                        const ResolvedApproach* start,
                        const ResolvedApproach* end);

[[nodiscard]] RoadLevel level_at(const DerivedSegment& segment,
                                 double segment_distance_m);

[[nodiscard]] double plane_elevation(const JunctionPlane& plane, double x,
                                     double y);

[[nodiscard]] Result<RoadFrame> road_frame_at(const DerivedSegment& segment,
                                              double segment_distance_m);

[[nodiscard]] Result<RoadFrame> road_frame_at(const DerivedSegment& segment,
                                              double segment_distance_m,
                                              const RoadLevel& level);

[[nodiscard]] Vec3d place_on_frame(const RoadFrame& frame, double lateral_m,
                                   double local_height_m);

} // namespace city::road::generation
