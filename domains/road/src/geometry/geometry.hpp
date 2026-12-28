#pragma once

#include "city/road/road.hpp"

namespace city::road::internal {

inline constexpr double distance_epsilon = 1e-9;

[[nodiscard]] double distance_value(DistanceRef ref, double total_m);
[[nodiscard]] DistanceRef from_nearer_end(double distance_m, double total_m);
inline constexpr double surface_sample_step_m = 2.0;

[[nodiscard]] bool is_finite(double value);
[[nodiscard]] bool is_finite(Vec2d value);
[[nodiscard]] Vec2d add(Vec2d a, Vec2d b);
[[nodiscard]] Vec2d subtract(Vec2d a, Vec2d b);
[[nodiscard]] inline Vec2d flat(const Vec3d &value) { return {value.x, value.y}; }
[[nodiscard]] Vec2d scale(Vec2d value, double factor);
[[nodiscard]] double dot(Vec2d a, Vec2d b);
[[nodiscard]] double cross(Vec2d a, Vec2d b);
[[nodiscard]] double magnitude(Vec2d value);
[[nodiscard]] Vec2d normalize(Vec2d value);
[[nodiscard]] Vec3d to3(Vec2d value, double z = 0.0);
[[nodiscard]] ApproachKey make_approach_key(const RoadSegment &segment,
                                            RoadNodeId node_id);
[[nodiscard]] Result<Vec2d> inward_tangent(const RoadSegment &segment,
                                           const Path &alignment,
                                           const ApproachKey &key);
[[nodiscard]] Result<Vec2d> tangent_at(const Path &alignment,
                                       double distance_along_path_m);
// Unit left normal away from knots. At an explicit non-G1 knot this is the
// scaled miter frame whose lateral offsets meet both adjacent span offsets.
[[nodiscard]] Result<Vec2d> lateral_at(const Path &alignment,
                                       double distance_along_path_m);
[[nodiscard]] double endpoint_distance(const ApproachKey &key, double length_m);
void sort_unique_distances(std::vector<double> &distances);

} // namespace city::road::internal
