#include "junction.hpp"

#include "section.hpp"
#include "side_profile.hpp"

#include "geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>

namespace city::road::internal {
Vec3d gate_point_at(const ConnectionGate &gate, double section_lateral_m,
                    double height_m) {
  const double lateral_m = gate.approach.endpoint_role == EndpointRole::kEnd
                               ? -section_lateral_m
                               : section_lateral_m;
  return {
      gate.position.x + gate.lateral.x * lateral_m + gate.normal.x * height_m,
      gate.position.y + gate.lateral.y * lateral_m + gate.normal.y * height_m,
      gate.position.z + gate.lateral.z * lateral_m + gate.normal.z * height_m,
  };
}

namespace {

constexpr int kConnectionCurveSamples = 8;
constexpr int kLeastCornerSteps = 6;
constexpr double kCornerStepRad = std::numbers::pi / 24.0;
// Shorter steps than this tell nobody anything.
constexpr double kLeastCornerStepM = 0.2;
Vec3d add3(Vec3d a, Vec3d b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }

Vec3d scale3(Vec3d value, double factor) {
  return {value.x * factor, value.y * factor, value.z * factor};
}

Vec3d subtract3(Vec3d a, Vec3d b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3d cross3(Vec3d a, Vec3d b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x};
}

double dot3(Vec3d a, Vec3d b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

double signed_area_xy(const std::vector<Vec3d> &points) {
  double twice_area = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const Vec3d &a = points[index];
    const Vec3d &b = points[(index + 1) % points.size()];
    twice_area += a.x * b.y - b.x * a.y;
  }
  return twice_area * 0.5;
}

Vec3d boundary_point(const ConnectionGate &gate,
                     const SectionBoundarySample &boundary) {
  const double lateral_m = gate.approach.endpoint_role == EndpointRole::kEnd
                               ? -boundary.lateral_m
                               : boundary.lateral_m;
  return {
      gate.position.x + gate.lateral.x * lateral_m +
          gate.normal.x * boundary.height_m,
      gate.position.y + gate.lateral.y * lateral_m +
          gate.normal.y * boundary.height_m,
      gate.position.z + gate.lateral.z * lateral_m +
          gate.normal.z * boundary.height_m,
  };
}

double height_at(const std::vector<SectionBoundarySample> &boundaries,
                 double lateral_m) {
  for (std::size_t index = 1; index < boundaries.size(); ++index) {
    const SectionBoundarySample &a = boundaries[index - 1];
    const SectionBoundarySample &b = boundaries[index];
    const double width = b.lateral_m - a.lateral_m;
    if (lateral_m > b.lateral_m || width <= distance_epsilon)
      continue;
    return a.height_m +
           (b.height_m - a.height_m) * (lateral_m - a.lateral_m) / width;
  }
  return boundaries.back().height_m;
}

Vec3d cubic_point(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double t) {
  const double u = 1.0 - t;
  return add3(add3(scale3(p0, u * u * u), scale3(p1, 3.0 * u * u * t)),
              add3(scale3(p2, 3.0 * u * t * t), scale3(p3, t * t * t)));
}

Vec3d cubic_tangent(Vec3d p0, Vec3d p1, Vec3d p2, Vec3d p3, double t) {
  const double u = 1.0 - t;
  return add3(
      add3(scale3(subtract3(p1, p0), 3.0 * u * u),
           scale3(subtract3(p2, p1), 6.0 * u * t)),
      scale3(subtract3(p3, p2), 3.0 * t * t));
}

struct curve_frame {
  Vec3d position{};
  Vec3d tangent{};
  Vec3d lateral{};
};

std::vector<curve_frame>
resolved_curve_frames(Vec3d a, Vec3d b, Vec3d tangent_a, Vec3d tangent_b,
                      double control_a_m, double control_b_m, int samples) {
  const double chord_m = std::hypot(b.x - a.x, b.y - a.y);
  if (control_a_m <= 1e-12 || control_b_m <= 1e-12) {
    Vec3d tangent{};
    if (chord_m > 1e-12) {
      tangent = {(b.x - a.x) / chord_m, (b.y - a.y) / chord_m, 0.0};
    } else {
      const double tangent_length =
          std::hypot(tangent_a.x, tangent_a.y);
      if (tangent_length <= 1e-12)
        return {};
      tangent = {tangent_a.x / tangent_length,
                 tangent_a.y / tangent_length, 0.0};
    }
    std::vector<curve_frame> frames{};
    frames.reserve(static_cast<std::size_t>(samples) + 1);
    for (int i = 0; i <= samples; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(samples);
      frames.push_back(curve_frame{
          add3(scale3(a, 1.0 - t), scale3(b, t)), tangent,
          Vec3d{-tangent.y, tangent.x, 0.0}});
    }
    return frames;
  }
  const Vec3d start_tangent = scale3(tangent_a, -1.0);
  const Vec3d c1 = add3(a, scale3(start_tangent, control_a_m));
  const Vec3d c2 = add3(b, scale3(tangent_b, -control_b_m));
  std::vector<curve_frame> frames{};
  frames.reserve(static_cast<std::size_t>(samples) + 1);
  for (int i = 0; i <= samples; ++i) {
    const double t = static_cast<double>(i) / samples;
    const Vec3d derivative = cubic_tangent(a, c1, c2, b, t);
    const double horizontal_length =
        std::hypot(derivative.x, derivative.y);
    if (horizontal_length <= 1e-12)
      return {};
    const Vec3d tangent{derivative.x / horizontal_length,
                        derivative.y / horizontal_length, 0.0};
    frames.push_back(curve_frame{
        cubic_point(a, c1, c2, b, t),
        tangent,
        Vec3d{-tangent.y, tangent.x, 0.0},
    });
  }
  return frames;
}

std::pair<double, double> controls_from_tangent_intersection(
    Vec3d a, Vec3d b, Vec3d tangent_a, Vec3d tangent_b) {
  const Vec3d from_a = scale3(tangent_a, -1.0);
  const Vec3d back_from_b = scale3(tangent_b, -1.0);
  const double denominator =
      from_a.x * back_from_b.y - from_a.y * back_from_b.x;
  if (std::abs(denominator) <= 1e-12)
    return {0.0, 0.0};
  const Vec3d delta = subtract3(b, a);
  const double tangent_length_a =
      (delta.x * back_from_b.y - delta.y * back_from_b.x) / denominator;
  const double tangent_length_b =
      (delta.x * from_a.y - delta.y * from_a.x) / denominator;
  if (tangent_length_a <= 1e-12 || tangent_length_b <= 1e-12)
    return {0.0, 0.0};

  const double cosine = std::clamp(dot3(tangent_a, tangent_b), -1.0, 1.0);
  const double approach_angle = std::acos(cosine);
  const double turn_angle = std::numbers::pi - approach_angle;
  const double ratio =
      (4.0 / 3.0) * std::tan(approach_angle * 0.5) *
      std::tan(turn_angle * 0.25);
  return {tangent_length_a * ratio, tangent_length_b * ratio};
}

double projected_offset(Vec3d point, Vec3d origin, Vec3d axis) {
  const Vec3d delta = subtract3(point, origin);
  return delta.x * axis.x + delta.y * axis.y + delta.z * axis.z;
}

std::vector<Vec3d>
sweep_boundary(const std::vector<curve_frame> &frames, Vec3d start,
               Vec3d end) {
  const double start_lateral =
      projected_offset(start, frames.front().position, frames.front().lateral);
  const double end_lateral =
      projected_offset(end, frames.back().position, frames.back().lateral);
  // On a slope a section leans along the road.
  const double start_along =
      projected_offset(start, frames.front().position, frames.front().tangent);
  const double end_along =
      projected_offset(end, frames.back().position, frames.back().tangent);
  const double start_height = start.z - frames.front().position.z;
  const double end_height = end.z - frames.back().position.z;
  std::vector<Vec3d> points{};
  points.reserve(frames.size());
  for (std::size_t index = 0; index < frames.size(); ++index) {
    const double t =
        static_cast<double>(index) / static_cast<double>(frames.size() - 1);
    const double lateral =
        start_lateral + (end_lateral - start_lateral) * t;
    const double along = start_along + (end_along - start_along) * t;
    const double height = start_height + (end_height - start_height) * t;
    Vec3d point =
        add3(add3(frames[index].position, scale3(frames[index].lateral, lateral)),
             scale3(frames[index].tangent, along));
    point.z += height;
    points.push_back(point);
  }
  return points;
}

// Both tangents point away from the turn. Nothing where the lines meet beyond a
// gate, which happens on a road too short for the turn.
std::optional<std::vector<Vec3d>> fold_boundary(const ConnectionGate &first,
                                                const ConnectionGate &second,
                                                Vec3d start, Vec3d end) {
  const Vec2d from = normalize(flat(first.tangent));
  const Vec2d to = normalize(flat(second.tangent));
  const double sine = cross(from, to);
  if (std::abs(sine) <= 1e-9)
    return std::nullopt;
  const Vec2d between = subtract(flat(end), flat(start));
  const double first_m = -cross(between, to) / sine;
  const double second_m = -cross(between, from) / sine;
  if (first_m <= distance_epsilon || second_m <= distance_epsilon)
    return std::nullopt;
  const Vec2d at = subtract(flat(start), scale(from, first_m));
  const double share = first_m / (first_m + second_m);
  return std::vector<Vec3d>{start, {at.x, at.y, start.z + (end.z - start.z) * share}, end};
}

Result<ConnectionGeometry> connection_geometry_from_gates(
    RoadNodeId node_id, const ConnectionGate &first,
    const ConnectionGate &second, const SectionEvaluation &first_section,
    const SectionEvaluation &second_section, double corner_control_m, bool folds) {
  ConnectionGeometry geometry{};
  geometry.node_id = node_id;
  geometry.approaches = {first.approach, second.approach};
  // A handle shorter than the arc's bends hardest right at the gate, where the
  // inner sidewalk would fold over itself.
  const auto [first_arc_m, second_arc_m] = controls_from_tangent_intersection(
      first.position, second.position, first.tangent, second.tangent);
  const double control_m =
      std::min(corner_control_m, std::hypot(second.position.x - first.position.x,
                                            second.position.y - first.position.y) /
                                     3.0);
  const std::vector<curve_frame> frames = resolved_curve_frames(
      first.position, second.position, first.tangent, second.tangent,
      std::max(control_m, first_arc_m), std::max(control_m, second_arc_m),
      kConnectionCurveSamples);
  if (frames.size() !=
      static_cast<std::size_t>(kConnectionCurveSamples + 1)) {
    return Result<ConnectionGeometry>::Fail(
        CommitFailureCategory::kInternalError,
        "road connection center curve has a degenerate tangent");
  }

  const Result<junction_section> first_profile =
      resolve_junction_section(first.boundaries, first_section.surface_styles);
  const Result<junction_section> second_profile =
      resolve_junction_section(second.boundaries, second_section.surface_styles);
  if (!first_profile.ok || !second_profile.ok) {
    const auto &failed = first_profile.ok ? second_profile : first_profile;
    return Result<ConnectionGeometry>::Fail(failed.failure_category,
                                             failed.error);
  }

  struct matched_rail {
    const SectionBoundarySample *source = nullptr;
    const SectionBoundarySample *target = nullptr;
    Vec3d source_point{};
    Vec3d target_point{};
    bool source_exists = true;
    bool target_exists = true;
  };
  struct matched_face {
    RenderStyleRef style{};
    Vec3d section_normal{};
    bool owned_by_source = true;
  };
  std::vector<matched_rail> rails{};
  std::vector<matched_face> faces{};
  const auto side_face_normal = [](const ConnectionGate &gate,
                                   const junction_side &side,
                                   std::size_t face) {
    const Vec3d profile_edge = subtract3(
        boundary_point(gate, *side.chain[face + 1]),
        boundary_point(gate, *side.chain[face]));
    const Vec3d section_edge =
        side.follows_section_order ? profile_edge : scale3(profile_edge, -1.0);
    const Vec3d segment_tangent =
        gate.approach.endpoint_role == EndpointRole::kStart
            ? gate.tangent
            : scale3(gate.tangent, -1.0);
    return cross3(segment_tangent, section_edge);
  };
  const auto append_side = [&rails, &faces, &first, &second,
                            &side_face_normal](
                               const junction_side &source,
                               const junction_side &target, bool reverse) {
    const std::vector<Vec2d> source_profile = profile_of(source);
    const std::vector<Vec2d> target_profile = profile_of(target);
    const std::vector<side_pair> pairs = pair_sides(source_profile, target_profile);
    const auto rail_at = [&](std::size_t point) {
      const SectionBoundarySample *source_sample = source.chain[pairs[point].first];
      const SectionBoundarySample *target_sample = target.chain[pairs[point].second];
      return matched_rail{
          source_sample,
          target_sample,
          boundary_point(first, *source_sample),
          boundary_point(second, *target_sample),
          point == 0 || pairs[point].first != pairs[point - 1].first,
          point == 0 || pairs[point].second != pairs[point - 1].second,
      };
    };
    const auto face_at = [&](std::size_t face) {
      const bool owned_by_source = first_owns_face(source_profile, target_profile,
                                                   pairs[face], pairs[face + 1]);
      const junction_side &owner = owned_by_source ? source : target;
      const std::size_t index = owned_by_source ? pairs[face].first : pairs[face].second;
      return matched_face{owner.faces[index],
                          side_face_normal(owned_by_source ? first : second, owner, index),
                          owned_by_source};
    };
    if (reverse) {
      for (std::size_t point = pairs.size(); point-- > 0;)
        rails.push_back(rail_at(point));
      for (std::size_t face = pairs.size() - 1; face-- > 0;)
        faces.push_back(face_at(face));
    } else {
      for (std::size_t point = 1; point < pairs.size(); ++point) {
        faces.push_back(face_at(point - 1));
        rails.push_back(rail_at(point));
      }
    }
  };

  // Two starts, or two ends, face each other: the left of one is the right of
  // the other.
  const bool mirrored =
      first.approach.endpoint_role == second.approach.endpoint_role;
  append_side(first_profile.value.left,
              mirrored ? second_profile.value.right : second_profile.value.left,
              true);

  const auto source_left = static_cast<std::size_t>(
      first_profile.value.left.chain.front() - first.boundaries.data());
  const auto source_right = static_cast<std::size_t>(
      first_profile.value.right.chain.front() - first.boundaries.data());
  const auto target_left = static_cast<std::size_t>(
      second_profile.value.left.chain.front() - second.boundaries.data());
  const auto target_right = static_cast<std::size_t>(
      second_profile.value.right.chain.front() - second.boundaries.data());
  const auto append_carriageway = [&]() -> Result<bool> {
    const bool first_owns =
        (source_right - source_left) >= (target_right - target_left);
    const ConnectionGate &owner_gate = first_owns ? first : second;
    const ConnectionGate &other_gate = first_owns ? second : first;
    const SectionEvaluation &owner_section =
        first_owns ? first_section : second_section;
    const std::vector<SectionBoundarySample> &owner_boundaries =
        first_owns ? first.boundaries : second.boundaries;
    const std::vector<SectionBoundarySample> &other_boundaries =
        first_owns ? second.boundaries : first.boundaries;
    const std::size_t owner_left = first_owns ? source_left : target_left;
    const std::size_t owner_right = first_owns ? source_right : target_right;
    const std::size_t other_left = first_owns ? target_left : source_left;
    const std::size_t other_right = first_owns ? target_right : source_right;
    const bool same_carriageway_boundary_count =
        owner_right - owner_left == other_right - other_left;

    // A boundary with a profile has a sample for every point of it, in order.
    std::map<std::pair<std::uint64_t, BoundaryRole>, std::vector<std::size_t>> other_exact{};
    for (std::size_t index = other_left; index <= other_right; ++index) {
      const SectionBoundarySample &sample = other_boundaries[index];
      other_exact[{sample.boundary_id, sample.role}].push_back(index);
    }

    // Neither a kerb nor the foot of an island that goes on to the gate.
    const auto lies_in_the_surface = [](const SectionBoundarySample &sample) {
      return sample.role == BoundaryRole::kLaneDivider ||
             (sample.role == BoundaryRole::kMedianEdge && !sample.hard_edge);
    };
    struct counterpart {
      std::size_t index = 0;
      std::optional<double> lateral_m{};
    };
    const std::size_t left_partner = mirrored ? other_right : other_left;
    const std::size_t right_partner = mirrored ? other_left : other_right;
    const auto find_counterpart =
        [&](std::size_t owner_index) -> Result<counterpart> {
      const SectionBoundarySample &sample = owner_boundaries[owner_index];
      if (owner_index == owner_left)
        return Result<counterpart>::Ok({left_partner, std::nullopt});
      if (owner_index == owner_right)
        return Result<counterpart>::Ok({right_partner, std::nullopt});
      if (mirrored && same_carriageway_boundary_count) {
        const std::size_t index = other_right - (owner_index - owner_left);
        if (other_boundaries[index].role == sample.role)
          return Result<counterpart>::Ok({index, std::nullopt});
      }
      const bool exact_is_ordered =
          !mirrored && (sample.role != BoundaryRole::kLaneDivider ||
                        same_carriageway_boundary_count);
      if (exact_is_ordered) {
        const auto exact =
            other_exact.find(std::pair{sample.boundary_id, sample.role});
        const auto place = static_cast<std::size_t>(std::count_if(
            owner_boundaries.begin() + static_cast<std::ptrdiff_t>(owner_left),
            owner_boundaries.begin() + static_cast<std::ptrdiff_t>(owner_index),
            [&sample](const SectionBoundarySample &before) {
              return before.boundary_id == sample.boundary_id &&
                     before.role == sample.role;
            }));
        if (exact != other_exact.end() && place < exact->second.size())
          return Result<counterpart>::Ok({exact->second[place], std::nullopt});
      }
      const double left_distance =
          std::abs(sample.lateral_m - owner_boundaries[owner_left].lateral_m);
      const double right_distance =
          std::abs(owner_boundaries[owner_right].lateral_m - sample.lateral_m);
      const std::size_t nearer =
          left_distance <= right_distance ? left_partner : right_partner;
      // The surface runs on past a divider the other road does not have, so the
      // divider keeps its share of the width instead of folding onto an edge.
      if (lies_in_the_surface(sample)) {
        const double share = left_distance / (left_distance + right_distance);
        const double other_start = other_boundaries[left_partner].lateral_m;
        const double other_end = other_boundaries[right_partner].lateral_m;
        return Result<counterpart>::Ok(
            {nearer, other_start + (other_end - other_start) * share});
      }
      if (std::abs(left_distance - right_distance) <= 1e-9) {
        return Result<counterpart>::Fail(
            CommitFailureCategory::kNotImplemented,
            "road connection carriageway boundary mapping is ambiguous");
      }
      return Result<counterpart>::Ok({nearer, std::nullopt});
    };

    const Vec3d owner_segment_tangent =
        owner_gate.approach.endpoint_role == EndpointRole::kStart
            ? owner_gate.tangent
            : scale3(owner_gate.tangent, -1.0);
    // Rails run from the first road's left to its right.
    const bool backwards = mirrored && !first_owns;
    struct shared_rail {
      const SectionBoundarySample *owner = nullptr;
      const SectionBoundarySample *other = nullptr;
      double owner_m = 0.0;
      double other_m = 0.0;
      std::size_t face = 0;
      bool owner_exists = false;
      bool other_exists = false;
    };
    std::vector<shared_rail> shared{};
    std::vector<bool> used(other_boundaries.size(), false);
    for (std::size_t step = 0; step <= owner_right - owner_left; ++step) {
      const std::size_t index =
          backwards ? owner_right - step : owner_left + step;
      const SectionBoundarySample &owner_sample = owner_boundaries[index];
      const Result<counterpart> other = find_counterpart(index);
      if (!other.ok)
        return Result<bool>::Fail(other.failure_category, other.error);
      const SectionBoundarySample &other_sample =
          other_boundaries[other.value.index];
      const bool exact_match =
          index == owner_left || index == owner_right ||
          (owner_sample.role == other_sample.role &&
           (mirrored ? same_carriageway_boundary_count
                     : owner_sample.boundary_id == other_sample.boundary_id));
      used[other.value.index] = used[other.value.index] || exact_match;
      shared.push_back({&owner_sample, &other_sample, owner_sample.lateral_m,
                        other.value.lateral_m.value_or(other_sample.lateral_m),
                        backwards ? index : index - (step == 0 ? 0 : 1), true,
                        exact_match});
    }
    // A line only the other road has still bends its surface at the gate.
    for (std::size_t index = other_left + 1; index < other_right; ++index) {
      const SectionBoundarySample &sample = other_boundaries[index];
      if (used[index] || !lies_in_the_surface(sample))
        continue;
      const auto after = std::ranges::find_if(shared, [&, previous = shared.front().other_m](
                                                          const shared_rail &rail) mutable {
        const double low = std::min(previous, rail.other_m);
        const double high = std::max(previous, rail.other_m);
        previous = rail.other_m;
        return sample.lateral_m > low + distance_epsilon &&
               sample.lateral_m < high - distance_epsilon;
      });
      if (after == shared.end())
        continue;
      const shared_rail &before = *std::prev(after);
      const double share =
          (sample.lateral_m - before.other_m) / (after->other_m - before.other_m);
      shared.insert(after, {before.owner, &sample,
                            before.owner_m + (after->owner_m - before.owner_m) * share,
                            sample.lateral_m, after->face, false, true});
    }
    for (std::size_t step = 1; step < shared.size(); ++step) {
      const shared_rail &rail = shared[step];
      const Vec3d owner_point = gate_point_at(
          owner_gate, rail.owner_m,
          rail.owner_exists ? rail.owner->height_m
                            : height_at(owner_boundaries, rail.owner_m));
      const Vec3d other_point = gate_point_at(
          other_gate, rail.other_m,
          rail.other_m == rail.other->lateral_m
              ? rail.other->height_m
              : height_at(other_boundaries, rail.other_m));
      const Vec3d section_edge =
          subtract3(boundary_point(owner_gate, owner_boundaries[rail.face + 1]),
                    boundary_point(owner_gate, owner_boundaries[rail.face]));
      faces.push_back(matched_face{
          owner_section.surface_styles[rail.face],
          cross3(owner_segment_tangent, section_edge), first_owns});
      rails.push_back(matched_rail{
          first_owns ? rail.owner : rail.other,
          first_owns ? rail.other : rail.owner,
          first_owns ? owner_point : other_point,
          first_owns ? other_point : owner_point,
          first_owns ? rail.owner_exists : rail.other_exists,
          first_owns ? rail.other_exists : rail.owner_exists,
      });
    }
    return Result<bool>::Ok(true);
  };
  const Result<bool> carriageway = append_carriageway();
  if (!carriageway.ok) {
    return Result<ConnectionGeometry>::Fail(carriageway.failure_category,
                                            carriageway.error);
  }

  append_side(first_profile.value.right,
              mirrored ? second_profile.value.left : second_profile.value.right,
              false);
  if (rails.size() < 2 || faces.size() + 1 != rails.size()) {
    return Result<ConnectionGeometry>::Fail(
        CommitFailureCategory::kInternalError,
        "road connection semantic section mapping is incomplete");
  }

  const auto paint_ends = [&](const matched_rail &rail) {
    return std::pair{gate_point_at(first, rail.source->marking_lateral_m, rail.source->height_m),
                     gate_point_at(second, rail.target->marking_lateral_m, rail.target->height_m)};
  };
  const bool all_meet = folds && std::ranges::all_of(rails, [&](const matched_rail &rail) {
    if (rail.source == nullptr || rail.target == nullptr)
      return false;
    const auto [paint_start, paint_end] = paint_ends(rail);
    return fold_boundary(first, second, rail.source_point, rail.target_point).has_value() &&
           fold_boundary(first, second, paint_start, paint_end).has_value();
  });
  const auto turn = [&](Vec3d start, Vec3d end) {
    return all_meet ? *fold_boundary(first, second, start, end)
                    : sweep_boundary(frames, start, end);
  };
  for (const matched_rail &rail : rails) {
    if (rail.source == nullptr || rail.target == nullptr) {
      return Result<ConnectionGeometry>::Fail(
          CommitFailureCategory::kInternalError,
          "road connection semantic boundary is missing");
    }
    const auto [paint_start, paint_end] = paint_ends(rail);
    geometry.boundary_curves.push_back(ResolvedBoundaryCurve{
        rail.source->boundary_id,
        rail.target->boundary_id,
        rail.source->role == rail.target->role ? rail.source->role
                                                : BoundaryRole::kOuterEdge,
        rail.source_exists && rail.target_exists &&
            (rail.source->role == rail.target->role ||
             (rail.source->carriageway_side != 0.0 &&
              rail.target->carriageway_side != 0.0)) &&
            rail.source->marking.enabled && rail.target->marking.enabled,
        turn(rail.source_point, rail.target_point),
        turn(paint_start, paint_end),
        first.approach,
        second.approach,
    });
  }
  for (std::size_t index = 0; index < faces.size(); ++index) {
    const bool owned_by_source = faces[index].owned_by_source;
    const Vec3d profile_edge = owned_by_source
                                   ? subtract3(rails[index + 1].source_point,
                                               rails[index].source_point)
                                   : subtract3(rails[index + 1].target_point,
                                               rails[index].target_point);
    const Vec3d curve_normal =
        cross3(owned_by_source ? frames.front().tangent : frames.back().tangent,
               profile_edge);
    const SurfaceWinding winding =
        dot3(faces[index].section_normal, curve_normal) >= 0.0
            ? SurfaceWinding::kLeftToRight
            : SurfaceWinding::kRightToLeft;
    geometry.surface_strips.push_back(ResolvedSurfaceStrip{
        faces[index].style,
        geometry.boundary_curves[index].source_boundary_id,
        geometry.boundary_curves[index + 1].source_boundary_id,
        geometry.boundary_curves[index].points,
        geometry.boundary_curves[index + 1].points,
        winding,
    });
  }
  return Result<ConnectionGeometry>::Ok(std::move(geometry));
}

struct corner_rail {
  std::vector<Vec3d> points{};
  Vec3d start_tangent{};
  Vec3d end_tangent{};
};

// The line a corner cut leaves on the site's edge. `tip` is where the two road
// ends would have met; both tangents point away from the junction.
struct corner_cut {
  Vec2d first_tangent{};
  Vec2d second_tangent{};
  Vec2d first_road_side{};
  Vec2d second_road_side{};
  Vec2d first_outer{};
  Vec2d second_outer{};
  Vec2d start{};
  Vec2d end{};
  Vec2d road_side{};
};

std::optional<corner_cut> resolve_corner_cut(Vec3d first_outer,
                                             Vec3d second_outer,
                                             Vec3d first_tangent,
                                             Vec3d second_tangent,
                                             double cut_m) {
  corner_cut cut{};
  cut.first_outer = flat(first_outer);
  cut.second_outer = flat(second_outer);
  cut.first_tangent = normalize(flat(first_tangent));
  cut.second_tangent = normalize(flat(second_tangent));
  const double sine = cross(cut.first_tangent, cut.second_tangent);
  if (cut_m <= distance_epsilon || std::abs(sine) <= 1e-9)
    return std::nullopt;
  const Vec2d between = subtract(cut.second_outer, cut.first_outer);
  const double first_room_m = -cross(between, cut.second_tangent) / sine;
  const double second_room_m = -cross(between, cut.first_tangent) / sine;
  const double half_angle =
      0.5 * std::acos(std::clamp(dot(cut.first_tangent, cut.second_tangent),
                                 -1.0, 1.0));
  // Fitting a short road pulls its gate towards the junction, and the cut can
  // only start where the gate leaves off.
  const double leg_m = std::min({cut_m / (2.0 * std::sin(half_angle)),
                                 first_room_m, second_room_m});
  if (leg_m <= distance_epsilon)
    return std::nullopt;
  const Vec2d tip =
      subtract(cut.first_outer, scale(cut.first_tangent, first_room_m));
  cut.start = add(tip, scale(cut.first_tangent, leg_m));
  cut.end = add(tip, scale(cut.second_tangent, leg_m));
  cut.road_side = scale(
      normalize(add(cut.first_tangent, cut.second_tangent)), -1.0);
  const auto away_from = [](Vec2d along, Vec2d site) {
    const Vec2d normal{-along.y, along.x};
    return dot(normal, site) < 0.0 ? normal : scale(normal, -1.0);
  };
  cut.first_road_side = away_from(cut.first_tangent, cut.second_tangent);
  cut.second_road_side = away_from(cut.second_tangent, cut.first_tangent);
  return cut;
}

constexpr double kCutStepRad = 10.0 * std::numbers::pi / 180.0;

corner_rail cut_corner_rail(const corner_cut &cut, Vec3d start, Vec3d end) {
  // Only the site itself turns sharply. What runs along it keeps its distance.
  const double turn_rad = std::acos(
      std::clamp(dot(cut.first_road_side, cut.road_side), -1.0, 1.0));
  const int steps = std::max(2, static_cast<int>(std::ceil(turn_rad / kCutStepRad)));
  std::vector<Vec2d> line{flat(start)};
  const auto turn_round = [&](Vec2d corner, double inset_m, Vec2d from, Vec2d to) {
    const double sine = std::sin(turn_rad);
    for (int step = 0; step <= steps; ++step) {
      const double t = static_cast<double>(step) / steps;
      const Vec2d away =
          sine <= 1e-9 ? to
                       : add(scale(from, std::sin((1.0 - t) * turn_rad) / sine),
                             scale(to, std::sin(t * turn_rad) / sine));
      line.push_back(add(corner, scale(away, inset_m)));
    }
  };
  turn_round(cut.start,
             dot(subtract(flat(start), cut.first_outer), cut.first_road_side),
             cut.first_road_side, cut.road_side);
  turn_round(cut.end,
             dot(subtract(flat(end), cut.second_outer), cut.second_road_side),
             cut.road_side, cut.second_road_side);
  line.push_back(flat(end));
  std::vector<double> travelled(line.size(), 0.0);
  for (std::size_t index = 1; index < line.size(); ++index)
    travelled[index] = travelled[index - 1] + magnitude(subtract(line[index], line[index - 1]));
  corner_rail rail{};
  rail.start_tangent = {-cut.first_tangent.x, -cut.first_tangent.y, 0.0};
  rail.end_tangent = {cut.second_tangent.x, cut.second_tangent.y, 0.0};
  for (std::size_t index = 0; index < line.size(); ++index) {
    const double t = travelled.back() <= distance_epsilon
                         ? 0.0
                         : travelled[index] / travelled.back();
    rail.points.push_back(
        {line[index].x, line[index].y, start.z + (end.z - start.z) * t});
  }
  return rail;
}

// The kerb runs straight on from each gate and only the corner itself is
// rounded, so a gate set back for the sake of another corner stretches nothing.
class rounded_corner {
public:
  rounded_corner(Vec3d first_outer, Vec3d second_outer, Vec3d first_tangent,
                 Vec3d second_tangent, double radius_m)
      : first_(normalize(flat(first_tangent))),
        second_(normalize(flat(second_tangent))) {
    const double angle = std::acos(std::clamp(dot(first_, second_), -1.0, 1.0));
    const double half_tangent = std::tan(0.5 * angle);
    const std::optional<meeting> outer = meet(flat(first_outer), flat(second_outer));
    if (!outer.has_value() || half_tangent <= 1e-9 ||
        outer->first_room_m < -distance_epsilon ||
        outer->second_room_m < -distance_epsilon)
      return;
    const double round_m = std::min({radius_m / half_tangent,
                                     outer->first_room_m, outer->second_room_m});
    handle_ = (4.0 / 3.0) * half_tangent *
              std::tan(0.25 * (std::numbers::pi - angle));
    outer_round_m_ = round_m;
    const double turn_rad = std::numbers::pi - angle;
    const double arc_m = round_m * half_tangent * turn_rad;
    steps_ = std::max(kLeastCornerSteps,
                      static_cast<int>(std::ceil(std::min(
                          turn_rad / kCornerStepRad, arc_m / kLeastCornerStepM))));
    first_turn_m_ = first_pass_m_ = dot(outer->tip, first_) + round_m;
    second_turn_m_ = second_pass_m_ = dot(outer->tip, second_) + round_m;
    turns_ = true;
  }

  // On a side without a walkway the site's edge lies on the lines themselves,
  // and they must pass through the place where it turns.
  void pass_first(Vec2d at) { first_pass_m_ = std::max(first_pass_m_, dot(at, first_)); }
  void pass_second(Vec2d at) { second_pass_m_ = std::max(second_pass_m_, dot(at, second_)); }

  // Every line round one corner has the same number of points.
  int steps() const { return steps_; }

  // Nothing where neither line meets the other ahead of its gate.
  std::optional<corner_rail> rail(Vec3d start, Vec3d end) const {
    if (!turns_)
      return std::nullopt;
    const std::optional<meeting> met = meet(flat(start), flat(end));
    if (!met.has_value())
      return std::nullopt;
    const bool first_passes = met->first_room_m < -distance_epsilon;
    const bool second_passes = met->second_room_m < -distance_epsilon;
    if (first_passes && second_passes)
      return std::nullopt;
    const double beside_outer_m =
        std::min(first_turn_m_ - dot(met->tip, first_),
                 second_turn_m_ - dot(met->tip, second_));
    const double round_m = std::max(
        0.0, std::min({std::max(outer_round_m_, beside_outer_m),
                       met->first_room_m, met->second_room_m}));
    // Unlike kerbs at a sharp angle may meet behind one of the gates. The line
    // then leaves that gate straight for the other road's kerb.
    const Vec2d tip = first_passes ? flat(start) : second_passes ? flat(end) : met->tip;
    const Vec2d turn_in = add(tip, scale(first_, round_m));
    const Vec2d turn_out = add(tip, scale(second_, round_m));
    const Vec2d first_handle = subtract(turn_in, scale(first_, round_m * handle_));
    const Vec2d second_handle = subtract(turn_out, scale(second_, round_m * handle_));
    // Each road keeps its height up to the turn. A sharp corner has no length
    // to change over, so the higher road comes down to it.
    double in_z = start.z;
    double out_z = end.z;
    if (round_m <= distance_epsilon) {
      in_z = met->first_room_m <= distance_epsilon    ? start.z
             : met->second_room_m <= distance_epsilon ? end.z
                                                      : std::min(start.z, end.z);
      out_z = in_z;
    }
    corner_rail out{};
    out.start_tangent = {-first_.x, -first_.y, 0.0};
    out.end_tangent = {second_.x, second_.y, 0.0};
    out.points.push_back(start);
    // The outer line turns here. Where a side ends in one line, the others lie
    // on it and must pass through the same place.
    const auto beside = [&](Vec3d gate, double turn_z, Vec2d away, double room_m,
                            double turn_m) {
      const double run_m = std::max(round_m, turn_m - dot(met->tip, away));
      if (run_m >= room_m)
        return gate;
      const Vec2d at = add(met->tip, scale(away, run_m));
      const double t = (run_m - round_m) / (room_m - round_m);
      return Vec3d{at.x, at.y, turn_z + (gate.z - turn_z) * t};
    };
    out.points.push_back(beside(start, in_z, first_, met->first_room_m, first_pass_m_));
    for (int step = 0; step <= steps_; ++step) {
      out.points.push_back(cubic_point(
          {turn_in.x, turn_in.y, in_z}, {first_handle.x, first_handle.y, in_z},
          {second_handle.x, second_handle.y, out_z}, {turn_out.x, turn_out.y, out_z},
          static_cast<double>(step) / steps_));
    }
    out.points.push_back(beside(end, out_z, second_, met->second_room_m, second_pass_m_));
    out.points.push_back(end);
    return out;
  }

private:
  struct meeting {
    Vec2d tip{};
    double first_room_m = 0.0;
    double second_room_m = 0.0;
  };

  std::optional<meeting> meet(Vec2d start, Vec2d end) const {
    const double sine = cross(first_, second_);
    if (std::abs(sine) <= 1e-9)
      return std::nullopt;
    const Vec2d between = subtract(end, start);
    meeting met{};
    met.first_room_m = -cross(between, second_) / sine;
    met.second_room_m = -cross(between, first_) / sine;
    met.tip = subtract(start, scale(first_, met.first_room_m));
    return met;
  }

  Vec2d first_{};
  Vec2d second_{};
  double handle_ = 0.0;
  double outer_round_m_ = 0.0;
  double first_turn_m_ = 0.0;
  double second_turn_m_ = 0.0;
  double first_pass_m_ = 0.0;
  double second_pass_m_ = 0.0;
  int steps_ = kLeastCornerSteps;
  bool turns_ = false;
};

// The edge of the site behind a walkway: straight along either road, with a
// straight cut where they meet.
struct site_corner {
  Vec2d tip{};
  Vec2d first{};
  Vec2d second{};
  double half_angle = 0.0;
  double leg_m = 0.0;
  double first_room_m = 0.0;
  double second_room_m = 0.0;

  Vec2d turn_in() const { return add(tip, scale(first, leg_m)); }
  Vec2d turn_out() const { return add(tip, scale(second, leg_m)); }
};

std::optional<site_corner> resolve_site_corner(Vec3d start, Vec3d end,
                                               Vec3d first_tangent,
                                               Vec3d second_tangent, double cut_m) {
  site_corner corner{};
  corner.first = normalize(flat(first_tangent));
  corner.second = normalize(flat(second_tangent));
  const double sine = cross(corner.first, corner.second);
  if (std::abs(sine) <= 1e-9)
    return std::nullopt;
  const Vec2d between = subtract(flat(end), flat(start));
  corner.first_room_m = -cross(between, corner.second) / sine;
  corner.second_room_m = -cross(between, corner.first) / sine;
  if (corner.first_room_m < -distance_epsilon || corner.second_room_m < -distance_epsilon)
    return std::nullopt;
  corner.tip = subtract(flat(start), scale(corner.first, corner.first_room_m));
  corner.half_angle =
      0.5 * std::acos(std::clamp(dot(corner.first, corner.second), -1.0, 1.0));
  corner.leg_m = std::max(0.0, std::min({cut_m / (2.0 * std::sin(corner.half_angle)),
                                         corner.first_room_m, corner.second_room_m}));
  return corner;
}

// Its points stand across from those of the kerb.
corner_rail site_rail(const site_corner &corner, Vec3d start, Vec3d end,
                      const corner_rail &kerb, bool first_has_walkway,
                      bool second_has_walkway) {
  const auto &[tip, first, second, half_angle, leg_m, first_room_m, second_room_m] = corner;
  // Without a walkway the edge is the kerb's own, and as high.
  double in_z = first_has_walkway ? start.z : kerb.points[1].z;
  double out_z = second_has_walkway ? end.z : kerb.points[kerb.points.size() - 2].z;
  // A corner that is not cut has no length to change its height over.
  const bool sharp = leg_m <= distance_epsilon;
  if (sharp)
    in_z = out_z = !first_has_walkway    ? in_z
                   : !second_has_walkway ? out_z
                                         : std::min(in_z, out_z);
  const double cut_run_m = 2.0 * leg_m * std::sin(half_angle);
  // Measured from where the cut starts: before it lies the first road's edge.
  const auto place = [&](double at_m) {
    const bool past = at_m > cut_run_m;
    if (at_m >= 0.0 && !past) {
      const double t = sharp ? 0.0 : at_m / cut_run_m;
      const Vec2d at = add(tip, add(scale(first, leg_m * (1.0 - t)), scale(second, leg_m * t)));
      return Vec3d{at.x, at.y, in_z + (out_z - in_z) * t};
    }
    const double on_m = past ? at_m - cut_run_m : -at_m;
    const double run_m = (past ? second_room_m : first_room_m) - leg_m;
    const double t = run_m <= distance_epsilon ? 0.0 : std::min(1.0, on_m / run_m);
    const Vec2d at = add(tip, scale(past ? second : first, leg_m + run_m * t));
    return past ? Vec3d{at.x, at.y, out_z + (end.z - out_z) * t}
                : Vec3d{at.x, at.y, in_z + (start.z - in_z) * t};
  };
  const double side_of = cross(first, second) > 0.0 ? 1.0 : -1.0;
  const Vec2d first_inward{-first.y * side_of, first.x * side_of};
  const Vec2d second_inward{second.y * side_of, -second.x * side_of};
  // What of the edge lies straight across the walkway from the kerb: where the
  // last of its lines is passed on the way in.
  const auto across = [&](const Vec3d &kerb_point, Vec2d inward) {
    const Vec2d from = flat(kerb_point);
    double farthest_m = -distance_epsilon;
    double at_m = 0.0;
    const auto meet = [&](Vec2d origin, Vec2d direction, Vec2d site, auto measured) {
      const double facing = cross(inward, direction);
      if (dot(inward, site) <= 1e-9 || std::abs(facing) <= 1e-9)
        return;
      const Vec2d to = subtract(origin, from);
      const double away_m = cross(to, direction) / facing;
      if (away_m <= farthest_m)
        return;
      farthest_m = away_m;
      at_m = measured(cross(to, inward) / facing);
    };
    meet(tip, first, first_inward, [&](double run_m) { return std::min(0.0, leg_m - run_m); });
    meet(tip, second, second_inward,
         [&](double run_m) { return cut_run_m + std::max(0.0, run_m - leg_m); });
    if (!sharp)
      meet(add(tip, scale(first, leg_m)), normalize(subtract(second, first)),
           normalize(add(first, second)),
           [&](double run_m) { return std::clamp(run_m, 0.0, cut_run_m); });
    return at_m;
  };
  std::vector<double> places{across(kerb.points[1], first_inward)};
  const std::size_t steps = kerb.points.size() - 5;
  const double turn_rad = std::numbers::pi - 2.0 * half_angle;
  for (std::size_t step = 0; step <= steps; ++step) {
    const double turned = turn_rad * static_cast<double>(step) / static_cast<double>(steps);
    const Vec2d inward = add(scale(first_inward, std::cos(turned)), scale(first, std::sin(turned)));
    places.push_back(across(kerb.points[step + 2], inward));
  }
  places.push_back(across(kerb.points[kerb.points.size() - 2], second_inward));
  for (std::size_t index = 1; index < places.size(); ++index)
    places[index] = std::max(places[index], places[index - 1]);
  // The line has to pass through its own corners, each beside the last point of
  // the kerb that still faces the straight before it.
  const auto last = std::prev(places.end());
  const auto past_start = std::ranges::upper_bound(places, distance_epsilon);
  const auto cut_start = past_start == places.begin() ? past_start : std::prev(past_start);
  const auto cut_end =
      std::min(last, std::ranges::lower_bound(places, cut_run_m - distance_epsilon));
  *cut_start = 0.0;
  *cut_end = cut_run_m;
  corner_rail rail{};
  rail.start_tangent = {-first.x, -first.y, 0.0};
  rail.end_tangent = {second.x, second.y, 0.0};
  rail.points.push_back(start);
  for (const double at_m : places)
    rail.points.push_back(place(at_m));
  rail.points.push_back(end);
  // Faces share an edge only where their points are the very same.
  for (std::size_t index = 1; index + 1 < rail.points.size(); ++index) {
    for (const Vec3d &same : {kerb.points[1], kerb.points[kerb.points.size() - 2],
                              kerb.points[index]}) {
      if (magnitude(subtract(flat(rail.points[index]), flat(same))) <= distance_epsilon)
        rail.points[index] = same;
    }
  }
  return rail;
}

struct side {
  ApproachKey approach{};
  Vec3d tangent{};
  std::vector<Vec3d> chain{};
  std::vector<Vec2d> profile{};
  Vec3d outward{};
  std::vector<RenderStyleRef> faces{};
  std::vector<Vec3d> face_normals{};
  Vec3d painted_edge{};
  std::uint64_t carriageway_boundary_id = 0;
  std::uint64_t outer_boundary_id = 0;
  BoundaryRole carriageway_boundary_role = BoundaryRole::kOuterEdge;
  bool carriageway_is_painted = false;
  bool follows_section_order = false;
  // Only on a side that ends its neighbour's edge: the road below that end.
  std::vector<Vec3d> below{};
  // Only where that end lies before the mouth, on the cut of the corner.
  std::optional<Vec3d> mouth{};

  const Vec3d &road_edge() const { return mouth.has_value() ? *mouth : chain.front(); }
};

double lateral_projection(const ConnectionGate &gate, const side &value) {
  return (value.chain.front().x - gate.position.x) * gate.lateral.x +
         (value.chain.front().y - gate.position.y) * gate.lateral.y;
}

// A road without anything at its edge would have the gutter of the next one run
// out to a point. A gutter comes in blocks of one width, so it goes round the
// corner whole and stops square at the mouth.
void end_edge_of(const side &from, const side &opposite, const ConnectionGate &gate, side &to) {
  const double width_m = from.profile.back().x;
  const double lateral_m = (to.chain.front().x - gate.position.x) * gate.lateral.x +
                           (to.chain.front().y - gate.position.y) * gate.lateral.y;
  const double mirror = gate.approach.endpoint_role == EndpointRole::kEnd ? -1.0 : 1.0;
  const double inward =
      dot3(subtract3(opposite.chain.front(), to.chain.front()), gate.lateral) > 0.0 ? 1.0 : -1.0;
  const auto section_lateral = [&](double from_carriageway_m) {
    return mirror * (lateral_m + inward * (width_m - from_carriageway_m));
  };
  const double foot_m = height_at(gate.boundaries, section_lateral(0.0));
  std::vector<Vec3d> chain{};
  for (const Vec2d &point : from.profile) {
    const double at_m = section_lateral(point.x);
    chain.push_back(gate_point_at(gate, at_m, foot_m + point.y - from.profile.front().y));
    to.below.push_back(gate_point_at(gate, at_m, height_at(gate.boundaries, at_m)));
  }
  to.chain = std::move(chain);
  to.profile = from.profile;
  to.faces = from.faces;
  const Vec3d along = scale3(gate.tangent, mirror);
  for (std::size_t face = 0; face + 1 < to.chain.size(); ++face) {
    const Vec3d edge = subtract3(to.chain[face + 1], to.chain[face]);
    to.face_normals.push_back(cross3(along, to.follows_section_order ? edge : scale3(edge, -1.0)));
  }
}

// Leaves of the rails round a cut corner what lies before they turn off the cut.
void stop_on_cut(const corner_cut &cut, std::vector<corner_rail> &rails, side &bare, bool at_start) {
  const auto turn = static_cast<std::ptrdiff_t>((rails.front().points.size() - 2) / 2);
  const Vec2d on = scale(normalize(subtract(cut.end, cut.start)), at_start ? -1.0 : 1.0);
  bare.chain.clear();
  for (corner_rail &rail : rails) {
    if (at_start) {
      rail.points.erase(rail.points.begin(), rail.points.begin() + turn);
      rail.start_tangent = {-on.x, -on.y, 0.0};
    } else {
      rail.points.erase(rail.points.end() - turn, rail.points.end());
      rail.end_tangent = {on.x, on.y, 0.0};
    }
    bare.chain.push_back(at_start ? rail.points.front() : rail.points.back());
  }
  bare.tangent = {on.x, on.y, 0.0};
  const double width_m = bare.profile.back().x;
  for (std::size_t index = 0; index < bare.below.size(); ++index) {
    const double t = width_m <= 0.0 ? 0.0 : bare.profile[index].x / width_m;
    const Vec3d &at = bare.chain[index];
    bare.below[index] = {at.x, at.y, bare.chain.front().z + (bare.mouth->z - bare.chain.front().z) * t};
  }
}

const ResolvedJunctionCorner *corner_between(
    const std::vector<ResolvedJunctionCorner> &corners,
    const ApproachKey &a, const ApproachKey &b) {
  const auto found = std::find_if(
      corners.begin(), corners.end(), [&a, &b](const auto &corner) {
        return (corner.first_approach == a && corner.second_approach == b) ||
               (corner.first_approach == b && corner.second_approach == a);
      });
  return found == corners.end() ? nullptr : &*found;
}

} // namespace

Result<ConnectionGeometry>
generate_connection_geometry(RoadNodeId node_id, const ConnectionGate &first,
                             const ConnectionGate &second,
                             const SectionEvaluation &first_section,
                             const SectionEvaluation &second_section,
                             double corner_control_m, bool folds) {
  return connection_geometry_from_gates(node_id, first, second, first_section,
                                        second_section, corner_control_m, folds);
}

Result<JunctionGeometry>
generate_junction_geometry(RoadNodeId node_id,
                           const std::vector<ApproachKey> &ordered_approaches,
                           const std::vector<ConnectionGate> &gates,
                           const std::vector<const SectionEvaluation *> &sections,
                           const std::vector<ResolvedJunctionCorner> &corners) {
  if (gates.size() != ordered_approaches.size() ||
      sections.size() != gates.size()) {
    return Result<JunctionGeometry>::Fail(
        CommitFailureCategory::kInternalError, "road junction geometry input is incomplete");
  }
  JunctionGeometry geometry{};
  geometry.node_id = node_id;
  geometry.ordered_approaches = ordered_approaches;
  std::vector<side> sides{};
  for (std::size_t index = 0; index < gates.size(); ++index) {
    const ConnectionGate &gate = gates[index];
    if (sections[index] == nullptr) {
      return Result<JunctionGeometry>::Fail(CommitFailureCategory::kInternalError,
                                            "road junction section is missing");
    }
    Result<junction_section> supported =
        resolve_junction_section(gate.boundaries, sections[index]->surface_styles);
    if (!supported.ok) {
      return Result<JunctionGeometry>::Fail(supported.failure_category,
                                            supported.error);
    }
    const ApproachKey key = gate.approach;
    const auto side_from = [&gate, &key](const junction_side &profile) {
      side resolved{};
      resolved.approach = key;
      resolved.tangent = gate.tangent;
      resolved.faces = profile.faces;
      resolved.profile = profile_of(profile);
      for (const SectionBoundarySample *sample : profile.chain)
        resolved.chain.push_back(boundary_point(gate, *sample));
      const Vec3d segment_tangent =
          gate.approach.endpoint_role == EndpointRole::kStart
              ? gate.tangent
              : scale3(gate.tangent, -1.0);
      for (std::size_t face = 0; face + 1 < resolved.chain.size(); ++face) {
        const Vec3d profile_edge =
            subtract3(resolved.chain[face + 1], resolved.chain[face]);
        const Vec3d section_edge = profile.follows_section_order
                                       ? profile_edge
                                       : scale3(profile_edge, -1.0);
        resolved.face_normals.push_back(
            cross3(segment_tangent, section_edge));
      }
      const double spread = profile.chain.back()->lateral_m -
                            profile.chain.front()->lateral_m;
      const double mirror =
          gate.approach.endpoint_role == EndpointRole::kEnd ? -1.0 : 1.0;
      resolved.outward = scale3(gate.lateral, spread < 0.0 ? -mirror : mirror);
      resolved.painted_edge =
          gate_point_at(gate, profile.chain.front()->marking_lateral_m,
                        profile.chain.front()->height_m);
      resolved.carriageway_boundary_id = profile.chain.front()->boundary_id;
      resolved.outer_boundary_id = profile.chain.back()->boundary_id;
      resolved.carriageway_boundary_role = profile.chain.front()->role;
      resolved.carriageway_is_painted = profile.chain.front()->marking.enabled;
      resolved.follows_section_order = profile.follows_section_order;
      return resolved;
    };
    std::array<side, 2> gate_sides{
        side_from(supported.value.left),
        side_from(supported.value.right),
    };
    std::sort(gate_sides.begin(), gate_sides.end(),
              [&gate](const side &a, const side &b) {
                return lateral_projection(gate, a) <
                       lateral_projection(gate, b);
              });
    sides.push_back(gate_sides[0]);
    sides.push_back(gate_sides[1]);
  }
  if (gates.size() < 3 || sides.size() < 6) {
    return Result<JunctionGeometry>::Fail(
        CommitFailureCategory::kInternalError, "road junction resolved geometry is incomplete");
  }

  for (std::size_t index = 0; index < sides.size(); ++index) {
    side &a = sides[index];
    side &b = sides[(index + 1) % sides.size()];
    if (a.approach == b.approach || (a.chain.size() == 1) == (b.chain.size() == 1))
      continue;
    const ResolvedJunctionCorner *corner = corner_between(corners, a.approach, b.approach);
    if (corner == nullptr || corner->walkway_behind())
      continue;
    const bool first_is_bare = a.chain.size() == 1;
    side &bare = first_is_bare ? a : b;
    const side &opposite = first_is_bare ? sides[(index + sides.size() - 1) % sides.size()]
                                         : sides[(index + 2) % sides.size()];
    const double room_m =
        magnitude(subtract(flat(opposite.chain.front()), flat(bare.chain.front())));
    const side &edged = first_is_bare ? b : a;
    if (edged.profile.back().x >= 0.5 * room_m)
      continue;
    // With nothing to run on into, it has no reason to turn off the cut.
    if (resolve_corner_cut(a.chain.back(), b.chain.back(), a.tangent, b.tangent, corner->cut_m))
      bare.mouth = bare.chain.front();
    end_edge_of(edged, opposite, gates[(first_is_bare ? index : (index + 1) % sides.size()) / 2], bare);
  }

  std::vector<Vec3d> asphalt_perimeter{};
  for (std::size_t index = 0; index < sides.size(); ++index) {
    side &a = sides[index];
    side &b = sides[(index + 1) % sides.size()];
    asphalt_perimeter.push_back(a.road_edge());
    if (a.approach == b.approach) {
      // The road is crowned, so a straight edge between its sides would leave
      // a gap under everything that stands higher.
      const ConnectionGate &gate = gates[index / 2];
      std::vector<Vec3d> crown = crown_at(gate, *sections[index / 2]);
      if (gate.approach.endpoint_role == EndpointRole::kEnd)
        std::reverse(crown.begin(), crown.end());
      const Vec2d across = subtract(flat(b.road_edge()), flat(a.road_edge()));
      std::erase_if(crown, [&](const Vec3d &point) {
        const double on = dot(subtract(flat(point), flat(a.road_edge())), across);
        return on <= distance_epsilon || on >= dot(across, across) - distance_epsilon;
      });
      asphalt_perimeter.insert(asphalt_perimeter.end(), crown.begin(),
                               crown.end());
      continue;
    }
    const ResolvedJunctionCorner *corner =
        corner_between(corners, a.approach, b.approach);
    if (corner == nullptr) {
      return Result<JunctionGeometry>::Fail(
          CommitFailureCategory::kInternalError,
          "road junction corner resolution is missing");
    }
    const bool in_order = corner->first_approach == a.approach;
    const bool walkway_a = in_order ? corner->first_has_walkway : corner->second_has_walkway;
    const bool walkway_b = in_order ? corner->second_has_walkway : corner->first_has_walkway;
    std::vector<side_pair> pairs{};
    std::optional<site_corner> site{};
    if (corner->walkway_behind()) {
      pairs = pair_sides_behind(a.profile, walkway_a, b.profile, walkway_b);
      site = resolve_site_corner(a.chain.back(), b.chain.back(), a.tangent,
                                 b.tangent, corner->cut_m);
    } else {
      pairs = pair_sides(a.profile, b.profile);
    }
    const std::optional<corner_cut> cut =
        corner->walkway_behind()
            ? std::nullopt
            : resolve_corner_cut(a.chain.back(), b.chain.back(), a.tangent,
                                 b.tangent, corner->cut_m);
    const side_pair &round_at =
        corner->walkway_behind() ? pairs[pairs.size() - 2] : pairs.back();
    rounded_corner rounded(a.chain[round_at.first], b.chain[round_at.second],
                           a.tangent, b.tangent, corner->radius_m);
    if (site.has_value() && !walkway_a)
      rounded.pass_first(site->turn_in());
    if (site.has_value() && !walkway_b)
      rounded.pass_second(site->turn_out());
    const auto rail_between = [&](Vec3d start, Vec3d end) {
      if (cut.has_value())
        return cut_corner_rail(*cut, start, end);
      if (std::optional<corner_rail> rail = rounded.rail(start, end))
        return *std::move(rail);
      const std::vector<curve_frame> frames = resolved_curve_frames(
          start, end, a.tangent, b.tangent, 0.0, 0.0,
          rounded.steps() + 4);
      corner_rail rail{};
      if (frames.empty())
        return rail;
      rail.start_tangent = frames.front().tangent;
      rail.end_tangent = frames.back().tangent;
      rail.points.reserve(frames.size());
      for (const curve_frame &frame : frames)
        rail.points.push_back(frame.position);
      return rail;
    };
    std::vector<corner_rail> swept{};
    for (const side_pair &pair : pairs) {
      const Vec3d &start = a.chain[pair.first];
      const Vec3d &end = b.chain[pair.second];
      swept.push_back(site.has_value() && &pair == &pairs.back()
                          ? site_rail(*site, start, end, swept.back(), walkway_a, walkway_b)
                          : rail_between(start, end));
      for (std::size_t index = 0; swept.size() > 1 && index < swept.back().points.size() &&
                                  index < swept[swept.size() - 2].points.size();
           ++index) {
        Vec3d &point = swept.back().points[index];
        const Vec2d same = flat(swept[swept.size() - 2].points[index]);
        if (magnitude(subtract(flat(point), same)) <= distance_epsilon)
          point = {same.x, same.y, point.z};
      }
      if (swept.back().points.empty()) {
        return Result<JunctionGeometry>::Fail(
            CommitFailureCategory::kNotImplemented,
            "road junction boundary curve is degenerate");
      }
    }
    if (a.mouth.has_value())
      stop_on_cut(*cut, swept, a, true);
    if (b.mouth.has_value())
      stop_on_cut(*cut, swept, b, false);
    // Where nothing runs straight and nothing turns, every rail stands still.
    const auto repeats = [&swept](std::size_t point) {
      return std::ranges::all_of(swept, [point](const corner_rail &rail) {
        return magnitude(subtract(flat(rail.points[point]),
                                  flat(rail.points[point + 1]))) <= distance_epsilon;
      });
    };
    for (std::size_t point = swept.front().points.size() - 1; point-- > 0;) {
      const std::size_t count = swept.front().points.size();
      if (count <= 2 || !repeats(point))
        continue;
      const auto gone = static_cast<std::ptrdiff_t>(point + 2 == count ? point : point + 1);
      for (corner_rail &rail : swept)
        rail.points.erase(rail.points.begin() + gone);
    }
    std::vector<Vec3d> road_edge = swept.front().points;
    if (a.mouth.has_value()) {
      road_edge.insert(road_edge.begin(), a.below.rbegin(), std::prev(a.below.rend()));
      road_edge.insert(road_edge.begin(), *a.mouth);
    }
    if (b.mouth.has_value()) {
      road_edge.insert(road_edge.end(), std::next(b.below.begin()), b.below.end());
      road_edge.push_back(*b.mouth);
    }
    for (std::size_t point = 1; point + 1 < road_edge.size(); ++point) {
      const Vec3d &next = road_edge[point];
      if (magnitude(subtract(flat(next), flat(asphalt_perimeter.back()))) >
              distance_epsilon &&
          magnitude(subtract(flat(next), flat(b.road_edge()))) > distance_epsilon)
        asphalt_perimeter.push_back(next);
    }
    std::vector<Vec3d> painted =
        rail_between(a.painted_edge, b.painted_edge).points;
    painted.erase(std::unique(painted.begin(), painted.end(),
                              [](const Vec3d &left, const Vec3d &right) {
                                return magnitude(subtract(flat(left), flat(right))) <=
                                       distance_epsilon;
                              }),
                  painted.end());
    geometry.perimeter_curves.push_back(
        ResolvedBoundaryCurve{a.carriageway_boundary_id,
                              b.carriageway_boundary_id,
                              a.carriageway_boundary_role ==
                                      b.carriageway_boundary_role
                                  ? a.carriageway_boundary_role
                                  : BoundaryRole::kOuterEdge,
                              a.carriageway_is_painted && b.carriageway_is_painted,
                              road_edge,
                              painted,
                              a.approach,
                              b.approach});
    for (std::size_t face = 0; face + 1 < swept.size(); ++face) {
      const bool owned_by_start =
          first_owns_face(a.profile, b.profile, pairs[face], pairs[face + 1]);
      const side &owner = owned_by_start ? a : b;
      const std::size_t index = owned_by_start ? pairs[face].first : pairs[face].second;
      const Vec3d profile_edge =
          owned_by_start
              ? subtract3(swept[face + 1].points.front(),
                          swept[face].points.front())
              : subtract3(swept[face + 1].points.back(),
                          swept[face].points.back());
      const Vec3d curve_normal =
          cross3(owned_by_start ? swept[face].start_tangent
                                : swept[face].end_tangent,
                 profile_edge);
      const SurfaceWinding winding =
          dot3(owner.face_normals[index], curve_normal) >= 0.0
              ? SurfaceWinding::kLeftToRight
              : SurfaceWinding::kRightToLeft;
      geometry.surface_strips.push_back(ResolvedSurfaceStrip{
          owner.faces[index], a.carriageway_boundary_id, b.outer_boundary_id,
          swept[face].points, swept[face + 1].points, winding});
    }
    for (const side *ended : {&a, &b}) {
      if (ended->below.empty())
        continue;
      const Vec3d across = subtract3(ended->below.back(), ended->below.front());
      const bool faces_road = dot3(cross3(across, {0.0, 0.0, 1.0}), ended->tangent) > 0.0;
      geometry.surface_strips.push_back(ResolvedSurfaceStrip{
          ended->faces.front(), a.carriageway_boundary_id, b.outer_boundary_id,
          ended->below, ended->chain,
          faces_road ? SurfaceWinding::kLeftToRight : SurfaceWinding::kRightToLeft, true});
    }
  }
  const double perimeter_area = signed_area_xy(asphalt_perimeter);
  if (std::abs(perimeter_area) <= 1e-9) {
    return Result<JunctionGeometry>::Fail(
        CommitFailureCategory::kInternalError,
        "road junction perimeter has zero signed area");
  }
  if (perimeter_area < 0.0)
    std::reverse(asphalt_perimeter.begin(), asphalt_perimeter.end());
  geometry.surface_regions.push_back(ResolvedSurfaceRegion{
      RenderStyleFromSurface(builtin_surface_styles::kAsphalt),
      std::move(asphalt_perimeter)});
  return Result<JunctionGeometry>::Ok(std::move(geometry));
}

} // namespace city::road::internal
