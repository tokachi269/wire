// Areas that follow no line: a paved outline that roads open into, with islands
// inside it. docs/road/architecture.md has the rules.
#include "generation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "../geometry/area_ring.hpp"
#include "../geometry/geometry.hpp"
#include "../geometry/junction.hpp"
#include "../geometry/section.hpp"
#include "../geometry/side_profile.hpp"
#include "../lookup.hpp"
#include "vertical.hpp"

namespace city::road::generation {
namespace {

using internal::add;
using internal::cross;
using internal::dot;
using internal::flat;
using internal::RingCorner;
using internal::scale;
using internal::side_pair;
using internal::subtract;
using internal::TurnedCorner;

constexpr double kLeastFacing = 0.35;
constexpr double kSpareM = 1e-6;
constexpr std::string_view kBaysInCorner = "vehicles would stand in a rounded corner";
constexpr double kToothRadiusM = 0.5;

Vec2d left_of(Vec2d along) { return {-along.y, along.x}; }

// What stands along an edge, from the carriageway outward.
struct EdgeShape {
  std::vector<Vec2d> profile{};
  std::vector<RenderStyleRef> faces{};
  double walkway_m = 0.0;

  [[nodiscard]] double width_m() const { return profile.back().x; }
  [[nodiscard]] bool has_walkway() const { return walkway_m > internal::distance_epsilon; }
};

EdgeShape shape_of(const internal::junction_side &side,
                   const RoadLayoutTemplate &section, RoadSide which) {
  return {internal::profile_of(side), side.faces,
          internal::walkway_behind_kerb_m(section, which)};
}

Result<EdgeShape> edge_of(const SavedRoadGraph &graph, const AreaRing &ring) {
  using Out = Result<EdgeShape>;
  const RoadLayoutTemplate &section = *internal::find_template(graph, ring.edge_template);
  const Result<SectionEvaluation> evaluated = internal::section_of(section);
  if (!evaluated.ok)
    return Out::Fail(evaluated.failure_category, evaluated.error);
  const auto sides = internal::resolve_junction_section(
      evaluated.value.boundaries, evaluated.value.surface_styles);
  if (!sides.ok)
    return Out::Fail(sides.failure_category, sides.error);
  return Out::Ok(shape_of(ring.edge_side == RoadSide::kRight ? sides.value.left
                                                             : sides.value.right,
                          section, ring.edge_side));
}

struct MouthSide {
  EdgeShape shape{};
  std::vector<Vec3d> points{};
};
// The end of a road, seen on the way into the area.
struct Mouth {
  Vec2d into{};
  ConnectionGate gate{};
  double radius_m = 0.0;
  MouthSide left{};
  MouthSide right{};
  // From the left side to the right one.
  std::vector<Vec3d> crown{};
};

Result<Mouth> mouth_at(const SavedRoadGraph &graph, RoadNodeId node_id,
                       const SegmentIndex &segments) {
  using Out = Result<Mouth>;
  const RoadSegment &source = **graph.segments.referring(node_id).begin();
  const ApproachKey key = internal::make_approach_key(source, node_id);
  const DerivedSegment *segment = segments.find(source.id);
  if (segment == nullptr)
    return Out::Fail(CommitFailureCategory::kInternalError, "road into an area is missing");
  const bool at_start = key.endpoint_role == EndpointRole::kStart;
  const double distance_m = at_start ? segment->surface_start_m : segment->surface_end_m;
  const Result<RoadFrame> frame = road_frame_at(*segment, distance_m);
  const SectionEvaluation *section = FindSectionAt(*segment, distance_m);
  if (!frame.ok || section == nullptr)
    return Out::Fail(CommitFailureCategory::kInternalError, "road into an area has no section at its end");
  const double way = at_start ? 1.0 : -1.0;
  const auto turned = [way](const Vec3d &value) {
    return Vec3d{value.x * way, value.y * way, value.z * way};
  };
  Mouth mouth{};
  mouth.radius_m = source.corner_radius_m;
  mouth.gate.approach = key;
  mouth.gate.segment_id = source.id;
  mouth.gate.node_id = node_id;
  mouth.gate.position = frame.value.position;
  mouth.gate.tangent = turned(frame.value.tangent);
  mouth.gate.lateral = turned(frame.value.lateral);
  mouth.gate.normal = frame.value.normal;
  mouth.gate.boundaries = section->boundaries;
  mouth.into = scale(internal::normalize(flat(mouth.gate.tangent)), -1.0);
  const auto sides =
      internal::resolve_junction_section(mouth.gate.boundaries, section->surface_styles);
  if (!sides.ok)
    return Out::Fail(sides.failure_category, sides.error);
  const RoadLayoutTemplate &layout =
      *internal::find_template(graph, section->resolved_template_id);
  const auto side_of = [&](const internal::junction_side &side, RoadSide which) {
    MouthSide found{shape_of(side, layout, which), {}};
    for (const SectionBoundarySample *sample : side.chain)
      found.points.push_back(
          internal::gate_point_at(mouth.gate, sample->lateral_m, sample->height_m));
    return found;
  };
  mouth.left = side_of(sides.value.left, RoadSide::kRight);
  mouth.right = side_of(sides.value.right, RoadSide::kLeft);
  mouth.crown = internal::crown_at(mouth.gate, *section);
  const Vec2d across = subtract(flat(mouth.left.points.front()), flat(mouth.right.points.front()));
  if (dot(across, left_of(mouth.into)) < 0.0) {
    std::swap(mouth.left, mouth.right);
    std::ranges::reverse(mouth.crown);
  }
  return Out::Ok(std::move(mouth));
}

// One corner of a ring, or the end of a road in between two of them.
struct RingStop {
  RingCorner corner{};
  const Mouth *mouth = nullptr;
  // Which side of the road the corner turns from or into, if it does.
  const MouthSide *road_side = nullptr;
  bool leaves_road = false;
  std::vector<side_pair> pairs{};
  double end_m = 0.0;

  [[nodiscard]] bool is_end() const { return mouth != nullptr; }
};

using Lines = std::vector<std::vector<Vec3d>>;

// The deep end of a tooth, along the edge from where the tooth begins and in.
Vec2d deep_end_of(const AreaBays &bays) {
  const double long_m = bays.length_m * std::cos(bays.angle_rad);
  return {bays.reversed ? internal::bay_step_m(bays) - long_m : long_m,
          bays.length_m * std::sin(bays.angle_rad)};
}

class AreaBuilder {
public:
  AreaBuilder(const RoadArea &area, JunctionPlane plane) : area_(area), plane_(plane) {}

  Result<bool> lay_outline(const EdgeShape &edge, const std::vector<std::vector<Mouth>> &mouths);
  Result<bool> lay_island(const AreaRing &ring, EdgeShape edge);
  Result<JunctionGeometry> finish();
  std::vector<DerivedMarking> markings{};

private:
  Vec3d at(Vec2d point, double height_m) const {
    return {point.x, point.y, plane_elevation(plane_, point.x, point.y) + height_m};
  }
  Result<bool> make_room(std::vector<RingStop> &stops) const;
  void add_strips(const Lines &lines, const std::vector<RenderStyleRef> &faces,
                  SurfaceWinding winding);
  void lay_corner_of_road(const RingStop &stop, const EdgeShape &edge);
  void mark_bays(const AreaRing &ring, double kerb_m, double away);
  void draw(const AreaBays &bays, Vec2d from, Vec2d to);

  const RoadArea &area_;
  JunctionPlane plane_{};
  JunctionGeometry geometry_{};
  std::vector<Vec3d> paved_{};
  std::vector<Vec2d> site_{};
  std::vector<std::vector<Vec3d>> feet_{};
};

template <typename Point>
void append_run(std::vector<Point> &points, const std::vector<Point> &more) {
  points.insert(points.end(), more.begin(), more.end());
}

std::vector<internal::RingLine> lines_beside(const EdgeShape &edge, bool outward) {
  std::vector<internal::RingLine> lines{};
  for (const Vec2d &point : edge.profile) {
    const double left_m = outward ? edge.width_m() - point.x : point.x;
    lines.push_back({left_m, left_m});
  }
  return lines;
}

std::vector<Vec2d> corners_of(const AreaRing &ring) {
  std::vector<Vec2d> corners{};
  for (const AreaPoint &point : ring.points)
    corners.push_back(point.position);
  return corners;
}

// How far along its edge a rounded corner bends the edge of the carriageway.
bool bays_clear_corners(const AreaRing &ring, const std::vector<RingCorner> &corners) {
  for (std::size_t index = 0; index < corners.size(); ++index) {
    const AreaBays &bays = ring.points[index].bays;
    if (bays.kind != AreaBayKind::kParallel && bays.kind != AreaBayKind::kAngled)
      continue;
    const RingCorner &from = corners[index];
    const RingCorner &to = corners[(index + 1) % corners.size()];
    const std::vector<Vec2d> leaves = internal::turn_corner(from).lines.front();
    const std::vector<Vec2d> arrives = internal::turn_corner(to).lines.front();
    const auto along_m = [&from](Vec2d point) {
      return dot(subtract(point, from.at), from.after);
    };
    if (bays.start_m < along_m(leaves[leaves.size() - 2]) - kSpareM ||
        bays.start_m + internal::bays_length_m(bays) > along_m(arrives[1]) + kSpareM)
      return false;
  }
  return true;
}

Result<bool> AreaBuilder::make_room(std::vector<RingStop> &stops) const {
  std::vector<double> share(stops.size(), 1.0);
  for (std::size_t index = 0; index < stops.size(); ++index) {
    const std::size_t after = (index + 1) % stops.size();
    const RingStop &a = stops[index];
    const RingStop &b = stops[after];
    const double room_m =
        a.is_end()   ? b.end_m
        : b.is_end() ? a.end_m
                     : dot(subtract(b.corner.at, a.corner.at), a.corner.after);
    const std::optional<double> fits =
        room_m < -kSpareM
            ? std::nullopt
            : internal::share_of_radius(a.is_end() ? nullptr : &a.corner,
                                        b.is_end() ? nullptr : &b.corner, room_m);
    if (!fits.has_value())
      return Result<bool>::Fail(
          CommitFailureCategory::kNotImplemented,
          a.is_end() || b.is_end()
              ? "the end of a road leaves no room for its mouth in the area"
              : "an edge of the area is too short for what stands along it");
    share[index] = std::min(share[index], *fits);
    share[after] = std::min(share[after], *fits);
  }
  for (std::size_t index = 0; index < stops.size(); ++index)
    stops[index].corner.radius_m *= share[index];
  return Result<bool>::Ok(true);
}

void AreaBuilder::add_strips(const Lines &lines,
                             const std::vector<RenderStyleRef> &faces,
                             SurfaceWinding winding) {
  Lines kept(lines.size());
  for (std::size_t row = 0; row < lines.front().size(); ++row) {
    const bool repeats = row > 0 && std::ranges::all_of(lines, [row](const auto &line) {
      return internal::magnitude(subtract(flat(line[row]), flat(line[row - 1]))) <= kSpareM;
    });
    for (std::size_t index = 0; index < lines.size(); ++index) {
      if (!repeats)
        kept[index].push_back(lines[index][row]);
      else if (row + 1 == lines.front().size())
        kept[index].back() = lines[index][row];
    }
  }
  if (kept.front().size() < 2)
    return;
  for (std::size_t face = 0; face + 1 < kept.size(); ++face)
    geometry_.surface_strips.push_back(
        {faces[face], 0, 0, kept[face], kept[face + 1], winding});
}

// Between the end of a road and the edge the road opens through, one side turns
// into the other over the length of the corner.
void AreaBuilder::lay_corner_of_road(const RingStop &stop, const EdgeShape &edge) {
  const EdgeShape &road = stop.road_side->shape;
  const TurnedCorner turned = internal::turn_corner(stop.corner);
  Lines lines{};
  for (std::size_t index = 0; index < stop.pairs.size(); ++index) {
    const Vec3d &end = stop.road_side->points[stop.pairs[index].first];
    const double edge_height_m = edge.profile[stop.pairs[index].second].y;
    const double road_height_m = end.z - plane_elevation(plane_, end.x, end.y);
    std::vector<Vec2d> way = turned.lines[index];
    if (!stop.leaves_road)
      std::ranges::reverse(way);
    way.insert(way.begin(), flat(end));
    std::vector<double> along_m{0.0};
    for (std::size_t point = 1; point < way.size(); ++point)
      along_m.push_back(along_m.back() +
                        internal::magnitude(subtract(way[point], way[point - 1])));
    std::vector<Vec3d> line{end};
    for (std::size_t point = 1; point < way.size(); ++point) {
      const double t = point + 1 == way.size() ? 1.0 : along_m[point] / along_m.back();
      line.push_back(at(way[point], road_height_m * (1.0 - t) + edge_height_m * t));
    }
    if (!stop.leaves_road)
      std::ranges::reverse(line);
    lines.push_back(std::move(line));
  }
  std::vector<RenderStyleRef> faces{};
  for (std::size_t face = 0; face + 1 < stop.pairs.size(); ++face) {
    const side_pair &from = stop.pairs[face];
    const side_pair &to = stop.pairs[face + 1];
    faces.push_back(internal::first_owns_face(road.profile, edge.profile, from, to)
                        ? road.faces[from.first]
                        : edge.faces[from.second]);
  }
  add_strips(lines, faces, SurfaceWinding::kRightToLeft);
  append_run(paved_, lines.front());
  for (const Vec3d &point : lines.back())
    site_.push_back(flat(point));
}

Result<bool> AreaBuilder::lay_outline(const EdgeShape &edge,
                                      const std::vector<std::vector<Mouth>> &mouths) {
  using Out = Result<bool>;
  const std::vector<Vec2d> corners = corners_of(area_.outline);
  const std::vector<internal::RingLine> beside = lines_beside(edge, true);
  const std::size_t round_at = beside.size() - (edge.has_walkway() ? 2 : 1);
  // A site that keeps its corner limits the kerb that turns the other way.
  const auto keep_walkway = [](RingCorner &corner, double first_m, double second_m) {
    const double turn_rad = std::atan2(cross(corner.before, corner.after),
                                       dot(corner.before, corner.after));
    if (corner.last_is_square && turn_rad < 0.0)
      corner.radius_m = std::min(
          corner.radius_m, internal::kerb_radius_beside_square_site(
                               first_m, second_m, std::numbers::pi + turn_rad));
  };
  std::vector<RingStop> stops{};
  for (std::size_t index = 0; index < corners.size(); ++index) {
    const Vec2d next = corners[(index + 1) % corners.size()];
    const Vec2d along = internal::normalize(subtract(next, corners[index]));
    const Vec2d before = internal::normalize(
        subtract(corners[index], corners[(index + corners.size() - 1) % corners.size()]));
    RingStop turn{};
    turn.corner = {corners[index], before, along, area_.outline.points[index].radius_m,
                   beside, round_at, edge.has_walkway()};
    keep_walkway(turn.corner, edge.walkway_m, edge.walkway_m);
    stops.push_back(std::move(turn));

    struct Opening {
      double from_m = 0.0;
      double to_m = 0.0;
      const Mouth *mouth = nullptr;
    };
    std::vector<Opening> openings{};
    for (const Mouth &mouth : mouths[index]) {
      if (dot(mouth.into, left_of(along)) < kLeastFacing)
        return Out::Fail(CommitFailureCategory::kNotImplemented,
                         "a road does not face the edge of the area it opens through");
      const auto crossed_m = [&](const MouthSide &side) {
        const Vec2d from = subtract(flat(side.points.back()), corners[index]);
        return cross(from, mouth.into) / cross(along, mouth.into);
      };
      openings.push_back({crossed_m(mouth.left), crossed_m(mouth.right), &mouth});
    }
    std::ranges::sort(openings, {}, &Opening::from_m);
    for (const Opening &opening : openings) {
      const Mouth &mouth = *opening.mouth;
      const auto corner_at = [&](double place_m, const MouthSide &side, bool leaves_road) {
        RingStop stop{};
        const bool square = edge.has_walkway() || side.shape.has_walkway();
        stop.road_side = &side;
        stop.leaves_road = leaves_road;
        stop.pairs =
            square ? internal::pair_sides_behind(side.shape.profile, side.shape.has_walkway(),
                                                 edge.profile, edge.has_walkway())
                   : internal::pair_sides(side.shape.profile, edge.profile);
        RingCorner &corner = stop.corner;
        corner.at = add(corners[index], scale(along, place_m));
        corner.before = leaves_road ? mouth.into : along;
        corner.after = leaves_road ? along : scale(mouth.into, -1.0);
        corner.radius_m = mouth.radius_m;
        corner.last_is_square = square;
        for (const side_pair &pair : stop.pairs) {
          const double road_m = side.shape.width_m() - side.shape.profile[pair.first].x;
          const double edge_m = edge.width_m() - edge.profile[pair.second].x;
          corner.lines.push_back(leaves_road ? internal::RingLine{road_m, edge_m}
                                             : internal::RingLine{edge_m, road_m});
        }
        corner.round_at = corner.lines.size() - (square ? 2 : 1);
        keep_walkway(corner, side.shape.walkway_m, edge.walkway_m);
        stop.end_m = dot(subtract(corner.at, flat(side.points.back())), mouth.into);
        return stop;
      };
      stops.push_back(corner_at(opening.from_m, mouth.left, false));
      RingStop end{};
      end.mouth = &mouth;
      stops.push_back(std::move(end));
      stops.push_back(corner_at(opening.to_m, mouth.right, true));
    }
  }
  if (const Result<bool> fits = make_room(stops); !fits.ok)
    return fits;
  std::vector<RingCorner> turns{};
  for (const RingStop &stop : stops) {
    if (!stop.is_end() && stop.road_side == nullptr)
      turns.push_back(stop.corner);
  }
  double mouth_from_m = 0.0;
  std::size_t edge_at = 0;
  for (std::size_t index = 0; index < stops.size(); ++index) {
    const RingStop &stop = stops[index];
    if (stop.is_end())
      continue;
    if (stop.road_side == nullptr) {
      edge_at = index == 0 ? 0 : edge_at + 1;
      continue;
    }
    const double at_m = internal::magnitude(subtract(stop.corner.at, corners[edge_at]));
    const TurnedCorner turned = internal::turn_corner(stop.corner);
    if (!stop.leaves_road) {
      mouth_from_m = at_m - turned.before_m;
      continue;
    }
    const AreaBays &bays = area_.outline.points[edge_at].bays;
    if (bays.kind != AreaBayKind::kNone && at_m + turned.after_m > bays.start_m &&
        mouth_from_m < bays.start_m + internal::bays_length_m(bays))
      return Out::Fail(CommitFailureCategory::kNotImplemented,
                       "vehicles would stand in the mouth of a road");
  }
  if (!bays_clear_corners(area_.outline, turns))
    return Out::Fail(CommitFailureCategory::kNotImplemented, std::string(kBaysInCorner));

  if (const auto end = std::ranges::find_if(stops, &RingStop::is_end); end != stops.end())
    std::ranges::rotate(stops, end);
  Lines run(beside.size());
  const auto continue_run = [&](std::size_t line, const std::vector<Vec2d> &points) {
    for (const Vec2d &point : points)
      run[line].push_back(at(point, edge.profile[line].y));
  };
  const auto row_beside = [&](const RingStop &stop) {
    const TurnedCorner turned = internal::turn_corner(stop.corner);
    const Vec2d along = stop.leaves_road ? stop.corner.after : stop.corner.before;
    const Vec2d place = add(stop.corner.at,
                            scale(along, stop.leaves_road ? turned.after_m : -turned.before_m));
    for (std::size_t line = 0; line < beside.size(); ++line)
      continue_run(line, {add(place, scale(left_of(along), beside[line].before_m))});
  };
  const auto finish_run = [&] {
    if (run.front().empty())
      return;
    add_strips(run, edge.faces, SurfaceWinding::kRightToLeft);
    append_run(paved_, run.front());
    for (const Vec3d &point : run.back())
      site_.push_back(flat(point));
    run.assign(beside.size(), {});
  };
  for (const RingStop &stop : stops) {
    if (stop.is_end()) {
      append_run(paved_, stop.mouth->crown);
    } else if (stop.road_side == nullptr) {
      const TurnedCorner turned = internal::turn_corner(stop.corner);
      for (std::size_t line = 0; line < beside.size(); ++line)
        continue_run(line, turned.lines[line]);
    } else if (stop.leaves_road) {
      lay_corner_of_road(stop, edge);
      row_beside(stop);
    } else {
      row_beside(stop);
      finish_run();
      lay_corner_of_road(stop, edge);
    }
  }
  if (!stops.front().is_end()) {
    for (std::vector<Vec3d> &line : run)
      line.push_back(line.front());
  }
  finish_run();
  mark_bays(area_.outline, edge.width_m(), 1.0);
  return Out::Ok(true);
}

Result<bool> AreaBuilder::lay_island(const AreaRing &ring, EdgeShape edge) {
  using Out = Result<bool>;
  const std::vector<Vec2d> corners = corners_of(ring);
  std::vector<Vec2d> places{};
  std::vector<double> radii{};
  for (std::size_t index = 0; index < corners.size(); ++index) {
    places.push_back(corners[index]);
    radii.push_back(ring.points[index].radius_m);
    const AreaBays &bays = ring.points[index].bays;
    if (bays.kind != AreaBayKind::kSawtooth)
      continue;
    const Vec2d along = internal::normalize(
        subtract(corners[(index + 1) % corners.size()], corners[index]));
    const Vec2d deep = deep_end_of(bays);
    const double step_m = internal::bay_step_m(bays);
    const auto put = [&](double along_m, double into_m) {
      places.push_back(add(corners[index], add(scale(along, along_m),
                                               scale(left_of(along), into_m))));
      radii.push_back(std::min(kToothRadiusM, deep.y * 0.25));
    };
    for (std::uint32_t bay = 0; bay < bays.count; ++bay) {
      const double from_m = bays.start_m + bay * step_m;
      put(from_m, 0.0);
      put(from_m + deep.x, deep.y);
    }
    put(bays.start_m + bays.count * step_m, 0.0);
  }
  // Teeth that begin or end at a corner leave the same place twice.
  for (std::size_t index = places.size(); index-- > 0;) {
    const std::size_t next = (index + 1) % places.size();
    if (internal::magnitude(subtract(places[index], places[next])) > kSpareM)
      continue;
    places.erase(places.begin() + static_cast<std::ptrdiff_t>(next));
    radii.erase(radii.begin() + static_cast<std::ptrdiff_t>(next));
  }
  const RenderStyleRef top = edge.faces.back();
  edge.profile.pop_back();
  edge.faces.pop_back();
  std::vector<RingStop> stops{};
  for (std::size_t index = 0; index < places.size(); ++index) {
    const Vec2d before = places[(index + places.size() - 1) % places.size()];
    const Vec2d after = places[(index + 1) % places.size()];
    RingStop turn{};
    turn.corner = {places[index], internal::normalize(subtract(places[index], before)),
                   internal::normalize(subtract(after, places[index])), radii[index],
                   lines_beside(edge, false), 0, false};
    stops.push_back(std::move(turn));
  }
  if (const Result<bool> fits = make_room(stops); !fits.ok)
    return fits;
  std::vector<RingCorner> turns{};
  for (const Vec2d &corner : corners)
    turns.push_back(std::ranges::min_element(stops, {}, [&corner](const RingStop &stop) {
                      return internal::magnitude(subtract(stop.corner.at, corner));
                    })->corner);
  if (!bays_clear_corners(ring, turns))
    return Out::Fail(CommitFailureCategory::kNotImplemented, std::string(kBaysInCorner));
  Lines lines(edge.profile.size());
  for (const RingStop &stop : stops) {
    const TurnedCorner turned = internal::turn_corner(stop.corner);
    for (std::size_t line = 0; line < lines.size(); ++line) {
      for (const Vec2d &point : turned.lines[line])
        lines[line].push_back(at(point, edge.profile[line].y));
    }
  }
  for (std::vector<Vec3d> &line : lines)
    line.push_back(line.front());
  add_strips(lines, edge.faces, SurfaceWinding::kLeftToRight);
  feet_.push_back(lines.front());
  geometry_.surface_regions.push_back({top, lines.back(), {}});
  mark_bays(ring, 0.0, -1.0);
  return Out::Ok(true);
}

void AreaBuilder::draw(const AreaBays &bays, Vec2d from, Vec2d to) {
  DerivedMarking line{};
  line.owner.kind = MarkingOwner::Kind::kArea;
  line.owner.area_id = area_.id;
  line.role = MarkingRole::kFree;
  line.style_id = bays.style_id;
  line.paint = bays.paint;
  line.points = {at(from, 0.0), at(to, 0.0)};
  markings.push_back(std::move(line));
}

// `away` is the way from the kerb to the vehicles, to the left of the ring.
void AreaBuilder::mark_bays(const AreaRing &ring, double kerb_m, double away) {
  const std::vector<Vec2d> corners = corners_of(ring);
  for (std::size_t index = 0; index < corners.size(); ++index) {
    const AreaBays &bays = ring.points[index].bays;
    if (bays.kind == AreaBayKind::kNone)
      continue;
    const Vec2d along = internal::normalize(
        subtract(corners[(index + 1) % corners.size()], corners[index]));
    const Vec2d from = add(corners[index], scale(left_of(along), kerb_m));
    const auto place = [&](double along_m, double off_m) {
      return add(from, add(scale(along, along_m), scale(left_of(along), off_m * away)));
    };
    const double step_m = internal::bay_step_m(bays);
    const double end_m = bays.start_m + bays.count * step_m;
    if (bays.kind == AreaBayKind::kParallel) {
      draw(bays, place(bays.start_m, bays.width_m), place(end_m, bays.width_m));
      for (std::uint32_t bay = 0; bay <= bays.count; ++bay) {
        const double at_m = bays.start_m + bay * step_m;
        draw(bays, place(at_m, 0.0), place(at_m, bays.width_m));
      }
      continue;
    }
    if (bays.kind == AreaBayKind::kAngled) {
      const double lean_m = bays.length_m * std::cos(bays.angle_rad);
      const double out_m = bays.length_m * std::sin(bays.angle_rad);
      for (std::uint32_t bay = 0; bay <= bays.count; ++bay) {
        const double at_m = bays.start_m + bay * step_m;
        draw(bays, place(at_m + (bays.reversed ? 0.0 : lean_m), 0.0),
             place(at_m + (bays.reversed ? lean_m : 0.0), out_m));
      }
      continue;
    }
    const Vec2d deep = deep_end_of(bays);
    const double face_m = bays.length_m * std::tan(bays.angle_rad);
    for (std::uint32_t bay = 0; bay < bays.count; ++bay) {
      const double from_m = bays.start_m + bay * step_m;
      const Vec2d inner = place(from_m + deep.x, -deep.y);
      const Vec2d outer = place(from_m + (bays.reversed ? step_m : 0.0), 0.0);
      const Vec2d out = scale(left_of(internal::normalize(subtract(outer, inner))),
                              bays.reversed ? away : -away);
      const Vec2d off = scale(out, bays.width_m);
      draw(bays, add(inner, off), add(outer, off));
      draw(bays, outer, add(outer, off));
      // The next tooth already stands along the rest of this side.
      if (face_m < bays.width_m)
        draw(bays, add(inner, scale(out, face_m)), add(inner, off));
    }
  }
}

Result<JunctionGeometry> AreaBuilder::finish() {
  using Out = Result<JunctionGeometry>;
  const auto without_repeats = [](std::vector<Vec3d> points) {
    std::vector<Vec3d> kept{};
    for (const Vec3d &point : points) {
      if (kept.empty() || internal::magnitude(subtract(flat(point), flat(kept.back()))) > kSpareM)
        kept.push_back(point);
    }
    while (kept.size() > 1 &&
           internal::magnitude(subtract(flat(kept.front()), flat(kept.back()))) <= kSpareM)
      kept.pop_back();
    return kept;
  };
  const auto flat_ring = [](const std::vector<Vec3d> &points) {
    std::vector<Vec2d> ring{};
    for (const Vec3d &point : points)
      ring.push_back(flat(point));
    return ring;
  };
  for (ResolvedSurfaceRegion &region : geometry_.surface_regions)
    region.perimeter = without_repeats(std::move(region.perimeter));
  ResolvedSurfaceRegion paved{RenderStyleFromSurface(builtin_surface_styles::kAsphalt),
                              without_repeats(std::move(paved_)), {}};
  for (std::vector<Vec3d> &foot : feet_)
    paved.holes.push_back(without_repeats(std::move(foot)));
  const std::vector<Vec2d> edge = flat_ring(paved.perimeter);
  if (internal::ring_crosses_itself(edge) || internal::ring_crosses_itself(site_) ||
      internal::ring_area_m2(edge) <= 0.0)
    return Out::Fail(CommitFailureCategory::kNotImplemented, "the edge of the area crosses itself");
  for (std::size_t index = 0; index < paved.holes.size(); ++index) {
    const std::vector<Vec2d> island = flat_ring(paved.holes[index]);
    bool apart = !internal::rings_cross(edge, island) && internal::ring_holds(edge, island.front()) &&
                 !internal::ring_crosses_itself(island);
    for (std::size_t other = 0; other < index; ++other)
      apart = apart && !internal::rings_cross(flat_ring(paved.holes[other]), island);
    if (!apart)
      return Out::Fail(CommitFailureCategory::kNotImplemented,
                       "an island does not stand clear inside the area");
  }
  geometry_.surface_regions.push_back(std::move(paved));
  return Out::Ok(std::move(geometry_));
}

// Level at the one road, or sloping evenly from one road to the other.
JunctionPlane plane_through(const RoadArea &area,
                            const std::vector<std::vector<Mouth>> &mouths) {
  std::vector<Vec3d> ends{};
  for (const std::vector<Mouth> &edge : mouths)
    for (const Mouth &mouth : edge)
      ends.push_back(mouth.gate.position);
  JunctionPlane plane{};
  if (ends.empty()) {
    const Vec2d corner = area.outline.points.front().position;
    plane.origin = {corner.x, corner.y, area.elevation_m};
    return plane;
  }
  plane.origin = ends.front();
  const Vec2d between = subtract(flat(ends.back()), flat(ends.front()));
  const double square = dot(between, between);
  if (square > internal::distance_epsilon)
    plane.gradient = scale(between, (ends.back().z - ends.front().z) / square);
  return plane;
}

} // namespace

Result<AreaPart> derive_area(const SavedRoadGraph &graph, const RoadArea &area,
                             const SegmentIndex &segments) {
  using Out = Result<AreaPart>;
  std::vector<std::vector<Mouth>> mouths{};
  std::vector<ConnectionGate> gates{};
  for (const AreaPoint &point : area.outline.points) {
    std::vector<Mouth> &on_edge = mouths.emplace_back();
    for (const RoadNodeId node_id : point.mouths) {
      Result<Mouth> mouth = mouth_at(graph, node_id, segments);
      if (!mouth.ok)
        return Out::Fail(mouth.failure_category, mouth.error);
      gates.push_back(mouth.value.gate);
      on_edge.push_back(std::move(mouth.value));
    }
  }
  AreaPart part{};
  part.area.id = area.id;
  part.area.plane = plane_through(area, mouths);
  AreaBuilder builder(area, part.area.plane);
  const Result<EdgeShape> edge = edge_of(graph, area.outline);
  if (!edge.ok)
    return Out::Fail(edge.failure_category, edge.error);
  if (const Result<bool> laid = builder.lay_outline(edge.value, mouths); !laid.ok)
    return Out::Fail(laid.failure_category, laid.error);
  for (const AreaRing &island : area.islands) {
    Result<EdgeShape> kerb = edge_of(graph, island);
    if (!kerb.ok)
      return Out::Fail(kerb.failure_category, kerb.error);
    if (const Result<bool> laid = builder.lay_island(island, std::move(kerb.value)); !laid.ok)
      return Out::Fail(laid.failure_category, laid.error);
  }
  const Result<JunctionGeometry> geometry = builder.finish();
  if (!geometry.ok)
    return Out::Fail(geometry.failure_category, geometry.error);
  Result<junction_output> surface = emit_junction(geometry.value);
  if (!surface.ok)
    return Out::Fail(surface.failure_category, surface.error);
  part.meshes = std::move(surface.value.surface_meshes);
  part.markings = std::move(builder.markings);
  Result<std::vector<Mesh>> marks = emit_markings(part.markings);
  if (!marks.ok)
    return Out::Fail(marks.failure_category, marks.error);
  part.marking_meshes = std::move(marks.value);
  part.footprint = derive_footprint(part.meshes, gates);
  part.footprint.area_id = area.id;
  return Out::Ok(std::move(part));
}

} // namespace city::road::generation
