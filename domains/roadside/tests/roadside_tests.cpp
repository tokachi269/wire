#include "city/roadside/roadside.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace city::roadside;

#define ROADSIDE_EXPECT(condition, message) \
  do {                                      \
    if (!(condition)) {                     \
      failure = message;                    \
      return false;                         \
    }                                       \
  } while (false)

// One edge of a road that runs along x, climbing by `grade`.
EdgeLine straight(double length_m, double grade = 0.0, Side side = Side::kRight) {
  EdgeLine edge{{1, side}, {}, {}, length_m};
  const double y = side == Side::kRight ? -2.0 : 2.0;
  for (int step = 0; step <= 20; ++step) {
    const double along = length_m * step / 20;
    edge.points.push_back({along, y, along * grade});
    edge.along_m.push_back(along);
  }
  return edge;
}

struct Extent {
  Point low{1e9, 1e9, 1e9};
  Point high{-1e9, -1e9, -1e9};
};

Extent extent_of(const Mesh& mesh) {
  Extent extent{};
  for (const Point& point : mesh.vertices) {
    extent.low = {std::min(extent.low.x, point.x), std::min(extent.low.y, point.y), std::min(extent.low.z, point.z)};
    extent.high = {std::max(extent.high.x, point.x), std::max(extent.high.y, point.y),
                   std::max(extent.high.z, point.z)};
  }
  return extent;
}

bool near(double a, double b) { return std::abs(a - b) < 1e-6; }

bool a_range_is_kept_when_the_road_gets_shorter(std::string& failure) {
  RoadsideState state{};
  const EdgeRange range{{1, Side::kRight}, {End::kStart, 5.0}, {End::kStart, 30.0}};
  ROADSIDE_EXPECT(state.AddFence(range, FenceKind::kBlock, 40.0).ok, "add failed");
  const Fence fence = state.fences().front();
  const Extent whole = extent_of(derive_fence(fence, straight(40.0)).block);
  ROADSIDE_EXPECT(near(whole.low.x, 5.0) && near(whole.high.x, 30.0), "the fence is not where it was put");
  const Extent cut = extent_of(derive_fence(fence, straight(20.0)).block);
  ROADSIDE_EXPECT(near(cut.low.x, 5.0) && near(cut.high.x, 20.0), "the fence leaves the shorter road");
  ROADSIDE_EXPECT(derive_fence(fence, straight(4.0)).block.vertices.empty(), "a fence stands past the road's end");
  state.Follow({{}, {1}});
  ROADSIDE_EXPECT(state.fences().front().range == range, "a shorter road rewrote the range");
  const EdgeRange to_end{{1, Side::kLeft}, {End::kStart, 0.0}, {End::kEnd, 2.0}};
  ROADSIDE_EXPECT(state.AddFence(to_end, FenceKind::kBlock, 40.0).ok, "add failed");
  const Extent longer = extent_of(derive_fence(state.fences().back(), straight(60.0, 0.0, Side::kLeft)).block);
  ROADSIDE_EXPECT(near(longer.high.x, 58.0), "the fence does not follow the end it was measured from");
  return true;
}

bool a_split_shares_the_fence_out(std::string& failure) {
  RoadsideState state{};
  const EdgeKey right{1, Side::kRight};
  const EdgeKey left{1, Side::kLeft};
  ROADSIDE_EXPECT(state.AddFence({right, {}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok &&
                      state.AddFence({left, {End::kStart, 2.0}, {End::kEnd, 30.0}}, FenceKind::kBlock, 40.0).ok &&
                      state.AddFence({left, {End::kStart, 20.0}, {End::kStart, 36.0}}, FenceKind::kBlockAndMesh, 40.0)
                          .ok,
                  "add failed");
  state.Follow({{{1, 9, 15.0, 40.0}}, {1, 9}});
  const auto& fences = state.fences();
  ROADSIDE_EXPECT(fences.size() == 4, "a fence across the split was not parted");
  ROADSIDE_EXPECT((fences[0].range == EdgeRange{right, {End::kStart, 0.0}, {End::kEnd, 0.0}}),
                  "the first part does not reach the split");
  ROADSIDE_EXPECT((fences[1].range == EdgeRange{left, {End::kStart, 2.0}, {End::kEnd, 5.0}}),
                  "a fence before the split moved");
  ROADSIDE_EXPECT((fences[2].range == EdgeRange{{9, Side::kLeft}, {End::kStart, 5.0}, {End::kStart, 21.0}}),
                  "a fence after the split moved");
  ROADSIDE_EXPECT((fences[3].range == EdgeRange{{9, Side::kRight}, {End::kStart, 0.0}, {End::kEnd, 0.0}}) &&
                      fences[3].id != fences[0].id,
                  "the rest does not start at the split");
  state.Follow({{}, {9}});
  ROADSIDE_EXPECT(state.fences().size() == 2, "a fence outlived its road");
  return true;
}

bool a_place_holds_one_fence(std::string& failure) {
  RoadsideState state{};
  const EdgeKey edge{1, Side::kRight};
  ROADSIDE_EXPECT(state.AddFence({edge, {}, {End::kStart, 10.0}}, FenceKind::kBlock, 40.0).ok, "add failed");
  const std::string before = state.Save();
  ROADSIDE_EXPECT(!state.AddFence({edge, {End::kStart, 9.0}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok,
                  "fences overlap");
  ROADSIDE_EXPECT(!state.AddFence({edge, {End::kStart, 20.0}, {End::kEnd, 25.0}}, FenceKind::kBlock, 40.0).ok,
                  "a fence runs backwards");
  ROADSIDE_EXPECT(!state.RemoveFence(7).ok && state.Save() == before, "a refused edit changed the fences");
  ROADSIDE_EXPECT(state.AddFence({edge, {End::kStart, 10.0}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok,
                  "fences cannot meet");
  return true;
}

bool fence_steps_down_a_slope(std::string& failure) {
  RoadsideState state{};
  for (const Side side : {Side::kLeft, Side::kRight})
    ROADSIDE_EXPECT(state.AddFence({{1, side}, {}, {End::kEnd, 0.0}}, FenceKind::kBlockAndMesh, 40.0).ok,
                    "add failed");
  for (const Fence& fence : state.fences()) {
    const FenceMesh drawn = derive_fence(fence, straight(40.0, 0.1, fence.range.edge.side));
    const Extent extent = extent_of(drawn.block);
    const bool is_right = fence.range.edge.side == Side::kRight;
    ROADSIDE_EXPECT(is_right ? near(extent.high.y, -1.99) && near(extent.low.y, -2.11)
                             : near(extent.low.y, 1.99) && near(extent.high.y, 2.11),
                    "the fence stands on the road");
    ROADSIDE_EXPECT(!drawn.mesh.vertices.empty(), "the mesh is missing");
    for (const Mesh* mesh : {&drawn.block, &drawn.mesh}) {
      for (std::size_t index = 0; index < mesh->triangles.size(); index += 3) {
        const Point& a = mesh->vertices[mesh->triangles[index]];
        const Point& b = mesh->vertices[mesh->triangles[index + 1]];
        const Point& c = mesh->vertices[mesh->triangles[index + 2]];
        const Point& normal = mesh->normals[mesh->triangles[index]];
        const Point u{b.x - a.x, b.y - a.y, b.z - a.z};
        const Point v{c.x - a.x, c.y - a.y, c.z - a.z};
        ROADSIDE_EXPECT((u.y * v.z - u.z * v.y) * normal.x + (u.z * v.x - u.x * v.z) * normal.y +
                                (u.x * v.y - u.y * v.x) * normal.z >
                            0.0,
                        "a face is wound against its normal");
      }
    }
    ROADSIDE_EXPECT(drawn.block.surface.size() == drawn.block.vertices.size(),
                    "the blocks have no surface coordinates");
    for (std::size_t index = 0; index < drawn.block.vertices.size(); ++index) {
      const SurfacePoint& surface = drawn.block.surface[index];
      const double courses = (drawn.block.vertices[index].z - surface.up_m) / 0.2;
      ROADSIDE_EXPECT(near(courses, std::round(courses)), "a course does not line up");
      if (drawn.block.normals[index].z < 0.5) continue;
      ROADSIDE_EXPECT(near(surface.along_m, drawn.block.vertices[index].x),
                      "the blocks do not run along the fence");
    }
    for (std::size_t index = 0; index < drawn.block.vertices.size(); index += 4) {
      if (drawn.block.normals[index].z < 0.5) continue;
      ROADSIDE_EXPECT(near(drawn.block.vertices[index].z, drawn.block.vertices[index + 1].z), "a top is not level");
    }
  }
  return true;
}

bool a_click_sets_one_stretch(std::string& failure) {
  RoadsideState state{};
  const EdgeKey edge{1, Side::kRight};
  ROADSIDE_EXPECT(!state.SetFenceAt(edge, 5.0, std::nullopt, 40.0).ok, "nothing was removed");
  ROADSIDE_EXPECT(state.AddFence({edge, {End::kStart, 10.0}, {End::kEnd, 20.0}}, FenceKind::kBlock, 40.0).ok,
                  "add failed");
  ROADSIDE_EXPECT(state.SetFenceAt(edge, 30.0, FenceKind::kBlockAndMesh, 40.0).ok, "the gap was not filled");
  ROADSIDE_EXPECT((state.fences().back().range == EdgeRange{edge, {End::kEnd, 20.0}, {End::kEnd, 0.0}}),
                  "the new fence does not start where the other ends");
  const std::uint64_t first = state.fences().front().id;
  ROADSIDE_EXPECT(state.SetFenceAt(edge, 12.0, FenceKind::kBlockAndMesh, 40.0).id == first &&
                      state.fences().size() == 2 && state.fences().front().kind == FenceKind::kBlockAndMesh,
                  "the fence did not change its kind in place");
  ROADSIDE_EXPECT(state.SetFenceAt(edge, 12.0, std::nullopt, 40.0).ok && state.fences().size() == 1,
                  "the fence was not removed");
  return true;
}

bool fence_stands_on_the_wall_that_holds_the_plot(std::string& failure) {
  RoadsideState state{};
  ROADSIDE_EXPECT(state.AddFence({{1, Side::kRight}, {}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok, "add failed");
  EdgeLine edge = straight(40.0);
  edge.plot_z.assign(edge.points.size(), 2.0);
  const Extent extent = extent_of(derive_fence(state.fences().front(), edge).block);
  ROADSIDE_EXPECT(near(extent.high.z, 3.2) && near(extent.low.z, -0.3) && near(extent.high.y, -2.02), "the fence does not stand on the wall");
  edge.plot_z.assign(edge.points.size(), -2.0);
  ROADSIDE_EXPECT(near(extent_of(derive_fence(state.fences().front(), edge).block).high.z, 1.2),
                  "the fence sank below the road");
  return true;
}

bool a_corner_is_closed_only_by_matching_fences(std::string& failure) {
  RoadsideState state{};
  const CornerLine corner{{1, Side::kRight},
                          End::kEnd,
                          {2, Side::kRight},
                          End::kStart,
                          {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {4.0, -2.0, 0.0}, {4.0, -4.0, 0.0}}};
  ROADSIDE_EXPECT(state.AddFence({{1, Side::kRight}, {}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok, "add failed");
  ROADSIDE_EXPECT(!corner_fence_kind(state.fences(), corner).has_value(), "one fence closed the corner");
  const auto other = state.AddFence({{2, Side::kRight}, {}, {End::kEnd, 0.0}}, FenceKind::kBlockAndMesh, 40.0);
  ROADSIDE_EXPECT(!corner_fence_kind(state.fences(), corner).has_value(), "different fences were joined");
  ROADSIDE_EXPECT(state.RemoveFence(other.id).ok &&
                      state.AddFence({{2, Side::kRight}, {}, {End::kEnd, 0.0}}, FenceKind::kBlock, 40.0).ok,
                  "replace failed");
  ROADSIDE_EXPECT(corner_fence_kind(state.fences(), corner) == FenceKind::kBlock, "the corner stays open");
  const Extent extent = extent_of(derive_corner_fence(FenceKind::kBlock, corner).block);
  ROADSIDE_EXPECT(near(extent.low.x, 0.0) && near(extent.low.y, -4.0) && near(extent.high.y, 0.01),
                  "the corner fence does not run from road to road");
  return true;
}

bool archive_round_trips(std::string& failure) {
  RoadsideState state{};
  ROADSIDE_EXPECT(state.AddFence({{3, Side::kLeft}, {End::kStart, 1.0 / 3.0}, {End::kEnd, 0.1}},
                                 FenceKind::kBlockAndMesh, 40.0)
                      .ok,
                  "add failed");
  const std::string text = state.Save();
  RoadsideState loaded{};
  ROADSIDE_EXPECT(loaded.Load(text).ok && loaded.fences() == state.fences() && loaded.Save() == text,
                  "the archive changed on the way");
  for (const std::string& broken :
       {std::string{}, std::string{"other 2 0\nend\n"}, text + "1", text.substr(0, text.size() / 2)})
    ROADSIDE_EXPECT(!loaded.Load(broken).ok && loaded.Save() == text, "a broken archive was read");
  return true;
}

bool what_stands_by_a_road_moves_with_it(std::string& failure) {
  for (const Side side : {Side::kRight, Side::kLeft}) {
    const double in = side == Side::kRight ? 1.0 : -1.0;
    const EdgeLine edge = straight(40.0, 0.1, side);
    RoadsideState state{};
    const auto stand = [&](std::uint64_t object, double x, double inset) {
      const auto spot = spot_beside(edge, x, -2.0 * in + inset * in);
      return spot.has_value() && state.Stand(object, edge.key, *spot, edge.road_length_m).ok;
    };
    ROADSIDE_EXPECT(stand(7, 5.0, 0.5) && stand(8, 33.0, -0.4), "a place beside the road was refused");
    const auto place = [&](std::size_t index, const EdgeLine& line) { return place_of(state.standings()[index], line); };
    const auto near_start = place(0, edge);
    ROADSIDE_EXPECT(near_start && near(near_start->x, 5.0) && near(near_start->y, -1.5 * in) && near(near_start->z, 0.5),
                    "it does not stand where it was put");
    ROADSIDE_EXPECT(near(place(1, edge)->y, -2.4 * in), "outside the edge was taken for inside");

    const EdgeLine longer = straight(60.0, 0.0, side);
    ROADSIDE_EXPECT(near(place(0, longer)->x, 5.0) && near(place(1, longer)->x, 53.0),
                    "it does not keep its distance to the nearer end");
    ROADSIDE_EXPECT(!place(1, straight(6.0, 0.0, side)), "it stands past the end of the road");
    EdgeLine opened = edge;
    opened.points.erase(opened.points.begin(), opened.points.begin() + 4);
    opened.along_m.erase(opened.along_m.begin(), opened.along_m.begin() + 4);
    ROADSIDE_EXPECT(near(place(0, opened)->x, 8.0), "it stands in the mouth of a junction");

    ROADSIDE_EXPECT(stand(7, 10.0, 0.2) && state.standings().size() == 2, "it stands in two places");
    ROADSIDE_EXPECT(!state.Stand(9, edge.key, {41.0, 0.0}, 40.0).ok && state.standings().size() == 2,
                    "a place off the road was taken");
  }
  return true;
}

bool what_stands_by_a_road_goes_on_with_its_part(std::string& failure) {
  RoadsideState state{};
  for (const auto& [object, at] : {std::pair{1, 5.0}, {2, 25.0}, {3, 38.0}})
    ROADSIDE_EXPECT(state.Stand(static_cast<std::uint64_t>(object), {1, Side::kLeft}, {at, 0.2}, 40.0).ok, "stand failed");
  state.Follow({{{1, 2, 22.0, 40.0}}, {1, 2}});
  const std::vector<Standing> expected{{1, {1, Side::kLeft}, {End::kStart, 5.0}, 0.2},
                                       {2, {2, Side::kLeft}, {End::kEnd, 15.0}, 0.2},
                                       {3, {2, Side::kLeft}, {End::kEnd, 2.0}, 0.2}};
  ROADSIDE_EXPECT(state.standings() == expected, "a split moved what stands there");

  RoadsideState loaded{};
  const std::string text = state.Save();
  ROADSIDE_EXPECT(loaded.Load(text).ok && loaded.standings() == expected && loaded.Save() == text, "the save lost it");
  ROADSIDE_EXPECT(!loaded.Load("roadside 1 0\nstanding 1\n4 1 0 0 -3 0.2\nend\n").ok && loaded.Save() == text,
                  "a broken archive was read");
  ROADSIDE_EXPECT(loaded.Load("roadside 1 0\nend\n").ok && loaded.standings().empty(), "an older archive was refused");

  state.Follow({{}, {1}});
  ROADSIDE_EXPECT(state.standings().size() == 1, "it outlives its road");
  state.Leave(1);
  ROADSIDE_EXPECT(state.standings().empty(), "it did not leave");
  return true;
}

bool a_pole_stands_against_the_kerb_or_the_plot(std::string& failure) {
  const city::roadside::PostClearance pole{0.19, 0.2, 0.25, 3.0};
  ROADSIDE_EXPECT(post_insets(0.0, 0.0, pole).size() == 1 && post_insets(0.5, 0.0, pole).size() == 1,
                  "a pole stands on a walkway too narrow for it");
  const auto narrow = post_insets(2.0, 0.0, pole);
  const auto wide = post_insets(3.5, 0.0, pole);
  ROADSIDE_EXPECT(narrow.size() == 2 && near(narrow[1], 1.61), "a pole does not touch the kerb of a narrow walkway");
  ROADSIDE_EXPECT(wide.size() == 2 && near(wide[1], 3.06), "a pole is not 0.25 m clear of the carriageway");
  const auto street = post_insets(0.0, 0.45, pole);
  ROADSIDE_EXPECT(street.size() == 2 && near(street[1], 0.45), "a pole does not stand where the gutter meets the asphalt");
  ROADSIDE_EXPECT(post_insets(2.0, 0.65, pole) == narrow, "a gutter beside a walkway moved the pole");
  const auto sign = post_insets(2.0, 0.0, {0.03, 0.2, 0.25, 0.0});
  ROADSIDE_EXPECT(sign.size() == 2 && near(sign[0], 0.03) && near(sign[1], 1.72), "a thin post keeps the room of a pole");
  return true;
}

constexpr SignRules kSignRules{{0.03025, 0.2, 0.25, 3.0}, 3.0, 1.2, 0.6, 0.3, 5.0};

SignPlace sign_place(std::uint64_t road, End end, Side side, double at_m) {
  return {{{road, end}}, {road, side}, at_m};
}

bool a_stop_sign_faces_the_traffic_that_stops(std::string& failure) {
  for (const Side side : {Side::kLeft, Side::kRight}) {
    for (const End end : {End::kStart, End::kEnd}) {
      for (const double walkway_m : {0.0, 2.0, 3.5}) {
        const double out = side == Side::kRight ? -1.0 : 1.0;
        const std::string where = std::string(side == Side::kLeft ? "left" : "right") +
                                  (end == End::kStart ? ", start, " : ", end, ") + std::to_string(walkway_m) + " m: ";
        const std::vector<PostEdge> edges{{straight(40.0, 0.1, side), walkway_m}};
        const double at_m = end == End::kStart ? 3.0 : 37.0;
        const auto signs = derive_signs({}, {sign_place(1, end, side, at_m)}, edges, kSignRules);
        ROADSIDE_EXPECT(signs.size() == 1, where + "no sign stands");
        const RoadSign& sign = signs.front();
        ROADSIDE_EXPECT(near(sign.at.x, at_m) && near(sign.at.z, at_m * 0.1), where + "it does not stand by the line");
        const double inset = post_insets(walkway_m, 0.0, kSignRules.clearance).back();
        ROADSIDE_EXPECT(near(sign.at.y, out * (2.0 - inset)), where + "it stands on the wrong line");
        ROADSIDE_EXPECT(near(sign.toward.x, end == End::kEnd ? -1.0 : 1.0) && near(sign.toward.z, 0.0),
                        where + "it turns its back on the traffic");
        ROADSIDE_EXPECT(near(sign.outward.y, out) && near(sign.outward.z, 0.0), where + "it leans over the road");
        ROADSIDE_EXPECT(sign.object == 0, where + "it has the wrong post");
      }
    }
  }
  ROADSIDE_EXPECT(derive_signs({}, {sign_place(2, End::kEnd, Side::kLeft, 3.0)}, {{straight(40.0), 0.0}}, kSignRules).empty(),
                  "a sign stands beside a road that is gone");
  return true;
}

bool a_sign_is_read_from_where_it_should_be(std::string& failure) {
  const std::vector<PostEdge> edges{{straight(40.0), 0.0}};
  for (const End end : {End::kStart, End::kEnd}) {
    SignPlace place = sign_place(1, end, Side::kRight, end == End::kStart ? 3.0 : 37.0);
    place.leaving = true;
    ROADSIDE_EXPECT(near(derive_signs({}, {place}, edges, kSignRules).front().toward.x, end == End::kEnd ? 1.0 : -1.0),
                    "who leaves the junction sees its back");
    place.read_from = Point{place.at_m + 3.0, -2.0 + kSignRules.clearance.radius_m - 4.0, 9.0};
    const Point toward = derive_signs({}, {place}, edges, kSignRules).front().toward;
    ROADSIDE_EXPECT(near(toward.x, 0.6) && near(toward.y, -0.8) && near(toward.z, 0.0), "it does not turn to who reads it");
  }
  return true;
}

bool a_mirror_shows_what_is_round_the_corner(std::string& failure) {
  const std::vector<PostEdge> edges{{straight(40.0, 0.0, Side::kLeft), 0.0, 0.45}};
  SignPlace place = sign_place(1, End::kEnd, Side::kLeft, 0.0);
  place.corner = Point{40.0, 2.0, 0.0};
  place.in = Point{0.0, -1.0, 0.0};
  const double inset_m = post_insets(0.0, 0.45, kSignRules.clearance).back();
  const Point foot{40.0, 2.0 - inset_m, 0.0};
  place.read_from = Point{foot.x, foot.y - 8.0, 0.0};
  place.shows = {Point{foot.x + 20.0, foot.y, 0.0}, Point{foot.x - 5.0, foot.y, 0.0}};
  const RoadSign own = derive_signs({}, {place}, edges, kSignRules).front();
  ROADSIDE_EXPECT(near(own.at.x, foot.x) && near(own.at.y, foot.y) && own.object == 0, "it does not stand at the corner");
  ROADSIDE_EXPECT(near(own.toward.y, -1.0) && near(own.outward.y, 1.0), "it does not turn to who reads it");
  const double half = std::sqrt(0.5);
  ROADSIDE_EXPECT(own.glasses.size() == 2 && near(own.glasses[0].x, half) && near(own.glasses[0].y, -half) &&
                      near(own.glasses[1].x, -half) && near(own.glasses[1].y, -half),
                  "a glass does not face halfway between who looks and what they see");

  for (const auto& [away_m, hangs] : {std::pair{1.0, true}, {2.0, false}}) {
    RoadsideState state{};
    ROADSIDE_EXPECT(state.Stand(7, {1, Side::kLeft}, {40.0 - away_m, inset_m}, 40.0).ok, "no pole stands");
    const RoadSign sign = derive_signs(state, {place}, edges, kSignRules).front();
    ROADSIDE_EXPECT((sign.object == 7) == hangs, "it went to a pole from where it shows something else");
  }
  return true;
}

bool signs_at_one_place_share_a_post(std::string& failure) {
  const std::vector<PostEdge> edges{{straight(40.0), 0.0}, {straight(40.0, 0.0, Side::kLeft), 0.0}};
  auto places = std::vector{sign_place(1, End::kEnd, Side::kRight, 37.0), sign_place(1, End::kEnd, Side::kRight, 37.5),
                            sign_place(1, End::kEnd, Side::kRight, 38.0), sign_place(1, End::kEnd, Side::kLeft, 37.0)};
  for (std::uint32_t use = 0; use < places.size(); ++use) places[use].key.use = use;
  const auto signs = derive_signs({}, places, edges, kSignRules);
  ROADSIDE_EXPECT(signs.size() == 4 && signs[1].at == signs[0].at, "two posts stand in one place");
  ROADSIDE_EXPECT(near(signs[2].at.x, 38.0) && !(signs[3].at == signs[0].at), "it took a post too far off");
  RoadsideState state{};
  ROADSIDE_EXPECT(state.SetSignShown(places[1].key, false).ok && derive_signs(state, places, edges, kSignRules).size() == 3,
                  "taking one down took the other");
  return true;
}

// The table in docs/roadside/architecture.md.
bool a_stop_sign_takes_the_pole_beside_it(std::string& failure) {
  std::vector<SignPlace> places{sign_place(1, End::kEnd, Side::kRight, 37.0)};
  const std::vector<PostEdge> edges{{straight(40.0), 0.0}, {straight(40.0, 0.0, Side::kLeft), 0.0}};
  const auto sign = [&](const RoadsideState& state) { return derive_signs(state, places, edges, kSignRules).front(); };
  RoadsideState state{};
  const RoadSign alone = sign(state);
  const auto pole = [&](double at_m, Side side = Side::kRight) {
    return state.Stand(9, {1, side}, {at_m, 0.19}, 40.0).ok;
  };
  ROADSIDE_EXPECT(pole(36.7) && sign(state).object == 9 && near(sign(state).at.x, 36.7),
                  "it does not hang on the pole beside it");
  ROADSIDE_EXPECT(state.Stand(8, {1, Side::kRight}, {37.1, 0.19}, 40.0).ok && sign(state).object == 8,
                  "it does not hang on the nearest pole");
  state.Leave(8);
  ROADSIDE_EXPECT(pole(33.9) && sign(state) == alone, "it hangs on a pole too far off");
  ROADSIDE_EXPECT(pole(37.0, Side::kLeft) && sign(state) == alone, "it hangs on a pole across the road");
  places.front().beside_m = 0.4;
  for (const auto& [pole_m, sign_m] : {std::pair{36.0, 36.4}, {38.0, 37.6}})
    ROADSIDE_EXPECT(pole(pole_m) && sign(state).object == 0 && near(sign(state).at.x, sign_m) && near(sign(state).at.y, alone.at.y),
                    "it does not stand right beside the pole");
  places.front().beside_m = 0.0;
  ROADSIDE_EXPECT(pole(37.0), "the pole was refused");
  state.Leave(9);
  ROADSIDE_EXPECT(sign(state) == alone, "it went with the pole");
  return true;
}

bool a_sign_stands_where_the_gutter_meets_the_paving(std::string& failure) {
  for (const Side side : {Side::kLeft, Side::kRight}) {
    const double out = side == Side::kLeft ? 1.0 : -1.0;
    const auto sign = [&](double walkway_m, double gutter_m) {
      return derive_signs({}, {sign_place(1, End::kEnd, side, 37.0)},
                          {{straight(40.0, 0.0, side), walkway_m, gutter_m, 0.07}}, kSignRules).front();
    };
    const RoadSign street = sign(0.0, 0.45);
    ROADSIDE_EXPECT(near(street.at.y, out * 1.55) && near(street.at.z, -0.07) && !street.on_plot,
                    "it stands on the raised back of the gutter");
    ROADSIDE_EXPECT(near(sign(0.0, 0.0).at.z, 0.0) && sign(0.0, 0.0).on_plot, "it sinks where there is no gutter");
    ROADSIDE_EXPECT(near(sign(2.0, 0.45).at.z, 0.0) && sign(2.0, 0.45) == sign(2.0, 0.0), "the gutter past a walkway moved it");
  }
  return true;
}

// The table in docs/roadside/architecture.md.
bool a_sign_keeps_off_the_way_into_a_house(std::string& failure) {
  const double room = kSignRules.clearance.radius_m + kSignRules.off_way_m;
  struct Case { double wanted_m; std::vector<std::pair<double, double>> clear; std::optional<double> at_m; };
  for (const auto& [wanted_m, clear, at_m] : std::vector<Case>{
           {37.0, {{30.0, 33.0}}, 37.0},
           {37.0, {{34.0, 37.5}}, 37.5 + room},
           {37.0, {{36.5, 39.0}}, 36.5 - room},
           {37.0, {{36.8, 39.9}, {34.0, 36.6}}, 34.0 - room},
           {38.0, {{36.0, 40.0}}, 36.0 - room},
           {37.0, {{20.0, 40.0}}, std::nullopt}}) {
    const std::vector<PostEdge> edges{{straight(40.0), 0.0, 0.45, 0.07, clear}};
    const auto signs = derive_signs({}, {sign_place(1, End::kEnd, Side::kRight, wanted_m)}, edges, kSignRules);
    ROADSIDE_EXPECT(signs.size() == (at_m ? 1U : 0U), "it stands where there is no room, or not where there is");
    if (at_m) ROADSIDE_EXPECT(near(signs.front().at.x, *at_m), "it stands at " + std::to_string(signs.front().at.x));
  }

  RoadsideState state{};
  ROADSIDE_EXPECT(state.Stand(9, {1, Side::kRight}, {36.0, 0.45}, 40.0).ok, "the pole was refused");
  const auto beside = [&](double beside_m, std::vector<std::pair<double, double>> clear) {
    SignPlace place = sign_place(1, End::kEnd, Side::kRight, 37.0);
    place.beside_m = beside_m;
    return derive_signs(state, {place}, {{straight(40.0), 0.0, 0.45, 0.07, std::move(clear)}}, kSignRules).front();
  };
  ROADSIDE_EXPECT(beside(0.0, {{36.3, 39.9}}).object == 9, "it leaves the pole for a house");
  ROADSIDE_EXPECT(near(beside(0.4, {{36.3, 39.9}}).at.x, 35.6), "it does not go to the other side of the pole");
  ROADSIDE_EXPECT(beside(0.4, {{36.3, 39.9}, {33.0, 35.7}}).object == 9, "it does not hang on the pole between two houses");
  return true;
}

bool a_stop_sign_taken_down_stays_down(std::string& failure) {
  const std::vector<PostEdge> edges{{straight(40.0), 0.0}};
  const auto count = [&](const RoadsideState& state, std::uint64_t road, End end) {
    auto there = edges;
    there.front().line.key.road = road;
    return derive_signs(state, {sign_place(road, end, Side::kRight, end == End::kEnd ? 37.0 : 3.0)}, there, kSignRules).size();
  };
  RoadsideState state{};
  ROADSIDE_EXPECT(state.SetSignShown({{1, End::kEnd}}, false).ok && state.SetSignShown({{1, End::kEnd}}, false).ok &&
                      state.signs_down().size() == 1,
                  "it was not taken down once");
  ROADSIDE_EXPECT(count(state, 1, End::kEnd) == 0 && count(state, 1, End::kStart) == 1, "the wrong sign came down");
  ROADSIDE_EXPECT(!state.SetSignShown({{0, End::kEnd}}, false).ok, "a mouth of no road was taken");

  RoadsideState loaded{};
  const std::string text = state.Save();
  ROADSIDE_EXPECT(loaded.Load(text).ok && loaded.signs_down() == state.signs_down() && loaded.Save() == text,
                  "the save lost it");
  for (const char* broken : {"roadside 1 0\nstanding 0\nunsigned 1\n0 1\nend\n", "roadside 1 0\nstanding 0\nunsigned 1\n4 2\nend\n",
                             "roadside 1 0\nstanding 0\nunsigned 2\n4 1\n4 1\nend\n",
                             "roadside 1 0\nstanding 0\nsigns_down 1\n4 1\nend\n"})
    ROADSIDE_EXPECT(!loaded.Load(broken).ok && loaded.Save() == text, "a broken archive was read");
  ROADSIDE_EXPECT(loaded.Load("roadside 1 0\nstanding 0\nunsigned 1\n4 1\nend\n").ok &&
                      loaded.signs_down() == std::vector<SignKey>({{{4, End::kEnd}, 0}}),
                  "a stop sign taken down long ago is back");
  ROADSIDE_EXPECT(loaded.Load("roadside 1 0\nstanding 0\nend\n").ok && loaded.signs_down().empty(),
                  "an older archive was refused");

  ROADSIDE_EXPECT(state.SetSignShown({{1, End::kStart}}, false).ok, "the other mouth was refused");
  state.Follow({{{1, 2, 22.0, 40.0}}, {1, 2}});
  ROADSIDE_EXPECT(count(state, 2, End::kEnd) == 0 && count(state, 1, End::kStart) == 0 &&
                      count(state, 1, End::kEnd) == 1 && count(state, 2, End::kStart) == 1,
                  "a split moved it to another mouth");
  state.Follow({{}, {1}});
  ROADSIDE_EXPECT(state.signs_down() == std::vector<SignKey>({{{1, End::kStart}, 0}}), "it outlives its road");
  ROADSIDE_EXPECT(state.SetSignShown({{1, End::kStart}}, true).ok && state.signs_down().empty() &&
                      count(state, 1, End::kStart) == 1,
                  "it does not come back");
  return true;
}

constexpr PostRules kPoleRules{{0.19, 0.2, 0.25, 3.0}, 0.6, 0.5};

// Puts up posts and keeps its own undo, as the wire domain does.
struct Owner {
  std::vector<Post> now{};
  std::vector<std::vector<Post>> undo{};
  std::vector<std::vector<Post>> redo{};
  std::uint64_t travelled = 0;
  std::uint64_t loaded = 0;
  std::uint64_t stubborn = 0;
  std::size_t limit = 100;
  std::size_t dropped = 0;

  void Do(const std::vector<Post>& posts) {
    undo.push_back(std::exchange(now, posts));
    if (undo.size() > limit) {
      undo.erase(undo.begin());
      ++dropped;
    }
    redo.clear();
  }
  void Undo() {
    redo.push_back(std::exchange(now, undo.back()));
    undo.pop_back();
    ++travelled;
  }
  void Redo() {
    undo.push_back(std::exchange(now, redo.back()));
    redo.pop_back();
    ++travelled;
  }
  Post* Find(std::uint64_t object) {
    const auto found = std::ranges::find(now, object, &Post::object);
    return found == now.end() ? nullptr : &*found;
  }
};

// A road along x with a 2 m walkway on its right.
struct Road {
  std::uint64_t id = 1;
  double from_x = 0.0;
  double length_m = 40.0;
  double y = 0.0;
  double z = 0.0;

  PostEdge edge() const {
    EdgeLine line = straight(length_m);
    line.key.road = id;
    for (Point& point : line.points) point = {point.x + from_x, point.y + y, z};
    return {std::move(line), 2.0};
  }
};

struct Street {
  Owner owner{};
  std::vector<Road> roads{{}};
  RoadsideState state{};
  PostHistory history{};

  void Settle() {
    std::vector<PostEdge> edges{};
    for (const Road& road : roads) edges.push_back(road.edge());
    const auto moves =
        history.Settle(state,
                       {owner.dropped + owner.undo.size(), owner.dropped, owner.travelled, owner.loaded},
                       owner.now, edges, kPoleRules);
    for (const Post& move : moves) {
      if (move.object != owner.stubborn) owner.Find(move.object)->at = move.at;
    }
    history.Keep(state, owner.now);
  }
  void Change(const std::vector<RoadSplit>& splits = {}) {
    RoadChange change{splits, {}};
    for (const Road& road : roads) change.roads.push_back(road.id);
    state.Follow(change);
    history.Follow(change);
    Settle();
  }
  void PutUp(std::uint64_t object, double x, double y) {
    auto posts = owner.now;
    posts.push_back({object, {x, y, 0.0}});
    owner.Do(posts);
    Settle();
  }
  void Move(std::uint64_t object, double x, double y) {
    auto posts = owner.now;
    std::ranges::find(posts, object, &Post::object)->at = {x, y, 0.0};
    owner.Do(posts);
    Settle();
  }
  bool Stands(std::uint64_t object) const {
    return std::ranges::find(state.standings(), object, &Standing::object) != state.standings().end();
  }
  Point At(std::uint64_t object) { return owner.Find(object)->at; }

  struct Moment {
    std::vector<Road> roads{};
    RoadsideState state{};
    std::vector<Standing> after{};
  };
  // Changes the roads, and says how to take that back.
  Moment Edit(std::vector<Road> changed, const std::vector<RoadSplit>& splits = {}) {
    Moment moment{roads, state};
    roads = std::move(changed);
    RoadChange change{splits, {}};
    for (const Road& road : roads) change.roads.push_back(road.id);
    state.Follow(change);
    history.Follow(change);
    moment.after = state.standings();
    Settle();
    return moment;
  }
  void TakeBack(const Moment& moment) {
    const std::vector<Standing> now = state.standings();
    roads = moment.roads;
    state = moment.state;
    history.Return(state, moment.after, now);
    Settle();
  }
};

bool posts_follow_the_road_through_their_owners_history(std::string& failure) {
  // The edge is at y = -2 and the kerb at y = 0; the usual lines are at -1.81
  // and -0.39.
  const auto fresh = [] {
    Street street{};
    street.Settle();
    street.PutUp(1, 10.0, -0.6);
    street.PutUp(2, 20.0, -9.0);
    return street;
  };
  {
    Street street = fresh();
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, -0.39), "a new post is not set on the usual line");
    ROADSIDE_EXPECT(!street.Stands(2) && near(street.At(2).y, -9.0), "a post far from the road belongs to it");
    street.PutUp(3, 30.0, 0.6);
    ROADSIDE_EXPECT(!street.Stands(3) && near(street.At(3).y, 0.6), "a post out on the carriageway was drawn in");
    street.PutUp(4, 45.0, -1.0);
    ROADSIDE_EXPECT(!street.Stands(4), "a post past the end of the road belongs to it");
  }
  {
    Street street = fresh();
    street.Move(1, 12.0, -0.8);
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, -0.8), "a post moved by hand was set on a line");
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).x, 10.0) && near(street.At(1).y, -0.39), "an undone move came back");
    street.owner.Redo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).x, 12.0) && near(street.At(1).y, -0.8), "a move done again was lost");
    street.Move(1, 12.0, -8.0);
    ROADSIDE_EXPECT(!street.Stands(1), "a post taken away from the road still belongs to it");
    street.roads[0].y = 1.0;
    street.Change();
    ROADSIDE_EXPECT(near(street.At(1).y, -8.0), "a free post moved with the road");
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, 0.2),
                    "a post brought back by an undo does not stand by the road as it is now");
  }
  {
    Street street = fresh();
    street.Move(2, 20.0, -9.5);
    street.roads[0].y = 3.0;
    street.roads[0].z = 0.4;
    street.Change();
    ROADSIDE_EXPECT(near(street.At(1).y, 2.61) && near(street.At(1).z, 0.4), "a post did not follow the road");
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).y, 2.61) && near(street.At(2).y, -9.0),
                    "undoing something else left a post where the road was");
    street.owner.Redo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).y, 2.61) && near(street.At(2).y, -9.5), "doing it again lost the road or the move");
  }
  {
    Street street = fresh();
    street.Move(1, 10.0, -0.5);
    street.roads[0].y = -9.0;
    street.Change();
    ROADSIDE_EXPECT(street.Stands(2) && near(street.At(2).y, -9.0), "a road drawn past a post moved it or missed it");
    street.roads[0].y = -7.0;
    street.Change();
    ROADSIDE_EXPECT(near(street.At(2).y, -7.0), "a post did not follow the road that came to it");
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(2).y, -7.0), "an undo to before the road came left the post behind");
  }
  {
    Street street = fresh();
    street.PutUp(3, 30.0, -1.7);
    street.roads = {{1, 0.0, 22.0}, {2, 22.0, 18.0}};
    street.Change({{1, 2, 22.0, 40.0}});
    ROADSIDE_EXPECT(near(street.At(3).x, 30.0) && street.state.standings().back().edge.road == 2,
                    "a split moved a post or left it on the wrong part");
    street.owner.Undo();
    street.Settle();
    street.owner.Redo();
    street.Settle();
    ROADSIDE_EXPECT(street.Stands(3) && near(street.At(3).x, 30.0), "a post did not come back to its part of the road");
    street.roads.pop_back();
    street.Change();
    ROADSIDE_EXPECT(!street.Stands(3) && near(street.At(3).x, 30.0), "a post went with a road that was removed");
  }
  {
    Street street = fresh();
    street.PutUp(3, 18.0, -1.7);
    street.roads[0].length_m = 12.0;
    street.Change();
    ROADSIDE_EXPECT(street.Stands(3) && near(street.At(3).x, 18.0), "a post past the shorter road moved");
    street.roads[0] = {1, 0.0, 40.0, 2.0};
    street.Change();
    ROADSIDE_EXPECT(near(street.At(3).y, 0.19), "a post did not follow once the road came back");
  }
  {
    Street street = fresh();
    street.owner.stubborn = 1;
    street.roads[0].y = 3.0;
    street.Change();
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, -0.39), "a post that cannot move was let go");
    street.owner.stubborn = 0;
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).y, 2.61), "a post that can move again was left behind");
  }
  {
    Street street = fresh();
    street.owner.limit = 3;
    for (const double x : {11.0, 12.0, 13.0, 14.0, 15.0}) street.Move(1, x, -0.5);
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(near(street.At(1).x, 14.0), "an undo went back too far once old steps were dropped");
  }
  {
    Street street = fresh();
    auto posts = street.owner.now;
    posts.erase(posts.begin());
    street.owner.Do(posts);
    street.Settle();
    ROADSIDE_EXPECT(!street.Stands(1), "a removed post still stands");
    street.owner.Undo();
    street.Settle();
    ROADSIDE_EXPECT(street.Stands(1), "a removed post did not come back to the road");
    street.owner.now = {{1, {30.0, -0.8, 0.0}}};
    street.owner.undo.clear();
    street.owner.redo.clear();
    ++street.owner.loaded;
    street.state = {};
    street.Settle();
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, -0.8), "a post read from a save was set on a line");
  }
  return true;
}

bool posts_go_back_with_a_road_that_is_undone(std::string& failure) {
  const auto fresh = [] {
    Street street{};
    street.Settle();
    street.PutUp(1, 10.0, -0.6);
    street.PutUp(2, 30.0, -0.6);
    return street;
  };
  {
    Street street = fresh();
    const auto moved = street.Edit({{1, 0.0, 40.0, 3.0}});
    ROADSIDE_EXPECT(near(street.At(1).y, 2.61), "a post did not follow the road");
    street.Move(2, 28.0, 2.2);
    street.PutUp(3, 20.0, 2.4);
    street.TakeBack(moved);
    ROADSIDE_EXPECT(near(street.At(1).y, -0.39) && street.Stands(1), "a post did not go back with its road");
    ROADSIDE_EXPECT(near(street.At(2).x, 28.0) && near(street.At(2).y, 2.2), "a post moved by hand since was moved again");
    ROADSIDE_EXPECT(near(street.At(3).y, 2.61), "a post put up since was moved");
  }
  {
    Street street = fresh();
    const auto split = street.Edit({{1, 0.0, 22.0}, {2, 22.0, 18.0}}, {{1, 2, 22.0, 40.0}});
    const auto shifted = street.Edit({{1, 0.0, 22.0}, {2, 22.0, 18.0, 1.0}});
    street.TakeBack(shifted);
    street.TakeBack(split);
    ROADSIDE_EXPECT(near(street.At(2).x, 30.0) && near(street.At(2).y, -0.39) && street.state.standings().size() == 2,
                    "a post was lost where a split was taken back");
    for (const Standing& standing : street.state.standings())
      ROADSIDE_EXPECT(standing.edge.road == 1, "a post stands by a part that is no more");
    street.owner.Undo();
    street.Settle();
    street.owner.Redo();
    street.Settle();
    ROADSIDE_EXPECT(street.Stands(2) && near(street.At(2).x, 30.0), "its owner's history no longer knows the road");
  }
  {
    Street street = fresh();
    const auto removed = street.Edit({});
    ROADSIDE_EXPECT(!street.Stands(1), "a post stands by a road that was removed");
    street.TakeBack(removed);
    ROADSIDE_EXPECT(street.Stands(1) && near(street.At(1).y, -0.39), "a post did not find the road that came back");
  }
  return true;
}

bool posts_keep_to_the_road_whatever_is_done(std::string& failure) {
  std::uint32_t seed = 20261228;
  const auto random = [&seed](std::uint32_t below) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) % below;
  };
  std::vector<int> done(8, 0);
  for (int run = 0; run < 300; ++run) {
    Street street{};
    street.owner.limit = run % 2 == 0 ? 100 : 4;
    street.Settle();
    std::uint64_t next = 1;
    std::uint64_t next_road = 2;
    std::string story{};
    for (int turn = 0; turn < 25; ++turn) {
      const auto what = random(8);
      story += std::to_string(what);
      const double x = random(400) * 0.1;
      const double y = -3.0 + random(40) * 0.1;
      Owner& owner = street.owner;
      if (what == 0) {
        street.PutUp(next++, x, y);
      } else if (what == 1 && !owner.now.empty()) {
        street.Move(owner.now[random(static_cast<std::uint32_t>(owner.now.size()))].object, x, y);
      } else if (what == 2 && !owner.now.empty()) {
        auto posts = owner.now;
        posts.erase(posts.begin() + random(static_cast<std::uint32_t>(posts.size())));
        owner.Do(posts);
        street.Settle();
      } else if (what == 3 && !owner.undo.empty()) {
        const auto posts = owner.now;
        const auto standings = street.state.standings().size();
        owner.Undo();
        street.Settle();
        if (!owner.redo.empty() && random(2) == 0) {
          owner.Redo();
          street.Settle();
          ROADSIDE_EXPECT(owner.now == posts && street.state.standings().size() == standings,
                          "undo and redo do not cancel out after " + story);
        }
      } else if (what == 4 && !owner.redo.empty()) {
        owner.Redo();
        street.Settle();
      } else if (what == 5) {
        for (Road& road : street.roads) {
          road.y = random(5) * 0.5 - 1.0;
          road.z = random(3) * 0.2;
        }
        street.Change();
      } else if (what == 6 && street.roads.size() < 4) {
        Road& road = street.roads[random(static_cast<std::uint32_t>(street.roads.size()))];
        const double at = road.length_m * 0.5;
        const RoadSplit split{road.id, next_road, at, road.length_m};
        const Road rest{next_road++, road.from_x + at, road.length_m - at, road.y, road.z};
        road.length_m = at;
        street.roads.push_back(rest);
        street.Change({split});
      } else if (what == 7 && street.roads.size() > 1) {
        street.roads.erase(street.roads.begin() + random(static_cast<std::uint32_t>(street.roads.size())));
        street.Change();
      } else {
        continue;
      }
      ++done[what];
      for (const Standing& standing : street.state.standings()) {
        const Post* post = owner.Find(standing.object);
        ROADSIDE_EXPECT(post != nullptr, "a record outlives its post after " + story);
        const auto road = std::ranges::find(street.roads, standing.edge.road, &Road::id);
        ROADSIDE_EXPECT(road != street.roads.end(), "a record outlives its road after " + story);
        const auto place = place_of(standing, road->edge().line);
        ROADSIDE_EXPECT(!place || std::hypot(place->x - post->at.x, place->y - post->at.y, place->z - post->at.z) < 0.03,
                        "a post is not where it stands by the road after " + story);
      }
    }
  }
  std::string counts{};
  for (const int times : done) counts += " " + std::to_string(times);
  ROADSIDE_EXPECT(std::ranges::all_of(done, [](int times) { return times >= 50; }),
                  "an operation was hardly tried:" + counts);
  return true;
}

constexpr RowRules kRow{{0.19, 0.2, 0.25, 3.0}, 30.0, 2.0, 1.0, 1.5, 8.0, 5.0};

// Roads end to end along x, with a mouth `mouth_m` wide between them.
std::vector<RowEdge> roads_in_line(const std::vector<double>& lengths, double mouth_m, bool backward) {
  std::vector<RowEdge> edges{};
  double from = 0.0;
  for (std::size_t index = 0; index < lengths.size(); ++index) {
    EdgeLine edge = straight(lengths[index]);
    edge.key.road = index + 1;
    for (Point& point : edge.points) point.x += from;
    from += lengths[index] + mouth_m;
    edges.push_back({{edge, 0.0}, !backward, {}});
  }
  if (backward) std::ranges::reverse(edges);
  return edges;
}

bool a_row_of_posts_is_spaced_along_the_road(std::string& failure) {
  for (const std::vector<double>& lengths : std::vector<std::vector<double>>{
           {200.0}, {31.0}, {55.0, 90.0, 40.0}, {20.0, 20.0, 20.0, 20.0, 20.0}}) {
    for (const bool backward : {false, true}) {
      const auto edges = roads_in_line(lengths, 8.0, backward);
      const auto posts = plan_row(edges, kRow);
      const std::string where = std::to_string(lengths.size()) + " roads" + (backward ? " backward: " : ": ");
      ROADSIDE_EXPECT(posts.size() >= 2, where + "no row");
      const double first = edges.front().edge.line.points.front().x;
      const double last = edges.back().edge.line.points.back().x;
      ROADSIDE_EXPECT(near(posts.front().x, backward ? edges.front().edge.line.points.back().x - 2.0 : first + 2.0) &&
                          near(posts.back().x, backward ? edges.back().edge.line.points.front().x + 2.0 : last - 2.0),
                      where + "the row does not reach both ends");
      for (const Point& post : posts) {
        ROADSIDE_EXPECT(std::ranges::any_of(edges, [&](const RowEdge& edge) {
                          const auto& line = edge.edge.line;
                          return post.x >= line.points.front().x + 2.0 - 1e-6 && post.x <= line.points.back().x - 2.0 + 1e-6;
                        }),
                        where + "a post stands in a mouth at " + std::to_string(post.x));
        ROADSIDE_EXPECT(near(post.y, -2.0 + 0.19), where + "a post stands off its line");
      }
      for (std::size_t index = 1; index < posts.size(); ++index) {
        const double gap = std::abs(posts[index].x - posts[index - 1].x);
        ROADSIDE_EXPECT(gap >= 8.0 && gap <= 45.0, where + "a gap of " + std::to_string(gap) + " m");
      }
    }
  }
  ROADSIDE_EXPECT(plan_row(roads_in_line({9.0}, 0.0, false), kRow).size() == 1, "a short road has more than one post");
  ROADSIDE_EXPECT(plan_row(roads_in_line({3.0}, 0.0, false), kRow).empty(), "a post stands where there is no room");
  return true;
}

bool a_row_of_posts_keeps_to_a_bend_and_off_a_driveway(std::string& failure) {
  EdgeLine bend{{1, Side::kRight}, {}, {}, 0.0};
  for (int step = 0; step <= 90; ++step) {
    const double angle = step * 3.14159265358979 / 180.0;
    bend.points.push_back({40.0 * std::sin(angle), 40.0 - 40.0 * std::cos(angle), 0.0});
    bend.along_m.push_back(40.0 * angle);
  }
  bend.road_length_m = bend.along_m.back();
  const auto posts = plan_row({{{bend, 0.0}, true, {}}}, kRow);
  for (std::size_t index = 1; index < posts.size(); ++index) {
    const Point middle{(posts[index].x + posts[index - 1].x) * 0.5, (posts[index].y + posts[index - 1].y) * 0.5, 0.0};
    const auto spot = spot_beside(bend, middle.x, middle.y);
    ROADSIDE_EXPECT(spot && std::abs(spot->inset_m - 0.19) < 1.1, "a wire cuts the bend");
  }
  auto edges = roads_in_line({200.0}, 0.0, false);
  const auto free = plan_row(edges, kRow);
  for (std::size_t index = 1; index + 1 < free.size(); ++index)
    edges.front().edge.kept_clear.emplace_back(free[index].x - 2.0, free[index].x + 2.0);
  const auto moved = plan_row(edges, kRow);
  ROADSIDE_EXPECT(moved.size() == free.size(), "a driveway takes a post away");
  for (const Point& post : moved)
    for (const auto& [from, to] : edges.front().edge.kept_clear)
      ROADSIDE_EXPECT(post.x <= from - kRow.clearance.radius_m + 1e-6 || post.x >= to + kRow.clearance.radius_m - 1e-6,
                      "a post stands in a driveway");
  return true;
}

// Two streets that meet at a right angle, along the inside or the outside of the turn.
bool a_row_of_posts_turns_a_sharp_corner_on_one_post(std::string& failure) {
  for (const double first_m : {40.0, 47.0, 55.0, 63.0}) {
    for (const bool two_roads : {false, true}) {
      EdgeLine before = straight(first_m);
      EdgeLine after{{2, before.key.side}, {}, {}, 60.0};
      const Point corner = before.points.back();
      for (int step = 0; step <= 60; ++step) {
        after.points.push_back({corner.x, corner.y + step, 0.0});
        after.along_m.push_back(step);
      }
      std::vector<RowEdge> edges{{{before, 0.0}, true, {}}, {{after, 0.0}, true, {}}};
      if (!two_roads) {
        for (std::size_t index = 1; index < after.points.size(); ++index) {
          edges[0].edge.line.points.push_back(after.points[index]);
          edges[0].edge.line.along_m.push_back(first_m + after.along_m[index]);
        }
        edges[0].edge.line.road_length_m = first_m + 60.0;
        edges.pop_back();
      }
      const auto posts = plan_row(edges, kRow);
      const auto close = std::ranges::count_if(posts, [&](const Point& post) {
        return std::hypot(post.x - corner.x, post.y - corner.y) < 7.9;
      });
      const auto near_by = std::ranges::count_if(posts, [&](const Point& post) {
        return std::hypot(post.x - corner.x, post.y - corner.y) < 3.5;
      });
      ROADSIDE_EXPECT(near_by == 1 && close == 1, "a corner " + std::to_string(first_m) + " m along has " +
                                                      std::to_string(near_by) + " posts, " + std::to_string(close) + " about it");
    }
  }
  return true;
}

bool a_row_of_posts_stands_clear_of_those_across_the_road(std::string& failure) {
  const auto edges = roads_in_line({120.0}, 0.0, false);
  const auto first = plan_row(edges, kRow);
  std::vector<Point> facing = first;
  for (Point& post : facing) post.y += 9.0;
  const auto second = plan_row(edges, kRow, facing);
  ROADSIDE_EXPECT(second.size() + 1 >= first.size() && second.size() >= 2, "a row across the road loses its posts");
  for (const Point& post : second)
    for (const Point& other : facing)
      ROADSIDE_EXPECT(std::abs(post.x - other.x) >= 5.0 - 1e-6, "two posts face each other at " + std::to_string(post.x));
  return true;
}

bool a_row_of_posts_has_one_where_a_line_comes_in(std::string& failure) {
  const auto edges = roads_in_line({150.0}, 0.0, false);
  for (const double at_m : {6.0, 22.0, 47.0, 75.0, 131.0}) {
    const Point awaited{at_m, 0.0, 0.0};
    const auto posts = plan_row(edges, kRow, {}, {}, awaited);
    ROADSIDE_EXPECT(std::ranges::any_of(posts, [&](const Point& post) { return std::abs(post.x - at_m) < 0.3; }),
                    "no post holds the line that comes in at " + std::to_string(at_m));
    for (std::size_t index = 1; index < posts.size(); ++index)
      ROADSIDE_EXPECT(std::abs(posts[index].x - posts[index - 1].x) >= 8.0, "posts crowd where a line comes in");
    const auto crowded = plan_row(edges, kRow, {}, {Point{at_m + 3.0, 0.0, 0.0}}, awaited);
    ROADSIDE_EXPECT(std::ranges::none_of(crowded, [&](const Point& post) { return std::abs(post.x - at_m) < 0.3; }),
                    "a post crowds another to hold a line at " + std::to_string(at_m));
  }
  return true;
}

bool a_row_of_posts_has_one_ready_at_every_corner(std::string& failure) {
  for (const bool backward : {false, true}) {
    auto edges = roads_in_line({55.0, 70.0, 6.0, 90.0}, 8.0, backward);
    for (RowEdge& edge : edges) edge.roads_join_after = true;
    const auto posts = plan_row(edges, kRow);
    for (std::size_t index = 0; index + 1 < edges.size(); ++index) {
      const auto& walked = edges[index].edge.line.points;
      const double corner = backward ? walked.front().x : walked.back().x;
      ROADSIDE_EXPECT(std::ranges::any_of(posts, [&](const Point& post) { return std::abs(post.x - corner) <= 12.0; }),
                      "no post near the corner at " + std::to_string(corner));
    }
    for (std::size_t index = 1; index < posts.size(); ++index)
      ROADSIDE_EXPECT(std::abs(posts[index].x - posts[index - 1].x) >= 8.0, "posts crowd at a corner");
    edges.front().edge.kept_clear = {{35.0, 55.0}};
    const auto moved = plan_row(edges, kRow);
    ROADSIDE_EXPECT(std::ranges::none_of(moved, [&](const Point& post) {
                      const double along = post.x - edges.front().edge.line.points.front().x;
                      return along > 35.0 - kRow.clearance.radius_m + 1e-6 && along < 55.0 + kRow.clearance.radius_m - 1e-6;
                    }),
                    "a post at a corner stands in a driveway");
  }
  return true;
}

bool a_row_of_posts_shares_the_post_at_a_corner(std::string& failure) {
  constexpr JoinRules rules{30.0, 3.0};
  const std::vector<Post> holders{{1, {-20.0, 20.0, 0.0}}, {2, {10.0, 20.0, 0.0}}};
  const std::vector<Line> across{{holders[0], holders[1]}};
  const auto shared = [&](double x, double y) {
    RowPart part{{{x, -10.0, 0.0}, {x, y, 0.0}}, std::nullopt, Point{x, y + 1.0, 0.0}};
    share_posts(part, holders, {}, 8.0);
    const auto join = join_ahead(part.posts.back(), *part.after, across, holders, {}, rules);
    return std::pair{part.posts.size(), join};
  };
  const auto [close, to_close] = shared(7.0, 17.0);
  ROADSIDE_EXPECT(close == 1 && to_close && to_close->object == 2, "two posts stand at one corner");
  const auto [far, to_far] = shared(2.0, 12.0);
  ROADSIDE_EXPECT(far == 2 && to_far && !to_far->object, "a branch is drawn aside to a post");
  const auto [between, to_between] = shared(-5.0, 17.0);
  ROADSIDE_EXPECT(between == 2 && to_between && !to_between->object, "a branch far from any post is not left in the air");
  RowPart lone{{{7.0, 17.0, 0.0}}, std::nullopt, Point{7.0, 18.0, 0.0}};
  share_posts(lone, holders, {}, 8.0);
  ROADSIDE_EXPECT(lone.posts.size() == 1, "the only post of a row went away");
  return true;
}

// A side street 4 m wide meets a street along y = 20..26 from below, between two lots.
bool a_row_of_posts_keeps_its_wires_off_the_lots(std::string& failure) {
  constexpr JoinRules rules{30.0, 3.0};
  const std::vector<std::vector<Point>> edges{
      {{-2.0, -30.0, 0.0}, {-2.0, 20.0, 0.0}}, {{-2.0, 20.0, 0.0}, {-60.0, 20.0, 0.0}},
      {{2.0, -30.0, 0.0}, {2.0, 20.0, 0.0}},   {{2.0, 20.0, 0.0}, {60.0, 20.0, 0.0}},
      {{-60.0, 26.0, 0.0}, {60.0, 26.0, 0.0}}};
  ROADSIDE_EXPECT(over_land_m({1.5, -10.0, 0.0}, {1.5, 25.0, 0.0}, edges) == 0.0, "a wire along a street is over land");
  ROADSIDE_EXPECT(over_land_m({1.5, 15.0, 0.0}, {4.0, 21.0, 0.0}, edges) == 0.0, "a wire past the tip of a lot is over it");
  ROADSIDE_EXPECT(near(over_land_m({0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, edges), 26.0), "a wire over a lot is not");
  const auto across = [](double right_x) {
    return std::vector<Post>{{1, {right_x - 30.0, 21.0, 0.0}}, {2, {right_x, 21.0, 0.0}}};
  };
  const auto end_of_row = [&](double right_x, double y) {
    const auto holders = across(right_x);
    const std::vector<Line> lines{{holders[0], holders[1]}};
    RowPart part{{{1.5, -12.0, 0.0}, {1.5, y, 0.0}}, std::nullopt, Point{1.5, y + 1.0, 0.0}};
    share_posts(part, holders, edges, 8.0);
    return std::pair{part.posts.size(), join_ahead(part.posts.back(), *part.after, lines, holders, edges, rules)};
  };
  const auto [corner, at_corner] = end_of_row(3.0, 17.0);
  ROADSIDE_EXPECT(corner == 1 && at_corner && at_corner->object == 2, "the post at the corner is not shared");
  const auto [beside, at_beside] = end_of_row(7.0, 17.0);
  ROADSIDE_EXPECT(beside == 2 && at_beside && !at_beside->object, "a wire cuts across a lot to a shared post");
  const auto [far, at_far] = end_of_row(12.0, 10.0);
  ROADSIDE_EXPECT(far == 2 && at_far && !at_far->object, "a wire cuts across a lot rather than branch in the air");

  const std::vector<Post> ahead{{1, {14.0, 21.0, 0.0}}, {2, {-1.0, 25.0, 0.0}}};
  const auto clear = join_ahead({1.5, 8.0, 0.0}, {1.5, 9.0, 0.0}, {}, ahead, edges, rules);
  ROADSIDE_EXPECT(clear && clear->object == 2, "a nearer post over a lot is joined");
  const auto only = join_ahead({1.5, 8.0, 0.0}, {1.5, 9.0, 0.0}, {}, {ahead[0]}, edges, rules);
  ROADSIDE_EXPECT(!only, "a wire goes over a lot to the only post there is");
  const std::vector<Post> next_block{{1, {-30.0, 38.0, 0.0}}, {2, {30.0, 38.0, 0.0}}};
  const auto beyond = join_ahead({1.5, 17.0, 0.0}, {1.5, 18.0, 0.0}, {{next_block[0], next_block[1]}}, next_block, edges, rules);
  ROADSIDE_EXPECT(!beyond, "a wire goes over the lots across the street to a line behind them");
  return true;
}

bool a_row_of_posts_tells_what_is_wrong_with_it(std::string& failure) {
  const std::vector<std::vector<Point>> lot{{{0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}, {30.0, 30.0, 0.0}}};
  const auto faults = [&](std::vector<Point> posts, const std::vector<Post>& holders = {}) {
    return faults_of({std::move(posts), std::nullopt, std::nullopt}, holders, lot, 8.0);
  };
  const Point corner{30.5, -0.5, 0.0};
  ROADSIDE_EXPECT(faults({{0.0, -0.5, 0.0}, corner, {30.5, 30.0, 0.0}}) == 0, "a row along the edges is at fault");
  ROADSIDE_EXPECT(faults({{0.0, -0.5, 0.0}, {30.5, 30.0, 0.0}}) == 1, "a wire past a corner is not told");
  ROADSIDE_EXPECT(faults({corner}, {{1, {30.5, 7.0, 0.0}}}) == 1, "a post beside another is not told");
  ROADSIDE_EXPECT(faults({corner}, {{1, {30.5, 9.0, 0.0}}}) == 0, "a post well apart is at fault");
  return true;
}

bool a_row_of_posts_joins_the_wires_it_meets(std::string& failure) {
  constexpr JoinRules rules{30.0, 4.0};
  const std::vector<Post> holders{{1, {-20.0, 20.0, 0.0}}, {2, {10.0, 20.0, 0.0}}};
  const std::vector<Line> across{{holders[0], holders[1]}};
  const auto ahead = [&](double x, const std::vector<Line>& lines, const std::vector<Post>& posts) {
    return join_ahead({x, 0.0, 0.0}, {x, 1.0, 0.0}, lines, posts, {}, rules);
  };
  const auto between = ahead(-5.0, across, holders);
  ROADSIDE_EXPECT(between && !between->object && near(between->at.x, -5.0) && near(between->at.y, 20.0),
                  "the row does not join between two posts");
  const auto at_post = ahead(7.0, across, holders);
  ROADSIDE_EXPECT(at_post && at_post->object == 2, "the post beside the crossing is not used");
  auto branched = holders;
  branched.push_back({3, {-4.0, 20.0, 0.0}});
  const auto shared = ahead(-5.0, across, branched);
  ROADSIDE_EXPECT(shared && shared->object == 3, "a branch already there is not shared");
  const auto past = ahead(16.0, across, holders);
  ROADSIDE_EXPECT(past && past->object == 2, "the nearest post ahead is not joined");
  ROADSIDE_EXPECT(!ahead(80.0, across, holders), "a row joins a wire far away");
  const auto behind = join_ahead({-5.0, 0.0, 0.0}, {-5.0, -1.0, 0.0}, across, holders, {}, rules);
  ROADSIDE_EXPECT(!behind, "a row joins a wire behind it");
  const std::vector<Line> beside{{{1, {-3.0, -10.0, 0.0}}, {2, {-3.0, 40.0, 0.0}}}};
  ROADSIDE_EXPECT(!ahead(-3.0, beside, {}), "a row joins a wire that runs along it");

  const RowPart whole{{{-5.0, -30.0, 0.0}, {-5.0, 0.0, 0.0}, {-5.0, 35.0, 0.0}}, std::nullopt, Point{-5.0, 40.0, 0.0}};
  const auto parts = part_where_crossed(whole, across);
  ROADSIDE_EXPECT(parts.size() == 2 && parts[0].posts.size() == 2 && parts[1].posts.size() == 1,
                  "the row is not parted at the wire");
  ROADSIDE_EXPECT(!parts[0].before && parts[0].after && parts[1].before && parts[1].after == whole.after,
                  "a part looks the wrong way");
  for (const auto& [from, toward] : {std::pair{parts[0].posts.back(), *parts[0].after},
                                     std::pair{parts[1].posts.front(), *parts[1].before}}) {
    const auto join = join_ahead(from, toward, across, holders, {}, rules);
    ROADSIDE_EXPECT(join && near(join->at.x, -5.0) && near(join->at.y, 20.0), "the parts do not meet on the wire");
  }
  ROADSIDE_EXPECT(part_where_crossed(whole, {}).size() == 1, "a row is parted by nothing");
  const auto wide = part_where_crossed({{{-5.0, -15.0, 0.0}, {-5.0, 25.0, 0.0}}, std::nullopt, std::nullopt}, across);
  ROADSIDE_EXPECT(wide.size() == 2 && join_ahead(wide[0].posts.back(), *wide[0].after, across, holders, {}, rules),
                  "a part does not reach the wire that parted it");
  return true;
}

} // namespace

int main() {
  const std::vector<std::pair<const char*, bool (*)(std::string&)>> tests{
      {"a_range_is_kept_when_the_road_gets_shorter", a_range_is_kept_when_the_road_gets_shorter},
      {"a_split_shares_the_fence_out", a_split_shares_the_fence_out},
      {"a_place_holds_one_fence", a_place_holds_one_fence},
      {"fence_steps_down_a_slope", fence_steps_down_a_slope},
      {"what_stands_by_a_road_moves_with_it", what_stands_by_a_road_moves_with_it},
      {"what_stands_by_a_road_goes_on_with_its_part", what_stands_by_a_road_goes_on_with_its_part},
      {"a_pole_stands_against_the_kerb_or_the_plot", a_pole_stands_against_the_kerb_or_the_plot},
      {"a_stop_sign_faces_the_traffic_that_stops", a_stop_sign_faces_the_traffic_that_stops},
      {"a_sign_is_read_from_where_it_should_be", a_sign_is_read_from_where_it_should_be},
      {"a_mirror_shows_what_is_round_the_corner", a_mirror_shows_what_is_round_the_corner},
      {"signs_at_one_place_share_a_post", signs_at_one_place_share_a_post},
      {"a_stop_sign_takes_the_pole_beside_it", a_stop_sign_takes_the_pole_beside_it},
      {"a_sign_stands_where_the_gutter_meets_the_paving", a_sign_stands_where_the_gutter_meets_the_paving},
      {"a_sign_keeps_off_the_way_into_a_house", a_sign_keeps_off_the_way_into_a_house},
      {"a_stop_sign_taken_down_stays_down", a_stop_sign_taken_down_stays_down},
      {"a_click_sets_one_stretch", a_click_sets_one_stretch},
      {"fence_stands_on_the_wall_that_holds_the_plot", fence_stands_on_the_wall_that_holds_the_plot},
      {"a_corner_is_closed_only_by_matching_fences", a_corner_is_closed_only_by_matching_fences},
      {"archive_round_trips", archive_round_trips},
      {"posts_follow_the_road_through_their_owners_history", posts_follow_the_road_through_their_owners_history},
      {"a_row_of_posts_is_spaced_along_the_road", a_row_of_posts_is_spaced_along_the_road},
      {"a_row_of_posts_keeps_to_a_bend_and_off_a_driveway", a_row_of_posts_keeps_to_a_bend_and_off_a_driveway},
      {"a_row_of_posts_turns_a_sharp_corner_on_one_post", a_row_of_posts_turns_a_sharp_corner_on_one_post},
      {"a_row_of_posts_stands_clear_of_those_across_the_road", a_row_of_posts_stands_clear_of_those_across_the_road},
      {"a_row_of_posts_has_one_where_a_line_comes_in", a_row_of_posts_has_one_where_a_line_comes_in},
      {"a_row_of_posts_has_one_ready_at_every_corner", a_row_of_posts_has_one_ready_at_every_corner},
      {"a_row_of_posts_shares_the_post_at_a_corner", a_row_of_posts_shares_the_post_at_a_corner},
      {"a_row_of_posts_keeps_its_wires_off_the_lots", a_row_of_posts_keeps_its_wires_off_the_lots},
      {"a_row_of_posts_tells_what_is_wrong_with_it", a_row_of_posts_tells_what_is_wrong_with_it},
      {"a_row_of_posts_joins_the_wires_it_meets", a_row_of_posts_joins_the_wires_it_meets},
      {"posts_go_back_with_a_road_that_is_undone", posts_go_back_with_a_road_that_is_undone},
      {"posts_keep_to_the_road_whatever_is_done", posts_keep_to_the_road_whatever_is_done},
  };
  int failures = 0;
  for (const auto& [name, test] : tests) {
    std::string failure;
    const bool passed = test(failure);
    std::cout << (passed ? "[PASS] " : "[FAIL] ") << name << '\n';
    if (!passed) std::cout << "  reason: " << failure << '\n';
    failures += passed ? 0 : 1;
  }
  return failures == 0 ? 0 : 1;
}
