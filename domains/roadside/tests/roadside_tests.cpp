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
  ROADSIDE_EXPECT(post_insets(0.0, pole).size() == 1 && post_insets(0.5, pole).size() == 1,
                  "a pole stands on a walkway too narrow for it");
  const auto narrow = post_insets(2.0, pole);
  const auto wide = post_insets(3.5, pole);
  ROADSIDE_EXPECT(narrow.size() == 2 && near(narrow[1], 1.61), "a pole does not touch the kerb of a narrow walkway");
  ROADSIDE_EXPECT(wide.size() == 2 && near(wide[1], 3.06), "a pole is not 0.25 m clear of the carriageway");
  const auto sign = post_insets(2.0, {0.03, 0.2, 0.25, 0.0});
  ROADSIDE_EXPECT(sign.size() == 2 && near(sign[0], 0.03) && near(sign[1], 1.72), "a thin post keeps the room of a pole");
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
      {"a_click_sets_one_stretch", a_click_sets_one_stretch},
      {"fence_stands_on_the_wall_that_holds_the_plot", fence_stands_on_the_wall_that_holds_the_plot},
      {"a_corner_is_closed_only_by_matching_fences", a_corner_is_closed_only_by_matching_fences},
      {"archive_round_trips", archive_round_trips},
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
