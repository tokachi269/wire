#include "city/terrain/earthwork.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace city::terrain;

#define TERRAIN_EXPECT(condition, message) \
  do {                                     \
    if (!(condition)) {                    \
      failure = message;                   \
      return false;                        \
    }                                      \
  } while (false)

double area_of(const SurfaceMesh& mesh) {
  double area = 0.0;
  for (std::size_t index = 0; index < mesh.triangles.size(); index += 3) {
    const Point& a = mesh.vertices[mesh.triangles[index]];
    const Point& b = mesh.vertices[mesh.triangles[index + 1]];
    const Point& c = mesh.vertices[mesh.triangles[index + 2]];
    area += 0.5 * ((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y));
  }
  return area;
}

bool ground_exists_only_where_edited(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(!field.HeightAt(0.0, 0.0).has_value(), "untouched ground has a height");
  TERRAIN_EXPECT(field.Raise({10.0, 10.0, 8.0}, 4.0).ok, "raise failed");
  TERRAIN_EXPECT(std::abs(field.HeightAt(10.0, 10.0).value_or(0.0) - 4.0) < 1e-12, "centre is not fully raised");
  TERRAIN_EXPECT(field.HeightAt(10.0, 18.5).value_or(1.0) == 0.0, "ground outside the brush moved");
  TERRAIN_EXPECT(!field.HeightAt(500.0, 0.0).has_value(), "far ground was decided");
  TERRAIN_EXPECT(field.Raise({-20.0, -20.0, 6.0}, 1.0).ok, "raise below zero failed");
  TERRAIN_EXPECT(std::abs(field.HeightAt(-20.0, -20.0).value_or(0.0) - 1.0) < 1e-12, "ground below zero is misplaced");
  return true;
}

bool edits_leave_other_tiles_alone(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(field.Raise({0.0, 0.0, 100.0}, 5.0).ok, "raise failed");
  const HeightField before = field;
  TERRAIN_EXPECT(field.Smooth({40.0, 40.0, 6.0}, 1.0).ok, "smooth failed");
  int changed = 0;
  for (const auto& [key, tile] : field.tiles()) changed += before.tiles().at(key) != tile ? 1 : 0;
  TERRAIN_EXPECT(changed > 0 && changed <= 4, "a small edit replaced " + std::to_string(changed) + " tiles");
  TERRAIN_EXPECT(!field.Raise({0.0, 0.0, -1.0}, 1.0).ok, "negative radius was accepted");
  TERRAIN_EXPECT(!field.Raise({0.0, 0.0, 5.0}, std::numeric_limits<double>::infinity()).ok,
                 "infinite height was accepted");
  return true;
}

bool inside(const Outline& opening, double x, double y) {
  for (std::size_t index = 0; index < opening.size(); ++index) {
    const auto& a = opening[index];
    const auto& b = opening[(index + 1) % opening.size()];
    if ((b.first - a.first) * (y - a.second) - (b.second - a.second) * (x - a.first) < 0.0) return false;
  }
  return true;
}

bool drawn_surface_is_the_height_that_is_read(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(field.Raise({13.0, 9.0, 20.0}, 6.0).ok, "raise failed");
  const Outline first{{5.1, 3.2}, {17.3, 6.1}, {15.9, 9.7}, {4.2, 7.3}};
  const Outline second{{12.0, 4.0}, {21.0, 15.0}, {17.0, 17.0}, {9.0, 6.0}};
  const SurfaceMesh whole = derive_tile_surface(field, {0, 0}, {}).ground;
  TERRAIN_EXPECT(std::abs(area_of(whole) - 1024.0) < 1e-9, "tile does not cover its square");
  const SurfaceMesh cut = derive_tile_surface(
      field, {0, 0}, {std::make_shared<const GradedFootprint>(grade_footprint(
          field, std::make_shared<const Footprint>(Footprint{{first, second}, {}})))}).ground;
  for (const Point& vertex : cut.vertices) {
    const auto height = field.HeightAt(std::min(vertex.x, 31.999999), std::min(vertex.y, 31.999999));
    TERRAIN_EXPECT(height.has_value() && std::abs(*height - vertex.z) < 1e-4,
                   "drawn ground differs from the height read");
  }
  double open_area = 0.0;
  constexpr int kSteps = 1600;
  constexpr double kStepM = 32.0 / kSteps;
  for (int row = 0; row < kSteps; ++row) {
    for (int column = 0; column < kSteps; ++column) {
      const double x = (column + 0.5) * kStepM;
      const double y = (row + 0.5) * kStepM;
      if (inside(first, x, y) || inside(second, x, y)) open_area += kStepM * kStepM;
    }
  }
  TERRAIN_EXPECT(std::abs(area_of(cut) + open_area - 1024.0) < 0.05,
                 "cut ground and openings do not add up: " + std::to_string(area_of(cut)) + " + " +
                     std::to_string(open_area));
  return true;
}

// A level road 6 m wide from x = 4 to x = 60 along y = 16.
std::shared_ptr<const Footprint> level_road(double height_m) {
  return std::make_shared<const Footprint>(Footprint{
      {{{4.0, 13.0}, {60.0, 13.0}, {60.0, 19.0}, {4.0, 19.0}}},
      {{{4.0, 13.0, height_m}, {60.0, 13.0, height_m}, {60.0, 19.0, height_m}, {4.0, 19.0, height_m}, {4.0, 13.0, height_m}}}});
}

TileSurface drawn(const HeightField& field, std::shared_ptr<const Footprint> road) {
  return derive_tile_surface(
      field, {0, 0},
      {std::make_shared<const GradedFootprint>(grade_footprint(field, std::move(road)))});
}

// The drawn height at a place, or nothing where the ground is open.
std::vector<double> heights_at(const SurfaceMesh& mesh, double x, double y) {
  std::vector<double> heights{};
  for (std::size_t index = 0; index < mesh.triangles.size(); index += 3) {
    const Point& a = mesh.vertices[mesh.triangles[index]];
    const Point& b = mesh.vertices[mesh.triangles[index + 1]];
    const Point& c = mesh.vertices[mesh.triangles[index + 2]];
    const double area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
    if (area < 1e-9) continue;
    const double u = ((x - a.x) * (c.y - a.y) - (c.x - a.x) * (y - a.y)) / area;
    const double v = ((b.x - a.x) * (y - a.y) - (x - a.x) * (b.y - a.y)) / area;
    if (u < 0.0 || v < 0.0 || u + v > 1.0) continue;
    heights.push_back(a.z + (b.z - a.z) * u + (c.z - a.z) * v);
  }
  return heights;
}

HeightField level_ground() {
  HeightField field{};
  (void)field.Raise({32.0, 16.0, 60.0}, 1.0);
  (void)field.Raise({32.0, 16.0, 60.0}, -1.0);
  return field;
}

bool ground_slopes_to_a_road_and_walls_hold_the_rest(std::string& failure) {
  for (const double height : {-1.5, -0.4, 0.0, 0.4, 1.5}) {
    const TileSurface surface = drawn(level_ground(), level_road(height));
    TERRAIN_EXPECT(surface.walls.triangles.empty(), "a low difference got a wall");
    TERRAIN_EXPECT(heights_at(surface.ground, 16.3, 16.1).empty(), "ground covers the road");
    const double run = height > 0.0 ? 1.5 * height : -1.2 * height;
    for (const double out : {0.01, 0.3, 1.1, 2.6, 5.0}) {
      const auto found = heights_at(surface.ground, 16.3, 19.0 + out);
      const double expected = run <= out ? 0.0 : height * (1.0 - out / run);
      TERRAIN_EXPECT(!found.empty() && std::abs(found.front() - expected) < 0.15,
                     "ground " + std::to_string(out) + " m beside a road " + std::to_string(height) +
                         " m off it is at " + std::to_string(found.empty() ? 0.0 : found.front()));
    }
  }
  for (const double height : {-6.0, 6.0}) {
    const TileSurface surface = drawn(level_ground(), level_road(height));
    const auto beside = heights_at(surface.ground, 16.3, 19.5);
    TERRAIN_EXPECT(!beside.empty() && std::abs(beside.front()) < 1e-9,
                   "ground behind a wall was graded");
    double low = 1e9;
    double high = -1e9;
    for (const Point& vertex : surface.walls.vertices) {
      low = std::min(low, vertex.z);
      high = std::max(high, vertex.z);
    }
    TERRAIN_EXPECT(!surface.walls.vertices.empty() && low < std::min(0.0, height) &&
                       high >= std::max(0.0, height),
                   "the wall does not span the difference");
    const auto graded = grade_footprint(level_ground(), level_road(height));
    const auto top = wall_top_at(level_ground(), graded, {16.3, 19.0, height});
    TERRAIN_EXPECT(top.has_value() == (height < 0.0) && (!top.has_value() || std::abs(*top - high) < 1e-9),
                   "the top of the wall is told wrongly");
  }
  return true;
}

bool graded_ground_has_no_gaps(std::string& failure) {
  HeightField field{};
  (void)field.Raise({20.0, 22.0, 30.0}, 9.0);
  (void)field.Raise({9.0, 6.0, 9.0}, -3.0);
  const Outline road{{3.3, 11.2}, {28.1, 14.9}, {27.2, 20.8}, {2.4, 17.1}};
  Footprint footprint{{road}, {{}}};
  for (std::size_t index = 0; index <= road.size(); ++index)
    footprint.rims.front().push_back({road[index % 4].first, road[index % 4].second, 2.5});
  const TileSurface surface = drawn(field, std::make_shared<const Footprint>(footprint));
  TERRAIN_EXPECT(!surface.walls.triangles.empty(), "the steep side has no wall");
  // Either side of every line of the fine grid.
  double widest = 0.0;
  for (double x = 0.25; x < 32.0; x += 0.5) {
    for (double y = 0.5; y < 32.0; y += 0.5) {
      const auto below = heights_at(surface.ground, x + 0.013, y - 1e-7);
      const auto above = heights_at(surface.ground, x + 0.013, y + 1e-7);
      const bool open = inside(road, x + 0.013, y - 1e-7) || inside(road, x + 0.013, y + 1e-7);
      TERRAIN_EXPECT(open || (!below.empty() && !above.empty()), "the ground has a hole");
      if (!open) widest = std::max(widest, std::abs(below.front() - above.front()));
    }
  }
  TERRAIN_EXPECT(widest < 1e-5, "the ground steps by " + std::to_string(widest) + " m between cells");
  return true;
}

bool a_wall_tapers_into_the_slope_beside_it(std::string& failure) {
  HeightField field{};
  (void)field.Raise({16.0, 28.0, 14.0}, 14.0);
  const TileSurface surface = drawn(field, level_road(0.0));
  // Neither end of a wall may stand higher than the least wall is.
  double tallest = 0.0;
  double first = 1e9;
  for (const Point& vertex : surface.walls.vertices) {
    tallest = std::max(tallest, vertex.z);
    first = std::min(first, vertex.x);
  }
  TERRAIN_EXPECT(tallest > 3.0, "the hill beside the road needs no wall");
  for (const Point& vertex : surface.walls.vertices) {
    TERRAIN_EXPECT(first < 1.0 || vertex.x > first + 0.2 || vertex.z < 1.0,
                   "a wall starts " + std::to_string(vertex.z) + " m high");
  }
  return true;
}

bool neighbouring_tiles_meet_across_a_graded_road(std::string& failure) {
  HeightField field{};
  (void)field.Raise({32.0, 20.0, 40.0}, 6.0);
  const auto graded = std::make_shared<const GradedFootprint>(grade_footprint(field, level_road(3.0)));
  const SurfaceMesh left = derive_tile_surface(field, {0, 0}, {graded}).ground;
  const SurfaceMesh right = derive_tile_surface(field, {1, 0}, {graded}).ground;
  for (double y = 0.1; y < 32.0; y += 0.2) {
    if (y > 12.9 && y < 19.1) continue;
    const auto here = heights_at(left, 32.0 - 1e-7, y);
    const auto there = heights_at(right, 32.0 + 1e-7, y);
    TERRAIN_EXPECT(!here.empty() && !there.empty() && std::abs(here.front() - there.front()) < 1e-5,
                   "tiles part at y = " + std::to_string(y));
  }
  return true;
}

bool ground_stays_below_a_ceiling(std::string& failure) {
  HeightField field = level_ground();
  Footprint bridge{};
  // Rises from 1 m below the ground to 1 m above it.
  bridge.ceilings = {{{{10.0, 10.0, -1.0}, {20.0, 10.0, 1.0}, {20.0, 20.0, 1.0}}},
                     {{{10.0, 10.0, -1.0}, {20.0, 20.0, 1.0}, {10.0, 20.0, -1.0}}}};
  const TileSurface surface = drawn(field, std::make_shared<const Footprint>(bridge));
  for (const auto& [x, y, wanted] : {std::array{12.0, 15.0, -0.6}, {14.0, 12.0, -0.2}, {18.0, 15.0, 0.0},
                                     {5.0, 15.0, 0.0}, {12.0, 25.0, 0.0}}) {
    const std::vector<double> heights = heights_at(surface.ground, x, y);
    TERRAIN_EXPECT(!heights.empty(), "a ceiling hides the ground");
    for (const double height : heights)
      TERRAIN_EXPECT(std::abs(height - wanted) < 1e-6, "the ground is not held below the ceiling");
  }
  return true;
}

bool a_walled_edge_has_no_slope(std::string& failure) {
  const HeightField field = level_ground();
  Footprint road = *level_road(-1.0);
  road.walled = true;
  const auto graded = grade_footprint(field, std::make_shared<const Footprint>(road));
  for (const auto& rim : graded.rims)
    for (const Edge& edge : rim) TERRAIN_EXPECT(edge.held, "a walled edge gives way to a slope");
  return true;
}

bool ray_stops_at_the_first_ground_it_meets(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(!field.Pick({0.0, 0.0, 10.0}, {0.0, 0.0, -1.0}, 0.0).has_value(), "undecided ground was hit");
  TERRAIN_EXPECT(field.Raise({20.0, 16.0, 12.0}, 6.0).ok, "raise failed");
  const auto down = field.Pick({20.0, 16.0, 50.0}, {0.0, 0.0, -1.0}, 0.0);
  TERRAIN_EXPECT(down.has_value() && std::abs(down->z - 6.0) < 1e-6, "a vertical ray missed the top");
  // A flat ray at 3 m must stop on the near side of the hill, not pass through.
  const auto across = field.Pick({-50.0, 16.0, 3.0}, {1.0, 0.0, 0.0}, 0.0);
  TERRAIN_EXPECT(across.has_value() && across->x < 20.0 &&
                     std::abs(field.HeightAt(across->x, across->y).value_or(0.0) - 3.0) < 1e-6,
                 "a level ray did not stop on the near slope");
  const auto lifted = field.Pick({20.0, 16.0, 50.0}, {0.0, 0.0, -1.0}, 4.0);
  TERRAIN_EXPECT(lifted.has_value() && std::abs(lifted->z - 10.0) < 1e-6, "the lifted ground was not hit");
  const auto flat = field.Pick({2.0, 2.0, 9.0}, {0.0, 0.0, -1.0}, 0.0);
  TERRAIN_EXPECT(flat.has_value() && std::abs(flat->z) < 1e-6, "flat decided ground was missed");
  return true;
}

bool archive_round_trips(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(field.Raise({-33.3, 12.7, 41.0}, 3.3).ok && field.Level({0.0, 0.0, 10.0}, 1.5, 0.7).ok,
                 "edit failed");
  HeightField loaded{};
  const std::string text = field.Save();
  TERRAIN_EXPECT(loaded.Load(text).ok && loaded.Save() == text, "archive changed on the way");
  for (const std::string& broken :
       {std::string{}, std::string{"other 2 16 0"}, text + "1", text.substr(0, text.size() / 2)}) {
    TERRAIN_EXPECT(!loaded.Load(broken).ok && loaded.Save() == text, "a broken archive was read");
  }
  return true;
}

} // namespace

int main() {
  const std::vector<std::pair<const char*, bool (*)(std::string&)>> tests{
      {"ground_exists_only_where_edited", ground_exists_only_where_edited},
      {"edits_leave_other_tiles_alone", edits_leave_other_tiles_alone},
      {"drawn_surface_is_the_height_that_is_read", drawn_surface_is_the_height_that_is_read},
      {"ground_slopes_to_a_road_and_walls_hold_the_rest", ground_slopes_to_a_road_and_walls_hold_the_rest},
      {"graded_ground_has_no_gaps", graded_ground_has_no_gaps},
      {"a_wall_tapers_into_the_slope_beside_it", a_wall_tapers_into_the_slope_beside_it},
      {"neighbouring_tiles_meet_across_a_graded_road", neighbouring_tiles_meet_across_a_graded_road},
      {"ground_stays_below_a_ceiling", ground_stays_below_a_ceiling},
      {"a_walled_edge_has_no_slope", a_walled_edge_has_no_slope},
      {"ray_stops_at_the_first_ground_it_meets", ray_stops_at_the_first_ground_it_meets},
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
