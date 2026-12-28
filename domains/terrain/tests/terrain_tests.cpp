#include "city/terrain/height_field.hpp"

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

bool inside(const Opening& opening, double x, double y) {
  for (std::size_t index = 0; index < opening.outline.size(); ++index) {
    const auto& a = opening.outline[index];
    const auto& b = opening.outline[(index + 1) % opening.outline.size()];
    if ((b.first - a.first) * (y - a.second) - (b.second - a.second) * (x - a.first) < 0.0) return false;
  }
  return true;
}

bool drawn_surface_is_the_height_that_is_read(std::string& failure) {
  HeightField field{};
  TERRAIN_EXPECT(field.Raise({13.0, 9.0, 20.0}, 6.0).ok, "raise failed");
  const Opening first{{{5.1, 3.2}, {17.3, 6.1}, {15.9, 9.7}, {4.2, 7.3}}};
  const Opening second{{{12.0, 4.0}, {21.0, 15.0}, {17.0, 17.0}, {9.0, 6.0}}};
  const SurfaceMesh whole = derive_tile_surface(field, {0, 0}, {});
  TERRAIN_EXPECT(std::abs(area_of(whole) - 1024.0) < 1e-9, "tile does not cover its square");
  const SurfaceMesh cut = derive_tile_surface(field, {0, 0}, {&first, &second});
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
