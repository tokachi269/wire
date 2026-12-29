#include "triangulate.hpp"

#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace city::road::internal {
namespace {

constexpr double kFlatM2 = 1e-10;
constexpr double kSamePlaceM = 1e-9;

struct Clipper {
  std::vector<Vec2d> points{};
  std::vector<std::uint32_t> ring{};

  double turn(std::uint32_t a, std::uint32_t b, std::uint32_t c) const {
    return cross(subtract(points[b], points[a]), subtract(points[c], points[a]));
  }

  bool same_place(std::uint32_t a, std::uint32_t b) const {
    return a == b || magnitude(subtract(points[a], points[b])) <= kSamePlaceM;
  }

  bool blocks(std::uint32_t from, std::uint32_t to) const {
    for (std::size_t index = 0; index < ring.size(); ++index) {
      const std::uint32_t a = ring[index];
      const std::uint32_t b = ring[(index + 1) % ring.size()];
      if (same_place(a, from) || same_place(b, from) || same_place(a, to) ||
          same_place(b, to))
        continue;
      if (turn(from, to, a) * turn(from, to, b) <= 0.0 &&
          turn(a, b, from) * turn(a, b, to) <= 0.0)
        return true;
    }
    return false;
  }

  // Joins a hole to the ring by the shortest cut that meets nothing.
  bool join(std::uint32_t first, std::uint32_t count) {
    struct Cut {
      double length_m = 0.0;
      std::size_t place = 0;
      std::uint32_t offset = 0;
    };
    std::vector<Cut> cuts{};
    for (std::size_t place = 0; place < ring.size(); ++place) {
      for (std::uint32_t offset = 0; offset < count; ++offset)
        cuts.push_back({magnitude(subtract(points[ring[place]], points[first + offset])),
                        place, offset});
    }
    std::ranges::sort(cuts, {}, &Cut::length_m);
    for (const Cut &cut : cuts) {
      const std::uint32_t from = ring[cut.place];
      if (blocks(from, first + cut.offset))
        continue;
      std::vector<std::uint32_t> way{};
      for (std::uint32_t step = 0; step <= count; ++step)
        way.push_back(first + (cut.offset + step) % count);
      way.push_back(from);
      ring.insert(ring.begin() + static_cast<std::ptrdiff_t>(cut.place) + 1,
                  way.begin(), way.end());
      return true;
    }
    return false;
  }

  // How far from a sliver the triangle is, or nothing where it is not an ear.
  std::optional<double> ear(std::size_t at) const {
    const std::uint32_t a = ring[(at + ring.size() - 1) % ring.size()];
    const std::uint32_t b = ring[at];
    const std::uint32_t c = ring[(at + 1) % ring.size()];
    const double area = turn(a, b, c);
    if (area <= kFlatM2)
      return std::nullopt;
    for (const std::uint32_t point : ring) {
      if (same_place(point, a) || same_place(point, b) || same_place(point, c))
        continue;
      if (turn(a, b, point) >= -kFlatM2 && turn(b, c, point) >= -kFlatM2 &&
          turn(c, a, point) >= -kFlatM2)
        return std::nullopt;
    }
    const double longest = std::max({magnitude(subtract(points[b], points[a])),
                                     magnitude(subtract(points[c], points[b])),
                                     magnitude(subtract(points[a], points[c]))});
    return area / (longest * longest);
  }
};

double ring_area(const std::vector<Vec2d> &ring) {
  double twice = 0.0;
  for (std::size_t index = 0; index < ring.size(); ++index)
    twice += cross(ring[index], ring[(index + 1) % ring.size()]);
  return twice * 0.5;
}

} // namespace

std::optional<std::vector<Triangle>>
triangulate(const std::vector<std::vector<Vec2d>> &rings) {
  Clipper clipper{};
  double wanted_m2 = 0.0;
  for (const std::vector<Vec2d> &ring : rings) {
    if (ring.size() < 3)
      return std::nullopt;
    wanted_m2 += ring_area(ring);
    clipper.points.insert(clipper.points.end(), ring.begin(), ring.end());
  }
  if (rings.empty() || wanted_m2 <= 0.0)
    return std::nullopt;
  for (std::uint32_t index = 0; index < rings.front().size(); ++index)
    clipper.ring.push_back(index);
  std::uint32_t first = static_cast<std::uint32_t>(rings.front().size());
  for (std::size_t hole = 1; hole < rings.size(); ++hole) {
    const auto count = static_cast<std::uint32_t>(rings[hole].size());
    if (!clipper.join(first, count))
      return std::nullopt;
    first += count;
  }

  std::vector<Triangle> triangles{};
  std::vector<std::uint32_t> &ring = clipper.ring;
  std::vector<std::optional<double>> ears(ring.size());
  for (std::size_t at = 0; at < ring.size(); ++at)
    ears[at] = clipper.ear(at);
  double filled_m2 = 0.0;
  while (ring.size() > 2) {
    const auto best = std::ranges::max_element(ears);
    if (!best->has_value())
      break;
    const auto at = static_cast<std::size_t>(best - ears.begin());
    const std::size_t before = (at + ring.size() - 1) % ring.size();
    const std::size_t after = (at + 1) % ring.size();
    triangles.push_back({ring[before], ring[at], ring[after]});
    filled_m2 += clipper.turn(ring[before], ring[at], ring[after]) * 0.5;
    ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(at));
    ears.erase(ears.begin() + static_cast<std::ptrdiff_t>(at));
    // Only the two beside it have a new shape, but any may now be free.
    for (std::size_t index = 0; index < ring.size(); ++index) {
      const std::size_t next = at % ring.size();
      const std::size_t previous = (at + ring.size() - 1) % ring.size();
      if (index == next || index == previous || !ears[index].has_value())
        ears[index] = clipper.ear(index);
    }
  }
  // Short of the area, or over it, a ring crosses itself.
  if (std::abs(filled_m2 - wanted_m2) > 1e-6 * wanted_m2 + kFlatM2)
    return std::nullopt;
  return triangles;
}

} // namespace city::road::internal
