#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace city::web {

struct Box {
  double low_x = std::numeric_limits<double>::infinity();
  double low_y = std::numeric_limits<double>::infinity();
  double high_x = -std::numeric_limits<double>::infinity();
  double high_y = -std::numeric_limits<double>::infinity();

  template <typename Point>
  void take(const Point& at) {
    low_x = std::min(low_x, static_cast<double>(at.x));
    low_y = std::min(low_y, static_cast<double>(at.y));
    high_x = std::max(high_x, static_cast<double>(at.x));
    high_y = std::max(high_y, static_cast<double>(at.y));
  }
  [[nodiscard]] bool empty() const { return !(low_x <= high_x && low_y <= high_y); }
  [[nodiscard]] Box grown(double by_m) const { return {low_x - by_m, low_y - by_m, high_x + by_m, high_y + by_m}; }
  [[nodiscard]] bool meets(const Box& other) const {
    return low_x <= other.high_x && other.low_x <= high_x && low_y <= other.high_y && other.low_y <= high_y;
  }
};

template <typename Points>
[[nodiscard]] Box box_of(const Points& points) {
  Box box{};
  for (const auto& at : points) box.take(at);
  return box;
}

// Things found by the squares of the ground they lie on, so that looking near a
// place costs the same however far the town goes on.
class BySquare {
public:
  void Put(std::uint64_t id, const Box& box) {
    Take(id);
    if (box.empty()) return;
    boxes_.emplace(id, box);
    visit(box, [&](const Square& square) { squares_[square].push_back(id); });
  }
  void Take(std::uint64_t id) {
    const auto known = boxes_.find(id);
    if (known == boxes_.end()) return;
    visit(known->second, [&](const Square& square) {
      const auto at = squares_.find(square);
      std::erase(at->second, id);
      if (at->second.empty()) squares_.erase(at);
    });
    boxes_.erase(known);
  }
  // In the order of their ids, each once.
  [[nodiscard]] std::vector<std::uint64_t> Near(const Box& box) const {
    std::vector<std::uint64_t> found{};
    if (box.empty()) return found;
    visit(box, [&](const Square& square) {
      if (const auto at = squares_.find(square); at != squares_.end())
        for (const std::uint64_t id : at->second)
          if (boxes_.at(id).meets(box)) found.push_back(id);
    });
    std::ranges::sort(found);
    found.erase(std::unique(found.begin(), found.end()), found.end());
    return found;
  }

private:
  struct Square {
    std::int64_t x = 0;
    std::int64_t y = 0;
    bool operator==(const Square&) const = default;
  };
  struct HashSquare {
    std::size_t operator()(const Square& square) const {
      return std::hash<std::uint64_t>{}(static_cast<std::uint64_t>(square.x) * 0x9E3779B97F4A7C15ull ^
                                        static_cast<std::uint64_t>(square.y));
    }
  };
  template <typename Visit>
  static void visit(const Box& box, const Visit& each) {
    constexpr double kSquareM = 32.0;
    const auto square = [](double at) { return static_cast<std::int64_t>(std::floor(at / kSquareM)); };
    for (std::int64_t x = square(box.low_x); x <= square(box.high_x); ++x)
      for (std::int64_t y = square(box.low_y); y <= square(box.high_y); ++y) each(Square{x, y});
  }

  std::unordered_map<std::uint64_t, Box> boxes_{};
  std::unordered_map<Square, std::vector<std::uint64_t>, HashSquare> squares_{};
};

} // namespace city::web
