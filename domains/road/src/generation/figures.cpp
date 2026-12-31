#include "figures.hpp"

#include <algorithm>
#include <cmath>

namespace city::road::generation {
namespace {

constexpr double kLetterM = 2.4;
constexpr double kLetterWidthM = 0.8;
constexpr double kBetweenLettersM = 1.0;

// In centimetres from the lower left corner, as the figure of the guideline has them.
const Figure &letter_to() {
  static const Figure letter{
      {{0, 0}, {80, 0}, {80, 30}, {0, 30}},
      {{9, 30}, {24, 30}, {24, 160}, {9, 160}},
      {{32, 30}, {47, 30}, {47, 240}, {32, 240}},
      {{47, 150}, {80, 150}, {80, 180}, {47, 180}},
  };
  return letter;
}

const Figure &letter_ma() {
  static const Figure letter = [] {
    Figure made{
        {{32, 0}, {47, 0}, {47, 240}, {32, 240}},
        {{0, 175}, {32, 175}, {32, 205}, {0, 205}},
        {{47, 175}, {80, 175}, {80, 205}, {47, 205}},
        {{0, 120}, {32, 120}, {32, 150}, {0, 150}},
        {{47, 120}, {80, 120}, {80, 150}, {47, 150}},
        {{47, 73}, {52, 67}, {58, 84}, {47, 89}},
        {{52, 67}, {57, 56}, {67, 72}, {58, 84}},
        {{57, 56}, {66, 34}, {80, 42}, {67, 72}},
        {{66, 34}, {80, 0}, {80, 42}},
    };
    const std::vector<Vec2d> outer{{32, 89}, {20, 86}, {9, 78}, {2, 67}, {0, 57}, {0, 29}, {3, 17}, {11, 7}, {21, 2}, {32, 0}};
    const std::vector<Vec2d> inner{{32, 74}, {25, 72}, {19, 66}, {16, 60}, {15, 54}, {15, 33}, {17, 26}, {21, 20}, {26, 17}, {32, 15}};
    for (std::size_t index = 0; index + 1 < outer.size(); ++index)
      made.push_back({outer[index], outer[index + 1], inner[index + 1], inner[index]});
    return made;
  }();
  return letter;
}

const Figure &letter_re() {
  static const Figure letter{
      {{32, 0}, {47, 0}, {47, 240}, {32, 240}},
      {{0, 160}, {32, 160}, {32, 190}, {0, 190}},
      {{0, 25}, {32, 101}, {32, 137}, {0, 62}},
      {{47, 136}, {59, 165}, {59, 200}, {47, 173}},
      {{59, 43}, {74, 43}, {74, 200}, {59, 200}},
      {{59, 0}, {80, 10}, {80, 43}, {59, 43}},
  };
  return letter;
}

} // namespace

Figure stop_letters() {
  Figure all{};
  double foot_m = 2 * (kLetterM + kBetweenLettersM);
  for (const Figure *letter : {&letter_to(), &letter_ma(), &letter_re()}) {
    for (std::vector<Vec2d> piece : *letter) {
      for (Vec2d &corner : piece)
        corner = {corner.x * 0.01 - 0.5 * kLetterWidthM, corner.y * 0.01 + foot_m};
      all.push_back(std::move(piece));
    }
    foot_m -= kLetterM + kBetweenLettersM;
  }
  return all;
}

Figure crosswalk_diamond() {
  constexpr double kHalfWidthM = 0.75;
  constexpr double kLineM = 0.25;
  const double half_m = 0.5 * kDiamondM;
  const double inside = 1.0 - kLineM * std::hypot(kHalfWidthM, half_m) / (kHalfWidthM * half_m);
  const std::vector<Vec2d> tips{{0.0, -half_m}, {kHalfWidthM, 0.0}, {0.0, half_m}, {-kHalfWidthM, 0.0}};
  const auto at = [half_m](Vec2d tip, double part) { return Vec2d{tip.x * part, tip.y * part + half_m}; };
  Figure sides{};
  for (std::size_t index = 0; index < tips.size(); ++index) {
    const Vec2d from = tips[index];
    const Vec2d to = tips[(index + 1) % tips.size()];
    sides.push_back({at(from, 1.0), at(to, 1.0), at(to, inside), at(from, inside)});
  }
  return sides;
}

Figure crossing_mark(bool tee, double long_m, double stem_m) {
  constexpr double kHalfLineM = 0.15;
  const double half_m = 0.5 * long_m;
  Figure mark{{{-half_m, -kHalfLineM}, {half_m, -kHalfLineM}, {half_m, kHalfLineM}, {-half_m, kHalfLineM}},
              {{-kHalfLineM, -kHalfLineM}, {-kHalfLineM, kHalfLineM - stem_m}, {kHalfLineM, kHalfLineM - stem_m}, {kHalfLineM, -kHalfLineM}}};
  if (!tee) mark.push_back({{kHalfLineM, kHalfLineM}, {kHalfLineM, half_m}, {-kHalfLineM, half_m}, {-kHalfLineM, kHalfLineM}});
  return mark;
}

Figure cut_up(const Figure &figure, double largest_m) {
  Figure small{};
  for (const std::vector<Vec2d> &piece : figure) {
    if (piece.size() != 4) {
      small.push_back(piece);
      continue;
    }
    const auto longer = [&piece](std::size_t a, std::size_t b, std::size_t c, std::size_t d) {
      return std::max(std::hypot(piece[b].x - piece[a].x, piece[b].y - piece[a].y),
                      std::hypot(piece[d].x - piece[c].x, piece[d].y - piece[c].y));
    };
    const auto parts = [largest_m](double long_m) { return std::max(1, static_cast<int>(std::ceil(long_m / largest_m))); };
    const int columns = parts(longer(0, 1, 3, 2));
    const int rows = parts(longer(1, 2, 0, 3));
    const auto at = [&](int column, int row) {
      const double u = static_cast<double>(column) / columns;
      const double v = static_cast<double>(row) / rows;
      const auto blend = [u, v](double a, double b, double c, double d) {
        return (a * (1.0 - u) + b * u) * (1.0 - v) + (d * (1.0 - u) + c * u) * v;
      };
      return Vec2d{blend(piece[0].x, piece[1].x, piece[2].x, piece[3].x), blend(piece[0].y, piece[1].y, piece[2].y, piece[3].y)};
    };
    for (int row = 0; row < rows; ++row)
      for (int column = 0; column < columns; ++column)
        small.push_back({at(column, row), at(column + 1, row), at(column + 1, row + 1), at(column, row + 1)});
  }
  return small;
}

} // namespace city::road::generation
