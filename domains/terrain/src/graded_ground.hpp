#pragma once

#include "city/terrain/earthwork.hpp"

#include <array>
#include <vector>

namespace city::terrain {

inline constexpr int kFineSteps = 4;
// The shape of a wall, chosen by eye.
inline constexpr double kLeastWallM = 0.3;
inline constexpr double kWallAboveGroundM = 0.1;
inline constexpr double kFineM = kCellM / kFineSteps;

[[nodiscard]] double side_of(const std::pair<double, double>& a,
                             const std::pair<double, double>& b, double x,
                             double y);

// The finished ground of one tile, read at points of the fine grid that are
// counted from the lower corner of the tile.
class GradedGround {
public:
  GradedGround(const HeightField& field, TileKey key,
               const std::vector<std::shared_ptr<const GradedFootprint>>& footprints);

  [[nodiscard]] double at(int column, int row);
  [[nodiscard]] bool changed(int column, int row);
  // On the triangle that holds `inside`, carried on past its sides.
  [[nodiscard]] double on_triangle(double inside_x, double inside_y, double x,
                                   double y);
  [[nodiscard]] bool covered(double x, double y) const;
  [[nodiscard]] const std::vector<const Outline*>& pieces_near(int cell_column,
                                                               int cell_row) const;
  // The ground as it is at a grid point, from one cell before the tile to one
  // past it.
  [[nodiscard]] double corner(int column, int row) const {
    return corners_[static_cast<std::size_t>(row + 1) * kCorners + column + 1];
  }
  [[nodiscard]] double origin_x() const { return origin_x_; }
  [[nodiscard]] double origin_y() const { return origin_y_; }

private:
  // One cell of margin, which shading reads.
  static constexpr int kSide = kTileCells + 2;
  static constexpr int kNodes = kSide * kFineSteps + 1;

  static constexpr int kCorners = kSide + 1;

  struct Node {
    double height = 0.0;
    bool known = false;
    bool changed = false;
  };
  struct Near {
    std::vector<const Edge*> edges{};
    std::vector<const Outline*> pieces{};
    std::vector<const std::array<Point, 3>*> ceilings{};
  };

  [[nodiscard]] const Near& near(double x, double y) const;
  [[nodiscard]] double finished_outside(double x, double y) const;
  [[nodiscard]] double finished(double x, double y) const;
  [[nodiscard]] double ceiling(double x, double y) const;
  [[nodiscard]] double natural(double x, double y) const;
  [[nodiscard]] bool decided_around(int column, int row) const;

  const HeightField& field_;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  std::array<Near, kSide * kSide> near_{};
  std::array<double, kCorners * kCorners> corners_{};
  std::vector<Node> nodes_{};
};

} // namespace city::terrain
