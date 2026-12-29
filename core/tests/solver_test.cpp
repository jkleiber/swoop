#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "swoop/internal/banded.hpp"
#include "swoop/model.hpp"

using namespace swoop;

TEST(ArrowSystem, MatchesADenseSolve) {
  constexpr int kSize = 12;
  constexpr int kBandwidth = 3;
  constexpr double kDamping = 0.1;
  std::mt19937 rng(8);
  std::uniform_real_distribution<double> uniform(-1, 1);

  // The same random system, both dense and as a band with a border.
  ArrowSystem system(kSize, kBandwidth);
  system.clear();
  MatX dense = MatX::Zero(kSize + 1, kSize + 1);
  VecX rhs(kSize + 1);
  for (int row = 0; row < kSize; ++row) {
    for (int column = std::max(0, row - kBandwidth); column <= row; ++column) {
      const double value = row == column ? 10 : uniform(rng);
      system.at(row, column) = value;
      dense(row, column) = value;
      dense(column, row) = value;
    }
    system.border[row] = uniform(rng);
    dense(row, kSize) = system.border[row];
    dense(kSize, row) = system.border[row];
    system.rhs[row] = uniform(rng);
    rhs[row] = system.rhs[row];
  }
  system.corner = 10;
  dense(kSize, kSize) = system.corner;
  system.rhs_corner = 0.7;
  rhs[kSize] = system.rhs_corner;

  // Damping adds damping * (diagonal + floor) to the diagonal.
  const std::vector<double> diagonal_floor(kSize, 2.0);
  constexpr double kCornerFloor = 3;
  for (int i = 0; i <= kSize; ++i) {
    const double floor = i < kSize ? diagonal_floor[i] : kCornerFloor;
    dense(i, i) += kDamping * (dense(i, i) + floor);
  }

  std::vector<double> solution;
  double corner_solution = 0;
  ASSERT_TRUE(system.solve(kDamping, diagonal_floor, kCornerFloor, solution, corner_solution));
  const VecX expected = dense.ldlt().solve(rhs);
  for (int i = 0; i < kSize; ++i) {
    EXPECT_NEAR(solution[i], expected[i], 1e-12);
  }
  EXPECT_NEAR(corner_solution, expected[kSize], 1e-12);

  // A negative diagonal cannot be factorized. The last solution must be left alone.
  const std::vector<double> last_solution = solution;
  system.at(5, 5) = -10;
  EXPECT_FALSE(system.solve(kDamping, diagonal_floor, kCornerFloor, solution, corner_solution));
  EXPECT_EQ(solution, last_solution);
}
