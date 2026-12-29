#pragma once
// Symmetric positive definite "arrow" system: a banded block bordered by one
// dense row/column. The border is the shared timestep variable.
#include <algorithm>
#include <cmath>
#include <vector>

namespace swoop {

class ArrowSystem {
 public:
  ArrowSystem(int size, int bandwidth)
      : size_(size),
        bandwidth_(bandwidth),
        row_width_(bandwidth + 1),
        band(size * (bandwidth + 1)),
        border(size),
        rhs(size),
        factor_(size * (bandwidth + 1)),
        border_solution_(size),
        rhs_solution_(size) {}

  void clear() {
    std::fill(band.begin(), band.end(), 0.0);
    std::fill(border.begin(), border.end(), 0.0);
    std::fill(rhs.begin(), rhs.end(), 0.0);
    corner = 0;
    rhs_corner = 0;
  }

  // Lower triangle, row - bandwidth <= column <= row.
  double& at(int row, int column) { return band[row * row_width_ + (column - row + bandwidth_)]; }

  // Solves matrix * solution = rhs, after adding damping * (diagonal + floor) to the
  // diagonal. Returns false if the result is not positive definite.
  bool solve(double damping, const std::vector<double>& floor, double corner_floor,
             std::vector<double>& solution, double& corner_solution) {
    // Cholesky factorization of the damped band, row by row.
    factor_ = band;
    for (int i = 0; i < size_; ++i) {
      double* row = &factor_[i * row_width_] + bandwidth_ - i;  // row[j] is entry (i, j)
      row[i] += damping * (row[i] + floor[i]);

      // Entries left of the band are zero.
      const int first = std::max(0, i - bandwidth_);
      for (int j = first; j <= i; ++j) {
        const double* other_row = &factor_[j * row_width_] + bandwidth_ - j;
        double sum = row[j];
        for (int k = std::max(first, j - bandwidth_); k < j; ++k) {
          sum -= row[k] * other_row[k];
        }

        // Off-diagonal entry, or the diagonal, which must be positive.
        if (j < i) {
          row[j] = sum / other_row[j];
        } else {
          if (!(sum > 0)) {
            return false;
          }
          row[i] = std::sqrt(sum);
        }
      }
    }

    // Solve band * border_solution = border and band * rhs_solution = rhs.
    border_solution_ = border;
    rhs_solution_ = rhs;
    substitute(border_solution_);
    substitute(rhs_solution_);

    // Schur complement: one scalar equation, pivot * corner_solution = remainder.
    double pivot = corner + damping * (corner + corner_floor);
    double remainder = rhs_corner;
    for (int i = 0; i < size_; ++i) {
      pivot -= border[i] * border_solution_[i];
      remainder -= border[i] * rhs_solution_[i];
    }
    if (!(pivot > 0)) {
      return false;
    }

    corner_solution = remainder / pivot;
    solution.resize(size_);

    for (int i = 0; i < size_; ++i) {
      solution[i] = rhs_solution_[i] - corner_solution * border_solution_[i];
    }
    return true;
  }

 private:
  int size_, bandwidth_, row_width_;

 public:
  std::vector<double> band, border, rhs;
  double corner = 0;
  double rhs_corner = 0;

 private:
  void substitute(std::vector<double>& values) const {
    // Forward substitution with the lower triangular factor.
    for (int i = 0; i < size_; ++i) {
      const double* row = &factor_[i * row_width_] + bandwidth_ - i;
      for (int k = std::max(0, i - bandwidth_); k < i; ++k) {
        values[i] -= row[k] * values[k];
      }
      values[i] /= row[i];
    }

    // Backward substitution with the transposed factor.
    for (int i = size_ - 1; i >= 0; --i) {
      const double* row = &factor_[i * row_width_] + bandwidth_ - i;
      values[i] /= row[i];
      for (int k = std::max(0, i - bandwidth_); k < i; ++k) {
        values[k] -= row[k] * values[i];
      }
    }
  }
  std::vector<double> factor_, border_solution_, rhs_solution_;
};

}  // namespace swoop
