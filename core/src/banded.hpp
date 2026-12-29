#pragma once
// Symmetric positive definite "arrow" system: a banded block bordered by one
// dense row/column. The border is the shared timestep variable.
#include <algorithm>
#include <cmath>
#include <vector>

namespace trajopt {

class ArrowSystem {
 public:
  ArrowSystem(int n, int bandwidth)
      : n_(n),
        bw_(bandwidth),
        w_(bandwidth + 1),
        band(n * (bandwidth + 1)),
        border(n),
        rhs(n),
        l_(n * (bandwidth + 1)),
        y_(n),
        z_(n) {}

  void clear() {
    std::fill(band.begin(), band.end(), 0.0);
    std::fill(border.begin(), border.end(), 0.0);
    std::fill(rhs.begin(), rhs.end(), 0.0);
    corner = 0;
    rhs_corner = 0;
  }

  // Lower triangle, i - bandwidth <= j <= i.
  double& at(int i, int j) { return band[i * w_ + (j - i + bw_)]; }

  // Solves (H + diag(damping * (H_ii + floor_i))) x = rhs. Returns false if not
  // positive definite.
  bool solve(double damping, const std::vector<double>& floor, double corner_floor,
             std::vector<double>& x, double& x_corner) {
    // Cholesky factorization of the damped band, row by row.
    l_ = band;
    for (int i = 0; i < n_; ++i) {
      double* Li = &l_[i * w_] + bw_ - i;  // Li[j] is entry (i, j)
      Li[i] += damping * (Li[i] + floor[i]);

      // Entries left of the band are zero.
      const int first = std::max(0, i - bw_);
      for (int j = first; j <= i; ++j) {
        const double* Lj = &l_[j * w_] + bw_ - j;
        double s = Li[j];
        for (int k = std::max(first, j - bw_); k < j; ++k) {
          s -= Li[k] * Lj[k];
        }

        // Off-diagonal entry, or the diagonal, which must be positive.
        if (j < i) {
          Li[j] = s / Lj[j];
        } else {
          if (!(s > 0)) {
            return false;
          }
          Li[i] = std::sqrt(s);
        }
      }
    }

    // Solve band * y = border and band * z = rhs.
    y_ = border;
    z_ = rhs;
    substitute(y_);
    substitute(z_);

    // Schur complement: one scalar equation, d * x_corner = r.
    double d = corner + damping * (corner + corner_floor);
    double r = rhs_corner;
    for (int i = 0; i < n_; ++i) {
      d -= border[i] * y_[i];
      r -= border[i] * z_[i];
    }
    if (!(d > 0)) {
      return false;
    }

    x_corner = r / d;
    x.resize(n_);

    // Forward: L y = v.
    for (int i = 0; i < n_; ++i) {
      x[i] = z_[i] - x_corner * y_[i];
    }
    return true;
  }

 private:
  int n_, bw_, w_;

 public:
  std::vector<double> band, border, rhs;
  double corner = 0;
  double rhs_corner = 0;

 private:
  void substitute(std::vector<double>& v) const {
    for (int i = 0; i < n_; ++i) {
      const double* Li = &l_[i * w_] + bw_ - i;
      for (int k = std::max(0, i - bw_); k < i; ++k) {
        v[i] -= Li[k] * v[k];
      }
      v[i] /= Li[i];
    }

    // Backward: L^T x = y.
    for (int i = n_ - 1; i >= 0; --i) {
      const double* Li = &l_[i * w_] + bw_ - i;
      v[i] /= Li[i];
      for (int k = std::max(0, i - bw_); k < i; ++k) {
        v[k] -= Li[k] * v[i];
      }
    }
  }
  std::vector<double> l_, y_, z_;
};

}  // namespace trajopt
