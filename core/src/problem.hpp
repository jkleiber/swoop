#pragma once
#include <chrono>

#include "trajopt/model.hpp"

namespace trajopt {

using Clock = std::chrono::steady_clock;

constexpr double kLimitTolerance = 1e-3;      // relative, when validating limits
constexpr double kPositionTolerance = 1e-6;   // rad or m
constexpr double kClearanceTolerance = 1e-4;  // m

// Fixed boundary state. Three control points at each end are determined by it.
struct Boundary {
  VecX q0, v0, a0, q1, v1;

  // Sets the first and last three control points for segment duration h.
  void apply(MatX& c, double h) const {
    const int S = static_cast<int>(c.cols()) - 3;
    c.col(0) = q0 - h * v0 + h * h / 3 * a0;
    c.col(1) = q0 - h * h / 6 * a0;
    c.col(2) = q0 + h * v0 + h * h / 3 * a0;
    c.col(S) = q1 - h * v1;
    c.col(S + 1) = q1;
    c.col(S + 2) = q1 + h * v1;
  }

  // d(control point)/d(log h) for the fixed points.
  void derivative(MatX& dc, double h) const {
    const int S = static_cast<int>(dc.cols()) - 3;
    dc.setZero();
    dc.col(0) = -h * v0 + 2 * h * h / 3 * a0;
    dc.col(1) = -h * h / 3 * a0;
    dc.col(2) = h * v0 + 2 * h * h / 3 * a0;
    dc.col(S) = -h * v1;
    dc.col(S + 2) = h * v1;
  }
};

}  // namespace trajopt
