#include <algorithm>

#include "trajopt/planner.hpp"

namespace trajopt {

State Trajectory::sample(double time) const {
  State s;
  if (empty()) {
    return s;
  }

  // Find the segment i that holds `time`, and how far through it we are (t, 0 to 1).
  double u = 0;
  if (dt_ > 0) {
    u = std::clamp(time / dt_, 0.0, static_cast<double>(segments()));
  }
  const int i = std::min(static_cast<int>(u), segments() - 1);
  const double t = u - i;
  const double r = 1 - t;

  // Only four control points influence a segment.
  const auto c0 = points_.col(i);
  const auto c1 = points_.col(i + 1);
  const auto c2 = points_.col(i + 2);
  const auto c3 = points_.col(i + 3);

  // Position: the cubic B-spline weights of those points.
  const double p0 = r * r * r;
  const double p1 = 3 * t * t * t - 6 * t * t + 4;
  const double p2 = -3 * t * t * t + 3 * t * t + 3 * t + 1;
  const double p3 = t * t * t;
  s.position = (p0 * c0 + p1 * c1 + p2 * c2 + p3 * c3) / 6;

  // Velocity: a quadratic spline over the first differences.
  const double h = dt_ > 0 ? dt_ : 1;
  const double v0 = r * r;
  const double v1 = 1 + 2 * t - 2 * t * t;
  const double v2 = t * t;
  s.velocity = (v0 * (c1 - c0) + v1 * (c2 - c1) + v2 * (c3 - c2)) / (2 * h);

  // Acceleration: linear between the second differences.
  s.acceleration = (r * (c2 - 2 * c1 + c0) + t * (c3 - 2 * c2 + c1)) / (h * h);
  return s;
}

const char* toString(PlanStatus s) {
  switch (s) {
    case PlanStatus::Success:
      return "success";
    case PlanStatus::InvalidRequest:
      return "invalid request";
    case PlanStatus::StartInCollision:
      return "start in collision";
    case PlanStatus::GoalInCollision:
      return "goal in collision";
    case PlanStatus::NoSolution:
      return "no solution";
    case PlanStatus::Timeout:
      return "timeout";
  }
  return "unknown";
}

}  // namespace trajopt
