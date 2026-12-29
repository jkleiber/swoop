#include <algorithm>

#include "trajopt/planner.hpp"

namespace trajopt {

State Trajectory::sample(double time) const {
  State s;
  if (empty()) {
    return s;
  }
  const double u = dt_ > 0 ? std::clamp(time / dt_, 0.0, static_cast<double>(segments())) : 0.0;
  const int i = std::min(static_cast<int>(u), segments() - 1);
  const double t = u - i, r = 1 - t;
  const auto c0 = points_.col(i), c1 = points_.col(i + 1), c2 = points_.col(i + 2),
             c3 = points_.col(i + 3);
  s.position = (r * r * r * c0 + (3 * t * t * t - 6 * t * t + 4) * c1 +
                (-3 * t * t * t + 3 * t * t + 3 * t + 1) * c2 + t * t * t * c3) /
               6;
  const double h = dt_ > 0 ? dt_ : 1;
  s.velocity =
      (r * r * (c1 - c0) + (1 + 2 * t - 2 * t * t) * (c2 - c1) + t * t * (c3 - c2)) / (2 * h);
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
