#include <algorithm>

#include "swoop/planner.hpp"

namespace swoop {

State Trajectory::sample(double time) const {
  State state;
  if (empty()) {
    return state;
  }

  // Find the segment that holds `time`, and the fraction of it that has passed.
  double elapsed = 0;
  if (segment_time_ > 0) {
    elapsed = std::clamp(time / segment_time_, 0.0, static_cast<double>(segments()));
  }
  const int segment = std::min(static_cast<int>(elapsed), segments() - 1);
  const double fraction = elapsed - segment;
  const double remaining = 1 - fraction;

  // Only four control points influence a segment.
  const auto point0 = points_.col(segment);
  const auto point1 = points_.col(segment + 1);
  const auto point2 = points_.col(segment + 2);
  const auto point3 = points_.col(segment + 3);

  // Position: the cubic B-spline weights of those points.
  const double position_weight0 = remaining * remaining * remaining;
  const double position_weight1 = 3 * fraction * fraction * fraction - 6 * fraction * fraction + 4;
  const double position_weight2 =
      -3 * fraction * fraction * fraction + 3 * fraction * fraction + 3 * fraction + 1;
  const double position_weight3 = fraction * fraction * fraction;
  state.position = (position_weight0 * point0 + position_weight1 * point1 +
                    position_weight2 * point2 + position_weight3 * point3) /
                   6;

  // Velocity: a quadratic spline over the first differences.
  const double segment_time = segment_time_ > 0 ? segment_time_ : 1;
  const double velocity_weight0 = remaining * remaining;
  const double velocity_weight1 = 1 + 2 * fraction - 2 * fraction * fraction;
  const double velocity_weight2 = fraction * fraction;
  state.velocity = (velocity_weight0 * (point1 - point0) + velocity_weight1 * (point2 - point1) +
                    velocity_weight2 * (point3 - point2)) /
                   (2 * segment_time);

  // Acceleration: linear between the second differences.
  state.acceleration =
      (remaining * (point2 - 2 * point1 + point0) + fraction * (point3 - 2 * point2 + point1)) /
      (segment_time * segment_time);
  return state;
}

const char* toString(PlanStatus status) {
  switch (status) {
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

}  // namespace swoop
