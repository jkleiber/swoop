#pragma once
#include <chrono>

#include "swoop/model.hpp"

namespace swoop {

using Clock = std::chrono::steady_clock;

constexpr double kLimitTolerance = 1e-3;      // relative, when validating limits
constexpr double kPositionTolerance = 1e-6;   // rad or m
constexpr double kClearanceTolerance = 1e-4;  // m

// Fixed boundary state. Three control points at each end are determined by it.
struct Boundary {
  VecX start_position, start_velocity, start_acceleration, goal_position, goal_velocity;

  // Sets the first and last three control points for this segment time.
  void apply(MatX& points, double segment_time) const {
    const int segments = static_cast<int>(points.cols()) - 3;
    points.col(0) = start_position - segment_time * start_velocity +
                    segment_time * segment_time / 3 * start_acceleration;
    points.col(1) = start_position - segment_time * segment_time / 6 * start_acceleration;
    points.col(2) = start_position + segment_time * start_velocity +
                    segment_time * segment_time / 3 * start_acceleration;
    points.col(segments) = goal_position - segment_time * goal_velocity;
    points.col(segments + 1) = goal_position;
    points.col(segments + 2) = goal_position + segment_time * goal_velocity;
  }

  // d(control point)/d(log segment_time) for the fixed points.
  void derivative(MatX& derivatives, double segment_time) const {
    const int segments = static_cast<int>(derivatives.cols()) - 3;
    derivatives.setZero();
    derivatives.col(0) =
        -segment_time * start_velocity + 2 * segment_time * segment_time / 3 * start_acceleration;
    derivatives.col(1) = -segment_time * segment_time / 3 * start_acceleration;
    derivatives.col(2) =
        segment_time * start_velocity + 2 * segment_time * segment_time / 3 * start_acceleration;
    derivatives.col(segments) = -segment_time * goal_velocity;
    derivatives.col(segments + 2) = segment_time * goal_velocity;
  }
};

}  // namespace swoop
