#include "swoop/internal/attempts.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "swoop/internal/limits.hpp"
#include "swoop/internal/optimizer.hpp"

namespace swoop {
namespace {

// The optimizer meets limits only to a tolerance. Slows the motion down by up to a factor of 2
// at a time until it meets them all, and returns the last check.
Validation slowToLimits(const RobotModel& model, const std::vector<Limits>& limits,
                        const Boundary& boundary, MatX& points, double& segment_time) {
  Validation validation;
  for (int i = 0; i < 8; ++i) {
    boundary.apply(points, segment_time);
    validation = validateLimits(model, limits, Trajectory(points, segment_time));
    if (validation.within_limits) {
      break;
    }

    // Velocity scales with 1 / segment_time, acceleration with its square and jerk with its cube.
    const double motion =
        std::max({validation.velocity.maxCoeff(), std::sqrt(validation.acceleration.maxCoeff()),
                  std::cbrt(validation.jerk.maxCoeff())});
    const double motor =
        std::max({validation.voltage.maxCoeff(), validation.stator_current.maxCoeff(),
                  validation.supply_current.maxCoeff()});
    const double excess = std::max(motion, motor);

    // Too far off to be worth slowing down, or not something that slowing down can fix.
    if (excess > 2 || excess <= 1) {
      break;
    }
    segment_time *= excess + 1e-4;
  }
  return validation;
}

}  // namespace

Attempts::Attempts(const RobotModel& model, const PlannerOptions& options, const Boundary& boundary,
                   const std::vector<Limits>& limits, const std::vector<double>& floors,
                   Clock::time_point deadline)
    : model_(model),
      options_(options),
      boundary_(boundary),
      limits_(limits),
      floors_(floors),
      deadline_(deadline),
      model_limits_(jointLimits(model)),
      scaled_limits_(model_limits_) {
  // A start speed just over the model's limit is accepted. The optimizer needs room for it, but the
  // final check must not allow more than the model's limit.
  bool is_scaled = false;
  for (size_t joint = 0; joint < limits.size(); ++joint) {
    Limits& scaled = scaled_limits_[joint];
    scaled.velocity = std::min(scaled.velocity, limits[joint].velocity);
    scaled.acceleration = std::min(scaled.acceleration, limits[joint].acceleration);
    is_scaled |= scaled.velocity < model_limits_[joint].velocity ||
                 scaled.acceleration < model_limits_[joint].acceleration;
  }

  const bool starts_at_rest =
      boundary.start_velocity.isZero(1e-9) && boundary.start_acceleration.isZero(1e-9);
  may_exceed_scale_ = is_scaled && !starts_at_rest;
}

void Attempts::run(MatX points, double duration) {
  ++seeds;
  double segment_time = duration / options_.segments;
  iterations +=
      optimize(model_, options_, boundary_, limits_, floors_, deadline_, points, segment_time);
  if (!points.allFinite() || !std::isfinite(segment_time)) {
    return;
  }

  // An arm that is already moving fast may be unable to get under the scaled limits in time.
  // Any safe motion is then better than none.
  const bool within_scale = check(points, segment_time, scaled_limits_, within_scale_);
  if (!within_scale && may_exceed_scale_) {
    check(points, segment_time, model_limits_, over_scale_);
  }
}

Validation Attempts::validation() const {
  Validation validation = validateLimits(model_, model_limits_, best().trajectory);
  recordClearance(model_, best().trajectory, best().clearance, validation);
  return validation;
}

bool Attempts::check(MatX points, double segment_time, const std::vector<Limits>& limits,
                     Motion& shortest) {
  Validation validation = slowToLimits(model_, limits, boundary_, points, segment_time);
  const Trajectory trajectory(std::move(points), segment_time);
  const ClearanceResult clearance = checkTrajectory(model_, floors_, trajectory);
  recordClearance(model_, trajectory, clearance, validation);

  if (!validation.ok()) {
    const double attempt_severity = severity(model_, validation, clearance.slack);
    if (attempt_severity < least_severity_) {
      least_severity_ = attempt_severity;
      failure = "in the closest attempt, " + validation.message;
    }
    return false;
  }

  if (shortest.trajectory.empty() || trajectory.duration() < shortest.trajectory.duration()) {
    shortest = {trajectory, clearance};
  }
  return true;
}

}  // namespace swoop
