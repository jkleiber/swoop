#include "swoop/internal/clearance.hpp"

#include <algorithm>
#include <cmath>

namespace swoop {
namespace {

// Largest unchecked motion when a pair sits right at its floor. Passing the check rules out
// contact if the floor is above 0.15 mm. With a smaller one, shapes may overlap by up to that much:
// kClearanceTolerance, plus half of this motion between two checks.
double resolution(double floor) { return std::clamp(floor / 4, kClearanceTolerance, 2e-3); }

// Continuous collision check by conservative advancement: `position(time, pose)`
// moves each joint no faster than `rate`, so a pair cannot drop to its floor for
// at least slack / (rate . pairRate) seconds.
template <class PositionFn>
ClearanceResult checkClearance(const RobotModel& model, const std::vector<double>& floors,
                               const VecX& rate, double duration, PositionFn&& position,
                               bool stop_early, double min_resolution = 0) {
  ClearanceResult out;
  if (model.pairs.empty()) {
    return out;
  }

  const int pair_count = static_cast<int>(model.pairs.size());
  out.pair_slack.assign(pair_count, kInf);
  std::vector<double> next_check(pair_count, 0.0);  // time each pair must be looked at again
  std::vector<double> closing_speed(pair_count);    // upper bound
  for (int i = 0; i < pair_count; ++i) {
    closing_speed[i] = model.pairRate(i).dot(rate);
  }

  Kinematics kin;
  VecX pose(model.numDofs());
  double time = 0;

  while (true) {
    position(time, pose);
    model.forward(pose, kin);
    double next_time = kInf;
    for (int i = 0; i < pair_count; ++i) {
      if (next_check[i] <= time || time >= duration) {
        const double distance = model.pairDistance(i, kin, floors[i] + 0.05).value;
        const double slack = distance - floors[i];
        out.pair_slack[i] = std::min(out.pair_slack[i], slack);
        if (slack < out.slack) {
          out.slack = slack;
          out.pair = i;
          out.time = time;
        }

        if (slack < -kClearanceTolerance) {
          out.clear = false;
          if (stop_early) {
            return out;
          }
        }

        // Schedule the next check for when the pair could have closed its slack.
        if (closing_speed[i] > 0) {
          const double safe_motion = std::max({slack, resolution(floors[i]), min_resolution});
          next_check[i] = time + safe_motion / closing_speed[i];
        } else {
          next_check[i] = kInf;
        }
      }
      next_time = std::min(next_time, next_check[i]);
    }

    // Jump to the earliest scheduled check, or to the end of the motion.
    if (time >= duration) {
      break;
    }
    time = std::min(next_time, duration);
  }
  return out;
}

}  // namespace

ClearanceResult checkLine(const RobotModel& model, const std::vector<double>& floors,
                          const VecX& start, const VecX& end) {
  const VecX delta = end - start;
  return checkClearance(
      model, floors, delta.cwiseAbs(), 1.0,
      [&](double fraction, VecX& pose) { pose = start + fraction * delta; }, true,
      /*min_resolution=*/0.01);
}

ClearanceResult checkTrajectory(const RobotModel& model, const std::vector<double>& floors,
                                const Trajectory& trajectory) {
  // The velocity spline lies in the hull of its control values.
  const MatX& points = trajectory.controlPoints();
  const MatX steps = points.rightCols(points.cols() - 1) - points.leftCols(points.cols() - 1);
  const VecX largest_step = steps.cwiseAbs().rowwise().maxCoeff();
  const VecX rate = largest_step / std::max(trajectory.segmentTime(), 1e-12);
  return checkClearance(
      model, floors, rate, trajectory.duration(),
      [&](double time, VecX& pose) { pose = trajectory.sample(time).position; }, false);
}

ClearanceResult checkBraking(const RobotModel& model, const std::vector<double>& floors,
                             const std::vector<Limits>& limits, const Boundary& boundary) {
  double stopping_time = 0;
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    const double joint_time = std::abs(boundary.start_velocity[joint]) / limits[joint].acceleration;
    stopping_time = std::max(stopping_time, joint_time);
  }
  if (stopping_time == 0) {
    return {};
  }

  return checkClearance(
      model, floors, boundary.start_velocity.cwiseAbs(), stopping_time,
      [&](double time, VecX& pose) {
        pose = boundary.start_position;
        for (int joint = 0; joint < model.numDofs(); ++joint) {
          const double velocity = boundary.start_velocity[joint];
          const double acceleration = limits[joint].acceleration;

          // A joint that has stopped stays where it is.
          const double braking_time = std::min(time, std::abs(velocity) / acceleration);
          const double lost_distance = acceleration * braking_time * braking_time / 2;
          pose[joint] += velocity * braking_time - std::copysign(lost_distance, velocity);
        }
      },
      true);
}

void recordClearance(const RobotModel& model, const Trajectory& trajectory,
                     const ClearanceResult& clearance, Validation& validation) {
  validation.collision_free = clearance.clear;
  validation.closest_pair = clearance.pair;

  // The check settles for a lower bound on distances over 5 cm more than the floor.
  if (clearance.pair >= 0) {
    const Kinematics kin = model.forward(trajectory.sample(clearance.time).position);
    validation.min_distance = model.pairDistance(clearance.pair, kin).value;
  }

  if (!clearance.clear && validation.message.empty()) {
    validation.message = "clearance between " + model.pairName(clearance.pair) +
                         " is too small at t = " + std::to_string(clearance.time) + " s";
  }
}

}  // namespace swoop
