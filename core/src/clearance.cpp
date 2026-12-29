#include "swoop/internal/clearance.hpp"

#include <algorithm>
#include <cmath>

namespace swoop {
namespace {

// Largest unchecked motion when a pair sits right at its floor. Kept well below
// the floor itself, so passing the check always rules out contact.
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

  // speed: upper bound on each pair's closing speed. next: time of its next check.
  const int pair_count = static_cast<int>(model.pairs.size());
  out.pair_slack.assign(pair_count, kInf);
  std::vector<double> speed(pair_count), next(pair_count, 0.0);
  for (int i = 0; i < pair_count; ++i) {
    speed[i] = model.pairRate(i).dot(rate);
  }

  Kinematics kin;
  VecX pose(model.numDofs());
  double time = 0;

  while (true) {
    position(time, pose);
    model.forward(pose, kin);
    double next_time = kInf;
    for (int i = 0; i < pair_count; ++i) {
      if (next[i] <= time || time >= duration) {
        const double distance = model.pairDistance(i, kin, floors[i] + 0.05).value;
        const double slack = distance - floors[i];
        out.pair_slack[i] = std::min(out.pair_slack[i], slack);
        if (slack < out.slack) {
          out.slack = slack;
          out.pair = i;
          out.distance = distance;
          out.time = time;
        }

        if (slack < -kClearanceTolerance) {
          out.clear = false;
          if (stop_early) {
            return out;
          }
        }

        // Schedule the next check for when the pair could have closed its slack.
        if (speed[i] > 0) {
          const double safe_motion = std::max({slack, resolution(floors[i]), min_resolution});
          next[i] = time + safe_motion / speed[i];
        } else {
          next[i] = kInf;
        }
      }
      next_time = std::min(next_time, next[i]);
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
                                const Trajectory& traj) {
  // The velocity spline lies in the hull of its control values.
  const MatX& points = traj.controlPoints();
  const MatX steps = points.rightCols(points.cols() - 1) - points.leftCols(points.cols() - 1);
  const VecX largest_step = steps.cwiseAbs().rowwise().maxCoeff();
  const VecX rate = largest_step / std::max(traj.segmentTime(), 1e-12);
  return checkClearance(
      model, floors, rate, traj.duration(),
      [&](double time, VecX& pose) { pose = traj.sample(time).position; }, false);
}

ClearanceResult checkBraking(const RobotModel& model, const std::vector<double>& floors,
                             const std::vector<Limits>& limits, const Boundary& boundary) {
  double stop = 0;
  for (int joint = 0; joint < model.numDofs(); ++joint) {
    stop = std::max(stop, std::abs(boundary.start_velocity[joint]) / limits[joint].acceleration);
  }
  if (stop == 0) {
    return {};
  }

  return checkClearance(
      model, floors, boundary.start_velocity.cwiseAbs(), stop,
      [&](double time, VecX& pose) {
        pose = boundary.start_position;
        for (int joint = 0; joint < model.numDofs(); ++joint) {
          const double acceleration = limits[joint].acceleration;
          const double braking_time =
              std::min(time, std::abs(boundary.start_velocity[joint]) /
                                 acceleration);  // time spent braking so far
          pose[joint] += boundary.start_velocity[joint] * braking_time -
                         std::copysign(acceleration * braking_time * braking_time / 2,
                                       boundary.start_velocity[joint]);
        }
      },
      true);
}

void recordClearance(const RobotModel& model, const ClearanceResult& clearance,
                     Validation& validation) {
  validation.collision_free = clearance.clear;
  validation.min_distance = clearance.distance;
  validation.closest_pair = clearance.pair;
  if (!clearance.clear && validation.message.empty()) {
    validation.message = "clearance between " + model.pairName(clearance.pair) +
                         " is too small at t = " + std::to_string(clearance.time) + " s";
  }
}

}  // namespace swoop
