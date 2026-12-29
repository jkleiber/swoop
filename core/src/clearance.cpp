#include "swoop/internal/clearance.hpp"

#include <algorithm>
#include <cmath>

namespace swoop {
namespace {

// Largest unchecked motion when a pair sits right at its floor. Kept well below
// the floor itself, so passing the check always rules out contact.
double resolution(double floor) { return std::clamp(floor / 4, kClearanceTolerance, 2e-3); }

// Continuous collision check by conservative advancement: `position(t, q)` moves
// with |qdot| <= rate elementwise, so a pair with slack s cannot drop to its
// floor for at least s / (rate . pairRate) seconds.
template <class PositionFn>
ClearanceResult checkClearance(const RobotModel& model, const std::vector<double>& floors,
                               const VecX& rate, double duration, PositionFn&& position,
                               bool stop_early, double min_resolution = 0) {
  ClearanceResult out;
  if (model.pairs.empty()) {
    return out;
  }

  // speed: upper bound on each pair's closing speed. next: time of its next check.
  const int n = static_cast<int>(model.pairs.size());
  out.pair_slack.assign(n, kInf);
  std::vector<double> speed(n), next(n, 0.0);
  for (int i = 0; i < n; ++i) {
    speed[i] = model.pairRate(i).dot(rate);
  }

  Kinematics kin;
  VecX q(model.numDofs());
  double t = 0;

  while (true) {
    position(t, q);
    model.forward(q, kin);
    double t_next = kInf;
    for (int i = 0; i < n; ++i) {
      if (next[i] <= t || t >= duration) {
        const double d = model.pairDistance(i, kin, floors[i] + 0.05).value;
        const double slack = d - floors[i];
        out.pair_slack[i] = std::min(out.pair_slack[i], slack);
        if (slack < out.slack) {
          out.slack = slack;
          out.pair = i;
          out.distance = d;
          out.time = t;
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
          next[i] = t + safe_motion / speed[i];
        } else {
          next[i] = kInf;
        }
      }
      t_next = std::min(t_next, next[i]);
    }

    // Jump to the earliest scheduled check, or to the end of the motion.
    if (t >= duration) {
      break;
    }
    t = std::min(t_next, duration);
  }
  return out;
}

}  // namespace

ClearanceResult checkLine(const RobotModel& model, const std::vector<double>& floors,
                          const VecX& a, const VecX& b) {
  const VecX delta = b - a;
  return checkClearance(
      model, floors, delta.cwiseAbs(), 1.0, [&](double t, VecX& q) { q = a + t * delta; }, true,
      /*min_resolution=*/0.01);
}

ClearanceResult checkTrajectory(const RobotModel& model, const std::vector<double>& floors,
                                const Trajectory& traj) {
  // The velocity spline lies in the hull of its control values.
  const MatX& c = traj.controlPoints();
  const MatX steps = c.rightCols(c.cols() - 1) - c.leftCols(c.cols() - 1);
  const VecX largest_step = steps.cwiseAbs().rowwise().maxCoeff();
  const VecX rate = largest_step / std::max(traj.dt(), 1e-12);
  return checkClearance(
      model, floors, rate, traj.duration(),
      [&](double t, VecX& q) { q = traj.sample(t).position; }, false);
}

ClearanceResult checkBraking(const RobotModel& model, const std::vector<double>& floors,
                             const std::vector<Limits>& limits, const Boundary& bc) {
  double stop = 0;
  for (int d = 0; d < model.numDofs(); ++d) {
    stop = std::max(stop, std::abs(bc.v0[d]) / limits[d].acceleration);
  }
  if (stop == 0) {
    return {};
  }

  return checkClearance(
      model, floors, bc.v0.cwiseAbs(), stop,
      [&](double t, VecX& q) {
        q = bc.q0;
        for (int d = 0; d < model.numDofs(); ++d) {
          const double a = limits[d].acceleration;
          const double s = std::min(t, std::abs(bc.v0[d]) / a);  // time spent braking so far
          q[d] += bc.v0[d] * s - std::copysign(a * s * s / 2, bc.v0[d]);
        }
      },
      true);
}

void recordClearance(const RobotModel& model, const ClearanceResult& c, Validation& v) {
  v.collision_free = c.clear;
  v.min_distance = c.distance;
  v.closest_pair = c.pair;
  if (!c.clear && v.message.empty()) {
    v.message = "clearance between " + model.pairName(c.pair) + " is too small at t = " +
                std::to_string(c.time) + " s";
  }
}

}  // namespace swoop
